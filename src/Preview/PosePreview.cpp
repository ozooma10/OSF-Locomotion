#include "Preview/PosePreview.h"

#include "Animation/StopFootLock.h"
#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Preview
{
	using namespace Animation;

	namespace
	{
		constexpr std::array kLoopSlots{ "idle.standing", "walk.forward", "run.forward", "sprint.forward" };

		// Divisible by any stride count a loop is likely to hold, so wrapping never skips a step.
		constexpr float kStrideWrap = 60.0f;

		[[nodiscard]] float Wave(float timeSec, float periodSec) noexcept
		{
			return std::sin(Math::kTwoPi * timeSec / periodSec);
		}

		// Holds each side, then eases across.
		[[nodiscard]] float Alternate(float timeSec, float periodSec) noexcept
		{
			return std::clamp(3.0f * Wave(timeSec, periodSec), -1.0f, 1.0f);
		}

		[[nodiscard]] float LegSpan(const PosePreview::Pose& pose, const LegChainIndices& leg) noexcept
		{
			const auto length = [&](int joint) {
				const auto& p = pose[static_cast<std::size_t>(joint)].pos;
				return std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
			};
			return std::abs(pose[static_cast<std::size_t>(leg.thigh)].pos[0]) + length(leg.calf) + length(leg.foot);
		}
	}

	int PosePreview::FindJoint(const std::string& lowerName) const noexcept
	{
		const auto it = m_joints.find(lowerName);
		return it != m_joints.end() ? it->second : -1;
	}

	bool PosePreview::Use(const PreviewMotionSet& set)
	{
		if (set == m_set) return true;
		if (!set.bank || !set.bank->Clips().Valid()) return false;

		const auto& db = set.bank->Database();
		const auto& clips = set.bank->Clips();
		const auto speeds = set.bank->ClipSpeeds();
		const std::array loopSpeeds{ 0.0f, speeds.walk, speeds.jog, speeds.sprint };

		std::array<Loop, kGaitCount> loops{};
		for (std::size_t i = 0; i < loops.size(); ++i) {
			const auto index = set.bank->FindSlot(kLoopSlots[i]);
			if (!index || !clips.animations[*index] || db.clips[*index].DurationSec() <= 0.0f) return false;
			const auto& clip = db.clips[*index];
			loops[i] = { .animation = clips.animations[*index].get(), .clip = &clip, .speed = loopSpeeds[i],
				.strideSec = clip.DurationSec() };
			if (i == kIdle) continue;

			// Loops blend by footfall, so the feet agree while the character changes speed.
			int footfalls = 0;
			for (std::uint32_t frame = 0; frame + 1 < clip.frameCount; ++frame) {
				const std::uint32_t before = frame ? frame - 1 : clip.frameCount - 2;
				const auto contact = [&](std::uint32_t f) { return db.frames[clip.startFrameIndex + f].contactL; };
				if (contact(before) >= 0.5f || contact(frame) < 0.5f) continue;
				if (!footfalls++) loops[i].plantSec = static_cast<float>(frame) / clip.fps;
			}
			loops[i].strides = std::max(1, footfalls);
			loops[i].strideSec = clip.DurationSec() / static_cast<float>(loops[i].strides);
		}
		if (!(loops[kWalk].speed > 0.0f && loops[kWalk].speed < loops[kJog].speed && loops[kJog].speed < loops[kSprint].speed)) {
			return false;
		}

		BindSkeleton(clips);
		if (!m_leftLeg.Valid() || !m_rightLeg.Valid() || !m_torso.Valid() || !m_arms.Valid()) return false;
		m_sampling.Invalidate();
		m_loops = loops;
		m_set = set;
		return true;
	}

	void PosePreview::BindSkeleton(const ClipLibrary& clips)
	{
		m_joints.clear();
		std::vector<std::string> names;
		for (const char* name : clips.skeleton->joint_names()) {
			names.push_back(Math::ToLower(name));
			m_joints[names.back()] = static_cast<int>(names.size()) - 1;
		}
		m_vanillaIdle.Bind(names);

		const auto find = [&](const char* name) { return FindJoint(name); };
		const int com = find("com");
		const int hips = find("c_hips");
		const std::array spine{ find("c_spine"), find("c_spine1"), find("c_spine2"), find("c_chest") };
		const std::array head{ find("c_neck"), find("c_neck1"), find("c_head") };
		m_leftLeg = { .com = com, .hips = hips, .thigh = find("l_thigh"), .calf = find("l_calf"),
			.foot = find("l_foot"), .toe = find("l_toe") };
		m_rightLeg = { .com = com, .hips = hips, .thigh = find("r_thigh"), .calf = find("r_calf"),
			.foot = find("r_foot"), .toe = find("r_toe") };
		m_torso = { .com = com, .hips = hips, .spine = spine, .head = head };
		m_groundedTorso = { .com = com, .spine = spine, .head = head };
		m_arms = { .com = com, .spine = spine,
			.lClavicle = find("l_clavicle"), .lBiceps = find("l_biceps"), .lForearm = find("l_forearm"), .lWrist = find("l_wrist"),
			.rClavicle = find("r_clavicle"), .rBiceps = find("r_biceps"), .rForearm = find("r_forearm"), .rWrist = find("r_wrist") };

		const auto jointCount = static_cast<std::size_t>(clips.NumJoints());
		m_sampling.Resize(clips.NumJoints());
		m_soa.resize(static_cast<std::size_t>(clips.skeleton->num_soa_joints()));
		m_sampled.resize(jointCount);
		m_pose.resize(jointCount);

		float chest[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
		const auto turn = [&](int joint) {
			if (joint < 0) return;
			float next[4];
			Math::QuatMul(chest, clips.restPose[static_cast<std::size_t>(joint)].rot, next);
			std::ranges::copy(next, chest);
		};
		turn(com);
		for (const int joint : spine) turn(joint);
		std::ranges::copy(chest, m_arms.chestBindW);
		m_restLegSpan = m_leftLeg.Valid() ? LegSpan(clips.restPose, m_leftLeg) : 0.0f;
	}

	void PosePreview::Restart() noexcept
	{
		m_vanillaIdle.Update(false, true, 0.0f);
		m_vanillaIdle.Follow(0.0f, true, 0.0f);
		m_leanAndLook.Reset();
		m_groundedDynamics.Reset();
		m_armClearance.Reset();
		m_footLock.Reset();
		m_motionSec = m_idleSec = m_strideCount = m_speed = m_headingRad = 0.0f;
		m_position = {};
	}

	PosePreview::Course PosePreview::Plan(Motion motion, const std::array<Loop, kGaitCount>& loops, float timeSec) noexcept
	{
		switch (motion) {
		case Motion::kLookAround:
			return { .lookYaw = 0.95f * Wave(timeSec, 6.0f), .lookPitch = 0.35f * Wave(timeSec, 4.3f) };
		case Motion::kWalk:
			return { .speed = loops[kWalk].speed };
		case Motion::kJog:
			return { .speed = loops[kJog].speed };
		case Motion::kSprint:
			return { .speed = loops[kSprint].speed };
		case Motion::kTurns:
			return { .speed = loops[kJog].speed, .yawRate = 1.9f * Alternate(timeSec, 5.0f) };
		case Motion::kSpeedChanges:
			return { .speed = Wave(timeSec, 5.0f) >= 0.0f ? loops[kSprint].speed : loops[kWalk].speed };
		case Motion::kSlopes:
			return { .speed = loops[kJog].speed, .slope = 0.35f * Alternate(timeSec, 7.0f) };
		default:
			return {};
		}
	}

	float PosePreview::ClipTime(const Loop& loop, float aheadSec) const noexcept
	{
		const float duration = loop.clip->DurationSec();
		const float time = &loop == &m_loops[kIdle]
			? m_idleSec
			: loop.plantSec + std::fmod(m_strideCount, static_cast<float>(loop.strides)) * loop.strideSec;
		return std::fmod(time + aheadSec, duration);
	}

	void PosePreview::Sample(const Loop& loop, float weight, float& ioTotal)
	{
		if (weight <= 1e-4f) return;
		ozz::animation::SamplingJob job;
		job.animation = loop.animation;
		job.context = &m_sampling;
		job.ratio = ClipTime(loop) / loop.clip->DurationSec();
		job.output = ozz::make_span(m_soa);
		if (!job.Run()) return;

		auto& target = ioTotal > 0.0f ? m_sampled : m_pose;
		UnpackSoaToAoS(m_soa, static_cast<int>(m_pose.size()), target);
		if (ioTotal > 0.0f) {
			const float share = weight / (ioTotal + weight);
			for (std::size_t i = 0; i < m_pose.size(); ++i) {
				auto& out = m_pose[i];
				for (int k = 0; k < 3; ++k) out.pos[k] += (m_sampled[i].pos[k] - out.pos[k]) * share;
				float mixed[4];
				Math::QuatSlerp(out.rot, m_sampled[i].rot, share, mixed);
				std::ranges::copy(mixed, out.rot);
			}
		}
		ioTotal += weight;
	}

	// The clips move the joints of a standard skeleton. Keep the character's own bone lengths, and carry
	// the body at the height that fits their legs.
	void PosePreview::FitSkeleton(std::span<const BoneOffset> skeleton) noexcept
	{
		for (const auto& bone : skeleton) {
			if (bone.joint < m_pose.size() && bone.joint != RootJoint()) std::ranges::copy(bone.pos, m_pose[bone.joint].pos);
		}
		const float span = LegSpan(m_pose, m_leftLeg);
		if (m_restLegSpan <= 0.2f || span <= 0.2f) return;
		constexpr float kAnkleHeightM = 0.1154f;
		const float scale = std::clamp(span / m_restLegSpan, 0.85f, 1.15f);
		auto& root = m_pose[static_cast<std::size_t>(RootJoint())].pos;
		root[0] *= scale;
		root[1] *= scale;
		root[2] = kAnkleHeightM + (root[2] - kAnkleHeightM) * scale;
	}

	const PosePreview::Pose& PosePreview::Update(Motion motion, const Config::FeelProfile& feel,
		const Character& character, float deltaTime)
	{
		if (!m_set.bank) return m_pose;
		const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
		m_motionSec = motion == m_motion ? m_motionSec + dt : 0.0f;
		m_motion = motion;
		const auto course = Plan(motion, m_loops, m_motionSec);

		const float change = course.speed > m_speed ? feel.mover.sprintAccelMps2 : feel.mover.gaitChangeDecelMps2;
		m_speed += std::clamp(course.speed - m_speed, -change * dt, change * dt);
		const float yawRate = course.yawRate * std::min(1.0f, m_speed / m_loops[kJog].speed);
		m_headingRad = Math::WrapPi(m_headingRad + yawRate * dt);
		const float forward[2]{ std::sin(m_headingRad), std::cos(m_headingRad) };
		const float velocity[2]{ forward[0] * m_speed, forward[1] * m_speed };
		m_position.x += velocity[0] * dt;
		m_position.y += velocity[1] * dt;

		// Neighbouring loops share the pose by speed, so the clips' own travel always matches it.
		std::array<float, kGaitCount> weights{};
		std::size_t faster = kWalk;
		while (faster < kSprint && m_speed > m_loops[faster].speed) ++faster;
		const float lower = m_loops[faster - 1].speed;
		weights[faster] = std::clamp((m_speed - lower) / (m_loops[faster].speed - lower), 0.0f, 1.0f);
		weights[faster - 1] = 1.0f - weights[faster];

		const float stepping = 1.0f - weights[kIdle];
		m_idleSec = std::fmod(m_idleSec + dt, m_loops[kIdle].clip->DurationSec());
		if (stepping > 1e-4f) {
			float strideRate = 0.0f;
			for (std::size_t i = kWalk; i < kGaitCount; ++i) strideRate += weights[i] / m_loops[i].strideSec;
			m_strideCount = std::fmod(m_strideCount + strideRate / stepping * dt, kStrideWrap);
		} else {
			m_strideCount = 0.0f;
		}

		// Packs that replace the standing idle keep their own.
		const bool vanillaIdle = feel.standingIdle == Config::StandingIdle::kVanilla && character.vanillaPose &&
			m_set.bank->IsBuiltIn(static_cast<std::size_t>(m_loops[kIdle].clip - m_set.bank->Database().clips.data()));
		m_vanillaIdle.Update(vanillaIdle, false, dt);

		float total = 0.0f;
		float contact[2]{};
		float landing[2]{};
		for (std::size_t i = 0; i < kGaitCount; ++i) {
			Sample(m_loops[i], weights[i], total);
			if (i == kIdle && total > 0.0f && character.vanillaPose) m_vanillaIdle.Apply(m_pose, *character.vanillaPose);
			const auto& clip = *m_loops[i].clip;
			const auto frameAt = [&](float timeSec) -> const Matching::MmdbFrame& {
				const auto frame = std::min(static_cast<std::uint32_t>(timeSec * clip.fps), clip.frameCount - 1u);
				return m_set.bank->Database().frames[clip.startFrameIndex + frame];
			};
			const auto& now = frameAt(ClipTime(m_loops[i]));
			const auto& next = frameAt(ClipTime(m_loops[i], 0.08f));
			contact[0] += weights[i] * now.contactL;
			contact[1] += weights[i] * now.contactR;
			landing[0] += weights[i] * next.contactL;
			landing[1] += weights[i] * next.contactR;
		}
		m_vanillaIdle.Follow(weights[kIdle], false, dt);
		FitSkeleton(character.skeleton);

		const bool moving = course.speed > 0.0f;
		m_leanAndLook.UpdateAndApply(m_pose, m_torso, m_headingRad, velocity[0], velocity[1],
			m_headingRad + course.lookYaw, course.lookPitch,
			m_headingRad + yawRate * feel.mover.yawSmoothHalfLifeSec, moving, dt, feel.leanAndLook,
			m_set.leans, moving ? 1.0f : 0.0f, m_set.aimOffset);

		GroundedBodyDynamicsInput ground{
			.dt = dt,
			.groundedActive = true,
			.speedXY = m_speed,
			.velX = velocity[0],
			.velY = velocity[1],
			.visualWorldHeadingRad = m_headingRad,
			.travelSlopeRad = course.slope,
			.hasGroundNormal = true,
			.groundNormalWorld = { -std::sin(course.slope) * forward[0], -std::sin(course.slope) * forward[1], std::cos(course.slope) },
		};
		const auto posture = m_groundedDynamics.Update(ground, feel.bodyDynamics);
		if (posture.IsNonZero()) {
			GroundedBodyDynamicsController::ApplyToPose(m_pose, m_groundedTorso, posture, false, feel.bodyDynamics);
		}

		auto arms = character.female ? ArmClearanceController::Config::Female() : ArmClearanceController::Config{};
		// Arm clearance is fitted to our clips, so it leaves Starfield's idle alone.
		arms.strength = 1.0f - m_vanillaIdle.Weight();
		arms.userAbductDeg = feel.armCarriageDeg;
		arms.suitClearanceScale = feel.suitClearanceScale;
		arms.bodyBulk = character.bulk;
		m_armClearance.UpdateAndApply(m_pose, m_arms, character.spacesuit, dt, arms, m_speed);

		FootLockController::Config feet{};
		feet.pelvisDynamicsScale = feel.pelvisDynamicsScale;
		feet.lockStrength = stepping;
		feet.minAnkleFloorZ = 0.095f;
		feet.followToeRoll = moving && yawRate == 0.0f;
		feet.swingClearance = stepping * (m_speed <= m_loops[kWalk].speed ? kLowStepClearanceM : kMovingBootClearanceM);
		for (int i = 0; i < 2; ++i) feet.landing[i] = Math::Smoothstep(0.0f, 0.5f, landing[i]);
		const PelvisDynamicsInput pelvis{ .enabled = true, .wearingSpacesuit = character.spacesuit };
		const RigMath::Transform root{
			.row0 = { forward[1], -forward[0], 0.0f },
			.row1 = { forward[0], forward[1], 0.0f },
			.pos = m_position,
		};
		(void)m_footLock.Apply(m_pose, m_leftLeg, m_rightLeg, root, {
			.contactL = contact[0],
			.contactR = contact[1],
			.actualSpeedMps = m_speed,
			.effectiveClipSpeedMps = m_speed,
			.deltaTime = dt,
			.cfg = &feet,
			.dyn = &pelvis,
		});
		return m_pose;
	}
}
