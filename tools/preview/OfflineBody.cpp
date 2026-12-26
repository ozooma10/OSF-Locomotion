#include "OfflineBody.h"

#include "Animation/AnimPacks.h"
#include "Animation/StopFootLock.h"
#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace OSF::Locomotion::Offline
{
	using namespace Animation;
	using namespace Matching;

	namespace
	{
		void UseBank(LocomotionBank& into, const ResolvedBank& bank)
		{
			into.SelectVariant(&bank);
			into.BindRoles(bank.Database());
			into.loaded = true;
		}

		[[nodiscard]] GroundContactInput ContactFor(const ClipSelectionInput& in, bool suited) noexcept
		{
			return {
				.feelCfg = in.feelCfg,
				.airStep = in.airStep,
				.capsulePos = in.capsulePos,
				.headingRad = in.headingRad,
				.deltaTime = in.deltaTime,
				.isSneaking = in.isSneaking,
				.wearingSpacesuit = suited,
			};
		}
	}

	void JumpArc::Step(bool jump, float floor, float dt) noexcept
	{
		if (jump && !inAir) {
			inAir = true;
			velocity = 6.1f;
		}
		if (!inAir) return;
		velocity -= (velocity > 0.0f ? 9.7f : 14.0f) * dt;
		height += velocity * dt;
		if (velocity < 0.0f && height <= floor) *this = { .height = floor };
	}

	std::unordered_map<std::string, int> JointsByName(const ClipLibrary& clips)
	{
		std::unordered_map<std::string, int> joints;
		const auto names = clips.skeleton->joint_names();
		for (int i = 0; i < clips.NumJoints(); ++i) joints[Math::ToLower(names[i])] = i;
		return joints;
	}

	std::unique_ptr<ClipSelectionState> StartSelection(const ResolvedBank& bank)
	{
		auto state = std::make_unique<ClipSelectionState>();
		UseBank(state->holsteredBank, bank);
		state->activeBankMode = BankMode::kHolsteredFullBody;
		state->BindSkeleton(bank.Clips());
		state->idleBreak.Configure(bank.Database());
		return state;
	}

	TrajectoryPredictor::Config TrajectoryFor(const Config::FeelProfile& feel, const ResolvedBank& bank)
	{
		auto cfg = feel.trajectory;
		cfg.walkClipSpeedMps = bank.ClipSpeeds().walk;
		cfg.jogClipSpeedMps = bank.ClipSpeeds().jog;
		cfg.sprintClipSpeedMps = bank.ClipSpeeds().sprint;
		cfg.walkStrideScale *= bank.ClipSpeeds().walkStride;
		return cfg;
	}

	PoseHistoryJoints AllJoints(const ClipLibrary& clips)
	{
		std::vector<std::uint16_t> joints(static_cast<std::size_t>(clips.NumJoints()));
		std::iota(joints.begin(), joints.end(), std::uint16_t{ 0 });
		PoseHistoryJoints history;
		history.Bind(joints);
		return history;
	}

	ArmClearanceChainIndices ArmChain(const std::unordered_map<std::string, int>& joints, const ClipLibrary& clips)
	{
		const auto find = [&](const char* name) {
			const auto it = joints.find(name);
			return it == joints.end() ? -1 : it->second;
		};
		ArmClearanceChainIndices chain{
			.com = find("com"),
			.spine = { find("c_spine"), find("c_spine1"), find("c_spine2"), find("c_chest") },
			.lClavicle = find("l_clavicle"), .lBiceps = find("l_biceps"), .lForearm = find("l_forearm"), .lWrist = find("l_wrist"),
			.rClavicle = find("r_clavicle"), .rBiceps = find("r_biceps"), .rForearm = find("r_forearm"), .rWrist = find("r_wrist"),
		};
		if (!chain.Valid()) return chain;
		std::copy_n(clips.restPose[chain.com].rot, 4, chain.chestBindW);
		for (const int joint : chain.spine) {
			if (joint < 0) continue;
			float turned[4];
			Math::QuatMul(chain.chestBindW, clips.restPose[joint].rot, turned);
			std::ranges::copy(turned, chain.chestBindW);
		}
		return chain;
	}

	bool ApplyAddon(const std::filesystem::path& path, ResolvedBank& bank, bool& female, std::string& error)
	{
		AnimPack addon;
		if (!addon.Load(path, error)) return false;
		std::vector<ResolvedBank::Override> items;
		for (const auto& set : addon.sets) {
			female |= set.rule.audience == Audience::Female;
			for (const auto i : set.indices) {
				if (bank.FindSlot(addon.slots[i])) items.push_back(addon.Item(i));
			}
		}
		ResolvedBank resolved;
		if (!bank.ApplyOverrides(items, resolved, error)) return false;
		bank = std::move(resolved);
		return true;
	}

	float PlaceRoot(ClipSelectionState& state, const ClipSelectionInput& in, const QueryFeatures& query, const ClipEntry& clip,
		const SampledFrame& sampled, bool suited)
	{
		state.offsetRoot.ApplyToPose(state.displayedPose, state.comOzzIndex);
		return ApplyRootTranslation(state, ContactFor(in, suited), query, clip, sampled);
	}

	GroundedPose PlaceFeet(ClipSelectionState& state, BrakeTracker& brake, const ClipSelectionInput& in,
		const QueryFeatures& query, const ClipEntry& clip, const SampledFrame& sampled, bool suited)
	{
		const auto contact = ContactFor(in, suited);
		auto& pose = state.displayedPose;
		GroundedPose out;
		// row0 is the actor's right and row1 its forward, in Starfield's row-vector convention.
		const float c = std::cos(in.headingRad), s = std::sin(in.headingRad);
		out.actorWorld.row0 = { c, -s, 0.0f };
		out.actorWorld.row1 = { s, c, 0.0f };
		out.actorWorld.row2 = { 0.0f, 0.0f, 1.0f };
		out.actorWorld.pos = in.capsulePos;
		out.footLock = MakeFootLockConfig(state, contact, query, clip, sampled);
		if (in.airStep.isAirbornePose) {
			brake.Reset();
			state.footLock.ApplyAirborneRelease(pose, state.leftLegChain, state.rightLegChain, out.actorWorld, in.deltaTime);
			return out;
		}
		brake.Update(query.actualSpeedXY, in.deltaTime);
		const auto pelvis = MakePelvisInput(contact, query, clip, sampled, brake.DecelMps2());
		out.ik = state.footLock.Apply(pose, state.leftLegChain, state.rightLegChain, out.actorWorld, {
			.contactL = sampled.contactL,
			.contactR = sampled.contactR,
			.actualSpeedMps = query.actualSpeedXY,
			.effectiveClipSpeedMps = sampled.effectiveRootSpeed,
			.deltaTime = in.deltaTime,
			.cfg = &out.footLock,
			.strideDirLocal = StrideDirection(state, in.headingRad, query, sampled.offsetRootCw),
			.dyn = &pelvis,
		});
		return out;
	}

	GroundedPose PlaceOnGround(ClipSelectionState& state, BrakeTracker& brake, const ClipSelectionInput& in,
		const QueryFeatures& query, const ClipEntry& clip, const SampledFrame& sampled, bool suited)
	{
		const float offsetM = PlaceRoot(state, in, query, clip, sampled, suited);
		auto out = PlaceFeet(state, brake, in, query, clip, sampled, suited);
		out.offsetM = offsetM;
		return out;
	}

	Body::Body(const ResolvedBank& bank, const Config::FeelProfile& feel, float x, float y, float heading)
		: bank(bank)
		, feel(feel)
		, selection(StartSelection(bank))
		, x(x)
		, y(y)
		, heading(heading)
		, m_trajectory(TrajectoryFor(this->feel, bank))
		, m_history(AllJoints(bank.Clips()))
	{
		m_airborne.Configure(bank.Database());
		m_mover.SyncFromActual(x, y, 0.0f, 0.0f);
	}

	bool Body::Select(const BodyInput& in)
	{
		const auto& db = bank.Database();
		auto& state = *selection;
		const float mag = std::hypot(in.moveX, in.moveY);
		if (m_started && (std::abs(in.moveX - input.moveX) > 0.05f || std::abs(in.moveY - input.moveY) > 0.05f))
			m_inputChangeNs = static_cast<std::uint64_t>((in.timeSec + 1.0) * 1e9);
		m_started = true;
		input = in;
		const float dt = in.dt;

		walking = in.walk && mag > 0.08f;
		sprinting = !walking && in.sprint && mag > 0.08f;
		move = {};
		if (airStep.isAirbornePose) {
			// Starfield carries the body through the air while the mod only turns it.
			move.velX = m_mover.VelX();
			move.velY = m_mover.VelY();
			move.speed = std::hypot(move.velX, move.velY);
			move.yawVelRadS = m_airTurn.Step(in.moveX, in.moveY, sprinting, in.cameraYaw, heading, move.velX, move.velY, dt).deltaHeadingRad / dt;
			m_mover.SyncFromActual(x + move.velX * dt, y + move.velY * dt, move.velX, move.velY);
		} else {
			m_airTurn.Reset();
			move = m_mover.Step(in.moveX, in.moveY, sprinting, walking, in.cameraYaw, heading, dt, feel.mover, in.crouch, sampled.rootMotion);
		}
		previousHeading = heading;
		float commitYaw = move.stopHeading.Active() ? 0.0f : move.yawVelRadS * dt;
		float localX = 0.0f, localY = 0.0f;
		move.stopHeading.Commit(heading, dt, mag, commitYaw, false, localX, localY);
		heading = Movement::Wrap2Pi(heading + commitYaw);
		x += move.velX * dt;
		y += move.velY * dt;

		previousVisualHeading = state.mode == DriveMode::kActive ? state.offsetRoot.VisualWorldHeading(heading) : heading;
		const auto movement = m_mover.CapturePredictionState();
		query = {};
		state.trajectory.UpdateHistory({
			.timeSec = in.timeSec,
			.capX = x,
			.capY = y,
			.headingRad = previousVisualHeading,
			.camYawRad = in.cameraYaw,
			.moveX = in.moveX,
			.moveY = in.moveY,
			.sprintHeld = sprinting,
			.walkMode = walking,
			.inReversalHint = move.inReversalPivot,
			.isCrouching = in.crouch,
			.committedTurnSign = move.committedTurnSign,
			.hasAuthVel = true,
			.authVelX = move.velX,
			.authVelY = move.velY,
			.capsuleTurnSign = move.activeTurnSign,
			.simDtSec = dt,
			.moverState = &movement,
			.outgoing = db.FindPlayableClip(state.currentClip),
		}, query, m_trajectory);
		CarryWalkSupport(query, state.footLock);
		const bool liveFeet = state.CopyFootPoseFeatures(query);

		previousClip = state.currentClip;
		previousClipTime = state.localTimeSec + dt * state.playRate;
		jump.Step(in.jump, in.floor, dt);
		AirborneInput air{
			.nowSec = in.timeSec,
			.dt = dt,
			.capsuleZ = jump.height,
			.actualSpeedXY = query.actualSpeedXY,
			.desiredSpeedXY = query.desiredSpeedXY,
			.hasMoveIntent = query.isMoving,
			.walkMode = walking,
			.sprintHeld = sprinting,
			.isSneaking = in.crouch,
			.jumpPressed = in.jump,
			.inReversal = move.inReversalPivot || query.inReversal,
			.travel = {
				.enabled = !in.crouch,
				.visualHeading = previousVisualHeading,
				.velX = state.trajectory.SmoothedVelX(),
				.velY = state.trajectory.SmoothedVelY(),
				.cameraYaw = in.cameraYaw,
				.moveX = in.moveX,
				.moveY = in.moveY,
			},
			.inJumpState = jump.inAir,
			.hasSyncJumpState = true,
			.syncJumpState = !jump.inAir ? 0 : jump.velocity > 0.0f ? 1 : 2,
			.hasIsTouchingGround = true,
			.isTouchingGround = !jump.inAir,
			.isInAir = jump.inAir,
			.hasGravityScale = true,
			.hasGroundDistance = true,
			.groundDistanceM = jump.height - in.floor,
			.liveLFootY = query.lFootLocal[1],
			.liveRFootY = query.rFootLocal[1],
			.hasLiveFeet3D = liveFeet,
		};
		std::copy_n(query.lFootLocal, 3, air.liveLFootLocal);
		std::copy_n(query.rFootLocal, 3, air.liveRFootLocal);
		airStep = m_airborne.Update(db, air, previousClip, previousClipTime, {}, &m_handoff);
		return SelectAndSampleClips(state, SelectionInput(), query, sampled) != nullptr;
	}

	ClipSelectionInput Body::SelectionInput() const noexcept
	{
		return {
			.feelCfg = feel,
			.airStep = airStep,
			.nowSec = input.timeSec,
			.deltaTime = input.dt,
			.capsulePos = { x, y, 0.0f },
			.headingRad = heading,
			.preVisualHeading = previousVisualHeading,
			.cameraYawRad = input.cameraYaw,
			.moveX = input.moveX,
			.moveY = input.moveY,
			.moveMag = std::hypot(input.moveX, input.moveY),
			.lastInputChangeNs = m_inputChangeNs,
			.isSneaking = input.crouch,
			.effectiveSprint = sprinting,
			.walkMode = walking,
			.inReversalPivot = move.inReversalPivot,
			.entryBlendSec = 0.0f,
			.recordJoints = &m_history,
		};
	}
}
