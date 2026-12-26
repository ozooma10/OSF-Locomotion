#include "API/CharacterBusCore.h"
#include "Animation/BlendStack.h"
#include "Animation/ClipLoader.h"
#include "Animation/CrouchLift.h"
#include "Animation/FootLockIK.h"
#include "Animation/HandbackFootIK.h"
#include "Animation/HipBounce.h"
#include "Animation/PoseWarping.h"
#include "Animation/StopFootLock.h"
#include "Config/LocomotionConfig.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"

#include "ozz/animation/runtime/blending_job.h"
#include "ozz/animation/runtime/sampling_job.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <span>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{
	using namespace OSF::Locomotion::Animation;
	using namespace OSF::Locomotion::Matching;
	using namespace OSF::Locomotion::RigMath;

	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL: %s\n", msg);
			++g_failures;
		}
	}

	std::string ToLower(std::string_view s)
	{
		std::string out{ s };
		for (auto& c : out) {
			if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
		}
		return out;
	}

	void TestClipHandoffs()
	{
		MotionDatabase db;
		db.clips.resize(2);
		db.frames.resize(6);
		db.clips[0].frameCount = 4;
		db.clips[1].startFrameIndex = 4;
		db.clips[1].frameCount = 2;
		MatchResult match{ 1, 1 };
		Check(match.Resolve(db) == &db.clips[1], "Last valid local frame resolves");
		match.localFrame = 2;
		Check(!match.Resolve(db), "Match cannot read a frame beyond its clip");
		match = { 0, 4 };
		Check(!match.Resolve(db), "A neighboring clip cannot supply a missing frame");

		BlendStack stack;
		auto& primary = stack.ReplaceWithSingleClip(0, 0.f, false, .1f, 1.f, 0.f);
		primary.poseIndex = 1;
		const auto paired = primary.ResolveClips(db);
		Check(paired && &paired->movement == &db.clips[0] && &paired->pose == &db.clips[1],
			"A paired turn keeps separate movement and pose clips");
		for (const int bad : { -1, 2, 65535 }) {
			match = { static_cast<std::uint16_t>(bad), 0 };
			Check(!match.Resolve(db) && SprintPivotPose(db, bad, {}) == -1,
				"A missing or stale matcher index cannot start a pivot");
			primary.clipIndex = bad;
			primary.poseIndex = 1;
			Check(!primary.ResolveClips(db), "A valid pose never licenses an invalid movement clip");
			primary.clipIndex = 0;
			primary.poseIndex = bad;
			Check(!primary.ResolveClips(db), "A valid movement clip never licenses an invalid pose");
			FootLockController::Config cfg{};
			ConfigureSteeredPivot(cfg, db, db.clips[0], { .steerSprint = true }, stack);
			Check(cfg.pivotToeClearance == 0.f && cfg.pivotProjection == 0.f,
				"An unavailable pivot pose leaves the feet alone");
		}
		primary.poseIndex = 1;
		db.clips[1].startFrameIndex = UINT32_MAX;
		Check(!primary.ResolveClips(db), "A stale pose frame range cannot wrap into the bank");
		db.clips[1].startFrameIndex = 4;
		stack.PushClip(0, 0.f, false, .1f, 1.f, .2f);
		db.clips.resize(1);
		Check(!primary.isPrimary && !primary.ResolveClips(db) && stack.PrimarySlot()->ResolveClips(db),
			"A smaller bank can invalidate the fading pose even with a valid primary");
		stack.Reset();
		Check(stack.Empty() && !stack.PrimarySlot(), "Release clears stale slots");
		Check(stack.PushClip(0, 0.f, false, .1f, 1.f, .2f).ResolveClips(db).has_value(),
			"A valid clip samples again after release");
	}

	void TestAimHemisphereOnReload()
	{
		AdditiveAimOffsetLibrary grid;
		const std::vector<std::string> names{ "com", "a", "b", "c", "d", "e" };
		for (const bool flip : { false, true, false }) {
			std::stringstream stream;
			const auto write = [&](const auto& value) {
				stream.write(reinterpret_cast<const char*>(&value), sizeof(value));
			};
			stream.write("MMAO", 4);
			write(std::array<std::uint32_t, 5>{ 1, 1, 2, 2, 5 });
			write(std::array<float, 4>{ -10.f, 10.f, -10.f, 10.f });
			for (int i = 1; i <= 5; ++i) {
				char name[32]{ names[i][0] };
				write(name);
				write(std::int32_t{ -1 });
			}
			// Only the last bone, at the top-right corner, needs a sign correction.
			for (int i = 0; i < 20; ++i) {
				write(std::array<float, 4>{ flip && i == 19 ? -0.8f : 0.8f, 0.f, 0.f, 0.6f });
			}
			std::string error;
			Check(grid.LoadFromStream(stream, error) && grid.BindSkeleton(names) == 5, "Reload aim grid");
			std::vector<InertialPoseJoint> pose(names.size());
			for (auto& joint : pose) joint.rot[3] = 1.f;
			grid.ApplyToPose(pose, 0, 0.f, 20.f);
			const auto* q = pose.back().rot;
			Check(std::abs(q[0] - (flip ? 1.f : 0.8f)) < 1e-5f && std::abs(q[3] - (flip ? 0.f : 0.6f)) < 1e-5f,
				"Clamped aim row takes the short arc after each library reload");
		}
	}

	void TestJointRotation()
	{
		for (int i = 0; i < 1024; ++i) {
			const float t = 0.03125f * static_cast<float>(i);
			float q[]{ std::sin(t), std::cos(3.f * t), std::sin(5.f * t), std::cos(7.f * t) };
			OSF::Locomotion::Math::QuatNormalize(q);
			const Vec3 v{ std::cos(t), 0.11f * t, std::sin(2.f * t) };
			const Vec3 axis{ q[0], q[1], q[2] };
			const auto twice = Cross(axis, v) * 2.f;
			const auto expected = v + twice * q[3] + Cross(axis, twice);
			float inPlace[]{ v.x, v.y, v.z, 17.f };
			OSF::Locomotion::Math::QuatRotVec(q, inPlace, inPlace);
			Check(inPlace[0] == expected.x && inPlace[1] == expected.y && inPlace[2] == expected.z && inPlace[3] == 17.f,
				"Joint rotation preserves scalar order and only writes the three vector components");
		}
	}

	void TestLegPairFk()
	{
		const LegChainIndices left{ 0, 1, 2, 3, 4, 5 };
		const LegChainIndices right{ 0, 1, 6, 7, 8, 9 };
		std::vector<InertialPoseJoint> pose(10);
		for (std::size_t i = 0; i < pose.size(); ++i) {
			auto& joint = pose[i];
			const float t = static_cast<float>(i + 1) * 0.13f;
			joint.pos[0] = t;
			joint.pos[1] = t * -0.4f;
			joint.pos[2] = t * 0.2f;
			joint.rot[1] = std::sin(t);
			joint.rot[3] = std::cos(t);
		}
		const auto check = [&](const LegChainIndices& leg) {
			const auto pair = ComputeLegPairFk(pose, left, leg);
			const auto positions = ComputeFootPositions(pose, left, leg);
			if (leg.Valid()) {
				Check(Length(positions.left - pair[0].footPos) == 0 && Length(positions.right - pair[1].footPos) == 0 &&
					Length(positions.hips - pair[0].hipsPos) == 0 &&
					Length(positions.hipAxis - (pair[1].thighPos - pair[0].thighPos)) == 0,
					"Pose history uses the exact unwarped endpoints");
			}
			for (std::size_t i = 0; i < 2; ++i) {
				const auto& chain = i == 0 ? left : leg;
				const auto single = ComputeLegFk(pose, chain);
				const auto& fk = pair[i];
				Check(Length(fk.footPos - single.footPos) == 0 && Length(fk.hipsPos - single.hipsPos) == 0 &&
					fk.upperLen == single.upperLen && fk.lowerLen == single.lowerLen &&
					std::equal(fk.footRot, fk.footRot + 4, single.footRot),
					"Paired FK must match independent solves for the current pose");
				if (!chain.Valid()) continue;
				// Independent walk using only the public vector and quaternion operations.
				const auto& root = pose[chain.com];
				Vec3 pos{ root.pos[0], root.pos[1], root.pos[2] };
				float rot[4];
				std::copy_n(root.rot, 4, rot);
				const auto verify = [&](int joint, Vec3 expectedPos, const float* expectedRot) {
					const auto& child = pose[joint];
					pos = pos + QuatRotate(rot, { child.pos[0], child.pos[1], child.pos[2] });
					OSF::Locomotion::Math::QuatMul(rot, child.rot, rot);
					Check(pos.x == expectedPos.x && pos.y == expectedPos.y && pos.z == expectedPos.z &&
						std::equal(rot, rot + 4, expectedRot), "Full FK preserves every joint transform");
				};
				verify(chain.hips, fk.hipsPos, fk.hipsRot);
				verify(chain.thigh, fk.thighPos, fk.thighRot);
				verify(chain.calf, fk.calfPos, fk.calfRot);
				verify(chain.foot, fk.footPos, fk.footRot);
			}
		};
		check(right);
		pose[1].pos[2] += 0.03f;
		check(right);
		auto separate = right;
		separate.hips = 5;
		check(separate);
		check({});
		for (int i = 0; i < 256; ++i) {
			for (std::size_t j = 0; j < pose.size(); ++j) {
				const float a = 0.03125f * static_cast<float>(i + 1) * static_cast<float>(j + 1);
				auto& q = pose[j].rot;
				q[0] = std::sin(a);
				q[1] = std::cos(2 * a);
				q[2] = std::sin(3 * a);
				q[3] = std::cos(4 * a);
				OSF::Locomotion::Math::QuatNormalize(q);
			}
			check(right);
		}
	}

	void TestHandbackFootIK()
	{
		const LegChainIndices leg{ 0, 1, 2, 3, 4, 5 };
		std::vector<InertialPoseJoint> rest(6);
		for (auto& j : rest) j.rot[3] = 1.0f;
		rest[0].pos[2] = 0.82f;
		rest[3].pos[1] = 0.24f; rest[3].pos[2] = -0.36f;
		rest[4].pos[1] = -0.24f; rest[4].pos[2] = -0.36f;
		rest[5].pos[1] = 0.15f; rest[5].pos[2] = -0.08f;
		const auto ankle = ComputeLegFk(rest, leg).footPos;
		for (int hz : { 30, 60, 120 }) {
			const float dt = 1.0f / hz;
			HandbackFootIK pins;
			Transform root{};
			pins.Begin(0.20f);
			for (int i = 0; i <= hz / 4; ++i) {
				const float t = i * dt;
				root.pos.y = 3.0f * t;
				auto p = rest;
				pins.Apply(p, leg, {}, root, dt);
				const auto fk = ComputeLegFk(p, leg);
				if (t < 0.067f) {
					Check(Length(TransformPoint(root, fk.footPos) - ankle) < 0.001f, "Outgoing support stays planted");
				}
				Check(Length(fk.footPos - ankle) <= 0.261f, "Handback tether bounded");
				if (t > 0.21f) Check(Length(fk.footPos - ankle) < 1e-5f, "Pin expired");
			}
			for (int scenario = 0; scenario < 4; ++scenario) {
				pins.Begin(scenario == 0 ? 0.0f : 0.2f);
				root = {};
				auto p = rest;
				if (scenario == 1) p[0].pos[2] += 0.14f;
				pins.Apply(p, {}, leg, root, dt);
				if (scenario == 2) pins.Begin(0.0f);
				root.pos.y = scenario == 3 ? 2.0f : 0.06f;
				p = rest;
				pins.Apply(p, {}, leg, root, dt);
				Check(Length(ComputeLegFk(p, leg).footPos - ankle) < 1e-5f,
					"No pin on ordinary entry, swing, interrupted handback or teleport");
			}
		}
	}

	// The lock also holds a boot down against the swing clearance, so letting go in one frame throws the
	// ankle up. That may not depend on how well the clip happened to match the ground.
	void TestReleasedFootLetsGoGradually()
	{
		const LegChainIndices left{ 0, 1, 2, 3, 4, 5 }, right{ 0, 1, 6, 7, 8, 9 };
		std::vector<InertialPoseJoint> base(10);  // Knees bent, so reach never limits the pin.
		for (auto& j : base) j.rot[3] = 1.0f;
		base[0].pos[2] = 0.84f;
		for (const int thigh : { 2, 6 }) {
			base[thigh].pos[0] = thigh == 2 ? -0.1f : 0.1f;
			base[thigh + 1].pos[1] = 0.24f; base[thigh + 1].pos[2] = -0.36f;
			base[thigh + 2].pos[1] = -0.24f; base[thigh + 2].pos[2] = -0.36f;
			base[thigh + 3].pos[1] = 0.15f; base[thigh + 3].pos[2] = -0.08f;
		}
		constexpr float kSpeed = 7.5f;
		for (const int hz : { 30, 60, 120 }) {
			for (const float slip : { 0.0f, 0.001f, 0.004f, 0.01f, 0.05f }) {  // m the clip's foot misses the pin by
				const float dt = 1.0f / hz;
				FootLockController feet;
				FootLockController::Config cfg{};
				float previous = 0.0f, peak = 0.0f, fastest = 0.0f;
				for (int i = 0; i < hz / 2; ++i) {
					const float t = i * dt, planted = 0.1f;
					Transform root{};
					root.pos.y = kSpeed * t;
					auto pose = base;
					// The planted foot travels back under the body.
					pose[left.com].pos[1] -= kSpeed * std::min(t, planted) - slip * std::min(t / planted, 1.0f);
					const auto ik = feet.Apply(pose, left, right, root, { .contactL = t < planted ? 1.0f : 0.0f, .contactR = 0.0f,
						.actualSpeedMps = kSpeed, .effectiveClipSpeedMps = kSpeed, .deltaTime = dt, .cfg = &cfg });
					peak = std::max(peak, ik.lockWeightL);
					fastest = std::max(fastest, previous - ik.lockWeightL);
					previous = ik.lockWeightL;
				}
				Check(peak > 0.25f, "A sprinting foot locks");
				Check(fastest <= std::max(15.0f * dt, 1.0f - std::exp2(-dt / cfg.runReleaseHalfLife)) * peak + 0.01f,
					"A released foot lets go gradually however little it slipped");
				Check(previous == 0.0f, "A released foot lets go completely");
			}
		}
	}

	void TestBodyControlsOnStairs(
		const std::vector<InertialPoseJoint>& base, const UpperBodyChainIndices& upper,
		const ArmClearanceChainIndices& arms, const LegChainIndices& left, const LegChainIndices& right)
	{
		using namespace OSF::Locomotion::Config;
		const GroundedBodyChainIndices chain{ upper.com, upper.spine, upper.head };
		TerrainInput stair{};
		stair.left = { true, .02f, { 0, 0, 1 } };
		stair.right = { true, -.22f, { 0, 0, 1 } };
		const float targetL = ComputeLegFk(base, left).footPos.z + .02f;
		const float targetR = ComputeLegFk(base, right).footPos.z - .22f;
		float worstError = 0;
		auto run = [&](const FeelProfile& profile, int hz) {
			FootLockController feet;
			ArmClearanceController suit;
			GroundedBodyDynamicsController slope;
			AdditiveLeanAndLookController lean;
			auto pose = base;
			FootLockController::Config ik{};
			ik.pelvisDynamicsScale = profile.pelvisDynamicsScale;
			ArmClearanceController::Config arm{};
			arm.userAbductDeg = 6;
			arm.suitClearanceScale = profile.suitClearanceScale;
			// Settle the split stance, then brake downhill and absorb an impact.
			for (int i = -hz; i < hz / 2; ++i) {
				const float dt = i == 2 ? .05f : (i % 2 ? .8f : 1.2f) / hz;
				const float heading = .9f * i / hz;
				const float speed = std::max(0.0f, profile.mover.jogSpeedMps - 12.0f * std::max(0, i) / hz);
				pose = base;
				lean.UpdateAndApply(pose, upper, heading, speed * std::sin(heading), speed * std::cos(heading),
					heading + .8f, -1.5f, heading, true, dt, profile.leanAndLook);
				GroundedBodyDynamicsInput in{};
				in.dt = dt;
				in.groundedActive = true;
				in.speedXY = in.velY = speed;
				in.travelSlopeRad = -.49f;
				const auto out = slope.Update(in, profile.bodyDynamics);
				if (i == 0) Check((out.postureFwdPitchRad < 0) == (profile.bodyDynamics.slopePostureScale > 0),
					"Descending stairs exercises the selected slope response");
				GroundedBodyDynamicsController::ApplyToPose(pose, chain, out, false, profile.bodyDynamics);
				suit.UpdateAndApply(pose, arms, true, dt, arm);
				PelvisDynamicsInput dyn{};
				dyn.enabled = dyn.wearingSpacesuit = true;
				dyn.justTouchedDown = i == 0;
				dyn.isLandingPose = i >= 0;
				dyn.impactSpeedMps = 6.6f;
				const auto state = feet.Apply(pose, left, right, {}, { .contactL = 1, .contactR = 1, .deltaTime = dt,
					.cfg = &ik, .terrain = &stair, .dyn = &dyn });
				if (i == 1) Check((state.pelvisDynZ < 0) == (profile.pelvisDynamicsScale > 0),
					"Split stance exercises the selected landing dip");
				if (i < 0) continue;
				const auto l = ComputeLegFk(pose, left);
				const auto r = ComputeLegFk(pose, right);
				const float err = std::max(std::abs(l.footPos.z - targetL), std::abs(r.footPos.z - targetR));
				worstError = std::max(worstError, err);
				Check(err < .003f && l.calfPos.y > l.thighPos.y && r.calfPos.y > r.thighPos.y,
					"Both boots stay on their treads with forward knee bends through impact");
				for (const auto& joint : pose)
					for (float q : joint.rot) Check(std::isfinite(q), "Finite combined body pose");
			}
		};

		// The columns a,b,c,-a-b,-b-c,-a-c,a+2b+c modulo three cover every pair
		// of limits and neutral values, including all-low and all-high together.
		Preferences prefs{};
		for (int row = 0; row < 27; ++row) {
			const int a = row % 3, b = row / 3 % 3, c = row / 9;
			const int levels[]{ a, b, c, (6 - a - b) % 3, (6 - b - c) % 3, (6 - a - c) % 3, (a + 2 * b + c) % 3 };
			static_assert(std::size(levels) == std::size(kBodySettings));
			for (std::size_t j = 0; j < std::size(levels); ++j) {
				const auto& setting = kBodySettings[j];
				const double values[]{ setting.min, 100, setting.max };
				prefs.body.*setting.field = static_cast<float>(values[levels[j]]);
			}
			for (auto style : { FeelPreset::kNatural, FeelPreset::kSnappy, FeelPreset::kWeighted }) {
				prefs.options.preset = style;
				for (auto speed : { SpeedProfile::kMatched, SpeedProfile::kFastSprint, SpeedProfile::kVanilla }) {
					prefs.options.speedProfile = speed;
					for (int hz : { 30, 60, 120, 144 }) run(prefs.Resolve(), hz);
				}
			}
		}
		std::printf("  Body controls on split stairs: worst boot height error %.3f mm\n", worstError * 1000);
	}

	// Standing on stairs with the left foot on the very edge of a step, as recorded in the game. The animation sways the foot
	// by millimetres, so the rays under it find the step and miss it by turns.
	void TestRestingFootOnStepEdge(const std::vector<InertialPoseJoint>& base, const LegChainIndices& left, const LegChainIndices& right)
	{
		constexpr float kRootZ = 1.109f;
		const auto stand = [&](const auto& footX, const auto& stepsAt, const auto& rootZ, int hz) {
			FootLockController feet;
			RestingFootFloor   floor;
			TerrainProbeHit    hit{};
			Vec3               ray{ 10, 0, 0 };
			double             rayTime = 0.0;
			std::vector<float> heights;
			for (int i = 0; i < 10 * hz; ++i) {
				const double now = static_cast<double>(i) / hz;
				const float  root = rootZ(now);
				const Vec3   probe{ footX(now), 0, root };
				// As often as the driver looks again.
				if (now - rayTime >= 0.12 || LengthXY(probe - ray) >= 0.015f || std::abs(root - ray.z) >= 0.005f) {
					hit = floor.Choose(probe, { true, stepsAt(probe.x, now), { 0, 0, 1 } }, now);
					ray = probe;
					rayTime = now;
				}
				TerrainInput ground{};
				ground.left = { true, hit.groundWorldZ - root, { 0, 0, 1 } };
				ground.right = { true, 1.0f - kRootZ, { 0, 0, 1 } };
				auto pose = base;
				(void)feet.Apply(pose, left, right, { .pos = { 0, 0, root } }, { .contactL = 1, .contactR = 1, .deltaTime = 1.0f / hz, .terrain = &ground });
				heights.push_back(root + ComputeLegFk(pose, left).footPos.z);
			}
			return heights;
		};
		const auto range = [](const std::vector<float>& heights, float from, float to) {
			const auto part = std::span{ heights }.subspan(static_cast<std::size_t>(from * heights.size()), static_cast<std::size_t>((to - from) * heights.size()));
			const auto [low, high] = std::ranges::minmax(part);
			return std::pair{ low, high };
		};
		const auto still = [](double) { return kRootZ; };
		const auto edge = [](float x, double) { return x > 0 ? 1.0f : 0.8f; };
		const float ankle = ComputeLegFk(base, left).footPos.z;
		float worst = 0;
		for (int hz : { 30, 60, 120 }) {
			for (float offset : { -0.003f, 0.0f, 0.003f }) {
				const auto sway = [&](double now) { return offset + 0.005f * static_cast<float>(std::sin(2.1 * now)); };
				const auto [low, high] = range(stand(sway, edge, still, hz), 0.1f, 1.0f);
				worst = std::max(worst, high - low);
			}
			// A foot that comes to rest past the edge belongs on the step.
			const auto arrives = [](double now) { return 0.015f - 0.2f * static_cast<float>(std::exp(-12.0 * now)); };
			const auto [arrivedLow, arrivedHigh] = range(stand(arrives, edge, still, hz), 0.2f, 1.0f);
			Check(arrivedLow > 1.0f + ankle - 0.01f && arrivedHigh < 1.0f + ankle + 0.01f, "A foot that comes to rest past an edge stands on the step");
			// Shifting the weight moves the foot off the step again.
			const auto leaves = [](double now) { return now < 5 ? 0.01f : 0.01f - 0.05f * static_cast<float>(std::min((now - 5) * 2, 1.0)); };
			const auto shifted = stand(leaves, edge, still, hz);
			Check(range(shifted, 0.2f, 0.5f).first > 1.0f + ankle - 0.01f && range(shifted, 0.7f, 1.0f).second < 1.0f + ankle - 0.08f, "A foot that moves off a step leaves it");
			// A lift carries the player and its floor.
			const auto rises = [](double now) { return kRootZ + 0.8f * static_cast<float>(std::max(now - 2, 0.0)); };
			const auto lift = stand([](double) { return 0.01f; }, [&](float, double now) { return rises(now) - kRootZ + 1.0f; }, rises, hz);
			float drift = 0;
			for (std::size_t i = lift.size() / 2; i < lift.size(); ++i) drift = std::max(drift, std::abs(lift[i] - rises(static_cast<double>(i) / hz) + kRootZ - 1.0f - ankle));
			Check(drift < 0.02f, "A foot on a lift goes along");
		}
		Check(worst < 0.005f, "A resting foot stays still on the edge of a step");
		std::printf("  Resting foot on a step edge: moves %.1f mm\n", worst * 1000);
	}

	// A blend can carry a boot along the floor at swing speed.
	void TestBlendedSwingLift(const std::vector<InertialPoseJoint>& base, const LegChainIndices& left, const LegChainIndices& right)
	{
		constexpr float dt = 1.0f / 60.0f;
		const float floorAnkle = ComputeLegFk(base, left).footPos.z;
		const auto run = [&](FootLockController& feet, float speed, float clearance, float contact, float groundZ, int frames) {
			FootLockController::Config cfg{};
			cfg.swingClearance = clearance;
			TerrainInput ground{};
			ground.left = ground.right = { true, groundZ, { 0, 0, 1 } };
			float peakStep = 0.0f, height = floorAnkle;
			for (int i = 0; i < frames; ++i) {
				Transform root{};
				root.pos.y = speed * i * dt;
				auto pose = base;
				feet.Apply(pose, left, right, root, { .contactL = contact, .contactR = contact, .actualSpeedMps = speed,
					.deltaTime = dt, .cfg = &cfg, .terrain = &ground });
				const float now = ComputeLegFk(pose, left).footPos.z;
				peakStep = std::max(peakStep, std::abs(now - height));
				height = now;
			}
			return std::array{ height - floorAnkle, peakStep };
		};
		FootLockController moving, slow, fresh, off;
		const auto [lift, step] = run(moving, 4.0f, 0.07f, 0.0f, 0.0f, 12);
		Check(lift > 0.04f && lift < 0.08f, "A boot swinging along the floor lifts to its clearance");
		Check(step < 0.05f, "The lift eases in");
		Check(std::abs(run(slow, 0.5f, 0.07f, 0.0f, 0.0f, 12)[0]) < 0.001f, "A slow boot stays down");
		Check(run(fresh, 4.0f, 0.07f, 0.0f, 0.0f, 1)[0] < 0.001f, "The first frame has no speed to act on");
		Check(std::abs(run(off, 4.0f, 0.0f, 0.0f, 0.0f, 12)[0]) < 0.001f, "Ordinary strides keep their authored height");
		float previous = lift;
		for (int i = 0; i < 20; ++i) {
			auto pose = base;
			moving.ApplyAirborneRelease(pose, left, right, Transform{}, dt);
			const float now = ComputeLegFk(pose, left).footPos.z - floorAnkle;
			Check(now <= previous + 1e-4f && previous - now < 0.03f, "A jump lets the lifted boot down smoothly");
			previous = now;
		}
		Check(previous < 0.001f, "No lift remains in the air");
	}

	// A sprinting boot drops through its swing clearance on the way to every footfall.
	void TestLandingBoot(const std::vector<InertialPoseJoint>& base, const LegChainIndices& left, const LegChainIndices& right)
	{
		const auto worstLift = [&](float dt, float landing, float fallMps) {
			FootLockController::Config cfg{};
			cfg.swingClearance = 0.07f;
			cfg.landing[0] = landing;
			FootLockController feet;
			float worst = 0.0f;
			const float start = fallMps > 0.0f ? 0.12f : 0.0f;
			for (int i = 0; i * dt * fallMps <= start && i * dt < 0.2f; ++i) {
				Transform root{};
				root.pos.y = 5.0f * i * dt;
				auto pose = base;
				auto ankle = ComputeLegFk(base, left).footPos;
				ankle.z += start - fallMps * i * dt;
				SolveTwoBoneLeg(pose, left, ankle);
				feet.Apply(pose, left, right, root, { .actualSpeedMps = 5.0f, .deltaTime = dt, .cfg = &cfg });
				worst = std::max(worst, ComputeLegFk(pose, left).footPos.z - ankle.z);
			}
			return worst;
		};
		for (const int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.0f / hz;
			const float landing = worstLift(dt, 1.0f, 2.0f), swinging = worstLift(dt, 0.0f, 2.0f), dragging = worstLift(dt, 1.0f, 0.0f);
			std::printf("  Boot lift at %d Hz: landing %.1f mm, swinging %.1f mm, dragging %.1f mm\n",
				hz, landing * 1000.0f, swinging * 1000.0f, dragging * 1000.0f);
			Check(landing < 0.002f, "A boot coming down to land keeps the clip's height");
			Check(swinging > 0.005f, "A boot that will not land is still lifted");
			Check(dragging > 0.03f, "A boot that travels along the floor is lifted even near a footfall");
		}

		MotionDatabase db;
		db.frames.resize(20);
		db.clips.resize(2);
		for (auto& clip : db.clips) {
			clip.frameCount = 10;
			clip.fps = 30.0f;
		}
		db.clips[1].startFrameIndex = 10;
		// Both clips plant the left boot at frame 5. Only the first plants the right one.
		db.frames[5].contactL = db.frames[15].contactL = db.frames[5].contactR = 1.0f;
		const auto landingAt = [&](float timeSec, bool blending) {
			BlendStack stack;
			stack.ReplaceWithSingleClip(0, timeSec, false, 10 / 30.0f, 1.0f);
			if (blending) {
				stack.PushClip(1, timeSec, false, 10 / 30.0f, 1.0f, 0.2f);
				for (auto& slot : stack.MutableSlots()) if (slot.active) slot.weight = 0.5f;
			}
			FootLockController::Config cfg{};
			ConfigureLanding(cfg, db, stack);
			return std::array{ cfg.landing[0], cfg.landing[1] };
		};
		Check(landingAt(0.1f, false) == std::array{ 1.0f, 1.0f }, "A clip announces the footfalls it is about to make");
		Check(landingAt(0.0f, false) == std::array{ 0.0f, 0.0f }, "A distant footfall does not count yet");
		Check(landingAt(0.1f, true) == std::array{ 1.0f, 0.0f }, "A blended boot lands only when every clip plants it");
		db.clips[1].isTurn = true;
		Check(landingAt(0.1f, true) == std::array{ 0.0f, 0.0f }, "A turning clip keeps the lift through its footfalls");
	}

	// A boot swinging along a ramp needs the same room above it as on the flat.
	void TestSwingLiftOnSlopes(const std::vector<InertialPoseJoint>& base, const LegChainIndices& left, const LegChainIndices& right)
	{
		constexpr float dt = 1.0f / 60.0f;
		constexpr float speed = 3.0f;
		const auto toeHeight = [&](float degrees, float clearance) {
			const float radians = degrees * OSF::Locomotion::Math::kPi / 180.0f;
			const float grade = std::tan(radians), up = std::cos(radians);
			FootLockController::Config cfg{};
			cfg.swingClearance = clearance;
			FootLockController feet;
			float height = 0.0f;
			for (int i = 0; i < 40; ++i) {
				Transform root{};
				root.pos.y = speed * i * dt;
				root.pos.z = grade * root.pos.y;
				// The probes sit under the animated ankles.
				const auto probe = [&](const LegChainIndices& leg) {
					return TerrainFootSample{ true, grade * ComputeLegFk(base, leg).footPos.y, { 0, -grade * up, up } };
				};
				const TerrainInput ground{ .left = probe(left), .right = probe(right) };
				auto pose = base;
				feet.Apply(pose, left, right, root, { .actualSpeedMps = speed, .deltaTime = dt, .cfg = &cfg, .terrain = &ground });
				const auto fk = ComputeLegFk(pose, left);
				const auto& toe = pose[left.toe];
				const auto toePos = fk.footPos + OSF::Locomotion::RigMath::QuatRotate(fk.footRot, { toe.pos[0], toe.pos[1], toe.pos[2] });
				height = (toePos.z - grade * toePos.y) * up;
			}
			return height;
		};
		const float flat = toeHeight(0.0f, 0.07f);
		Check(flat > 0.05f && toeHeight(0.0f, 0.0f) < 0.04f, "The flat swing needs the lift");
		for (const float degrees : { -20.0f, -10.0f, 10.0f, 20.0f }) {
			const float height = toeHeight(degrees, 0.07f);
			std::printf("  Swing height on a %.0f degree ramp: %.1f cm, flat %.1f cm\n", degrees, height * 100.0f, flat * 100.0f);
			Check(std::abs(height - flat) < 0.015f, "A boot swinging along a ramp clears it as it does the flat");
		}
	}

	// An armed body turns with the camera over boots that stand still, on the flat and on a ramp.
	void TestArmedStance(const std::vector<InertialPoseJoint>& base, const LegChainIndices& left, const LegChainIndices& right)
	{
		using namespace OSF::Locomotion::Math;
		constexpr float dt = 1.0f / 60.0f;
		const auto turned = [](float yaw) {
			Transform root{};
			root.row0 = { std::cos(yaw), std::sin(yaw), 0.0f };
			root.row1 = { -std::sin(yaw), std::cos(yaw), 0.0f };
			return root;
		};
		struct Boot { Vec3 ankle, toe, sole; float yaw; };
		const auto flat = ComputeLegFk(base, left);
		const auto boot = [&](const std::vector<InertialPoseJoint>& pose, const Transform& root) {
			const auto fk = ComputeLegFk(pose, left);
			const auto& local = pose[left.toe].pos;
			const Vec3 toe = QuatRotate(fk.footRot, { local[0], local[1], local[2] });
			float inverse[4], change[4];
			QuatConj(flat.footRot, inverse);
			QuatMul(fk.footRot, inverse, change);
			const Vec3 forward = TransformPoint(root, toe) - root.pos;
			return Boot{ TransformPoint(root, fk.footPos), TransformPoint(root, fk.footPos + toe),
				QuatRotate(change, { 0, 0, 1 }), std::atan2(forward.y, forward.x) };
		};
		FootLockController::Config held{};
		held.lockAcquireRate = 40.0f;
		held.maxHorizontalDriftM = 0.30f;
		held.holdStance = true;
		held.swingClearance = 0.07f;
		const auto step = [&](FootLockController& feet, const FootLockController::Config& cfg, const Transform& root, float contact, const TerrainInput* ground) {
			auto pose = base;
			feet.Apply(pose, left, right, root, { .contactL = contact, .contactR = contact, .deltaTime = dt, .cfg = &cfg, .terrain = ground });
			return boot(pose, root);
		};
		constexpr float kTurn = 0.6f;
		for (const float grade : { 0.0f, 0.2f }) {
			// The probes are in actor space, so a ramp turns under the body.
			const auto groundAt = [&](float yaw) {
				const Vec3 slope{ grade * std::sin(yaw), grade * std::cos(yaw), 0.0f };
				const float up = 1.0f / std::sqrt(1.0f + grade * grade);
				const auto probe = [&](const LegChainIndices& leg) {
					const auto at = ComputeLegFk(base, leg).footPos;
					return TerrainFootSample{ true, slope.x * at.x + slope.y * at.y, { -slope.x * up, -slope.y * up, up } };
				};
				return TerrainInput{ .left = probe(left), .right = probe(right) };
			};
			FootLockController feet;
			Boot start{}, now{};
			for (int i = 0; i < 60; ++i) {
				const auto ground = groundAt(0.0f);
				start = step(feet, held, turned(0.0f), 1.0f, &ground);
			}
			float drift = 0.0f, twist = 0.0f;
			for (int i = 1; i <= 40; ++i) {
				const float yaw = kTurn * i / 40.0f;
				const auto ground = groundAt(yaw);
				now = step(feet, held, turned(yaw), 1.0f, &ground);
				drift = std::max(drift, LengthXY(now.toe - start.toe));
				twist = std::max(twist, std::abs(WrapPi(now.yaw - start.yaw)));
			}
			const float tilt = std::acos(std::clamp(now.sole.z, -1.0f, 1.0f));
			std::printf("  Armed turn on a %.0f%% grade: toe drifts %.1f mm, boot twists %.1f deg, sole tilts %.1f deg\n",
				grade * 100.0f, drift * 1000.0f, twist * 57.29578f, tilt * 57.29578f);
			Check(drift < 0.005f && twist < 0.05f, "A turning armed body leaves its planted boot where it stands");
			Check(std::abs(tilt - std::atan(grade)) < 0.05f, "A boot that holds its direction still lies on the ground");

			FootLockController::Config plain{};
			FootLockController unheld;
			Boot clip{};
			for (int i = 0; i < 60; ++i) {
				const auto ground = groundAt(kTurn);
				clip = step(unheld, plain, turned(kTurn), 0.0f, &ground);
			}
			Check(std::abs(WrapPi(clip.yaw - now.yaw)) > 0.5f, "Without the armed stance a boot turns with its body");

			// Let go, on the ground and by jumping.
			for (const bool jump : { false, true }) {
				auto released = feet;
				const auto ground = groundAt(kTurn);
				auto previous = now;
				float fastest = 0.0f;
				for (int i = 0; i < 40; ++i) {
					Boot next{};
					if (jump) {
						auto pose = base;
						released.ApplyAirborneRelease(pose, left, right, turned(kTurn), dt);
						next = boot(pose, turned(kTurn));
					} else {
						next = step(released, held, turned(kTurn), 0.0f, &ground);
					}
					fastest = std::max(fastest, std::abs(WrapPi(next.yaw - previous.yaw)));
					previous = next;
				}
				Check(fastest < 0.12f, "A lifted boot turns to its body without a jump");
				// In the air the boot leaves the ramp's tilt behind too.
				const float ownYaw = jump ? boot(base, turned(kTurn)).yaw : clip.yaw;
				Check(std::abs(WrapPi(previous.yaw - ownYaw)) < 0.05f, "A lifted boot ends in the clip's direction");
			}
		}

		// A boot whose pin is out of reach lifts on its way to the clip instead of being dragged there.
		const auto draggedAfterLoss = [&](bool holdStance) {
			auto cfg = held;
			cfg.holdStance = holdStance;
			FootLockController feet;
			Vec3 planted{}, previous{};
			float dragged = 0.0f;
			Transform root{};
			for (int i = 0; i < 60; ++i) {
				if (i >= 20) root.pos.y = std::min(0.40f, 0.05f * (i - 19));
				const auto toe = step(feet, cfg, root, 1.0f, nullptr).toe;
				if (i == 19) planted = previous = toe;
				if (i > 19 && toe.z - planted.z < 0.01f) dragged += LengthXY(toe - previous);
				previous = toe;
			}
			return dragged;
		};
		const float armed = draggedAfterLoss(true), usual = draggedAfterLoss(false);
		std::printf("  Boot that loses its pin: dragged %.1f cm armed, %.1f cm otherwise\n", armed * 100.0f, usual * 100.0f);
		Check(armed < 0.8f * usual, "An armed boot that loses its pin steps");
	}

	void TestCrouchLift()
	{
		constexpr float dt = 1.0f / 60.0f;
		CrouchLift lift;
		Check(lift.Update(false, false, dt) == 0.0f, "Standing hips are not lifted");
		Check(lift.Update(true, true, dt) == 1.0f, "Taking over a crouched body lifts the hips at once");
		float previous = 1.0f, fastest = 0.0f;
		for (const bool wanted : { false, true, false }) {
			for (int i = 0; i < 60; ++i) {
				const float now = lift.Update(wanted, false, dt);
				fastest = std::max(fastest, std::abs(now - previous));
				previous = now;
			}
			Check(previous == (wanted ? 1.0f : 0.0f), "The hip lift settles");
		}
		Check(fastest < 0.35f, "Crouching and standing up ease the hip lift");
		(void)lift.Update(true, true, dt);
		lift.Reset();
		Check(lift.Update(false, false, dt) == 0.0f, "Reset drops the hip lift");
	}

	void TestTwoBoneExactReachAndFootLock()
	{
		MotionDatabase db;
		std::string err;
		Check(db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err), "Load mmdb for IK test");
		if (db.Empty()) return;

		std::vector<std::string> rels{ db.clips[0].glbRelPath };
		ClipLibrary lib;
		Check(LoadClipLibrary(db.rootDir, rels, lib, err), "Load Idle GLB for IK test");
		if (!lib.Valid()) return;

		std::unordered_map<std::string, int> byName;
		const auto names = lib.skeleton->joint_names();
		for (int i = 0; i < lib.NumJoints(); ++i) {
			byName[ToLower(names[i])] = i;
		}

		const LegChainIndices left{ byName["com"], byName["c_hips"], byName["l_thigh"], byName["l_calf"], byName["l_foot"] };
		const LegChainIndices right{ byName["com"], byName["c_hips"], byName["r_thigh"], byName["r_calf"], byName["r_foot"] };
		Check(left.Valid() && right.Valid(), "Leg chains resolve on Starfield 97-bone skeleton");

		// Sample frame 0 of Idle into InertialPoseJoint vector.
		ozz::animation::SamplingJob::Context ctx(lib.NumJoints());
		std::vector<ozz::math::SoaTransform> soa(static_cast<std::size_t>(lib.skeleton->num_soa_joints()));
		ozz::animation::SamplingJob job;
		job.animation = lib.animations[0].get();
		job.context = &ctx;
		job.ratio = 0.0f;
		job.output = ozz::make_span(soa);
		Check(job.Run(), "Sample Idle pose");
		std::vector<JointTrs> trs;
		UnpackSoaToTrs(soa, lib.NumJoints(), trs);

		std::vector<InertialPoseJoint> basePose(static_cast<std::size_t>(lib.NumJoints()));
		for (int i = 0; i < lib.NumJoints(); ++i) {
			for (int k = 0; k < 3; ++k) basePose[static_cast<std::size_t>(i)].pos[k] = trs[static_cast<std::size_t>(i)].pos[k];
			for (int k = 0; k < 4; ++k) basePose[static_cast<std::size_t>(i)].rot[k] = trs[static_cast<std::size_t>(i)].rot[k];
		}
		// The idle rests on its right leg with the hips turned. Walks stop and start with level hips between level feet.
		auto walkPose = basePose;
		{
			std::copy_n(lib.restPose[static_cast<std::size_t>(left.hips)].rot, 4, walkPose[static_cast<std::size_t>(left.hips)].rot);
			const auto thighL = ComputeLegFk(walkPose, left).thighPos, thighR = ComputeLegFk(walkPose, right).thighPos;
			walkPose[static_cast<std::size_t>(left.com)].pos[0] -= 0.5f * (thighL.x + thighR.x);
			walkPose[static_cast<std::size_t>(left.com)].pos[2] -= 0.02f;
			Check(SolveTwoBoneLeg(walkPose, left, { -0.11f, 0.0f, 0.1154f }) && SolveTwoBoneLeg(walkPose, right, { 0.11f, 0.0f, 0.1154f }),
				"Level feet are within reach");
		}

		// 1. Direct 2-bone solve: shift left ankle 12cm back & 5cm up -> solver must hit target within 1mm,
		// preserve bone lengths, keep knee pointing forward (+Y), and keep foot world orientation intact.
		{
			auto pose = basePose;
			const LegFkSnapshot before = ComputeLegFk(pose, left);
			const Vec3 target{ before.footPos.x, before.footPos.y - 0.12f, before.footPos.z + 0.05f };
			Check(SolveTwoBoneLeg(pose, left, target), "SolveTwoBoneLeg succeeds on reachable target");

			const LegFkSnapshot after = ComputeLegFk(pose, left);
			const float posErr = Length(after.footPos - target);
			std::printf("  2-bone IK reach error = %.4f mm\n", posErr * 1000.0f);
			Check(posErr < 0.001f, "2-bone IK lands ankle within 1 mm of target");
			Check(std::abs(after.upperLen - before.upperLen) < 1e-4f, "Upper leg length strictly preserved");
			Check(std::abs(after.lowerLen - before.lowerLen) < 1e-4f, "Lower leg length strictly preserved");
			Check(after.calfPos.y > after.thighPos.y, "Knee bends naturally forward (+Y), never backward");

			const float footDot = std::abs(
				after.footRot[0] * before.footRot[0] + after.footRot[1] * before.footRot[1] +
				after.footRot[2] * before.footRot[2] + after.footRot[3] * before.footRot[3]);
			Check(footDot > 0.999f, "Foot world orientation preserved across shin IK adjustment");
		}

		// During a right-to-left sprint crossover the outgoing contact
		// drops before the same boot plants in the incoming loop.
		{
			MotionDatabase sample;
			sample.frames.resize(5);
			sample.frames[3].contactR = 1.f;
			ClipEntry loop{};
			loop.frameCount = 5;
			FootLockController::Config cfg{};
			ConfigureCrossoverContact(cfg, sample, loop, 1.f / loop.fps);
			Transform root{};
			for (float height : { .12f, .16f }) {
				FootLockController ctrl;
				auto stride = basePose;
				stride[right.com].pos[2] -= .11f;
				SolveTwoBoneLeg(stride, right, { .10f, .05f, height });
				auto pose = stride;
				root.pos.y = 0.f;
				ctrl.Apply(pose, left, right, root, { .actualSpeedMps = 5.f, .effectiveClipSpeedMps = 5.f,
					.deltaTime = 1.f / 60.f, .cfg = &cfg });
				const auto pin = ComputeLegFk(pose, right).footPos;
				root.pos.y = .06f;
				pose = stride;
				ctrl.Apply(pose, left, right, root, { .actualSpeedMps = 5.f, .effectiveClipSpeedMps = 5.f,
					.deltaTime = 1.f / 60.f, .cfg = &cfg });
				const float drift = LengthXY(TransformPoint(root, ComputeLegFk(pose, right).footPos) - pin);
				Check(height < .13f ? drift < .01f : drift > .05f, "Crossover anticipates a low plant without trapping the swing");
			}
		}

		// Reproduce the F7 right heel 31 cm ahead at release. The capsule
		// advances only 10 cm, then the outgoing pose returns to centered idle.
		{
			constexpr float dt = 1.0f / 60.0f;
			FootLockController ctrl;
			FootLockController::Config cfg{};
			cfg.lockStrength = 0.0f;
			cfg.walkStop.track = true;
			Transform root{};
			root.row0 = { 0.0f, -1.0f, 0.0f };
			root.row1 = { 1.0f, 0.0f, 0.0f };
			auto stride = walkPose;
			stride[left.com].pos[2] -= 0.11f;
			SolveTwoBoneLeg(stride, right, { 0.066f, 0.31f, 0.122f });
			SolveTwoBoneLeg(stride, left, { -0.11f, -0.50f, 0.181f });
			auto pose = stride;
			for (int i = 0; i < 2; ++i) {
				pose = stride;
				ctrl.Apply(pose, left, right, root, { .actualSpeedMps = 1.09f, .effectiveClipSpeedMps = 1.09f,
					.deltaTime = dt, .cfg = &cfg });
			}
			const auto pin = TransformPoint(root, ComputeLegFk(pose, right).footPos);
			Check(ctrl.WalkSupport() == 1, "Walk detects a low right heel before the clip contact flag");
			cfg.walkStop = { .hold = true };
			float worst = 0.0f;
			for (int i = 0; i < 90; ++i) {
				if (i == 3 || i == 33) ctrl.SoftReleasePins();
				root.pos.x = std::min(0.10f, 0.01f * (i + 1));
				pose = i < 4 ? stride : walkPose;
				cfg.walkStop.framesLeft = i < 4 ? -1.0f : std::max(0.0f, (32 - i) * 0.5f);
				ctrl.Apply(pose, left, right, root, { .contactL = 1, .contactR = 1, .deltaTime = dt, .cfg = &cfg });
				worst = std::max(worst, LengthXY(TransformPoint(root, ComputeLegFk(pose, right).footPos) - pin));
			}
			Check(worst < 0.01f && std::abs(TransformPoint(root, ComputeLegFk(pose, left).footPos).x - pin.x) < 0.05f,
				"Walk preserves world support across blend, short braking travel and idle");
			for (bool jump : { false, true }) {
				auto interrupted = ctrl;
				auto prev = ComputeLegFk(pose, right).footPos;
				float step = 0.0f;
				for (int i = 0; i < 25; ++i) {
					auto next = walkPose;
					if (jump) interrupted.ApplyAirborneRelease(next, left, right, root, dt);
					else interrupted.Apply(next, left, right, root, { .deltaTime = dt });
					const auto current = ComputeLegFk(next, right).footPos;
					step = std::max(step, LengthXY(current - prev));
					prev = current;
				}
				Check(interrupted.WalkSupport() < 0 && step < 0.035f && LengthXY(prev - ComputeLegFk(walkPose, right).footPos) < 0.002f,
					"An interrupted walk stance and jump release smoothly and fully");
			}
			ctrl.Reset();
			Check(ctrl.WalkSupport() < 0, "Reset forgets the walk plant");
		}

		// F7 055332 frames 223 and 578. Both restarts used the right leg
		// for support, even though the second was S after a half turn.
		struct RestartCase { float heading, x, y; };
		for (const auto& sample : { RestartCase{ 1.5351f, 0.0667f, 0.1567f }, RestartCase{ 4.6743f, 0.0246f, 0.1206f } }) {
			constexpr float dt = 1.0f / 67.0f;
			Transform root{};
			root.row0 = { std::cos(sample.heading), -std::sin(sample.heading), 0.0f };
			root.row1 = { std::sin(sample.heading), std::cos(sample.heading), 0.0f };
			FootLockController ctrl;
			FootLockController::Config cfg{};
			cfg.lockStrength = 0.0f;
			cfg.walkStop.track = true;
			for (int i = 0; i < 2; ++i) {
				auto stride = walkPose;
				stride[left.com].pos[2] -= 0.10f;
				SolveTwoBoneLeg(stride, right, { sample.x, sample.y + 0.10f, 0.12f });
				ctrl.Apply(stride, left, right, root, { .contactR = 1, .actualSpeedMps = 1.09f,
					.effectiveClipSpeedMps = 1.09f, .deltaTime = dt, .cfg = &cfg });
			}
			// Also cover a restart just before the authored contact marker.
			cfg.walkStop = { .hold = true, .framesLeft = 18.0f };
			root.pos = root.row1 * 0.10f;
			const auto anchor = TransformPoint(root, { sample.x, sample.y, 0.1154f });
			for (int i = 0; i < 60; ++i) {
				auto pose = walkPose;
				cfg.walkStop.framesLeft = std::max(sample.heading > 3.0f ? 2.0f : 0.0f, 18.0f - 0.5f * i);
				ctrl.Apply(pose, left, right, root, { .contactL = 1, .contactR = 1, .deltaTime = dt, .cfg = &cfg });
			}
			Check(ctrl.WalkSupport() == 1, "Right support established before the recorded restart");
			cfg.lockStrength = 1.0f;
			cfg.walkStop = { .resume = true };
			ctrl.SoftReleasePins();
			float drift = 0.0f;
			for (int i = 0; i <= 25; ++i) {
				const float t = dt * i;
				// The capsule moves about 16 cm in the first 0.31 seconds.
				root.pos = root.row1 * (0.10f + 1.65f * t * t);
				auto pose = walkPose;
				ctrl.Apply(pose, left, right, root, { .contactR = 1, .actualSpeedMps = 3.3f * t, .deltaTime = dt,
					.cfg = &cfg });
				drift = std::max(drift, LengthXY(TransformPoint(root, ComputeLegFk(pose, right).footPos) - anchor));
			}
			std::printf("  Right walk restart at %.2f rad: %.2f cm support drift\n", sample.heading, 100 * drift);
			Check(drift < 0.01f, "Right foot stays planted through the first step in both captured headings");
			for (bool jump : { false, true }) {
				auto interrupted = ctrl;
				auto pose = walkPose;
				for (int i = 0; i < 40; ++i) {
					pose = walkPose;
					if (jump) interrupted.ApplyAirborneRelease(pose, left, right, root, dt);
					else interrupted.Apply(pose, left, right, root, { .deltaTime = dt });
				}
				Check(LengthXY(ComputeLegFk(pose, right).footPos - ComputeLegFk(walkPose, right).footPos) < 0.003f,
					"Jumping or cancelling a restart clears its support correction");
			}
		}

		// The F7 jog stop left the planted ankle about 15 cm behind the clip.
		// Preserve that offset until lift, then absorb it as the clip steps back.
		for (int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.0f / hz;
			const auto anchor = ComputeLegFk(basePose, left).footPos;
			FootLockController ctrl;
			FootLockController::Config cfg{};
			cfg.lockStrength = 0.0f;
			cfg.stopSupport = 0;
			cfg.stopSupportStrength = 1.0f;
			cfg.stopPlantLocal = anchor;
			cfg.stopPlantLocal.y += 0.15f;
			cfg.stopReturnDistance = 0.15f;
			Transform actor{};
			auto pose = basePose;
			auto dbg = ctrl.Apply(pose, left, right, actor, { .contactL = 1.0f, .actualSpeedMps = 1.0f,
				.effectiveClipSpeedMps = 1.0f, .deltaTime = dt, .cfg = &cfg });
			Check(dbg.lockedL, "Acquire reachable braking foot");
			for (int i = 1; i <= hz / 2; ++i) {
				pose = basePose;
				actor.pos.y = std::min(0.15f, i * dt);
				const float speed = actor.pos.y < 0.15f ? 1.0f : 0.0f;
				ctrl.Apply(pose, left, right, actor, { .contactL = 1.0f, .contactR = 1.0f, .actualSpeedMps = speed,
					.effectiveClipSpeedMps = speed, .deltaTime = dt, .cfg = &cfg });
				const auto ankle = TransformPoint(actor, ComputeLegFk(pose, left).footPos);
				Check(LengthXY(ankle - anchor) < 0.001f, "Support stays planted as the trailing foot descends");
				Check(LengthXY(ComputeLegFk(pose, right).footPos - ComputeLegFk(basePose, right).footPos) < 0.001f,
					"Braking support does not drag the other foot");
			}
			for (int i = 0; i <= hz / 3; ++i) {
				const float progress = static_cast<float>(i) / (hz / 3);
				pose = basePose;
				pose[left.com].pos[1] -= 0.15f * progress;
				cfg.stopReturnDistance = 0.15f * (1.0f - progress);
				dbg = ctrl.Apply(pose, left, right, actor, { .contactR = 1.0f, .deltaTime = dt, .cfg = &cfg });
				const auto ankle = TransformPoint(actor, ComputeLegFk(pose, left).footPos);
				Check(!dbg.lockedL && !dbg.lockedR && LengthXY(ankle - anchor) < 0.002f,
					"Toe-off follows the authored return without a forward kick");
				if (i == 0) {
					auto interrupted = ctrl;
					interrupted.SoftReleasePins();
					FootLockController::Config idle{};
					idle.lockStrength = 0.0f;
					for (int j = 0; j < hz / 2; ++j) {
						pose = basePose;
						interrupted.Apply(pose, left, right, actor, { .contactR = 1.0f, .deltaTime = dt, .cfg = &idle });
					}
					Check(LengthXY(ComputeLegFk(pose, left).footPos - anchor) < 0.002f,
						"Interrupted stop releases the remaining correction without further clip samples");
				}
			}
		}

		// A steered sprint can turn the hips well away from the planted
		// ankle. Lift the heel while that correction is still large.
		{
			FootLockController ctrl;
			FootLockController::Config cfg{};
			cfg.pivotProjection = .6f;
			cfg.maxHorizontalDriftM = .85f;
			cfg.minStrideScale = cfg.maxStrideScale = 1.f;
			auto stride = basePose;
			stride[left.com].pos[2] -= .24f;
			Transform root{};
			Vec3 ankle{}, pin{};
			float peak = 0.f;
			for (int i = -25; i <= 30; ++i) {
				auto pose = stride;
				const float height = i < 0 ? .10f : i == 0 ? .15f : .18f;
				SolveTwoBoneLeg(pose, left, { -.10f, 0.f, height });
				root.pos.x = std::clamp(.40f + i * .02f, 0.f, .40f);
				ctrl.Apply(pose, left, right, root, { .contactL = i < 0 ? 1.f : 0.f, .actualSpeedMps = 5.f,
					.effectiveClipSpeedMps = 5.f, .deltaTime = .02f, .cfg = &cfg });
				const auto next = TransformPoint(root, ComputeLegFk(pose, left).footPos);
				if (i == -25) pin = next;
				if (i == -1) Check(LengthXY(next - pin) < .02f, "A loaded sprint foot holds its plant");
				if (i >= 0) peak = std::max(peak, LengthXY(next - ankle));
				ankle = next;
			}
			std::printf("  Pivot release peak %.2f cm at 50 Hz\n", peak * 100.f);
			Check(peak < .085f, "A distant pivot pin releases without a heel-off snap");
			Check(std::abs(ankle.x - .30f) < .01f, "The release converges to the authored swing");
		}

		// 2. FootLockController world-pin test: move capsule forward 18cm while contactL=1.0 ->
		// locked left ankle must stay pinned in world space within 1cm!
		{
			FootLockController ctrl;
			Transform actorWorld{};  // identity at origin
			Vec3 initialLockWorld{};

			for (int step = 0; step < 10; ++step) {
				auto pose = basePose;
				actorWorld.pos = { 0.0f, 0.020f * static_cast<float>(step), 0.0f };
				ctrl.Apply(pose, left, right, actorWorld, { .contactL = 1.0f, .actualSpeedMps = 1.5f,
					.effectiveClipSpeedMps = 1.5f, .deltaTime = 1.0f / 60.0f });
				const LegFkSnapshot fk = ComputeLegFk(pose, left);
				const Vec3 footW = TransformPoint(actorWorld, fk.footPos);
				if (step == 0) {
					initialLockWorld = footW;
				} else if (step >= 3) {
					// After 3 frames of lockAcquireRate=24/s, lock weight=1.0 -> pinned in world!
					const float drift = LengthXY(footW - initialLockWorld);
					if (step == 9) {
						std::printf("  Foot-lock drift after 18.0cm capsule move = %.2f cm\n", drift * 100.0f);
					}
					Check(drift < 0.025f, "Locked left foot stays pinned in world space during capsule travel");
				}
			}

			// 3. Tether auto-release test: move capsule past tether -> lock must auto-release AND
			// NEVER snap-repin on the next frame while contact stays 1.0!
			{
				FootLockController ctrl2;
				Transform aw{};
				Vec3 prevFoot{};
				for (int s = 0; s < 16; ++s) {
					auto pose = basePose;
					aw.pos = { 0.0f, 0.03f * static_cast<float>(s), 0.0f };  // reaches 0.45m (crosses 0.25m tether at s=9)
					const auto dbg = ctrl2.Apply(pose, left, right, aw, { .contactL = 1.0f, .actualSpeedMps = 3.0f,
						.effectiveClipSpeedMps = 3.0f, .deltaTime = 1.0f / 60.0f });
					const LegFkSnapshot fk = ComputeLegFk(pose, left);
					if (s > 0) {
						const float stepJump = LengthXY(fk.footPos - prevFoot);
						Check(stepJump < 0.08f, "Tether break decays smoothly with zero single-frame foot teleport");
					}
					if (s >= 10) {
						Check(!dbg.lockedL, "Broken tether stays unlocked until foot lifts (no instant re-pin)");
					}
					prevFoot = fk.footPos;
				}
				// Now simulate foot lift (contact=0) then fresh plant (contact=1): must acquire cleanly!
				for (int s = 0; s < 8; ++s) {
					auto pose = basePose;
					ctrl2.Apply(pose, left, right, aw, { .actualSpeedMps = 3.0f, .effectiveClipSpeedMps = 3.0f,
						.deltaTime = 1.0f / 60.0f });
				}
				auto pose = basePose;
				const auto dbgRe = ctrl2.Apply(pose, left, right, aw, { .contactL = 1.0f, .actualSpeedMps = 3.0f,
					.effectiveClipSpeedMps = 3.0f, .deltaTime = 1.0f / 60.0f });
				Check(dbgRe.lockedL, "Foot cleanly acquires a new pin after lifting into swing");
			}

			// 4. OffsetRootBoneController sign & decoupling test:
			//    Left-turning clip (rootYawRate = +3.0 rad/s CCW -> -3.0 rad/s CW) while capsule stays fixed
			//    must rotate visual facing LEFT (negative CW offset); absorbing a sudden capsule CW spin
			//    must keep visual world heading stable!
			{
				OffsetRootBoneController orb;
				orb.SyncCapsuleHeading(0.0f);
				const float off1 = orb.Update(0.0f, /*clipYawRateCcw=*/3.0f, 1.0f, OffsetRootMode::kAccumulate, true, 1.0f / 60.0f);
				Check(off1 < -0.02f, "OffsetRootBone left-turn clipYawRate (+CCW) shifts visual heading LEFT (-CW)");

				// Sudden +0.30 rad CW capsule turn with 0 clip yaw -> Accumulate absorbs capsule spin!
				OffsetRootBoneController orb2;
				orb2.SyncCapsuleHeading(0.0f);
				const float off2 = orb2.Update(0.30f, 0.0f, 1.0f, OffsetRootMode::kAccumulate, true, 1.0f / 60.0f);
				Check(off2 < -0.25f && off2 > -0.32f, "OffsetRootBone Accumulate absorbs sudden capsule spin");

				// Cruise Interpolate mode decays offset cleanly back to 0 over 1.0s.
				float offCur = off2;
				for (int s = 0; s < 60; ++s) {
					offCur = orb2.Update(0.30f, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false, 1.0f / 60.0f);
				}
				Check(std::abs(offCur) < 0.02f, "OffsetRootBone Interpolate decays visual yaw offset smoothly to 0");

				// Continuous mouse-steered turning in cruise Interpolate mode must inject ZERO artificial drag!
				OffsetRootBoneController orbCruise;
				orbCruise.SyncCapsuleHeading(0.0f);
				float hCruise = 0.0f;
				float maxCruiseLag = 0.0f;
				for (int s = 0; s < 60; ++s) {
					hCruise += 2.62f / 60.0f;  // 150 deg/s continuous mouse sweep
					const float off = orbCruise.Update(hCruise, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false, 1.0f / 60.0f);
					maxCruiseLag = std::max(maxCruiseLag, std::abs(off));
				}
				Check(maxCruiseLag < 1e-4f, "OffsetRootBone Interpolate injects zero artificial yaw lag during mouse-steered cruise");

				// 4a-bis. SoftClampKnee C1 continuity regression test: crossing the 0.75*limit knee
				//         during fast 180-deg yaw or XY accumulation must NEVER snap backward!
				{
					// Direct math check: exact identity at knee and strictly monotonic with slope <= 1 past knee.
					const float limit = 1.35f;
					const float knee = limit * 0.75f;
					Check(std::abs(OSF::Locomotion::Math::SoftClampKnee(knee, knee, limit) - knee) < 1e-6f,
						"SoftClampKnee is exact identity at knee boundary");
					float prev = OSF::Locomotion::Math::SoftClampKnee(knee - 0.05f, knee, limit);
					float maxStepRatio = 0.0f;
					for (int i = 1; i <= 200; ++i) {
						const float x = (knee - 0.05f) + 0.005f * static_cast<float>(i);
						const float y = OSF::Locomotion::Math::SoftClampKnee(x, knee, limit);
						Check(y >= prev - 1e-7f, "SoftClampKnee is strictly monotonic across knee (zero backward snap)");
						maxStepRatio = std::max(maxStepRatio, (y - prev) / 0.005f);
						prev = y;
					}
					Check(maxStepRatio <= 1.001f && prev < limit,
						"SoftClampKnee has C1 slope <= 1 and asymptotically respects limit");

					// Live OffsetRootBone yaw ramp across 58 deg knee (Sprint_Turn_180 apex regression):
					OffsetRootBoneController orbYawKnee;
					orbYawKnee.SyncCapsuleHeading(0.0f);
					float hRamp = 0.0f;
					float prevOff = 0.0f;
					float worstBackSnapDeg = 0.0f;
					constexpr float dt = 1.0f / 60.0f;
					for (int s = 0; s < 30; ++s) {
						hRamp += 7.6f * dt;  // Sprint_Turn_180 exitTurnRateRadS
						const float off = orbYawKnee.Update(hRamp, 0.0f, 1.0f, OffsetRootMode::kAccumulate, true, dt);
						// Offset grows strictly negative (-CW lag); a backward snap would make off > prevOff!
						if (s > 0 && off > prevOff) {
							worstBackSnapDeg = std::max(worstBackSnapDeg, (off - prevOff) * 57.29578f);
						}
						prevOff = off;
					}
					std::printf("  OffsetRootBone yaw knee crossing: peak=%.1f deg, worstBackSnap=%.4f deg\n",
						std::abs(prevOff) * 57.29578f, worstBackSnapDeg);
					Check(std::abs(prevOff) > 1.05f && std::abs(prevOff) <= 1.351f,
						"OffsetRootBone yaw ramps smoothly past 58 deg knee within 77 deg limit");
					Check(worstBackSnapDeg < 0.01f,
						"OffsetRootBone yaw has ZERO backward snap when crossing 0.75*limit knee");

					// Live OffsetRootBone XY ramp across 16.5 cm knee:
					OffsetRootBoneController orbPosKnee;
					orbPosKnee.SyncCapsulePosition(0.0f, 0.0f);
					float yRamp = 0.0f;
					float prevMag = 0.0f;
					float worstPosBackSnapMm = 0.0f;
					for (int s = 0; s < 25; ++s) {
						yRamp += 6.5f * dt;  // Sprint surge vs 2.0 m/s clip
						const float mag = orbPosKnee.UpdateTranslation(0.0f, yRamp, 2.0f, 1.0f, OffsetRootMode::kAccumulate, true, dt);
						if (s > 0 && mag < prevMag) {
							worstPosBackSnapMm = std::max(worstPosBackSnapMm, (prevMag - mag) * 1000.0f);
						}
						prevMag = mag;
					}
					std::printf("  OffsetRootBone XY knee crossing: peak=%.1f cm, worstBackSnap=%.4f mm\n",
						prevMag * 100.0f, worstPosBackSnapMm);
					Check(prevMag > 0.17f && prevMag <= 0.221f,
						"OffsetRootBone XY ramps smoothly past 16.5 cm knee within 22 cm limit");
					Check(worstPosBackSnapMm < 0.05f,
						"OffsetRootBone XY has ZERO backward snap when crossing 0.75*limit knee");
				}

				// 4b. OffsetRootBoneController XY translation decoupling tests:
				//     - Absorbs capsule-vs-clip speed surge into bounded backward root offset
				//     - Decays critically-damped to 0.000 m with zero overshoot in Interpolate mode
				//     - Converts world XY offset cleanly into rotated actor-local COM coordinates
				//     - Wall safety: blocked capsule (capDist == 0) never pushes mesh forward into wall!
				//     - Teleport safety: > 2 m jump zeroes offset immediately.
				{
					OffsetRootBoneController orbPos;
					orbPos.SyncCapsulePosition(0.0f, 0.0f);
					constexpr float dt = 1.0f / 60.0f;
					float y = 0.0f;
					float peakLagM = 0.0f;
					// Capsule surges at 5.0 m/s while clip runs at 3.5 m/s over 0.25s -> lags behind (-Y), bounded <= 22 cm!
					for (int s = 0; s < 15; ++s) {
						y += 5.0f * dt;
						const float mag = orbPos.UpdateTranslation(0.0f, y, 3.5f, 1.0f, OffsetRootMode::kAccumulate, true, dt);
						peakLagM = std::max(peakLagM, mag);
						Check(mag <= 0.225f, "OffsetRootBone XY translation stays softly bounded within 22 cm");
					}
					Check(orbPos.WorldPosOffsetY() < -0.05f && std::abs(orbPos.WorldPosOffsetX()) < 1e-4f,
						"OffsetRootBone XY absorbs capsule forward surge into backward (-Y) root lag");

					// World-to-local rotation invariance: a South (-Y) world offset when facing East (+pi/2)
					// must shift COM along actor-local +X (right) with zero forward (+Y) shift!
					auto poseEast = basePose;
					const float comX0 = poseEast[static_cast<std::size_t>(byName["com"])].pos[0];
					const float comY0 = poseEast[static_cast<std::size_t>(byName["com"])].pos[1];
					const float southOff = orbPos.WorldPosOffsetY();
					orbPos.ApplyTranslationToPose(poseEast, byName["com"], 1.5707963f);
					const float dComX = poseEast[static_cast<std::size_t>(byName["com"])].pos[0] - comX0;
					const float dComY = poseEast[static_cast<std::size_t>(byName["com"])].pos[1] - comY0;
					Check(std::abs(dComX - (-southOff)) < 1e-3f && std::abs(dComY) < 1e-3f,
						"ApplyTranslationToPose rotates world XY offset into Starfield actor-local COM frame");

					// Cruise Interpolate mode: critically-damped decay back to 0.000 m with zero overshoot!
					float maxOvershootY = 0.0f;
					for (int s = 0; s < 60; ++s) {
						y += 4.25f * dt;
						(void)orbPos.UpdateTranslation(0.0f, y, 4.25f, 1.0f, OffsetRootMode::kInterpolate, false, dt);
						maxOvershootY = std::max(maxOvershootY, orbPos.WorldPosOffsetY());
					}
					std::printf("  OffsetRootBone XY: peakLag=%.1f cm, endMag=%.2f mm, maxOvershoot=%.2f mm\n",
						peakLagM * 100.0f, orbPos.PosOffsetMagnitude() * 1000.0f, maxOvershootY * 1000.0f);
					Check(maxOvershootY < 0.001f, "OffsetRootBone XY decays critically damped with zero overshoot");
					Check(orbPos.PosOffsetMagnitude() < 0.002f, "OffsetRootBone XY settles cleanly to 0 in cruise Interpolate");

					// Wall safety: capsule pinned at (0, 0) while clip runs at 4.25 m/s -> 0.000 m wall push!
					OffsetRootBoneController orbWall;
					orbWall.SyncCapsulePosition(0.0f, 0.0f);
					for (int s = 0; s < 15; ++s) {
						const float mag = orbWall.UpdateTranslation(0.0f, 0.0f, 4.25f, 1.0f, OffsetRootMode::kAccumulate, true, dt);
						Check(mag < 1e-5f, "OffsetRootBone XY never pushes mesh forward when capsule is blocked against a wall");
					}

					// Teleport safety: > 2 m jump resets offset cleanly to 0!
					OffsetRootBoneController orbTp;
					orbTp.SyncCapsulePosition(0.0f, 0.0f);
					(void)orbTp.UpdateTranslation(0.0f, 0.10f, 0.0f, 1.0f, OffsetRootMode::kAccumulate, true, dt);
					Check(orbTp.PosOffsetMagnitude() > 0.05f, "Pre-teleport offset populated");
					const float afterTp = orbTp.UpdateTranslation(0.0f, 10.0f, 4.0f, 1.0f, OffsetRootMode::kAccumulate, true, dt);
					Check(afterTp < 1e-5f, "OffsetRootBone XY resets immediately on > 2 m teleport");

					// 4c. Dynamic UE 5.8 Idle/Stop OffsetRootBone half-life & smooth limit contraction:
					//     Settling in Idle/Stop mode must pull both XY offset and yaw offset back to capsule
					//     center briskly with zero overshoot and zero 1-frame snap when exiting wide limit.
					OffsetRootBoneController orbMoving, orbIdleStop;
					OffsetRootBoneController::Config smoothOrb{};
					smoothOrb.accumulateHalfLifeSec = 0.30f;
					smoothOrb.interpolateHalfLifeSec = 0.15f;
					smoothOrb.idleHalfLifeSec = 0.11f;
					smoothOrb.posAccumulateHalfLifeSec = 0.16f;
					smoothOrb.posInterpolateHalfLifeSec = 0.11f;
					smoothOrb.posIdleStopHalfLifeSec = 0.10f;
					orbMoving.SyncCapsulePosition(0.0f, 0.0f);
					orbIdleStop.SyncCapsulePosition(0.0f, 0.0f);
					orbMoving.SyncCapsuleHeading(0.0f);
					orbIdleStop.SyncCapsuleHeading(0.0f);

					// Build identical ~16 cm lag + ~30 deg yaw offset during a sharp deceleration.
					float yBuild = 0.0f;
					for (int s = 0; s < 14; ++s) {
						yBuild += 1.40f * dt;
						(void)orbMoving.UpdateTranslation(0.0f, yBuild, 0.0f, 1.0f, OffsetRootMode::kAccumulate, true, dt, smoothOrb, false);
						(void)orbIdleStop.UpdateTranslation(0.0f, yBuild, 0.0f, 1.0f, OffsetRootMode::kAccumulate, true, dt, smoothOrb, false);
						const float h = 0.04f * static_cast<float>(s + 1);
						(void)orbMoving.Update(h, 0.0f, 1.0f, OffsetRootMode::kAccumulate, true, dt, smoothOrb, false);
						(void)orbIdleStop.Update(h, 0.0f, 1.0f, OffsetRootMode::kAccumulate, true, dt, smoothOrb, false);
					}
					const float startPos = orbIdleStop.PosOffsetMagnitude();
					const float startYaw = std::abs(orbIdleStop.VisualYawOffsetCw());
					Check(startPos > 0.12f && startYaw > 0.30f, "Dynamic half-life test builds initial XY & yaw offset");

					// Transition out of wide-limit turn/stop into Idle/Stop settle vs moving cruise Interpolate.
					// Verify ZERO 1-frame snap (> 2.5 cm single-frame jump) on the wide -> idle limit drop!
					float prevIdlePos = startPos;
					float worstSingleFrameDrop = 0.0f;
					const float holdH = 0.04f * 14.0f;
					for (int s = 0; s < 15; ++s) { // 0.25 s settle window
						(void)orbMoving.UpdateTranslation(0.0f, yBuild, 0.0f, 1.0f, OffsetRootMode::kAccumulate, false, dt, smoothOrb, false);
						const float curIdlePos = orbIdleStop.UpdateTranslation(0.0f, yBuild, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false, dt, smoothOrb, true);
						worstSingleFrameDrop = std::max(worstSingleFrameDrop, prevIdlePos - curIdlePos);
						prevIdlePos = curIdlePos;
						(void)orbMoving.Update(holdH, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false, dt, smoothOrb, false);
						(void)orbIdleStop.Update(holdH, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false, dt, smoothOrb, true);
					}
					std::printf("  Dynamic Idle/Stop OffsetRoot @0.25s: posIdle=%.1fmm vs posMov=%.1fmm (max1fDrop=%.1fmm) | yawIdle=%.1fd vs yawMov=%.1fd\n",
						orbIdleStop.PosOffsetMagnitude() * 1000.0f, orbMoving.PosOffsetMagnitude() * 1000.0f,
						worstSingleFrameDrop * 1000.0f,
						std::abs(orbIdleStop.VisualYawOffsetCw()) * 57.29578f,
						std::abs(orbMoving.VisualYawOffsetCw()) * 57.29578f);
					Check(orbIdleStop.PosOffsetMagnitude() < orbMoving.PosOffsetMagnitude() * 0.55f,
						"Idle/Stop OffsetRootBone XY settles much faster toward capsule center than moving accumulate");
					Check(orbIdleStop.PosOffsetMagnitude() < 0.030f,
						"Idle/Stop OffsetRootBone XY settles within 3 cm after 0.25s");
					Check(worstSingleFrameDrop < 0.025f,
						"Smooth limit contraction prevents 1-frame snap when exiting wide limit into Idle/Stop");
					Check(std::abs(orbIdleStop.VisualYawOffsetCw()) < std::abs(orbMoving.VisualYawOffsetCw()) * 0.85f,
						"Idle/Stop OffsetRootBone yaw settles faster via idleHalfLifeSec than cruise interpolateHalfLifeSec");
				}
			}

			// 5. OrientationWarper actor-space +Z spine counter-rotation test on real Starfield rig:
			//    Moving +30 deg right of visual facing while clip moves straight forward (+Y) must warp COM
			//    right (+CW) while counter-rotating C_Chest back toward original world facing!
			{
				const SpineChainIndices spine{
					byName["com"], byName["c_hips"],
					{ byName["c_spine"], byName["c_spine1"], byName["c_spine2"], byName["c_chest"] }
				};
				Check(spine.Valid(), "Spine chain resolves on Starfield 97-bone skeleton");

				// True Starfield FK for chest: COM -> C_Spine -> C_Spine1 -> C_Spine2 -> C_Chest (NOT C_Hips!).
				auto computeChestFwd = [&](const std::vector<InertialPoseJoint>& p) {
					float w[4];
					for (int k = 0; k < 4; ++k) w[k] = p[static_cast<std::size_t>(spine.com)].rot[k];
					for (int idx : spine.spine) {
						OSF::Locomotion::Math::QuatMul(w, p[static_cast<std::size_t>(idx)].rot, w);
					}
					return OSF::Locomotion::RigMath::QuatRotate(w, { 0.0f, 1.0f, 0.0f });
				};

				const Vec3 beforeChestF = computeChestFwd(basePose);
				const float beforeChestYaw = std::atan2(beforeChestF.x, beforeChestF.y);
				OrientationWarper ow;
				auto pose = basePose;
				const float velAngle = 0.52f;  // ~30 deg right of +Y
				float warpCw = 0.0f;
				for (int s = 0; s < 30; ++s) {
					pose = basePose;
					warpCw = ow.UpdateAndApply(pose, spine, std::sin(velAngle) * 4.5f, std::cos(velAngle) * 4.5f,
						/*visualHeading=*/0.0f, /*clipDisp=*/0.0f, 0.75f, 1.0f, 1.0f / 60.0f);
				}
				const Vec3 afterChestF = computeChestFwd(pose);
				const float afterChestYaw = std::atan2(afterChestF.x, afterChestF.y);
				const float chestDelta = std::abs(OSF::Locomotion::Math::WrapPi(afterChestYaw - beforeChestYaw));
				const float chestPitchDelta = std::abs(afterChestF.z - beforeChestF.z);
				std::printf("  OrientationWarp: warpCw=%.1f deg, chestResidual=%.1f deg, chestPitchErr=%.4f\n",
					warpCw * 57.29578f, chestDelta * 57.29578f, chestPitchDelta);
				Check(warpCw > 0.38f && warpCw <= 0.45f, "OrientationWarper warps lower body cleanly within tightened 25 deg cap");
				Check(chestDelta < warpCw * 0.35f, "OrientationWarper counter-rotates Starfield spine chain cleanly in actor +Z");
				Check(chestPitchDelta < 0.02f, "OrientationWarper pure +Z counter-rotation introduces zero forward/back torso pitch");

				// 5b. UE 5.8 Per-Slot BlendStack OrientationWarping (SoA) & Independent PlayRate tests:
				//     (i)  ApplyOrientationWarpToSoa matches AoS ApplyWarpAngleToPose bit-for-bit across all 97 joints.
				//     (ii) Pre-blend OrientationWarp + post-blend OffsetRootBone commutes identically with reverse order.
				//     (iii) Opposing crossfade (enable_warping=0 vs 1) keeps unwarped slot at 0 deg while warping moving slot.
				//     (iv) Fading-out BlendStack slots update their own playRate independently rather than freezing.
				{
					auto soaWarped = soa;
					ApplyOrientationWarpToSoa(soaWarped, lib.NumJoints(), spine, warpCw);
					std::vector<InertialPoseJoint> fromSoa;
					UnpackSoaToAoS(soaWarped, lib.NumJoints(), fromSoa);

					auto fromAos = basePose;
					OrientationWarper::ApplyWarpAngleToPose(fromAos, spine, warpCw);

					// The legs keep the same actor-space alignment when a camera
					// sweep leaves torso rotation entirely to the facing spring.
					auto steering = soa;
					ApplySteeringWarpToSoa(steering, lib.NumJoints(), spine, warpCw, warpCw);
					std::vector<InertialPoseJoint> pan;
					UnpackSoaToAoS(steering, lib.NumJoints(), pan);
					float expected[4], actual[4];
					OSF::Locomotion::Math::QuatMul(fromAos[spine.com].rot, fromAos[spine.hips].rot, expected);
					OSF::Locomotion::Math::QuatMul(pan[spine.com].rot, pan[spine.hips].rot, actual);
					float error = 0.0f;
					for (int j = 0; j < 4; ++j)
						error = std::max(error, std::abs(actual[j] - expected[j]));
					Check(error < 1e-4f && Length(computeChestFwd(pan) - beforeChestF) < 1e-4f,
						"Camera steering turns the legs to travel without turning the chest twice");

					float maxPosErr = 0.0f;
					float maxRotErr = 0.0f;
					for (std::size_t j = 0; j < fromAos.size(); ++j) {
						for (int k = 0; k < 3; ++k) {
							maxPosErr = std::max(maxPosErr, std::abs(fromSoa[j].pos[k] - fromAos[j].pos[k]));
						}
						const float dot = std::abs(
							fromSoa[j].rot[0] * fromAos[j].rot[0] + fromSoa[j].rot[1] * fromAos[j].rot[1] +
							fromSoa[j].rot[2] * fromAos[j].rot[2] + fromSoa[j].rot[3] * fromAos[j].rot[3]);
						maxRotErr = std::max(maxRotErr, 1.0f - std::min(1.0f, dot));
					}
					Check(maxPosErr < 1e-5f && maxRotErr < 1e-5f,
						"ApplyOrientationWarpToSoa matches AoS ApplyWarpAngleToPose identically across all 97 joints");

					// Commutativity: (OrientWarp then OffsetRoot) == (OffsetRoot then OrientWarp).
					OffsetRootBoneController orbA, orbB;
					orbA.SyncCapsuleHeading(0.0f);
					orbB.SyncCapsuleHeading(0.0f);
					(void)orbA.Update(0.45f, 0.0f, 1.0f, OffsetRootMode::kAccumulate, true, 1.0f / 60.0f);
					(void)orbB.Update(0.45f, 0.0f, 1.0f, OffsetRootMode::kAccumulate, true, 1.0f / 60.0f);

					auto poseOrderAB = basePose;
					orbA.ApplyToPose(poseOrderAB, spine.com);
					OrientationWarper::ApplyWarpAngleToPose(poseOrderAB, spine, warpCw);

					auto poseOrderBA = basePose;
					OrientationWarper::ApplyWarpAngleToPose(poseOrderBA, spine, warpCw);
					orbB.ApplyToPose(poseOrderBA, spine.com);

					const Vec3 chestAB = computeChestFwd(poseOrderAB);
					const Vec3 chestBA = computeChestFwd(poseOrderBA);
					const float commChestErr = Length(chestAB - chestBA);
					const float commComPosErr = Length(
						Vec3{ poseOrderAB[spine.com].pos[0] - poseOrderBA[spine.com].pos[0],
						      poseOrderAB[spine.com].pos[1] - poseOrderBA[spine.com].pos[1],
						      poseOrderAB[spine.com].pos[2] - poseOrderBA[spine.com].pos[2] });
					Check(commChestErr < 1e-4f && commComPosErr < 1e-5f,
						"Pre-blend OrientationWarper + post-blend OffsetRootBone commutes identically with reverse order");

					// Opposing crossfade: slot 0 = Reface_Start (enable_warping=0) fading out @ w=0.5,
					// slot 1 = Run_Loop_F (enable_warping=1) fading in @ w=0.5.
					BlendStack bs;
					bs.PushClip(/*refaceStart=*/0, 0.10f, false, 1.0f, 1.12f, 0.20f, 0.0f);
					const float runTargetWarp = OrientationWarper::ComputeTargetWarpCw(
						std::sin(velAngle) * 4.5f, std::cos(velAngle) * 4.5f, 0.0f, 0.0f, 0.75f, 1.0f);
					bs.PushClip(/*runLoop=*/1, 0.00f, true, 1.0f, 0.80f, 0.20f, runTargetWarp);

					// Advance 0.10s (exact midpoint of 0.20s crossfade) with independent per-slot playRates!
					const float dt = 1.0f / 60.0f;
					for (int s = 0; s < 6; ++s) {
						bs.AdvanceSlots(dt);
						auto& sl = bs.MutableSlots();
						for (std::size_t idx = 0; idx < BlendStack::kMaxSlots; ++idx) {
							if (!sl[idx].active) continue;
							if (sl[idx].clipIndex == 0) {
								// Fading-out clip decelerates its own rate toward 0.72x & stays unwarped (0 deg).
								bs.UpdateSlotPlayRate(idx, 0.72f, dt, 0.05f);
								(void)OrientationWarper::StepWarpAngle(sl[idx].orientWarpCw,
									std::sin(velAngle) * 4.5f, std::cos(velAngle) * 4.5f, 0.0f, 0.5f, 0.5f, 0.0f, dt);
							} else {
								// Primary Run_Loop tracks its own 1.08x rate & maintains its aligned target warp.
								bs.UpdateSlotPlayRate(idx, 1.08f, dt, 0.05f);
								(void)OrientationWarper::StepWarpAngle(sl[idx].orientWarpCw,
									std::sin(velAngle) * 4.5f, std::cos(velAngle) * 4.5f, 0.0f, 0.0f, 0.75f, 1.0f, dt);
							}
						}
					}
					const auto& slConst = bs.Slots();
					float fadingRate = 0.0f, primaryRate = 0.0f, fadingWarp = 99.0f, primaryWarp = 0.0f;
					for (const auto& s : slConst) {
						if (!s.active) continue;
						if (s.clipIndex == 0) { fadingRate = s.playRate; fadingWarp = s.orientWarpCw; }
						if (s.clipIndex == 1) { primaryRate = s.playRate; primaryWarp = s.orientWarpCw; }
					}
					std::printf("  Per-slot BlendStack @mid-fade: fadingRate=%.2fx (warp=%.1fd) | primaryRate=%.2fx (warp=%.1fd) | soaErr=%.5f\n",
						fadingRate, fadingWarp * 57.29578f, primaryRate, primaryWarp * 57.29578f, maxPosErr);
					Check(fadingRate < 0.88f && primaryRate > 0.96f,
						"Fading-out and primary BlendStack slots track independent playRates (no frozen fading rate)");
					Check(std::abs(fadingWarp) < 1e-4f && primaryWarp > 0.38f,
						"Per-slot OrientationWarper keeps enable_warping=0 slot at 0 deg while aligning Run_Loop slot");
				}
			}

			// 6. Unlocked mid-air swing leg preservation + calibrated 1.00x strideScale test:
			//    At calibrated 4.25 m/s jog (clip*rate = 4.25 m/s -> 1.00x stride), unlocked mid-air swing
			//    legs must remain 100% pure untouched GASP FK with ZERO 2-bone knee straightening!
			{
				FootLockController ctrl3;
				Transform aw{};
				auto pose = basePose;
				const LegFkSnapshot beforeL = ComputeLegFk(pose, left);
				const auto dbg = ctrl3.Apply(pose, left, right, aw, { .actualSpeedMps = 4.25f,
					.effectiveClipSpeedMps = 4.25f, .deltaTime = 1.0f / 60.0f });
				const LegFkSnapshot afterL = ComputeLegFk(pose, left);
				const float swingDelta = Length(afterL.footPos - beforeL.footPos);
				std::printf("  Calibrated jog (4.25 vs 4.25 m/s) -> strideScale=%.3fx, swingDelta=%.4f mm\n",
					dbg.strideScale, swingDelta * 1000.0f);
				Check(std::abs(dbg.strideScale - 1.0f) < 0.01f, "Calibrated SmoothMover jog runs at exact 1.00x strideScale");
				Check(swingDelta < 1e-4f, "Unlocked mid-air swing leg stays 100% pure untouched GASP FK");

				// 6b. No world-pin rubber-band after toe-off: pin left foot, step forward 6 cm, unlock
				//     (contact=0), then run forward at 4.25 m/s -> offset from base FK must shrink
				//     strictly monotonically to 0 (NEVER get dragged backward toward the receding world pin!).
				FootLockController ctrlRel;
				Transform awRel{};
				for (int s = 0; s < 4; ++s) {
					auto p = basePose;
					awRel.pos = { 0.0f, 0.02f * static_cast<float>(s), 0.0f };
					ctrlRel.Apply(p, left, right, awRel, { .contactL = 1.0f, .actualSpeedMps = 4.25f,
						.effectiveClipSpeedMps = 4.25f, .deltaTime = 1.0f / 60.0f });
				}
				float prevOff = 999.0f;
				for (int s = 4; s < 14; ++s) {
					auto p = basePose;
					awRel.pos = { 0.0f, 0.06f + 0.071f * static_cast<float>(s - 3), 0.0f };  // 4.25 m/s!
					ctrlRel.Apply(p, left, right, awRel, { .actualSpeedMps = 4.25f, .effectiveClipSpeedMps = 4.25f,
						.deltaTime = 1.0f / 60.0f });
					const LegFkSnapshot fkNow = ComputeLegFk(p, left);
					const float off = LengthXY(fkNow.footPos - beforeL.footPos);
					Check(off <= prevOff + 1e-4f, "Unlocked running foot decays strictly monotonically (zero receding-pin rubber-band)");
					prevOff = off;
				}
				std::printf("  Toe-off actor-local release residual after 167ms @ 4.25 m/s = %.2f mm\n", prevOff * 1000.0f);
				Check(prevOff < 0.005f, "Unlocked running foot settles cleanly back to pure FK within ~150 ms");

				// 6c. Low-speed Stride Warping compression (A/D spam / wall-blocked):
				//     When actual capsule speed (0.20 m/s) is far below clip speed (2.50 m/s),
				//     strideScale must compress cleanly toward minStrideScale (0.35x), NOT revert to 1.00x!
				FootLockController ctrlLowSpd;
				Transform awLow{};
				FootLockController::DebugState dbgLow{};
				for (int s = 0; s < 30; ++s) {
					auto p = basePose;
					dbgLow = ctrlLowSpd.Apply(p, left, right, awLow, { .actualSpeedMps = 0.20f,
						.effectiveClipSpeedMps = 2.50f, .deltaTime = 1.0f / 60.0f });
				}
				std::printf("  Low-speed stride compression (0.20 vs 2.50 m/s) -> strideScale=%.3fx\n", dbgLow.strideScale);
				Check(dbgLow.strideScale < 0.45f, "Low-speed mismatch compresses horizontal stride cleanly (< 0.45x instead of 1.00x)");
			}

			// 7. BlendStack live multi-clip crossfade test: outgoing clip keeps advancing while fading!
			{
				BlendStack bs;
				bs.PushClip(0, 0.0f, true, 2.0f, 1.0f, 0.20f);
				Check(bs.ActiveCount() == 1, "BlendStack has 1 active slot after initial push");
				bs.AdvanceSlots(0.10f);
				bs.PushClip(1, 0.5f, false, 1.5f, 1.0f, 0.20f);
				Check(bs.ActiveCount() == 2, "BlendStack holds outgoing + incoming slots concurrently");
				bs.AdvanceSlots(0.10f);  // midpoint u=0.5 -> both slots at ~0.5 weight AND clip 0 kept advancing to 0.20s!
				float wSum = 0.0f;
				float tClip0 = -1.0f;
				for (const auto& s : bs.Slots()) {
					if (!s.active) continue;
					wSum += s.weight;
					if (s.clipIndex == 0) tClip0 = s.localTimeSec;
				}
				Check(std::abs(wSum - 1.0f) < 1e-4f, "BlendStack weights remain normalized to 1.0");
				Check(std::abs(tClip0 - 0.20f) < 1e-3f, "BlendStack outgoing clip continues advancing while fading out");
				bs.AdvanceSlots(0.12f);  // past 0.20s blendDuration -> old slot cleanly pruned
				Check(bs.ActiveCount() == 1 && bs.PrimarySlot()->clipIndex == 1, "BlendStack prunes faded-out clip cleanly");
			}

			// 8. AdditiveLeanAndLookController real-FK axis verification on Starfield rig:
			//    Verify look-ahead rotates C_Head purely in horizontal yaw (NOT pitching chin up/down!)
			//    and banking tilts C_Chest INTO the turn (+X on right turn, NOT backwards!).
			{
				const UpperBodyChainIndices ub{
					byName["com"], byName["c_hips"],
					{ byName["c_spine"], byName["c_spine1"], byName["c_spine2"], byName["c_chest"] },
					{ byName["c_neck"], byName["c_neck1"], byName["c_head"] }
				};
				auto evalUpperFk = [&](const std::vector<InertialPoseJoint>& p, Vec3& outChestUp, Vec3& outHeadFwd, Vec3& outHeadUp) {
					float w[4];
					for (int k = 0; k < 4; ++k) w[k] = p[static_cast<std::size_t>(ub.com)].rot[k];
					for (int idx : ub.spine) OSF::Locomotion::Math::QuatMul(w, p[static_cast<std::size_t>(idx)].rot, w);
					outChestUp = OSF::Locomotion::RigMath::QuatRotate(w, { 1.0f, 0.0f, 0.0f });  // Starfield bone local +X = up along spine
					for (int idx : ub.head) OSF::Locomotion::Math::QuatMul(w, p[static_cast<std::size_t>(idx)].rot, w);
					outHeadFwd = OSF::Locomotion::RigMath::QuatRotate(w, { 0.0f, 1.0f, 0.0f });  // C_Head local +Y = forward gaze
					outHeadUp = OSF::Locomotion::RigMath::QuatRotate(w, { 1.0f, 0.0f, 0.0f });   // C_Head local +X = up
				};

				Vec3 baseChestUp{}, baseHeadFwd{}, baseHeadUp{};
				evalUpperFk(basePose, baseChestUp, baseHeadFwd, baseHeadUp);
				const float baseHeadYaw = std::atan2(baseHeadFwd.x, baseHeadFwd.y);
				const float baseHeadPitch = std::asin(std::clamp(baseHeadFwd.z, -1.0f, 1.0f));

				// 8a. Standing idle with camera +60 deg right -> head MUST yaw right with near-zero pitch/roll!
				{
					AdditiveLeanAndLookController llIdle;
					auto p = basePose;
					for (int s = 0; s < 40; ++s) {
						p = basePose;
						llIdle.UpdateAndApply(p, ub, 0.0f, 0.0f, 0.0f, 1.05f, 0.0f, 0.0f, false, 1.0f / 60.0f);
					}
					Vec3 cUp{}, hFwd{}, hUp{};
					evalUpperFk(p, cUp, hFwd, hUp);
					const float dYawDeg = OSF::Locomotion::Math::WrapPi(std::atan2(hFwd.x, hFwd.y) - baseHeadYaw) * 57.29578f;
					const float dPitchDeg = std::abs(std::asin(std::clamp(hFwd.z, -1.0f, 1.0f)) - baseHeadPitch) * 57.29578f;
					const float hYaw = std::atan2(hFwd.x, hFwd.y);
					const float baseRollRad = std::asin(std::clamp(baseHeadUp.x * std::cos(baseHeadYaw) - baseHeadUp.y * std::sin(baseHeadYaw), -1.0f, 1.0f));
					const float curRollRad = std::asin(std::clamp(hUp.x * std::cos(hYaw) - hUp.y * std::sin(hYaw), -1.0f, 1.0f));
					const float dRollDeg = std::abs(curRollRad - baseRollRad) * 57.29578f;
					std::printf("  Idle glance (+60d cam): head dYaw=%+.1f deg, dPitch=%.2f deg, dRoll=%.2f deg\n",
						dYawDeg, dPitchDeg, dRollDeg);
					Check(dYawDeg > 20.0f && dYawDeg < 32.0f, "Idle glance turns C_Head horizontally RIGHT (+yaw)");
					Check(dPitchDeg < 2.0f, "Idle glance keeps C_Head pitch level (zero neck pitch corruption!)");
					Check(dRollDeg < 2.5f, "Idle glance keeps C_Head upright (zero sideways neck twist!)");
				}

				// 8b. Carving a right turn (+2.5 rad/s CW) at 4.25 m/s -> torso banks RIGHT (+X) and head looks RIGHT!
				AdditiveLeanAndLookController ll;
				auto pose = basePose;
				float heading = 0.0f;
				for (int s = 0; s < 25; ++s) {
					pose = basePose;
					heading += 2.5f / 60.0f;
					ll.UpdateAndApply(pose, ub, heading, std::sin(heading) * 4.25f, std::cos(heading) * 4.25f,
						heading + 0.5f, 0.0f, heading + 0.6f, true, 1.0f / 60.0f);
				}
				Vec3 turnChestUp{}, turnHeadFwd{}, turnHeadUp{};
				evalUpperFk(pose, turnChestUp, turnHeadFwd, turnHeadUp);
				std::printf("  AdditiveLeanAndLook (right turn @ 4.25 m/s): bank=%+.1f deg (chestUpX=%+.3f), look=%+.1f deg (headYaw=%+.1f deg)\n",
					ll.BankRollRad() * 57.29578f, turnChestUp.x,
					ll.LookYawCwRad() * 57.29578f,
					OSF::Locomotion::Math::WrapPi(std::atan2(turnHeadFwd.x, turnHeadFwd.y) - baseHeadYaw) * 57.29578f);
				Check(ll.BankRollRad() > 0.04f && ll.BankRollRad() <= 0.16f, "AdditiveLean banks right (+roll) into right turn");
				Check(turnChestUp.x > baseChestUp.x + 0.05f, "Right turn banks C_Chest up-axis RIGHT (+X, into the turn)");
				Check(ll.LookYawCwRad() > 0.20f && ll.LookYawCwRad() <= 0.65f, "AdditiveLook anticipates right turn (+lookYaw)");
				Check(OSF::Locomotion::Math::WrapPi(std::atan2(turnHeadFwd.x, turnHeadFwd.y) - baseHeadYaw) > 0.20f,
					"Right turn rotates C_Head forward vector RIGHT in real Starfield FK");

				// 8c. Looking UP (+60 deg camera pitch) at idle -> C_Head pitches UP and C_Chest subtly opens back!
				float idleUpPitchRad = 0.0f;
				{
					AdditiveLeanAndLookController llUp;
					auto p = basePose;
					for (int s = 0; s < 45; ++s) {
						p = basePose;
						llUp.UpdateAndApply(p, ub, 0.0f, 0.0f, 0.0f, 0.0f, 1.05f, 0.0f, false, 1.0f / 60.0f);
					}
					Vec3 cUp{}, hFwd{}, hUp{};
					evalUpperFk(p, cUp, hFwd, hUp);
					const float dYawDeg = std::abs(OSF::Locomotion::Math::WrapPi(std::atan2(hFwd.x, hFwd.y) - baseHeadYaw)) * 57.29578f;
					const float dPitchDeg = (std::asin(std::clamp(hFwd.z, -1.0f, 1.0f)) - baseHeadPitch) * 57.29578f;
					const float dRollDeg = std::abs(hUp.x - baseHeadUp.x) * 57.29578f;
					idleUpPitchRad = llUp.LookPitchRad();
					std::printf("  Camera pitch UP (+60d): head dPitch=%+.1f deg, dYaw=%.2f deg, dRoll=%.2f deg (chestUpY=%+.3f vs %+.3f)\n",
						dPitchDeg, dYawDeg, dRollDeg, cUp.y, baseChestUp.y);
					Check(dPitchDeg > 28.0f && dPitchDeg < 42.0f, "Camera pitch UP rotates C_Head gaze UP in real Starfield FK");
					Check(dYawDeg < 2.0f && dRollDeg < 2.5f, "Pure vertical camera pitch introduces zero yaw/roll drift");
					Check(cUp.y < baseChestUp.y - 0.05f, "Looking up subtly tilts C_Chest back (natural upper-chest share)");
				}

				// 8d. Looking DOWN (-60 deg camera pitch) at idle -> C_Head pitches DOWN with tighter collar-safe cap!
				{
					AdditiveLeanAndLookController llDown;
					auto p = basePose;
					for (int s = 0; s < 45; ++s) {
						p = basePose;
						llDown.UpdateAndApply(p, ub, 0.0f, 0.0f, 0.0f, 0.0f, -1.05f, 0.0f, false, 1.0f / 60.0f);
					}
					Vec3 cUp{}, hFwd{}, hUp{};
					evalUpperFk(p, cUp, hFwd, hUp);
					const float dPitchDeg = (std::asin(std::clamp(hFwd.z, -1.0f, 1.0f)) - baseHeadPitch) * 57.29578f;
					std::printf("  Camera pitch DOWN (-60d): head dPitch=%+.1f deg (chestUpY=%+.3f)\n", dPitchDeg, cUp.y);
					Check(dPitchDeg < -22.0f && dPitchDeg > -34.0f, "Camera pitch DOWN rotates C_Head gaze DOWN within collar-safe cap");
					Check(cUp.y > baseChestUp.y + 0.04f, "Looking down subtly leans C_Chest forward");
				}

				// 8e. Combined 2D AimOffset (+55 deg RIGHT yaw + +50 deg UP pitch) -> clean yaw & pitch, level horizon!
				{
					AdditiveLeanAndLookController ll2D;
					auto p = basePose;
					for (int s = 0; s < 45; ++s) {
						p = basePose;
						ll2D.UpdateAndApply(p, ub, 0.0f, 0.0f, 0.0f, 0.96f, 0.87f, 0.0f, false, 1.0f / 60.0f);
					}
					Vec3 cUp{}, hFwd{}, hUp{};
					evalUpperFk(p, cUp, hFwd, hUp);
					const float dYawDeg = OSF::Locomotion::Math::WrapPi(std::atan2(hFwd.x, hFwd.y) - baseHeadYaw) * 57.29578f;
					const float dPitchDeg = (std::asin(std::clamp(hFwd.z, -1.0f, 1.0f)) - baseHeadPitch) * 57.29578f;
					// Horizon roll check: right-vector of yawed gaze is (cos(yaw), -sin(yaw), 0); dot(hUp, right) ~ 0!
					const float hYaw = std::atan2(hFwd.x, hFwd.y);
					const float sideRollRad = std::asin(std::clamp(hUp.x * std::cos(hYaw) - hUp.y * std::sin(hYaw), -1.0f, 1.0f));
					std::printf("  Combined 2D look (+55d yaw, +50d pitch): dYaw=%+.1f deg, dPitch=%+.1f deg, horizonRoll=%.2f deg\n",
						dYawDeg, dPitchDeg, std::abs(sideRollRad) * 57.29578f);
					Check(dYawDeg > 18.0f && dPitchDeg > 24.0f, "Combined 2D camera look tracks both yaw and pitch cleanly");
					Check(std::abs(sideRollRad) * 57.29578f < 3.5f, "Combined 2D yaw+pitch keeps head horizon level (zero cross-axis roll)");
				}

				// 8f. Rear-hemisphere camera (180 deg facing back at player, pitched -60 deg) fades pitch to 0!
				{
					AdditiveLeanAndLookController llBack;
					auto p = basePose;
					for (int s = 0; s < 45; ++s) {
						p = basePose;
						llBack.UpdateAndApply(p, ub, 0.0f, 0.0f, 0.0f, 3.14159f, -1.05f, 0.0f, false, 1.0f / 60.0f);
					}
					Check(std::abs(llBack.LookPitchRad()) < 0.01f, "Camera facing character from front (180d) fades vertical look pitch to 0");
				}

				// 8g. Full sprint (6.2 m/s) smoothly attenuates camera pitch vs standing idle!
				{
					AdditiveLeanAndLookController llSprint;
					auto p = basePose;
					for (int s = 0; s < 45; ++s) {
						p = basePose;
						llSprint.UpdateAndApply(p, ub, 0.0f, 0.0f, 6.2f, 0.0f, 1.05f, 0.0f, true, 1.0f / 60.0f);
					}
					std::printf("  Sprint pitch atten: sprint=%.1f deg vs idle=%.1f deg\n",
						llSprint.LookPitchRad() * 57.29578f, idleUpPitchRad * 57.29578f);
					Check(llSprint.LookPitchRad() > 0.30f && llSprint.LookPitchRad() < idleUpPitchRad * 0.72f,
						"Full sprint cleanly attenuates camera look pitch while preserving upward gaze");
				}
			}

			// 9. Native Terrain Foot Placement IK (stair step-split, 22-deg ramp ankle tilt, and flat-ground no-op):
			{
				const LegFkSnapshot baseL = ComputeLegFk(basePose, left);
				const LegFkSnapshot baseR = ComputeLegFk(basePose, right);

				// 9a. Standing split across a 24 cm stair riser: L on upper tread (+0.02 m), R on lower tread (-0.22 m).
				//     COM must drop cleanly so R reaches the lower step, L stays planted on the upper step with
				//     bent knee, and both feet land within 3 mm of their exact stair tread heights!
				{
					FootLockController ctrlStair;
					Transform aw{};
					TerrainInput stair{};
					stair.left = { true, +0.02f, { 0.0f, 0.0f, 1.0f } };
					stair.right = { true, -0.22f, { 0.0f, 0.0f, 1.0f } };

					auto pose = basePose;
					FootLockController::DebugState dbg{};
					for (int s = 0; s < 30; ++s) {
						pose = basePose;
						dbg = ctrlStair.Apply(pose, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f,
							.deltaTime = 1.0f / 60.0f, .terrain = &stair });
					}
					const LegFkSnapshot fkL = ComputeLegFk(pose, left);
					const LegFkSnapshot fkR = ComputeLegFk(pose, right);
					const float errL = std::abs(fkL.footPos.z - (baseL.footPos.z + 0.02f));
					const float errR = std::abs(fkR.footPos.z - (baseR.footPos.z - 0.22f));
					std::printf("  TerrainIK stair split (+2cm / -22cm): pelvisDrop=%.1f cm, errL=%.2f mm, errR=%.2f mm\n",
						dbg.pelvisDrop * 100.0f, errL * 1000.0f, errR * 1000.0f);
					Check(dbg.pelvisDrop > 0.18f && dbg.pelvisDrop < 0.26f, "Stair split drops COM smoothly to reach lower step");
					Check(errL < 0.003f, "Upper stair foot stays planted within 3 mm (does not sink with COM!)");
					Check(errR < 0.003f, "Lower stair foot reaches lower tread within 3 mm");
					Check(fkL.calfPos.y > fkL.thighPos.y && fkR.calfPos.y > fkR.thighPos.y,
						"Both knees bend naturally forward (+Y) on uneven stair split");
				}

				// 9b. 22-deg uphill ramp ankle alignment: surface normal (0, -sin(22d), cos(22d)) must tilt
				//     both foot soles to align with the ramp normal within 2 deg (toes pitched up +22 deg!).
				{
					FootLockController ctrlRamp;
					Transform aw{};
					const float rad22 = 22.0f * 0.0174532925f;
					const Vec3 rampN{ 0.0f, -std::sin(rad22), std::cos(rad22) };
					TerrainInput ramp{};
					ramp.left = { true, 0.0f, rampN };
					ramp.right = { true, 0.0f, rampN };

					auto pose = basePose;
					for (int s = 0; s < 30; ++s) {
						pose = basePose;
						ctrlRamp.Apply(pose, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f,
							.deltaTime = 1.0f / 60.0f, .terrain = &ramp });
					}
					const LegFkSnapshot fkL = ComputeLegFk(pose, left);
					const LegFkSnapshot fkR = ComputeLegFk(pose, right);
					// Recover foot-local vector that pointed actor +Z in basePose, then check where it points now.
					auto measureSoleNormal = [](const float baseFootW[4], const float tiltedFootW[4]) {
						float invBase[4];
						OSF::Locomotion::Math::QuatConj(baseFootW, invBase);
						const Vec3 soleLocalUp = OSF::Locomotion::RigMath::QuatRotate(invBase, { 0.0f, 0.0f, 1.0f });
						return OSF::Locomotion::RigMath::QuatRotate(tiltedFootW, soleLocalUp);
					};
					const Vec3 soleNL = measureSoleNormal(baseL.footRot, fkL.footRot);
					const Vec3 soleNR = measureSoleNormal(baseR.footRot, fkR.footRot);
					const float errDegL = std::acos(std::clamp(Dot(soleNL, rampN), -1.0f, 1.0f)) * 57.29578f;
					const float errDegR = std::acos(std::clamp(Dot(soleNR, rampN), -1.0f, 1.0f)) * 57.29578f;
					std::printf("  TerrainIK 22-deg ramp ankle tilt: errL=%.2f deg, errR=%.2f deg (soleY=%.3f)\n",
						errDegL, errDegR, soleNL.y);
					Check(errDegL < 2.0f && errDegR < 2.0f, "22-deg uphill ramp tilts both L/R ankles flush with surface normal");
					Check(soleNL.y < -0.35f && soleNR.y < -0.35f, "Uphill ramp ankle tilt pitches toes UP the ramp (normal -Y)");
				}

				// 9c. Live valid flat-ground raycast (groundLocalZ=0, normal=(0,0,1)) leaves mid-air swing leg
				//     100% pure untouched GASP FK (zero regression vs empty TerrainInput!).
				{
					FootLockController ctrlFlat;
					Transform aw{};
					TerrainInput flat{};
					flat.left = { true, 0.0f, { 0.0f, 0.0f, 1.0f } };
					flat.right = { true, 0.0f, { 0.0f, 0.0f, 1.0f } };
					auto pose = basePose;
					ctrlFlat.Apply(pose, left, right, aw, { .actualSpeedMps = 4.25f, .effectiveClipSpeedMps = 4.25f,
						.deltaTime = 1.0f / 60.0f, .terrain = &flat });
					const LegFkSnapshot afterL = ComputeLegFk(pose, left);
					Check(Length(afterL.footPos - baseL.footPos) < 1e-4f,
						"Valid flat-ground terrain raycast leaves unlocked running swing legs 100% pure GASP FK");
				}

				// 9d. Flat-ground Stop-settle right-leg Z-jitter regression:
				//     Lock L_Foot and move capsule slightly so flat-ground reachDrop produces m_pelvisDrop > 2 cm,
				//     then let R_Foot release -> settle unlocked -> re-acquire on flat ground (hasTerrainZ=false).
				//     R_Foot must NEVER drop -35 mm on unlock or snap +35 mm on re-lock, AND stationary contact=0
				//     must actually unlock R_Foot so Walk/Run_Stop_F repositioning steps play cleanly!
				{
					FootLockController ctrlStop;
					Transform aw{};
					// Pin L and R, then move capsule 15 cm forward so L triggers flat-ground reachDrop (m_pelvisDrop > 1.5 cm).
					for (int s = 0; s < 12; ++s) {
						auto p = basePose;
						aw.pos = { 0.0f, 0.012f * static_cast<float>(s), 0.0f };
						(void)ctrlStop.Apply(p, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f,
							.actualSpeedMps = 0.2f, .effectiveClipSpeedMps = 0.2f, .deltaTime = 1.0f / 60.0f });
					}
					// Now come to a complete stop (speed=0) and release R_Foot (contactR=0.0, low clearance),
					// wait for release offset to decay completely, then re-acquire R_Foot (contactR=1.0).
					float prevRz = baseR.footPos.z;
					float maxDzMm = 0.0f;
					bool  sawRUnlocked = false;
					float peakDropCm = 0.0f;
					for (int s = 0; s < 35; ++s) {
						auto p = basePose;
						const float cR = (s < 22) ? 0.0f : 1.0f;
						const auto dbg = ctrlStop.Apply(p, left, right, aw, { .contactL = 1.0f, .contactR = cR,
							.deltaTime = 1.0f / 60.0f });
						peakDropCm = std::max(peakDropCm, dbg.pelvisDrop * 100.0f);
						if (s >= 1 && s < 22 && !dbg.lockedR) {
							sawRUnlocked = true;
						}
						const LegFkSnapshot fkNowR = ComputeLegFk(p, right);
						if (s > 0) {
							maxDzMm = std::max(maxDzMm, std::abs(fkNowR.footPos.z - prevRz) * 1000.0f);
						}
						prevRz = fkNowR.footPos.z;
					}
					std::printf("  Stop-settle flat-ground pelvisDrop=%.2f cm: R_unlocked=%d maxFrameDzR=%.2f mm\n",
						peakDropCm, sawRUnlocked ? 1 : 0, maxDzMm);
					Check(peakDropCm > 1.0f, "Test exercises non-trivial flat-ground pelvisDrop (> 1 cm)");
					Check(sawRUnlocked, "Stationary contact=0 unlocks foot for Walk/Run_Stop_F settle steps");
					Check(maxDzMm < 3.0f, "Flat-ground pelvisDrop never causes -35/+35 mm right-leg Z jitter on release/re-lock");
				}
			}

			// 10. ArmClearanceController natural arm carriage & spacesuit clearance on real Starfield rig:
			{
				auto findJoint = [&](const char* name) -> int {
					const auto it = byName.find(ToLower(name));
					return (it != byName.end()) ? it->second : -1;
				};
				const int lWrist = findJoint("L_Wrist");
				const int rWrist = findJoint("R_Wrist");
				ArmClearanceChainIndices armChain{};
				armChain.com = findJoint("COM");
				armChain.spine = { findJoint("C_Spine"), findJoint("C_Spine1"), findJoint("C_Spine2"), findJoint("C_Chest") };
				armChain.lClavicle = findJoint("L_Clavicle");
				armChain.lBiceps = findJoint("L_Biceps");
				armChain.lForearm = findJoint("L_Forearm");
				armChain.lWrist = lWrist;
				armChain.rClavicle = findJoint("R_Clavicle");
				armChain.rBiceps = findJoint("R_Biceps");
				armChain.rForearm = findJoint("R_Forearm");
				armChain.rWrist = rWrist;
				Check(armChain.Valid() && lWrist >= 0 && rWrist >= 0, "Starfield rig resolves full L/R arm clearance chains");

				// Compute actor-space C_Chest bind rotation from restPose.
				float bindW[4]{ lib.restPose[armChain.com].rot[0], lib.restPose[armChain.com].rot[1],
				                lib.restPose[armChain.com].rot[2], lib.restPose[armChain.com].rot[3] };
				for (int idx : armChain.spine) {
					float nw[4];
					OSF::Locomotion::Math::QuatMul(bindW, lib.restPose[idx].rot, nw);
					for (int k = 0; k < 4; ++k) bindW[k] = nw[k];
				}
				for (int k = 0; k < 4; ++k) armChain.chestBindW[k] = bindW[k];

				auto evalArmElbowWristX = [&](const std::vector<InertialPoseJoint>& p,
					float& outElSpan, float& outWrSpan) {
					auto chainPos = [&](int clav, int bi, int fa, int wr, Vec3& elP, Vec3& wrP) {
						Vec3 pos{ p[armChain.com].pos[0], p[armChain.com].pos[1], p[armChain.com].pos[2] };
						float rot[4];
						for (int k = 0; k < 4; ++k) rot[k] = p[armChain.com].rot[k];
						auto step = [&](int j) {
							const Vec3 lp{ p[j].pos[0], p[j].pos[1], p[j].pos[2] };
							pos = pos + OSF::Locomotion::RigMath::QuatRotate(rot, lp);
							float nr[4];
							OSF::Locomotion::Math::QuatMul(rot, p[j].rot, nr);
							for (int k = 0; k < 4; ++k) rot[k] = nr[k];
						};
						for (int idx : armChain.spine) step(idx);
						step(clav);
						step(bi);
						step(fa);
						elP = pos;
						step(wr);
						wrP = pos;
					};
					Vec3 lEl{}, lWr{}, rEl{}, rWr{};
					chainPos(armChain.lClavicle, armChain.lBiceps, armChain.lForearm, lWrist, lEl, lWr);
					chainPos(armChain.rClavicle, armChain.rBiceps, armChain.rForearm, rWrist, rEl, rWr);
					outElSpan = rEl.x - lEl.x;
					outWrSpan = rWr.x - lWr.x;
				};

				float baseElSpan = 0.0f, baseWrSpan = 0.0f;
				evalArmElbowWristX(basePose, baseElSpan, baseWrSpan);

				// 10a. Clothing mode (isWearingSpacesuit=false): softly tucks GASP's overly wide Idle arms
				//      inward into natural torso-hugging carriage while staying clear of the torso (>= 39 cm).
				ArmClearanceController ac;
				auto clothPose = basePose;
				ac.UpdateAndApply(clothPose, armChain, false, 1.0f / 60.0f);
				float clothElSpan = 0.0f, clothWrSpan = 0.0f;
				evalArmElbowWristX(clothPose, clothElSpan, clothWrSpan);
				Check(clothElSpan < baseElSpan - 0.020f && clothElSpan > 0.390f,
					"Clothing mode tucks overly wide raw GASP idle elbows inward cleanly without clipping");
				Check(clothWrSpan < baseWrSpan - 0.040f && clothWrSpan > 0.420f,
					"Clothing mode tucks overly wide raw GASP idle wrists inward cleanly");

				// 10b. Spacesuit mode (isWearingSpacesuit=true): smoothly widens above clothing for bulky
				//      suit clearance without over-flaring, while leaving forearm local rotation verbatim!
				auto suitPose = basePose;
				for (int s = 0; s < 45; ++s) {
					suitPose = basePose;
					ac.UpdateAndApply(suitPose, armChain, true, 1.0f / 60.0f);
				}
				float suitElSpan = 0.0f, suitWrSpan = 0.0f;
				evalArmElbowWristX(suitPose, suitElSpan, suitWrSpan);
				std::printf("  ArmClearance (Idle): raw el=%.1fcm wr=%.1fcm | cloth el=%.1fcm wr=%.1fcm | suit el=%.1fcm wr=%.1fcm (w=%.2f)\n",
					baseElSpan * 100.0f, baseWrSpan * 100.0f,
					clothElSpan * 100.0f, clothWrSpan * 100.0f,
					suitElSpan * 100.0f, suitWrSpan * 100.0f, ac.Weight());
				Check(ac.Weight() > 0.98f, "ArmClearanceController ramps smoothly to full spacesuit weight");
				// TestLiveCaptureSnapRegressions checks the room at the hips. Past 70 cm the hands look held out on purpose.
				Check(suitElSpan > clothElSpan + 0.030f && suitElSpan < 0.550f, "Spacesuit mode holds the elbows wider than clothing does");
				Check(suitWrSpan > clothWrSpan + 0.060f && suitWrSpan < 0.700f, "Spacesuit mode widens the hands without gorilla flare");
				float faDiff = 0.0f;
				for (int k = 0; k < 4; ++k) {
					faDiff += std::abs(suitPose[armChain.lForearm].rot[k] - basePose[armChain.lForearm].rot[k]);
				}
				Check(faDiff < 1e-6f, "ArmClearanceController preserves forearm local rotation 100% verbatim");

				const UpperBodyChainIndices upper{ armChain.com, left.hips, armChain.spine,
					{ findJoint("C_Neck"), findJoint("C_Neck1"), findJoint("C_Head") } };
				TestBodyControlsOnStairs(basePose, upper, armChain, left, right);
				const auto withToe = [&](LegChainIndices leg, const char* toe) { leg.toe = byName.at(toe); return leg; };
				TestBlendedSwingLift(basePose, withToe(left, "l_toe"), withToe(right, "r_toe"));
				TestRestingFootOnStepEdge(basePose, left, right);
				TestLandingBoot(basePose, withToe(left, "l_toe"), withToe(right, "r_toe"));
				TestSwingLiftOnSlopes(basePose, withToe(left, "l_toe"), withToe(right, "r_toe"));
				TestArmedStance(basePose, withToe(left, "l_toe"), withToe(right, "r_toe"));

				for (float user : { -6.0f, 0.0f, 6.0f }) {
					float first = 0, last = 0, clothing = 0;
					for (int pct = 75; pct <= 125; pct += 5) {
						ArmClearanceController::Config cfg{};
						cfg.userAbductDeg = user;
						cfg.suitClearanceScale = pct / 100.0f;
						auto span = [&](bool suited) {
							ArmClearanceController ctrl;
							auto pose = basePose;
							ctrl.UpdateAndApply(pose, armChain, suited, 1.0f / 60, cfg);
							float elbow = 0, wrist = 0;
							evalArmElbowWristX(pose, elbow, wrist);
							Check(std::isfinite(elbow) && std::isfinite(wrist) &&
								ctrl.SmoothedUserAbductDeg() == user, "Suit clearance preserves signed arm spread");
							return wrist;
						};
						const auto plain = span(false);
						const auto suit = span(true);
						if (pct == 75) {
							clothing = plain;
							first = suit;
						}
						Check(plain == clothing && suit >= last - .00001f && suit > plain,
							"Extra suit clearance increases monotonically without affecting clothing");
						last = suit;
					}
					// The lift fades on arms that already hang clear, so the slider has little left to add to this idle.
					if (user == 0) Check(last > first + .002f && first > clothing + .05f, "Suit slider widens the arms and its lowest setting stays well outside clothing's");
					std::printf("  Suit clearance at %+.0f deg: wrist span %.1f to %.1f cm, clothing %.1f cm\n",
						user, first * 100, last * 100, clothing * 100);
				}

				// 10c. Real Walk_Loop_F vs Run_Loop_F verification: tucks Walk's wide 29 deg hanging-arm
				//      splay cleanly in both clothing and spacesuit while leaving bent Run arms untouched!
				std::string walkRel, runRel;
				for (const auto& c : db.clips) {
					if (c.name == "M_Relaxed_Walk_Loop_F") walkRel = c.glbRelPath;
					if (c.name == "M_Relaxed_Run_Loop_F") runRel = c.glbRelPath;
				}
				if (!walkRel.empty() && !runRel.empty()) {
					ClipLibrary wrLib;
					std::string wrErr;
					if (LoadClipLibrary(db.rootDir, { walkRel, runRel }, wrLib, wrErr) && wrLib.Valid()) {
						auto sampleClip = [&](std::size_t ci, float ratio) {
							ozz::animation::SamplingJob::Context c(wrLib.NumJoints());
							std::vector<ozz::math::SoaTransform> s(static_cast<std::size_t>(wrLib.skeleton->num_soa_joints()));
							ozz::animation::SamplingJob j;
							j.animation = wrLib.animations[ci].get();
							j.context = &c;
							j.ratio = ratio;
							j.output = ozz::make_span(s);
							(void)j.Run();
							std::vector<JointTrs> tr;
							UnpackSoaToTrs(s, wrLib.NumJoints(), tr);
							std::vector<InertialPoseJoint> out(static_cast<std::size_t>(wrLib.NumJoints()));
							for (int k = 0; k < wrLib.NumJoints(); ++k) {
								for (int a = 0; a < 3; ++a) out[static_cast<std::size_t>(k)].pos[a] = tr[static_cast<std::size_t>(k)].pos[a];
								for (int a = 0; a < 4; ++a) out[static_cast<std::size_t>(k)].rot[a] = tr[static_cast<std::size_t>(k)].rot[a];
							}
							return out;
						};

						// Frame 0 of M_Relaxed_Walk_Loop_F is peak wide right-arm flare (~29.7 deg raw!).
						const auto walkRaw = sampleClip(0, 0.0f);
						float wRawEl = 0.0f, wRawWr = 0.0f;
						evalArmElbowWristX(walkRaw, wRawEl, wRawWr);

						ArmClearanceController acWalkSuit;
						auto walkSuit = walkRaw;
						acWalkSuit.UpdateAndApply(walkSuit, armChain, true, 1.0f / 60.0f);
						float wSuitEl = 0.0f, wSuitWr = 0.0f;
						evalArmElbowWristX(walkSuit, wSuitEl, wSuitWr);

						ArmClearanceController acWalkCloth;
						auto walkCloth = walkRaw;
						acWalkCloth.UpdateAndApply(walkCloth, armChain, false, 1.0f / 60.0f);
						float wClothEl = 0.0f, wClothWr = 0.0f;
						evalArmElbowWristX(walkCloth, wClothEl, wClothWr);

						std::printf("  ArmClearance (Walk f0): raw wr=%.1fcm -> cloth wr=%.1fcm | suit wr=%.1fcm (el=%.1fcm)\n",
							wRawWr * 100.0f, wClothWr * 100.0f, wSuitWr * 100.0f, wSuitEl * 100.0f);
						Check(wClothWr < wRawWr - 0.070f && wClothEl > 0.390f,
							"Walk_Loop_F clothing tucks wide splayed walk wrists inward by > 7 cm without clipping");
						Check(wSuitWr < wRawWr + 0.025f && wSuitEl > 0.450f && wSuitEl < 0.525f,
							"Walk_Loop_F spacesuit trims wide outer flare while keeping narrow arm clear of bulky suit hips");

						// Bent-elbow Run_Loop_F must stay virtually untouched!
						const auto runRaw = sampleClip(1, 0.25f);
						float rRawEl = 0.0f, rRawWr = 0.0f;
						evalArmElbowWristX(runRaw, rRawEl, rRawWr);
						ArmClearanceController acRun;
						auto runSuit = runRaw;
						acRun.UpdateAndApply(runSuit, armChain, true, 1.0f / 60.0f);
						float rSuitEl = 0.0f, rSuitWr = 0.0f;
						evalArmElbowWristX(runSuit, rSuitEl, rSuitWr);
						Check(std::abs(rSuitEl - rRawEl) < 0.008f && std::abs(rSuitWr - rRawWr) < 0.010f,
							"Bent-elbow Run_Loop_F stays untouched by hanging-arm splay tuck");
					}
				}
			}

			// 11. UE 5.8 M_Relaxed_{Walk,Run}_Pose_Lean_{Base,L,R,F,B} real MMLP additive library test:
			{
				const std::filesystem::path mmlpPath = db.rootDir / "holstered_leans.mmlp";
				AdditiveLeanLibrary leanLib;
				std::string leanErr;
				Check(leanLib.LoadFromFile(mmlpPath, leanErr), "Loads real retargeted holstered_leans.mmlp cleanly");

				std::vector<std::string> skelNames;
				const auto rawNames = lib.skeleton->joint_names();
				skelNames.reserve(rawNames.size());
				for (const char* s : rawNames) skelNames.emplace_back(s);
				const std::size_t boundBones = leanLib.BindSkeleton(skelNames);
				Check(boundBones == 16 && leanLib.IsReady(), "Binds all 16 Starfield upper-body bones in holstered_leans.mmlp");

				// 11a. Zero lean (0, 0) is a bit-exact no-op on every joint!
				{
					auto p0 = basePose;
					leanLib.ApplyToPose(p0, byName["com"], 0.0f, 0.0f, 1.0f);
					float maxDiff = 0.0f;
					for (std::size_t i = 0; i < p0.size(); ++i) {
						for (int k = 0; k < 4; ++k) maxDiff = std::max(maxDiff, std::abs(p0[i].rot[k] - basePose[i].rot[k]));
					}
					Check(maxDiff < 1e-6f, "AdditiveLeanLibrary (0,0) leaves pose bit-exact untouched");
				}

				// 11b. Full Run_R bank via AdditiveLeanAndLookController: chest banks right (+X),
				//      shoulders dip asymmetrically, and L/R feet move 0.0000 mm (FootLockIK untouched)!
				{
					const UpperBodyChainIndices ub{
						byName["com"], byName["c_hips"],
						{ byName["c_spine"], byName["c_spine1"], byName["c_spine2"], byName["c_chest"] },
						{ byName["c_neck"], byName["c_neck1"], byName["c_head"] }
					};
					const LegFkSnapshot baseL = ComputeLegFk(basePose, left);
					const LegFkSnapshot baseR = ComputeLegFk(basePose, right);

					auto evalJointPos = [&](const std::vector<InertialPoseJoint>& p, const std::vector<int>& chain) {
						Vec3 pos{ p[byName["com"]].pos[0], p[byName["com"]].pos[1], p[byName["com"]].pos[2] };
						float rot[4];
						for (int k = 0; k < 4; ++k) rot[k] = p[byName["com"]].rot[k];
						for (int j : chain) {
							const Vec3 lp{ p[j].pos[0], p[j].pos[1], p[j].pos[2] };
							pos = pos + OSF::Locomotion::RigMath::QuatRotate(rot, lp);
							float nr[4];
							OSF::Locomotion::Math::QuatMul(rot, p[j].rot, nr);
							for (int k = 0; k < 4; ++k) rot[k] = nr[k];
						}
						return pos;
					};
					const std::vector<int> chestChain{ byName["c_spine"], byName["c_spine1"], byName["c_spine2"], byName["c_chest"] };
					const std::vector<int> lShChain{ byName["c_spine"], byName["c_spine1"], byName["c_spine2"], byName["c_chest"], byName["l_clavicle"], byName["l_biceps"] };
					const std::vector<int> rShChain{ byName["c_spine"], byName["c_spine1"], byName["c_spine2"], byName["c_chest"], byName["r_clavicle"], byName["r_biceps"] };
					const Vec3 baseChest = evalJointPos(basePose, chestChain);
					const Vec3 baseLSh = evalJointPos(basePose, lShChain);
					const Vec3 baseRSh = evalJointPos(basePose, rShChain);

					AdditiveLeanAndLookController llMocapRun;
					auto pRun = basePose;
					float hRun = 0.0f;
					for (int s = 0; s < 35; ++s) {
						pRun = basePose;
						hRun += 2.0f / 60.0f;  // steady right curve @ 4.25 m/s
						llMocapRun.UpdateAndApply(pRun, ub, hRun, std::sin(hRun) * 4.25f, std::cos(hRun) * 4.25f,
							hRun, 0.0f, hRun, true, 1.0f / 60.0f, {}, &leanLib);
					}
					const Vec3 runChest = evalJointPos(pRun, chestChain);
					const Vec3 runLSh = evalJointPos(pRun, lShChain);
					const Vec3 runRSh = evalJointPos(pRun, rShChain);
					const LegFkSnapshot runL = ComputeLegFk(pRun, left);
					const LegFkSnapshot runR = ComputeLegFk(pRun, right);
					const float footMoveMm = std::max(Length(runL.footPos - baseL.footPos), Length(runR.footPos - baseR.footPos)) * 1000.0f;
					const float rShoulderDropCm = (runRSh.z - baseRSh.z) * 100.0f;
					const float lShoulderLiftCm = (runLSh.z - baseLSh.z) * 100.0f;

					// Compare Walk curve (1.70 m/s, same angular rate): should be noticeably gentler than Run!
					AdditiveLeanAndLookController llMocapWalk;
					auto pWalk = basePose;
					float hWalk = 0.0f;
					for (int s = 0; s < 35; ++s) {
						pWalk = basePose;
						hWalk += 2.0f / 60.0f;
						llMocapWalk.UpdateAndApply(pWalk, ub, hWalk, std::sin(hWalk) * 1.70f, std::cos(hWalk) * 1.70f,
							hWalk, 0.0f, hWalk, true, 1.0f / 60.0f, {}, &leanLib);
					}
					const Vec3 walkChest = evalJointPos(pWalk, chestChain);
					const float runBankXCm = (runChest.x - baseChest.x) * 100.0f;
					const float walkBankXCm = (walkChest.x - baseChest.x) * 100.0f;
					std::printf("  Mocap Lean (right curve): Run chest dX=%+.1fcm (R_sh=%+.1fcm L_sh=%+.1fcm) Walk dX=%+.1fcm footDrift=%.4fmm\n",
						runBankXCm, rShoulderDropCm, lShoulderLiftCm, walkBankXCm, footMoveMm);
					Check(runBankXCm > 3.0f, "Mocap Run_Lean_R banks torso cleanly right (+X)");
					Check(rShoulderDropCm < -1.5f && lShoulderLiftCm > 1.0f,
						"Mocap Run_Lean_R drops inside (right) shoulder and lifts outside (left) shoulder naturally");
					Check(walkBankXCm > 0.5f && walkBankXCm < runBankXCm * 0.70f,
						"Mocap Walk_Lean_R provides gentler banking than Run_Lean_R");
					Check(footMoveMm < 1e-3f, "Mocap additive leans leave L/R foot positions 100% untouched (0.000 mm)");

					// 11c. disable_additiveleans mask (leanWeight=0) cleanly suppresses curve banking, AND
					//      active AimOffset separates head lean from body lean (headLeanWeight=0, zero double head roll!).
					AdditiveLeanAndLookController llMasked;
					auto pMasked = basePose;
					float hMask = 0.0f;
					for (int s = 0; s < 35; ++s) {
						pMasked = basePose;
						hMask += 2.0f / 60.0f;
						llMasked.UpdateAndApply(pMasked, ub, hMask, std::sin(hMask) * 4.25f, std::cos(hMask) * 4.25f,
							hMask, 0.0f, hMask, true, 1.0f / 60.0f, {}, &leanLib, /*leanWeight=*/0.0f);
					}
					Check(std::abs(llMasked.MocapLeanX()) < 1e-4f && std::abs(llMasked.BankRollRad()) < 1e-4f,
						"disable_additiveleans (leanWeight=0) suppresses banking completely during authored turns");

					// Compare head world rotation under full Run_R lean with headLeanWeight=0 vs basePose (no AimOffset):
					// C_Chest must still bank right (+X), while C_Head world orientation stays bit-identical to basePose!
					auto pSep = basePose;
					leanLib.ApplyToPose(pSep, byName["com"], 1.0f, 0.0f, 1.0f, /*headLeanWeight=*/0.0f);
					auto evalHeadW = [&](const std::vector<InertialPoseJoint>& p) {
						float w[4]{ p[ub.com].rot[0], p[ub.com].rot[1], p[ub.com].rot[2], p[ub.com].rot[3] };
						for (int j : ub.spine) OSF::Locomotion::Math::QuatMul(w, p[j].rot, w);
						for (int j : ub.head) OSF::Locomotion::Math::QuatMul(w, p[j].rot, w);
						return OSF::Locomotion::RigMath::QuatRotate(w, { 1.0f, 0.0f, 0.0f });  // head up-axis
					};
					const Vec3 sepChest = evalJointPos(pSep, chestChain);
					const Vec3 baseHeadUp2 = evalHeadW(basePose);
					const Vec3 sepHeadUp = evalHeadW(pSep);
					const float headUpDelta = Length(sepHeadUp - baseHeadUp2);
					std::printf("  Separated head/body lean (headW=0): chest dX=%+.1fcm headUpDelta=%.5f\n",
						(sepChest.x - baseChest.x) * 100.0f, headUpDelta);
					Check((sepChest.x - baseChest.x) * 100.0f > 3.0f, "Body lean still banks C_Chest when headLeanWeight=0");
					Check(headUpDelta < 1e-3f, "headLeanWeight=0 keeps C_Head world orientation level for AimOffset (zero double-rotation)");

					// Verify active AimOffset (+45 deg look) automatically drives HeadLeanWeight() to 0.
					AdditiveLeanAndLookController llAimSep;
					auto pAimSep = basePose;
					float hAim = 0.0f;
					for (int s = 0; s < 35; ++s) {
						pAimSep = basePose;
						hAim += 2.0f / 60.0f;
						llAimSep.UpdateAndApply(pAimSep, ub, hAim, std::sin(hAim) * 4.25f, std::cos(hAim) * 4.25f,
							hAim + 0.8f, 0.5f, hAim + 0.8f, true, 1.0f / 60.0f, {}, &leanLib, 1.0f);
					}
					Check(llAimSep.HeadLeanWeight() < 0.05f, "Active AimOffset automatically fades head lean weight to 0");
				}

				// 11d. UE 5.8 2D AimOffset Grid (assets/gasp_holstered/holstered_aimoffset.mmao):
				//      Loads all 42 M_Neutral_AO_{Stand,Crouch} poses, verifies (0,0) no-op, +-90 deg
				//      over-the-shoulder look (head + chest + clavicles), full +-90 deg pitch without
				//      gaze-leveling loss, behind-the-back wrap-back, 0.0000 mm foot drift, and head yield!
				const auto aoPath = db.rootDir / "holstered_aimoffset.mmao";
				if (std::filesystem::exists(aoPath)) {
					AdditiveAimOffsetLibrary aoLib;
					std::string aoErr;
					Check(aoLib.LoadFromFile(aoPath, aoErr), "AdditiveAimOffsetLibrary loads holstered_aimoffset.mmao");
					Check(aoLib.StanceCount() == 2 && aoLib.YawCount() == 7 && aoLib.PitchCount() == 3 && aoLib.PoseCount() == 42,
						"MMAO contains all 42 poses (2 stances x 7 yaws x 3 pitches)");
					const std::size_t aoBound = aoLib.BindSkeleton(skelNames);
					Check(aoBound == 16 && aoLib.IsReady(), "AdditiveAimOffsetLibrary binds all 16 upper-body bones");

				const UpperBodyChainIndices ub{
					byName["com"], byName["c_hips"],
					{ byName["c_spine"], byName["c_spine1"], byName["c_spine2"], byName["c_chest"] },
					{ byName["c_neck"], byName["c_neck1"], byName["c_head"] }
				};
				auto evalBoneW = [&](const std::vector<InertialPoseJoint>& p, const std::vector<int>& chain, float outW[4]) {
					for (int k = 0; k < 4; ++k) outW[k] = p[ub.com].rot[k];
					for (int j : chain) {
						float next[4];
						OSF::Locomotion::Math::QuatMul(outW, p[j].rot, next);
						for (int k = 0; k < 4; ++k) outW[k] = next[k];
					}
				};
				// acos of a float dot product cannot resolve angles below 0.04 degrees.
				auto angleDegBetween = [](const float q1[4], const float q2[4]) {
					float difference = 0.0f, sum = 0.0f;
					for (int k = 0; k < 4; ++k) {
						difference += (q1[k] - q2[k]) * (q1[k] - q2[k]);
						sum += (q1[k] + q2[k]) * (q1[k] + q2[k]);
					}
					const auto [nearer, farther] = std::minmax(difference, sum);  // q and -q are the same rotation
					return 4.0f * std::atan2(std::sqrt(nearer), std::sqrt(farther)) * (180.0f / 3.14159265f);
				};

				const std::vector<int> headChain{ ub.spine[0], ub.spine[1], ub.spine[2], ub.spine[3], ub.head[0], ub.head[1], ub.head[2] };
				const std::vector<int> chestChain{ ub.spine[0], ub.spine[1], ub.spine[2], ub.spine[3] };
				const std::vector<int> rClavChain{ ub.spine[0], ub.spine[1], ub.spine[2], ub.spine[3], byName["r_clavicle"] };
				float baseHeadW[4], baseChestW[4], baseRClavW[4];
				evalBoneW(basePose, headChain, baseHeadW);
				evalBoneW(basePose, chestChain, baseChestW);
				evalBoneW(basePose, rClavChain, baseRClavW);
				const LegFkSnapshot baseL = ComputeLegFk(basePose, left);
				const LegFkSnapshot baseR = ComputeLegFk(basePose, right);

				// (0, 0) exact no-op
				{
					auto p0 = basePose;
					aoLib.ApplyToPose(p0, byName["com"], 0.0f, 0.0f, 0.0f, 1.0f);
					float maxDiff = 0.0f;
					for (std::size_t i = 0; i < p0.size(); ++i) {
						for (int k = 0; k < 4; ++k) maxDiff = std::max(maxDiff, std::abs(p0[i].rot[k] - basePose[i].rot[k]));
					}
					Check(maxDiff < 1e-6f, "AdditiveAimOffsetLibrary (0,0) leaves pose bit-exact untouched");
				}

				// Stand +90 deg CW over-the-shoulder look: head, chest, and clavicle follow; feet 0.0000 mm!
				{
					auto pR = basePose;
					aoLib.ApplyToPose(pR, byName["com"], +90.0f, 0.0f, 0.0f, 1.0f);
					float headW[4], chestW[4], rClavW[4];
					evalBoneW(pR, headChain, headW);
					evalBoneW(pR, chestChain, chestW);
					evalBoneW(pR, rClavChain, rClavW);
					const float headDeg = angleDegBetween(baseHeadW, headW);
					const float chestDeg = angleDegBetween(baseChestW, chestW);
					const float rClavDeg = angleDegBetween(baseRClavW, rClavW);
					const LegFkSnapshot curL = ComputeLegFk(pR, left);
					const LegFkSnapshot curR = ComputeLegFk(pR, right);
					const float footMm = std::max(Length(curL.footPos - baseL.footPos), Length(curR.footPos - baseR.footPos)) * 1000.0f;
					std::printf("  2D AimOffset Stand (+90,0): head=%.1f deg, chest=%.1f deg, R_Clav=%.1f deg, footDrift=%.4f mm\n",
						headDeg, chestDeg, rClavDeg, footMm);
					Check(headDeg > 75.0f && headDeg < 105.0f, "Stand (+90,0) AimOffset turns C_Head ~90 deg right");
					Check(chestDeg > 10.0f && rClavDeg > 15.0f, "Stand (+90,0) AimOffset engages C_Chest and R_Clavicle");
					Check(footMm < 1e-3f, "2D AimOffset leaves L/R feet 0.0000 mm untouched");

					// Crouch (+90,0) engages larger upper-torso rotation than Stand (+90,0).
					auto pC = basePose;
					aoLib.ApplyToPose(pC, byName["com"], +90.0f, 0.0f, 1.0f, 1.0f);
					float cChestW[4];
					evalBoneW(pC, chestChain, cChestW);
					Check(angleDegBetween(baseChestW, cChestW) > chestDeg + 5.0f,
						"Crouch (+90,0) AimOffset engages deeper torso twist than Stand");
				}

				// Pure pitch up (+90) & pitch down (-90) without gaze-leveling loss!
				{
					auto pUp = basePose, pDn = basePose;
					aoLib.ApplyToPose(pUp, byName["com"], 0.0f, +90.0f, 0.0f, 1.0f);
					aoLib.ApplyToPose(pDn, byName["com"], 0.0f, -90.0f, 0.0f, 1.0f);
					float upW[4], dnW[4];
					evalBoneW(pUp, headChain, upW);
					evalBoneW(pDn, headChain, dnW);
					const float upDeg = angleDegBetween(baseHeadW, upW);
					const float dnDeg = angleDegBetween(baseHeadW, dnW);
					Check(upDeg > 40.0f, "Stand (0,+90) AimOffset pitches C_Head cleanly upward (>40 deg)");
					Check(dnDeg > 45.0f, "Stand (0,-90) AimOffset preserves full downward pitch (>45 deg, no gaze-leveling clip)");
				}

				// headWeight = 0 preserves C_Head world orientation while clavicles/chest still rotate.
				{
					auto pNoHead = basePose;
					aoLib.ApplyToPose(pNoHead, byName["com"], +90.0f, 0.0f, 0.0f, 1.0f, /*headWeight=*/0.0f);
					float nhHeadW[4], nhChestW[4];
					evalBoneW(pNoHead, headChain, nhHeadW);
					evalBoneW(pNoHead, chestChain, nhChestW);
					Check(angleDegBetween(baseHeadW, nhHeadW) < 0.05f, "headWeight=0 keeps C_Head world orientation untouched");
					Check(angleDegBetween(baseChestW, nhChestW) > 10.0f, "headWeight=0 still allows torso/clavicle follow");
				}

				// Behind-the-back wrap-back: camera at +95 deg looks over right shoulder; orbiting to +170 deg
				// (facing character's front) smoothly unwinds AimOffsetYawDeg back near 0 deg (zero owl-neck!).
				{
					AdditiveLeanAndLookController llAo;
					auto pIdle = basePose;
					for (int s = 0; s < 45; ++s) {
						pIdle = basePose;
						llAo.UpdateAndApply(pIdle, ub, 0.0f, 0.0f, 0.0f,
							95.0f * (3.14159265f / 180.0f), 0.0f, 0.0f, false, 1.0f / 60.0f,
							{}, &leanLib, 1.0f, &aoLib, false, 1.0f);
					}
					Check(llAo.AimOffsetYawDeg() > 75.0f && llAo.AimOffsetWeight() > 0.80f,
						"Idle camera at +95 deg tracks over-the-shoulder AimOffset smoothly");

					for (int s = 0; s < 65; ++s) {
						pIdle = basePose;
						llAo.UpdateAndApply(pIdle, ub, 0.0f, 0.0f, 0.0f,
							170.0f * (3.14159265f / 180.0f), 0.0f, 0.0f, false, 1.0f / 60.0f,
							{}, &leanLib, 1.0f, &aoLib, false, 1.0f);
					}
					Check(std::abs(llAo.AimOffsetYawDeg()) < 6.0f,
						"Orbiting camera to front face (+170 deg) wraps AimOffset smoothly back to 0 deg");

					// External head/neck yield (aimOffsetWeight = 0) drives AimOffsetWeight to 0.
					for (int s = 0; s < 45; ++s) {
						pIdle = basePose;
						llAo.UpdateAndApply(pIdle, ub, 0.0f, 0.0f, 0.0f,
							95.0f * (3.14159265f / 180.0f), 0.0f, 0.0f, false, 1.0f / 60.0f,
							{}, &leanLib, 1.0f, &aoLib, false, /*aimOffsetWeight=*/0.0f);
					}
					Check(llAo.AimOffsetWeight() < 0.05f, "aimOffsetWeight=0 yields AimOffset cleanly for external head/neck leases");
				}

				// Cascaded Head->Chest Lead-Lag: head spring reaches 50% of a +80 deg turn ~80 ms ahead of
				// torso spring, C_Head real-FK world yaw leads C_Chest cleanly, and both converge without overshoot.
				{
					AdditiveLeanAndLookController llCas;
					constexpr float dt = 1.0f / 60.0f;
					int headHalfFrame = -1;
					int torsoHalfFrame = -1;
					float headYawAt100ms = 0.0f;
					float torsoYawAt100ms = 0.0f;
					float maxHeadYaw = 0.0f;
					float maxTorsoYaw = 0.0f;
					auto pAt100ms = basePose;
					for (int s = 1; s <= 60; ++s) {
						auto pStep = basePose;
						llCas.UpdateAndApply(pStep, ub, 0.0f, 0.0f, 0.0f,
							80.0f * (3.14159265f / 180.0f), 0.0f, 0.0f, false, dt,
							{}, &leanLib, 1.0f, &aoLib, false, 1.0f);
						const float hy = llCas.AimOffsetHeadYawDeg();
						const float ty = llCas.AimOffsetYawDeg();
						maxHeadYaw = std::max(maxHeadYaw, hy);
						maxTorsoYaw = std::max(maxTorsoYaw, ty);
						if (headHalfFrame < 0 && hy >= 40.0f) headHalfFrame = s;
						if (torsoHalfFrame < 0 && ty >= 40.0f) torsoHalfFrame = s;
						if (s == 6) {  // 100 ms
							headYawAt100ms = hy;
							torsoYawAt100ms = ty;
							pAt100ms = pStep;
						}
					}
					const float leadMs = (headHalfFrame > 0 && torsoHalfFrame > 0)
						? static_cast<float>(torsoHalfFrame - headHalfFrame) * (1000.0f / 60.0f)
						: 0.0f;
					Check(headHalfFrame > 0 && torsoHalfFrame > headHalfFrame && leadMs >= 50.0f && leadMs <= 130.0f,
						"Cascaded Head->Chest lead-lag: head crosses 50% ~80-100ms before torso");
					Check(headYawAt100ms > torsoYawAt100ms + 15.0f,
						"Cascaded Head->Chest lead-lag: at 100ms head leads torso by > 15 deg");
					Check(maxHeadYaw <= 80.5f && maxTorsoYaw <= 80.5f,
						"Cascaded Head->Chest springs converge with zero overshoot");

					float leadHeadW[4], leadChestW[4];
					evalBoneW(pAt100ms, headChain, leadHeadW);
					evalBoneW(pAt100ms, chestChain, leadChestW);
					const float headRot100 = angleDegBetween(baseHeadW, leadHeadW);
					const float chestRot100 = angleDegBetween(baseChestW, leadChestW);
					Check(headRot100 > chestRot100 * 1.35f,
						"Cascaded .mmao real FK: C_Head turns ahead of C_Chest at 100ms");

					// Verify fused single-FK ApplyCombinedWithLean matches sequential ApplyToPose + ApplyToPoseCascaded!
					auto pSeq = basePose;
					auto pFused = basePose;
					leanLib.ApplyToPose(pSeq, byName["com"], 0.72f, -0.35f, 0.85f, 0.30f);
					aoLib.ApplyToPoseCascaded(pSeq, byName["com"], 52.0f, -18.0f, 76.0f, -24.0f, 0.35f, 0.82f, 0.90f);
					aoLib.ApplyCombinedWithLean(
						pFused, byName["com"],
						leanLib, 0.72f, -0.35f, 0.85f, 0.30f,
						52.0f, -18.0f, 76.0f, -24.0f, 0.35f, 0.82f, 0.90f);
					float maxFusedErr = 0.0f;
					for (std::size_t j = 0; j < pSeq.size(); ++j) {
						const float dot = std::abs(
							pSeq[j].rot[0] * pFused[j].rot[0] + pSeq[j].rot[1] * pFused[j].rot[1] +
							pSeq[j].rot[2] * pFused[j].rot[2] + pSeq[j].rot[3] * pFused[j].rot[3]);
						maxFusedErr = std::max(maxFusedErr, 1.0f - std::min(1.0f, dot));
					}
					Check(aoLib.MatchesLeanTopology(leanLib) && maxFusedErr < 1e-5f,
						"Fused ApplyCombinedWithLean matches sequential Lean+AimOffset to < 1e-5");

					// While the root is offset, lean and look follow the body. The capsule's facing must not change them.
					for (const bool captured : { true, false }) {
						const auto curve = [&](float offsetCw) {
							AdditiveLeanAndLookController ctrl;
							auto start = basePose;
							float turn[4];
							OSF::Locomotion::Math::QuatYawZ(-offsetCw, turn);
							OSF::Locomotion::Math::QuatMul(turn, basePose[ub.com].rot, start[ub.com].rot);
							auto pose = start;
							float heading = 0.0f;
							for (int s = 0; s < 40; ++s) {
								pose = start;
								heading += 2.0f / 60.0f;
								ctrl.UpdateAndApply(pose, ub, heading, std::sin(heading) * 4.25f, std::cos(heading) * 4.25f,
									heading + 0.3f, -0.4f, heading, true, 1.0f / 60.0f, {},
									captured ? &leanLib : nullptr, 1.0f, captured ? &aoLib : nullptr, false, 1.0f,
									false, 0.0f, 0.0f, 0.0f, offsetCw);
							}
							for (int k = 0; k < 4; ++k)
								Check(std::abs(pose[ub.com].rot[k] - start[ub.com].rot[k]) < 1e-5f, "Lean and look leave the offset COM in place");
							return pose;
						};
						const auto aligned = curve(0.0f);
						float alignedChest[4], alignedHead[4];
						evalBoneW(aligned, chestChain, alignedChest);
						evalBoneW(aligned, headChain, alignedHead);
						Check(angleDegBetween(baseChestW, alignedChest) > 3.0f && angleDegBetween(baseHeadW, alignedHead) > 8.0f,
							"The curve leans the chest and turns the head");
						for (const float offset : { -1.2f, -0.4f, 0.4f, 1.2f }) {
							const auto turned = curve(offset);
							float worst = 0.0f;
							for (std::size_t j = 0; j < turned.size(); ++j) {
								if (static_cast<int>(j) == ub.com) continue;
								for (int k = 0; k < 4; ++k) worst = std::max(worst, std::abs(turned[j].rot[k] - aligned[j].rot[k]));
							}
							Check(worst < 1e-3f, "Lean and look keep their direction on the body while the capsule faces elsewhere");
						}
					}
				}
				}
			}

			// 13. UE 5.8 AAA smoothness regression tests:
			//     (a) Exiting wide-limit OffsetRootBone kAccumulate (75 deg) into kInterpolate (45 deg)
			//         must contract smoothly with ZERO 30-deg single-frame snap!
			//     (b) SolveTwoBoneLeg C1 soft knee-extension smoothly eases past 96.8% reach without
			//         sudden hyper-extension knee pop.
			{
				OffsetRootBoneController orbExit;
				orbExit.SyncCapsuleHeading(0.0f);
				constexpr float dt = 1.0f / 60.0f;
				float h = 0.0f;
				float wideOff = 0.0f;
				for (int s = 0; s < 28; ++s) {
					h += 7.6f * dt;
					wideOff = orbExit.Update(h, 0.0f, 1.0f, OffsetRootMode::kAccumulate, true, dt);
				}
				Check(std::abs(wideOff) > 1.05f, "OffsetRootBone builds wide >60 deg turn offset before exit test");
				// Switch abruptly to kInterpolate (allowWideLimit=false): first frame must NOT hard-clamp to 45 deg!
				float prevOff = wideOff;
				float worstStepDeg = 0.0f;
				for (int s = 0; s < 45; ++s) {
					const float cur = orbExit.Update(h, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false, dt);
					worstStepDeg = std::max(worstStepDeg, std::abs(cur - prevOff) * 57.29578f);
					prevOff = cur;
				}
				std::printf("  OffsetRootBone wide->Interpolate exit: start=%.1fd max1fStep=%.2fd end=%.2fd\n",
					std::abs(wideOff) * 57.29578f, worstStepDeg, std::abs(prevOff) * 57.29578f);
				Check(worstStepDeg < 6.0f, "Exiting wide OffsetRootBone turn into kInterpolate has zero single-frame rotational snap");
				Check(std::abs(prevOff) < 0.05f, "OffsetRootBone settles smoothly to 0 rad after wide exit");

				// Soft knee-extension check: sweep ankle target from 94% -> 102% of full leg length
				// and verify achieved reach rises strictly monotonically without hitting a hard 98.5% wall snap.
				const LegFkSnapshot refFk = ComputeLegFk(basePose, left);
				const float fullL = refFk.upperLen + refFk.lowerLen;
				float prevDist = 0.0f;
				float maxStretch = 0.0f;
				for (int i = 0; i <= 16; ++i) {
					auto pTest = basePose;
					const float frac = 0.94f + 0.005f * static_cast<float>(i);
					const Vec3 dir{ 0.0f, 0.0f, -1.0f };
					const Vec3 tgt = refFk.thighPos + dir * (fullL * frac);
					Check(SolveTwoBoneLeg(pTest, left, tgt), "Soft-knee SolveTwoBoneLeg succeeds across extension sweep");
					const LegFkSnapshot post = ComputeLegFk(pTest, left);
					const float gotDist = Length(post.footPos - post.thighPos);
					if (i > 0) {
						Check(gotDist >= prevDist - 1e-4f, "Soft-knee reach increases monotonically without snap");
					}
					prevDist = gotDist;
					maxStretch = gotDist / fullL;
				}
				Check(maxStretch > 0.980f && maxStretch < 0.993f,
					"Soft knee-extension smoothly saturates below 99.3% full leg length (no hyper-extension lock)");

				// (c) 5-slot BlendStack capacity, eviction weight reporting & Per-Bone Blend Profiles:
				{
					BlendStack bs5;
					for (int c = 0; c < 5; ++c) {
						bs5.PushClip(c, 0.0f, true, 1.0f, 1.0f, 0.30f, 0.0f, BlendCurve::kQuintic, 0.0f, 1.40f);
						bs5.AdvanceSlots(0.03f);
					}
					Check(bs5.ActiveCount() == 5u && bs5.LastEvictedWeight() == 0.0f,
						"5-slot BlendStack holds 5 concurrent live clips with zero eviction");
					bs5.PushClip(5, 0.0f, true, 1.0f, 1.0f, 0.30f, 0.0f, BlendCurve::kQuintic, 0.0f, 1.40f);
					Check(bs5.ActiveCount() == 5u && bs5.LastEvictedWeight() > 0.0f,
						"Pushing 6th concurrent clip reports evicted slot weight for DeadBlending catch");

					// Verify lower-body finishes at 0.20s while upper-body glides smoothly over 0.28s (1.40x).
					BlendStack bsProf;
					bsProf.PushClip(0, 0.0f, true, 1.0f, 1.0f, 0.20f, 0.0f, BlendCurve::kQuintic, 0.0f, 1.40f);
					bsProf.PushClip(1, 0.0f, true, 1.0f, 1.0f, 0.20f, 0.0f, BlendCurve::kQuintic, 0.0f, 1.40f);
					for (int i = 0; i < 12; ++i) bsProf.AdvanceSlots(1.0f / 60.0f);  // exactly 0.20s
					const auto* prim = bsProf.PrimarySlot();
					float sumLow = 0.0f, sumUp = 0.0f;
					for (const auto& sl : bsProf.Slots()) {
						if (sl.active) { sumLow += sl.weight; sumUp += sl.upperWeight; }
					}
					Check(prim && prim->weight > 0.99f && prim->upperWeight > 0.65f && prim->upperWeight < 0.95f,
						"Per-Bone Blend Profile commits lower body at 1.0x while upper body glides smoothly at 1.4x");
					Check(bsProf.HasSplitUpperWeights() && std::abs(sumLow - 1.0f) < 1e-4f && std::abs(sumUp - 1.0f) < 1e-4f,
						"Lower-body and upper-body BlendStack weights normalize independently to exact 1.0");
					for (int i = 0; i < 6; ++i) bsProf.AdvanceSlots(1.0f / 60.0f);  // past 0.28s
					Check(bsProf.ActiveCount() == 1u && !bsProf.HasSplitUpperWeights(),
						"Fading BlendStack slot deactivates cleanly once upper-body tail completes");

					// Verify hierarchical mid-fade re-trigger continuity (Fix #6):
					// When clip 2 is pushed at the midpoint (0.10s) of 0 -> 1 (0.20s blend),
					// clip 0 MUST continue fading monotonically with zero velocity stall and prune
					// on clip 1's original 0.20s schedule, while weights stay C0/C1 smooth and sum to 1.0!
					BlendStack bsMid;
					bsMid.PushClip(0, 0.0f, true, 1.0f, 1.0f, 0.20f);
					bsMid.PushClip(1, 0.0f, true, 1.0f, 1.0f, 0.20f);
					for (int i = 0; i < 6; ++i) bsMid.AdvanceSlots(1.0f / 60.0f);  // t = 0.10s: w0=0.5, w1=0.5
					auto weightOf = [](const BlendStack& bs, std::int32_t clip) -> float {
						for (const auto& sl : bs.Slots()) {
							if (sl.active && sl.clipIndex == clip) return sl.weight;
						}
						return 0.0f;
					};
					const float w0Pre = weightOf(bsMid, 0);
					const float w1Pre = weightOf(bsMid, 1);
					bsMid.PushClip(2, 0.0f, true, 1.0f, 1.0f, 0.20f);
					const float w0AtPush = weightOf(bsMid, 0);
					const float w1AtPush = weightOf(bsMid, 1);
					const float w2AtPush = weightOf(bsMid, 2);
					Check(std::abs(w0AtPush - w0Pre) < 1e-4f && std::abs(w1AtPush - w1Pre) < 1e-4f && w2AtPush < 1e-4f,
						"Hierarchical BlendStack push mid-fade preserves exact C0 weights on existing slots");
					bsMid.AdvanceSlots(1.0f / 60.0f);  // 1 frame later: clip 0 must drop significantly (not stall at k'(0)=0!)
					const float w0Next = weightOf(bsMid, 0);
					const float dropRate = (w0AtPush - w0Next) * 60.0f;  // ~9.3/s (exact quintic midpoint slope!)
					Check(dropRate > 6.5f,
						"Already-fading clip keeps fading smoothly on mid-fade re-trigger (zero quintic plateau stall)");
					for (int i = 0; i < 5; ++i) bsMid.AdvanceSlots(1.0f / 60.0f);  // t = 0.20s: clip 0 finishes right on schedule!
					float sumAt20 = 0.0f;
					for (const auto& sl : bsMid.Slots()) if (sl.active) sumAt20 += sl.weight;
					Check(weightOf(bsMid, 0) == 0.0f && bsMid.ActiveCount() == 2u && std::abs(sumAt20 - 1.0f) < 1e-4f,
						"Already-fading clip prunes right on original 0.20s schedule without lingering across re-triggers");
				}

				// (d) Regression tests for live-telemetry snap fixes:
				//     1. Pre-warp eviction Inertializer + OffsetRootBone NEVER double-applies yaw/XY offset!
				//     2. FootLockController strideDirLocal smooths 90-deg axis flips across 0.35 m/s with < 2 cm/frame step!
				//     3. OffsetRootBone kInterpolate curveLagFrac produces smooth organic hip flow (~5-14 deg) into curves!
				{
					// 1. Simulate steady OffsetRootBone (40 deg yaw + 15 cm XY) followed by a BlendStack eviction Dead-Blend:
					//    Pre-warp stackInertializer records unwarped pose, so post-eviction COM stays within 1 mm of pre-eviction!
					OSF::Locomotion::Matching::Inertializer stackInert;
					stackInert.Resize(basePose.size());
					OffsetRootBoneController orbEv;
					orbEv.SyncCapsuleHeading(0.0f);
					orbEv.SyncCapsulePosition(0.0f, 0.0f);
					float evH = 0.0f;
					float cx = 0.0f;
					std::vector<InertialPoseJoint> prevWarped = basePose;
					for (int s = 0; s < 16; ++s) {
						auto p = basePose;
						stackInert.RecordFinalDisplayedPose(p, dt);
						evH += 3.5f * dt;
						cx += 0.5f * dt;
						(void)orbEv.Update(evH, 0.0f, 1.0f, OffsetRootMode::kAccumulate, true, dt);
						(void)orbEv.UpdateTranslation(cx, 0.0f, 3.5f, 1.0f, OffsetRootMode::kAccumulate, true, dt);
						orbEv.ApplyToPose(p, left.com);
						orbEv.ApplyTranslationToPose(p, left.com, evH);
						prevWarped = p;
					}
					const float offBefore = orbEv.PosOffsetMagnitude();
					Check(offBefore > 0.05f && std::abs(orbEv.VisualYawOffsetCw()) > 0.35f,
						"Eviction regression test builds real non-zero OffsetRootBone yaw & XY offset");
					// Trigger eviction Dead-Blend in pre-warp space (exact LocomotionDriver flow).
					stackInert.TriggerTransition(basePose, 0.09f);
					std::vector<InertialPoseJoint> evOut;
					stackInert.Update(basePose, dt, evOut, false);
					orbEv.ApplyToPose(evOut, left.com);
					orbEv.ApplyTranslationToPose(evOut, left.com, evH);
					const float hipsJumpM = std::hypot(
						evOut[left.com].pos[0] - prevWarped[left.com].pos[0],
						evOut[left.com].pos[1] - prevWarped[left.com].pos[1]);
					Check(hipsJumpM < 0.002f,
						"Pre-warp BlendStack eviction Dead-Blend produces zero OffsetRootBone double-warp hips snap");

					// 2. FootLockController 90-deg strideDirLocal flip while compressed (actualSpeed=0.35 vs clip=2.5 m/s):
					FootLockController ctrlAxis;
					Transform aw{};
					auto pAxis = basePose;
					// Offset L_Foot forward +0.35m so stride compression is large (~22 cm).
					pAxis[left.thigh].rot[0] += 0.25f;
					OSF::Locomotion::Math::QuatNormalize(pAxis[left.thigh].rot);
					// Prime strideScale compression along +Y for 12 frames.
					LegFkSnapshot prevFk{};
					for (int s = 0; s < 12; ++s) {
						auto p = pAxis;
						(void)ctrlAxis.Apply(p, left, right, aw, { .actualSpeedMps = 0.35f, .effectiveClipSpeedMps = 2.5f,
							.deltaTime = dt });
						prevFk = ComputeLegFk(p, left);
					}
					// Abruptly flip incoming strideDirLocal by 90 deg to (+1, 0, 0) in a single frame!
					auto pFlip = pAxis;
					(void)ctrlAxis.Apply(pFlip, left, right, aw, { .actualSpeedMps = 0.36f, .effectiveClipSpeedMps = 2.5f,
						.deltaTime = dt, .strideDirLocal = { 1.0f, 0.0f, 0.0f } });
					const LegFkSnapshot afterFlip = ComputeLegFk(pFlip, left);
					const float footSnapM = Length(afterFlip.footPos - prevFk.footPos);
					std::printf("  StrideWarping 90-deg axis flip 1-frame foot delta: %.2f cm\n", footSnapM * 100.0f);
					Check(footSnapM < 0.03f,
						"Smoothed hemisphere-aligned StrideWarping axis eliminates 13-19 cm single-frame foot snaps");

					// 3. OffsetRootBone subtle curveLagFrac during smooth mouse-steered curve:
					OffsetRootBoneController orbCurve;
					orbCurve.SyncCapsuleHeading(0.0f);
					float ch = 0.0f;
					float curveLagDeg = 0.0f;
					for (int s = 0; s < 30; ++s) {
						ch += 3.0f * dt;
						curveLagDeg = std::abs(orbCurve.Update(ch, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false, dt, {}, false, 0.28f)) * 57.29578f;
					}
					float settledDeg = curveLagDeg;
					for (int s = 0; s < 40; ++s) {
						settledDeg = std::abs(orbCurve.Update(ch, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false, dt, {}, false, 0.28f)) * 57.29578f;
					}
					std::printf("  OffsetRootBone cruise curve-lag: steady=%.1fd -> straight=%.2fd\n", curveLagDeg, settledDeg);
					Check(curveLagDeg > 4.0f && curveLagDeg < 16.0f && settledDeg < 0.5f,
						"OffsetRootBone cruise curve-lag glides 5-15 deg into turns and settles cleanly to 0 straight");

					// 4. Idle entry & Stop->Idle FootLockIK regression test:
					//    (a) Entering Idle via Inertializer from an offset vanilla Starfield pose (-14 cm Y)
					//        with lockStrength=0 must NOT weld both feet to vanilla coordinates; feet settle
					//        within 1 mm of exact GASP Idle stance while TerrainProbe stair IK stays 100% active!
					//    (b) Switching from an active Stop_F world pin (+9 cm foot offset) into Idle with
					//        SoftReleasePins() + lockStrength=0 decays smoothly to exact GASP Idle feet with
					//        zero single-frame teleport.
					{
						const LegFkSnapshot gaspIdleL = ComputeLegFk(basePose, left);
						const LegFkSnapshot gaspIdleR = ComputeLegFk(basePose, right);

						// (a) Vanilla -> GASP entry inertialization + uneven stair terrain at lockStrength=0:
						auto vanillaPose = basePose;
						vanillaPose[left.com].pos[1] -= 0.14f;  // Starfield vanilla COM -14 cm behind GASP
						vanillaPose[left.com].pos[2] -= 0.05f;
						Inertializer idleInert;
						idleInert.Resize(basePose.size());
						idleInert.SeedDisplayed(vanillaPose);
						idleInert.TriggerTransition(basePose, 0.22f);

						FootLockController ctrlIdleEntry;
						FootLockController::Config idleCfg{};
						idleCfg.lockStrength = 0.0f;
						TerrainInput flat{};
						Transform awIdle{};
						std::vector<InertialPoseJoint> disp;
						for (int s = 0; s < 40; ++s) {
							idleInert.Update(basePose, dt, disp, false);
							(void)ctrlIdleEntry.Apply(disp, left, right, awIdle, { .contactL = 1.0f, .contactR = 1.0f,
								.deltaTime = dt, .cfg = &idleCfg, .terrain = &flat });
						}
						const LegFkSnapshot settledL = ComputeLegFk(disp, left);
						const LegFkSnapshot settledR = ComputeLegFk(disp, right);
						const float idleErrL = LengthXY(settledL.footPos - gaspIdleL.footPos);
						const float idleErrR = LengthXY(settledR.footPos - gaspIdleR.footPos);
						std::printf("  Idle entry from -14cm vanilla pose: final foot err L=%.2f mm, R=%.2f mm\n",
							idleErrL * 1000.0f, idleErrR * 1000.0f);
						Check(idleErrL < 0.001f && idleErrR < 0.001f,
							"Idle entry with lockStrength=0 settles cleanly to exact GASP feet (never welded to vanilla stance)");

						// Verify TerrainProbe stair drop still works at lockStrength=0 during settled Idle!
						TerrainInput stairIdle{};
						stairIdle.left = { true, +0.02f, { 0.0f, 0.0f, 1.0f } };
						stairIdle.right = { true, -0.18f, { 0.0f, 0.0f, 1.0f } };
						FootLockController::DebugState dbgStairIdle{};
						for (int s = 0; s < 30; ++s) {
							disp = basePose;
							dbgStairIdle = ctrlIdleEntry.Apply(disp, left, right, awIdle, { .contactL = 1.0f,
								.contactR = 1.0f, .deltaTime = dt, .cfg = &idleCfg, .terrain = &stairIdle });
						}
						const LegFkSnapshot stairR = ComputeLegFk(disp, right);
						Check(dbgStairIdle.pelvisDrop > 0.14f && std::abs(stairR.footPos.z - (gaspIdleR.footPos.z - 0.18f)) < 0.004f,
							"Settled Idle with lockStrength=0 preserves full TerrainProbe stair pelvis drop & foot Z");

						// (b) Stop_F -> Idle_Loop pin release continuity (9 cm offset stop pin -> exact GASP Idle):
						FootLockController ctrlStopIdle;
						Transform awStop{};
						auto stopPose = basePose;
						// Shift COM +9 cm forward during Stop_F so both feet acquire a +9 cm world pin.
						stopPose[left.com].pos[1] += 0.09f;
						for (int s = 0; s < 6; ++s) {
							auto p = stopPose;
							(void)ctrlStopIdle.Apply(p, left, right, awStop, { .contactL = 1.0f, .contactR = 1.0f,
								.actualSpeedMps = 0.15f, .effectiveClipSpeedMps = 0.15f, .deltaTime = dt });
						}
						ctrlStopIdle.SoftReleasePins();
						LegFkSnapshot prevRel = ComputeLegFk(stopPose, left);
						float worstRelStep = 0.0f;
						LegFkSnapshot finalRelL{}, finalRelR{};
						for (int s = 0; s < 30; ++s) {
							auto p = basePose;
							(void)ctrlStopIdle.Apply(p, left, right, awStop, { .contactL = 1.0f, .contactR = 1.0f,
								.deltaTime = dt, .cfg = &idleCfg });
							finalRelL = ComputeLegFk(p, left);
							finalRelR = ComputeLegFk(p, right);
							worstRelStep = std::max(worstRelStep, LengthXY(finalRelL.footPos - prevRel.footPos));
							prevRel = finalRelL;
						}
						const float stopIdleErrL = LengthXY(finalRelL.footPos - gaspIdleL.footPos);
						const float stopIdleErrR = LengthXY(finalRelR.footPos - gaspIdleR.footPos);
						std::printf("  Stop->Idle pin release (9cm offset): max1fStep=%.2f cm, finalErr=(%.2f, %.2f) mm\n",
							worstRelStep * 100.0f, stopIdleErrL * 1000.0f, stopIdleErrR * 1000.0f);
						Check(worstRelStep < 0.030f, "Stop->Idle SoftReleasePins decays smoothly with zero single-frame foot snap");
						Check(stopIdleErrL < 0.002f && stopIdleErrR < 0.002f,
							"Stop->Idle settles cleanly to exact GASP Idle feet instead of retaining Stop_F pins");
					}

					// 5. Clip-switch SoftReleasePins re-acquire, low-speed swing stride compression, & grounded floor clamp
					//    (regressions for locomotion_20261208_233301.csv back-and-forth spamming & skating):
					{
						// (a) Clip switch SoftReleasePins() during moving stance: old pin decays smoothly and the
						//     incoming clip's continuously-planted foot (contact=1.0) MUST re-acquire a fresh pin
						//     within ~8 frames instead of skating unlocked for the entire stance!
						FootLockController ctrlSw;
						Transform awSw{};
						for (int s = 0; s < 5; ++s) {
							auto p = basePose;
							awSw.pos = { 0.0f, 0.025f * static_cast<float>(s), 0.0f };
							(void)ctrlSw.Apply(p, left, right, awSw, { .contactL = 1.0f, .actualSpeedMps = 1.5f,
								.effectiveClipSpeedMps = 1.5f, .deltaTime = dt });
						}
						ctrlSw.SoftReleasePins();
						bool reacquired = false;
						int reacquireFrame = -1;
						for (int s = 0; s < 12; ++s) {
							auto p = basePose;
							awSw.pos.y += 0.025f;
							const auto dbgSw = ctrlSw.Apply(p, left, right, awSw, { .contactL = 1.0f,
								.actualSpeedMps = 1.5f, .effectiveClipSpeedMps = 1.5f, .deltaTime = dt });
							if (dbgSw.lockedL) {
								reacquired = true;
								reacquireFrame = s;
								break;
							}
						}
						std::printf("  SoftReleasePins moving re-acquire: reacquired=%d frame=%d\n",
							reacquired ? 1 : 0, reacquireFrame);
						Check(reacquired && reacquireFrame <= 9,
							"SoftReleasePins allows incoming clip's planted foot to re-acquire a fresh world pin smoothly");

						// (b) Low-speed swing-arc stride compression: when actualSpeed (0.20 m/s) << clipSpeed (2.50 m/s),
						//     a lifted mid-air swing foot (z > 0.25m, y = -0.45m) MUST compress horizontally toward the hips
						//     so rapid A/D spam doesn't kick full 4 m/s strides in mid-air and yank at floor contact!
						auto swingPose = basePose;
						// Raise left foot to a lifted running swing pose (y = -0.45m behind hips, z = 0.28m).
						const LegFkSnapshot baseL = ComputeLegFk(swingPose, left);
						const Vec3 liftedSwingTgt{ baseL.footPos.x, baseL.hipsPos.y - 0.42f, 0.28f };
						Check(SolveTwoBoneLeg(swingPose, left, liftedSwingTgt), "Build synthetic lifted swing pose");
						const LegFkSnapshot swingBefore = ComputeLegFk(swingPose, left);

						// At calibrated 4.25 vs 4.25 m/s -> 1.00x stride -> mid-air swing leg stays 100% pure FK!
						FootLockController ctrlCalSwing;
						Transform awCal{};
						auto pCal = swingPose;
						(void)ctrlCalSwing.Apply(pCal, left, right, awCal, { .actualSpeedMps = 4.25f,
							.effectiveClipSpeedMps = 4.25f, .deltaTime = dt });
						const LegFkSnapshot swingCalAfter = ComputeLegFk(pCal, left);
						Check(Length(swingCalAfter.footPos - swingBefore.footPos) < 1e-4f,
							"Calibrated 1.00x running keeps lifted mid-air swing foot 100% untouched GASP FK");

						// At heavy compression (0.20 vs 2.50 m/s) -> swing arc compresses smoothly toward hips!
						FootLockController ctrlCompSwing;
						auto pComp = swingPose;
						for (int s = 0; s < 25; ++s) {
							pComp = swingPose;
							(void)ctrlCompSwing.Apply(pComp, left, right, awCal, { .actualSpeedMps = 0.20f,
								.effectiveClipSpeedMps = 2.50f, .deltaTime = dt });
						}
						const LegFkSnapshot swingCompAfter = ComputeLegFk(pComp, left);
						const float origExtent = std::abs(swingBefore.footPos.y - swingBefore.hipsPos.y);
						const float compExtent = std::abs(swingCompAfter.footPos.y - swingCompAfter.hipsPos.y);
						std::printf("  Low-speed swing stride compression: %.2fm -> %.2fm (ratio=%.2fx)\n",
							origExtent, compExtent, compExtent / std::max(0.01f, origExtent));
						Check(compExtent < origExtent * 0.70f,
							"Severe low-speed mismatch compresses mid-air swing arc horizontally (no running-in-place strides)");

						// (c) Grounded minAnkleFloorZ floor-clearance guard catches SLERP crossfade ankle dip (< 0.095m).
						auto dippedPose = basePose;
						const Vec3 lowDipTgt{ baseL.footPos.x, baseL.footPos.y, 0.068f };
						Check(SolveTwoBoneLeg(dippedPose, left, lowDipTgt), "Build synthetic SLERP-dipped pose");
						FootLockController ctrlFloor;
						FootLockController::Config floorCfg{};
						floorCfg.minAnkleFloorZ = 0.095f;
						floorCfg.lockStrength = 0.0f;
						(void)ctrlFloor.Apply(dippedPose, left, right, awCal, { .actualSpeedMps = 1.0f,
							.effectiveClipSpeedMps = 1.0f, .deltaTime = dt, .cfg = &floorCfg });
						const LegFkSnapshot floorAfter = ComputeLegFk(dippedPose, left);
						Check(floorAfter.footPos.z >= 0.094f,
							"Grounded minAnkleFloorZ prevents SLERP crossfade ankle dips from penetrating below the floor");

						// (d) SoftReleasePins clears stale tether-break awaitingLift lockout from previous clip so
						//     incoming clip's planted foot re-acquires cleanly once release offset settles.
						FootLockController ctrlStale;
						Transform awStale{};
						for (int s = 0; s < 16; ++s) {
							auto p = basePose;
							awStale.pos = { 0.0f, 0.03f * static_cast<float>(s), 0.0f };
							(void)ctrlStale.Apply(p, left, right, awStale, { .contactL = 1.0f, .actualSpeedMps = 3.0f,
								.effectiveClipSpeedMps = 3.0f, .deltaTime = dt });
						}
						// Now simulate clip switch while foot stays continuously planted (c=1.0) and capsule slows:
						ctrlStale.SoftReleasePins();
						bool reacquiredAfterStale = false;
						for (int s = 0; s < 25; ++s) {
							auto p = basePose;
							awStale.pos.y += 0.008f;
							const auto d = ctrlStale.Apply(p, left, right, awStale, { .contactL = 1.0f,
								.actualSpeedMps = 0.50f, .effectiveClipSpeedMps = 0.50f, .deltaTime = dt });
							if (d.lockedL) {
								reacquiredAfterStale = true;
								break;
							}
						}
						Check(reacquiredAfterStale,
							"SoftReleasePins clears stale previous-clip awaitingLift so incoming planted foot re-acquires cleanly");

						// (e) Slope-loop mild-ramp pelvis plunge & floor-clearance regression
						//     (locomotion_20261209_170534.csv: Run_Slope_up baked +0.33 m front foot on a mild
						//     +0.05 m ramp must NOT drive a phantom 20 cm pelvis plunge or let trailing foot clip floor).
						FootLockController ctrlSlope;
						FootLockController::Config slopeCfg{};
						slopeCfg.slopeClipWeight = 1.0f;
						slopeCfg.minAnkleFloorZ = 0.095f;
						slopeCfg.lockStrength = 0.0f;
						auto slopePose = basePose;
						const LegFkSnapshot baseR = ComputeLegFk(basePose, right);
						Check(SolveTwoBoneLeg(slopePose, left, { baseL.footPos.x, baseL.footPos.y + 0.25f, 0.33f }),
							"Build synthetic uphill slope front heel-strike (+0.33m)");
						Check(SolveTwoBoneLeg(slopePose, right, { baseR.footPos.x, baseR.footPos.y - 0.20f, 0.03f }),
							"Build synthetic uphill slope trailing foot (+0.03m)");
						TerrainInput mildRamp{};
						mildRamp.left = { true, +0.05f, { 0.0f, -0.20f, 0.98f } };
						mildRamp.right = { true, -0.02f, { 0.0f, -0.20f, 0.98f } };
						float maxSlopePelvisDrop = 0.0f;
						float minTrailZ = 9.0f;
						for (int s = 0; s < 15; ++s) {
							auto p = slopePose;
							const auto d = ctrlSlope.Apply(p, left, right, awStale, { .contactL = 1.0f,
								.actualSpeedMps = 3.8f, .effectiveClipSpeedMps = 3.8f, .deltaTime = dt, .cfg = &slopeCfg,
								.terrain = &mildRamp });
							maxSlopePelvisDrop = std::max(maxSlopePelvisDrop, d.pelvisDrop);
							minTrailZ = std::min(minTrailZ, ComputeLegFk(p, right).footPos.z);
						}
						std::printf("  SlopeClip mild ramp: maxPelvisDrop=%.1f cm, minTrailZ=%.3f m\n",
							maxSlopePelvisDrop * 100.0f, minTrailZ);
						Check(maxSlopePelvisDrop < 0.058f,
							"Slope clip on mild uphill ramp does NOT trigger phantom 15-25 cm pelvis plunge");
						Check(minTrailZ >= (0.095f - 0.02f) - 0.005f,
							"Slope clip enforces terrain-relative minAnkleFloorZ so trailing foot never clips ramp");

						// (f) Running ball-of-foot push-off stays smoothly locked up to z=0.20m when contact=0.98
						//     (prevents per-stride 3..4.8 m/s mid-push-off slip in Run_Loop_F / Run_Start_F),
						//     then unlocks immediately when contact drops on toe-off (c=0.22).
						FootLockController ctrlPush;
						Transform awPush{};
						for (int s = 0; s < 4; ++s) {
							auto p = basePose;
							(void)ctrlPush.Apply(p, left, right, awPush, { .contactL = 1.0f, .actualSpeedMps = 4.0f,
								.effectiveClipSpeedMps = 4.0f, .deltaTime = dt });
						}
						auto pushOffPose = basePose;
						Check(SolveTwoBoneLeg(pushOffPose, left, { baseL.footPos.x, baseL.footPos.y - 0.08f, 0.195f }),
							"Build synthetic ball-of-foot push-off pose (ankle z=0.195m)");
						auto pHold = pushOffPose;
						const auto dbgHold = ctrlPush.Apply(pHold, left, right, awPush, { .contactL = 0.98f,
							.actualSpeedMps = 4.0f, .effectiveClipSpeedMps = 4.0f, .deltaTime = dt });
						auto pToeOff = pushOffPose;
						const auto dbgToeOff = ctrlPush.Apply(pToeOff, left, right, awPush, { .contactL = 0.22f,
							.actualSpeedMps = 4.0f, .effectiveClipSpeedMps = 4.0f, .deltaTime = dt });
						Check(dbgHold.lockedL && !dbgToeOff.lockedL,
							"Ball-of-foot push-off (z=0.195m, c=0.98) stays locked and unlocks promptly on toe-off (c=0.22)");

						// (g) Phase-matched continuous stride switch (ClearAwaitingLift):
						//     Keeps an actively locked stance foot locked seamlessly across Start->Loop / Walk<->Run<->Sprint
						//     while clearing stale tether-break awaitingLift lockouts on the other foot!
						FootLockController ctrlPhase;
						Transform awPhase{};
						for (int s = 0; s < 4; ++s) {
							auto p = basePose;
							(void)ctrlPhase.Apply(p, left, right, awPhase, { .contactL = 1.0f, .contactR = 1.0f,
								.actualSpeedMps = 3.0f, .effectiveClipSpeedMps = 3.0f, .deltaTime = dt });
						}
						// Break both tethers with a 35 cm jump -> both feet enter awaitingLift.
						awPhase.pos = { 0.0f, 0.35f, 0.0f };
						{
							auto p = basePose;
							(void)ctrlPhase.Apply(p, left, right, awPhase, { .contactL = 1.0f, .contactR = 1.0f,
								.actualSpeedMps = 3.0f, .effectiveClipSpeedMps = 3.0f, .deltaTime = dt });
						}
						// Lift left briefly to clear left's awaitingLift and decay both release weights below 0.05,
						// while keeping right continuously planted (c=1.0) so right stays blocked by awaitingLift!
						for (int s = 0; s < 45; ++s) {
							auto p = basePose;
							(void)ctrlPhase.Apply(p, left, right, awPhase, { .contactR = 1.0f, .actualSpeedMps = 3.0f,
								.effectiveClipSpeedMps = 3.0f, .deltaTime = dt });
						}
						FootLockController::DebugState dbgPre{};
						for (int s = 0; s < 5; ++s) {
							auto p = basePose;
							dbgPre = ctrlPhase.Apply(p, left, right, awPhase, { .contactL = 1.0f, .contactR = 1.0f,
								.actualSpeedMps = 3.0f, .effectiveClipSpeedMps = 3.0f, .deltaTime = dt });
						}
						Check(dbgPre.lockedL && dbgPre.lockWeightL >= 0.85f && !dbgPre.lockedR,
							"Before ClearAwaitingLift: left is locked while right remains blocked by stale awaitingLift");
						// Now simulate phase-matched continuous gait switch: left MUST stay locked immediately
						// while right immediately unblocks and acquires a fresh pin!
						ctrlPhase.ClearAwaitingLift();
						auto pKeep = basePose;
						const auto dbgKeep = ctrlPhase.Apply(pKeep, left, right, awPhase, { .contactL = 1.0f,
							.contactR = 1.0f, .actualSpeedMps = 3.0f, .effectiveClipSpeedMps = 3.0f, .deltaTime = dt });
						Check(dbgKeep.lockedL && dbgKeep.lockWeightL >= 0.85f && dbgKeep.lockedR,
							"ClearAwaitingLift preserves active planted stance lock while unblocking stale awaitingLift foot");
					}
				}
			}
		}
	}

	void TestPelvisDynamicsAndToeArticulation()
	{
		MotionDatabase db;
		std::string err;
		Check(db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err), "Load mmdb for pelvis/toe test");
		if (db.Empty()) return;

		auto findClip = [&](const char* name) -> int {
			for (std::size_t i = 0; i < db.clips.size(); ++i) {
				if (db.clips[i].name == name) return static_cast<int>(i);
			}
			return -1;
		};

		const int idleIdx = findClip("M_Relaxed_Stand_Idle_Loop");
		const int walkIdx = findClip("M_Relaxed_Walk_Loop_F");
		const int runIdx = findClip("M_Relaxed_Run_Loop_F");
		const int sprintIdx = findClip("M_Relaxed_Sprint_Loop_F");
		Check(idleIdx >= 0 && walkIdx >= 0 && runIdx >= 0 && sprintIdx >= 0, "Locate Idle and all three forward travel loops");
		if (idleIdx < 0 || walkIdx < 0 || runIdx < 0 || sprintIdx < 0) return;

		std::vector<std::string> rels{
			db.clips[static_cast<std::size_t>(idleIdx)].glbRelPath,
			db.clips[static_cast<std::size_t>(walkIdx)].glbRelPath,
			db.clips[static_cast<std::size_t>(runIdx)].glbRelPath,
			db.clips[static_cast<std::size_t>(sprintIdx)].glbRelPath,
		};
		ClipLibrary lib;
		Check(LoadClipLibrary(db.rootDir, rels, lib, err), "Load forward travel GLBs for pelvis/toe test");
		if (!lib.Valid()) return;

		std::unordered_map<std::string, int> byName;
		const auto names = lib.skeleton->joint_names();
		for (int i = 0; i < lib.NumJoints(); ++i) {
			byName[ToLower(names[i])] = i;
		}

		const LegChainIndices left{
			byName["com"], byName["c_hips"], byName["l_thigh"], byName["l_calf"], byName["l_foot"], byName["l_toe"]
		};
		const LegChainIndices right{
			byName["com"], byName["c_hips"], byName["r_thigh"], byName["r_calf"], byName["r_foot"], byName["r_toe"]
		};
		Check(left.HasToe() && right.HasToe(), "Left & Right leg chains bind L_Toe and R_Toe on Starfield skeleton");

		ozz::animation::SamplingJob::Context ctx(lib.NumJoints());
		std::vector<ozz::math::SoaTransform> soa(static_cast<std::size_t>(lib.skeleton->num_soa_joints()));
		auto samplePose = [&](std::size_t animIdx, float ratio) {
			ozz::animation::SamplingJob job;
			job.animation = lib.animations[animIdx].get();
			job.context = &ctx;
			job.ratio = std::clamp(ratio, 0.0f, 1.0f);
			job.output = ozz::make_span(soa);
			(void)job.Run();
			std::vector<JointTrs> trs;
			UnpackSoaToTrs(soa, lib.NumJoints(), trs);
			std::vector<InertialPoseJoint> out(static_cast<std::size_t>(lib.NumJoints()));
			for (int i = 0; i < lib.NumJoints(); ++i) {
				for (int k = 0; k < 3; ++k) out[static_cast<std::size_t>(i)].pos[k] = trs[static_cast<std::size_t>(i)].pos[k];
				for (int k = 0; k < 4; ++k) out[static_cast<std::size_t>(i)].rot[k] = trs[static_cast<std::size_t>(i)].rot[k];
			}
			return out;
		};

		auto computeToeState = [](const std::vector<InertialPoseJoint>& pose, const LegChainIndices& chain,
		                          Vec3& outToePos, Vec3& outToeFwd) {
			const LegFkSnapshot fk = ComputeLegFk(pose, chain);
			const auto& jToe = pose[static_cast<std::size_t>(chain.toe)];
			outToePos = fk.footPos + OSF::Locomotion::RigMath::QuatRotate(fk.footRot, { jToe.pos[0], jToe.pos[1], jToe.pos[2] });
			float toeW[4];
			OSF::Locomotion::Math::QuatMul(fk.footRot, jToe.rot, toeW);
			outToeFwd = OSF::Locomotion::RigMath::Normalize(OSF::Locomotion::RigMath::QuatRotate(toeW, { 1.0f, 0.0f, 0.0f }));
		};

		const auto idlePose = samplePose(0, 0.0f);
		const LegFkSnapshot baseL = ComputeLegFk(idlePose, left);
		const LegFkSnapshot baseR = ComputeLegFk(idlePose, right);
		constexpr float dt = 1.0f / 60.0f;
		const Transform aw{};

		// 1. Secondary Pelvis Impact Spring: continuous impact scaling, zero overshoot, and floor-locked feet!
		{
			auto runLanding = [&](float impactSpd, float gravityG, bool suit, bool combat,
			                      float& outPeakDipMm, int& outPeakFrame, float& outMaxFootErrMm,
			                      float& outPeakFootErrMm, float& outMaxOvershootMm, float& outEndDipMm) {
				FootLockController ctrl;
				FootLockController::Config cfg{};
				cfg.lockStrength = 0.0f;
				outPeakDipMm = 0.0f;
				outPeakFrame = 0;
				outMaxFootErrMm = 0.0f;
				outPeakFootErrMm = 0.0f;
				outMaxOvershootMm = 0.0f;
				outEndDipMm = 0.0f;
				for (int s = 0; s < 45; ++s) {
					auto p = idlePose;
					PelvisDynamicsInput dyn{};
					dyn.enabled = true;
					dyn.gravityScaleG = gravityG;
					dyn.justTouchedDown = (s == 0);
					dyn.isLandingPose = (s < 24);
					dyn.impactSpeedMps = impactSpd;
					dyn.isHeavyLanding = (impactSpd >= 9.8f);
					dyn.wearingSpacesuit = suit;
					dyn.isCombatLowerOnly = combat;
					const auto dbg = ctrl.Apply(p, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f, .deltaTime = dt,
						.cfg = &cfg, .dyn = &dyn });
					const float dipMm = -dbg.pelvisDynZ * 1000.0f;
					const LegFkSnapshot fkL = ComputeLegFk(p, left);
					const LegFkSnapshot fkR = ComputeLegFk(p, right);
					const float curFootErr = std::max(
						std::abs(fkL.footPos.z - baseL.footPos.z),
						std::abs(fkR.footPos.z - baseR.footPos.z)) * 1000.0f;
					if (dipMm > outPeakDipMm) {
						outPeakDipMm = dipMm;
						outPeakFrame = s;
						outPeakFootErrMm = curFootErr;
					}
					outMaxOvershootMm = std::max(outMaxOvershootMm, dbg.pelvisDynZ * 1000.0f);
					outEndDipMm = std::abs(dbg.pelvisDynZ) * 1000.0f;
					outMaxFootErrMm = std::max(outMaxFootErrMm, curFootErr);
					Check(fkL.calfPos.y > fkL.thighPos.y && fkR.calfPos.y > fkR.thighPos.y,
						"Knees flex cleanly forward (+Y) during pelvis landing compression");
				}
			};

			float hopMm = 0, jumpMm = 0, cliffMm = 0;
			int hopF = 0, jumpF = 0, cliffF = 0;
			float footErr = 0, peakFootErr = 0, overMm = 0, endMm = 0;
			runLanding(3.0f, 1.0f, false, false, hopMm, hopF, footErr, peakFootErr, overMm, endMm);
			runLanding(7.8f, 1.0f, false, false, jumpMm, jumpF, footErr, peakFootErr, overMm, endMm);
			runLanding(11.0f, 1.0f, false, false, cliffMm, cliffF, footErr, peakFootErr, overMm, endMm);
			std::printf("  PelvisImpact 1G: hop=%.1fmm@f%d, jump=%.1fmm@f%d, cliff=%.1fmm@f%d | peakFootErr=%.2fmm maxFootErr=%.2fmm over=%.2fmm end=%.2fmm\n",
				hopMm, hopF, jumpMm, jumpF, cliffMm, cliffF, peakFootErr, footErr, overMm, endMm);
			Check(hopMm > 6.0f && hopMm < jumpMm && jumpMm > 38.0f && jumpMm < cliffMm && cliffMm <= 95.0f,
				"Landing pelvis compression scales strictly monotonically across hop < jump < cliff at raised defaults");
			Check(jumpF >= 2 && jumpF <= 10, "1G landing impact reaches peak compression in ~35..170ms");
			Check(peakFootErr < 0.5f && footErr < 3.5f,
				"Planted feet stay welded to exact floor height at peak compression (0.0mm) and within soft-knee margin");
			Check(overMm < 0.5f && endMm < 2.0f, "Critically-damped pelvis impact spring recovers smoothly with zero overshoot");

			// Gravity differentiation (0.16G Luna vs 1.0G Earth vs 2.0G High-G) + spacesuit + combat attenuation:
			float lunaMm = 0, earthMm = 0, highGMm = 0, suitMm = 0, combatMm = 0;
			int lunaF = 0, earthF = 0, highGF = 0, dummyF = 0;
			float d1 = 0, d1b = 0, d2 = 0, d3 = 0;
			runLanding(7.5f, 0.16f, false, false, lunaMm, lunaF, d1, d1b, d2, d3);
			runLanding(7.5f, 1.00f, false, false, earthMm, earthF, d1, d1b, d2, d3);
			runLanding(7.5f, 2.00f, false, false, highGMm, highGF, d1, d1b, d2, d3);
			runLanding(7.5f, 1.00f, true, false, suitMm, dummyF, d1, d1b, d2, d3);
			runLanding(7.5f, 1.00f, false, true, combatMm, dummyF, d1, d1b, d2, d3);
			std::printf("  PelvisImpact Gravity/Suit/Combat @7.5m/s: Luna=%.1fmm@f%d Earth=%.1fmm@f%d HighG=%.1fmm@f%d Suit=%.1fmm Combat=%.1fmm\n",
				lunaMm, lunaF, earthMm, earthF, highGMm, highGF, suitMm, combatMm);
			Check(lunaMm < earthMm && earthMm < highGMm, "High-G landings compress deeper than Earth, and Earth deeper than Luna");
			Check(lunaF >= earthF, "Low-G moon landing spring peaks slower/floatier than 1G Earth");
			Check(suitMm > earthMm * 1.05f, "Spacesuit adds subtle physical mass to landing compression");
			Check(combatMm > 15.0f && combatMm < earthMm * 0.72f, "Combat lower-body mode attenuates impact dip to keep aim steady");

			// PelvisDynamicsScale tuning check: 0.0 disables cleanly; 2.0 scales visibly stronger while keeping feet welded.
			{
				auto runScaled = [&](float scale, float& outPeakMm, float& outFootErrMm) {
					FootLockController ctrl;
					FootLockController::Config cfg{};
					cfg.lockStrength = 0.0f;
					cfg.pelvisDynamicsScale = scale;
					outPeakMm = 0.0f;
					outFootErrMm = 0.0f;
					for (int s = 0; s < 40; ++s) {
						auto p = idlePose;
						PelvisDynamicsInput dyn{};
						dyn.enabled = true;
						dyn.gravityScaleG = 1.0f;
						dyn.justTouchedDown = (s == 0);
						dyn.isLandingPose = (s < 24);
						dyn.impactSpeedMps = 6.6f;
						const auto dbg = ctrl.Apply(p, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f,
							.deltaTime = dt, .cfg = &cfg, .dyn = &dyn });
						outPeakMm = std::max(outPeakMm, -dbg.pelvisDynZ * 1000.0f);
						const LegFkSnapshot fkL = ComputeLegFk(p, left);
						const LegFkSnapshot fkR = ComputeLegFk(p, right);
						outFootErrMm = std::max(outFootErrMm,
							std::max(std::abs(fkL.footPos.z - baseL.footPos.z),
							         std::abs(fkR.footPos.z - baseR.footPos.z)) * 1000.0f);
					}
				};
				float dip0 = 0, dip1 = 0, dip2 = 0, err0 = 0, err1 = 0, err2 = 0;
				runScaled(0.0f, dip0, err0);
				runScaled(1.0f, dip1, err1);
				runScaled(2.0f, dip2, err2);
				std::printf("  PelvisDynamicsScale @6.6m/s: 0.0x=%.1fmm, 1.0x=%.1fmm, 2.0x=%.1fmm (footErr2x=%.2fmm)\n",
					dip0, dip1, dip2, err2);
				Check(dip0 < 0.05f, "PelvisDynamicsScale = 0.0 disables pelvis spring cleanly");
				Check(dip1 > 36.0f && dip2 > dip1 * 1.45f && dip2 <= 125.0f,
					"PelvisDynamicsScale = 2.0 scales landing dip stronger within safe ceiling");
				Check(err2 < 3.5f, "PelvisDynamicsScale = 2.0 keeps planted feet locked to floor Z");
				float previous = 0.0f;
				for (int pct = 5; pct <= OSF::Locomotion::Config::BodyPercentages::kMaxWeightTransfer; pct += 5) {
					float dip = 0, error = 0;
					runScaled(pct / 100.0f, dip, error);
					Check(dip > previous && error < 3.5f, "Weight transfer increases impact without lifting the support foot");
					previous = dip;
				}

				// A foot that planted while the effect was off must not strike again on re-enable.
				FootLockController ctrl;
				auto step = [&](float strength, float contact) {
					auto p = idlePose;
					FootLockController::Config cfg{};
					cfg.pelvisDynamicsScale = strength;
					PelvisDynamicsInput dyn{};
					dyn.enabled = true;
					return ctrl.Apply(p, left, right, aw, { .contactL = contact, .contactR = 1, .actualSpeedMps = 5,
						.effectiveClipSpeedMps = 5, .deltaTime = dt, .cfg = &cfg, .dyn = &dyn }).pelvisDynZ;
				};
				for (int i = 0; i < 16; ++i) step(1, 0);
				step(0, 1);
				Check(step(1, 1) == 0, "Enabling weight transfer never replays a plant");
				for (int i = 0; i < 16; ++i) step(1, 0);
				Check(step(1, 1) < 0, "The next real plant still transfers weight");
			}
		}

		// 2. Hard-stop / 180-deg pivot braking weight drop & foot-strike micro-compression:
		{
			FootLockController ctrlBrake;
			FootLockController::Config cfg{};
			cfg.lockStrength = 0.0f;
			float peakBrakeMm = 0.0f;
			float maxBrakeFootErrMm = 0.0f;
			for (int s = 0; s < 20; ++s) {
				auto p = idlePose;
				PelvisDynamicsInput dyn{};
				dyn.enabled = true;
				dyn.gravityScaleG = 1.0f;
				dyn.inReversalBrake = true;
				dyn.forwardDecelMps2 = 18.0f;
				const auto dbg = ctrlBrake.Apply(p, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f,
					.actualSpeedMps = 2.5f, .effectiveClipSpeedMps = 2.5f, .deltaTime = dt, .cfg = &cfg, .dyn = &dyn });
				peakBrakeMm = std::max(peakBrakeMm, -dbg.pelvisDynZ * 1000.0f);
				const LegFkSnapshot fkL = ComputeLegFk(p, left);
				maxBrakeFootErrMm = std::max(maxBrakeFootErrMm, std::abs(fkL.footPos.z - baseL.footPos.z) * 1000.0f);
			}
			float recoveredMm = 99.0f;
			for (int s = 0; s < 40; ++s) {
				auto p = idlePose;
				PelvisDynamicsInput dyn{};
				dyn.enabled = true;
				dyn.gravityScaleG = 1.0f;
				const auto dbg = ctrlBrake.Apply(p, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f, .deltaTime = dt,
					.cfg = &cfg, .dyn = &dyn });
				recoveredMm = std::abs(dbg.pelvisDynZ) * 1000.0f;
			}
			std::printf("  PelvisBrake 18 m/s^2: peakDip=%.1fmm, footErr=%.2fmm, recovered=%.2fmm\n",
				peakBrakeMm, maxBrakeFootErrMm, recoveredMm);
			Check(peakBrakeMm > 16.0f && peakBrakeMm < 40.0f, "180-deg braking drops COM smoothly 1.6..4.0 cm into the plant");
			Check(maxBrakeFootErrMm < 3.5f, "Braking dip keeps planted feet locked to floor Z within soft-knee margin");
			Check(recoveredMm < 1.0f, "Braking dip recovers smoothly back to 0 when deceleration finishes");

			// Foot-strike micro-compression: High-G sprint > Low-G sprint, and zero phantom dip at Idle!
			auto measureStepPulse = [&](float speed, float gravityG) {
				FootLockController ctrlStep;
				FootLockController::Config scfg{};
				scfg.lockStrength = 0.0f;
				float peakMm = 0.0f;
				for (int s = 0; s < 36; ++s) {
					auto p = idlePose;
					// Seed contact on s=0 (cL=1,cR=0), swing L on s=1..8, strike L on s=9..17, swing R -> strike R on s=22..30.
					const float cL = (s == 0 || (s >= 9 && s <= 20)) ? 1.0f : 0.0f;
					const float cR = (s >= 22) ? 1.0f : 0.0f;
					PelvisDynamicsInput dyn{};
					dyn.enabled = true;
					dyn.gravityScaleG = gravityG;
					const auto dbg = ctrlStep.Apply(p, left, right, aw, { .contactL = cL, .contactR = cR,
						.actualSpeedMps = speed, .effectiveClipSpeedMps = speed, .deltaTime = dt, .cfg = &scfg,
						.dyn = &dyn });
					if (s == 0) {
						Check(std::abs(dbg.pelvisDynZ) < 1e-4f, "Foot-strike detector never emits a phantom frame-0 pulse");
					}
					peakMm = std::max(peakMm, -dbg.pelvisDynZ * 1000.0f);
				}
				return peakMm;
			};
			const float idleStepMm = measureStepPulse(0.0f, 1.0f);
			const float lunaStepMm = measureStepPulse(5.8f, 0.16f);
			const float earthStepMm = measureStepPulse(5.8f, 1.0f);
			const float highGStepMm = measureStepPulse(5.8f, 2.0f);
			std::printf("  FootStrike micro-dip: idle=%.2fmm, Luna=%.2fmm, Earth=%.2fmm, HighG=%.2fmm\n",
				idleStepMm, lunaStepMm, earthStepMm, highGStepMm);
			Check(idleStepMm < 0.05f, "Idle produces zero foot-strike pelvis chatter");
			Check(lunaStepMm < earthStepMm && earthStepMm < highGStepMm && highGStepMm < 23.0f,
				"Sprint foot-strike micro-compression scales smoothly with planetary gravity (Luna < Earth < High-G)");
		}

		// 3. Airborne takeoff release mid-compression + stair flexion safety guard:
		{
			FootLockController ctrlAir;
			FootLockController::Config cfg{};
			cfg.lockStrength = 0.0f;
			auto pImpact = idlePose;
			for (int s = 0; s < 5; ++s) {
				pImpact = idlePose;
				PelvisDynamicsInput dyn{};
				dyn.enabled = true;
				dyn.justTouchedDown = (s == 0);
				dyn.isLandingPose = true;
				dyn.impactSpeedMps = 9.5f;
				(void)ctrlAir.Apply(pImpact, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f, .deltaTime = dt,
					.cfg = &cfg, .dyn = &dyn });
			}
			const float preTakeoffComZ = pImpact[static_cast<std::size_t>(left.com)].pos[2];
			Check(preTakeoffComZ < idlePose[static_cast<std::size_t>(left.com)].pos[2] - 0.025f,
				"Mid-landing compression lowers COM > 2.5 cm before bunny-hop takeoff");
			auto pHop0 = idlePose;
			ctrlAir.ApplyAirborneRelease(pHop0, left, right, aw, dt);
			const float hopJumpZ = std::abs(pHop0[static_cast<std::size_t>(left.com)].pos[2] - preTakeoffComZ);
			Check(hopJumpZ < 0.015f, "Bunny-hop takeoff decays dynamic pelvis compression smoothly without 1-frame snap");
			auto pMid = idlePose;
			for (int s = 0; s < 25; ++s) {
				pMid = idlePose;
				ctrlAir.ApplyAirborneRelease(pMid, left, right, aw, dt);
			}
			Check(std::abs(pMid[static_cast<std::size_t>(left.com)].pos[2] - idlePose[static_cast<std::size_t>(left.com)].pos[2]) < 1e-4f,
				"ApplyAirborneRelease settles dynamic pelvis compression back to clean zero-offset no-op in mid-flight");
		}

		// 4. Mirrored L_Toe / R_Toe symmetry test (ApplyToeBendActorSpace):
		{
			auto pSym = idlePose;
			Vec3 posL0, fwdL0, posR0, fwdR0;
			computeToeState(pSym, left, posL0, fwdL0);
			computeToeState(pSym, right, posR0, fwdR0);
			const float pitchL0 = std::asin(std::clamp(fwdL0.z, -1.0f, 1.0f)) * 57.29578f;
			const float pitchR0 = std::asin(std::clamp(fwdR0.z, -1.0f, 1.0f)) * 57.29578f;

			Check(ApplyToeBendActorSpace(pSym, left, baseL.footRot, { 0.0f, 0.0f, 1.0f }, 20.0f * 0.0174532925f),
				"ApplyToeBendActorSpace succeeds on L_Toe");
			Check(ApplyToeBendActorSpace(pSym, right, baseR.footRot, { 0.0f, 0.0f, 1.0f }, 20.0f * 0.0174532925f),
				"ApplyToeBendActorSpace succeeds on R_Toe");

			Vec3 posL1, fwdL1, posR1, fwdR1;
			computeToeState(pSym, left, posL1, fwdL1);
			computeToeState(pSym, right, posR1, fwdR1);
			const float dPitchL = std::asin(std::clamp(fwdL1.z, -1.0f, 1.0f)) * 57.29578f - pitchL0;
			const float dPitchR = std::asin(std::clamp(fwdR1.z, -1.0f, 1.0f)) * 57.29578f - pitchR0;
			std::printf("  ToeBend +20d symmetry: dPitchL=%+.2fd dPitchR=%+.2fd\n", dPitchL, dPitchR);
			Check(std::abs(dPitchL - 20.0f) < 0.5f && std::abs(dPitchR - 20.0f) < 0.5f,
				"ApplyToeBendActorSpace pitches BOTH mirrored Starfield L_Toe and R_Toe upward by exact +20 deg");
		}

		// 5. Flat Idle invariance: toe articulation leaves Stand_Idle_Loop 100% pure untouched FK!
		{
			FootLockController ctrlIdle;
			FootLockController::Config cfg{};
			cfg.lockStrength = 0.0f;
			auto pIdle = idlePose;
			const auto dbg = ctrlIdle.Apply(pIdle, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f, .deltaTime = dt,
				.cfg = &cfg });
			Check(std::abs(dbg.toeBendDegL) < 0.05f && std::abs(dbg.toeBendDegR) < 0.05f,
				"Flat Stand_Idle_Loop produces 0.0 deg toe articulation (leaves neutral flat sole untouched)");
		}

		// 6. Real retargeted Walk_Loop_F & Run_Loop_F push-off heel-to-toe roll articulation:
		//    Verify raw FK toe tips penetrate below the floor during push-off, while ToeArticulation
		//    smoothly dorsiflexes toes upward to keep tips above the floor, leaves heel-strike untouched,
		//    and returns to 0.0 deg during high mid-air swing!
		{
			auto verifyGaitCycle = [&](std::size_t animIdx, int dbClipIdx, float speedMps, const char* label) {
				const auto& clip = db.clips[static_cast<std::size_t>(dbClipIdx)];
				FootLockController ctrl;
				FootLockController::Config cfg{};
				cfg.lockStrength = 0.0f;  // isolate pure toe articulation on exact mocap frames

				float rawMinTipZ = 1.0f;
				float artMinTipZ = 1.0f;
				float peakBendDeg = 0.0f;
				float heelStrikeBendDeg = 0.0f;
				float maxHighSwingBendDeg = 0.0f;
				int   highSwingFrames = 0;
				const float dur = std::max(0.1f, clip.DurationSec());
				const int totalSteps = std::min<int>(static_cast<int>(dur * 60.0f), 140);
				for (int s = 0; s < totalSteps; ++s) {
					const float tSec = static_cast<float>(s) * dt;
					const float ratio = std::clamp(tSec / dur, 0.0f, 1.0f);
					auto p = samplePose(animIdx, ratio);
					const auto mfIdx = static_cast<std::uint32_t>(
						std::clamp<int>(static_cast<int>(std::floor(tSec * clip.fps)), 0, static_cast<int>(clip.frameCount) - 1));
					const auto& mf = db.frames[clip.startFrameIndex + mfIdx];

					Vec3 rawToePos, rawToeFwd;
					computeToeState(p, left, rawToePos, rawToeFwd);
					const float rawTipZ = rawToePos.z + rawToeFwd.z * 0.105f;
					if (rawToePos.z < 0.06f) {
						rawMinTipZ = std::min(rawMinTipZ, rawTipZ);
					}

					const auto dbg = ctrl.Apply(p, left, right, aw, { .contactL = mf.contactL, .contactR = mf.contactR,
						.actualSpeedMps = speedMps, .effectiveClipSpeedMps = speedMps, .deltaTime = dt, .cfg = &cfg });

					Vec3 artToePos, artToeFwd;
					computeToeState(p, left, artToePos, artToeFwd);
					const float artTipZ = artToePos.z + artToeFwd.z * 0.105f;
					if (rawToePos.z < 0.06f) {
						artMinTipZ = std::min(artMinTipZ, artTipZ);
					}
					peakBendDeg = std::max(peakBendDeg, dbg.toeBendDegL);
					if (s == 0 && rawToeFwd.z > 0.35f) {
						heelStrikeBendDeg = std::abs(dbg.toeBendDegL);
					}
					if (rawToePos.z > 0.22f) {
						++highSwingFrames;
						if (highSwingFrames >= 4) {
							maxHighSwingBendDeg = std::max(maxHighSwingBendDeg, std::abs(dbg.toeBendDegL));
						}
					} else {
						highSwingFrames = 0;
					}
				}
				std::printf("  ToeArticulation %s: rawMinTipZ=%+.1fmm -> artMinTipZ=%+.1fmm, peakBend=%+.1fd, heelStrike=%.2fd, highSwing=%.2fd\n",
					label, rawMinTipZ * 1000.0f, artMinTipZ * 1000.0f, peakBendDeg, heelStrikeBendDeg, maxHighSwingBendDeg);
				Check(rawMinTipZ < 0.002f, "Raw GASP push-off toe tip dips to/below floor prior to toe articulation");
				Check(peakBendDeg > 8.0f && peakBendDeg <= 46.5f, "Push-off heel-to-toe roll smoothly dorsiflexes L_Toe upward");
				Check(artMinTipZ > rawMinTipZ + 0.006f && artMinTipZ >= 0.004f,
					"Toe articulation lifts boot toe tip cleanly above the floor during push-off");
				Check(heelStrikeBendDeg < 1.0f, "Heel-strike toes-up pose remains untouched");
				Check(maxHighSwingBendDeg < 1.0f, "High mid-air swing decays cleanly back to pure GASP FK");
			};

			verifyGaitCycle(1, walkIdx, 1.70f, "Walk_Loop_F");
			verifyGaitCycle(2, runIdx, 4.25f, "Run_Loop_F");
		}

		// Compare the same planted frames with and without forefoot roll.
		// The ankle can advance slightly as the heel rises, but the toe should
		// travel less while it supports the body.
		auto checkRoll = [&](int clipIndex, int anim, float speed) {
			const auto& clip = db.clips[clipIndex];
			const float root = db.frames[clip.startFrameIndex].rootSpeedXY;
			QueryFeatures query{};
			query.isMoving = true;
			const auto limits = MotionMatcher::GetGroundedLimits(clip, query, false);
			const float rate = MotionMatcher::ComputeGroundedPlayRate(speed, root, 1.0f,
				false, false, true, true, 1.0f, false, false, false, false, limits);
			FootLockController controllers[2];
			Vec3 previous[2]{};
			float distance[2]{};
			float maxReach = 0.0f;
			bool wasPlanted = false;
			int samples = 0;
			for (int i = 0; i < 240; ++i) {
				Transform world{};
				world.pos.y = speed * i / 120.0f;
				const float phase = std::fmod(i * rate / (120.0f * clip.DurationSec()), 1.0f);
				const auto pose = samplePose(anim, phase);
				const auto& frame = db.frames[clip.startFrameIndex + std::lround(phase * (clip.frameCount - 1))];
				Vec3 toes[2]{};
				bool planted = true;
				for (int j = 0; j < 2; ++j) {
					auto p = pose;
					FootLockController::Config cfg{};
					cfg.followToeRoll = j == 1 && limits.followToeRoll;
					cfg.maxStrideScale = limits.maxStrideScale;
					const auto dbg = controllers[j].Apply(p, left, right, world, { .contactL = frame.contactL,
						.contactR = frame.contactR, .actualSpeedMps = speed, .effectiveClipSpeedMps = rate * root,
						.deltaTime = 1.0f / 120, .cfg = &cfg });
					if (j == 1 && i >= 120) {
						Check(std::abs(dbg.strideScale * rate * root - speed) < 0.01f, "Stride covers ground at reduced cadence");
						for (const auto& leg : { left, right }) {
							const auto fk = ComputeLegFk(p, leg);
							maxReach = std::max(maxReach, Length(fk.footPos - fk.thighPos) / (fk.upperLen + fk.lowerLen));
						}
					}
					Vec3 fwd{};
					computeToeState(p, left, toes[j], fwd);
					toes[j] = TransformPoint(world, toes[j]);
					planted &= dbg.lockedL && dbg.lockWeightL >= 0.95f && toes[j].z < 0.04f;
				}
				if (planted && wasPlanted) {
					for (int j = 0; j < 2; ++j) distance[j] += LengthXY(toes[j] - previous[j]);
					++samples;
				}
				for (int j = 0; j < 2; ++j) previous[j] = toes[j];
				wasPlanted = planted;
			}
			std::printf("  %s: %d planted samples, toe travel %.2f -> %.2f cm\n",
				clip.name.c_str(), samples, 100 * distance[0], 100 * distance[1]);
			Check(samples > 10 && distance[1] < distance[0], "Forefoot roll reduces planted toe drift");
			Check(maxReach < 0.995f, "Longer steps keep both knees bent");
		};
		checkRoll(runIdx, 2, OSF::Locomotion::Movement::kJogSpeedMps);
		checkRoll(sprintIdx, 3, OSF::Locomotion::Movement::kSprintSpeedMps);

		// A walk on flat ground should show the clip's own legs. Lowering the hips for every pinned step
		// bent Epic's 10 degree knee to 27, and letting go of a lagging ankle jerked it 6 cm at each toe-off.
		// Shorter steps keep that, and a planted toe must not slide back with the rest of the step.
		for (const float stride : { 1.0f, 0.9f, 0.8f, 0.72f }) for (const int hz : { 30, 60, 120 }) {
			const auto& clip = db.clips[walkIdx];
			const float speed = db.frames[clip.startFrameIndex].rootSpeedXY;
			QueryFeatures query{};
			query.isMoving = true;
			query.walkStrideScale = stride;
			FootLockController ctrl;
			FootLockController::Config cfg{};
			const auto limits = MotionMatcher::GetGroundedLimits(clip, query, false);
			cfg.followToeRoll = limits.followToeRoll;
			cfg.shortSteps = limits.strideScale < 1.0f;
			Check(cfg.followToeRoll, "A straight walk rolls onto the forefoot");
			float straightest[2]{ 180.0f, 180.0f };
			float worstJerk = 0.0f;
			int planted = 0, pinned = 0;
			float toeFurthest[2]{}, slideBack = 0.0f, hipRise = 0.0f;
			Vec3 history[2][2][2]{};
			for (int i = 0; i < 8 * hz; ++i) {
				Transform world{};
				world.pos.y = speed * i / hz;
				const float phase = std::fmod(i / (hz * stride * clip.DurationSec()), 1.0f);
				auto pose = samplePose(1, phase);
				const LegFkSnapshot before[2]{ ComputeLegFk(pose, left), ComputeLegFk(pose, right) };
				const auto& frame = db.frames[clip.startFrameIndex + std::lround(phase * (clip.frameCount - 1))];
				const auto dbg = ctrl.Apply(pose, left, right, world, { .contactL = frame.contactL,
					.contactR = frame.contactR, .actualSpeedMps = speed, .effectiveClipSpeedMps = speed / stride,
					.deltaTime = 1.0f / hz, .cfg = &cfg });
				const LegFkSnapshot after[2]{ ComputeLegFk(pose, left), ComputeLegFk(pose, right) };
				hipRise += (after[0].hipsPos.z - before[0].hipsPos.z) / (8 * hz);
				const float contact[2]{ frame.contactL, frame.contactR };
				const float lock[2]{ dbg.lockWeightL, dbg.lockWeightR };
				for (int side = 0; side < 2; ++side) {
					float jerk[2]{};
					for (int stage = 0; stage < 2; ++stage) {
						const auto& fk = stage ? after[side] : before[side];
						const float bend = std::acos(std::clamp(Dot(Normalize(fk.calfPos - fk.thighPos),
							Normalize(fk.footPos - fk.calfPos)), -1.0f, 1.0f)) * 57.29578f;
						auto& past = history[side][stage];
						const Vec3 knee = fk.calfPos - fk.hipsPos;
						jerk[stage] = Length(knee - past[0] * 2.0f + past[1]);
						past[1] = past[0];
						past[0] = knee;
						if (i >= hz) straightest[stage] = std::min(straightest[stage], bend);
					}
					Vec3 toe{}, toeFwd{};
					computeToeState(pose, side == 0 ? left : right, toe, toeFwd);
					toe = TransformPoint(world, toe);
					toeFurthest[side] = std::max(toeFurthest[side], toe.y);
					if (i >= hz) {
						slideBack = std::max(slideBack, toeFurthest[side] - toe.y);
						worstJerk = std::max(worstJerk, jerk[1] - jerk[0]);
						if (contact[side] >= 0.95f) {
							++planted;
							pinned += lock[side] > 0.9f;
						}
					}
				}
			}
			std::printf("  Walk_Loop_F, %.0f%% steps at %d Hz: straightest knee %.1f -> %.1f deg, added jerk %.2f cm, "
				"pinned %d of %d, toe slides back %.2f cm, hips %+.2f cm\n",
				100 * stride, hz, straightest[0], straightest[1], 100 * worstJerk, pinned, planted, 100 * slideBack, 100 * hipRise);
			Check(straightest[1] < straightest[0] + 5.0f, "Walking knees straighten nearly as far as the clip's");
			// A pop is as large at any frame rate. Below 120 Hz the quicker swing of short steps looks like one.
			if (stride == 1.0f || hz == 120) Check(worstJerk < 0.02f, "Letting go of a walking boot does not jerk the knee");
			Check(slideBack < 0.08f, "The toe holds its place until the walking boot leaves");
			if (stride < 1.0f) Check(hipRise > 0.0f, "Short steps raise the hips instead of bending the knees");
			Check(pinned > planted * 0.8f, "Walking boots stay pinned while they carry weight");
		}

		// 7. Uphill & Downhill 22-deg Ramp Toe Conformance + Airborne Toe Release:
		{
			const float rad22 = 22.0f * 0.0174532925f;
			const Vec3 uphillN{ 0.0f, -std::sin(rad22), std::cos(rad22) };
			const Vec3 downhillN{ 0.0f, +std::sin(rad22), std::cos(rad22) };

			// 7a. Uphill 22-deg push-off (contact=0 -> partial ankle tilt, ball near ramp): toes must
			//     dorsiflex upward along the ramp plane so tips never plunge into the uphill slope!
			FootLockController ctrlUp;
			FootLockController::Config cfg{};
			cfg.lockStrength = 0.0f;
			TerrainInput upRamp{};
			upRamp.left = { true, 0.0f, uphillN };
			upRamp.right = { true, 0.0f, uphillN };
			FootLockController::DebugState dbgUp{};
			auto pUp = idlePose;
			// Lift foot into real Run_Loop_F push-off (t=0.15s: footZ=0.157m, toeZ=0.019m, toePitch=-12.1d).
			const float runDur = std::max(0.1f, db.clips[static_cast<std::size_t>(runIdx)].DurationSec());
			const auto runPushPose = samplePose(2, std::clamp(0.15f / runDur, 0.0f, 1.0f));
			for (int s = 0; s < 16; ++s) {
				pUp = runPushPose;
				dbgUp = ctrlUp.Apply(pUp, left, right, aw, { .contactL = 0.10f, .contactR = 0.10f, .actualSpeedMps = 2.5f,
					.effectiveClipSpeedMps = 2.5f, .deltaTime = dt, .cfg = &cfg, .terrain = &upRamp });
			}
			std::printf("  ToeArticulation 22d uphill push-off: bendL=%+.1fd\n", dbgUp.toeBendDegL);
			Check(dbgUp.toeBendDegL > 12.0f, "22-deg uphill ramp push-off dorsiflexes L_Toe strongly to clear slope");

			// Airborne release from bent toe decays smoothly with zero 1-frame snap!
			auto pRel = runPushPose;
			Vec3 p0Pos, p0Fwd, p1Pos, p1Fwd;
			computeToeState(pUp, left, p0Pos, p0Fwd);
			ctrlUp.ApplyAirborneRelease(pRel, left, right, aw, dt);
			computeToeState(pRel, left, p1Pos, p1Fwd);
			const float relStepDeg = std::acos(std::clamp(Dot(p0Fwd, p1Fwd), -1.0f, 1.0f)) * 57.29578f;
			Check(relStepDeg < 12.0f, "ApplyAirborneRelease decays bent toe smoothly without a single-frame snap");
			for (int s = 0; s < 25; ++s) {
				auto pMid = runPushPose;
				ctrlUp.ApplyAirborneRelease(pMid, left, right, aw, dt);
			}

			// 7b. Downhill 22-deg planted stance with toes-up pose: gently conforms toes down toward slope plane.
			FootLockController ctrlDn;
			TerrainInput dnRamp{};
			dnRamp.left = { true, 0.0f, downhillN };
			dnRamp.right = { true, 0.0f, downhillN };
			auto toeUpPose = idlePose;
			(void)ApplyToeBendActorSpace(toeUpPose, left, baseL.footRot, { 0.0f, 0.0f, 1.0f }, 16.0f * 0.0174532925f);
			FootLockController::DebugState dbgDn{};
			for (int s = 0; s < 20; ++s) {
				auto pDn = toeUpPose;
				dbgDn = ctrlDn.Apply(pDn, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f, .actualSpeedMps = 1.0f,
					.effectiveClipSpeedMps = 1.0f, .deltaTime = dt, .cfg = &cfg, .terrain = &dnRamp });
			}
			std::printf("  ToeArticulation 22d downhill planted: bendL=%+.1fd\n", dbgDn.toeBendDegL);
			Check(dbgDn.toeBendDegL < -3.0f && dbgDn.toeBendDegL >= -13.0f,
				"Downhill ramp gently conforms toes-up planted forefoot toward slope within anatomical plantarflex limit");
		}
	}

	void TestExternalLookTargetAndCascadedAimOffset()
	{
		constexpr float dt = 1.0f / 60.0f;
		constexpr float kRadToDeg = 57.2957795f;

		// End-to-end Character Bus v1 LookTarget -> ResolveLookTarget -> AdditiveLeanAndLookController
		// with cascaded Head->Chest lead-lag and kOSFLease_YieldHeadNeck suppression.
		{
			OSF::Locomotion::API::CharacterBusCore bus;
			constexpr std::uint64_t t0 = 10'000'000'000ull;
			OSFLookTargetV1 req{};
			req.structSize = sizeof(req);
			req.mode = kOSFLookTarget_WorldPosition;
			req.priority = 10;
			req.ttlMs = 1500u;
			req.weight = 0.94f;
			req.targetWorld[0] = 2.0f;
			req.targetWorld[1] = 2.0f;
			req.targetWorld[2] = 1.70f;  // +45 deg right, slight upward pitch
			const auto handle = bus.SubmitLookTarget(&req, t0);
			Check(handle != OSF_LOCOMOTION_INVALID_HANDLE, "SubmitLookTarget accepts world-position target");

			AdditiveLeanAndLookController ll;
			UpperBodyChainIndices emptyChain{};  // exercises exact spring targets + cascaded lead-lag
			std::vector<InertialPoseJoint> dummyPose;
			const float capPos[3]{ 0.0f, 0.0f, 0.0f };

			float headAt100ms = 0.0f;
			float torsoAt100ms = 0.0f;
			for (int i = 1; i <= 60; ++i) {
				const auto snap = bus.QueryLookTarget(t0 + static_cast<std::uint64_t>(i) * 16'000'000ull);
				const auto resolved = OSF::Locomotion::API::ResolveLookTarget(snap, capPos, false, 0.0f);
				ll.UpdateAndApply(
					dummyPose, emptyChain, 0.0f, 0.0f, 0.0f,
					0.0f, 0.0f, 0.0f, false, dt, {},
					nullptr, 1.0f, nullptr, false, 1.0f,
					resolved.active, resolved.yawDeg, resolved.pitchDeg, resolved.weight);
				if (i == 6) {
					headAt100ms = ll.AimOffsetHeadYawDeg();
					torsoAt100ms = ll.AimOffsetYawDeg();
				}
			}
			std::printf("  LookTarget->Cascaded AimOffset @100ms: head=%+.1fd torso=%+.1fd | settled: head=%+.1fd torso=%+.1fd\n",
				headAt100ms, torsoAt100ms, ll.AimOffsetHeadYawDeg(), ll.AimOffsetYawDeg());
			Check(headAt100ms > torsoAt100ms + 3.0f && ll.AimOffsetHeadYawDeg() > 35.0f && ll.AimOffsetYawDeg() > 35.0f,
				"Bus look target feeds cleanly into AdditiveLeanAndLookController with Head leading Chest");

			// Releasing the look target glides smoothly back toward camera forward (0 deg) via springs.
			bus.ReleaseLookTarget(handle);
			for (int i = 1; i <= 60; ++i) {
				const auto snap = bus.QueryLookTarget(t0 + 1'000'000'000ull + static_cast<std::uint64_t>(i) * 16'000'000ull);
				const auto resolved = OSF::Locomotion::API::ResolveLookTarget(snap, capPos, false, 0.0f);
				ll.UpdateAndApply(
					dummyPose, emptyChain, 0.0f, 0.0f, 0.0f,
					0.0f, 0.0f, 0.0f, false, dt, {},
					nullptr, 1.0f, nullptr, false, 1.0f,
					resolved.active, resolved.yawDeg, resolved.pitchDeg, resolved.weight);
			}
			Check(std::abs(ll.AimOffsetHeadYawDeg()) < 2.0f && std::abs(ll.AimOffsetYawDeg()) < 2.0f,
				"Releasing look target returns AimOffset smoothly to camera forward");

			// Respecting yieldHeadNeck (aimOffsetWeight = 0) must zero look target completely!
			AdditiveLeanAndLookController llYield;
			for (int i = 0; i < 30; ++i) {
				llYield.UpdateAndApply(
					dummyPose, emptyChain, 0.0f, 0.0f, 0.0f,
					0.0f, 0.0f, 0.0f, false, dt, {},
					nullptr, 1.0f, nullptr, false, /*aimOffsetWeight=*/0.0f,
					true, 45.0f, -15.0f, 0.9f);
			}
			Check(std::abs(llYield.AimOffsetHeadYawDeg()) < 1e-4f && std::abs(llYield.HeadLookYawCwRad() * kRadToDeg) < 1e-4f,
				"Look target strictly yields to zero when aimOffsetWeight == 0 (kOSFLease_YieldHeadNeck)");
		}
	}

	void TestRunStartTrailingFootSoftTether()
	{
		MotionDatabase db;
		std::string err;
		if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err)) {
			Check(false, "Load holstered.mmdb for Run_Start soft-tether test");
			return;
		}
		int runStartIdx = -1;
		for (int i = 0; i < static_cast<int>(db.clips.size()); ++i) {
			if (db.clips[static_cast<std::size_t>(i)].name == "M_Relaxed_Run_Start_F_Lfoot") {
				runStartIdx = i;
				break;
			}
		}
		Check(runStartIdx >= 0, "Found M_Relaxed_Run_Start_F_Lfoot in holstered.mmdb");
		if (runStartIdx < 0) return;

		const auto& clip = db.clips[static_cast<std::size_t>(runStartIdx)];
		ClipLibrary lib;
		Check(LoadClipLibrary(db.rootDir, { clip.glbRelPath }, lib, err), "Load M_Relaxed_Run_Start_F_Lfoot.glb");
		if (!lib.Valid()) return;

		std::unordered_map<std::string, int> byName;
		const auto names = lib.skeleton->joint_names();
		for (int i = 0; i < lib.NumJoints(); ++i) {
			byName[ToLower(names[i])] = i;
		}
		const LegChainIndices left{ byName["com"], byName["c_hips"], byName["l_thigh"], byName["l_calf"], byName["l_foot"] };
		const LegChainIndices right{ byName["com"], byName["c_hips"], byName["r_thigh"], byName["r_calf"], byName["r_foot"] };
		Check(left.Valid() && right.Valid(), "Leg chains valid for Run_Start soft-tether test");

		ozz::animation::SamplingJob::Context ctx(lib.NumJoints());
		std::vector<ozz::math::SoaTransform> soa(static_cast<std::size_t>(lib.skeleton->num_soa_joints()));
		std::vector<JointTrs> trs;
		std::vector<InertialPoseJoint> pose(static_cast<std::size_t>(lib.NumJoints()));

		// Reproduce 193232.csv f=65..82: Natural SmoothMover accelerates faster than Run_Start_F_Lfoot
		// (actualSpeed ramps 1.9 -> 4.3 m/s while clip advances f=9 -> f=19 at 1.0x playRate).
		FootLockController fl;
		FootLockController::Config cfg{};
		Transform aw{};
		aw.row0 = { 1, 0, 0 }; aw.row1 = { 0, 1, 0 }; aw.row2 = { 0, 0, 1 };

		constexpr float dt = 1.0f / 60.0f;
		float clipTime = 9.0f / clip.fps;
		float capY = 0.0f;
		float spd = 1.9f;
		float minRfY = 0.0f;
		float maxDdRf = 0.0f;
		float maxReachRatio = 0.0f;
		Vec3 prevRf{};
		Vec3 prevDrf{};
		bool hasPrev = false;
		bool hasPrevD = false;

		for (int step = 0; step < 26; ++step) {
			const float ratio = std::clamp(clipTime / std::max(clip.DurationSec(), 1e-4f), 0.0f, 1.0f);
			ozz::animation::SamplingJob job;
			job.animation = lib.animations[0].get();
			job.context = &ctx;
			job.ratio = ratio;
			job.output = ozz::make_span(soa);
			(void)job.Run();
			UnpackSoaToTrs(soa, lib.NumJoints(), trs);
			for (int j = 0; j < lib.NumJoints(); ++j) {
				for (int k = 0; k < 3; ++k) pose[static_cast<std::size_t>(j)].pos[k] = trs[static_cast<std::size_t>(j)].pos[k];
				for (int k = 0; k < 4; ++k) pose[static_cast<std::size_t>(j)].rot[k] = trs[static_cast<std::size_t>(j)].rot[k];
			}

			const float fExact = clipTime * clip.fps;
			const std::uint32_t f0 = std::min<std::uint32_t>(static_cast<std::uint32_t>(fExact), clip.frameCount - 1u);
			const std::uint32_t f1 = std::min<std::uint32_t>(f0 + 1u, clip.frameCount - 1u);
			const float frac = std::clamp(fExact - static_cast<float>(f0), 0.0f, 1.0f);
			const auto& mf0 = db.frames[clip.startFrameIndex + f0];
			const auto& mf1 = db.frames[clip.startFrameIndex + f1];
			const float cL = mf0.contactL + (mf1.contactL - mf0.contactL) * frac;
			const float cR = mf0.contactR + (mf1.contactR - mf0.contactR) * frac;
			const float clipSpd = mf0.rootSpeedXY + (mf1.rootSpeedXY - mf0.rootSpeedXY) * frac;

			spd = std::min(4.35f, spd + 6.5f * dt);
			capY += spd * dt;
			aw.pos = { 0.0f, capY, 0.0f };

			(void)fl.Apply(pose, left, right, aw, { .contactL = cL, .contactR = cR, .actualSpeedMps = spd,
				.effectiveClipSpeedMps = clipSpd, .deltaTime = dt, .cfg = &cfg });
			const LegFkSnapshot fkR = ComputeLegFk(pose, right);
			const float legReach = fkR.upperLen + fkR.lowerLen;
			const float reachR = Length(fkR.footPos - fkR.thighPos) / std::max(legReach, 1e-4f);
			minRfY = std::min(minRfY, fkR.footPos.y);
			maxReachRatio = std::max(maxReachRatio, reachR);

			if (hasPrev) {
				const Vec3 drf = fkR.footPos - prevRf;
				if (hasPrevD && step >= 4) {
					maxDdRf = std::max(maxDdRf, Length(drf - prevDrf));
				}
				prevDrf = drf;
				hasPrevD = true;
			}
			prevRf = fkR.footPos;
			hasPrev = true;
			clipTime += dt;
		}

		std::printf("  Run_Start_F_Lfoot launch RF: minY=%.3fm maxReach=%.3f peakDdRF=%.2fcm\n",
			minRfY, maxReachRatio, maxDdRf * 100.0f);
		Check(minRfY > -0.84f && maxReachRatio < 0.975f,
			"Run_Start trailing foot releases cleanly before -0.89m straight-knee over-stretch");
		Check(maxDdRf < 0.022f,
			"Run_Start trailing foot soft-taper + C1 release keeps peak 2nd-diff jerk < 2.2 cm/f^2");
	}

	void TestUnevenTerrainReboundAndSprintPelvisDynamicsFluidity()
	{
		MotionDatabase db;
		std::string err;
		if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err)) {
			Check(false, "Load holstered.mmdb for uneven-terrain / sprint pelvis fluidity test");
			return;
		}
		int idleIdx = 0;
		int sprintIdx = -1;
		for (int i = 0; i < static_cast<int>(db.clips.size()); ++i) {
			if (db.clips[static_cast<std::size_t>(i)].name == "M_Relaxed_Sprint_Loop_F") {
				sprintIdx = i;
				break;
			}
		}
		Check(sprintIdx >= 0, "Found M_Relaxed_Sprint_Loop_F in holstered.mmdb");
		if (sprintIdx < 0) return;

		ClipLibrary lib;
		Check(LoadClipLibrary(db.rootDir, {
			db.clips[static_cast<std::size_t>(idleIdx)].glbRelPath,
			db.clips[static_cast<std::size_t>(sprintIdx)].glbRelPath,
		}, lib, err), "Load Idle & Sprint_Loop_F GLBs");
		if (!lib.Valid()) return;

		std::unordered_map<std::string, int> byName;
		const auto names = lib.skeleton->joint_names();
		for (int i = 0; i < lib.NumJoints(); ++i) {
			byName[ToLower(names[i])] = i;
		}
		const LegChainIndices left{ byName["com"], byName["c_hips"], byName["l_thigh"], byName["l_calf"], byName["l_foot"], byName["l_toe"] };
		const LegChainIndices right{ byName["com"], byName["c_hips"], byName["r_thigh"], byName["r_calf"], byName["r_foot"], byName["r_toe"] };
		Check(left.Valid() && right.Valid(), "Leg chains valid for uneven-terrain & sprint pelvis tests");

		ozz::animation::SamplingJob::Context ctx(lib.NumJoints());
		std::vector<ozz::math::SoaTransform> soa(static_cast<std::size_t>(lib.skeleton->num_soa_joints()));
		std::vector<JointTrs> trs;
		auto samplePose = [&](std::size_t animIdx, float ratio, std::vector<InertialPoseJoint>& out) {
			ozz::animation::SamplingJob job;
			job.animation = lib.animations[animIdx].get();
			job.context = &ctx;
			job.ratio = std::clamp(ratio, 0.0f, 1.0f);
			job.output = ozz::make_span(soa);
			(void)job.Run();
			UnpackSoaToTrs(soa, lib.NumJoints(), trs);
			out.resize(static_cast<std::size_t>(lib.NumJoints()));
			for (int j = 0; j < lib.NumJoints(); ++j) {
				for (int k = 0; k < 3; ++k) out[static_cast<std::size_t>(j)].pos[k] = trs[static_cast<std::size_t>(j)].pos[k];
				for (int k = 0; k < 4; ++k) out[static_cast<std::size_t>(j)].rot[k] = trs[static_cast<std::size_t>(j)].rot[k];
			}
		};

		constexpr float dt = 1.0f / 60.0f;
		Transform aw{};
		aw.row0 = { 1, 0, 0 }; aw.row1 = { 0, 1, 0 }; aw.row2 = { 0, 0, 1 };

		// 1. Stepping off a -20 cm stair/rock onto flat 0 cm ground must rebound smoothly via
		//    ApproachCriticallyDamped (< 3.5 cm/frame), NEVER snapping straight down to 3.5 cm in 1 frame!
		{
			std::vector<InertialPoseJoint> idlePose;
			samplePose(0, 0.0f, idlePose);

			FootLockController fl;
			FootLockController::Config cfg{};
			cfg.lockStrength = 0.0f;

			TerrainInput stair{};
			stair.left.valid = true;  stair.left.groundLocalZ = 0.0f;
			stair.right.valid = true; stair.right.groundLocalZ = -0.20f;

			FootLockController::DebugState dbg{};
			for (int s = 0; s < 25; ++s) {
				auto p = idlePose;
				dbg = fl.Apply(p, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f, .deltaTime = dt, .cfg = &cfg, .terrain = &stair });
			}
			const float dropOnStair = dbg.pelvisDrop;
			Check(dropOnStair > 0.16f, "Stair split builds ~20 cm pelvisDrop before step-off");

			// Step onto flat 0 cm ground (terrainNeededDrop instantly drops to 0.0)
			TerrainInput flat{};
			flat.left.valid = true;  flat.left.groundLocalZ = 0.0f;
			flat.right.valid = true; flat.right.groundLocalZ = 0.0f;

			float prevDrop = dropOnStair;
			float max1fRebound = 0.0f;
			for (int s = 0; s < 35; ++s) {
				auto p = idlePose;
				dbg = fl.Apply(p, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f, .actualSpeedMps = 3.0f,
					.effectiveClipSpeedMps = 3.0f, .deltaTime = dt, .cfg = &cfg, .terrain = &flat });
				max1fRebound = std::max(max1fRebound, std::abs(prevDrop - dbg.pelvisDrop));
				prevDrop = dbg.pelvisDrop;
			}
			std::printf("  Stair step-off rebound: start=%.1fcm max1fStep=%.2fcm end=%.2fcm\n",
				dropOnStair * 100.0f, max1fRebound * 100.0f, dbg.pelvisDrop * 100.0f);
			Check(max1fRebound < 0.032f && dbg.pelvisDrop < 0.015f,
				"Stepping off -20cm stair/rock glides pelvis up smoothly (< 3.2 cm/f, zero 1-frame snap)");

			// Mid-air swinging foot (z > 0.30m, contact=0) passing over a -18 cm rocky crevice must NOT pump pelvisDrop!
			FootLockController flCrevice;
			auto swingPose = idlePose;
			const LegFkSnapshot baseR = ComputeLegFk(swingPose, right);
			Check(SolveTwoBoneLeg(swingPose, right, { baseR.footPos.x, baseR.footPos.y - 0.25f, 0.36f }),
				"Build mid-air swing foot pose for rocky crevice test");
			TerrainInput crevice{};
			crevice.left.valid = true;  crevice.left.groundLocalZ = 0.0f;
			crevice.right.valid = true; crevice.right.groundLocalZ = -0.18f;
			float maxCreviceDrop = 0.0f;
			for (int s = 0; s < 15; ++s) {
				auto p = swingPose;
				const auto d = flCrevice.Apply(p, left, right, aw, { .contactL = 1.0f, .actualSpeedMps = 4.2f,
					.effectiveClipSpeedMps = 4.2f, .deltaTime = dt, .cfg = &cfg, .terrain = &crevice });
				maxCreviceDrop = std::max(maxCreviceDrop, d.pelvisDrop);
			}
			Check(maxCreviceDrop < 0.005f,
				"Mid-air swing foot passing over -18cm rocky dip does not pump pelvisDrop");
		}

		// 2. Real M_Relaxed_Sprint_Loop_F PelvisDynamics fluidity (repro of 170024.csv f=391..418):
		//    Tucked mid-air swing heel (z=0.76m) must NEVER hard-clamp pelvisDynZ to 0mm mid-stride!
		{
			const auto& sc = db.clips[static_cast<std::size_t>(sprintIdx)];
			FootLockController fl;
			FootLockController::Config cfg{};
			PelvisDynamicsInput dyn{};
			dyn.enabled = true;
			dyn.gravityScaleG = 1.0f;

			float capY = 0.0f;
			float clipTime = 0.0f;
			float prevPelDyn = 0.0f;
			float max1fUpDelta = 0.0f;
			float max1fDownDelta = 0.0f;
			float minPelDyn = 0.0f;
			float minPelDynDuringHighTuck = 0.0f;
			int   highTuckFrames = 0;
			bool  hasPrev = false;

			for (int s = 0; s < 90; ++s) {
				const float dur = std::max(sc.DurationSec(), 1e-4f);
				const float tWrapped = std::fmod(clipTime, dur);
				std::vector<InertialPoseJoint> pose;
				samplePose(1, tWrapped / dur, pose);
				const LegFkSnapshot fkL = ComputeLegFk(pose, left);
				const LegFkSnapshot fkR = ComputeLegFk(pose, right);
				const bool highTuck = (fkL.footPos.z > 0.55f || fkR.footPos.z > 0.55f);

				const float fExact = tWrapped * sc.fps;
				const std::uint32_t f0 = std::min<std::uint32_t>(static_cast<std::uint32_t>(fExact), sc.frameCount - 1u);
				const std::uint32_t f1 = (f0 + 1u) % sc.frameCount;
				const float frac = std::clamp(fExact - static_cast<float>(f0), 0.0f, 1.0f);
				const auto& mf0 = db.frames[sc.startFrameIndex + f0];
				const auto& mf1 = db.frames[sc.startFrameIndex + f1];
				const float cL = mf0.contactL + (mf1.contactL - mf0.contactL) * frac;
				const float cR = mf0.contactR + (mf1.contactR - mf0.contactR) * frac;
				const float cSpd = mf0.rootSpeedXY + (mf1.rootSpeedXY - mf0.rootSpeedXY) * frac;

				capY += 6.35f * dt;
				aw.pos = { 0.0f, capY, 0.0f };
				const auto dbg = fl.Apply(pose, left, right, aw, { .contactL = cL, .contactR = cR, .actualSpeedMps = 6.35f,
					.effectiveClipSpeedMps = cSpd, .deltaTime = dt, .cfg = &cfg, .dyn = &dyn });
				minPelDyn = std::min(minPelDyn, dbg.pelvisDynZ);
				if (highTuck) {
					++highTuckFrames;
					minPelDynDuringHighTuck = std::min(minPelDynDuringHighTuck, dbg.pelvisDynZ);
				}
				if (hasPrev) {
					const float d = dbg.pelvisDynZ - prevPelDyn;
					if (d > 0.0f) max1fUpDelta = std::max(max1fUpDelta, d);
					else          max1fDownDelta = std::max(max1fDownDelta, -d);
				}
				prevPelDyn = dbg.pelvisDynZ;
				hasPrev = true;
				clipTime += dt;
			}
			std::printf("  Sprint_Loop_F PelvisDynamics: peakDip=%.2fmm highTuckDip=%.2fmm (%df) maxUp=%.2fmm maxDown=%.2fmm\n",
				-minPelDyn * 1000.0f, -minPelDynDuringHighTuck * 1000.0f, highTuckFrames,
				max1fUpDelta * 1000.0f, max1fDownDelta * 1000.0f);
			Check(minPelDyn < -0.006f && highTuckFrames > 0 && minPelDynDuringHighTuck < -0.004f &&
			      max1fUpDelta < 0.0035f && max1fDownDelta < 0.0080f,
				"Sprint_Loop_F PelvisDynamics stays smooth during high-tuck swing (zero mid-air heel clamp pop)");
		}
		// 3. Real M_Relaxed_Walk_Slope_up_Loop_F stair climb + Slope_up -> Walk_Loop_F crossfade
		//    regression (repro of locomotion_20261209_235512.csv):
		//    (a) Continuous slopeClipWeight crossfade NEVER double-adds terrainZ into a +78 cm foot-in-chest pop!
		//    (b) Steep stair splits (+0.28m front tread / -0.22m rear tread) keep hips >= 0.78m (zero 0.67m goblin squat!).
		//    (c) Swing lift-off across pelvisDrop has ZERO 12-20cm single-frame foot Z teleports!
		//    (d) Planted front foot at +0.33m acquires world FootLock pin cleanly (< 4cm drift, not 27.5cm!).
		{
			int slopeUpIdx = -1;
			int walkFlatIdx = -1;
			for (std::size_t i = 0; i < db.clips.size(); ++i) {
				if (db.clips[i].name == "M_Relaxed_Walk_Slope_up_Loop_F") slopeUpIdx = static_cast<int>(i);
				if (db.clips[i].name == "M_Relaxed_Walk_Loop_F") walkFlatIdx = static_cast<int>(i);
			}
			Check(slopeUpIdx >= 0 && walkFlatIdx >= 0, "Find Walk_Slope_up_Loop_F and Walk_Loop_F in mmdb");
			if (slopeUpIdx >= 0 && walkFlatIdx >= 0) {
				ClipLibrary stairLib;
				std::vector<std::string> stairRels{
					db.clips[static_cast<std::size_t>(slopeUpIdx)].glbRelPath,
					db.clips[static_cast<std::size_t>(walkFlatIdx)].glbRelPath,
				};
				std::string sErr;
				Check(LoadClipLibrary(db.rootDir, stairRels, stairLib, sErr), "Load stair GLBs");
				if (stairLib.Valid()) {
					ozz::animation::SamplingJob::Context sCtx(stairLib.NumJoints());
					std::vector<ozz::math::SoaTransform> sSoa(static_cast<std::size_t>(stairLib.skeleton->num_soa_joints()));
					std::vector<JointTrs> sTrs;
					auto sampleStair = [&](std::size_t idx, float ratio, std::vector<InertialPoseJoint>& out) {
						ozz::animation::SamplingJob sJob;
						sJob.animation = stairLib.animations[idx].get();
						sJob.context = &sCtx;
						sJob.ratio = std::clamp(ratio, 0.0f, 1.0f);
						sJob.output = ozz::make_span(sSoa);
						(void)sJob.Run();
						UnpackSoaToTrs(sSoa, stairLib.NumJoints(), sTrs);
						out.resize(static_cast<std::size_t>(stairLib.NumJoints()));
						for (int j = 0; j < stairLib.NumJoints(); ++j) {
							for (int k = 0; k < 3; ++k) out[static_cast<std::size_t>(j)].pos[k] = sTrs[static_cast<std::size_t>(j)].pos[k];
							for (int k = 0; k < 4; ++k) out[static_cast<std::size_t>(j)].rot[k] = sTrs[static_cast<std::size_t>(j)].rot[k];
						}
					};

					const auto& sc = db.clips[static_cast<std::size_t>(slopeUpIdx)];
					FootLockController flStair;
					FootLockController::Config sCfg{};
					sCfg.minAnkleFloorZ = 0.095f;

					float capY = 0.0f;
					float capZ = 0.0f;
					float clipT = 0.0f;
					float minHipsZ = 99.0f;
					float maxFootZ = -99.0f;
					float max1fFootDzL = 0.0f;
					float max1fFootDzR = 0.0f;
					float prevLz = 0.0f;
					float prevRz = 0.0f;
					bool  hasPrevF = false;
					int   lockedHighFrames = 0;
					float worstPlantedSlip = 0.0f;
					Vec3  prevPlantedWL{};
					bool  wasLockedL = false;

					for (int s = 0; s < 100; ++s) {
						// Last 15 frames smoothly crossfade Slope_up -> Walk_Loop_F (repro of i=166!).
						const float crossU = (s >= 80) ? std::clamp(static_cast<float>(s - 80) / 14.0f, 0.0f, 1.0f) : 0.0f;
						const float slopeW = 1.0f - crossU;
						sCfg.slopeClipWeight = slopeW;

						const float dur = std::max(sc.DurationSec(), 1e-4f);
						const float tWrap = std::fmod(clipT, dur);
						std::vector<InertialPoseJoint> pSlope, pFlat, pose;
						sampleStair(0, tWrap / dur, pSlope);
						if (crossU > 1e-4f) {
							sampleStair(1, std::fmod(tWrap, 2.0f) / 2.0f, pFlat);
							const std::vector<InertialPoseJoint>* ptrs[2]{ &pSlope, &pFlat };
							const float ws[2]{ slopeW, crossU };
							BlendStack::BlendPoses(ptrs, ws, 2, pose);
						} else {
							pose = pSlope;
						}

						const float fEx = tWrap * sc.fps;
						const std::uint32_t f0 = std::min<std::uint32_t>(static_cast<std::uint32_t>(fEx), sc.frameCount - 1u);
						const std::uint32_t f1 = (f0 + 1u) % sc.frameCount;
						const float frac = std::clamp(fEx - static_cast<float>(f0), 0.0f, 1.0f);
						const auto& mf0 = db.frames[sc.startFrameIndex + f0];
						const auto& mf1 = db.frames[sc.startFrameIndex + f1];
						const float cL = mf0.contactL + (mf1.contactL - mf0.contactL) * frac;
						const float cR = mf0.contactR + (mf1.contactR - mf0.contactR) * frac;
						const float cSpd = mf0.rootSpeedXY + (mf1.rootSpeedXY - mf0.rootSpeedXY) * frac;

						const LegFkSnapshot preL = ComputeLegFk(pose, left);
						const LegFkSnapshot preR = ComputeLegFk(pose, right);

						// Simulate 33-deg stair treads (~tan(33 deg) = 0.65): front foot up to +0.28m, trailing foot down to -0.22m.
						TerrainInput stairTerr{};
						stairTerr.left.valid = true;
						stairTerr.left.groundLocalZ = std::clamp(preL.footPos.y * 0.65f, -0.22f, 0.30f);
						stairTerr.right.valid = true;
						stairTerr.right.groundLocalZ = std::clamp(preR.footPos.y * 0.65f, -0.22f, 0.30f);

						capY += 1.46f * dt;
						capZ += 1.46f * 0.65f * dt;
						Transform awS{};
						awS.row0 = { 1, 0, 0 }; awS.row1 = { 0, 1, 0 }; awS.row2 = { 0, 0, 1 };
						awS.pos = { 0.0f, capY, capZ };

						const auto dbg = flStair.Apply(pose, left, right, awS, { .contactL = cL, .contactR = cR,
							.actualSpeedMps = 1.46f, .effectiveClipSpeedMps = cSpd, .deltaTime = dt, .cfg = &sCfg,
							.terrain = &stairTerr, .preFkL = &preL, .preFkR = &preR });

						const LegFkSnapshot postL = ComputeLegFk(pose, left);
						const LegFkSnapshot postR = ComputeLegFk(pose, right);
						minHipsZ = std::min(minHipsZ, postL.hipsPos.z);
						maxFootZ = std::max(maxFootZ, std::max(postL.footPos.z, postR.footPos.z));
						if (dbg.lockedL && preL.footPos.z > 0.22f) {
							++lockedHighFrames;
						}
						const Vec3 curWL = TransformPoint(awS, postL.footPos);
						if (dbg.lockedL && dbg.lockWeightL > 0.90f && wasLockedL) {
							worstPlantedSlip = std::max(worstPlantedSlip, LengthXY(curWL - prevPlantedWL));
						}
						prevPlantedWL = curWL;
						wasLockedL = (dbg.lockedL && dbg.lockWeightL > 0.90f);

						if (hasPrevF) {
							max1fFootDzL = std::max(max1fFootDzL, std::abs(postL.footPos.z - prevLz));
							max1fFootDzR = std::max(max1fFootDzR, std::abs(postR.footPos.z - prevRz));
						}
						prevLz = postL.footPos.z;
						prevRz = postR.footPos.z;
						hasPrevF = true;
						clipT += dt * 1.15f;
					}
					std::printf("  Stair Slope_up + crossfade: minHipsZ=%.2fm maxFootZ=%.2fm max1fDz=(%.1f,%.1f)cm highLockF=%d slip=%.2fcm\n",
						minHipsZ, maxFootZ, max1fFootDzL * 100.0f, max1fFootDzR * 100.0f, lockedHighFrames, worstPlantedSlip * 100.0f);
					Check(minHipsZ >= 0.78f, "Stair climb keeps hips >= 0.78m (eliminates 0.67m goblin squat)");
					Check(maxFootZ <= 0.56f, "Slope_up -> Walk_Loop crossfade never double-adds terrainZ into +0.78m foot pop");
					Check(max1fFootDzL < 0.085f && max1fFootDzR < 0.085f,
						"Stair swing lift-off has zero 12-20cm single-frame vertical foot teleport");
					Check(lockedHighFrames >= 4, "FootLockIK acquires world pin on uphill front-foot plant (> 0.22m)");
					Check(worstPlantedSlip < 0.015f, "Locked stair stance foot stays pinned within 1.5 cm/frame");
				}
			}
		}
	}

	void TestCrouchAndMildSlopeToeRegressions()
	{
		std::printf("Testing combat crouch COM lift, kneeling headroom, mild-slope swing cap, and stair toe limit...\n");
		MotionDatabase db;
		std::string err;
		Check(db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err), "Load holstered.mmdb for crouch/slope/toe tests");
		if (db.clips.empty()) return;

		int crouchIdleIdx = -1;
		int slopeUpIdx = -1;
		for (std::size_t i = 0; i < db.clips.size(); ++i) {
			if (db.clips[i].name == "M_Neutral_Crouch_Idle_Loop") crouchIdleIdx = static_cast<int>(i);
			if (db.clips[i].name == "M_Relaxed_Walk_Slope_up_Loop_F") slopeUpIdx = static_cast<int>(i);
		}
		Check(crouchIdleIdx >= 0 && slopeUpIdx >= 0, "Find M_Neutral_Crouch_Idle_Loop and M_Relaxed_Walk_Slope_up_Loop_F");
		if (crouchIdleIdx < 0 || slopeUpIdx < 0) return;

		ClipLibrary lib;
		Check(LoadClipLibrary(db.rootDir, {
			db.clips[static_cast<std::size_t>(crouchIdleIdx)].glbRelPath,
			db.clips[static_cast<std::size_t>(slopeUpIdx)].glbRelPath,
		}, lib, err), "Load crouch idle and slope-up GLBs");
		if (!lib.Valid()) return;

		std::unordered_map<std::string, int> byName;
		const auto names = lib.skeleton->joint_names();
		for (int i = 0; i < lib.NumJoints(); ++i) {
			byName[ToLower(names[i])] = i;
		}
		const LegChainIndices left{ byName["com"], byName["c_hips"], byName["l_thigh"], byName["l_calf"], byName["l_foot"], byName["l_toe"] };
		const LegChainIndices right{ byName["com"], byName["c_hips"], byName["r_thigh"], byName["r_calf"], byName["r_foot"], byName["r_toe"] };
		Check(left.Valid() && right.Valid() && left.HasToe() && right.HasToe(), "Leg+toe chains valid for crouch/slope tests");

		ozz::animation::SamplingJob::Context ctx(lib.NumJoints());
		std::vector<ozz::math::SoaTransform> soa(static_cast<std::size_t>(lib.skeleton->num_soa_joints()));
		std::vector<JointTrs> trs;
		auto samplePose = [&](std::size_t animIdx, float ratio, std::vector<InertialPoseJoint>& out) {
			ozz::animation::SamplingJob job;
			job.animation = lib.animations[animIdx].get();
			job.context = &ctx;
			job.ratio = std::clamp(ratio, 0.0f, 1.0f);
			job.output = ozz::make_span(soa);
			(void)job.Run();
			UnpackSoaToTrs(soa, lib.NumJoints(), trs);
			out.resize(static_cast<std::size_t>(lib.NumJoints()));
			for (int j = 0; j < lib.NumJoints(); ++j) {
				for (int k = 0; k < 3; ++k) out[static_cast<std::size_t>(j)].pos[k] = trs[static_cast<std::size_t>(j)].pos[k];
				for (int k = 0; k < 4; ++k) out[static_cast<std::size_t>(j)].rot[k] = trs[static_cast<std::size_t>(j)].rot[k];
			}
		};

		// 1. Combat Lower-Body crouch COM height lift on real M_Neutral_Crouch_Idle_Loop.glb:
		//    Lifts kneeling COM.z (~0.55 m) up to Starfield's live combat crouch COM (~0.78 m) while
		//    keeping both boots analytically pinned to their exact original floor coordinates (< 2 mm).
		{
			std::vector<InertialPoseJoint> crouchPose;
			samplePose(0, 0.0f, crouchPose);
			const float rawComZ = crouchPose[static_cast<std::size_t>(left.com)].pos[2];
			const LegFkSnapshot origL = ComputeLegFk(crouchPose, left);
			const LegFkSnapshot origR = ComputeLegFk(crouchPose, right);
			Check(rawComZ < 0.62f && origR.calfPos.z < 0.15f,
				"Raw GASP M_Neutral_Crouch_Idle_Loop kneels deeply (COM < 0.62m, RKnee < 0.15m)");

			auto halfPose = crouchPose;
			const float halfLift = ApplyCombatCrouchComHeightLift(halfPose, left, right, 0.78f, 0.5f);
			const float fullLift = ApplyCombatCrouchComHeightLift(crouchPose, left, right, 0.78f, 1.0f);
			const float postComZ = crouchPose[static_cast<std::size_t>(left.com)].pos[2];
			const LegFkSnapshot postL = ComputeLegFk(crouchPose, left);
			const LegFkSnapshot postR = ComputeLegFk(crouchPose, right);
			const float errL = Length(postL.footPos - origL.footPos);
			const float errR = Length(postR.footPos - origR.footPos);
			const float noopLift = ApplyCombatCrouchComHeightLift(crouchPose, left, right, 0.78f, 1.0f);
			std::printf("  CombatCrouchLift: rawCom=%.3fm -> postCom=%.3fm (lift=+%.3fm, half=+%.3fm), RKnee=%.3f->%.3fm, footErr=(%.2f,%.2f)mm\n",
				rawComZ, postComZ, fullLift, halfLift, origR.calfPos.z, postR.calfPos.z, errL * 1000.0f, errR * 1000.0f);
			Check(fullLift > 0.18f && postComZ >= 0.76f && postComZ <= 0.80f,
				"ApplyCombatCrouchComHeightLift lifts kneeling COM smoothly to ~0.78m");
			Check(halfLift > 0.08f && halfLift < fullLift - 0.05f,
				"Partial blendWeight scales crouch lift smoothly for draw/holster transitions");
			Check(errL < 0.002f && errR < 0.002f,
				"Both boots stay analytically locked to original floor position (< 2 mm)");
			Check(postR.calfPos.z > 0.25f,
				"Kneeling right knee lifts cleanly off the ground into tactical combat crouch (> 0.25m)");
			Check(noopLift == 0.0f,
				"Already-lifted crouch pose is a 0.0m no-op");
		}

		// 2. Holstered kneeling crouch headroom guard & stationary toe guard on uneven ground:
		{
			FootLockController fl;
			FootLockController::Config cfg{};
			cfg.isCrouching = true;
			cfg.lockStrength = 0.0f;
			cfg.minAnkleFloorZ = 0.095f;
			Transform aw{};
			aw.row0 = { 1, 0, 0 }; aw.row1 = { 0, 1, 0 }; aw.row2 = { 0, 0, 1 };
			TerrainInput stepTerr{};
			stepTerr.left.valid = true;  stepTerr.left.groundLocalZ = +0.02f;
			stepTerr.right.valid = true; stepTerr.right.groundLocalZ = -0.18f;

			float maxDrop = 0.0f;
			float minRKneeZ = 99.0f;
			float maxIdleToeDeg = 0.0f;
			for (int s = 0; s < 30; ++s) {
				std::vector<InertialPoseJoint> p;
				samplePose(0, 0.0f, p);
				const auto dbg = fl.Apply(p, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f,
					.deltaTime = 1.0f / 60.0f, .cfg = &cfg, .terrain = &stepTerr });
				const LegFkSnapshot postR = ComputeLegFk(p, right);
				maxDrop = std::max(maxDrop, dbg.pelvisDrop);
				minRKneeZ = std::min(minRKneeZ, postR.calfPos.z);
				maxIdleToeDeg = std::max(maxIdleToeDeg, std::max(std::abs(dbg.toeBendDegL), std::abs(dbg.toeBendDegR)));
			}
			std::printf("  KneelingCrouchStep: maxDrop=%.3fm minRKneeZ=%.3fm maxIdleToe=%.2fd\n",
				maxDrop, minRKneeZ, maxIdleToeDeg);
			Check(maxDrop < 0.035f && minRKneeZ > 0.06f,
				"Crouching headroom guard prevents plunging kneeling knee underground on uneven step");
			Check(maxIdleToeDeg < 1.0f,
				"Stationary kneeling crouch idle suppresses awkward toe curling (< 1.0 deg)");
		}

		// 3. Mild-ramp Walk_Slope_up swing-height ceiling & stair toe dorsiflexion cap:
		{
			const auto& sc = db.clips[static_cast<std::size_t>(slopeUpIdx)];
			auto runSlopeCase = [&](float grade, float zLim, float& outMaxFootZ, float& outMaxToeDeg) {
				FootLockController fl;
				FootLockController::Config cfg{};
				cfg.slopeClipWeight = 1.0f;
				cfg.minAnkleFloorZ = 0.095f;
				float capY = 0.0f, capZ = 0.0f, clipT = 0.0f;
				constexpr float dt = 1.0f / 60.0f;
				outMaxFootZ = -99.0f;
				outMaxToeDeg = 0.0f;
				for (int s = 0; s < 65; ++s) {
					const float dur = std::max(sc.DurationSec(), 1e-4f);
					const float tWrap = std::fmod(clipT, dur);
					std::vector<InertialPoseJoint> p;
					samplePose(1, tWrap / dur, p);
					const float fEx = tWrap * sc.fps;
					const std::uint32_t f0 = std::min<std::uint32_t>(static_cast<std::uint32_t>(fEx), sc.frameCount - 1u);
					const std::uint32_t f1 = (f0 + 1u) % sc.frameCount;
					const float frac = std::clamp(fEx - static_cast<float>(f0), 0.0f, 1.0f);
					const auto& mf0 = db.frames[sc.startFrameIndex + f0];
					const auto& mf1 = db.frames[sc.startFrameIndex + f1];
					const float cL = mf0.contactL + (mf1.contactL - mf0.contactL) * frac;
					const float cR = mf0.contactR + (mf1.contactR - mf0.contactR) * frac;
					const float cSpd = mf0.rootSpeedXY + (mf1.rootSpeedXY - mf0.rootSpeedXY) * frac;

					const LegFkSnapshot preL = ComputeLegFk(p, left);
					const LegFkSnapshot preR = ComputeLegFk(p, right);
					TerrainInput terr{};
					terr.left.valid = true;
					terr.left.groundLocalZ = std::clamp(preL.footPos.y * grade, -zLim, zLim);
					terr.right.valid = true;
					terr.right.groundLocalZ = std::clamp(preR.footPos.y * grade, -zLim, zLim);

					capY += 1.46f * dt;
					capZ += 1.46f * grade * dt;
					Transform aw{};
					aw.row0 = { 1, 0, 0 }; aw.row1 = { 0, 1, 0 }; aw.row2 = { 0, 0, 1 };
					aw.pos = { 0.0f, capY, capZ };
					const auto dbg = fl.Apply(p, left, right, aw, { .contactL = cL, .contactR = cR,
						.actualSpeedMps = 1.46f, .effectiveClipSpeedMps = cSpd, .deltaTime = dt, .cfg = &cfg,
						.terrain = &terr, .preFkL = &preL, .preFkR = &preR });
					const LegFkSnapshot postL = ComputeLegFk(p, left);
					const LegFkSnapshot postR = ComputeLegFk(p, right);
					outMaxFootZ = std::max(outMaxFootZ, std::max(postL.footPos.z, postR.footPos.z));
					outMaxToeDeg = std::max(outMaxToeDeg, std::max(std::abs(dbg.toeBendDegL), std::abs(dbg.toeBendDegR)));
					clipT += dt * 1.10f;
				}
			};
			float mildMaxFootZ = 0.0f, mildMaxToeDeg = 0.0f;
			float stairMaxFootZ = 0.0f, stairMaxToeDeg = 0.0f;
			runSlopeCase(0.25f, 0.08f, mildMaxFootZ, mildMaxToeDeg);
			runSlopeCase(0.65f, 0.28f, stairMaxFootZ, stairMaxToeDeg);
			std::printf("  SlopeSwingAndToe: mild(maxFootZ=%.3fm, maxToe=%.1fd) stair(maxFootZ=%.3fm, maxToe=%.1fd)\n",
				mildMaxFootZ, mildMaxToeDeg, stairMaxFootZ, stairMaxToeDeg);
			Check(mildMaxFootZ <= 0.44f,
				"Mild ramp Walk_Slope_up clamps 30-deg baked swing height (<= 0.44m, eliminates +0.50m high-knee march)");
			Check(mildMaxToeDeg <= 36.5f && stairMaxToeDeg <= 36.5f,
				"Slope/stair toe dorsiflexion stays <= 36.5 deg (never slams to legacy 45.8 deg curl)");
		}

		// 4. Cliff/dropoff edge overhang & rapid-descent protection (repro of 065521.csv f=92..112):
		//    - One foot hanging over a -0.55 m cliff dropoff must fade smoothly toward neutral instead of
		//      pulling the foot to -0.17 m, collapsing hips to 0.60 m, or snapping on ray miss.
		//    - Rapid edge descent (rapidDescentBlend = 1.0) keeps uphill ledge-lip clearance active while
		//      blocking downward plunge beneath the descending capsule and PelvisDynamics double-stacking.
		{
			int standIdleIdx = -1;
			for (std::size_t i = 0; i < db.clips.size(); ++i) {
				if (db.clips[i].gait == ClipGait::kIdle && !db.clips[i].isCrouch && !db.clips[i].isIdleBreak) {
					standIdleIdx = static_cast<int>(i);
					break;
				}
			}
			Check(standIdleIdx >= 0, "Find standing idle clip for cliff-edge test");
			if (standIdleIdx >= 0) {
				ClipLibrary cliffLib;
				std::string cErr;
				Check(LoadClipLibrary(db.rootDir, { db.clips[static_cast<std::size_t>(standIdleIdx)].glbRelPath }, cliffLib, cErr),
					"Load Stand_Idle_Loop GLB for cliff-edge test");
				if (cliffLib.Valid()) {
					ozz::animation::SamplingJob::Context cCtx(cliffLib.NumJoints());
					std::vector<ozz::math::SoaTransform> cSoa(static_cast<std::size_t>(cliffLib.skeleton->num_soa_joints()));
					std::vector<JointTrs> cTrs;
					std::vector<InertialPoseJoint> standPose;
					{
						ozz::animation::SamplingJob job;
						job.animation = cliffLib.animations[0].get();
						job.context = &cCtx;
						job.ratio = 0.0f;
						job.output = ozz::make_span(cSoa);
						(void)job.Run();
						UnpackSoaToTrs(cSoa, cliffLib.NumJoints(), cTrs);
						standPose.resize(static_cast<std::size_t>(cliffLib.NumJoints()));
						for (int j = 0; j < cliffLib.NumJoints(); ++j) {
							for (int k = 0; k < 3; ++k) standPose[static_cast<std::size_t>(j)].pos[k] = cTrs[static_cast<std::size_t>(j)].pos[k];
							for (int k = 0; k < 4; ++k) standPose[static_cast<std::size_t>(j)].rot[k] = cTrs[static_cast<std::size_t>(j)].rot[k];
						}
					}

					// 4a. Standing at cliff lip: left foot on ledge (0.0m), right foot overhanging -0.55m cliff,
					//     then right ray misses completely (valid=false).
					FootLockController flCliff;
					FootLockController::Config cCfg{};
					cCfg.lockStrength = 0.0f;
					cCfg.minAnkleFloorZ = 0.095f;
					Transform aw{};
					aw.row0 = { 1, 0, 0 }; aw.row1 = { 0, 1, 0 }; aw.row2 = { 0, 0, 1 };

					float maxCliffDrop = 0.0f;
					float minOverhangFootZ = 99.0f;
					float maxMissStepZ = 0.0f;
					float prevRz = 0.0f;
					for (int s = 0; s < 35; ++s) {
						auto p = standPose;
						TerrainInput t{};
						t.left.valid = true;  t.left.groundLocalZ = 0.0f;
						if (s < 25) {
							t.right.valid = true;
							t.right.groundLocalZ = -0.55f;
							t.right.normalLocal = { 0.55f, 0.0f, 0.835f };
						} else {
							t.right.valid = false;
						}
						const auto dbg = flCliff.Apply(p, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f,
							.deltaTime = 1.0f / 60.0f, .cfg = &cCfg, .terrain = &t });
						const LegFkSnapshot postR = ComputeLegFk(p, right);
						maxCliffDrop = std::max(maxCliffDrop, dbg.pelvisDrop);
						minOverhangFootZ = std::min(minOverhangFootZ, postR.footPos.z);
						if (s == 25) {
							maxMissStepZ = std::abs(postR.footPos.z - prevRz);
						}
						prevRz = postR.footPos.z;
					}
					std::printf("  CliffOverhang: maxDrop=%.3fm minFootZ=%.3fm missSnap=%.2fmm terrZ_R=%.3fm\n",
						maxCliffDrop, minOverhangFootZ, maxMissStepZ * 1000.0f, flCliff.FootTerrainZ(1));
					Check(maxCliffDrop < 0.045f && minOverhangFootZ > 0.08f,
						"Deep -55cm cliff overhang never collapses pelvis or drags foot beneath capsule");
					Check(maxMissStepZ < 0.010f && std::abs(flCliff.FootTerrainZ(1)) < 0.02f,
						"Transitioning from -55cm cliff overhang to ray miss has zero pop (< 10 mm)");

					// 4b. Rapid descent off cliff lip: uphill right foot (+0.35m) stays lifted above ledge
					//     (keeps FootTerrainZ(1) positive for dynamic rayUp!) while downhill left foot (-0.26m)
					//     and braking PelvisDynamics never collapse hips below 0.80 m.
					FootLockController flDesc;
					FootLockController::Config dCfg{};
					dCfg.rapidDescentBlend = 1.0f;
					dCfg.minAnkleFloorZ = 0.095f;
					PelvisDynamicsInput brakeDyn{};
					brakeDyn.enabled = true;
					brakeDyn.inReversalBrake = true;
					brakeDyn.forwardDecelMps2 = 18.0f;
					float minDescHipsZ = 99.0f;
					for (int s = 0; s < 30; ++s) {
						auto p = standPose;
						TerrainInput t{};
						t.left.valid = true;  t.left.groundLocalZ = -0.26f;
						t.right.valid = true; t.right.groundLocalZ = +0.35f;
						(void)flDesc.Apply(p, left, right, aw, { .contactL = 1.0f, .contactR = 1.0f,
							.actualSpeedMps = 2.0f, .effectiveClipSpeedMps = 2.0f, .deltaTime = 1.0f / 60.0f, .cfg = &dCfg,
							.terrain = &t, .dyn = &brakeDyn });
						const LegFkSnapshot postL = ComputeLegFk(p, left);
						minDescHipsZ = std::min(minDescHipsZ, postL.hipsPos.z);
					}
					std::printf("  RapidCliffDescent: terrZ=(L=%.3f, R=%.3f)m minHipsZ=%.3fm\n",
						flDesc.FootTerrainZ(0), flDesc.FootTerrainZ(1), minDescHipsZ);
					Check(flDesc.FootTerrainZ(1) > 0.28f,
						"Rapid edge descent preserves positive uphill cliff-lip clearance (prevents hollow-mesh back-face miss)");
					Check(flDesc.FootTerrainZ(0) > -0.06f && minDescHipsZ > 0.80f,
						"Rapid edge descent prevents downhill foot plunge & 0.60m cliff squat");
				}
			}
		}
	}
	void TestLiveCaptureSnapRegressions()
	{
		std::printf("\nTesting live-capture snap regressions (Run knee snap, OffsetRoot wall-slide, head whip, toe skim, swing curb)...\n");
		MotionDatabase db;
		std::string err;
		Check(db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err), "Load mmdb for live-capture snap tests");
		if (db.Empty()) return;

		int runIdx = -1;
		int sprintIdx = -1;
		int idleIdx = -1;
		for (std::size_t i = 0; i < db.clips.size(); ++i) {
			if (db.clips[i].name == "M_Relaxed_Run_Loop_F") runIdx = static_cast<int>(i);
			if (db.clips[i].name == "M_Relaxed_Sprint_Loop_F") sprintIdx = static_cast<int>(i);
			if (db.clips[i].name == "M_Relaxed_Stand_Idle_Loop") idleIdx = static_cast<int>(i);
		}
		Check(runIdx >= 0 && sprintIdx >= 0 && idleIdx >= 0, "Found Run_Loop_F, Sprint_Loop_F and Stand_Idle_Loop for snap regressions");
		if (runIdx < 0 || sprintIdx < 0 || idleIdx < 0) return;

		ClipLibrary lib;
		std::vector<std::string> rels{
			db.clips[static_cast<std::size_t>(idleIdx)].glbRelPath,
			db.clips[static_cast<std::size_t>(runIdx)].glbRelPath,
			db.clips[static_cast<std::size_t>(sprintIdx)].glbRelPath,
		};
		Check(LoadClipLibrary(db.rootDir, rels, lib, err), "Load Idle, Run_Loop_F & Sprint_Loop_F GLBs for snap regressions");
		if (!lib.skeleton) return;

		const auto names = lib.skeleton->joint_names();
		std::unordered_map<std::string, int> byName;
		std::vector<std::string> nameVec;
		nameVec.reserve(names.size());
		for (std::size_t i = 0; i < names.size(); ++i) {
			std::string lo = names[i];
			for (char& c : lo) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
			byName[lo] = static_cast<int>(i);
			nameVec.push_back(names[i]);
		}
		LegChainIndices left{ byName["com"], byName["c_hips"], byName["l_thigh"], byName["l_calf"], byName["l_foot"], byName["l_toe"] };
		LegChainIndices right{ byName["com"], byName["c_hips"], byName["r_thigh"], byName["r_calf"], byName["r_foot"], byName["r_toe"] };
		UpperBodyChainIndices ub{};
		ub.com = byName["com"];
		ub.hips = byName["c_hips"];
		ub.spine = { byName["c_spine"], byName["c_spine1"], byName["c_spine2"], byName["c_chest"] };
		ub.head = { byName["c_neck"], byName["c_neck1"], byName["c_head"] };

		const int numJoints = lib.skeleton->num_joints();
		ozz::animation::SamplingJob::Context ctx(numJoints);
		std::vector<ozz::math::SoaTransform> soa(static_cast<std::size_t>(lib.skeleton->num_soa_joints()));
		auto samplePose = [&](std::size_t animIdx, float ratio) {
			ozz::animation::SamplingJob job;
			job.animation = lib.animations[animIdx].get();
			job.context = &ctx;
			job.ratio = std::clamp(ratio, 0.0f, 1.0f);
			job.output = ozz::make_span(soa);
			(void)job.Run();
			std::vector<InertialPoseJoint> out(static_cast<std::size_t>(numJoints));
			for (int s = 0; s < lib.skeleton->num_soa_joints(); ++s) {
				alignas(16) float tx[4], ty[4], tz[4], qx[4], qy[4], qz[4], qw[4];
				ozz::math::StorePtr(soa[s].translation.x, tx);
				ozz::math::StorePtr(soa[s].translation.y, ty);
				ozz::math::StorePtr(soa[s].translation.z, tz);
				ozz::math::StorePtr(soa[s].rotation.x, qx);
				ozz::math::StorePtr(soa[s].rotation.y, qy);
				ozz::math::StorePtr(soa[s].rotation.z, qz);
				ozz::math::StorePtr(soa[s].rotation.w, qw);
				for (int lane = 0; lane < 4; ++lane) {
					const int j = s * 4 + lane;
					if (j >= numJoints) break;
					out[j].pos[0] = tx[lane]; out[j].pos[1] = ty[lane]; out[j].pos[2] = tz[lane];
					out[j].rot[0] = qx[lane]; out[j].rot[1] = qy[lane]; out[j].rot[2] = qz[lane]; out[j].rot[3] = qw[lane];
				}
			}
			return out;
		};
		const auto idlePose = samplePose(0, 0.0f);
		constexpr float dt = 1.0f / 60.0f;

		// 1. Steady & post-turn Run_Loop_F push-off knee snap regression (live captures showed 4.5-8.3 cm IK knee kinks
		//    and 0.45 single-frame lock-weight drops on every running stride).
		{
			const auto& runClip = db.clips[static_cast<std::size_t>(runIdx)];
			const float dur = std::max(0.1f, runClip.DurationSec());
			auto runStrideCheck = [&](float startFrame, const char* label) {
				FootLockController ctrl;
				FootLockController::Config cfg{};
				cfg.followToeRoll = true;
				Vec3 prevCalfPw[2]{}, prev2CalfPw[2]{}, prevCalfIk[2]{}, prev2CalfIk[2]{};
				float prevLk[2]{ 0.0f, 0.0f };
				float maxIkAddKinkCm = 0.0f;
				float maxLkDrop = 0.0f;
				float maxReach = 0.0f;
				for (int s = 0; s < 120; ++s) {
					const float tSec = std::fmod((startFrame / std::max(runClip.fps, 1.0f)) + s * dt, dur);
					auto p = samplePose(1, tSec / dur);
					const auto mfIdx = static_cast<std::uint32_t>(
						std::clamp<int>(static_cast<int>(std::floor(tSec * runClip.fps)), 0, static_cast<int>(runClip.frameCount) - 1));
					const auto& mf = db.frames[runClip.startFrameIndex + mfIdx];
					const LegFkSnapshot preL = ComputeLegFk(p, left);
					const LegFkSnapshot preR = ComputeLegFk(p, right);
					Transform aw{};
					aw.pos.y = 3.83f * s * dt;
					const auto dbg = ctrl.Apply(p, left, right, aw, { .contactL = mf.contactL, .contactR = mf.contactR,
						.actualSpeedMps = 3.83f, .effectiveClipSpeedMps = 3.83f, .deltaTime = dt, .cfg = &cfg });
					const LegFkSnapshot postL = ComputeLegFk(p, left);
					const LegFkSnapshot postR = ComputeLegFk(p, right);
					const LegFkSnapshot pres[2]{ preL, preR };
					const LegFkSnapshot posts[2]{ postL, postR };
					const float lks[2]{ dbg.lockWeightL, dbg.lockWeightR };
					for (int side = 0; side < 2; ++side) {
						if (lks[side] > 0.15f) {
							maxReach = std::max(maxReach, Length(posts[side].footPos - posts[side].thighPos) / (posts[side].upperLen + posts[side].lowerLen));
						}
						if (s >= 2) {
							const Vec3 ddPw = (pres[side].calfPos - prevCalfPw[side]) - (prevCalfPw[side] - prev2CalfPw[side]);
							const Vec3 ddIk = (posts[side].calfPos - prevCalfIk[side]) - (prevCalfIk[side] - prev2CalfIk[side]);
							maxIkAddKinkCm = std::max(maxIkAddKinkCm, (Length(ddIk) - Length(ddPw)) * 100.0f);
						}
						if (s >= 1) {
							maxLkDrop = std::max(maxLkDrop, prevLk[side] - lks[side]);
						}
						prev2CalfPw[side] = prevCalfPw[side]; prevCalfPw[side] = pres[side].calfPos;
						prev2CalfIk[side] = prevCalfIk[side]; prevCalfIk[side] = posts[side].calfPos;
						prevLk[side] = lks[side];
					}
				}
				std::printf("  Run_Loop_F (%s): maxIkAddedKneeKink=%.2fcm maxLkDrop=%.2f maxReach=%.4f\n",
					label, maxIkAddKinkCm, maxLkDrop, maxReach);
				Check(maxIkAddKinkCm < 3.0f, "Run_Loop_F push-off eliminates 4.5-8.3 cm IK-added knee snap");
				Check(maxLkDrop < 0.34f, "Run_Loop_F unlock avoids double-decay 0.45 weight cliff");
				Check(maxReach < 0.985f, "Run_Loop_F push-off keeps knee below 0.99 hyperextension singularity");
			};
			runStrideCheck(0.0f, "steady@0");
			runStrideCheck(13.0f, "post-turn@13");
		}

		// 2. OffsetRootBone::UpdateTranslation obstacle / wall-slide impact regression (reproduces 220326 f=257
		//    where hitting an obstacle and sliding 85 deg sideways jumped OffsetRoot +3.19 cm in 1 frame -> 8.7 cm).
		{
			OffsetRootBoneController orb;
			orb.SyncCapsulePosition(0.0f, 0.0f);
			float x = 0.0f, y = 0.0f;
			for (int s = 0; s < 6; ++s) {
				x += 3.5f * dt;
				(void)orb.UpdateTranslation(x, y, 3.5f, 1.0f, OffsetRootMode::kAccumulate, true, dt);
			}
			float prevX = orb.WorldPosOffsetX();
			float prevY = orb.WorldPosOffsetY();
			float maxSlideStepCm = 0.0f;
			float maxSlideMagCm = 0.0f;
			for (int s = 0; s < 8; ++s) {
				x -= 0.1f * dt;
				y -= 1.1f * dt;  // abrupt 85-deg obstacle slide while clip speed stays 3.3 m/s
				const float mag = orb.UpdateTranslation(x, y, 3.3f, 1.0f, OffsetRootMode::kAccumulate, true, dt);
				maxSlideStepCm = std::max(maxSlideStepCm, std::hypot(orb.WorldPosOffsetX() - prevX, orb.WorldPosOffsetY() - prevY) * 100.0f);
				maxSlideMagCm = std::max(maxSlideMagCm, mag * 100.0f);
				prevX = orb.WorldPosOffsetX();
				prevY = orb.WorldPosOffsetY();
			}
			std::printf("  OffsetRoot wall-slide impact: maxStep=%.2fcm maxMag=%.2fcm\n", maxSlideStepCm, maxSlideMagCm);
			Check(maxSlideStepCm < 0.5f && maxSlideMagCm < 1.0f,
				"OffsetRootBone wall-slide impact never shoves mesh sideways along obstacle");

			// Sustained turn slowdown (1.8 -> 0.8 m/s while clip runs 2.4 m/s, reproduces 220306 f=428..434).
			OffsetRootBoneController orbSlow;
			orbSlow.SyncCapsulePosition(0.0f, 0.0f);
			float sy = 0.0f;
			float peakFwdCm = 0.0f;
			for (int s = 0; s < 20; ++s) {
				const float spd = 1.8f - 0.05f * static_cast<float>(s);
				sy += spd * dt;
				peakFwdCm = std::max(peakFwdCm, orbSlow.UpdateTranslation(0.0f, sy, 2.4f, 1.0f, OffsetRootMode::kAccumulate, true, dt) * 100.0f);
			}
			std::printf("  OffsetRoot turn slowdown: peakFwd=%.2fcm\n", peakFwdCm);
			Check(peakFwdCm < 9.5f, "OffsetRootBone bounds forward lead during turn slowdown (< 9.5 cm vs 14.2 cm recoil)");

			// A turning clip swings wide while the capsule runs straight on. Two slots facing
			// different ways describe the same world travel here.
			TurnTravel swing;
			swing.Add(1.2f, 2.0f, 0.0f, 0.3f);
			swing.Add(-2.0f, 1.2f, OSF::Locomotion::Math::kPi * 0.5f, 0.3f);
			swing.Normalize(0.6f);
			Check(std::abs(swing.velX - 1.2f) < 1e-4f && std::abs(swing.velY - 2.0f) < 1e-4f && std::abs(swing.weight - 1.0f) < 1e-4f,
				"TurnTravel turns each slot's root travel into the same world velocity");
			const OffsetRootBoneController::Config follow{ .followTurnTravel = true };
			OffsetRootBoneController orbTurn;
			orbTurn.SyncCapsulePosition(0.0f, 0.0f);
			float ty = 0.0f, lastX = 0.0f, maxReturnStepCm = 0.0f;
			for (int s = 0; s < 12; ++s) {
				ty += 2.0f * dt;
				(void)orbTurn.UpdateTranslation(0.0f, ty, 2.0f, 1.0f, OffsetRootMode::kInterpolate, true, dt, follow, false, swing);
			}
			const float swungCm = orbTurn.WorldPosOffsetX() * 100.0f;
			Check(swungCm > 15.0f && swungCm < 24.0f && std::abs(orbTurn.WorldPosOffsetY()) < 0.002f,
				"OffsetRootBone follows a turning clip sideways without moving along the capsule's path");
			lastX = orbTurn.WorldPosOffsetX();
			for (int s = 0; s < 90; ++s) {
				ty += 2.0f * dt;
				(void)orbTurn.UpdateTranslation(0.0f, ty, 2.0f, 1.0f, OffsetRootMode::kInterpolate, false, dt);
				maxReturnStepCm = std::max(maxReturnStepCm, std::abs(orbTurn.WorldPosOffsetX() - lastX) * 100.0f);
				lastX = orbTurn.WorldPosOffsetX();
			}
			std::printf("  OffsetRoot turn: swung=%.1fcm, largest return step=%.2fcm\n", swungCm, maxReturnStepCm);
			Check(maxReturnStepCm < 2.0f && std::abs(lastX) < 0.005f, "OffsetRootBone eases home after a turn");

			// An obstacle pins the capsule while the turn keeps walking.
			OffsetRootBoneController orbPinned;
			orbPinned.SyncCapsulePosition(0.0f, 0.0f);
			float pinnedCm = 0.0f;
			for (int s = 0; s < 30; ++s)
				pinnedCm = std::max(pinnedCm, orbPinned.UpdateTranslation(0.0f, 0.0f, 2.0f, 1.0f, OffsetRootMode::kAccumulate, true, dt, follow, false, swing) * 100.0f);
			Check(pinnedCm < 0.1f, "A turning clip never walks the body off a pinned capsule");
		}

		// 3. AdditiveLeanAndLook mid-turn input-release & +-180 deg seam head-whip regression (reproduces 220326 f=606..610).
		{
			AdditiveLeanLibrary leanLib;
			AdditiveAimOffsetLibrary aoLib;
			std::string aErr;
			const bool loadedAdd = leanLib.LoadFromFile(db.rootDir / "holstered_leans.mmlp", aErr) &&
			                       aoLib.LoadFromFile(db.rootDir / "holstered_aimoffset.mmao", aErr);
			Check(loadedAdd, "Loaded holstered_leans.mmlp and holstered_aimoffset.mmao for head-whip regression");
			if (loadedAdd) {
				leanLib.BindSkeleton(nameVec);
				aoLib.BindSkeleton(nameVec);
				const std::vector<int> headChain{ byName["com"], byName["c_spine"], byName["c_spine1"], byName["c_spine2"], byName["c_chest"], byName["c_neck"], byName["c_neck1"], byName["c_head"] };
				auto evalHeadW = [&](const std::vector<InertialPoseJoint>& p, float out[4]) {
					out[0] = 0.0f; out[1] = 0.0f; out[2] = 0.0f; out[3] = 1.0f;
					for (int idx : headChain) {
						if (idx < 0) continue;
						float nxt[4];
						OSF::Locomotion::Math::QuatMul(out, p[static_cast<std::size_t>(idx)].rot, nxt);
						for (int k = 0; k < 4; ++k) out[k] = nxt[k];
					}
				};
				auto qAngle = [](const float a[4], const float b[4]) {
					const float d = std::clamp(std::abs(a[0]*b[0] + a[1]*b[1] + a[2]*b[2] + a[3]*b[3]), 0.0f, 1.0f);
					return 2.0f * std::acos(d) * 57.2957795f;
				};
				AdditiveLeanAndLookController ll;
				float prevHead[4]{ 0, 0, 0, 1 };
				bool hasPrev = false;
				float maxHeadStepDeg = 0.0f;
				constexpr float kDegToRad = 0.0174532925f;
				for (int s = 0; s < 30; ++s) {
					auto p = idlePose;
					const bool hasInput = !(s >= 12 && s <= 14);  // 3-frame mid-turn input gap
					const float visHdg = (85.0f + 2.5f * s) * kDegToRad;
					const float camYaw = 183.0f * kDegToRad;
					const float desYaw = 273.0f * kDegToRad;  // crosses +-180 deg seam relative to visHdg
					ll.UpdateAndApply(p, ub, visHdg, 0.30f * std::sin(visHdg), 0.30f * std::cos(visHdg),
						camYaw, 0.0f, desYaw, hasInput, dt, {}, &leanLib, 1.0f, &aoLib, false, 1.0f);
					float curHead[4];
					evalHeadW(p, curHead);
					if (hasPrev) {
						maxHeadStepDeg = std::max(maxHeadStepDeg, qAngle(prevHead, curHead));
					}
					for (int k = 0; k < 4; ++k) prevHead[k] = curHead[k];
					hasPrev = true;
				}
				std::printf("  AdditiveLeanAndLook mid-turn release + 180 seam: maxHeadStep=%.2f deg/f\n", maxHeadStepDeg);
				Check(maxHeadStepDeg > 0.5f && maxHeadStepDeg < 9.5f, "Mid-turn input gap & 180 seam move head smoothly without 16-17 deg/f whip");
			}
		}

		// 4. ToeArticulation fast low-skim swing snap regression (reproduces 220306 f=487 +17.5 deg 1-frame snap).
		{
			FootLockController ctrlToe;
			FootLockController::Config cfg{};
			cfg.lockStrength = 0.0f;
			Transform aw{};
			auto highPose = idlePose;
			Check(SolveTwoBoneLeg(highPose, left, { ComputeLegFk(idlePose, left).footPos.x, 0.0f, 0.30f }), "Build high swing pose");
			const auto d0 = ctrlToe.Apply(highPose, left, right, aw, { .actualSpeedMps = 3.0f,
				.effectiveClipSpeedMps = 3.0f, .deltaTime = dt, .cfg = &cfg });
			auto lowSkim = idlePose;
			const auto baseL = ComputeLegFk(idlePose, left);
			Check(SolveTwoBoneLeg(lowSkim, left, { baseL.footPos.x, baseL.footPos.y, 0.135f }), "Build low skim pose");
			const auto lowFk = ComputeLegFk(lowSkim, left);
			// Pitch toe sharply downward (-35 deg) as in fast turn swing skim.
			(void)ApplyToeBendActorSpace(lowSkim, left, lowFk.footRot, { 0.0f, 0.0f, 1.0f }, -35.0f * 0.0174532925f);
			const auto d1 = ctrlToe.Apply(lowSkim, left, right, aw, { .actualSpeedMps = 3.0f,
				.effectiveClipSpeedMps = 3.0f, .deltaTime = dt, .cfg = &cfg });
			const float toeJumpDeg = std::abs(d1.toeBendDegL - d0.toeBendDegL);
			std::printf("  ToeArticulation low-skim 1-frame step: %.2f deg\n", toeJumpDeg);
			Check(toeJumpDeg < 8.5f, "Fast swing low-skim never snaps toe by +17.5 deg in a single frame");
		}

		// 5. TerrainIK mid-air swing curb ray-hit regression (reproduces 220306 f=716..723 +10.2 cm/f yank & 0.39 reach fold).
		{
			FootLockController ctrlCurb;
			FootLockController::Config cfg{};
			cfg.lockStrength = 0.0f;
			Transform aw{};
			auto swingPose = idlePose;
			const auto baseL = ComputeLegFk(idlePose, left);
			Check(SolveTwoBoneLeg(swingPose, left, { baseL.footPos.x, baseL.footPos.y + 0.10f, 0.32f }), "Build mid-air swing pose");
			TerrainInput lowT{};
			lowT.left = { true, -0.07f, { 0, 0, 1 } };
			auto p0 = swingPose;
			const auto d0 = ctrlCurb.Apply(p0, left, right, aw, { .contactR = 1.0f, .actualSpeedMps = 2.5f,
				.effectiveClipSpeedMps = 2.5f, .deltaTime = dt, .cfg = &cfg, .terrain = &lowT });
			float prevOff = d0.terrainOffL;
			float maxStepCm = 0.0f;
			float minReach = 1.0f;
			TerrainInput curbT{};
			curbT.left = { true, +0.38f, { 0, 0, 1 } };
			for (int s = 0; s < 12; ++s) {
				auto p = swingPose;
				const auto d = ctrlCurb.Apply(p, left, right, aw, { .contactR = 1.0f, .actualSpeedMps = 2.5f,
					.effectiveClipSpeedMps = 2.5f, .deltaTime = dt, .cfg = &cfg, .terrain = &curbT });
				const auto fk = ComputeLegFk(p, left);
				maxStepCm = std::max(maxStepCm, std::abs(d.terrainOffL - prevOff) * 100.0f);
				minReach = std::min(minReach, Length(fk.footPos - fk.thighPos) / (fk.upperLen + fk.lowerLen));
				prevOff = d.terrainOffL;
			}
			std::printf("  TerrainIK mid-air swing curb hit: max1fStep=%.2fcm minReach=%.3f\n", maxStepCm, minReach);
			Check(maxStepCm < 5.0f, "High curb ray hit under swinging foot glides smoothly (< 5 cm/f vs 10.2 cm/f)");
			Check(minReach > 0.50f, "High curb ray hit under swinging foot never folds leg to 0.39 reach");
		}

		// 6. Sprint_Loop_F & Combat Strafe push-off knee hyperextension kink regression
		//    (reproduces live capture 083349 f=461 Sprint 7.44 cm r_calf & f=1438/2052 Combat 7.7-9.7 cm kinks).
		{
			auto checkSprintLikeClip = [&](
				const MotionDatabase& db,
				const ClipLibrary&    lib,
				int                   dbClipIdx,
				std::size_t           animIdx,
				const LegChainIndices& l,
				const LegChainIndices& r,
				float                 actualSpeed,
				float                 playRate,
				const Vec3&           strideDirLocal,
				const char*           label) {
				const auto& cl = db.clips[static_cast<std::size_t>(dbClipIdx)];
				const float dur = std::max(0.1f, cl.DurationSec());
				ozz::animation::SamplingJob::Context lCtx(lib.NumJoints());
				std::vector<ozz::math::SoaTransform> lSoa(static_cast<std::size_t>(lib.skeleton->num_soa_joints()));
				auto sampleLocal = [&](float ratio) {
					ozz::animation::SamplingJob j;
					j.animation = lib.animations[animIdx].get();
					j.context = &lCtx;
					j.ratio = std::clamp(ratio, 0.0f, 1.0f);
					j.output = ozz::make_span(lSoa);
					(void)j.Run();
					std::vector<JointTrs> trs;
					UnpackSoaToTrs(lSoa, lib.NumJoints(), trs);
					std::vector<InertialPoseJoint> out(static_cast<std::size_t>(lib.NumJoints()));
					for (int k = 0; k < lib.NumJoints(); ++k) {
						for (int a = 0; a < 3; ++a) out[static_cast<std::size_t>(k)].pos[a] = trs[static_cast<std::size_t>(k)].pos[a];
						for (int a = 0; a < 4; ++a) out[static_cast<std::size_t>(k)].rot[a] = trs[static_cast<std::size_t>(k)].rot[a];
					}
					return out;
				};

				FootLockController ctrl;
				FootLockController::Config cfg{};
				cfg.followToeRoll = true;
				Vec3 prevCalfPw[2]{}, prev2CalfPw[2]{}, prevCalfIk[2]{}, prev2CalfIk[2]{};
				float maxIkAddKinkCm = 0.0f;
				float maxReach = 0.0f;
				float maxIkAddedSingularityReach = 0.0f;
				for (int s = 0; s < 140; ++s) {
					const float tSec = std::fmod(s * dt * playRate, dur);
					auto p = sampleLocal(tSec / dur);
					const auto mfIdx = static_cast<std::uint32_t>(
						std::clamp<int>(static_cast<int>(std::floor(tSec * cl.fps)), 0, static_cast<int>(cl.frameCount) - 1));
					const auto& mf = db.frames[cl.startFrameIndex + mfIdx];
					const LegFkSnapshot preL = ComputeLegFk(p, l);
					const LegFkSnapshot preR = ComputeLegFk(p, r);
					Transform aw{};
					aw.pos = { strideDirLocal.x * actualSpeed * s * dt,
					           strideDirLocal.y * actualSpeed * s * dt, 0.0f };
					const float clipSpd = std::max(0.1f, mf.rootSpeedXY * playRate);
					const auto dbg = ctrl.Apply(p, l, r, aw, { .contactL = mf.contactL, .contactR = mf.contactR,
						.actualSpeedMps = actualSpeed, .effectiveClipSpeedMps = clipSpd, .deltaTime = dt, .cfg = &cfg,
						.strideDirLocal = strideDirLocal });
					const LegFkSnapshot postL = ComputeLegFk(p, l);
					const LegFkSnapshot postR = ComputeLegFk(p, r);
					const LegFkSnapshot pres[2]{ preL, preR };
					const LegFkSnapshot posts[2]{ postL, postR };
					const float lks[2]{ dbg.lockWeightL, dbg.lockWeightR };
					for (int side = 0; side < 2; ++side) {
						if (lks[side] > 0.15f) {
							const float preRFrac = Length(pres[side].footPos - pres[side].thighPos) / (pres[side].upperLen + pres[side].lowerLen);
							const float postRFrac = Length(posts[side].footPos - posts[side].thighPos) / (posts[side].upperLen + posts[side].lowerLen);
							maxReach = std::max(maxReach, postRFrac);
							if (postRFrac > 0.975f) {
								maxIkAddedSingularityReach = std::max(maxIkAddedSingularityReach, postRFrac - preRFrac);
							}
						}
						if (s >= 2) {
							const Vec3 ddPw = (pres[side].calfPos - prevCalfPw[side]) - (prevCalfPw[side] - prev2CalfPw[side]);
							const Vec3 ddIk = (posts[side].calfPos - prevCalfIk[side]) - (prevCalfIk[side] - prev2CalfIk[side]);
							maxIkAddKinkCm = std::max(maxIkAddKinkCm, (Length(ddIk) - Length(ddPw)) * 100.0f);
						}
						prev2CalfPw[side] = prevCalfPw[side]; prevCalfPw[side] = pres[side].calfPos;
						prev2CalfIk[side] = prevCalfIk[side]; prevCalfIk[side] = posts[side].calfPos;
					}
				}
				std::printf("  PushOffKink %-24s: maxIkAddedKneeKink=%.2fcm maxReach=%.4f (ikAddOver97=%.4f)\n",
					label, maxIkAddKinkCm, maxReach, maxIkAddedSingularityReach);
				Check(maxIkAddKinkCm < 3.6f, "Sprint/Combat push-off eliminates 6-9.7 cm IK-added knee hyperextension kinks");
				Check(maxReach < 0.988f && (maxReach < 0.985f || maxIkAddedSingularityReach < 0.015f),
					"Sprint/Combat push-off keeps locked leg out of 0.99 knee singularity");
			};

			checkSprintLikeClip(db, lib, sprintIdx, 2, left, right, 5.98f, 1.00f, { 0.0f, 1.0f, 0.0f }, "Sprint_Loop_F 1.0x");
			checkSprintLikeClip(db, lib, sprintIdx, 2, left, right, 5.98f, 0.80f, { 0.0f, 1.0f, 0.0f }, "Sprint_Loop_F 0.80x");

			MotionDatabase cdb;
			std::string cErr;
			if (cdb.LoadFromFile("assets/gasp_combat/combat.mmdb", cErr) && !cdb.Empty()) {
				int cRunF = -1, cRunLL = -1, cRunBR = -1;
				for (std::size_t i = 0; i < cdb.clips.size(); ++i) {
					if (cdb.clips[i].name == "M_Neutral_Run_Loop_F")  cRunF  = static_cast<int>(i);
					if (cdb.clips[i].name == "M_Neutral_Run_Loop_LL") cRunLL = static_cast<int>(i);
					if (cdb.clips[i].name == "M_Neutral_Run_Loop_BR") cRunBR = static_cast<int>(i);
				}
				Check(cRunF >= 0 && cRunLL >= 0 && cRunBR >= 0, "Found combat strafe clips (F, LL, BR) in combat.mmdb");
				if (cRunF >= 0 && cRunLL >= 0 && cRunBR >= 0) {
					ClipLibrary cLib;
					std::vector<std::string> cRels{
						cdb.clips[static_cast<std::size_t>(cRunF)].glbRelPath,
						cdb.clips[static_cast<std::size_t>(cRunLL)].glbRelPath,
						cdb.clips[static_cast<std::size_t>(cRunBR)].glbRelPath,
					};
					Check(LoadClipLibrary(cdb.rootDir, cRels, cLib, cErr), "Load combat strafe GLBs");
					if (cLib.skeleton) {
						std::unordered_map<std::string, int> cByName;
						const auto cNames = cLib.skeleton->joint_names();
						for (std::size_t i = 0; i < cNames.size(); ++i) {
							std::string lo = cNames[i];
							for (char& c : lo) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
							cByName[lo] = static_cast<int>(i);
						}
						const LegChainIndices cL{ cByName["com"], cByName["c_hips"], cByName["l_thigh"], cByName["l_calf"], cByName["l_foot"], cByName["l_toe"] };
						const LegChainIndices cR{ cByName["com"], cByName["c_hips"], cByName["r_thigh"], cByName["r_calf"], cByName["r_foot"], cByName["r_toe"] };
						checkSprintLikeClip(cdb, cLib, cRunF,  0, cL, cR, 4.10f, 1.00f, {  0.0f,  1.0f, 0.0f }, "Combat Run_Loop_F");
						checkSprintLikeClip(cdb, cLib, cRunLL, 1, cL, cR, 4.10f, 1.00f, { -1.0f,  0.0f, 0.0f }, "Combat Run_Loop_LL");
						checkSprintLikeClip(cdb, cLib, cRunBR, 2, cL, cR, 4.10f, 1.00f, {  0.7071f, -0.7071f, 0.0f }, "Combat Run_Loop_BR");
					}
				}
			}
		}

		// 7. Steep push-off toe hinge continuity regression (reproduces live capture 083349 f=1426/151/316 where
		//    ApplyToeBendActorSpace dropped 31 deg -> 0 deg -> 15 deg in 1 frame as toeFwd passed -85.4 deg vertical).
		{
			constexpr float kDegToRad = 0.0174532925f;
			constexpr float kRadToDeg = 57.2957795f;
			const LegFkSnapshot baseFkL = ComputeLegFk(idlePose, left);
			Vec3 cachedHingeFootLocal{};
			float prevToeLocal[4]{};
			bool hasPrevToe = false;
			int dropCount = 0;
			float maxToeStepDeg = 0.0f;
			for (int deg = -40; deg >= -105; deg -= 1) {
				auto p = idlePose;
				float qPitch[4]{ std::sin(0.5f * static_cast<float>(deg) * kDegToRad), 0.0f, 0.0f, std::cos(0.5f * static_cast<float>(deg) * kDegToRad) };
				float footRot[4];
				OSF::Locomotion::Math::QuatMul(qPitch, baseFkL.footRot, footRot);
				const bool ok = ApplyToeBendActorSpace(p, left, footRot, { 0.0f, 0.0f, 1.0f }, 25.0f * kDegToRad, &cachedHingeFootLocal);
				if (!ok) ++dropCount;
				const float* cur = p[static_cast<std::size_t>(left.toe)].rot;
				if (hasPrevToe) {
					const float d = std::clamp(std::abs(
						prevToeLocal[0] * cur[0] + prevToeLocal[1] * cur[1] +
						prevToeLocal[2] * cur[2] + prevToeLocal[3] * cur[3]), 0.0f, 1.0f);
					maxToeStepDeg = std::max(maxToeStepDeg, 2.0f * std::acos(d) * kRadToDeg);
				}
				for (int k = 0; k < 4; ++k) prevToeLocal[k] = cur[k];
				hasPrevToe = true;
			}
			std::printf("  SteepToeHinge (-40..-105d @+25d bend): drops=%d max1fToeStep=%.2f deg\n", dropCount, maxToeStepDeg);
			Check(dropCount == 0 && maxToeStepDeg < 4.0f,
				"Steep push-off toe hinge preserves smooth +25 deg dorsiflexion past -90 deg (zero 30 deg 1-frame dropout)");
		}

		// 8. Sprint arm-swing ArmClearanceController smoothness & Spacesuit Idle hip-pouch clearance regressions
		//    (reproduces live capture 083349 f=361->362 +10.6 deg r_biceps snap and spacesuit idle hand clipping).
		{
			ArmClearanceChainIndices armChain{};
			armChain.com = byName["com"];
			armChain.spine = { byName["c_spine"], byName["c_spine1"], byName["c_spine2"], byName["c_chest"] };
			armChain.lClavicle = byName["l_clavicle"]; armChain.lBiceps = byName["l_biceps"];
			armChain.lForearm  = byName["l_forearm"];  armChain.lWrist  = byName["l_wrist"];
			armChain.rClavicle = byName["r_clavicle"]; armChain.rBiceps = byName["r_biceps"];
			armChain.rForearm  = byName["r_forearm"];  armChain.rWrist  = byName["r_wrist"];
			// Compute bind chest world rotation as the game does.
			{
				float cw[4];
				for (int k = 0; k < 4; ++k) cw[k] = lib.restPose[static_cast<std::size_t>(armChain.com)].rot[k];
				for (int idx : armChain.spine) {
					float nxt[4];
					OSF::Locomotion::Math::QuatMul(cw, lib.restPose[static_cast<std::size_t>(idx)].rot, nxt);
					for (int k = 0; k < 4; ++k) cw[k] = nxt[k];
				}
				for (int k = 0; k < 4; ++k) armChain.chestBindW[k] = cw[k];
			}

			auto qAngDeg = [](const float a[4], const float b[4]) {
				const float d = std::clamp(std::abs(a[0]*b[0] + a[1]*b[1] + a[2]*b[2] + a[3]*b[3]), 0.0f, 1.0f);
				return 2.0f * std::acos(d) * 57.2957795f;
			};
			auto evalJointPos = [&](const std::vector<InertialPoseJoint>& p, const std::vector<int>& chain) {
				Vec3 pos{ p[static_cast<std::size_t>(armChain.com)].pos[0],
				          p[static_cast<std::size_t>(armChain.com)].pos[1],
				          p[static_cast<std::size_t>(armChain.com)].pos[2] };
				float rot[4];
				for (int k = 0; k < 4; ++k) rot[k] = p[static_cast<std::size_t>(armChain.com)].rot[k];
				for (int j : chain) {
					const Vec3 lp{ p[static_cast<std::size_t>(j)].pos[0],
					               p[static_cast<std::size_t>(j)].pos[1],
					               p[static_cast<std::size_t>(j)].pos[2] };
					pos = pos + OSF::Locomotion::RigMath::QuatRotate(rot, lp);
					float nr[4];
					OSF::Locomotion::Math::QuatMul(rot, p[static_cast<std::size_t>(j)].rot, nr);
					for (int k = 0; k < 4; ++k) rot[k] = nr[k];
				}
				return pos;
			};
			const std::vector<int> lWrChain{ armChain.spine[0], armChain.spine[1], armChain.spine[2], armChain.spine[3], armChain.lClavicle, armChain.lBiceps, armChain.lForearm, armChain.lWrist };
			const std::vector<int> rWrChain{ armChain.spine[0], armChain.spine[1], armChain.spine[2], armChain.spine[3], armChain.rClavicle, armChain.rBiceps, armChain.rForearm, armChain.rWrist };

			// 8a. Sprint arm-swing smoothness (clothing, spacesuit and heavy body at 5.98 m/s):
			struct SprintOutfit
			{
				const char* name;
				bool        suit;
				float       bodyBulk;
			};
			const auto& spClip = db.clips[static_cast<std::size_t>(sprintIdx)];
			const float spDur = std::max(0.1f, spClip.DurationSec());
			for (const auto& [name, suit, bodyBulk] : { SprintOutfit{ "cloth", false, 0.0f }, SprintOutfit{ "suit", true, 0.0f },
			                                           SprintOutfit{ "heavy body", false, 1.0f }, SprintOutfit{ "heavy body in suit", true, 1.0f } }) {
				ArmClearanceController ac;
				ArmClearanceController::Config cfg{};
				cfg.bodyBulk = bodyBulk;
				float prevDeltaL = 0.0f, prevDeltaR = 0.0f;
				Vec3 prevWrRaw[2]{}, prev2WrRaw[2]{}, prevWrOut[2]{}, prev2WrOut[2]{};
				float maxAddedBicepsStepDeg = 0.0f;
				float maxAddedWristKinkCm = 0.0f;
				for (int s = 0; s < 120; ++s) {
					const float tSec = std::fmod(s * dt, spDur);
					const auto raw = samplePose(2, tSec / spDur);
					auto out = raw;
					ac.UpdateAndApply(out, armChain, suit, dt, cfg, 5.98f);
					const float dL = qAngDeg(raw[static_cast<std::size_t>(armChain.lBiceps)].rot, out[static_cast<std::size_t>(armChain.lBiceps)].rot);
					const float dR = qAngDeg(raw[static_cast<std::size_t>(armChain.rBiceps)].rot, out[static_cast<std::size_t>(armChain.rBiceps)].rot);
					if (s >= 1) {
						maxAddedBicepsStepDeg = std::max(maxAddedBicepsStepDeg, std::max(std::abs(dL - prevDeltaL), std::abs(dR - prevDeltaR)));
					}
					prevDeltaL = dL;
					prevDeltaR = dR;

					const Vec3 wrRaw[2]{ evalJointPos(raw, lWrChain), evalJointPos(raw, rWrChain) };
					const Vec3 wrOut[2]{ evalJointPos(out, lWrChain), evalJointPos(out, rWrChain) };
					if (s >= 2) {
						for (int side = 0; side < 2; ++side) {
							const Vec3 ddRaw = (wrRaw[side] - prevWrRaw[side]) - (prevWrRaw[side] - prev2WrRaw[side]);
							const Vec3 ddOut = (wrOut[side] - prevWrOut[side]) - (prevWrOut[side] - prev2WrOut[side]);
							maxAddedWristKinkCm = std::max(maxAddedWristKinkCm, (Length(ddOut) - Length(ddRaw)) * 100.0f);
						}
					}
					for (int side = 0; side < 2; ++side) {
						prev2WrRaw[side] = prevWrRaw[side]; prevWrRaw[side] = wrRaw[side];
						prev2WrOut[side] = prevWrOut[side]; prevWrOut[side] = wrOut[side];
					}
				}
				std::printf("  SprintArmClearance (%s): maxAddedBicepsStep=%.2f deg/f maxAddedWristKink=%.2f cm\n",
					name, maxAddedBicepsStepDeg, maxAddedWristKinkCm);
				Check(maxAddedBicepsStepDeg < 2.5f && maxAddedWristKinkCm < 1.5f,
					"Sprint arm swing has zero +10.6 deg shoulder / 7.6 cm wrist ArmClearance snap");
			}

			// 8b. Room between the hands and the hips over the whole idle. He stands turned with one shoulder lower, so
			//     measure each hand from its own thigh bone. The limits are just under what the level idle before this one had.
			struct IdleOutfit
			{
				const char* name;
				bool        suit;
				float       suitClearance;
				float       leastM;
			};
			for (const auto& [name, suit, suitClearance, leastM] : { IdleOutfit{ "cloth", false, 1.0f, 0.15f },
			         IdleOutfit{ "suit", true, 1.0f, 0.19f }, IdleOutfit{ "suit at the lowest setting", true, 0.75f, 0.18f } }) {
				ArmClearanceController ac;
				ArmClearanceController::Config cfg{};
				cfg.suitClearanceScale = suitClearance;
				float gap[2]{ 1.0f, 1.0f };
				for (int s = 0; s < 60; ++s) {
					auto pose = samplePose(0, static_cast<float>(s) / 60.0f);
					ac.UpdateAndApply(pose, armChain, suit, dt, cfg);
					const Vec3 wrists[2]{ evalJointPos(pose, lWrChain), evalJointPos(pose, rWrChain) };
					const LegFkSnapshot legs[2]{ ComputeLegFk(pose, left), ComputeLegFk(pose, right) };
					for (int side = 0; side < 2; ++side) {
						const Vec3 hip = legs[side].thighPos, thigh = legs[side].calfPos - hip;
						const float along = std::clamp(Dot(wrists[side] - hip, thigh) / Dot(thigh, thigh), 0.0f, 1.0f);
						gap[side] = std::min(gap[side], Length(wrists[side] - hip - thigh * along));
					}
				}
				std::printf("  IdleHandRoom (%s): L=%.1fcm R=%.1fcm\n", name, gap[0] * 100.0f, gap[1] * 100.0f);
				Check(std::min(gap[0], gap[1]) > leastM, "Both idle hands keep clear of the hips and pouches");
			}
		}
	}

	void TestUphillStairUprightPelvis()
	{
		std::printf("Testing uphill stair-climbing upright pelvis (Walk/Run Slope_up, flat Walk/Run/Sprint, capsule lag, downhill)...\n");
		MotionDatabase db;
		std::string err;
		Check(db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err), "Load holstered.mmdb for stair pelvis test");
		if (db.clips.empty()) return;

		const char* clipNames[6]{
			"M_Relaxed_Walk_Slope_up_Loop_F",
			"M_Relaxed_Run_Slope_up_Loop_F",
			"M_Relaxed_Walk_Loop_F",
			"M_Relaxed_Run_Loop_F",
			"M_Relaxed_Sprint_Loop_F",
			"M_Relaxed_Walk_Slope_down_Loop_F",
		};
		int clipIds[6]{ -1, -1, -1, -1, -1, -1 };
		for (std::size_t i = 0; i < db.clips.size(); ++i) {
			for (int k = 0; k < 6; ++k) {
				if (db.clips[i].name == clipNames[k]) clipIds[k] = static_cast<int>(i);
			}
		}
		for (int k = 0; k < 6; ++k) {
			Check(clipIds[k] >= 0, "Found stair/slope test clip in holstered.mmdb");
			if (clipIds[k] < 0) return;
		}

		std::vector<std::string> rels;
		for (int k = 0; k < 6; ++k) rels.push_back(db.clips[static_cast<std::size_t>(clipIds[k])].glbRelPath);
		ClipLibrary lib;
		Check(LoadClipLibrary(db.rootDir, rels, lib, err), "Load stair/slope GLBs");
		if (!lib.Valid()) return;

		std::unordered_map<std::string, int> byName;
		const auto names = lib.skeleton->joint_names();
		for (int i = 0; i < lib.NumJoints(); ++i) byName[ToLower(names[i])] = i;
		const LegChainIndices left{ byName["com"], byName["c_hips"], byName["l_thigh"], byName["l_calf"], byName["l_foot"], byName["l_toe"] };
		const LegChainIndices right{ byName["com"], byName["c_hips"], byName["r_thigh"], byName["r_calf"], byName["r_foot"], byName["r_toe"] };
		Check(left.Valid() && right.Valid(), "Leg chains valid for stair pelvis test");

		ozz::animation::SamplingJob::Context ctx(lib.NumJoints());
		std::vector<ozz::math::SoaTransform> soa(static_cast<std::size_t>(lib.skeleton->num_soa_joints()));
		std::vector<JointTrs> trs;
		auto samplePose = [&](std::size_t idx, float ratio, std::vector<InertialPoseJoint>& out) {
			ozz::animation::SamplingJob job;
			job.animation = lib.animations[idx].get();
			job.context = &ctx;
			job.ratio = std::clamp(ratio, 0.0f, 1.0f);
			job.output = ozz::make_span(soa);
			(void)job.Run();
			UnpackSoaToTrs(soa, lib.NumJoints(), trs);
			out.resize(static_cast<std::size_t>(lib.NumJoints()));
			for (int j = 0; j < lib.NumJoints(); ++j) {
				for (int c = 0; c < 3; ++c) out[static_cast<std::size_t>(j)].pos[c] = trs[static_cast<std::size_t>(j)].pos[c];
				for (int c = 0; c < 4; ++c) out[static_cast<std::size_t>(j)].rot[c] = trs[static_cast<std::size_t>(j)].rot[c];
			}
		};

		auto kneeFlexDeg = [](const LegFkSnapshot& fk) noexcept -> float {
			const Vec3 u = fk.calfPos - fk.thighPos;
			const Vec3 v = fk.footPos - fk.calfPos;
			const float du = Length(u), dv = Length(v);
			if (du < 1e-4f || dv < 1e-4f) return 0.0f;
			const float c = std::clamp(Dot(u, v) / (du * dv), -1.0f, 1.0f);
			return std::acos(c) * 57.29578f;
		};

		struct StairResult {
			float minHipsZ = 99.0f;
			float avgHipsZ = 0.0f;
			float maxDropCm = 0.0f;
			float maxLiftCm = 0.0f;
			float avgMidKneeDeg = 0.0f;
			float max1fHipsDzCm = 0.0f;
			float max1fFootDzCm = 0.0f;
			float maxReachFrac = 0.0f;
		};

		auto runCase = [&](std::size_t libIdx, float speed, float slopeDeg, float slopeW, float uphillW, float capsuleLagM = 0.0f) {
			const auto& sc = db.clips[static_cast<std::size_t>(clipIds[libIdx])];
			const float grade = std::tan(slopeDeg * 0.0174532925f);
			FootLockController fl;
			FootLockController::Config cfg{};
			cfg.minAnkleFloorZ = 0.095f;
			cfg.slopeClipWeight = slopeW;
			cfg.uphillSlopeClipWeight = uphillW;
			cfg.travelSlopeRad = slopeDeg * 0.0174532925f;
			cfg.followToeRoll = (speed >= 3.0f && slopeW < 0.1f);

			PelvisDynamicsInput dyn{};
			dyn.enabled = true;
			dyn.gravityScaleG = 1.0f;

			constexpr float dt = 1.0f / 60.0f;
			float capY = 0.0f, capZ = 0.0f, clipT = 0.0f;
			float prevHipsZ = 0.0f, prevLz = 0.0f, prevRz = 0.0f;
			bool hasPrev = false;
			int midKneeN = 0;
			StairResult res{};
			constexpr int kWarmup = 20;
			constexpr int kFrames = 110;

			for (int s = 0; s < kWarmup + kFrames; ++s) {
				const float dur = std::max(sc.DurationSec(), 1e-4f);
				const float tWrap = std::fmod(clipT, dur);
				std::vector<InertialPoseJoint> p;
				samplePose(libIdx, tWrap / dur, p);

				const float fEx = tWrap * sc.fps;
				const std::uint32_t f0 = std::min<std::uint32_t>(static_cast<std::uint32_t>(fEx), sc.frameCount - 1u);
				const std::uint32_t f1 = (f0 + 1u) % sc.frameCount;
				const float frac = std::clamp(fEx - static_cast<float>(f0), 0.0f, 1.0f);
				const auto& mf0 = db.frames[sc.startFrameIndex + f0];
				const auto& mf1 = db.frames[sc.startFrameIndex + f1];
				const float cL = mf0.contactL + (mf1.contactL - mf0.contactL) * frac;
				const float cR = mf0.contactR + (mf1.contactR - mf0.contactR) * frac;
				const float cSpd = mf0.rootSpeedXY + (mf1.rootSpeedXY - mf0.rootSpeedXY) * frac;

				const LegFkSnapshot preL = ComputeLegFk(p, left);
				const LegFkSnapshot preR = ComputeLegFk(p, right);
				TerrainInput terr{};
				terr.left.valid = true;
				terr.left.groundLocalZ = std::clamp(preL.footPos.y * grade + capsuleLagM, -0.22f, 0.30f);
				terr.right.valid = true;
				terr.right.groundLocalZ = std::clamp(preR.footPos.y * grade + capsuleLagM, -0.22f, 0.30f);

				capY += speed * dt;
				capZ += speed * grade * dt;
				Transform aw{};
				aw.row0 = { 1, 0, 0 }; aw.row1 = { 0, 1, 0 }; aw.row2 = { 0, 0, 1 };
				aw.pos = { 0.0f, capY, capZ };

				const auto dbg = fl.Apply(p, left, right, aw, { .contactL = cL, .contactR = cR, .actualSpeedMps = speed,
					.effectiveClipSpeedMps = cSpd, .deltaTime = dt, .cfg = &cfg, .terrain = &terr, .preFkL = &preL,
					.preFkR = &preR, .dyn = &dyn });
				const LegFkSnapshot postL = ComputeLegFk(p, left);
				const LegFkSnapshot postR = ComputeLegFk(p, right);

				if (s >= kWarmup) {
					res.minHipsZ = std::min(res.minHipsZ, postL.hipsPos.z);
					res.avgHipsZ += postL.hipsPos.z;
					res.maxDropCm = std::max(res.maxDropCm, dbg.pelvisDrop * 100.0f);
					res.maxLiftCm = std::max(res.maxLiftCm, dbg.pelvisLift * 100.0f);
					if (cL > 0.7f && std::abs(postL.footPos.y) < 0.12f) {
						res.avgMidKneeDeg += kneeFlexDeg(postL);
						++midKneeN;
					}
					if (cR > 0.7f && std::abs(postR.footPos.y) < 0.12f) {
						res.avgMidKneeDeg += kneeFlexDeg(postR);
						++midKneeN;
					}
					const float reachL = Length(postL.footPos - postL.thighPos) / (postL.upperLen + postL.lowerLen);
					const float reachR = Length(postR.footPos - postR.thighPos) / (postR.upperLen + postR.lowerLen);
					res.maxReachFrac = std::max(res.maxReachFrac, std::max(reachL, reachR));
					if (hasPrev) {
						res.max1fHipsDzCm = std::max(res.max1fHipsDzCm, std::abs(postL.hipsPos.z - prevHipsZ) * 100.0f);
						res.max1fFootDzCm = std::max(res.max1fFootDzCm, std::max(std::abs(postL.footPos.z - prevLz), std::abs(postR.footPos.z - prevRz)) * 100.0f);
					}
					prevHipsZ = postL.hipsPos.z;
					prevLz = postL.footPos.z;
					prevRz = postR.footPos.z;
					hasPrev = true;
				}
				clipT += dt;
			}
			res.avgHipsZ /= static_cast<float>(kFrames);
			if (midKneeN > 0) res.avgMidKneeDeg /= static_cast<float>(midKneeN);
			return res;
		};

		const auto walkSlope28 = runCase(0, 1.69f, 28.0f, 1.0f, 1.0f);
		const auto runSlope28  = runCase(1, 3.83f, 28.0f, 1.0f, 1.0f);
		const auto runSlope11  = runCase(1, 3.83f, 11.0f, 1.0f, 1.0f);
		const auto walkFlat28  = runCase(2, 1.69f, 28.0f, 0.0f, 0.0f);
		const auto runFlat28   = runCase(3, 3.83f, 28.0f, 0.0f, 0.0f);
		const auto sprint28    = runCase(4, 5.98f, 28.0f, 0.0f, 0.0f);
		const auto walkLag28   = runCase(0, 1.69f, 28.0f, 1.0f, 1.0f, +0.12f);
		const auto walkDown28  = runCase(5, 1.69f, -28.0f, 1.0f, 0.0f);

		auto printRes = [](const char* label, const StairResult& r) {
			std::printf("  %-22s: hipsZ=[%.3f..avg %.3f]m drop=%.1fcm lift=%.1fcm midKnee=%.1fd max1fHips=%.2fcm max1fFoot=%.2fcm maxReach=%.3f\n",
				label, r.minHipsZ, r.avgHipsZ, r.maxDropCm, r.maxLiftCm, r.avgMidKneeDeg, r.max1fHipsDzCm, r.max1fFootDzCm, r.maxReachFrac);
		};
		printRes("Walk_Slope_up 28d", walkSlope28);
		printRes("Run_Slope_up 28d", runSlope28);
		printRes("Run_Slope_up 11d", runSlope11);
		printRes("Walk_Loop_F 28d", walkFlat28);
		printRes("Run_Loop_F 28d", runFlat28);
		printRes("Sprint_Loop_F 28d", sprint28);
		printRes("Walk_Slope_up +12lag", walkLag28);
		printRes("Walk_Slope_down -28d", walkDown28);

		Check(walkSlope28.minHipsZ >= 0.87f && walkSlope28.avgHipsZ >= 0.94f,
			"Walk_Slope_up 28-deg stairs stays upright (min >= 0.87m, avg >= 0.94m vs legacy 0.73m crouch)");
		Check(walkSlope28.avgMidKneeDeg < 58.0f,
			"Walk_Slope_up 28-deg mid-stance knee opens upright (< 58 deg vs legacy 67-90 deg crouch)");
		Check(runSlope28.minHipsZ >= 0.90f && runSlope28.avgHipsZ >= 0.96f,
			"Run_Slope_up 28-deg stairs stays upright (min >= 0.90m, avg >= 0.96m vs legacy 0.75m crouch)");
		Check(runSlope11.minHipsZ >= 0.90f && runSlope11.avgHipsZ >= 0.96f,
			"Run_Slope_up 11-deg mild ramp stays upright (eliminates 0.744m crouch repro)");
		Check(walkFlat28.minHipsZ >= 0.88f && walkFlat28.maxDropCm <= 8.5f,
			"Flat Walk_Loop_F climbing 28-deg stairs avoids blind -22cm crouch drop");
		Check(runFlat28.minHipsZ >= 0.89f && runFlat28.maxDropCm <= 8.5f,
			"Flat Run_Loop_F climbing 28-deg stairs avoids blind -22cm crouch drop");
		Check(sprint28.minHipsZ >= 0.89f && sprint28.maxDropCm <= 8.5f,
			"Sprint_Loop_F climbing 28-deg stairs avoids blind -22cm crouch drop");
		Check(walkLag28.avgHipsZ > walkSlope28.avgHipsZ + 0.01f,
			"Elevated mid-stance capsule-lag tread lifts pelvis further upright");
		Check(walkDown28.maxLiftCm < 0.5f,
			"Downhill Slope_down never triggers uphill pelvis lift");
		Check(walkSlope28.max1fHipsDzCm < 2.5f && runSlope28.max1fHipsDzCm < 2.5f && walkFlat28.max1fHipsDzCm < 2.5f,
			"Uphill stair pelvis height transitions smoothly (< 2.5 cm/frame)");
		Check(walkSlope28.maxReachFrac < 0.995f && runSlope28.maxReachFrac < 0.995f && walkFlat28.maxReachFrac < 0.995f,
			"Uphill stair legs stay within natural anatomical reach without straight-leg lock");

		// Discrete staircase penetration, smoothness & flat-tread sole leveling checks
		// (19 cm risers, 34 cm horizontal treads — reproduces live capture 20261215_233145).
		auto runDiscreteStairClipCheck = [&](const char* label, std::size_t libIdx, float speed, float slopeW, float uphillW, float downhillW = 0.0f) {
			const auto& sc = db.clips[static_cast<std::size_t>(clipIds[libIdx])];
			constexpr float kTread = 0.34f;
			constexpr float kRiser = 0.19f;
			const float sign = (downhillW > 0.5f) ? -1.0f : 1.0f;
			const float stairGrade = sign * (kRiser / kTread);
			auto stepZAt = [&](float worldY) noexcept -> float {
				// Capsule rides tangent to the TOP of step nosings in both directions:
				// uphill (sign=+1) steps lie below y*grade via floor(); downhill (sign=-1)
				// steps lie below y*grade via ceil() so capZ never tunnels inside concrete!
				const float idx = (sign > 0.0f) ? std::floor(worldY / kTread) : std::ceil(worldY / kTread);
				return idx * (sign * kRiser);
			};
			FootLockController fl;
			FootLockController::Config cfg{};
			cfg.minAnkleFloorZ = 0.095f;
			cfg.slopeClipWeight = slopeW;
			cfg.uphillSlopeClipWeight = uphillW;
			cfg.downhillSlopeClipWeight = downhillW;
			cfg.travelSlopeRad = std::atan(stairGrade);
			cfg.followToeRoll = (speed >= 3.0f && slopeW < 0.1f);
			PelvisDynamicsInput dyn{};
			dyn.enabled = true;
			dyn.gravityScaleG = 1.0f;

			constexpr float dt = 1.0f / 60.0f;
			float capY = 0.0f, clipT = 0.0f;
			float worstAnklePenCm = 0.0f;
			float worstPlantedBallPenCm = 0.0f;
			float worst1fFootDzCm = 0.0f;
			float maxPlantedToeDeg = 0.0f;
			float minHipsZ = 99.0f, maxHipsZ = -99.0f;
			float maxHeelWalkBallAboveAnkleCm = -99.0f;
			float prevLz = 0.0f, prevRz = 0.0f;
			bool hasPrev = false;

			for (int s = 0; s < 140; ++s) {
				const float dur = std::max(sc.DurationSec(), 1e-4f);
				const float tWrap = std::fmod(clipT, dur);
				std::vector<InertialPoseJoint> p;
				samplePose(libIdx, tWrap / dur, p);
				const float fEx = tWrap * sc.fps;
				const std::uint32_t f0 = std::min<std::uint32_t>(static_cast<std::uint32_t>(fEx), sc.frameCount - 1u);
				const std::uint32_t f1 = (f0 + 1u) % sc.frameCount;
				const float frac = std::clamp(fEx - static_cast<float>(f0), 0.0f, 1.0f);
				const auto& mf0 = db.frames[sc.startFrameIndex + f0];
				const auto& mf1 = db.frames[sc.startFrameIndex + f1];
				const float cL = mf0.contactL + (mf1.contactL - mf0.contactL) * frac;
				const float cR = mf0.contactR + (mf1.contactR - mf0.contactR) * frac;
				const float cSpd = mf0.rootSpeedXY + (mf1.rootSpeedXY - mf0.rootSpeedXY) * frac;

				const LegFkSnapshot preL = ComputeLegFk(p, left);
				const LegFkSnapshot preR = ComputeLegFk(p, right);
				capY += speed * dt;
				const float capZ = capY * stairGrade;
				Transform aw{};
				aw.row0 = { 1, 0, 0 }; aw.row1 = { 0, 1, 0 }; aw.row2 = { 0, 0, 1 };
				aw.pos = { 0.0f, capY, capZ };

				TerrainInput terr{};
				auto sampleStairWithForefoot = [&](std::size_t idx, const LegFkSnapshot& pre, float contact) noexcept -> TerrainFootSample {
					TerrainFootSample ts{};
					ts.valid = true;
					float probeWorldY = capY + pre.footPos.y;
					float pinX = 0.0f, pinY = 0.0f;
					const bool isLocked = fl.TryGetLockedFootWorldXY(idx, pinX, pinY);
					if (isLocked && std::abs(pinY - probeWorldY) < 0.45f) {
						probeWorldY = pinY;
					}
					float gZ = stepZAt(probeWorldY);
					const float fwd = pre.footPos.y - pre.hipsPos.y;
					const float fwdW = OSF::Locomotion::Math::Smoothstep(-0.04f, 0.08f, fwd);
					if (!isLocked && sign > 0.0f && fwdW > 1e-3f) {
						const float swingW = 1.0f - OSF::Locomotion::Math::Smoothstep(0.05f, 0.50f, contact);
						const float lowSwingW = 1.0f - OSF::Locomotion::Math::Smoothstep(0.24f, 0.36f, pre.footPos.z);
						const float lookAheadM = 0.065f + 0.060f * (swingW * lowSwingW);
						const float toeGZ = stepZAt(probeWorldY + lookAheadM);
						const float rise = toeGZ - gZ;
						if (rise > 0.02f && rise <= 0.27f) {
							gZ += rise * fwdW;
						}
					}
					ts.groundLocalZ = std::max(gZ - capZ, -0.22f);
					ts.normalLocal = { 0.0f, 0.0f, 1.0f }; // flat horizontal stair tread
					return ts;
				};
				terr.left = sampleStairWithForefoot(0u, preL, cL);
				terr.right = sampleStairWithForefoot(1u, preR, cR);

				const auto dbg = fl.Apply(p, left, right, aw, { .contactL = cL, .contactR = cR, .actualSpeedMps = speed,
					.effectiveClipSpeedMps = cSpd, .deltaTime = dt, .cfg = &cfg, .terrain = &terr, .preFkL = &preL,
					.preFkR = &preR, .dyn = &dyn });
				if (s >= 20) {
					const LegFkSnapshot postL = ComputeLegFk(p, left);
					const LegFkSnapshot postR = ComputeLegFk(p, right);
					minHipsZ = std::min(minHipsZ, postL.hipsPos.z);
					maxHipsZ = std::max(maxHipsZ, postL.hipsPos.z);
					if (hasPrev) {
						worst1fFootDzCm = std::max(worst1fFootDzCm,
							std::max(std::abs(postL.footPos.z - prevLz), std::abs(postR.footPos.z - prevRz)) * 100.0f);
					}
					prevLz = postL.footPos.z;
					prevRz = postR.footPos.z;
					hasPrev = true;

					auto checkLeg = [&](const LegFkSnapshot& fk, const LegChainIndices& ch, float contact, float toeDeg) {
						const float stepAtAnkle = stepZAt(capY + fk.footPos.y) - capZ;
						const float anklePen = (stepAtAnkle + 0.095f) - fk.footPos.z;
						worstAnklePenCm = std::max(worstAnklePenCm, anklePen * 100.0f);
						const auto& jToe = p[static_cast<std::size_t>(ch.toe)];
						const Vec3 toeBall = fk.footPos + OSF::Locomotion::RigMath::QuatRotate(fk.footRot, { jToe.pos[0], jToe.pos[1], jToe.pos[2] });
						if (contact > 0.70f) {
							const float ballPen = stepAtAnkle - toeBall.z;
							worstPlantedBallPenCm = std::max(worstPlantedBallPenCm, ballPen * 100.0f);
							maxPlantedToeDeg = std::max(maxPlantedToeDeg, std::abs(toeDeg));
							if (fk.footPos.y - fk.hipsPos.y >= -0.05f) {
								maxHeelWalkBallAboveAnkleCm = std::max(maxHeelWalkBallAboveAnkleCm, (toeBall.z - fk.footPos.z) * 100.0f);
							}
						}
					};
					checkLeg(postL, left, cL, dbg.toeBendDegL);
					checkLeg(postR, right, cR, dbg.toeBendDegR);
				}
				clipT += dt;
			}
			const float hipsSpanCm = (maxHipsZ - minHipsZ) * 100.0f;
			std::printf("  DiscreteStairs %-16s: anklePen=%.1fcm plantBallPen=%.1fcm max1fFootDz=%.2fcm hips=[%.3f..%.3f](%.1fcm) maxPlantToe=%.1fd heelBallDelta=%+.1fcm\n",
				label, worstAnklePenCm, worstPlantedBallPenCm, worst1fFootDzCm, minHipsZ, maxHipsZ, hipsSpanCm, maxPlantedToeDeg, maxHeelWalkBallAboveAnkleCm);
			Check(worst1fFootDzCm < 8.5f,
				"Discrete stair climb has zero 15-26 cm single-frame foot teleports (< 8.5 cm/f)");
			if (uphillW > 0.5f && libIdx == 0) {
				Check(hipsSpanCm < 16.0f,
					"Uphill Walk_Slope_up eliminates 24.5 cm pelvis pogo-stick bounce (< 16 cm span)");
				Check(maxHeelWalkBallAboveAnkleCm < 0.0f,
					"Uphill Walk_Slope_up levels +30 deg ramp pitch on horizontal treads (no heel-walking with ball above ankle)");
			}
			if (downhillW > 0.5f) {
				Check(worstPlantedBallPenCm < 3.0f,
					"Downhill Walk_Slope_down levels -30 deg ramp pitch on horizontal treads (eliminates 7-11 cm ball/toe clipping)");
			}
		};
		runDiscreteStairClipCheck("Walk_Slope_up",   0, 1.69f, 1.0f, 1.0f, 0.0f);
		runDiscreteStairClipCheck("Run_Slope_up",    1, 3.83f, 1.0f, 1.0f, 0.0f);
		runDiscreteStairClipCheck("Walk_Slope_down", 5, 1.69f, 1.0f, 0.0f, 1.0f);
		runDiscreteStairClipCheck("Walk_Loop_F",     2, 1.69f, 0.0f, 0.0f, 0.0f);
		runDiscreteStairClipCheck("Run_Loop_F",      3, 3.83f, 0.0f, 0.0f, 0.0f);

		// Sloped-collision no-double-tilt regression (reproduces live capture 233145 f=638..658 where
		// Walk_Slope_up hit a +26 deg sloped collision normal and double-tilted toes skyward, ball > ankle):
		{
			auto checkSlopedNormal = [&](std::size_t libIdx, float slopeDeg, float upW, float dnW, const char* label) {
				const auto& sc = db.clips[static_cast<std::size_t>(clipIds[libIdx])];
				const float rad = slopeDeg * 0.0174532925f;
				const float grade = std::tan(rad);
				const Vec3 slopeN{ 0.0f, -std::sin(rad), std::cos(rad) };
				FootLockController fl;
				FootLockController::Config cfg{};
				cfg.minAnkleFloorZ = 0.095f;
				cfg.slopeClipWeight = 1.0f;
				cfg.uphillSlopeClipWeight = upW;
				cfg.downhillSlopeClipWeight = dnW;
				cfg.travelSlopeRad = rad;
				constexpr float dt = 1.0f / 60.0f;
				float capY = 0.0f, capZ = 0.0f, clipT = 0.0f;
				float maxBallAboveAnkleCm = -99.0f;
				float minBallAboveSlopeCm = 99.0f;
				for (int s = 0; s < 100; ++s) {
					const float dur = std::max(sc.DurationSec(), 1e-4f);
					const float tWrap = std::fmod(clipT, dur);
					std::vector<InertialPoseJoint> p;
					samplePose(libIdx, tWrap / dur, p);
					const float fEx = tWrap * sc.fps;
					const std::uint32_t f0 = std::min<std::uint32_t>(static_cast<std::uint32_t>(fEx), sc.frameCount - 1u);
					const auto& mf = db.frames[sc.startFrameIndex + f0];
					const LegFkSnapshot preL = ComputeLegFk(p, left);
					const LegFkSnapshot preR = ComputeLegFk(p, right);
					capY += 1.69f * dt;
					capZ += 1.69f * grade * dt;
					Transform aw{};
					aw.row0 = { 1, 0, 0 }; aw.row1 = { 0, 1, 0 }; aw.row2 = { 0, 0, 1 };
					aw.pos = { 0.0f, capY, capZ };
					auto sampleRamp = [&](std::size_t idx, const LegFkSnapshot& pre) noexcept -> TerrainFootSample {
						float localY = pre.footPos.y;
						float pinX = 0.0f, pinY = 0.0f;
						if (fl.TryGetLockedFootWorldXY(idx, pinX, pinY)) {
							const float pLocalY = pinY - capY;
							if (std::abs(pLocalY - localY) < 0.45f) localY = pLocalY;
						}
						return { true, std::clamp(localY * grade, -0.22f, 0.35f), slopeN };
					};
					TerrainInput terr{};
					terr.left  = sampleRamp(0u, preL);
					terr.right = sampleRamp(1u, preR);
					(void)fl.Apply(p, left, right, aw, { .contactL = mf.contactL, .contactR = mf.contactR,
						.actualSpeedMps = 1.69f, .effectiveClipSpeedMps = mf.rootSpeedXY, .deltaTime = dt, .cfg = &cfg,
						.terrain = &terr, .preFkL = &preL, .preFkR = &preR });
					if (s >= 20) {
						auto inspect = [&](const LegChainIndices& ch, float c, float gAnkle) {
							if (c < 0.70f) return;
							const LegFkSnapshot fk = ComputeLegFk(p, ch);
							const auto& jToe = p[static_cast<std::size_t>(ch.toe)];
							const Vec3 ball = fk.footPos + OSF::Locomotion::RigMath::QuatRotate(fk.footRot, { jToe.pos[0], jToe.pos[1], jToe.pos[2] });
							maxBallAboveAnkleCm = std::max(maxBallAboveAnkleCm, (ball.z - fk.footPos.z) * 100.0f);
							const Vec3 rel{ ball.x - fk.footPos.x, ball.y - fk.footPos.y, ball.z - gAnkle };
							minBallAboveSlopeCm = std::min(minBallAboveSlopeCm, Dot(rel, slopeN) * 100.0f);
						};
						inspect(left, mf.contactL, terr.left.groundLocalZ);
						inspect(right, mf.contactR, terr.right.groundLocalZ);
					}
					clipT += dt;
				}
				std::printf("  SlopedRamp %-20s: maxBallAboveAnkle=%+.1fcm minBallAboveSlope=%+.1fcm\n",
					label, maxBallAboveAnkleCm, minBallAboveSlopeCm);
				if (upW > 0.5f) {
					Check(maxBallAboveAnkleCm < 1.5f && minBallAboveSlopeCm > -2.0f,
						"Walk_Slope_up on +26 deg sloped collision eliminates +4 cm double-tilt while staying flush with slope");
				} else {
					Check(minBallAboveSlopeCm > -1.0f && maxBallAboveAnkleCm < -8.0f,
						"Walk_Slope_down on -28 deg sloped ramp conforms cleanly to slope without lifting toes");
				}
			};
			checkSlopedNormal(0, +26.0f, 1.0f, 0.0f, "Walk_Slope_up +26d");
			checkSlopedNormal(5, -28.0f, 0.0f, 1.0f, "Walk_Slope_down -28d");
		}
	}
	// Our strides under an upper body that Starfield animated for a smaller hip bounce.
	void TestHipBounceOnClips()
	{
		struct Stride
		{
			const char* clip;
			float       starfieldTravel;  // Metres from its lowest to its highest hip position.
		};
		static constexpr Stride kStrides[]{
			{ "M_Neutral_Walk_Loop_F", 0.062f },
			{ "M_Neutral_Run_Loop_F", 0.040f },
			{ "M_Neutral_Run_Loop_B", 0.040f },
			{ "M_Neutral_Sprint_Loop_F", 0.034f },
		};

		MotionDatabase db;
		std::string err;
		Check(db.LoadFromFile("assets/gasp_combat/combat.mmdb", err), "Load combat.mmdb for the hip bounce");
		std::vector<std::string> paths;
		std::vector<float> durations;
		for (const auto& stride : kStrides) {
			for (const auto& clip : db.clips) {
				if (clip.name != stride.clip) continue;
				paths.push_back(clip.glbRelPath);
				durations.push_back(clip.DurationSec());
				break;
			}
		}
		Check(paths.size() == std::size(kStrides), "Find the armed walk, run and sprint loops");
		if (paths.size() != std::size(kStrides)) return;
		ClipLibrary lib;
		Check(LoadClipLibrary(db.rootDir, paths, lib, err), "Load the armed loops");
		if (!lib.Valid()) return;

		std::unordered_map<std::string, int> byName;
		const auto names = lib.skeleton->joint_names();
		for (int i = 0; i < lib.NumJoints(); ++i) byName[ToLower(names[i])] = i;
		const LegChainIndices left{ byName["com"], byName["c_hips"], byName["l_thigh"], byName["l_calf"], byName["l_foot"], byName["l_toe"] };
		const LegChainIndices right{ byName["com"], byName["c_hips"], byName["r_thigh"], byName["r_calf"], byName["r_foot"], byName["r_toe"] };

		ozz::animation::SamplingJob::Context ctx(lib.NumJoints());
		std::vector<ozz::math::SoaTransform> soa(static_cast<std::size_t>(lib.skeleton->num_soa_joints()));
		std::vector<JointTrs> trs;
		std::vector<InertialPoseJoint> pose(static_cast<std::size_t>(lib.NumJoints()));
		const auto reach = [](const LegFkSnapshot& leg) {
			return Length(leg.footPos - leg.thighPos) / (leg.upperLen + leg.lowerLen);
		};

		for (std::size_t s = 0; s < std::size(kStrides); ++s) {
			for (const float dt : { 1.0f / 30.0f, 1.0f / 60.0f, 1.0f / 144.0f }) {
				HipBounce bounce;
				float low = 10.0f, high = -10.0f, newLow = 10.0f, newHigh = -10.0f;
				float footError = 0.0f, addedReach = 0.0f, largestStep = 0.0f, offset = 0.0f;
				for (float t = 0.0f; t < 6.0f; t += dt) {
					ozz::animation::SamplingJob job;
					job.animation = lib.animations[s].get();
					job.context = &ctx;
					job.ratio = std::fmod(t, durations[s]) / durations[s];
					job.output = ozz::make_span(soa);
					(void)job.Run();
					UnpackSoaToTrs(soa, lib.NumJoints(), trs);
					for (std::size_t j = 0; j < pose.size(); ++j) {
						for (int k = 0; k < 3; ++k) pose[j].pos[k] = trs[j].pos[k];
						for (int k = 0; k < 4; ++k) pose[j].rot[k] = trs[j].rot[k];
					}
					const LegFkSnapshot before[]{ ComputeLegFk(pose, left), ComputeLegFk(pose, right) };
					const float hipZ = pose[static_cast<std::size_t>(left.com)].pos[2];
					// Starfield steps at its own rate and stands at its own height.
					const float starfieldZ = 0.96f + 0.5f * kStrides[s].starfieldTravel * std::sin(6.2831853f * 2.6f * t);
					const float previous = offset;
					offset = bounce.Update(hipZ, starfieldZ, true, dt);
					MoveHipsOverFeet(pose, left, right, offset);
					const LegFkSnapshot after[]{ ComputeLegFk(pose, left), ComputeLegFk(pose, right) };
					Check(offset <= 0.0f, "The hips are only ever lowered");
					for (int leg = 0; leg < 2; ++leg) {
						footError = std::max(footError, Length(after[leg].footPos - before[leg].footPos));
						addedReach = std::max(addedReach, reach(after[leg]) - std::max(reach(before[leg]), 0.999f));
					}
					largestStep = std::max(largestStep, std::abs(offset - previous) / dt);
					if (t < 3.0f) continue;
					const float newZ = pose[static_cast<std::size_t>(left.com)].pos[2];
					low = std::min(low, hipZ);
					high = std::max(high, hipZ);
					newLow = std::min(newLow, newZ);
					newHigh = std::max(newHigh, newZ);
				}
				std::printf("  %s at %.0f fps: hips travel %.1f -> %.1f cm (Starfield %.1f), lowest %+.1f cm, foot error %.2f mm, fastest %.2f m/s\n",
					kStrides[s].clip, 1.0f / dt, (high - low) * 100.0f, (newHigh - newLow) * 100.0f,
					kStrides[s].starfieldTravel * 100.0f, (newLow - low) * 100.0f, footError * 1000.0f, largestStep);
				const float extra = high - low - kStrides[s].starfieldTravel;
				const float remaining = newHigh - newLow - kStrides[s].starfieldTravel;
				Check(remaining < 0.5f * extra, "At least half of the extra bounce is gone");
				Check(remaining > -0.01f, "The hips never bounce much less than Starfield's");
				Check(low - newLow < 0.012f, "The low point of the stride stays where it was");
				Check(footError < 0.002f && addedReach < 0.0005f, "The boots stay put and the legs never stretch further");
			}
		}
	}

	void TestHipBounceTracking()
	{
		constexpr float dt = 1.0f / 60.0f;
		const auto wave = [](float t, float height, float travel) {
			return height + 0.5f * travel * std::sin(6.2831853f * 2.8f * t);
		};

		HipBounce bounce;
		float t = 0.0f;
		for (; t < 2.0f; t += dt) {
			Check(std::abs(bounce.Update(wave(t, 1.0f, 0.006f), 0.95f, true, dt)) < 0.002f, "Breathing is left alone");
		}
		bounce.Reset();
		for (; t < 4.0f; t += dt) {
			Check(std::abs(bounce.Update(wave(t, 1.0f, 0.04f), wave(t, 0.95f, 0.10f), true, dt)) < 1e-6f,
				"A larger Starfield bounce is never copied");
		}
		bounce.Reset();
		for (; t < 6.0f; t += dt) {
			Check(bounce.Update(wave(t, 1.0f, 0.10f), 0.95f, false, dt) == 0.0f, "Our own upper body keeps the full bounce");
		}

		// The tracker runs while it is off, so turning it on only has to fade in.
		float previous = 0.0f, fastest = 0.0f, deepest = 0.0f;
		for (const bool wanted : { true, false }) {
			for (const float end = t + 1.0f; t < end; t += dt) {
				const float offset = bounce.Update(wave(t, 1.0f, 0.10f), 0.95f, wanted, dt);
				fastest = std::max(fastest, std::abs(offset - previous) / dt);
				deepest = std::min(deepest, offset);
				previous = offset;
			}
		}
		Check(deepest < -0.03f && fastest < 1.0f, "Drawing and holstering ease the hips");
		Check(std::abs(previous) < 0.001f, "The hips return to their own height");

		Check(bounce.Update(std::nanf(""), 0.95f, true, dt) == 0.0f, "A bad hip height moves nothing");
		Check(bounce.Update(1.0f, 0.95f, true, dt) == 0.0f, "Tracking starts over after a bad hip height");
	}
}

int main()
{
	TestAimHemisphereOnReload();
	TestJointRotation();
	TestLegPairFk();
	TestHipBounceOnClips();
	TestHipBounceTracking();
	TestCrouchLift();
	TestClipHandoffs();
	TestHandbackFootIK();
	TestReleasedFootLetsGoGradually();
	TestTwoBoneExactReachAndFootLock();
	TestPelvisDynamicsAndToeArticulation();
	TestExternalLookTargetAndCascadedAimOffset();
	TestRunStartTrailingFootSoftTether();
	TestUnevenTerrainReboundAndSprintPelvisDynamicsFluidity();
	TestCrouchAndMildSlopeToeRegressions();
	TestLiveCaptureSnapRegressions();
	TestUphillStairUprightPelvis();
	if (g_failures == 0) {
		std::printf("osf-locomotion-footlock-test: PASS\n");
	}
	return g_failures;
}
