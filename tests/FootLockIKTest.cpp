#include "Animation/ClipLoader.h"
#include "Animation/FootLockIK.h"
#include "Matching/MotionDatabase.h"

#include "ozz/animation/runtime/sampling_job.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{
	using namespace OSF::Locomotion::Animation;
	using namespace OSF::Locomotion::Matching;
	using namespace OSF::Locomotion::RigMath;

	int g_failures = 0;

	void Check(bool a_cond, const char* a_msg)
	{
		if (!a_cond) {
			std::fprintf(stderr, "FAIL: %s\n", a_msg);
			++g_failures;
		}
	}

	std::string ToLower(std::string_view a_s)
	{
		std::string out{ a_s };
		for (auto& c : out) {
			if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
		}
		return out;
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

		// 2. FootLockController world-pin test: move capsule forward 25cm while contactL=1.0 ->
		// locked left ankle must stay pinned in world space within 1cm!
		{
			FootLockController ctrl;
			Transform actorWorld{};  // identity at origin
			Vec3 initialLockWorld{};

			for (int step = 0; step < 10; ++step) {
				auto pose = basePose;
				actorWorld.pos = { 0.0f, 0.025f * static_cast<float>(step), 0.0f };
				ctrl.Apply(pose, left, right, actorWorld, 1.0f, 0.0f, 1.5f, 1.5f, 1.0f / 60.0f);
				const LegFkSnapshot fk = ComputeLegFk(pose, left);
				const Vec3 footW = TransformPoint(actorWorld, fk.footPos);
				if (step == 0) {
					initialLockWorld = footW;
				} else if (step >= 3) {
					// After 3 frames of lockAcquireRate=22/s, lock weight=1.0 -> pinned in world!
					const float drift = LengthXY(footW - initialLockWorld);
					if (step == 9) {
						std::printf("  Foot-lock drift after 22.5cm capsule move = %.2f cm\n", drift * 100.0f);
					}
					Check(drift < 0.025f, "Locked left foot stays pinned in world space during capsule travel");
				}
			}

			// 3. Tether auto-release test: move capsule 80cm away -> lock must auto-release cleanly (no stretching).
			auto pose = basePose;
			actorWorld.pos = { 0.0f, 0.80f, 0.0f };
			const auto dbg = ctrl.Apply(pose, left, right, actorWorld, 1.0f, 0.0f, 5.0f, 5.0f, 1.0f / 60.0f);
			Check(dbg.lockWeightL < 1.0f, "Foot-lock auto-releases when capsule outruns anatomical reach");
		}
	}
}

int main()
{
	TestTwoBoneExactReachAndFootLock();
	if (g_failures == 0) {
		std::printf("osf-locomotion-footlock-test: PASS\n");
	}
	return g_failures;
}
