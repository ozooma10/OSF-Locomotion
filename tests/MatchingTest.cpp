#include "Animation/ClipLoader.h"
#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Telemetry/RigMath.h"

#include "ozz/animation/runtime/sampling_job.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numbers>
#include <string>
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

	bool Near(float a, float b, float eps = 1e-3f)
	{
		return std::abs(a - b) <= eps;
	}

	bool Contains(const std::string& a_haystack, const char* a_needle)
	{
		return a_haystack.find(a_needle) != std::string::npos;
	}

	void TestQuatMatrixRoundTrip()
	{
		// +90 deg CCW around +Z: (1,0,0) -> (0,1,0), (0,1,0) -> (-1,0,0).
		const float s = std::sin(std::numbers::pi_v<float> * 0.25f);
		const float c = std::cos(std::numbers::pi_v<float> * 0.25f);
		const float q[4]{ 0.0f, 0.0f, s, c };
		float slot[16]{};
		slot[15] = 1.0f;
		QuatToMatrix3x3(q, slot);

		const auto t = ReadNiTransform(slot);
		Check(t.has_value(), "QuatToMatrix3x3 produces valid Transform");
		if (t) {
			const Vec3 rx = RotateRowVec(*t, { 1.0f, 0.0f, 0.0f });
			const Vec3 ry = RotateRowVec(*t, { 0.0f, 1.0f, 0.0f });
			Check(Near(rx.x, 0.0f) && Near(rx.y, 1.0f) && Near(rx.z, 0.0f),
				"QuatToMatrix3x3 +90 deg CCW rotates +X to +Y");
			Check(Near(ry.x, -1.0f) && Near(ry.y, 0.0f) && Near(ry.z, 0.0f),
				"QuatToMatrix3x3 +90 deg CCW rotates +Y to -X");
		}

		// Arbitrary normalized quaternion round-trip through scaled matrix.
		float q2[4]{ 0.25f, -0.5f, 0.6f, 0.572276f };
		detail::QuatNormalize(q2);
		float slot2[16]{};
		QuatToMatrix3x3(q2, slot2);
		for (int i = 0; i < 12; ++i) slot2[i] *= 1.3f;  // non-unit basis scale
		slot2[15] = 1.3f;
		float qBack[4]{};
		MatrixToUnitQuat(slot2, qBack);
		const float dot = std::abs(q2[0] * qBack[0] + q2[1] * qBack[1] + q2[2] * qBack[2] + q2[3] * qBack[3]);
		Check(dot > 0.9999f, "MatrixToUnitQuat round-trips arbitrary quaternion even with basis scale");
	}

	void TestInertializerContinuityAndDecay()
	{
		Inertializer iner;
		iner.Resize(2);

		std::vector<InertialPoseJoint> poseA(2);
		poseA[0].pos[2] = 1.0f;
		poseA[0].rot[3] = 1.0f;
		poseA[1].rot[0] = 0.0f; poseA[1].rot[1] = 0.0f; poseA[1].rot[2] = 0.0f; poseA[1].rot[3] = 1.0f;

		std::vector<InertialPoseJoint> poseB(2);
		poseB[0].pos[2] = 1.4f;
		const float s = std::sin(0.6f);
		const float c = std::cos(0.6f);
		poseB[1].rot[2] = s;
		poseB[1].rot[3] = c;

		// Feed fast prior motion before switching so we prove TriggerTransition never injects overshoot.
		std::vector<InertialPoseJoint> out;
		iner.SeedDisplayed(poseA);
		poseA[0].pos[2] = 1.15f;
		iner.Update(poseA, 1.0f / 60.0f, out);  // builds high +9 m/s prior velocity!
		const float startZ = out[0].pos[2];

		iner.TriggerTransition(poseB, 0.08f);
		Check(iner.IsActive(), "Inertializer activates on TriggerTransition");

		// At dt=0, displayed pose must match outgoing pose exactly (zero pop).
		iner.Update(poseB, 0.0f, out);
		Check(Near(out[0].pos[2], startZ, 1e-4f), "Inertializer preserves exact position at dt=0");
		Check(Near(std::abs(out[1].rot[3]), 1.0f, 1e-4f), "Inertializer preserves exact rotation at dt=0");

		// Step 60 frames (1.0s >> 0.08s halfLife) -> must converge monotonically with ZERO overshoot.
		float prevZ = startZ;
		for (int i = 0; i < 60; ++i) {
			iner.Update(poseB, 1.0f / 60.0f, out);
			Check(std::isfinite(out[0].pos[2]) && std::isfinite(out[1].rot[3]),
				"Inertializer outputs remain finite");
			Check(out[0].pos[2] >= prevZ - 1e-4f && out[0].pos[2] <= 1.4f + 1e-4f,
				"Inertializer decays monotonically without overshoot");
			prevZ = out[0].pos[2];
		}
		Check(Near(out[0].pos[2], 1.4f, 1e-3f), "Inertializer position converges to target");
		const float dot = std::abs(out[1].rot[2] * poseB[1].rot[2] + out[1].rot[3] * poseB[1].rot[3]);
		Check(dot > 0.9999f, "Inertializer rotation converges to target");
		Check(!iner.IsActive(), "Inertializer deactivates once residual decays");
	}

	void TestDatabaseClipLoadAndMatching()
	{
		const std::filesystem::path mmdbPath = "assets/gasp_holstered/holstered.mmdb";
		MotionDatabase db;
		std::string err;
		const bool loadedDb = db.LoadFromFile(mmdbPath, err);
		if (!loadedDb) {
			std::fprintf(stderr, "DB load error: %s\n", err.c_str());
		}
		Check(loadedDb, "MotionDatabase loads assets/gasp_holstered/holstered.mmdb");
		Check(db.clips.size() == 34, "MotionDatabase contains 34 holstered GASP clips");
		Check(db.frames.size() > 3000, "MotionDatabase contains >3000 indexed frames");
		if (!loadedDb) return;

		std::vector<std::string> relPaths;
		relPaths.reserve(db.clips.size());
		for (const auto& c : db.clips) relPaths.push_back(c.glbRelPath);

		ClipLibrary lib;
		const bool loadedClips = LoadClipLibrary(db.rootDir, relPaths, lib, err);
		if (!loadedClips) {
			std::fprintf(stderr, "ClipLibrary load error: %s\n", err.c_str());
		}
		Check(loadedClips, "LoadClipLibrary loads all 28 GLBs into ozz");
		Check(lib.NumJoints() == 97, "Shared ozz skeleton has 97 Starfield joints");
		Check(lib.animations.size() == db.clips.size(), "Animation count matches clip count");

		// Sample clip 0 at mid-duration and verify finite TRS output.
		if (loadedClips) {
			ozz::animation::SamplingJob::Context ctx(lib.NumJoints());
			std::vector<ozz::math::SoaTransform> soa(static_cast<std::size_t>(lib.skeleton->num_soa_joints()));
			ozz::animation::SamplingJob job;
			job.animation = lib.animations[0].get();
			job.context = &ctx;
			job.ratio = 0.5f;
			job.output = ozz::make_span(soa);
			Check(job.Run(), "ozz SamplingJob succeeds on clip 0");
			std::vector<JointTrs> trs;
			UnpackSoaToTrs(soa, lib.NumJoints(), trs);
			Check(trs.size() == 97, "UnpackSoaToTrs returns 97 joints");
			bool allFinite = true;
			for (const auto& j : trs) {
				for (float v : j.pos) if (!std::isfinite(v)) allFinite = false;
				for (float v : j.rot) if (!std::isfinite(v)) allFinite = false;
			}
			Check(allFinite, "Sampled TRS values are all finite");
		}

		// 1. Standing idle query -> must select Idle clip.
		{
			TrajectoryPredictor tp;
			QueryFeatures q{};
			q.lFootLocal[0] = -0.12f; q.lFootLocal[1] = 0.0f; q.lFootLocal[2] = 0.115f;
			q.rFootLocal[0] =  0.12f; q.rFootLocal[1] = 0.0f; q.rFootLocal[2] = 0.115f;
			for (int i = 0; i < 30; ++i) {
				tp.UpdateAndPredict(i / 60.0, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, false, q);
			}
			const auto res = MotionMatcher::Search(db, q, -1, 0, true);
			const auto& name = db.clips[res.clipIndex].name;
			std::printf("  Idle query -> %s (frame %u, cost %.3f)\n", name.c_str(), res.localFrame, res.cost);
			Check(Contains(name, "Idle") || Contains(name, "Stand"), "Idle query selects Idle/Stand clip");
		}

		// 2. Steady 5.0 m/s forward jog -> must select Run_Loop clip.
		{
			TrajectoryPredictor tp;
			QueryFeatures q{};
			q.lFootLocal[0] = -0.10f; q.lFootLocal[1] =  0.25f; q.lFootLocal[2] = 0.15f;
			q.rFootLocal[0] =  0.10f; q.rFootLocal[1] = -0.25f; q.rFootLocal[2] = 0.15f;
			for (int i = 0; i < 30; ++i) {
				const double t = i / 60.0;
				tp.UpdateAndPredict(t, 0.0f, static_cast<float>(5.0 * t), 0.0f, 0.0f, 0.0f, 1.0f, false, false, q);
			}
			const auto res = MotionMatcher::Search(db, q, -1, 0, true);
			const auto& name = db.clips[res.clipIndex].name;
			std::printf("  5 m/s jog query -> %s (frame %u, cost %.3f)\n", name.c_str(), res.localFrame, res.cost);
			Check(Contains(name, "Run_Loop"), "Steady 5 m/s jog query selects Run_Loop clip");

			// 2b. Verify zero same-clip ping-pong across 2 seconds of steady 5.2 m/s jog!
			std::int32_t curClip = res.clipIndex;
			float curTime = static_cast<float>(res.localFrame) / db.clips[curClip].fps;
			int switches = 0;
			for (int step = 0; step < 120; ++step) {
				const double t = (30 + step) / 60.0;
				const auto& clip = db.clips[curClip];
				curTime = std::fmod(curTime + (1.0f / 60.0f), clip.DurationSec());
				const int cf = std::clamp<int>(static_cast<int>(std::lround(curTime * clip.fps)), 0, static_cast<int>(clip.frameCount) - 1);
				const auto& mf = db.frames[clip.startFrameIndex + cf];
				std::memcpy(q.lFootLocal, mf.lFootLocal, sizeof(q.lFootLocal));
				std::memcpy(q.rFootLocal, mf.rFootLocal, sizeof(q.rFootLocal));
				std::memcpy(q.lFootVel, mf.lFootVel, sizeof(q.lFootVel));
				std::memcpy(q.rFootVel, mf.rFootVel, sizeof(q.rFootVel));
				std::memcpy(q.hipsVel, mf.hipsVel, sizeof(q.hipsVel));
				tp.UpdateAndPredict(t, 0.0f, static_cast<float>(5.2 * t), 0.0f, 0.0f, 0.0f, 1.0f, false, false, q);
				if (step % 5 == 0) {
					const auto m = MotionMatcher::Search(db, q, curClip, cf, false);
					if (m.switched) {
						++switches;
						curClip = m.clipIndex;
						curTime = static_cast<float>(m.localFrame) / db.clips[curClip].fps;
					}
				}
			}
			std::printf("  2s steady jog switches=%d (expected 0)\n", switches);
			Check(switches == 0, "Steady 2s jog incurs zero thrash/ping-pong switches");
		}

		// 3. Stop release from 5.0 m/s forward jog -> must select a Run_Stop clip.
		{
			TrajectoryPredictor tp;
			QueryFeatures q{};
			q.lFootLocal[0] = -0.10f; q.lFootLocal[1] =  0.20f; q.lFootLocal[2] = 0.12f;
			q.rFootLocal[0] =  0.10f; q.rFootLocal[1] = -0.20f; q.rFootLocal[2] = 0.14f;
			for (int i = 0; i < 30; ++i) {
				const double t = i / 60.0;
				tp.UpdateAndPredict(t, 0.0f, static_cast<float>(5.0 * t), 0.0f, 0.0f, 0.0f, 1.0f, false, false, q);
			}
			// Release W on frame 30
			const double t = 30.0 / 60.0;
			tp.UpdateAndPredict(t, 0.0f, static_cast<float>(5.0 * t), 0.0f, 0.0f, 0.0f, 0.0f, false, false, q);
			const auto res = MotionMatcher::Search(db, q, -1, 0, true);
			const auto& name = db.clips[res.clipIndex].name;
			std::printf("  Jog stop query -> %s (frame %u, cost %.3f)\n", name.c_str(), res.localFrame, res.cost);
			Check(Contains(name, "Stop"), "Stop release from 5 m/s jog selects a Stop clip");
		}

		// 4. 180-degree reversal from 5.0 m/s forward jog (hold S) -> must select a 180-deg Run_Turn clip.
		{
			TrajectoryPredictor tp;
			QueryFeatures q{};
			q.lFootLocal[0] = -0.10f; q.lFootLocal[1] =  0.20f; q.lFootLocal[2] = 0.12f;
			q.rFootLocal[0] =  0.10f; q.rFootLocal[1] = -0.20f; q.rFootLocal[2] = 0.14f;
			for (int i = 0; i < 30; ++i) {
				const double t = i / 60.0;
				tp.UpdateAndPredict(t, 0.0f, static_cast<float>(5.0 * t), 0.0f, 0.0f, 0.0f, 1.0f, false, false, q);
			}
			// Reverse input (S held) on frame 30
			const double t = 30.0 / 60.0;
			tp.UpdateAndPredict(t, 0.0f, static_cast<float>(5.0 * t), 0.0f, 0.0f, 0.0f, -1.0f, false, false, q);
			const auto res = MotionMatcher::Search(db, q, -1, 0, true);
			const auto& name = db.clips[res.clipIndex].name;
			std::printf("  180-deg reverse query -> %s (frame %u, cost %.3f)\n", name.c_str(), res.localFrame, res.cost);
			Check(Contains(name, "180"), "180-deg reversal from 5 m/s jog selects a 180-deg Run_Turn clip");
		}
	}
}

int main()
{
	TestQuatMatrixRoundTrip();
	TestInertializerContinuityAndDecay();
	TestDatabaseClipLoadAndMatching();
	if (g_failures == 0) {
		std::printf("osf-locomotion-matching-test: PASS\n");
	}
	return g_failures;
}
