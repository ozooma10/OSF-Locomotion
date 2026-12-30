#include "Animation/AirborneController.h"
#include "Animation/AnimPacks.h"
#include "Animation/ArmClearance.h"
#include "Animation/BlendStack.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/ClipLoader.h"
#include "Animation/ClipSelection.h"
#include "Animation/GroundContact.h"
#include "Animation/LocomotionPack.h"
#include "Animation/FootLockIK.h"
#include "Animation/PoseWarping.h"
#include "Animation/StopFootLock.h"
#include "Config/LocomotionConfig.h"
#include "Matching/IdleBreakScheduler.h"
#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Matching/TurnPhaseMatcher.h"
#include "Movement/DirectionalMath.h"
#include "Movement/SmoothMover.h"
#include "Telemetry/BoneTrace.h"
#include "Telemetry/RigMath.h"
#include "tools/preview/OfflineBody.h"

#include "ozz/animation/runtime/blending_job.h"
#include "ozz/animation/runtime/sampling_job.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <numeric>
#include <span>
#include <sstream>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace
{
	using namespace OSF::Locomotion::Animation;
	using namespace OSF::Locomotion::Matching;
	using namespace OSF::Locomotion::Offline;
	using namespace OSF::Locomotion::RigMath;

	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL: %s\n", msg);
			++g_failures;
		}
	}

	bool Near(float a, float b, float eps = 1e-3f)
	{
		return std::abs(a - b) <= eps;
	}

	bool Contains(const std::string& haystack, const char* needle)
	{
		return haystack.find(needle) != std::string::npos;
	}

	void TestClipTableBounds()
	{
		MmdbClipDisk clip{};
		Check(!clip.ValidFor(1), "No zero-length clips");
		clip.frameCount = 65536;
		clip.startFrameIndex = 4;
		Check(clip.ValidFor(65540), "Final local frame 65535 is representable");
		Check(!clip.ValidFor(65539), "Clip cannot extend past the frame table");
		++clip.frameCount;
		Check(!clip.ValidFor(65541), "Local frames cannot exceed uint16_t");
		clip.startFrameIndex = UINT32_MAX;
		clip.frameCount = 2;
		Check(!clip.ValidFor(100), "A wrapped end offset cannot pass validation");
		clip.startFrameIndex = 0;
		for (float fps : { 0.0f, -1.0f, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN() }) {
			clip.fps = fps;
			Check(!clip.ValidFor(2), "FPS must be finite and positive");
		}
	}

	void TestQuatMatrixRoundTrip()
	{
		for (int i = 0; i < 1024; ++i) {
			const float a = i * 0.03125f;
			float q[]{ std::sin(a), std::cos(3 * a), std::sin(5 * a), std::cos(7 * a) };
			OSF::Locomotion::Math::QuatNormalize(q);
			const auto [x, y, z, w] = q;
			const float expected[]{
				1 - 2 * (y*y + z*z), 2 * (x*y + w*z), 2 * (x*z - w*y), 0,
				2 * (x*y - w*z), 1 - 2 * (x*x + z*z), 2 * (y*z + w*x), 0,
				2 * (x*z + w*y), 2 * (y*z - w*x), 1 - 2 * (x*x + y*y), 0,
			};
			float rows[16]{};
			rows[3] = rows[7] = rows[11] = -1;
			rows[12] = 1;
			rows[13] = 2;
			rows[14] = 3;
			rows[15] = 1.25f;
			QuatToMatrix3x3(q, rows);
			Check(std::equal(expected, expected + 12, rows) &&
				rows[12] == 1 && rows[13] == 2 && rows[14] == 3 && rows[15] == 1.25f,
				"Rotation rows match scalar evaluation, clear padding and preserve translation and scale");
		}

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
		OSF::Locomotion::Math::QuatNormalize(q2);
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
		// A partial mask may end mid-range after a rig change. Missing bones
		// and holes must keep their old values.
		PoseHistoryJoints mask;
		const std::uint16_t sparse[]{ 0, 1, 3, 4, 5, 6, 9 };
		mask.Bind(sparse);
		InertialPoseJoint source[5]{};
		InertialPoseJoint saved[5]{};
		for (auto& joint : source) joint.pos[0] = 1.f;
		mask.Copy(source, saved, 5);
		Check(saved[0].pos[0] == 1.f && saved[1].pos[0] == 1.f && saved[2].pos[0] == 0.f &&
			saved[3].pos[0] == 1.f && saved[4].pos[0] == 1.f, "Partial history respects gaps and rig bounds");
		const std::uint16_t other[]{ 2 };
		mask.Bind(other);
		source[0].pos[0] = 2.f;
		mask.Copy(source, saved, 5);
		Check(mask.Count() == 1 && saved[0].pos[0] == 1.f && saved[2].pos[0] == 1.f,
			"Rebinding replaces the previous joint ranges");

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

		// Verify RecordFinalDisplayedPose preserves exact post-warped pose on release (zero 1-frame snap!).
		std::vector<InertialPoseJoint> warpedPose = poseB;
		warpedPose[0].pos[2] = 0.92f;
		warpedPose[1].rot[2] = std::sin(0.9f);
		warpedPose[1].rot[3] = std::cos(0.9f);
		iner.RecordFinalDisplayedPose(warpedPose, 1.0f / 60.0f);
		iner.TriggerTransition(poseA, 0.14f);
		iner.Update(poseA, 0.0f, out);
		Check(Near(out[0].pos[2], 0.92f, 1e-4f), "Release after RecordFinalDisplayedPose preserves exact post-warp COM pos at dt=0");
		const float relDot = std::abs(out[1].rot[2] * warpedPose[1].rot[2] + out[1].rot[3] * warpedPose[1].rot[3]);
		Check(relDot > 0.9999f, "Release after RecordFinalDisplayedPose preserves exact post-warp rotation at dt=0");

		// Regression test (Phase A): steady post-warped pose with Update(..., recordHistory=false)
		// followed by RecordFinalDisplayedPose must measure ZERO frame-to-frame velocity (not warpDelta/dt!),
		// so releasing to the same pose exhibits zero velocity-extrapolation lunge!
		Inertializer inerWarp;
		inerWarp.Resize(2);
		std::vector<InertialPoseJoint> preWarp = poseA;
		std::vector<InertialPoseJoint> postWarp = poseA;
		postWarp[0].pos[2] = 1.25f;  // +0.35m constant warp offset (e.g. OffsetRootBone + FootLockIK)
		postWarp[1].rot[2] = std::sin(0.6f);
		postWarp[1].rot[3] = std::cos(0.6f);
		const std::uint16_t drivenIdx[2]{ 0, 1 };
		PoseHistoryJoints driven;
		driven.Bind(drivenIdx);
		for (int f = 0; f < 4; ++f) {
			inerWarp.Update(preWarp, 1.0f / 60.0f, out, /*recordHistory=*/false);
			inerWarp.RecordFinalDisplayedPose(postWarp, 1.0f / 60.0f, &driven);
		}
		inerWarp.TriggerTransition(postWarp, 0.14f);
		inerWarp.Update(postWarp, 1.0f / 60.0f, out);
		Check(Near(out[0].pos[2], 1.25f, 1e-4f),
			"Steady post-warped pose records zero bogus warpDelta/dt linear velocity on release");
		const float steadyDot = std::abs(out[1].rot[2] * postWarp[1].rot[2] + out[1].rot[3] * postWarp[1].rot[3]);
		Check(steadyDot > 0.99999f,
			"Steady post-warped pose records zero bogus warpDelta/dt angular velocity on release");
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
		Check(db.clips.size() == 252, "Holstered bank includes directional jumps, sprint steering and foot changes");
		Check(db.frames.size() > 14000, "MotionDatabase contains >14000 indexed frames");
		if (!loadedDb) return;

		// Verify .mmdb v1 baked UE 5.8 per-frame enable_warping & disable_additiveleans curves:
		{
			bool sawRunLoop = false, sawRefaceStart = false, sawRunTurn90 = false;
			for (const auto& c : db.clips) {
				if (c.name == "M_Relaxed_Run_Loop_F") {
					sawRunLoop = true;
					Check(db.frames[c.startFrameIndex].enableWarping > 0.95f &&
					      db.frames[c.startFrameIndex].disableAdditiveLeans < 0.05f,
						"mmdb v1 Run_Loop_F enables warping and keeps additive leans enabled");
				} else if (c.name == "M_Relaxed_Run_Reface_Start_090_L_Lfoot") {
					sawRefaceStart = true;
					Check(db.frames[c.startFrameIndex + 3u].enableWarping < 0.05f &&
					      db.frames[c.startFrameIndex + 25u].enableWarping > 0.95f,
						"mmdb v1 Run_Reface_Start_090 masks warping during curved launch (f=3) and enables after (f=25)");
				} else if (c.name == "M_Relaxed_Run_Turn_L_090_Lfoot") {
					sawRunTurn90 = true;
					Check(db.frames[c.startFrameIndex + 10u].enableWarping < 0.05f &&
					      db.frames[c.startFrameIndex + c.frameCount - 5u].enableWarping > 0.95f,
						"mmdb v1 Run_Turn_L_090 masks warping during authored turn and enables on straight exit");
					Check(db.frames[c.startFrameIndex + 10u].disableAdditiveLeans > 0.95f &&
					      db.frames[c.startFrameIndex + c.frameCount - 5u].disableAdditiveLeans < 0.05f,
						"mmdb v1 Run_Turn_L_090 disables additive leans during authored turn and restores on exit");
				}
			}
			Check(sawRunLoop && sawRefaceStart && sawRunTurn90, "Verified mmdb v1 curves on Run_Loop, Reface_Start_090, and Run_Turn_090");
		}

		std::vector<std::string> relPaths;
		relPaths.reserve(db.clips.size());
		for (const auto& c : db.clips) relPaths.push_back(c.glbRelPath);

		ClipLibrary lib;
		const bool loadedClips = LoadClipLibrary(db.rootDir, relPaths, lib, err);
		if (!loadedClips) {
			std::fprintf(stderr, "ClipLibrary load error: %s\n", err.c_str());
		}
		Check(loadedClips, "LoadClipLibrary loads all GLBs into ozz");
		Check(lib.NumJoints() >= 71 && lib.NumJoints() <= 76,
			"Pruned ozz skeleton keeps all 71 driven bones + required ancestors (drops undriven leaf joints)");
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
			Check(trs.size() == static_cast<std::size_t>(lib.NumJoints()), "UnpackSoaToTrs returns exact pruned joint count");
			bool allFinite = true;
			for (const auto& j : trs) {
				for (float v : j.pos) if (!std::isfinite(v)) allFinite = false;
				for (float v : j.rot) if (!std::isfinite(v)) allFinite = false;
			}
			Check(allFinite, "Sampled TRS values are all finite");
			for (int count = 0; count <= lib.NumJoints(); ++count) {
				UnpackSoaToAoS(soa, count, trs);
				Check(trs.size() == static_cast<std::size_t>(count), "Unpack omits padded SoA lanes");
				for (int i = 0; i < count; ++i) {
					JointTrs single;
					ReadSoaJoint(soa, i, single);
					const auto& joint = trs[static_cast<std::size_t>(i)];
					Check(std::equal(joint.pos, joint.pos + 3, single.pos) && std::equal(joint.rot, joint.rot + 4, single.rot),
						"Block unpack agrees with direct joint reads for every lane");
				}
			}
		}

		// Verify default mocap speeds play at ~1.00x cadence & ~1.00x stride,
		// and faster/slower speed overrides (e.g. vanilla/Amp) still stay within IK stride limits.
		{
			const OSF::Locomotion::Movement::SmoothMover::Config mover{};
			const FootLockController::Config ik{};
			const auto verify = [&](const char* name, float mocapSpeed, float vanillaSpeed, const auto& range,
				float QueryFeatures::* profileSpeed) {
				const auto clip = std::find_if(db.clips.begin(), db.clips.end(),
					[&](const auto& c) { return c.name == name; });
				Check(clip != db.clips.end(), "Missing forward travel loop");
				if (clip == db.clips.end()) return;
				const float root = db.frames[clip->startFrameIndex].rootSpeedXY;
				QueryFeatures q{};
				q.isMoving = true;
				const auto limits = MotionMatcher::GetGroundedLimits(*clip, q, false);
				const float rate = MotionMatcher::ComputeGroundedPlayRate(mocapSpeed, root, 1.0f,
					false, false, true, true, 1.0f, false, false, false, false, limits);
				const float stride = mocapSpeed / (rate * root);
				std::printf("  %s at %.2f m/s: cadence %.3fx stride %.3fx\n", name, mocapSpeed, rate, stride);
				Check(stride >= ik.minStrideScale && stride <= limits.maxStrideScale,
					"Full travel speed is achievable within the IK stride limits");
				Check(std::abs(rate - 1.0f) < 0.02f && std::abs(stride - 1.0f) < 0.02f,
					"Default mocap travel speed matches authored clip cadence and stride (~1.00x)");
				// Sweep every Custom step on each frame of the loaded forward loop.
				// Each target has its own cadence budget and the same stride limits.
				const auto low = std::lround(100 * range.min);
				const auto high = std::lround(100 * range.max);
				float minStride = limits.maxStrideScale, maxStride = ik.minStrideScale;
				bool covered = clip->frameCount > 0;
				for (std::uint32_t i = 0; i < clip->frameCount; ++i) {
					const float speed = db.frames[clip->startFrameIndex + i].rootSpeedXY;
					float prevRate = 0.0f, prevStride = 0.0f;
					for (auto tick = low; tick <= high; ++tick) {
						const float target = tick / 100.0f;
						auto custom = q;
						custom.*profileSpeed = target;
						const auto customLimits = MotionMatcher::GetGroundedLimits(*clip, custom, false);
						const float playback = MotionMatcher::ComputeGroundedPlayRate(target, speed, 1.0f,
							false, false, true, true, 1.0f, false, false, false, false, customLimits);
						const float scale = target / (playback * speed);
						covered &= playback >= prevRate && playback <= customLimits.maxRate && playback <= 1.48f &&
							customLimits.maxStrideScale == limits.maxStrideScale &&
							scale + 1e-6f >= prevStride && scale >= ik.minStrideScale && scale <= limits.maxStrideScale;
						minStride = std::min(minStride, scale);
						maxStride = std::max(maxStride, scale);
						prevRate = playback;
						prevStride = scale;
					}
				}
				std::printf("  %s Custom: %ld targets, %u frames, stride %.3f-%.3fx\n",
					name, high - low + 1, clip->frameCount, minStride, maxStride);
				Check(covered, "Custom cadence and stride are monotonic within forward loop limits");
				// Verify slower walk / boosted jog-sprint speeds still split cleanly under GetGroundedLimits.
				const float altRate = MotionMatcher::ComputeGroundedPlayRate(vanillaSpeed, root, 1.0f,
					false, false, true, true, 1.0f, false, false, false, false, limits);
				const float altStride = vanillaSpeed / (altRate * root);
				if (clip->gait == ClipGait::kWalk) {
					Check(altRate > 0.72f && altRate < 0.74f && altStride < 1.0f,
						"Reduced walking speed retains a short stride");
					return;
				}
				const float spm = 480.0f * altRate / clip->DurationSec();
				const float target = clip->gait == ClipGait::kSprint ? 241.0f : 186.0f;
				Check(std::abs(spm / target - 1.0f) < 0.025f && altStride > 1.10f && altStride <= limits.maxStrideScale,
					"Boosted jog and sprint split excess speed between cadence and stride");
				const auto armed = MotionMatcher::GetGroundedLimits(*clip, q, true);
				Check(armed.maxStrideScale == (clip->gait == ClipGait::kRunLoop ? 1.16f : ik.maxStrideScale) && armed.maxRate == 1.31f,
					"Combat retains its own stride limits");
				q.turnAngleRad = 1.57f;
				const auto cut = MotionMatcher::GetGroundedLimits(*clip, q, false);
				Check(cut.maxRate >= vanillaSpeed / root && cut.maxStrideScale == ik.maxStrideScale,
					"A sharp cut restores the normal playback and stride limits");
				q.turnAngleRad = 0;
				q.slopeState = 1;
				const auto hill = MotionMatcher::GetGroundedLimits(*clip, q, false);
				Check(hill.maxRate == limits.maxRate && hill.maxStrideScale == limits.maxStrideScale, "Steps keep their length and pace on a slope");
			};
			using OSF::Locomotion::Config::kSpeedSettings;
			verify("M_Relaxed_Walk_Loop_F", mover.walkSpeedMps, 1.09f, kSpeedSettings[0], &QueryFeatures::profileWalkSpeedMps);
			verify("M_Relaxed_Run_Loop_F", mover.jogSpeedMps, 5.00f, kSpeedSettings[1], &QueryFeatures::profileJogSpeedMps);
			verify("M_Relaxed_Sprint_Loop_F", mover.sprintSpeedMps, 7.75f, kSpeedSettings[2], &QueryFeatures::profileSprintSpeedMps);

			// The stride slider trades step length for cadence at every walking speed, drawn or holstered.
			// 72% is its lowest setting on the female walk.
			int walks = 0;
			float fastest = 0.0f;
			bool scaled = true, others = true;
			for (const auto& clip : db.clips) {
				const bool walk = clip.gait == ClipGait::kWalk && !clip.isCrouch &&
					(clip.isLoop || (clip.isStart && clip.turnDir == 0));
				walks += walk;
				const float root = db.frames[clip.startFrameIndex + clip.frameCount / 2].rootSpeedXY;
				for (int pct = 70; pct <= 110; ++pct) {
					QueryFeatures q{};
					q.isMoving = true;
					q.walkStrideScale = pct / 100.0f;
					const float chosen = std::min(q.walkStrideScale, GroundedLimits::kMaxWalkStride);
					for (const bool combat : { false, true }) {
						const auto limits = MotionMatcher::GetGroundedLimits(clip, q, combat);
						if (!walk) {
							others &= limits.strideScale == 1.0f;
							continue;
						}
						for (auto tick = std::lround(100 * kSpeedSettings[0].min); tick <= std::lround(100 * kSpeedSettings[0].max); tick += 5) {
							const float speed = tick / 100.0f;
							const auto stride = [&](const GroundedLimits& budget) {
								const float rate = MotionMatcher::ComputeGroundedPlayRate(speed, root, 1.0f,
									combat, clip.isStart, clip.isLoop, true, 1.0f, false, false, false, false, budget);
								fastest = std::max(fastest, rate);
								return std::pair{ speed / (rate * root), rate };
							};
							auto plain = limits;
							plain.strideScale = 1.0f;
							const auto [step, rate] = stride(limits);
							scaled &= std::abs(step / stride(plain).first - chosen) < 0.001f ||
								rate == GroundedLimits::kMaxPlaybackRate;
						}
					}
				}
			}
			std::printf("  Walking stride: %d walk clips, fastest playback %.2fx\n", walks, fastest);
			Check(walks > 0 && scaled && fastest <= GroundedLimits::kMaxPlaybackRate,
				"Each walking step takes the chosen length and cadence makes up the speed");
			Check(others, "The walking stride leaves every other movement alone");
		}

		// 1. Standing idle query -> must select Idle clip.
		{
			TrajectoryPredictor tp;
			QueryFeatures q{};
			q.lFootLocal[0] = -0.12f; q.lFootLocal[1] = 0.0f; q.lFootLocal[2] = 0.115f;
			q.rFootLocal[0] =  0.12f; q.rFootLocal[1] = 0.0f; q.rFootLocal[2] = 0.115f;
			for (int i = 0; i < 30; ++i) {
				tp.UpdateAndPredict({ .timeSec = i / 60.0 }, q);
			}
			const auto res = MotionMatcher::Search(db, q, -1, 0, true);
			const auto& name = db.clips[res.clipIndex].name;
			std::printf("  Idle query -> %s (frame %u, cost %.3f)\n", name.c_str(), res.localFrame, res.cost);
			Check(Contains(name, "Idle") || Contains(name, "Stand"), "Idle query selects Idle/Stand clip");
		}

		// 2. Steady 4.25 m/s forward jog -> must select Run_Loop clip.
		{
			TrajectoryPredictor tp;
			QueryFeatures q{};
			q.lFootLocal[0] = -0.10f; q.lFootLocal[1] =  0.25f; q.lFootLocal[2] = 0.15f;
			q.rFootLocal[0] =  0.10f; q.rFootLocal[1] = -0.25f; q.rFootLocal[2] = 0.15f;
			for (int i = 0; i < 30; ++i) {
				const double t = i / 60.0;
				tp.UpdateAndPredict({ .timeSec = t, .capY = static_cast<float>(4.25 * t), .moveY = 1.0f }, q);
			}
			const auto res = MotionMatcher::Search(db, q, -1, 0, true);
			const auto& name = db.clips[res.clipIndex].name;
			std::printf("  4.25 m/s jog query -> %s (frame %u, cost %.3f)\n", name.c_str(), res.localFrame, res.cost);
			Check(Contains(name, "Run_Loop"), "Steady 4.25 m/s jog query selects Run_Loop clip");

			// 2b. Verify zero same-clip ping-pong across 2 seconds of steady 4.25 m/s jog!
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
				tp.UpdateAndPredict({ .timeSec = t, .capY = static_cast<float>(4.25 * t), .moveY = 1.0f }, q);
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

		// 3. Stop release from 4.25 m/s forward jog -> must select a Run_Stop clip.
		{
			TrajectoryPredictor tp;
			QueryFeatures q{};
			q.lFootLocal[0] = -0.10f; q.lFootLocal[1] =  0.20f; q.lFootLocal[2] = 0.12f;
			q.rFootLocal[0] =  0.10f; q.rFootLocal[1] = -0.20f; q.rFootLocal[2] = 0.14f;
			for (int i = 0; i < 30; ++i) {
				const double t = i / 60.0;
				tp.UpdateAndPredict({ .timeSec = t, .capY = static_cast<float>(4.25 * t), .moveY = 1.0f }, q);
			}
			// Release W on frame 30
			const double t = 30.0 / 60.0;
			tp.UpdateAndPredict({ .timeSec = t, .capY = static_cast<float>(4.25 * t) }, q);
			const auto res = MotionMatcher::Search(db, q, -1, 0, true);
			const auto& name = db.clips[res.clipIndex].name;
			std::printf("  Jog stop query -> %s (frame %u, cost %.3f)\n", name.c_str(), res.localFrame, res.cost);
			Check(Contains(name, "Stop"), "Stop release from 4.25 m/s jog selects a Stop clip");
			Check(Contains(name, "Run_Stop"), "Stop release from 4.25 m/s jog specifically selects Run_Stop (not Sprint_Stop/Walk_Stop)");

			// 3b. UE 5.8 Speed2D stop buckets:
			//     - Micro-tap release (< 0.25 m/s) -> Stand_Idle_Loop directly (zero Stop skid!)
			//     - Short-start release (1.20 m/s, even in Run gait) -> Walk_Stop_F (gentle step, not Run_Stop!)
			//     - Jog release (3.50 m/s) -> Run_Stop_F
			//     - Sprint release (5.50 m/s) -> Sprint_Stop_F
			auto testStopBucket = [&](float speedMps, const char* expectedSubstr, const char* msg) {
				TrajectoryPredictor tpB;
				QueryFeatures qB{};
				qB.lFootLocal[0] = -0.12f; qB.lFootLocal[1] =  0.10f; qB.lFootLocal[2] = 0.12f;
				qB.rFootLocal[0] =  0.12f; qB.rFootLocal[1] = -0.10f; qB.rFootLocal[2] = 0.12f;
				for (int i = 0; i < 30; ++i) {
					const double ti = i / 60.0;
					tpB.UpdateAndPredict({ .timeSec = ti, .capY = static_cast<float>(speedMps * ti), .moveY = 1.0f }, qB);
				}
				const double tr = 30.0 / 60.0;
				tpB.UpdateAndPredict({ .timeSec = tr, .capY = static_cast<float>(speedMps * tr) }, qB);
				const auto rB = MotionMatcher::Search(db, qB, -1, 0, true);
				std::printf("  Stop bucket %.2f m/s -> %s (f=%u)\n", speedMps, db.clips[rB.clipIndex].name.c_str(), rB.localFrame);
				Check(Contains(db.clips[rB.clipIndex].name, expectedSubstr), msg);
			};
			testStopBucket(0.18f, "Stand_Idle",  "Micro-tap release (< 0.25 m/s) settles straight into Stand_Idle_Loop");
			testStopBucket(1.20f, "Walk_Stop",   "Low-speed release (1.20 m/s) selects Walk_Stop_F instead of Run_Stop_F");
			testStopBucket(3.50f, "Run_Stop",    "Mid-speed release (3.50 m/s) selects Run_Stop_F");
			testStopBucket(5.50f, "Sprint_Stop", "High-speed release (5.50 m/s) selects Sprint_Stop_F");
		}

		// 4. 180-degree reversal from 4.25 m/s forward jog (hold S) -> must select a 180-deg Run_Turn clip
		//    AND play unbroken straight through its 0.0 m/s plant apex (zero Run_Start abort!).
		{
			TrajectoryPredictor tp;
			QueryFeatures q{};
			q.lFootLocal[0] = -0.10f; q.lFootLocal[1] =  0.20f; q.lFootLocal[2] = 0.12f;
			q.rFootLocal[0] =  0.10f; q.rFootLocal[1] = -0.20f; q.rFootLocal[2] = 0.14f;
			float capY = 0.0f;
			for (int i = 0; i < 30; ++i) {
				const double t = i / 60.0;
				capY = static_cast<float>(4.25 * t);
				tp.UpdateAndPredict({ .timeSec = t, .capY = capY, .moveY = 1.0f }, q);
			}
			// Reverse input (S held) on frame 30
			const double t0 = 30.0 / 60.0;
			tp.UpdateAndPredict({ .timeSec = t0, .capY = capY, .moveY = -1.0f, .inReversalHint = true }, q);
			const auto res = MotionMatcher::Search(db, q, -1, 0, true);
			const auto& name = db.clips[res.clipIndex].name;
			std::printf("  180-deg reverse query -> %s (frame %u, cost %.3f)\n", name.c_str(), res.localFrame, res.cost);
			Check(Contains(name, "180"), "180-deg reversal from 4.25 m/s jog selects a 180-deg Run_Turn clip");

			// Step through straight-line brake -> 0 m/s apex -> straight-line acceleration (-Y) over 0.70s:
			// Verify the active Run_Turn_180 clip NEVER aborts into Run_Start at the 0 m/s apex!
			std::int32_t curClip = res.clipIndex;
			float curTime = static_cast<float>(res.localFrame) / db.clips[curClip].fps;
			float velY = 4.25f;
			float visHead = 0.0f;
			bool abortedToStart = false;
			int midTurnSwitches = 0;
			for (int step = 1; step <= 42; ++step) {
				const float dt = 1.0f / 60.0f;
				const double t = t0 + step * dt;
				// Straight-line deceleration for first 0.21s (13 frames) to 0 m/s, then accelerate straight back.
				velY = (step <= 13) ? (4.25f * (1.0f - step / 13.0f)) : (-4.25f * std::min(1.0f, (step - 13) / 18.0f));
				capY += velY * dt;
				const auto& clip = db.clips[curClip];
				curTime = std::min(clip.DurationSec(), curTime + dt);
				const int cf = std::clamp<int>(static_cast<int>(std::lround(curTime * clip.fps)), 0, static_cast<int>(clip.frameCount) - 1);
				const auto& mf = db.frames[clip.startFrameIndex + cf];
				visHead -= mf.rootYawRate * dt;  // clip CCW yaw rate -> Starfield CW heading delta
				std::memcpy(q.lFootLocal, mf.lFootLocal, sizeof(q.lFootLocal));
				std::memcpy(q.rFootLocal, mf.rFootLocal, sizeof(q.rFootLocal));
				std::memcpy(q.lFootVel, mf.lFootVel, sizeof(q.lFootVel));
				std::memcpy(q.rFootVel, mf.rFootVel, sizeof(q.rFootVel));
				std::memcpy(q.hipsVel, mf.hipsVel, sizeof(q.hipsVel));
				const bool inRev = (step < 34);
				tp.UpdateAndPredict({ .timeSec = t, .capY = capY, .headingRad = visHead, .moveY = -1.0f,
					.inReversalHint = inRev }, q);
				if (step % 5 == 0) {
					const auto m = MotionMatcher::Search(db, q, curClip, cf, false);
					if (m.switched) {
						if (db.clips[m.clipIndex].gait == ClipGait::kRunStart) {
							abortedToStart = true;
						}
						if (step < 28) {
							++midTurnSwitches;
						}
						curClip = m.clipIndex;
						curTime = static_cast<float>(m.localFrame) / db.clips[curClip].fps;
					}
				}
			}
			std::printf("  180-deg apex continuity: abortedToStart=%d midTurnSwitches=%d endClip=%s\n",
				abortedToStart ? 1 : 0, midTurnSwitches, db.clips[curClip].name.c_str());
			Check(!abortedToStart, "180-deg pivot never aborts into Run_Start at the 0 m/s apex");
			Check(midTurnSwitches == 0, "180-deg pivot plays unbroken through brake, apex, and exit");
		}

		// 5. Continuous mouse-steered W running (150 deg/s circle + 240 deg/s S-weave) with SmoothMover:
		//    Must stay 100% locked in Run_Loop_F with ZERO stumbles into Run_Turn / Run_Start / Run_Stop / Walk!
		//    Also verify sharp 90-deg keyboard cut (W -> D) still picks Run_Turn_R_090 (never 180 or Stop),
		//    and standing mouse orbit stays in Stand_Idle_Loop (never Stand_Turn).
		{
			OSF::Locomotion::Movement::SmoothMover sm;
			TrajectoryPredictor tp;
			QueryFeatures q{};
			constexpr float dt = 1.0f / 60.0f;
			float capX = 0.0f;
			float capY = 0.0f;
			float heading = 0.0f;
			float camYaw = 0.0f;

			// Prime steady 4.25 m/s forward run (+Y) for 0.5s.
			sm.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
			for (int i = 0; i < 30; ++i) {
				const auto out = sm.Step(0.0f, 1.0f, false, false, camYaw, heading, dt);
				heading = OSF::Locomotion::Movement::Wrap2Pi(heading + out.yawVelRadS * dt);
				capX += out.velX * dt;
				capY += out.velY * dt;
				tp.UpdateAndPredict({ .timeSec = i * dt, .capX = capX, .capY = capY, .headingRad = heading,
					.camYawRad = camYaw, .moveY = 1.0f }, q);
			}
			const auto initRes = MotionMatcher::Search(db, q, -1, 0, true);
			std::int32_t curClip = initRes.clipIndex;
			float curTime = static_cast<float>(initRes.localFrame) / db.clips[curClip].fps;
			Check(Contains(db.clips[curClip].name, "Run_Loop"), "Mouse-steer test begins in Run_Loop_F");

			int stumbleSwitches = 0;
			int arcSwitches = 0;
			int steadyCurveSwitches = 0;
			bool sawRightArc = false;
			float maxTurnDeg = 0.0f;
			// 1.0s continuous 150 deg/s right circle + 1.0s 240 deg/s left-right S-weave while holding W.
			for (int step = 0; step < 120; ++step) {
				const double t = (30 + step) * dt;
				const float sweepRate = (step < 60)
					? 2.61799f                                     // +150 deg/s continuous turn
					: ((step < 90) ? -4.18879f : 4.18879f);        // +-240 deg/s crisp S-weave
				camYaw = OSF::Locomotion::Movement::Wrap2Pi(camYaw + sweepRate * dt);
				const auto out = sm.Step(0.0f, 1.0f, false, false, camYaw, heading, dt);
				heading = OSF::Locomotion::Movement::Wrap2Pi(heading + out.yawVelRadS * dt);
				capX += out.velX * dt;
				capY += out.velY * dt;

				const auto& clip = db.clips[curClip];
				curTime = std::fmod(curTime + dt, clip.DurationSec());
				const int cf = std::clamp<int>(static_cast<int>(std::lround(curTime * clip.fps)), 0, static_cast<int>(clip.frameCount) - 1);
				const auto& mf = db.frames[clip.startFrameIndex + cf];
				std::memcpy(q.lFootLocal, mf.lFootLocal, sizeof(q.lFootLocal));
				std::memcpy(q.rFootLocal, mf.rFootLocal, sizeof(q.rFootLocal));
				std::memcpy(q.lFootVel, mf.lFootVel, sizeof(q.lFootVel));
				std::memcpy(q.rFootVel, mf.rFootVel, sizeof(q.rFootVel));
				std::memcpy(q.hipsVel, mf.hipsVel, sizeof(q.hipsVel));
				tp.UpdateAndPredict({ .timeSec = t, .capX = capX, .capY = capY, .headingRad = heading, .camYawRad = camYaw,
					.moveY = 1.0f, .inReversalHint = out.inReversalPivot }, q);
				maxTurnDeg = std::max(maxTurnDeg, q.turnAngleRad * 57.29578f);

				if (step % 5 == 0) {
					const auto m = MotionMatcher::Search(db, q, curClip, cf, false);
					if (m.switched) {
						const auto& nextC = db.clips[m.clipIndex];
						const bool isSmoothRunLoopOrArc =
							nextC.isLoop && (nextC.gait == ClipGait::kRunLoop || nextC.isArcLoop);
						if (!isSmoothRunLoopOrArc) {
							++stumbleSwitches;
							std::fprintf(stderr, "  UNEXPECTED mouse-steer switch @ step=%d: %s -> %s (turn=%.1f deg)\n",
								step, db.clips[curClip].name.c_str(), nextC.name.c_str(), q.turnAngleRad * 57.29578f);
						} else {
							++arcSwitches;
							if (step < 60) {
								++steadyCurveSwitches;
								if (nextC.isArcLoop && nextC.arcDir > 0) {
									sawRightArc = true;
								}
							}
						}
						curClip = m.clipIndex;
						curTime = static_cast<float>(m.localFrame) / db.clips[curClip].fps;
					}
				}
			}
			std::printf("  2s mouse-steered W run (150d/s + 240d/s S-weave): stumbles=%d steadyArcSw=%d totalArcSw=%d sawRightArc=%d maxTurn=%.1f deg clip=%s\n",
				stumbleSwitches, steadyCurveSwitches, arcSwitches, sawRightArc ? 1 : 0, maxTurnDeg, db.clips[curClip].name.c_str());
			Check(stumbleSwitches == 0, "Continuous mouse-steered W running has zero turn/stop/start stumbles");
			Check(sawRightArc && steadyCurveSwitches <= 1 && arcSwitches <= 5,
				"Sustained 150 deg/s right curve cleanly selects M_Neutral_Run_Arc_*_R without arc flicker");

			// 5a-bis. Fast continuous 340 deg/s tight mouse circling (UE 5.8 Trj_CirclingTime guard):
			//         Must engage isCircling and stay 100% locked in Run_Loop_F with ZERO false Turn_090/Turn_180!
			{
				OSF::Locomotion::Movement::SmoothMover smCirc;
				TrajectoryPredictor tpCirc;
				QueryFeatures qCirc{};
				float xC = 0.0f, yC = 0.0f, hC = 0.0f, camC = 0.0f;
				smCirc.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
				for (int i = 0; i < 20; ++i) {
					const auto o = smCirc.Step(0.0f, 1.0f, false, false, camC, hC, dt);
					hC = OSF::Locomotion::Movement::Wrap2Pi(hC + o.yawVelRadS * dt);
					xC += o.velX * dt; yC += o.velY * dt;
					tpCirc.UpdateAndPredict({ .timeSec = i * dt, .capX = xC, .capY = yC, .headingRad = hC,
						.camYawRad = camC, .moveY = 1.0f }, qCirc);
				}
				const auto startC = MotionMatcher::Search(db, qCirc, -1, 0, true);
				std::int32_t cClip = startC.clipIndex;
				float cTime = static_cast<float>(startC.localFrame) / db.clips[cClip].fps;
				int circSwitches = 0;
				bool sawCircling = false;
				for (int step = 0; step < 90; ++step) {
					camC = OSF::Locomotion::Movement::Wrap2Pi(camC + (340.0f * OSF::Locomotion::Movement::kPi / 180.0f) * dt);
					const auto o = smCirc.Step(0.0f, 1.0f, false, false, camC, hC, dt);
					hC = OSF::Locomotion::Movement::Wrap2Pi(hC + o.yawVelRadS * dt);
					xC += o.velX * dt; yC += o.velY * dt;
					const auto& clip = db.clips[cClip];
					cTime = std::fmod(cTime + dt, clip.DurationSec());
					const int cf = std::clamp<int>(static_cast<int>(std::lround(cTime * clip.fps)), 0, static_cast<int>(clip.frameCount) - 1);
					const auto& mf = db.frames[clip.startFrameIndex + cf];
					std::memcpy(qCirc.lFootLocal, mf.lFootLocal, sizeof(qCirc.lFootLocal));
					std::memcpy(qCirc.rFootLocal, mf.rFootLocal, sizeof(qCirc.rFootLocal));
					std::memcpy(qCirc.lFootVel, mf.lFootVel, sizeof(qCirc.lFootVel));
					std::memcpy(qCirc.rFootVel, mf.rFootVel, sizeof(qCirc.rFootVel));
					std::memcpy(qCirc.hipsVel, mf.hipsVel, sizeof(qCirc.hipsVel));
					tpCirc.UpdateAndPredict({ .timeSec = (20 + step) * dt, .capX = xC, .capY = yC, .headingRad = hC,
						.camYawRad = camC, .moveY = 1.0f, .inReversalHint = o.inReversalPivot }, qCirc);
					if (qCirc.isCircling) sawCircling = true;
					if (step % 5 == 0) {
						const auto m = MotionMatcher::Search(db, qCirc, cClip, cf, false);
						if (m.switched) {
							++circSwitches;
							cClip = m.clipIndex;
							cTime = static_cast<float>(m.localFrame) / db.clips[cClip].fps;
						}
					}
				}
				std::printf("  Fast 340d/s tight mouse circle: sawCircling=%d switches=%d clip=%s\n",
					sawCircling ? 1 : 0, circSwitches, db.clips[cClip].name.c_str());
				Check(sawCircling, "Continuous 340 deg/s tight mouse circling activates Trj_CirclingTime guard");
				Check(circSwitches <= 1 && !db.clips[cClip].isTurn &&
				      (db.clips[cClip].name == "M_Relaxed_Run_Loop_F" ||
				       (db.clips[cClip].isArcLoop && db.clips[cClip].arcDir > 0)),
					"Continuous 340 deg/s tight mouse circling transitions cleanly into banked Right Arc loop (zero pivot stumbles)");
			}

			// 5b. Deliberate 90-deg cut (W -> D held >= 83 ms with SmoothMover) selects Run_Turn_R_090
			//     (never 180 or Stop), while a brief 50 ms W -> D -> W tap stays cleanly in Run_Loop_F!
			{
				OSF::Locomotion::Movement::SmoothMover sm90;
				TrajectoryPredictor tp90;
				QueryFeatures q90{};
				q90.lFootLocal[0] = -0.10f; q90.lFootLocal[1] = 0.20f; q90.lFootLocal[2] = 0.12f;
				q90.rFootLocal[0] =  0.10f; q90.rFootLocal[1] = -0.20f; q90.rFootLocal[2] = 0.14f;
				float x90 = 0.0f, y90 = 0.0f, h90 = 0.0f;
				sm90.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
				for (int i = 0; i < 30; ++i) {
					const auto out = sm90.Step(0.0f, 1.0f, false, false, 0.0f, h90, dt);
					h90 = OSF::Locomotion::Movement::Wrap2Pi(h90 + out.yawVelRadS * dt);
					x90 += out.velX * dt; y90 += out.velY * dt;
					tp90.UpdateAndPredict({ .timeSec = i * dt, .capX = x90, .capY = y90, .headingRad = h90,
						.moveY = 1.0f }, q90);
				}
				const auto runLoopRes = MotionMatcher::Search(db, q90, -1, 0, true);
				// First 3 frames (50 ms) of holding D -> must NOT prematurely fire Run_Turn_090!
				bool prematureTurn = false;
				for (int i = 0; i < 3; ++i) {
					const auto out = sm90.Step(1.0f, 0.0f, false, false, 0.0f, h90, dt);
					h90 = OSF::Locomotion::Movement::Wrap2Pi(h90 + out.yawVelRadS * dt);
					x90 += out.velX * dt; y90 += out.velY * dt;
					tp90.UpdateAndPredict({ .timeSec = (30 + i) * dt, .capX = x90, .capY = y90, .headingRad = h90,
						.moveX = 1.0f }, q90);
					const auto m = MotionMatcher::Search(db, q90, runLoopRes.clipIndex, 10, false);
					if (m.switched && db.clips[m.clipIndex].isTurn) {
						prematureTurn = true;
					}
				}
				Check(!prematureTurn, "Brief 50 ms D tap does not prematurely fire Run_Turn_090");

				// Hold D through 83 ms (frames 3..5) -> sustainedCut90 latches and selects Run_Turn_R_090!
				for (int i = 3; i < 6; ++i) {
					const auto out = sm90.Step(1.0f, 0.0f, false, false, 0.0f, h90, dt);
					h90 = OSF::Locomotion::Movement::Wrap2Pi(h90 + out.yawVelRadS * dt);
					x90 += out.velX * dt; y90 += out.velY * dt;
					tp90.UpdateAndPredict({ .timeSec = (30 + i) * dt, .capX = x90, .capY = y90, .headingRad = h90,
						.moveX = 1.0f }, q90);
				}
				const auto res90 = MotionMatcher::Search(db, q90, -1, 0, true);
				const auto& name90 = db.clips[res90.clipIndex].name;
				std::printf("  Deliberate 90-deg cut (W->D @ 83ms) -> %s (turn=%.1f deg, sustained=%d)\n",
					name90.c_str(), q90.turnAngleRad * 57.29578f, q90.sustainedCut90 ? 1 : 0);
				Check(q90.sustainedCut90, "Sustained >= 85 deg W->D hold latches sustainedCut90 by 83 ms");
				Check(Contains(name90, "Run_Turn_R_090"), "Deliberate 90-deg W->D cut selects Run_Turn_R_090 (not 180 or Stop)");
			}

			// 5c. Standing idle while camera orbits 90 deg right must stay in Idle (never Stand_Turn).
			TrajectoryPredictor tpIdle;
			QueryFeatures qIdle{};
			qIdle.lFootLocal[0] = -0.12f; qIdle.lFootLocal[1] = 0.0f; qIdle.lFootLocal[2] = 0.115f;
			qIdle.rFootLocal[0] =  0.12f; qIdle.rFootLocal[1] = 0.0f; qIdle.rFootLocal[2] = 0.115f;
			for (int i = 0; i < 30; ++i) {
				tpIdle.UpdateAndPredict({ .timeSec = i * dt, .camYawRad = 1.57f }, qIdle);
			}
			const auto resIdle = MotionMatcher::Search(db, qIdle, -1, 0, true);
			const auto& nameIdle = db.clips[resIdle.clipIndex].name;
			std::printf("  Idle w/ 90-deg camera orbit -> %s\n", nameIdle.c_str());
			Check(Contains(nameIdle, "Stand_Idle"), "Standing mouse orbit stays in Stand_Idle_Loop (Stand_Turn disabled)");

			// 5d. Rapid alternating A/D taps while holding W (W+D 100ms -> W 67ms -> W+A 100ms -> W 67ms x3)
			//     AND brief W+D (200ms) -> W+A (100ms) counter-tap:
			//     Must stay 100% locked in Run_Loop_F (0 switches) with calm heading weave (no whip/stumble)!
			{
				OSF::Locomotion::Movement::SmoothMover smTap;
				TrajectoryPredictor tpTap;
				QueryFeatures qTap{};
				float xTap = 0.0f, yTap = 0.0f, hTap = 0.0f;
				smTap.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
				for (int i = 0; i < 30; ++i) {
					const auto out = smTap.Step(0.0f, 1.0f, false, false, 0.0f, hTap, dt);
					hTap = OSF::Locomotion::Movement::Wrap2Pi(hTap + out.yawVelRadS * dt);
					xTap += out.velX * dt; yTap += out.velY * dt;
					tpTap.UpdateAndPredict({ .timeSec = i * dt, .capX = xTap, .capY = yTap, .headingRad = hTap,
						.moveY = 1.0f }, qTap);
				}
				const auto startLoop = MotionMatcher::Search(db, qTap, -1, 0, true);
				std::int32_t tapClip = startLoop.clipIndex;
				float tapTime = static_cast<float>(startLoop.localFrame) / db.clips[tapClip].fps;
				int tapSwitches = 0;
				float maxHeadingSwingDeg = 0.0f;

				// 3x rapid W+D (6f) -> W (4f) -> W+A (6f) -> W (4f) = 60 frames, then W+D (12f) -> W+A (6f) -> W (6f) = 24 frames.
				for (int step = 0; step < 84; ++step) {
					float mx = 0.0f;
					if (step < 60) {
						const int ph = step % 20;
						if (ph < 6) mx = 1.0f;
						else if (ph >= 10 && ph < 16) mx = -1.0f;
					} else {
						const int ph = step - 60;
						if (ph < 12) mx = 1.0f;
						else if (ph < 18) mx = -1.0f;
					}
					const auto out = smTap.Step(mx, 1.0f, false, false, 0.0f, hTap, dt);
					hTap = OSF::Locomotion::Movement::Wrap2Pi(hTap + out.yawVelRadS * dt);
					xTap += out.velX * dt; yTap += out.velY * dt;
					if (step < 60) {
						maxHeadingSwingDeg = std::max(maxHeadingSwingDeg,
							std::abs(OSF::Locomotion::Movement::WrapPi(hTap)) * 57.29578f);
					}

					const auto& clip = db.clips[tapClip];
					tapTime = std::fmod(tapTime + dt, clip.DurationSec());
					const int cf = std::clamp<int>(static_cast<int>(std::lround(tapTime * clip.fps)), 0, static_cast<int>(clip.frameCount) - 1);
					const auto& mf = db.frames[clip.startFrameIndex + cf];
					std::memcpy(qTap.lFootLocal, mf.lFootLocal, sizeof(qTap.lFootLocal));
					std::memcpy(qTap.rFootLocal, mf.rFootLocal, sizeof(qTap.rFootLocal));
					std::memcpy(qTap.lFootVel, mf.lFootVel, sizeof(qTap.lFootVel));
					std::memcpy(qTap.rFootVel, mf.rFootVel, sizeof(qTap.rFootVel));
					std::memcpy(qTap.hipsVel, mf.hipsVel, sizeof(qTap.hipsVel));
					tpTap.UpdateAndPredict({ .timeSec = (30 + step) * dt, .capX = xTap, .capY = yTap, .headingRad = hTap,
						.moveX = mx, .moveY = 1.0f, .inReversalHint = out.inReversalPivot }, qTap);

					// Search on EVERY key edge and every 5th frame (exact LocomotionDriver cadence).
					const bool keyEdge = (step < 60 && ((step % 20) == 0 || (step % 20) == 6 || (step % 20) == 10 || (step % 20) == 16)) ||
					                     (step == 60 || step == 72 || step == 78);
					if (keyEdge || (step % 5 == 0)) {
						const auto m = MotionMatcher::Search(db, qTap, tapClip, cf, false);
						if (m.switched) {
							++tapSwitches;
							std::fprintf(stderr, "  UNEXPECTED A/D tap switch @ step=%d: %s -> %s (turn=%.1f deg, sust=%d)\n",
								step, db.clips[tapClip].name.c_str(), db.clips[m.clipIndex].name.c_str(),
								qTap.turnAngleRad * 57.29578f, qTap.sustainedCut90 ? 1 : 0);
							tapClip = m.clipIndex;
							tapTime = static_cast<float>(m.localFrame) / db.clips[tapClip].fps;
						}
					}
				}
				std::printf("  Rapid W+D/W+A tapping: switches=%d max100msTapHeading=%.1f deg clip=%s\n",
					tapSwitches, maxHeadingSwingDeg, db.clips[tapClip].name.c_str());
				Check(tapSwitches == 0, "Rapid A/D tapping while holding W stays 100% in Run_Loop_F with zero stumbles");
				Check(maxHeadingSwingDeg < 22.0f, "Brief 100ms A/D taps glide subtly (< 22 deg) without whipping capsule");
			}
		}

		// 6. Sprint (6.35 m/s) abrupt stop (Shift+W released simultaneously) & sprint 180-deg reversal:
		//    - Sprint stop must select Sprint_Stop_F even with Shift released, and play unbroken to rest
		//      (zero mid-stop thrash into Run_Stop or Walk_Stop!).
		//    - Sprint 180-deg reversal must brake smoothly in ~0.24s, stay unbroken through apex, and
		//      exit cleanly back into Sprint_Loop_F once aligned at speed!
		{
			constexpr float dt = 1.0f / 60.0f;

			// 6a. Abrupt sprint stop (Shift + W released together):
			{
				OSF::Locomotion::Movement::SmoothMover smSpr;
				TrajectoryPredictor tpSpr;
				QueryFeatures qSpr{};
				qSpr.lFootLocal[0] = -0.10f; qSpr.lFootLocal[1] =  0.30f; qSpr.lFootLocal[2] = 0.16f;
				qSpr.rFootLocal[0] =  0.10f; qSpr.rFootLocal[1] = -0.30f; qSpr.rFootLocal[2] = 0.22f;
				float ySpr = 0.0f;
				smSpr.SyncFromActual(0.0f, 0.0f, 0.0f, 6.35f);
				for (int i = 0; i < 30; ++i) {
					const auto out = smSpr.Step(0.0f, 1.0f, true, false, 0.0f, 0.0f, dt);
					ySpr += out.velY * dt;
					tpSpr.UpdateAndPredict({ .timeSec = i * dt, .capY = ySpr, .moveY = 1.0f, .sprintHeld = true }, qSpr);
				}
				// Release BOTH Shift and W at step 30, wait 75ms (5 frames) stop debounce, then force-match stop.
				for (int i = 0; i < 5; ++i) {
					const auto out = smSpr.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt);
					ySpr += out.velY * dt;
					tpSpr.UpdateAndPredict({ .timeSec = (30 + i) * dt, .capY = ySpr }, qSpr);
				}
				const auto stopRes = MotionMatcher::Search(db, qSpr, -1, 0, true);
				std::int32_t stopClip = stopRes.clipIndex;
				float stopTime = static_cast<float>(stopRes.localFrame) / db.clips[stopClip].fps;
				std::printf("  Sprint abrupt stop (Shift+W released) -> %s (f=%u)\n",
					db.clips[stopClip].name.c_str(), stopRes.localFrame);
				Check(Contains(db.clips[stopClip].name, "Sprint_Stop"),
					"Abrupt sprint stop selects Sprint_Stop_F even after Shift is released");

				int midStopSwitches = 0;
				for (int step = 5; step < 45; ++step) {
					const auto out = smSpr.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt);
					ySpr += out.velY * dt;
					const auto& clip = db.clips[stopClip];
					stopTime = std::min(clip.DurationSec(), stopTime + dt);
					const int cf = std::clamp<int>(static_cast<int>(std::lround(stopTime * clip.fps)), 0, static_cast<int>(clip.frameCount) - 1);
					const auto& mf = db.frames[clip.startFrameIndex + cf];
					std::memcpy(qSpr.lFootLocal, mf.lFootLocal, sizeof(qSpr.lFootLocal));
					std::memcpy(qSpr.rFootLocal, mf.rFootLocal, sizeof(qSpr.rFootLocal));
					std::memcpy(qSpr.lFootVel, mf.lFootVel, sizeof(qSpr.lFootVel));
					std::memcpy(qSpr.rFootVel, mf.rFootVel, sizeof(qSpr.rFootVel));
					std::memcpy(qSpr.hipsVel, mf.hipsVel, sizeof(qSpr.hipsVel));
					tpSpr.UpdateAndPredict({ .timeSec = (30 + step) * dt, .capY = ySpr }, qSpr);
					if (step % 5 == 0 && out.speed > 0.15f) {
						const auto m = MotionMatcher::Search(db, qSpr, stopClip, cf, false);
						if (m.switched) {
							++midStopSwitches;
							std::fprintf(stderr, "  UNEXPECTED mid-sprint-stop switch @ step=%d (spd=%.2f): %s -> %s\n",
								step, out.speed, db.clips[stopClip].name.c_str(), db.clips[m.clipIndex].name.c_str());
							stopClip = m.clipIndex;
							stopTime = static_cast<float>(m.localFrame) / db.clips[stopClip].fps;
						}
					}
				}
				std::printf("  Sprint stop continuity: midStopSwitches=%d endClip=%s\n",
					midStopSwitches, db.clips[stopClip].name.c_str());
				Check(midStopSwitches == 0, "Sprint_Stop_F plays unbroken to rest (zero mid-stop thrash to Run_Stop/Walk_Stop)");
			}

			// 6b. Sprint (6.35 m/s) abrupt 180-deg reversal (Shift+W -> Shift+S):
			{
				OSF::Locomotion::Movement::SmoothMover smRev;
				TrajectoryPredictor tpRev;
				QueryFeatures qRev{};
				float yRev = 0.0f, hRev = 0.0f;
				smRev.SyncFromActual(0.0f, 0.0f, 0.0f, 6.35f);
				for (int i = 0; i < 30; ++i) {
					const auto out = smRev.Step(0.0f, 1.0f, true, false, 0.0f, hRev, dt);
					hRev = OSF::Locomotion::Movement::Wrap2Pi(hRev + out.yawVelRadS * dt);
					yRev += out.velY * dt;
					tpRev.UpdateAndPredict({ .timeSec = i * dt, .capY = yRev, .headingRad = hRev, .moveY = 1.0f,
						.sprintHeld = true }, qRev);
				}
				const auto rev0 = smRev.Step(0.0f, -1.0f, true, false, 0.0f, hRev, dt);
				hRev = OSF::Locomotion::Movement::Wrap2Pi(hRev + rev0.yawVelRadS * dt);
				yRev += rev0.velY * dt;
				tpRev.UpdateAndPredict({ .timeSec = 30 * dt, .capY = yRev, .headingRad = hRev, .moveY = -1.0f,
					.sprintHeld = true, .inReversalHint = rev0.inReversalPivot }, qRev);
				const auto r180 = MotionMatcher::Search(db, qRev, -1, 0, true);
				std::int32_t curC = r180.clipIndex;
				float curT = static_cast<float>(r180.localFrame) / db.clips[curC].fps;
				std::printf("  Sprint 180-deg reverse query -> %s (f=%u)\n", db.clips[curC].name.c_str(), r180.localFrame);
				Check(Contains(db.clips[curC].name, "Sprint_Turn_180"), "Sprint 180-deg reversal selects dedicated Sprint_Turn_180 clip");

				int apexFrame = -1;
				bool abortedBeforeExit = false;
				bool exitedToSprint = false;
				for (int step = 1; step <= 60; ++step) {
					const auto out = smRev.Step(0.0f, -1.0f, true, false, 0.0f, hRev, dt);
					hRev = OSF::Locomotion::Movement::Wrap2Pi(hRev + out.yawVelRadS * dt);
					yRev += out.velY * dt;
					if (apexFrame < 0 && out.velY <= 0.0f) apexFrame = step;
					const auto& clip = db.clips[curC];
					curT = clip.isLoop ? std::fmod(curT + dt, clip.DurationSec()) : std::min(clip.DurationSec(), curT + dt);
					const int cf = std::clamp<int>(static_cast<int>(std::lround(curT * clip.fps)), 0, static_cast<int>(clip.frameCount) - 1);
					const auto& mf = db.frames[clip.startFrameIndex + cf];
					std::memcpy(qRev.lFootLocal, mf.lFootLocal, sizeof(qRev.lFootLocal));
					std::memcpy(qRev.rFootLocal, mf.rFootLocal, sizeof(qRev.rFootLocal));
					std::memcpy(qRev.lFootVel, mf.lFootVel, sizeof(qRev.lFootVel));
					std::memcpy(qRev.rFootVel, mf.rFootVel, sizeof(qRev.rFootVel));
					std::memcpy(qRev.hipsVel, mf.hipsVel, sizeof(qRev.hipsVel));
					tpRev.UpdateAndPredict({ .timeSec = (30 + step) * dt, .capY = yRev, .headingRad = hRev, .moveY = -1.0f,
						.sprintHeld = true, .inReversalHint = out.inReversalPivot }, qRev);
					if (step % 5 == 0) {
						const auto m = MotionMatcher::Search(db, qRev, curC, cf, false);
						if (m.switched) {
							if (step < 24) abortedBeforeExit = true;
							curC = m.clipIndex;
							curT = static_cast<float>(m.localFrame) / db.clips[curC].fps;
							if (Contains(db.clips[curC].name, "Sprint_Loop")) exitedToSprint = true;
						}
					}
				}
				std::printf("  Sprint 180-deg reversal: apex=%.2fs abortedEarly=%d exitedToSprint=%d endClip=%s\n",
					apexFrame * dt, abortedBeforeExit ? 1 : 0, exitedToSprint ? 1 : 0, db.clips[curC].name.c_str());
				Check(apexFrame > 0 && apexFrame <= 18, "Sprint 180-deg reversal hits 0 m/s apex cleanly within 0.30s");
				Check(!abortedBeforeExit, "Sprint 180-deg reversal plays unbroken through braking & apex");
				Check(exitedToSprint, "Sprint 180-deg reversal exits smoothly back into Sprint_Loop_F");
			}
		}

		// 7. Gait transitions (Run <-> Sprint, Run <-> Walk) & Stop trailing-foot settle commitment:
		{
			constexpr float dt = 1.0f / 60.0f;

			// 7a. Run (4.25 m/s) -> press Shift -> selects Transition_Run_to_Sprint and exits into Sprint_Loop_F:
			{
				TrajectoryPredictor tp;
				QueryFeatures q{};
				q.lFootLocal[0] = -0.10f; q.lFootLocal[1] =  0.22f; q.lFootLocal[2] = 0.14f;
				q.rFootLocal[0] =  0.10f; q.rFootLocal[1] = -0.22f; q.rFootLocal[2] = 0.16f;
				float y = 0.0f;
				for (int i = 0; i < 30; ++i) {
					y = static_cast<float>(4.25 * i * dt);
					tp.UpdateAndPredict({ .timeSec = i * dt, .capY = y, .moveY = 1.0f }, q);
				}
				// Press Shift while moving at 4.25 m/s -> gaitChanged force-searches.
				y += 4.25f * dt;
				tp.UpdateAndPredict({ .timeSec = 30 * dt, .capY = y, .moveY = 1.0f, .sprintHeld = true }, q);
				const auto tr = MotionMatcher::Search(db, q, -1, 0, true);
				std::printf("  Run -> Sprint transition query -> %s (f=%u)\n", db.clips[tr.clipIndex].name.c_str(), tr.localFrame);
				Check(Contains(db.clips[tr.clipIndex].name, "Transition_Run_to_Sprint"),
					"Pressing Shift during jog selects Transition_Run_to_Sprint");
				using OSF::Locomotion::Config::kSpeedSettings;
				q.profileJogSpeedMps = static_cast<float>(kSpeedSettings[1].max);
				q.profileSprintSpeedMps = static_cast<float>(kSpeedSettings[2].min);
				q.actualSpeedXY = q.profileJogSpeedMps;
				Check(MotionMatcher::IsClipAllowedForQuery(db.clips[tr.clipIndex], q),
					"Fastest Custom jog still allows transition into the slowest sprint");
				q.actualSpeedXY = q.profileSprintSpeedMps;
				Check(!MotionMatcher::IsClipAllowedForQuery(db.clips[tr.clipIndex], q),
					"Reaching the Custom sprint speed closes the jog transition window");
				q.profileWalkSpeedMps = 1.90f;
				q.profileJogSpeedMps = 2.00f;
				q.actualSpeedXY = q.profileJogSpeedMps;
				Check(MotionMatcher::IsClipAllowedForQuery(db.clips[tr.clipIndex], q),
					"A 2 m/s jog can transition to sprint");
				q.actualSpeedXY = q.profileWalkSpeedMps;
				Check(!MotionMatcher::IsClipAllowedForQuery(db.clips[tr.clipIndex], q),
					"The fastest walk stays below the slow jog transition window");
			}

			// 7b. Steady sprint -> release Shift (still holding W) -> selects Transition_Sprint_to_Run:
			{
				TrajectoryPredictor tp;
				QueryFeatures q{};
				q.lFootLocal[0] = -0.10f; q.lFootLocal[1] =  0.28f; q.lFootLocal[2] = 0.16f;
				q.rFootLocal[0] =  0.10f; q.rFootLocal[1] = -0.28f; q.rFootLocal[2] = 0.20f;
				const float sprint = TrajectoryPredictor::Config{}.mover.sprintSpeedMps;
				float y = 0.0f;
				for (int i = 0; i < 30; ++i) {
					y = static_cast<float>(sprint * i * dt);
					tp.UpdateAndPredict({ .timeSec = i * dt, .capY = y, .moveY = 1.0f, .sprintHeld = true }, q);
				}
				y += sprint * dt;
				tp.UpdateAndPredict({ .timeSec = 30 * dt, .capY = y, .moveY = 1.0f }, q);
				const auto tr = MotionMatcher::Search(db, q, -1, 0, true);
				std::printf("  Sprint -> Run transition query -> %s (f=%u)\n", db.clips[tr.clipIndex].name.c_str(), tr.localFrame);
				Check(Contains(db.clips[tr.clipIndex].name, "Transition_Sprint_to_Run"),
					"Releasing Shift while running selects Transition_Sprint_to_Run");
			}

			// 7c. Run (4.25 m/s) -> toggle Walk mode -> selects Transition_Run_to_Walk:
			{
				TrajectoryPredictor tp;
				QueryFeatures q{};
				q.lFootLocal[0] = -0.10f; q.lFootLocal[1] =  0.20f; q.lFootLocal[2] = 0.13f;
				q.rFootLocal[0] =  0.10f; q.rFootLocal[1] = -0.20f; q.rFootLocal[2] = 0.15f;
				float y = 0.0f;
				for (int i = 0; i < 30; ++i) {
					y = static_cast<float>(4.25 * i * dt);
					tp.UpdateAndPredict({ .timeSec = i * dt, .capY = y, .moveY = 1.0f }, q);
				}
				y += 4.25f * dt;
				tp.UpdateAndPredict({ .timeSec = 30 * dt, .capY = y, .moveY = 1.0f, .walkMode = true }, q);
				const auto tr = MotionMatcher::Search(db, q, -1, 0, true);
				std::printf("  Run -> Walk transition query -> %s (f=%u)\n", db.clips[tr.clipIndex].name.c_str(), tr.localFrame);
				Check(Contains(db.clips[tr.clipIndex].name, "Transition_Run_to_Walk"),
					"Toggling Walk during jog selects Transition_Run_to_Walk");
			}

			// 7d. Stop trailing-foot settle: Run_Stop_F stays committed at f=55 (0 m/s settling) and hands
			//     off to Stand_Idle_Loop once settled (f=68), yet aborts immediately if W is pressed at f=55!
			{
				std::int32_t runStopIdx = -1;
				for (std::size_t i = 0; i < db.clips.size(); ++i) {
					if (Contains(db.clips[i].name, "Run_Stop_F_Lfoot")) {
						runStopIdx = static_cast<std::int32_t>(i);
						break;
					}
				}
				Check(runStopIdx >= 0, "Found Run_Stop_F_Lfoot in database");
				if (runStopIdx >= 0) {
					TrajectoryPredictor tp;
					QueryFeatures q{};
					for (int i = 0; i < 30; ++i) {
						tp.UpdateAndPredict({ .timeSec = i * dt }, q);
					}
					const auto& mf55 = db.frames[db.clips[static_cast<std::size_t>(runStopIdx)].startFrameIndex + 55];
					std::memcpy(q.lFootLocal, mf55.lFootLocal, sizeof(q.lFootLocal));
					std::memcpy(q.rFootLocal, mf55.rFootLocal, sizeof(q.rFootLocal));
					const auto hold55 = MotionMatcher::Search(db, q, runStopIdx, 55, false);
					Check(!hold55.switched && hold55.clipIndex == runStopIdx,
						"Run_Stop_F stays committed at f=55 during trailing-foot settle (0 m/s)");

					const auto& mf68 = db.frames[db.clips[static_cast<std::size_t>(runStopIdx)].startFrameIndex + 68];
					std::memcpy(q.lFootLocal, mf68.lFootLocal, sizeof(q.lFootLocal));
					std::memcpy(q.rFootLocal, mf68.rFootLocal, sizeof(q.rFootLocal));
					const auto settled68 = MotionMatcher::Search(db, q, runStopIdx, 68, false);
					std::printf("  Run_Stop settle f=68 -> %s (switched=%d)\n",
						db.clips[settled68.clipIndex].name.c_str(), settled68.switched ? 1 : 0);
					Check(Contains(db.clips[settled68.clipIndex].name, "Stand_Idle"),
						"Run_Stop_F transitions cleanly to Stand_Idle_Loop once settled (f=68)");

					// Press W during settle (f=55) -> must immediately abort Stop into a moving Start clip!
					tp.UpdateAndPredict({ .timeSec = 30 * dt, .moveY = 1.0f }, q);
					const auto abort55 = MotionMatcher::Search(db, q, runStopIdx, 55, true);
					Check(abort55.switched && !db.clips[abort55.clipIndex].isStop,
						"Pressing W during Stop settle immediately aborts Stop into Start/Run");
				}
			}

			// 7e. Sustained sprint stability: while Starfield is still sprinting (sprintHeld=true),
			//     a speed dip (e.g. curves, slopes, obstacle grazing dipping 6.35 -> 3.9 -> 6.35 m/s)
			//     must stay 100% locked in Sprint_Loop_F (0 dropouts into Run_Loop_F or Transition ping-pong!).
			{
				TrajectoryPredictor tp;
				QueryFeatures q{};
				float y = 0.0f;
				for (int i = 0; i < 30; ++i) {
					y += 6.35f * dt;
					tp.UpdateAndPredict({ .timeSec = i * dt, .capY = y, .moveY = 1.0f, .sprintHeld = true }, q);
				}
				const auto initSpr = MotionMatcher::Search(db, q, -1, 0, true);
				std::int32_t curC = initSpr.clipIndex;
				float curT = static_cast<float>(initSpr.localFrame) / db.clips[curC].fps;
				Check(Contains(db.clips[curC].name, "Sprint_Loop"), "Steady 6.35 m/s sprint enters Sprint_Loop_F");

				int dropouts = 0;
				for (int step = 0; step < 90; ++step) {
					// Dip speed smoothly down to 3.9 m/s and back to 6.35 m/s while Starfield sprint stays active.
					const float phase = static_cast<float>(step) / 90.0f;
					const float spd = 6.35f - 2.45f * std::sin(phase * 3.14159265f);
					y += spd * dt;
					const auto& clip = db.clips[curC];
					curT = clip.isLoop ? std::fmod(curT + dt, clip.DurationSec()) : std::min(clip.DurationSec(), curT + dt);
					const int cf = std::clamp<int>(static_cast<int>(std::lround(curT * clip.fps)), 0, static_cast<int>(clip.frameCount) - 1);
					const auto& mf = db.frames[clip.startFrameIndex + cf];
					std::memcpy(q.lFootLocal, mf.lFootLocal, sizeof(q.lFootLocal));
					std::memcpy(q.rFootLocal, mf.rFootLocal, sizeof(q.rFootLocal));
					std::memcpy(q.lFootVel, mf.lFootVel, sizeof(q.lFootVel));
					std::memcpy(q.rFootVel, mf.rFootVel, sizeof(q.rFootVel));
					std::memcpy(q.hipsVel, mf.hipsVel, sizeof(q.hipsVel));
					tp.UpdateAndPredict({ .timeSec = (30 + step) * dt, .capY = y, .moveY = 1.0f, .sprintHeld = true }, q);
					if (step % 5 == 0) {
						const auto m = MotionMatcher::Search(db, q, curC, cf, false);
						if (m.switched) {
							++dropouts;
							std::fprintf(stderr, "  UNEXPECTED sprint dropout @ step=%d (spd=%.2f): %s -> %s\n",
								step, spd, db.clips[curC].name.c_str(), db.clips[m.clipIndex].name.c_str());
							curC = m.clipIndex;
							curT = static_cast<float>(m.localFrame) / db.clips[curC].fps;
						}
					}
				}
				std::printf("  Sprint w/ 6.35->3.9->6.35 m/s dip: dropouts=%d clip=%s\n",
					dropouts, db.clips[curC].name.c_str());
				Check(dropouts == 0, "Sprinting never drops out of Sprint_Loop_F during curve/slope speed dips");
			}

			// 7f. Slopes keep the level loops. The feet follow the ground instead.
			{
				auto querySlope = [&](float spd, bool sprint, bool walk, std::int8_t slopeState) {
					TrajectoryPredictor tp;
					QueryFeatures q{};
					q.lFootLocal[0] = -0.10f; q.lFootLocal[1] =  0.20f; q.lFootLocal[2] = 0.14f;
					q.rFootLocal[0] =  0.10f; q.rFootLocal[1] = -0.20f; q.rFootLocal[2] = 0.14f;
					float y = 0.0f;
					for (int i = 0; i < 30; ++i) {
						y += spd * dt;
						tp.UpdateAndPredict({ .timeSec = i * dt, .capY = y, .moveY = 1.0f, .sprintHeld = sprint,
							.walkMode = walk }, q);
					}
					q.slopeState = slopeState;
					const auto res = MotionMatcher::Search(db, q, -1, 0, true);
					return db.clips[res.clipIndex].name;
				};

				for (const std::int8_t slope : { -1, 1 }) {
					Check(Contains(querySlope(1.65f, false, true, slope), "Relaxed_Walk_Loop"), "A walk on a slope plays the level loop");
					Check(Contains(querySlope(4.25f, false, false, slope), "Relaxed_Run_Loop"), "A jog on a slope plays the level loop");
					Check(Contains(querySlope(6.35f, true, false, slope), "Relaxed_Sprint_Loop"), "A sprint on a slope plays the level loop");
				}
			}

			// 7g. Closed-loop Sprint 90-deg right/left turns (keyboard overlap W->W+D->D, mouse-assisted turns,
			//     gamepad stick sweep, fast mouse flick, and negative weave/tap controls with real continuation
			//     hysteresis from Sprint_Loop_F):
			{
				bool allTurnDirsValid = true;
				for (const auto& c : db.clips) {
					if (c.isTurn && c.turnDir != -1 && c.turnDir != 1) {
						allTurnDirsValid = false;
					}
				}
				Check(allTurnDirsValid, "All moving Turn clips carry valid turnDir (-1 left / +1 right)");

				auto runSprintTurnSim = [&](auto&& inputFn, int steps, int& outTurnSwitches, bool& outHitTarget, const char* expectedTurn) {
					OSF::Locomotion::Movement::SmoothMover sm;
					TrajectoryPredictor tp;
					QueryFeatures q{};
					float x = 0.0f, y = 0.0f, h = 0.0f;
					sm.SyncFromActual(0.0f, 0.0f, 0.0f, 6.35f);
					for (int i = 0; i < 30; ++i) {
						const auto out = sm.Step(0.0f, 1.0f, true, false, 0.0f, h, dt);
						h = OSF::Locomotion::Movement::Wrap2Pi(h + out.yawVelRadS * dt);
						x += out.velX * dt; y += out.velY * dt;
						tp.UpdateAndPredict({ .timeSec = i * dt, .capX = x, .capY = y, .headingRad = h, .moveY = 1.0f,
							.sprintHeld = true }, q);
					}
					const auto init = MotionMatcher::Search(db, q, -1, 0, true);
					std::int32_t curC = init.clipIndex;
					float curT = static_cast<float>(init.localFrame) / db.clips[curC].fps;
					bool prevSust = false;
					outTurnSwitches = 0;
					outHitTarget = false;

					for (int step = 0; step < steps; ++step) {
						float mx = 0.0f, my = 1.0f, cam = 0.0f;
						inputFn(step, mx, my, cam);
						const auto out = sm.Step(mx, my, true, false, cam, h, dt);
						h = OSF::Locomotion::Movement::Wrap2Pi(h + out.yawVelRadS * dt);
						x += out.velX * dt; y += out.velY * dt;

						const auto& clip = db.clips[curC];
						curT = clip.isLoop ? std::fmod(curT + dt, clip.DurationSec()) : std::min(clip.DurationSec(), curT + dt);
						const int cf = std::clamp<int>(static_cast<int>(std::lround(curT * clip.fps)), 0, static_cast<int>(clip.frameCount) - 1);
						const auto& mf = db.frames[clip.startFrameIndex + cf];
						std::memcpy(q.lFootLocal, mf.lFootLocal, sizeof(q.lFootLocal));
						std::memcpy(q.rFootLocal, mf.rFootLocal, sizeof(q.rFootLocal));
						std::memcpy(q.lFootVel, mf.lFootVel, sizeof(q.lFootVel));
						std::memcpy(q.rFootVel, mf.rFootVel, sizeof(q.rFootVel));
						std::memcpy(q.hipsVel, mf.hipsVel, sizeof(q.hipsVel));
						tp.UpdateAndPredict({ .timeSec = (30 + step) * dt, .capX = x, .capY = y, .headingRad = h,
							.camYawRad = cam, .moveX = mx, .moveY = my, .sprintHeld = true,
							.inReversalHint = out.inReversalPivot }, q);

						const bool cut90Trig = q.sustainedCut90 && !prevSust;
						prevSust = q.sustainedCut90;
						if (cut90Trig || (step % 5 == 0)) {
							const auto m = MotionMatcher::Search(db, q, curC, cf, false);
							if (m.switched) {
								if (db.clips[m.clipIndex].isTurn) {
									++outTurnSwitches;
									if (expectedTurn && Contains(db.clips[m.clipIndex].name, expectedTurn)) {
										outHitTarget = true;
									}
								}
								curC = m.clipIndex;
								curT = static_cast<float>(m.localFrame) / db.clips[curC].fps;
							}
						}
					}
				};

				int sw = 0;
				bool hit = false;

				// W -> W+D (67ms keyboard finger overlap) -> D must fire Sprint_Turn_090_R cleanly!
				runSprintTurnSim([](int s, float& mx, float& my, float& cam) {
					cam = 0.0f;
					if (s < 4) { mx = 0.7071f; my = 0.7071f; }
					else { mx = 1.0f; my = 0.0f; }
				}, 45, sw, hit, "Sprint_Turn_090_R");
				Check(hit && sw == 1, "Sprint W->W+D(67ms)->D keyboard overlap triggers Sprint_Turn_090_R once");

				// W -> D while also turning camera +30 deg right must trigger Sprint_Turn_090_R with zero mid-turn variant hop!
				runSprintTurnSim([&](int s, float& mx, float& my, float& cam) {
					mx = 1.0f; my = 0.0f;
					cam = std::min(0.5236f, static_cast<float>(s) * dt * 3.49f);
				}, 45, sw, hit, "Sprint_Turn_090_R");
				Check(hit && sw == 1, "Sprint W->D + mouse right turn triggers Sprint_Turn_090_R without mid-turn variant hopping");

				// Gamepad left-stick sweep 0 -> -90 deg (left) over 100ms must fire Sprint_Turn_090_L!
				runSprintTurnSim([](int s, float& mx, float& my, float& cam) {
					cam = 0.0f;
					const float frac = std::min(1.0f, static_cast<float>(s + 1) / 6.0f);
					const float ang = frac * 1.5707963f;
					mx = -std::sin(ang);
					my = std::cos(ang);
				}, 45, sw, hit, "Sprint_Turn_090_L");
				Check(hit && sw == 1, "Sprint 100ms stick sweep left triggers Sprint_Turn_090_L once");

				// Fast 120ms 90-deg mouse flick right while holding W must fire Sprint_Turn_090_R!
				runSprintTurnSim([&](int s, float& mx, float& my, float& cam) {
					mx = 0.0f; my = 1.0f;
					cam = std::min(1.5707963f, static_cast<float>(s + 1) * dt * (1.5707963f / 0.12f));
				}, 45, sw, hit, "Sprint_Turn_090_R");
				Check(hit && sw == 1, "Sprint fast 120ms 90-deg mouse flick triggers Sprint_Turn_090_R");

				// Negative controls during Sprint: 240 deg/s S-weave, 50ms D tap, and W+D(200ms)->W+A(100ms)->W must stay in Sprint_Loop_F!
				runSprintTurnSim([&](int s, float& mx, float& my, float& cam) {
					mx = 0.0f; my = 1.0f;
					const float t = static_cast<float>(s + 1) * dt;
					cam = (s < 30) ? (-4.18879f * t) : (-4.18879f * 0.5f + 4.18879f * (t - 0.5f));
				}, 60, sw, hit, nullptr);
				Check(sw == 0, "Sprint 240 deg/s mouse S-weave stays locked in Sprint_Loop_F (0 turn switches)");

				runSprintTurnSim([](int s, float& mx, float& my, float& cam) {
					cam = 0.0f;
					if (s < 3) { mx = 1.0f; my = 0.0f; }
					else { mx = 0.0f; my = 1.0f; }
				}, 30, sw, hit, nullptr);
				Check(sw == 0, "Sprint brief 50ms D tap stays locked in Sprint_Loop_F (0 turn switches)");

				runSprintTurnSim([](int s, float& mx, float& my, float& cam) {
					cam = 0.0f;
					if (s < 12) { mx = 0.7071f; my = 0.7071f; }
					else if (s < 18) { mx = -0.7071f; my = 0.7071f; }
					else { mx = 0.0f; my = 1.0f; }
				}, 30, sw, hit, nullptr);
				Check(sw == 0, "Sprint W+D(200ms)->W+A(100ms)->W counter-tap stays locked in Sprint_Loop_F");
			}

			// 14. UE 5.8 GASP Idle Break scheduling (Stand + Crouch), matcher exclusion, & frame-0 movement interrupt:
			{
				IdleBreakScheduler sched;
				sched.Configure(db, 0x12345678u);
				Check(sched.StandBreakClipCount() == 12, "IdleBreakScheduler indexes all 12 Stand_Idle_Break clips");
				Check(sched.CrouchBreakClipCount() == 5, "IdleBreakScheduler indexes all 5 Crouch_Idle_Break clips");
				Check(sched.BreakClipCount() == 17, "IdleBreakScheduler tracks 17 total Idle_Break clips");

				// MotionMatcher must NEVER select an idle break clip directly during normal idle search.
				QueryFeatures idleQ{};
				const auto idleMatch = MotionMatcher::Search(db, idleQ, -1, 0, true);
				Check(!db.clips[idleMatch.clipIndex].isIdleBreak &&
				      Contains(db.clips[idleMatch.clipIndex].name, "Stand_Idle_Loop"),
					"MotionMatcher excludes Idle_Break clips and selects Stand_Idle_Loop");

				// Moving or non-zero speed must reset timer and never fire a break.
				std::int32_t outClip = -1;
				for (int s = 0; s < 1000; ++s) {
					Check(!sched.Tick(true, /*hasMoveInput=*/true, 0.0f, 1.0f / 60.0f, outClip),
						"IdleBreakScheduler never triggers while movement input is held");
				}
				Check(sched.IdleElapsedSec() == 0.0f, "Movement input resets idle-break elapsed timer");

				// Stationary in Stand_Idle_Loop must cycle all 12 distinct stand breaks with zero back-to-back repeats
				// at UE 5.8 GASP's brisk [3.0, 5.5]s cadence.
				std::vector<int> seen(db.clips.size(), 0);
				std::int32_t prevBreak = -1;
				int distinctInFirst12 = 0;
				bool backToBackRepeat = false;
				bool wrongStance = false;
				float minFireSec = 999.0f;
				float maxFireSec = 0.0f;

				for (int cycle = 0; cycle < 28; ++cycle) {
					float waited = 0.0f;
					bool fired = false;
					for (int step = 0; step < 600; ++step) {
						waited += 1.0f / 60.0f;
						if (sched.Tick(true, false, 0.0f, 1.0f / 60.0f, outClip, {}, /*isCrouching=*/false)) {
							fired = true;
							break;
						}
					}
					Check(fired && outClip >= 0 && db.clips[static_cast<std::size_t>(outClip)].isIdleBreak,
						"IdleBreakScheduler fires a valid Stand_Idle_Break clip within stationary cooldown");
					if (fired && outClip >= 0) {
						if (db.clips[static_cast<std::size_t>(outClip)].isCrouch) wrongStance = true;
						minFireSec = std::min(minFireSec, waited);
						maxFireSec = std::max(maxFireSec, waited);
						if (outClip == prevBreak) backToBackRepeat = true;
						prevBreak = outClip;
						if (cycle < 12 && seen[static_cast<std::size_t>(outClip)] == 0) {
							++distinctInFirst12;
						}
						++seen[static_cast<std::size_t>(outClip)];
					}
				}
				std::printf("  IdleBreaks (Stand): count=%zu, first12Distinct=%d, interval=[%.2f, %.2f]s, backToBack=%d\n",
					sched.StandBreakClipCount(), distinctInFirst12, minFireSec, maxFireSec, backToBackRepeat ? 1 : 0);
				Check(distinctInFirst12 == 12, "Shuffled bag plays all 12 distinct Stand_Idle_Break clips before repeating");
				Check(!backToBackRepeat, "Shuffled bag never plays the same Stand_Idle_Break clip twice in a row");
				Check(!wrongStance, "Standing idle breaks never select a Crouch_Idle_Break clip");
				Check(minFireSec >= 2.95f && maxFireSec <= 5.60f, "IdleBreak interval stays within UE 5.8 [3.0, 5.5]s cadence");

				// Stationary in Crouch_Idle_Loop must cycle all 5 distinct crouch breaks cleanly without mixing stand clips.
				std::vector<int> seenCrouch(db.clips.size(), 0);
				std::int32_t prevCrouchBreak = -1;
				int distinctCrouch = 0;
				bool crouchRepeat = false;
				bool crouchWrongStance = false;
				for (int cycle = 0; cycle < 12; ++cycle) {
					bool fired = false;
					for (int step = 0; step < 600; ++step) {
						if (sched.Tick(true, false, 0.0f, 1.0f / 60.0f, outClip, {}, /*isCrouching=*/true)) {
							fired = true;
							break;
						}
					}
					Check(fired && outClip >= 0 && db.clips[static_cast<std::size_t>(outClip)].isIdleBreak,
						"IdleBreakScheduler fires a valid Crouch_Idle_Break clip when crouched");
					if (fired && outClip >= 0) {
						if (!db.clips[static_cast<std::size_t>(outClip)].isCrouch) crouchWrongStance = true;
						if (outClip == prevCrouchBreak) crouchRepeat = true;
						prevCrouchBreak = outClip;
						if (cycle < 5 && seenCrouch[static_cast<std::size_t>(outClip)] == 0) {
							++distinctCrouch;
						}
						++seenCrouch[static_cast<std::size_t>(outClip)];
					}
				}
				std::printf("  IdleBreaks (Crouch): count=%zu, first5Distinct=%d, backToBack=%d\n",
					sched.CrouchBreakClipCount(), distinctCrouch, crouchRepeat ? 1 : 0);
				Check(distinctCrouch == 5, "Shuffled bag plays all 5 distinct Crouch_Idle_Break clips before repeating");
				Check(!crouchRepeat, "Shuffled bag never plays the same Crouch_Idle_Break clip twice in a row");
				Check(!crouchWrongStance, "Crouch idle breaks never select a Stand_Idle_Break clip");

				// Holding W mid-break past micro-tap debounce (33ms >= 25ms) switches immediately out of the break clip into Run_Start_F!
				TrajectoryPredictor tpBreak;
				QueryFeatures startQ{};
				for (int i = 0; i < 6; ++i) {
					tpBreak.UpdateAndPredict({ .timeSec = i * (1.0 / 60.0) }, startQ);
				}
				for (int i = 6; i < 8; ++i) {
					tpBreak.UpdateAndPredict({ .timeSec = i * (1.0 / 60.0), .moveY = 1.0f }, startQ);
				}
				const auto cancelMatch = MotionMatcher::Search(db, startQ, prevBreak, 40, /*forceImmediateSwitch=*/true);
				Check(cancelMatch.switched && !db.clips[cancelMatch.clipIndex].isIdleBreak &&
				      Contains(db.clips[cancelMatch.clipIndex].name, "Run_Start"),
					"Pressing W mid-Idle_Break immediately cancels into Run_Start");
			}

			// 15. Crouch / Sneak locomotion (Idle, Start, Loop, Stop, 90/180 Turns, SmoothMover speed cap,
			//     stance transitions, & strict standing/crouch isolation):
			{
				int crouchClipCount = 0;
				int stanceTransCount = 0;
				for (const auto& c : db.clips) {
					if (c.isCrouch) ++crouchClipCount;
					if (c.isStanceTransition) ++stanceTransCount;
				}
				Check(crouchClipCount == 28, "MotionDatabase flags 28 crouch clips (incl. 5 Crouch_Idle_Break + Stand_to_Crouch)");
				Check(stanceTransCount == 2, "MotionDatabase flags Stand_to_Crouch and Crouch_to_Stand stance transitions");

				// 15a. Crouched idle -> M_Neutral_Crouch_Idle_Loop (never Stand_Idle or stance transition).
				QueryFeatures cIdleQ{};
				cIdleQ.isCrouching = true;
				const auto cIdleM = MotionMatcher::Search(db, cIdleQ, -1, 0, true);
				Check(db.clips[cIdleM.clipIndex].isCrouch && !db.clips[cIdleM.clipIndex].isStanceTransition &&
				      Contains(db.clips[cIdleM.clipIndex].name, "Crouch_Idle_Loop"),
					"Crouched idle query selects M_Neutral_Crouch_Idle_Loop");

				// 15b. Crouch start from rest (intentional 33ms hold >= 25ms debounce) -> M_Relaxed_Crouch_Start_F.
				TrajectoryPredictor tpC;
				QueryFeatures cStartQ{};
				for (int i = 0; i < 6; ++i) {
					tpC.UpdateAndPredict({ .timeSec = i * (1.0 / 60.0), .isCrouching = true }, cStartQ);
				}
				for (int i = 6; i < 8; ++i) {
					tpC.UpdateAndPredict({ .timeSec = i * (1.0 / 60.0), .moveY = 1.0f, .isCrouching = true }, cStartQ);
				}
				const auto cStartM = MotionMatcher::Search(db, cStartQ, cIdleM.clipIndex, 0, true);
				Check(db.clips[cStartM.clipIndex].isCrouch && Contains(db.clips[cStartM.clipIndex].name, "Crouch_Start_F"),
					"Crouch start from rest selects M_Relaxed_Crouch_Start_F");

				// 15c. SmoothMover crouch speed cap (2.00 m/s even if sprintHeld=true) & steady Crouch_Loop_F match.
				OSF::Locomotion::Movement::SmoothMover smC;
				smC.Reset();
				float cx = 0.0f, cy = 0.0f;
				const float cDt = 1.0f / 60.0f;
				TrajectoryPredictor tpLoop;
				QueryFeatures cLoopQ{};
				for (int s = 0; s < 60; ++s) {
					const auto step = smC.Step(0.0f, 1.0f, /*sprintHeld=*/true, false, 0.0f, 0.0f, cDt, {}, /*crouchMode=*/true);
					cx += step.velX * cDt;
					cy += step.velY * cDt;
					tpLoop.UpdateAndPredict({ .timeSec = s * static_cast<double>(cDt), .capX = cx, .capY = cy,
						.moveY = 1.0f, .sprintHeld = true, .isCrouching = true }, cLoopQ);
				}
				Check(cLoopQ.actualSpeedXY > 1.90f && cLoopQ.actualSpeedXY < 2.05f,
					"SmoothMover caps crouching speed smoothly at ~2.00 m/s");
				const auto cLoopM = MotionMatcher::Search(db, cLoopQ, -1, 0, true);
				Check(db.clips[cLoopM.clipIndex].isCrouch && Contains(db.clips[cLoopM.clipIndex].name, "Crouch_Loop_F"),
					"Steady crouched travel selects M_Relaxed_Crouch_Loop_F");

				// 15d. Crouch stop -> M_Relaxed_Crouch_Stop_F, settling back to Crouch_Idle_Loop after f=96.
				QueryFeatures cStopQ = cLoopQ;
				cy += 2.0f * cDt;
				tpLoop.UpdateAndPredict({ .timeSec = 60 * static_cast<double>(cDt), .capX = cx, .capY = cy,
					.isCrouching = true }, cStopQ);
				const auto cStopM = MotionMatcher::Search(db, cStopQ, cLoopM.clipIndex, 30, true);
				Check(db.clips[cStopM.clipIndex].isCrouch && Contains(db.clips[cStopM.clipIndex].name, "Crouch_Stop_F"),
					"Releasing W while crouching selects M_Relaxed_Crouch_Stop_F");
				Check(cStopM.localFrame >= 52u && cStopM.localFrame < 72u,
					"Crouch_Stop_F enters at braking onset (f=52..71), skipping flat 1.69 m/s run-in");

				QueryFeatures cRestQ{};
				cRestQ.isCrouching = true;
				const auto cSettleM = MotionMatcher::Search(db, cRestQ, cStopM.clipIndex, 98, false);
				Check(cSettleM.switched && Contains(db.clips[cSettleM.clipIndex].name, "Crouch_Idle_Loop"),
					"Crouch_Stop_F hands off smoothly to M_Neutral_Crouch_Idle_Loop after f=96");

				// 15e. Crouch sustained 90-deg cut right -> M_Relaxed_Crouch_Turn_090_R.
				QueryFeatures cCutQ{};
				for (int s = 0; s < 8; ++s) {
					cy += 2.0f * cDt;
					tpLoop.UpdateAndPredict({ .timeSec = (61 + s) * static_cast<double>(cDt), .capX = cx, .capY = cy,
						.moveX = 1.0f, .isCrouching = true }, cCutQ);
				}
				Check(cCutQ.sustainedCut90, "Crouch sustained 90-deg cut latches sustainedCut90");
				const auto cCutM = MotionMatcher::Search(db, cCutQ, cLoopM.clipIndex, 30, false);
				Check(db.clips[cCutM.clipIndex].isCrouch && Contains(db.clips[cCutM.clipIndex].name, "Crouch_Turn_090_R"),
					"Crouch sustained right cut selects M_Relaxed_Crouch_Turn_090_R");
				const auto cCutMidM = MotionMatcher::Search(db, cCutQ, cCutM.clipIndex, 46, false);
				Check(!cCutMidM.switched || cCutMidM.clipIndex == cCutM.clipIndex ||
				      !Contains(db.clips[cCutMidM.clipIndex].name, "Crouch_Turn_090_R"),
					"Active Crouch_Turn_090_R does not hop to sibling same-direction variant across f=52 yaw peak");

				// 15f. Crouch 180-deg reversal -> M_Relaxed_Crouch_Turn_180.
				QueryFeatures cRevQ{};
				cy += 2.0f * cDt;
				tpLoop.UpdateAndPredict({ .timeSec = 70 * static_cast<double>(cDt), .capX = cx, .capY = cy, .moveY = -1.0f,
					.inReversalHint = true, .isCrouching = true }, cRevQ);
				const auto cRevM = MotionMatcher::Search(db, cRevQ, cLoopM.clipIndex, 30, true);
				Check(db.clips[cRevM.clipIndex].isCrouch && Contains(db.clips[cRevM.clipIndex].name, "Crouch_Turn_180"),
					"Crouch 180-deg reversal selects M_Relaxed_Crouch_Turn_180");

				std::printf("  Crouch: idle=%s start=%s loop=%s stop=%s cut90=%s rev180=%s\n",
					db.clips[cIdleM.clipIndex].name.c_str(),
					db.clips[cStartM.clipIndex].name.c_str(),
					db.clips[cLoopM.clipIndex].name.c_str(),
					db.clips[cStopM.clipIndex].name.c_str(),
					db.clips[cCutM.clipIndex].name.c_str(),
					db.clips[cRevM.clipIndex].name.c_str());
			}

			// 16. Sprint W->S 180-deg stop-turn foot-phase continuity, turn-sign alignment, & mid-turn
			//     IsSprinting dropout immunity across ALL 69 phases of Sprint_Loop_F:
			{
				std::int32_t sprintLoopIdx = -1;
				for (std::size_t i = 0; i < db.clips.size(); ++i) {
					if (db.clips[i].gait == ClipGait::kSprint && db.clips[i].isLoop) {
						sprintLoopIdx = static_cast<std::int32_t>(i);
						break;
					}
				}
				Check(sprintLoopIdx >= 0, "Located M_Relaxed_Sprint_Loop_F for 180-deg phase sweep");

				if (sprintLoopIdx >= 0) {
					const auto& sprClip = db.clips[static_cast<std::size_t>(sprintLoopIdx)];
					int lFootPicks = 0;
					int rFootPicks = 0;
					int wrongDir = 0;
					int nonSprint180 = 0;
					float maxFootJump = 0.0f;
					float sumMaxFootJump = 0.0f;

					for (std::uint32_t ph = 0; ph < sprClip.frameCount; ++ph) {
						OSF::Locomotion::Movement::SmoothMover sm;
						TrajectoryPredictor tp;
						QueryFeatures q{};
						float y = 0.0f;
						sm.SyncFromActual(0.0f, 0.0f, 0.0f, 6.35f);
						for (int i = 0; i < 30; ++i) {
							const auto step = sm.Step(0.0f, 1.0f, true, false, 0.0f, 0.0f, dt);
							y += step.velY * dt;
							tp.UpdateAndPredict({ .timeSec = i * static_cast<double>(dt), .capY = y, .moveY = 1.0f,
								.sprintHeld = true }, q);
						}
						const auto revStep = sm.Step(0.0f, -1.0f, true, false, 0.0f, 0.0f, dt);
						y += revStep.velY * dt;
						const auto& srcF = db.frames[sprClip.startFrameIndex + ph];
						std::memcpy(q.lFootLocal, srcF.lFootLocal, sizeof(q.lFootLocal));
						std::memcpy(q.rFootLocal, srcF.rFootLocal, sizeof(q.rFootLocal));
						std::memcpy(q.lFootVel, srcF.lFootVel, sizeof(q.lFootVel));
						std::memcpy(q.rFootVel, srcF.rFootVel, sizeof(q.rFootVel));
						std::memcpy(q.hipsVel, srcF.hipsVel, sizeof(q.hipsVel));
						tp.UpdateAndPredict({ .timeSec = 30 * static_cast<double>(dt), .capY = y, .moveY = -1.0f,
							.sprintHeld = true, .inReversalHint = revStep.inReversalPivot }, q);

						const auto m = MotionMatcher::Search(db, q, sprintLoopIdx, static_cast<std::int32_t>(ph), true);
						const auto& dstClip = db.clips[m.clipIndex];
						const auto& dstF = db.frames[m.globalFrame];
						if (!(dstClip.gait == ClipGait::kSprint && dstClip.isTurn && dstClip.isTurn180)) {
							++nonSprint180;
						}
						if (dstClip.turnDir != -1) {
							++wrongDir;
						}
						if (Contains(dstClip.name, "_Lfoot")) ++lFootPicks;
						if (Contains(dstClip.name, "_Rfoot")) ++rFootPicks;

						const float dL = std::sqrt(
							(dstF.lFootLocal[0] - srcF.lFootLocal[0]) * (dstF.lFootLocal[0] - srcF.lFootLocal[0]) +
							(dstF.lFootLocal[1] - srcF.lFootLocal[1]) * (dstF.lFootLocal[1] - srcF.lFootLocal[1]) +
							(dstF.lFootLocal[2] - srcF.lFootLocal[2]) * (dstF.lFootLocal[2] - srcF.lFootLocal[2]));
						const float dR = std::sqrt(
							(dstF.rFootLocal[0] - srcF.rFootLocal[0]) * (dstF.rFootLocal[0] - srcF.rFootLocal[0]) +
							(dstF.rFootLocal[1] - srcF.rFootLocal[1]) * (dstF.rFootLocal[1] - srcF.rFootLocal[1]) +
							(dstF.rFootLocal[2] - srcF.rFootLocal[2]) * (dstF.rFootLocal[2] - srcF.rFootLocal[2]));
						const float md = std::max(dL, dR);
						maxFootJump = std::max(maxFootJump, md);
						sumMaxFootJump += md;
					}
					const float avgFootJump = sumMaxFootJump / static_cast<float>(sprClip.frameCount);
					std::printf("  Sprint W->S 180 phase sweep (%u phases): Lfoot=%d Rfoot=%d wrongDir=%d maxJump=%.2fm avgJump=%.2fm\n",
						sprClip.frameCount, lFootPicks, rFootPicks, wrongDir, maxFootJump, avgFootJump);
					Check(nonSprint180 == 0, "All 69 Sprint_Loop_F phases enter Sprint_Turn_180 on W->S");
					Check(wrongDir == 0, "All 69 Sprint W->S reversals match SmoothMover turn direction");
					Check(lFootPicks >= 20 && rFootPicks >= 20, "Sprint W->S chooses both Lfoot and Rfoot variants according to stride phase");
					Check(avgFootJump < 0.35f && maxFootJump < 0.75f, "Sprint W->S foot jump stays tight with zero opposite-foot 1.0-1.4m snap");

					// 16b. Mid-turn sprint dropout (IsSprinting clears near 0 m/s apex):
					//      Sprint_Turn_180 must finish cleanly without mid-pivot snap to Run_Turn_180!
					OSF::Locomotion::Movement::SmoothMover sm;
					TrajectoryPredictor tp;
					QueryFeatures q{};
					float x = 0.0f, y = 0.0f, h = 0.0f;
					sm.SyncFromActual(0.0f, 0.0f, 0.0f, 6.35f);
					for (int i = 0; i < 30; ++i) {
						const auto step = sm.Step(0.0f, 1.0f, true, false, 0.0f, h, dt);
						h = OSF::Locomotion::Movement::Wrap2Pi(h + step.yawVelRadS * dt);
						x += step.velX * dt;
						y += step.velY * dt;
						tp.UpdateAndPredict({ .timeSec = i * static_cast<double>(dt), .capX = x, .capY = y,
							.headingRad = h, .moveY = 1.0f, .sprintHeld = true }, q);
					}
					const auto rev0 = sm.Step(0.0f, -1.0f, true, false, 0.0f, h, dt);
					h = OSF::Locomotion::Movement::Wrap2Pi(h + rev0.yawVelRadS * dt);
					x += rev0.velX * dt;
					y += rev0.velY * dt;
					const auto& mf0 = db.frames[sprClip.startFrameIndex + 15];
					std::memcpy(q.lFootLocal, mf0.lFootLocal, sizeof(q.lFootLocal));
					std::memcpy(q.rFootLocal, mf0.rFootLocal, sizeof(q.rFootLocal));
					std::memcpy(q.lFootVel, mf0.lFootVel, sizeof(q.lFootVel));
					std::memcpy(q.rFootVel, mf0.rFootVel, sizeof(q.rFootVel));
					std::memcpy(q.hipsVel, mf0.hipsVel, sizeof(q.hipsVel));
					tp.UpdateAndPredict({ .timeSec = 30 * static_cast<double>(dt), .capX = x, .capY = y, .headingRad = h,
						.moveY = -1.0f, .sprintHeld = true, .inReversalHint = rev0.inReversalPivot }, q);
					const auto enter180 = MotionMatcher::Search(db, q, sprintLoopIdx, 15, true);
					std::int32_t curC = enter180.clipIndex;
					float curT = static_cast<float>(enter180.localFrame) / db.clips[static_cast<std::size_t>(curC)].fps;
					int midPivotSwitches = 0;

					for (int step = 1; step <= 65; ++step) {
						const bool sprActive = (step < 12);  // Starfield clears IsSprinting near apex!
						const auto out = sm.Step(0.0f, -1.0f, sprActive, false, 0.0f, h, dt);
						h = OSF::Locomotion::Movement::Wrap2Pi(h + out.yawVelRadS * dt);
						x += out.velX * dt;
						y += out.velY * dt;
						const auto& clip = db.clips[static_cast<std::size_t>(curC)];
						curT = clip.isLoop ? std::fmod(curT + dt, clip.DurationSec()) : std::min(clip.DurationSec(), curT + dt);
						const int cf = std::clamp<int>(static_cast<int>(std::lround(curT * clip.fps)), 0, static_cast<int>(clip.frameCount) - 1);
						const auto& mf = db.frames[clip.startFrameIndex + cf];
						std::memcpy(q.lFootLocal, mf.lFootLocal, sizeof(q.lFootLocal));
						std::memcpy(q.rFootLocal, mf.rFootLocal, sizeof(q.rFootLocal));
						std::memcpy(q.lFootVel, mf.lFootVel, sizeof(q.lFootVel));
						std::memcpy(q.rFootVel, mf.rFootVel, sizeof(q.rFootVel));
						std::memcpy(q.hipsVel, mf.hipsVel, sizeof(q.hipsVel));
						tp.UpdateAndPredict({ .timeSec = (30 + step) * static_cast<double>(dt), .capX = x, .capY = y,
							.headingRad = h, .moveY = -1.0f, .sprintHeld = sprActive,
							.inReversalHint = out.inReversalPivot }, q);

						if (step % 5 == 0) {
							const auto m = MotionMatcher::Search(db, q, curC, cf, false);
							if (m.switched) {
								if (clip.gait == ClipGait::kSprint && clip.isTurn180 && cf <= 50) {
									++midPivotSwitches;
								}
								curC = m.clipIndex;
								curT = static_cast<float>(m.localFrame) / db.clips[static_cast<std::size_t>(curC)].fps;
							}
						}
					}
					std::printf("  Sprint W->S w/ apex IsSprinting drop: midPivotSwitches=%d endClip=%s\n",
						midPivotSwitches, db.clips[static_cast<std::size_t>(curC)].name.c_str());
					Check(midPivotSwitches == 0, "Sprint_Turn_180 finishes unbroken even if Starfield drops IsSprinting near 0 m/s apex");
					Check(Contains(db.clips[static_cast<std::size_t>(curC)].name, "Run_Loop"),
						"Sprint_Turn_180 with released sprint exits cleanly into Run_Loop_F");

					// 16c. Sprint 210-deg LEFT mouse sweep past 180 deg while holding W:
					//      Must pick Sprint_Turn_180_L at braking onset (f >= 21), stay unbroken,
					//      and keep SmoothMover turning LEFT the entire pivot (zero clip-vs-capsule fight!).
					{
						OSF::Locomotion::Movement::SmoothMover smM;
						TrajectoryPredictor tpM;
						QueryFeatures qM{};
						float xm = 0.0f, ym = 0.0f, hm = 0.0f;
						smM.SyncFromActual(0.0f, 0.0f, 0.0f, 6.01f);
						for (int i = 0; i < 30; ++i) {
							const auto st = smM.Step(0.0f, 1.0f, true, false, 0.0f, hm, dt);
							hm = OSF::Locomotion::Movement::Wrap2Pi(hm + st.yawVelRadS * dt);
							xm += st.velX * dt;
							ym += st.velY * dt;
							tpM.UpdateAndPredict({ .timeSec = i * static_cast<double>(dt), .capX = xm, .capY = ym,
								.headingRad = hm, .moveY = 1.0f, .sprintHeld = true }, qM);
						}
						std::int32_t curCM = sprintLoopIdx;
						float curTM = 15.0f / sprClip.fps;
						bool enteredLeft180 = false;
						std::uint16_t entryFrame = 0;
						int wrongDirDuring180 = 0;
						int midSw = 0;
						bool prevRev = false;

						for (int step = 0; step < 65; ++step) {
							const float t = static_cast<float>(step) * dt;
							const float cam = OSF::Locomotion::Movement::Wrap2Pi(
								-(210.0f * OSF::Locomotion::Movement::kPi / 180.0f) * std::min(1.0f, t / 0.14f));
							const auto out = smM.Step(0.0f, 1.0f, true, false, cam, hm, dt);
							if (enteredLeft180 && db.clips[static_cast<std::size_t>(curCM)].isTurn180 && out.yawVelRadS > 0.5f) {
								++wrongDirDuring180;
							}
							hm = OSF::Locomotion::Movement::Wrap2Pi(hm + out.yawVelRadS * dt);
							xm += out.velX * dt;
							ym += out.velY * dt;

							const auto& clip = db.clips[static_cast<std::size_t>(curCM)];
							curTM = clip.isLoop ? std::fmod(curTM + dt, clip.DurationSec()) : std::min(clip.DurationSec(), curTM + dt);
							const int cf = std::clamp<int>(static_cast<int>(std::lround(curTM * clip.fps)), 0, static_cast<int>(clip.frameCount) - 1);
							const auto& mf = db.frames[clip.startFrameIndex + cf];
							std::memcpy(qM.lFootLocal, mf.lFootLocal, sizeof(qM.lFootLocal));
							std::memcpy(qM.rFootLocal, mf.rFootLocal, sizeof(qM.rFootLocal));
							std::memcpy(qM.lFootVel, mf.lFootVel, sizeof(qM.lFootVel));
							std::memcpy(qM.rFootVel, mf.rFootVel, sizeof(qM.rFootVel));
							std::memcpy(qM.hipsVel, mf.hipsVel, sizeof(qM.hipsVel));
							tpM.UpdateAndPredict({ .timeSec = (30 + step) * static_cast<double>(dt), .capX = xm,
								.capY = ym, .headingRad = hm, .camYawRad = cam, .moveY = 1.0f, .sprintHeld = true,
								.inReversalHint = out.inReversalPivot }, qM);

							const bool effRev = out.inReversalPivot || qM.inReversal;
							const bool revTrig = effRev && !prevRev;
							prevRev = effRev;
							const bool locked180 = clip.isTurn && clip.isTurn180 && cf <= 50;
							if ((revTrig && !locked180) || (step % 5 == 0)) {
								const auto m = MotionMatcher::Search(db, qM, curCM, cf, revTrig && !locked180);
								if (m.switched) {
									if (clip.isTurn180 && cf <= 50) {
										++midSw;
									}
									curCM = m.clipIndex;
									curTM = static_cast<float>(m.localFrame) / db.clips[static_cast<std::size_t>(curCM)].fps;
									if (!enteredLeft180 && db.clips[static_cast<std::size_t>(curCM)].isTurn180 &&
									    db.clips[static_cast<std::size_t>(curCM)].turnDir == -1) {
										enteredLeft180 = true;
										entryFrame = m.localFrame;
									}
								}
							}
						}
						std::printf("  Sprint 210d LEFT mouse sweep matching: enteredLeft180=%d entryF=%u wrongDir=%d midSw=%d\n",
							enteredLeft180 ? 1 : 0, entryFrame, wrongDirDuring180, midSw);
						Check(enteredLeft180 && entryFrame >= 17u,
							"Sprint 210-deg LEFT mouse sweep enters Sprint_Turn_180_L in its entry window (f >= 17)");
						Check(wrongDirDuring180 == 0,
							"SmoothMover stays committed LEFT throughout locked Sprint_Turn_180_L clip");
						Check(midSw == 0,
							"Sprint 210-deg LEFT mouse sweep finishes Turn_180_L with zero mid-pivot switches");
					}

					// 17. TurnPhaseMatcher: diagonal-backwards 135-deg Sprint mouselook turn must
					//     phase-match clip speed onto the capsule's earlier diagonal apex AND scale
					//     authored 180-deg yaw down so OffsetRootBone never over-rotates past the camera!
					{
						std::int32_t sprR180Idx = -1;
						std::int32_t sprL180Idx = -1;
						for (std::size_t i = 0; i < db.clips.size(); ++i) {
							if (db.clips[i].name == "M_Relaxed_Sprint_Turn_180_R_Lfoot") sprR180Idx = static_cast<std::int32_t>(i);
							if (db.clips[i].name == "M_Relaxed_Sprint_Turn_180_L_Rfoot") sprL180Idx = static_cast<std::int32_t>(i);
						}
						Check(sprR180Idx >= 0 && sprL180Idx >= 0, "Located Sprint_Turn_180_R_Lfoot and L_Rfoot for TurnPhaseMatcher test");
						if (sprR180Idx >= 0 && sprL180Idx >= 0) {
							const auto& clipR = db.clips[static_cast<std::size_t>(sprR180Idx)];
							const auto& clipL = db.clips[static_cast<std::size_t>(sprL180Idx)];
							const auto apexR = TurnPhaseMatcher::ApexFrame(db, clipR);
							const auto apexL = TurnPhaseMatcher::ApexFrame(db, clipL);
							Check(apexR >= 30u && apexR <= 34u, "TurnPhaseMatcher locates Sprint_Turn_180_R_Lfoot braking apex (~f32)");
							Check(apexL >= 31u && apexL <= 35u, "TurnPhaseMatcher locates Sprint_Turn_180_L_Rfoot braking apex (~f33)");

							// Simulate 135-deg diagonal-backwards RIGHT mouselook flick while sprinting:
							OSF::Locomotion::Movement::SmoothMover smD;
							TurnPhaseMatcher tpm;
							OffsetRootBoneController orb;
							float hd = 0.0f;
							smD.SyncFromActual(0.0f, 0.0f, 0.0f, 6.20f);
							orb.SyncCapsuleHeading(0.0f);

							const float targetYaw = 135.0f * OSF::Locomotion::Movement::kPi / 180.0f;
							const float mocapScale = 5.85f / 6.35f;
							float clipTime = 24.0f / clipR.fps;
							float playRate = 1.0f;
							float maxOverRotDeg = 0.0f;
							float exitOffDeg = 0.0f;
							float minYawScale = 1.0f;
							bool  enteredRev = false;

							for (int step = 0; step < 55; ++step) {
								const float t = static_cast<float>(step) * dt;
								const float cam = targetYaw * std::min(1.0f, t / 0.12f);
								const auto out = smD.Step(0.0f, 1.0f, true, false, cam, hd, dt);
								hd = OSF::Locomotion::Movement::Wrap2Pi(hd + out.yawVelRadS * dt);
								if (out.inReversalPivot) enteredRev = true;
								if (!enteredRev) {
									orb.SyncCapsuleHeading(hd);
									continue;
								}

								clipTime = std::min(clipR.DurationSec(), clipTime + dt * playRate);
								const float preVisH = orb.VisualWorldHeading(hd);
								const float velDot = (out.speed > 0.25f)
									? std::clamp((out.velX * std::sin(cam) + out.velY * std::cos(cam)) / out.speed, -1.0f, 1.0f)
									: 1.0f;
								const float remDes = OSF::Locomotion::Movement::WrapPi(cam - preVisH);
								const auto tm = tpm.Update(db, sprR180Idx, clipR, clipTime, 52u,
									out.speed * mocapScale, velDot, remDes, dt);
								minYawScale = std::min(minYawScale, tm.yawScale);

								const float targetRate = tm.active ? tm.playRate : 1.0f;
								const float rateAlpha = 1.0f - std::exp(-0.69314718f * dt / 0.035f);
								playRate += (targetRate - playRate) * rateAlpha;

								const auto fIdx = static_cast<std::uint32_t>(std::clamp<int>(
									static_cast<int>(std::lround(clipTime * clipR.fps)),
									0, static_cast<int>(clipR.frameCount) - 1));
								const float yawCcw = db.frames[clipR.startFrameIndex + fIdx].rootYawRate * tm.yawScale;
								const float offCw = orb.Update(hd, yawCcw, playRate, OffsetRootMode::kAccumulate, true, dt);
								const float offDeg = offCw * (180.0f / OSF::Locomotion::Movement::kPi);
								maxOverRotDeg = std::max(maxOverRotDeg, offDeg);
								exitOffDeg = offDeg;
							}
							std::printf("  TurnPhaseMatcher 135d diag Sprint: apexR=f%u minYawScale=%.2f maxOverRot=%.1f deg exitOff=%.1f deg\n",
								apexR, minYawScale, maxOverRotDeg, exitOffDeg);
							Check(enteredRev, "135-deg diagonal Sprint flick engages reversal");
							Check(minYawScale < 0.78f, "TurnPhaseMatcher scales 180-deg clip yaw down for 135-deg diagonal turn");
							Check(maxOverRotDeg < 18.0f && std::abs(exitOffDeg) < 12.0f,
								"TurnPhaseMatcher eliminates +50 deg OffsetRootBone over-rotation on diagonal-backwards turns");

							// 18. Root-motion-coupled SmoothMover + real holstered.mmdb Sprint_Turn_180 & Sprint_Stop:
							//     Verify 1:1 speed lock across pre-apex braking, planted apex, and push-off!
							{
								OSF::Locomotion::Movement::SmoothMover smRm;
								TurnPhaseMatcher tpmRm;
								OffsetRootBoneController orbRm;
								float hdRm = 0.0f;
								smRm.SyncFromActual(0.0f, 0.0f, 0.0f, 6.20f);
								orbRm.SyncCapsuleHeading(0.0f);

								float ct = 24.0f / clipR.fps;
								float pr = 1.0f;
								bool  inRev = false;
								float sumGap = 0.0f;
								int   gapN = 0;
								float maxOverRm = 0.0f;
								TurnPhaseMatcher::Config rmCfg{};
								rmCfg.minRate = 0.90f;
								rmCfg.maxRate = 1.30f;

								for (int step = 0; step < 56; ++step) {
									const float t = static_cast<float>(step) * dt;
									const float cam = targetYaw * std::min(1.0f, t / 0.12f);
									OSF::Locomotion::Movement::RootMotionDrive rm{};
									if (inRev && (ct * clipR.fps) < 52.0f) {
										const auto f0 = static_cast<std::uint32_t>(std::clamp<int>(
											static_cast<int>(std::floor(ct * clipR.fps)), 0, static_cast<int>(clipR.frameCount) - 1));
										const auto f1 = std::min<std::uint32_t>(f0 + 1u, clipR.frameCount - 1u);
										const float fr = std::clamp(ct * clipR.fps - static_cast<float>(f0), 0.0f, 1.0f);
										const float rSpd = db.frames[clipR.startFrameIndex + f0].rootSpeedXY +
										                   (db.frames[clipR.startFrameIndex + f1].rootSpeedXY -
										                    db.frames[clipR.startFrameIndex + f0].rootSpeedXY) * fr;
										rm.mode = OSF::Locomotion::Movement::RootMotionMode::kTurn180;
										rm.speedMps = rSpd * pr;
										rm.postApex = (ct * clipR.fps) >= static_cast<float>(apexR);
									}
									const auto out = smRm.Step(0.0f, 1.0f, true, false, cam, hdRm, dt, {}, false, rm);
									hdRm = OSF::Locomotion::Movement::Wrap2Pi(hdRm + out.yawVelRadS * dt);
									if (out.inReversalPivot) inRev = true;
									if (!inRev) {
										orbRm.SyncCapsuleHeading(hdRm);
										continue;
									}
									ct = std::min(clipR.DurationSec(), ct + dt * pr);
									const float preVis = orbRm.VisualWorldHeading(hdRm);
									const float vDot = (out.speed > 0.25f)
										? std::clamp((out.velX * std::sin(cam) + out.velY * std::cos(cam)) / out.speed, -1.0f, 1.0f)
										: 1.0f;
									const auto tm = tpmRm.Update(db, sprR180Idx, clipR, ct, 52u,
										out.speed * mocapScale, vDot, OSF::Locomotion::Movement::WrapPi(cam - preVis), dt, rmCfg);
									const float tgtR = tm.active ? tm.playRate : 1.0f;
									pr += (tgtR - pr) * (1.0f - std::exp(-0.69314718f * dt / 0.045f));

									const auto fIdx = static_cast<std::uint32_t>(std::clamp<int>(
										static_cast<int>(std::lround(ct * clipR.fps)), 0, static_cast<int>(clipR.frameCount) - 1));
									const float cSpd = db.frames[clipR.startFrameIndex + fIdx].rootSpeedXY * pr;
									if (tm.active && ct * clipR.fps >= static_cast<float>(apexR) + 2.0f) {
										sumGap += std::abs(out.speed - cSpd);
										++gapN;
									}
									const float yawCcw = db.frames[clipR.startFrameIndex + fIdx].rootYawRate * tm.yawScale;
									const float offCw = orbRm.Update(hdRm, yawCcw, pr, OffsetRootMode::kAccumulate, true, dt);
									maxOverRm = std::max(maxOverRm, offCw * (180.0f / OSF::Locomotion::Movement::kPi));
								}
								const float avgGap = (gapN > 0) ? (sumGap / static_cast<float>(gapN)) : 99.0f;
								std::printf("  RootMotion-coupled 135d Sprint_Turn_180: avgPostApexGap=%.2f m/s maxOverRot=%.1f deg\n",
									avgGap, maxOverRm);
								Check(avgGap < 0.25f, "Root-motion-coupled Sprint_Turn_180 locks capsule speed to clip rootSpeed (< 0.25 m/s avg gap)");
								Check(maxOverRm < 12.0f, "Root-motion-coupled 135-deg Sprint_Turn_180 keeps OffsetRootBone free of over-rotation");
							}

							// 19. Root-motion yaw+speed coupling on late-whip M_Relaxed_Sprint_Turn_180_L_Lfoot:
							//     Clip turns only +7 deg by f=36 then whips +160 deg (+450 deg/s) during f=40..54.
							//     Coupling yawRateCw into SmoothMover must keep OffsetRootBone yaw near 0 deg
							//     throughout (no 77-deg wall slam and no +75-deg post-apex over-rotation!).
							{
								std::int32_t sprLIdx2 = -1;
								for (std::size_t c = 0; c < db.clips.size(); ++c) {
									if (db.clips[c].name == "M_Relaxed_Sprint_Turn_180_L_Lfoot") {
										sprLIdx2 = static_cast<std::int32_t>(c);
										break;
									}
								}
								Check(sprLIdx2 >= 0, "Database contains M_Relaxed_Sprint_Turn_180_L_Lfoot");
								if (sprLIdx2 >= 0) {
									const auto& clipL2 = db.clips[static_cast<std::size_t>(sprLIdx2)];
									const std::uint32_t apexL2 = TurnPhaseMatcher::ApexFrame(db, clipL2);
									OSF::Locomotion::Movement::SmoothMover smYaw;
									TurnPhaseMatcher tpmYaw;
									OffsetRootBoneController orbYaw;
									float hdYaw = 0.0f;
									smYaw.SyncFromActual(0.0f, 0.0f, 0.0f, 6.20f);
									orbYaw.SyncCapsuleHeading(0.0f);

									float ct = 20.0f / clipL2.fps;
									float pr = 1.0f;
									float lastYawScale = 1.0f;
									bool  inRev = false;
									float maxAbsOffDeg = 0.0f;
									float sumSpdGap = 0.0f;
									int   spdGapN = 0;
									TurnPhaseMatcher::Config rmCfg{};
									rmCfg.minRate = 0.90f;
									rmCfg.maxRate = 1.30f;

									for (int step = 0; step < 75; ++step) {
										OSF::Locomotion::Movement::RootMotionDrive rm{};
										if (inRev && (ct * clipL2.fps) < 54.0f) {
											const auto f0 = static_cast<std::uint32_t>(std::clamp<int>(
												static_cast<int>(std::floor(ct * clipL2.fps)), 0, static_cast<int>(clipL2.frameCount) - 1));
											const auto f1 = std::min<std::uint32_t>(f0 + 1u, clipL2.frameCount - 1u);
											const float fr = std::clamp(ct * clipL2.fps - static_cast<float>(f0), 0.0f, 1.0f);
											const auto& m0 = db.frames[clipL2.startFrameIndex + f0];
											const auto& m1 = db.frames[clipL2.startFrameIndex + f1];
											const float rSpd = m0.rootSpeedXY + (m1.rootSpeedXY - m0.rootSpeedXY) * fr;
											const float rYrCcw = m0.rootYawRate + (m1.rootYawRate - m0.rootYawRate) * fr;
											const float remYaw = std::abs(TurnPhaseMatcher::RemainingYawCcw(db, clipL2, ct));
											rm.mode = OSF::Locomotion::Movement::RootMotionMode::kTurn180;
											rm.speedMps = rSpd * pr;
											rm.postApex = (ct * clipL2.fps) >= static_cast<float>(apexL2);
											rm.yawRateCw = -(rYrCcw * lastYawScale) * pr;
											rm.hasYawRate = (remYaw >= 0.08f);
										}
										// Reverse straight backward (W -> S, commits LEFT via default m_turnSign=-1).
										const auto out = smYaw.Step(0.0f, -1.0f, true, false, 0.0f, hdYaw, dt, {}, false, rm);
										hdYaw = OSF::Locomotion::Movement::Wrap2Pi(hdYaw + out.yawVelRadS * dt);
										if (out.inReversalPivot) inRev = true;
										if (!inRev) {
											orbYaw.SyncCapsuleHeading(hdYaw);
											continue;
										}
										ct = std::min(clipL2.DurationSec(), ct + dt * pr);
										const float preVis = orbYaw.VisualWorldHeading(hdYaw);
										const float vDot = (out.speed > 0.25f)
											? std::clamp(-out.velY / out.speed, -1.0f, 1.0f)
											: 1.0f;
										const auto tm = tpmYaw.Update(db, sprLIdx2, clipL2, ct, 54u,
											out.speed * mocapScale, vDot,
											OSF::Locomotion::Movement::WrapPi(OSF::Locomotion::Movement::kPi - preVis), dt, rmCfg);
										lastYawScale = tm.yawScale;
										const float tgtR = tm.active ? tm.playRate : 1.0f;
										pr += (tgtR - pr) * (1.0f - std::exp(-0.69314718f * dt / 0.045f));

										const auto fIdx = static_cast<std::uint32_t>(std::clamp<int>(
											static_cast<int>(std::lround(ct * clipL2.fps)), 0, static_cast<int>(clipL2.frameCount) - 1));
										const float cSpd = db.frames[clipL2.startFrameIndex + fIdx].rootSpeedXY * pr;
										if (tm.active && (ct * clipL2.fps) >= static_cast<float>(apexL2) + 2.0f) {
											sumSpdGap += std::abs(out.speed - cSpd);
											++spdGapN;
										}
										const float yawCcw = db.frames[clipL2.startFrameIndex + fIdx].rootYawRate * tm.yawScale;
										const float offCw = orbYaw.Update(hdYaw, yawCcw, pr, OffsetRootMode::kAccumulate, true, dt);
										maxAbsOffDeg = std::max(maxAbsOffDeg, std::abs(offCw) * (180.0f / OSF::Locomotion::Movement::kPi));
									}
									const float avgSpdGap = (spdGapN > 0) ? (sumSpdGap / static_cast<float>(spdGapN)) : 99.0f;
									const float finalErrDeg = std::abs(OSF::Locomotion::Movement::WrapPi(
										OSF::Locomotion::Movement::kPi - hdYaw)) * (180.0f / OSF::Locomotion::Movement::kPi);
									std::printf("  RootMotion yaw+spd Sprint_Turn_180_L_Lfoot: maxOffYaw=%.1f deg avgPostGap=%.2f m/s finalErr=%.1f deg\n",
										maxAbsOffDeg, avgSpdGap, finalErrDeg);
									Check(maxAbsOffDeg < 12.0f, "Root-motion yaw coupling keeps OffsetRootBone yaw < 12 deg across late-whip Sprint_Turn_180_L_Lfoot");
									Check(avgSpdGap < 0.25f, "Root-motion yaw coupling locks Sprint_Turn_180_L_Lfoot push-off speed within 0.25 m/s");
									Check(finalErrDeg < 10.0f, "Root-motion yaw coupling finishes cleanly aligned to 180 deg");
								}
							}

							// 20. Stale pre-reversal LEFT tap (-43 deg) -> 4-frame key gap -> RIGHT (+134 deg) reversal:
							//     TrajectoryPredictor + MotionMatcher must NEVER pick a Left (_L_) Turn_180 clip!
							{
								OSF::Locomotion::Movement::SmoothMover smDir;
								TrajectoryPredictor tpDir;
								QueryFeatures qDir{};
								float xD = 0.0f, yD = 0.0f, hD = 0.0f;
								smDir.SyncFromActual(0.0f, 0.0f, 0.0f, 4.0f);
								double tNow = 0.0;
								// 15 frames steady jog +Y
								for (int i = 0; i < 15; ++i) {
									const auto o = smDir.Step(0.0f, 1.0f, false, false, 0.0f, hD, dt);
									hD = OSF::Locomotion::Movement::Wrap2Pi(hD + o.yawVelRadS * dt);
									xD += o.velX * dt; yD += o.velY * dt; tNow += dt;
									tpDir.UpdateAndPredict({ .timeSec = tNow, .capX = xD, .capY = yD, .headingRad = hD,
										.moveY = 1.0f, .inReversalHint = o.inReversalPivot,
										.committedTurnSign = o.committedTurnSign }, qDir);
								}
								// 2 frames brief LEFT tap (-43 deg)
								for (int i = 0; i < 2; ++i) {
									const auto o = smDir.Step(-0.682f, 0.731f, false, false, 0.0f, hD, dt);
									hD = OSF::Locomotion::Movement::Wrap2Pi(hD + o.yawVelRadS * dt);
									xD += o.velX * dt; yD += o.velY * dt; tNow += dt;
									tpDir.UpdateAndPredict({ .timeSec = tNow, .capX = xD, .capY = yD, .headingRad = hD,
										.moveX = -0.682f, .moveY = 0.731f, .inReversalHint = o.inReversalPivot,
										.committedTurnSign = o.committedTurnSign }, qDir);
								}
								// 4 frames key-transition release gap
								for (int i = 0; i < 4; ++i) {
									const auto o = smDir.Step(0.0f, 0.0f, false, false, 0.0f, hD, dt);
									hD = OSF::Locomotion::Movement::Wrap2Pi(hD + o.yawVelRadS * dt);
									xD += o.velX * dt; yD += o.velY * dt; tNow += dt;
									tpDir.UpdateAndPredict({ .timeSec = tNow, .capX = xD, .capY = yD, .headingRad = hD,
										.inReversalHint = o.inReversalPivot,
										.committedTurnSign = o.committedTurnSign }, qDir);
								}
								// Frame 0 of RIGHT (+134 deg) reversal!
								const float angR = 134.0f * OSF::Locomotion::Movement::kPi / 180.0f;
								const float mxR = std::sin(angR), myR = std::cos(angR);
								const auto oRev = smDir.Step(mxR, myR, false, false, 0.0f, hD, dt);
								hD = OSF::Locomotion::Movement::Wrap2Pi(hD + oRev.yawVelRadS * dt);
								xD += oRev.velX * dt; yD += oRev.velY * dt; tNow += dt;
								tpDir.UpdateAndPredict({ .timeSec = tNow, .capX = xD, .capY = yD, .headingRad = hD,
									.moveX = mxR, .moveY = myR, .inReversalHint = oRev.inReversalPivot,
									.committedTurnSign = oRev.committedTurnSign }, qDir);
								const auto mRev = MotionMatcher::Search(db, qDir, -1, 0, true);
								const auto& picked = db.clips[static_cast<std::size_t>(mRev.clipIndex)];
								std::printf("  Stale -43d tap -> +134d RIGHT reversal: turnDirHint=%+d picked=%s (turnDir=%+d)\n",
									static_cast<int>(qDir.turnDirHint), picked.name.c_str(), static_cast<int>(picked.turnDir));
								Check(oRev.inReversalPivot && oRev.committedTurnSign > 0.5f,
									"SmoothMover commits RIGHT (+1) on +134 deg reversal after stale -43 deg tap");
								Check(qDir.turnDirHint == 1,
									"TrajectoryPredictor adopts RIGHT (+1) turnDirHint on frame 0 of reversal");
								Check(picked.isTurn && picked.isTurn180 && picked.turnDir == 1,
									"MotionMatcher hard-gates Turn_180 to RIGHT (_R_) clip (zero opposite-spin pick)");
							}

							// 21. Abrupt 240-deg back-diagonal mouse flick while jogging (093639.csv Turn 1 & Turn 5 regression):
							//     SmoothMover + TurnPhaseMatcher + Run_Turn_L_180_Lfoot must scale up yawRate smoothly
							//     so the player NEVER runs backwards at 3.5 m/s or stalls past 180 deg!
							{
								std::int32_t runL180Idx = -1;
								for (std::size_t c = 0; c < db.clips.size(); ++c) {
									if (db.clips[c].name == "M_Relaxed_Run_Turn_L_180_Lfoot") {
										runL180Idx = static_cast<std::int32_t>(c);
										break;
									}
								}
								Check(runL180Idx >= 0, "Database contains M_Relaxed_Run_Turn_L_180_Lfoot");
								if (runL180Idx >= 0) {
									const auto& clipRL = db.clips[static_cast<std::size_t>(runL180Idx)];
									const std::uint32_t apexRL = TurnPhaseMatcher::ApexFrame(db, clipRL);
									OSF::Locomotion::Movement::SmoothMover sm240;
									TurnPhaseMatcher tpm240;
									OffsetRootBoneController orb240;
									float hd240 = 0.0f;
									sm240.SyncFromActual(0.0f, 0.0f, 0.0f, 4.10f);
									orb240.SyncCapsuleHeading(0.0f);

									const float target240 = -240.0f * OSF::Locomotion::Movement::kPi / 180.0f;
									float ct240 = 28.0f / clipRL.fps;
									float pr240 = 1.0f;
									float lastYs240 = 1.0f;
									bool  inRev240 = false;
									float peakYs240 = 1.0f;
									float maxHighSpdErrDeg = 0.0f;
									TurnPhaseMatcher::Config rmCfg240{};
									rmCfg240.minRate = 0.90f;
									rmCfg240.maxRate = 1.30f;

									for (int step = 0; step < 75; ++step) {
										const float t = static_cast<float>(step) * dt;
										const float cam = OSF::Locomotion::Movement::Wrap2Pi(
											target240 * std::min(1.0f, t / 0.16f));
										OSF::Locomotion::Movement::RootMotionDrive rm{};
										if (inRev240 && (ct240 * clipRL.fps) < 54.0f) {
											const auto f0 = static_cast<std::uint32_t>(std::clamp<int>(
												static_cast<int>(std::floor(ct240 * clipRL.fps)), 0, static_cast<int>(clipRL.frameCount) - 1));
											const auto f1 = std::min<std::uint32_t>(f0 + 1u, clipRL.frameCount - 1u);
											const float fr = std::clamp(ct240 * clipRL.fps - static_cast<float>(f0), 0.0f, 1.0f);
											const auto& m0 = db.frames[clipRL.startFrameIndex + f0];
											const auto& m1 = db.frames[clipRL.startFrameIndex + f1];
											const float rSpd = m0.rootSpeedXY + (m1.rootSpeedXY - m0.rootSpeedXY) * fr;
											const float rYrCcw = m0.rootYawRate + (m1.rootYawRate - m0.rootYawRate) * fr;
											const float remYaw = std::abs(TurnPhaseMatcher::RemainingYawCcw(db, clipRL, ct240));
											rm.mode = OSF::Locomotion::Movement::RootMotionMode::kTurn180;
											rm.speedMps = rSpd * pr240;
											rm.postApex = (ct240 * clipRL.fps) >= static_cast<float>(apexRL);
											rm.yawRateCw = -(rYrCcw * lastYs240) * pr240;
											rm.hasYawRate = (remYaw >= 0.08f);
										}
										const auto out = sm240.Step(0.0f, 1.0f, false, false, cam, hd240, dt, {}, false, rm);
										hd240 = OSF::Locomotion::Movement::Wrap2Pi(hd240 + out.yawVelRadS * dt);
										if (out.inReversalPivot) inRev240 = true;
										if (!inRev240) {
											orb240.SyncCapsuleHeading(hd240);
											continue;
										}
										ct240 = std::min(clipRL.DurationSec(), ct240 + dt * pr240);
										const float preVis = orb240.VisualWorldHeading(hd240);
										const float vDot = (out.speed > 0.25f)
											? std::clamp((out.velX * std::sin(cam) + out.velY * std::cos(cam)) / out.speed, -1.0f, 1.0f)
											: 1.0f;
										const auto tm = tpm240.Update(db, runL180Idx, clipRL, ct240, 54u,
											out.speed * (3.75f / 4.25f), vDot,
											OSF::Locomotion::Movement::WrapPi(cam - preVis), dt, rmCfg240);
										lastYs240 = tm.yawScale;
										peakYs240 = std::max(peakYs240, tm.yawScale);
										const float tgtR = tm.active ? tm.playRate : 1.0f;
										pr240 += (tgtR - pr240) * (1.0f - std::exp(-0.69314718f * dt / 0.045f));

										const auto fIdx = static_cast<std::uint32_t>(std::clamp<int>(
											static_cast<int>(std::lround(ct240 * clipRL.fps)), 0, static_cast<int>(clipRL.frameCount) - 1));
										(void)orb240.Update(hd240, db.frames[clipRL.startFrameIndex + fIdx].rootYawRate * tm.yawScale,
											pr240, OffsetRootMode::kAccumulate, true, dt);
										if (step >= 25 && out.speed > 2.8f) {
											const float velYaw = OSF::Locomotion::Movement::Wrap2Pi(std::atan2(out.velX, out.velY));
											const float errDeg = std::abs(OSF::Locomotion::Movement::WrapPi(velYaw - hd240)) *
											                     (180.0f / OSF::Locomotion::Movement::kPi);
											maxHighSpdErrDeg = std::max(maxHighSpdErrDeg, errDeg);
										}
									}
									const float finalErr240 = std::abs(OSF::Locomotion::Movement::WrapPi(
										OSF::Locomotion::Movement::Wrap2Pi(target240) - hd240)) * (180.0f / OSF::Locomotion::Movement::kPi);
									std::printf("  Abrupt 240d jog mouse flick: peakYawScale=%.2f maxHighSpdErr=%.1f deg finalErr=%.1f deg\n",
										peakYs240, maxHighSpdErrDeg, finalErr240);
									Check(peakYs240 > 1.20f, "TurnPhaseMatcher scales yawRate > 1.20x on 240-deg back-diagonal mouse flick");
									Check(maxHighSpdErrDeg < 80.0f, "240-deg back-diagonal flick never runs backwards at > 2.8 m/s");
									Check(finalErr240 < 12.0f, "240-deg back-diagonal flick finishes cleanly aligned to camera");
								}

								// 12f. Closed-loop rapid & medium A<->D alternating (regression for locomotion_20261208_095454.csv):
								//      - Rapid 0.35s A<->D wiggling from standstill/low speed must NEVER chain Run_Turn_180
								//        at low speed (< 1.75 m/s mocap), NEVER freeze heading while dh > 20 deg, and NEVER
								//        run backwards in a locked Turn_180 exit tail!
								//      - Medium 0.55s A<->D alternating (which DOES reach > 2.2 m/s and enters Run_Turn_180,
								//        then flips opposite mid-exit) must unlock cleanly with zero heading freezes and
								//        zero prolonged backwards-exit locks.
								auto runAltAD = [&](int flipPeriodSteps, int gapFrames, const char* label) {
									OSF::Locomotion::Movement::SmoothMover smAD;
									TrajectoryPredictor tpAD;
									TurnPhaseMatcher tpmAD;
									OffsetRootBoneController orbAD;
									QueryFeatures qAD{};
									qAD.lFootLocal[0] = -0.10f; qAD.lFootLocal[1] =  0.12f; qAD.lFootLocal[2] = 0.12f;
									qAD.rFootLocal[0] =  0.10f; qAD.rFootLocal[1] = -0.12f; qAD.rFootLocal[2] = 0.12f;

									float xAD = 0.0f, yAD = 0.0f, hAD = 0.0f;
									smAD.SyncFromActual(0.0f, 0.0f, 0.0f, 0.0f);
									orbAD.SyncCapsuleHeading(0.0f);
									// Use Smooth (UE 5.8 default) feel preset matching in-game capture.
									OSF::Locomotion::Movement::SmoothMover::Config smCfgAD{};
									smCfgAD.maxStartAccelMps2 = 6.2f;
									smCfgAD.maxExitAccelMps2 = 7.4f;
									smCfgAD.jogTurnRateRadS = 5.4f;
									smCfgAD.startTurnRateRadS = 7.2f;
									smCfgAD.exitTurnRateRadS = 7.0f;
									smCfgAD.yawGain = 6.2f;
									smCfgAD.yawSmoothHalfLifeSec = 0.045f;

									std::int32_t curC = -1;
									float curT = 0.0f;
									float playR = 1.0f;
									float lastYs = 1.0f;
									bool  prevEffRev = false;
									float prevMx = 0.0f;
									int   freezeRun = 0;
									int   maxFreezeRun = 0;
									int   lowSpdTurn180Entries = 0;
									int   alignedTurn180Entries = 0;
									int   backwardsRun = 0;
									int   maxBackwardsRun = 0;
									int   turn180Entries = 0;

									for (int step = 0; step < 240; ++step) {
										const int phase = step % flipPeriodSteps;
										const float mx = (step >= flipPeriodSteps && phase < gapFrames)
											? 0.0f
											: (((step / flipPeriodSteps) % 2 == 0) ? 1.0f : -1.0f);
										const bool inputFlipped = (step > 0 && mx != prevMx && std::abs(mx) > 0.5f);
										prevMx = mx;

										OSF::Locomotion::Movement::RootMotionDrive rm{};
										if (curC >= 0) {
											const auto& cRef = db.clips[static_cast<std::size_t>(curC)];
											if (cRef.isTurn && cRef.isTurn180 && (curT * cRef.fps) < 54.0f) {
												const auto apexF = TurnPhaseMatcher::ApexFrame(db, cRef);
												const auto f0 = static_cast<std::uint32_t>(std::clamp<int>(
													static_cast<int>(std::floor(curT * cRef.fps)), 0, static_cast<int>(cRef.frameCount) - 1));
												const auto f1 = std::min<std::uint32_t>(f0 + 1u, cRef.frameCount - 1u);
												const float fr = std::clamp(curT * cRef.fps - static_cast<float>(f0), 0.0f, 1.0f);
												const auto& m0 = db.frames[cRef.startFrameIndex + f0];
												const auto& m1 = db.frames[cRef.startFrameIndex + f1];
												const float rSpd = m0.rootSpeedXY + (m1.rootSpeedXY - m0.rootSpeedXY) * fr;
												const float rYrCcw = m0.rootYawRate + (m1.rootYawRate - m0.rootYawRate) * fr;
												const float remYaw = std::abs(TurnPhaseMatcher::RemainingYawCcw(db, cRef, curT));
												rm.mode = OSF::Locomotion::Movement::RootMotionMode::kTurn180;
												rm.speedMps = rSpd * playR;
												rm.postApex = (curT * cRef.fps) >= static_cast<float>(apexF);
												rm.yawRateCw = -(rYrCcw * lastYs) * playR;
												rm.hasYawRate = (remYaw >= 0.08f);
											}
										}

										const auto out = smAD.Step(mx, 0.0f, false, false, 0.0f, hAD, dt, smCfgAD, false, rm);
										hAD = OSF::Locomotion::Movement::Wrap2Pi(hAD + out.yawVelRadS * dt);
										xAD += out.velX * dt;
										yAD += out.velY * dt;

										if (std::abs(mx) > 0.5f) {
											const float desYaw = OSF::Locomotion::Movement::Wrap2Pi(std::atan2(mx, 0.0f));
											const float dhDeg = std::abs(OSF::Locomotion::Movement::WrapPi(desYaw - hAD)) *
											                    (180.0f / OSF::Locomotion::Movement::kPi);
											if (dhDeg > 20.0f && std::abs(out.yawVelRadS) < 0.10f) {
												++freezeRun;
												maxFreezeRun = std::max(maxFreezeRun, freezeRun);
											} else {
												freezeRun = 0;
											}
										} else {
											freezeRun = 0;
										}
										if (out.speed > 2.0f) {
											const float velYaw = OSF::Locomotion::Movement::Wrap2Pi(std::atan2(out.velX, out.velY));
											const float vhDeg = std::abs(OSF::Locomotion::Movement::WrapPi(velYaw - hAD)) *
											                    (180.0f / OSF::Locomotion::Movement::kPi);
											if (vhDeg > 135.0f) {
												++backwardsRun;
												maxBackwardsRun = std::max(maxBackwardsRun, backwardsRun);
											} else {
												backwardsRun = 0;
											}
										} else {
											backwardsRun = 0;
										}

										std::int32_t cf = 0;
										if (curC >= 0) {
											const auto& cRef = db.clips[static_cast<std::size_t>(curC)];
											curT = cRef.isLoop
												? std::fmod(curT + dt * playR, cRef.DurationSec())
												: std::min(cRef.DurationSec(), curT + dt * playR);
											cf = std::clamp<std::int32_t>(
												static_cast<std::int32_t>(std::lround(curT * cRef.fps)),
												0, static_cast<std::int32_t>(cRef.frameCount) - 1);
											const auto& mf = db.frames[cRef.startFrameIndex + cf];
											std::memcpy(qAD.lFootLocal, mf.lFootLocal, sizeof(qAD.lFootLocal));
											std::memcpy(qAD.rFootLocal, mf.rFootLocal, sizeof(qAD.rFootLocal));
											std::memcpy(qAD.lFootVel, mf.lFootVel, sizeof(qAD.lFootVel));
											std::memcpy(qAD.rFootVel, mf.rFootVel, sizeof(qAD.rFootVel));
											std::memcpy(qAD.hipsVel, mf.hipsVel, sizeof(qAD.hipsVel));
										}

										tpAD.UpdateAndPredict({ .timeSec = step * dt, .capX = xAD, .capY = yAD,
											.headingRad = hAD, .moveX = mx, .inReversalHint = out.inReversalPivot,
											.committedTurnSign = smAD.CommittedTurnSign() }, qAD);

										const bool curIsT180 = (curC >= 0) &&
											db.clips[static_cast<std::size_t>(curC)].isTurn &&
											db.clips[static_cast<std::size_t>(curC)].isTurn180;
										const bool t180Canc = curIsT180 && (std::abs(mx) > 0.5f) &&
											MotionMatcher::IsTurn180Cancelled(
												db.clips[static_cast<std::size_t>(curC)],
												qAD, static_cast<std::uint32_t>(std::max(0, cf)));
										const bool curCommitT180 = curIsT180 && (std::abs(mx) > 0.5f) && (cf <= 54) && !t180Canc;
										const bool effRev = out.inReversalPivot || qAD.inReversal;
										const bool revTrig = effRev && !prevEffRev;
										prevEffRev = effRev;
										const bool nearEnd = (curC >= 0) && !db.clips[static_cast<std::size_t>(curC)].isLoop &&
											(cf + 4 >= static_cast<std::int32_t>(db.clips[static_cast<std::size_t>(curC)].frameCount));
										const bool forceSw = (curC < 0) || nearEnd || t180Canc ||
											(!curCommitT180 && revTrig) ||
											(inputFlipped && effRev && !curCommitT180);

										if (std::abs(mx) > 0.5f && (forceSw || inputFlipped || (step % 5 == 0))) {
											const auto m = MotionMatcher::Search(db, qAD, curC, cf, forceSw);
											if (m.switched || curC < 0) {
												const auto& nc = db.clips[m.clipIndex];
												if (nc.isTurn && nc.isTurn180) {
													++turn180Entries;
													if (qAD.smoothedSpeedXY < 2.05f) {
														++lowSpdTurn180Entries;
													}
													if (qAD.turnAngleRad < 1.85f) {
														++alignedTurn180Entries;
													}
												}
												curC = m.clipIndex;
												curT = static_cast<float>(m.localFrame) / nc.fps;
												lastYs = 1.0f;
												playR = 1.0f;
												tpmAD.Reset();
											}
										}

										if (curC >= 0) {
											const auto& cRef = db.clips[static_cast<std::size_t>(curC)];
											if (cRef.isTurn && cRef.isTurn180 && std::abs(mx) > 0.5f) {
												const float desYaw = OSF::Locomotion::Movement::Wrap2Pi(std::atan2(mx, 0.0f));
												const float preVis = orbAD.VisualWorldHeading(hAD);
												const float vDot = (out.speed > 0.25f)
													? std::clamp((out.velX * std::sin(desYaw) + out.velY * std::cos(desYaw)) / out.speed, -1.0f, 1.0f)
													: 1.0f;
												TurnPhaseMatcher::Config rmCfgAD{};
												rmCfgAD.minRate = 0.90f;
												rmCfgAD.maxRate = 1.30f;
												const auto tm = tpmAD.Update(db, curC, cRef, curT, 54u,
													out.speed * (3.75f / 4.25f), vDot,
													OSF::Locomotion::Movement::WrapPi(desYaw - preVis), dt, rmCfgAD);
												lastYs = tm.yawScale;
												const float tgtR = tm.active ? tm.playRate : 1.0f;
												playR += (tgtR - playR) * (1.0f - std::exp(-0.69314718f * dt / 0.045f));
												const auto fIdx = static_cast<std::uint32_t>(std::clamp<int>(
													static_cast<int>(std::lround(curT * cRef.fps)), 0, static_cast<int>(cRef.frameCount) - 1));
												(void)orbAD.Update(hAD, db.frames[cRef.startFrameIndex + fIdx].rootYawRate * tm.yawScale,
													playR, OffsetRootMode::kAccumulate, true, dt);
											} else {
												lastYs = 1.0f;
												playR = 1.0f;
												(void)orbAD.Update(hAD, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false, dt);
											}
										}
									}

									std::printf("  A<->D alternating (%s, p=%d gap=%d): turn180=%d lowSpd=%d aligned=%d maxFreeze=%d maxBack=%d\n",
										label, flipPeriodSteps, gapFrames, turn180Entries, lowSpdTurn180Entries, alignedTurn180Entries, maxFreezeRun, maxBackwardsRun);
									Check(maxFreezeRun < 4, "A<->D alternating never freezes capsule heading while dh > 20 deg");
									Check(lowSpdTurn180Entries == 0, "A<->D alternating never enters Run_Turn_180 below 2.05 m/s mocap speed");
									Check(alignedTurn180Entries == 0, "A<->D alternating never enters Run_Turn_180 when velocity is already aligned");
									Check(maxBackwardsRun < 10, "A<->D alternating never locks running backwards > 135 deg at > 2 m/s");
								};
								runAltAD(21, 1, "rapid 0.35s Smooth");
								runAltAD(26, 2, "capture-like 0.43s Smooth");
								runAltAD(33, 1, "medium 0.55s Smooth");

								// 12g. Ultra-fast & fast A<->D spamming in place (regression for locomotion_20261208_123726.csv):
								//      - Rapid 80ms / 150ms A<->D tapping (capsule barely moves, mean speed ~0.25-0.80 m/s)
								//        must NEVER enter Run_Loop_F (or Sprint_Loop_F), must keep clip rootSpeed low & feet
								//        compact (avg footSep < 0.48m, zero full-stride skating!), AND dropping from 4.25 m/s
								//        Run_Loop_F into rapid A<->D spam must promptly exit Run_Loop_F into Start/Idle!
								//      - Steady straight / 90-deg / 180-deg starts must still avoid double-start hopping and
								//        hand off cleanly into Run_Loop_F once accelerated!
								auto runInPlaceSpamAD = [&](int holdFrames, int gapFrames, float initHeadingRad,
								                            float initVelX, const char* label) {
									OSF::Locomotion::Movement::SmoothMover smSp;
									TrajectoryPredictor tpSp;
									OffsetRootBoneController orbSp;
									QueryFeatures qSp{};
									qSp.lFootLocal[0] = -0.17f; qSp.lFootLocal[1] =  0.01f; qSp.lFootLocal[2] = 0.12f;
									qSp.rFootLocal[0] =  0.16f; qSp.rFootLocal[1] = -0.09f; qSp.rFootLocal[2] = 0.12f;

									float xSp = 0.0f, ySp = 0.0f, hSp = initHeadingRad;
									smSp.SyncFromActual(0.0f, 0.0f, initVelX, 0.0f);
									orbSp.SyncCapsuleHeading(hSp);
									OSF::Locomotion::Movement::SmoothMover::Config smCfgSp{};
									smCfgSp.accelRate = 4.3f;
									smCfgSp.maxStartAccelMps2 = 7.8f;
									smCfgSp.maxExitAccelMps2 = 9.0f;
									smCfgSp.lateralFrictionRate = 5.8f;
									smCfgSp.maxLateralDecelMps2 = 12.0f;
									smCfgSp.jogTurnRateRadS = 4.5f;
									smCfgSp.startTurnRateRadS = 5.6f;
									smCfgSp.yawGain = 6.0f;
									smCfgSp.yawSmoothHalfLifeSec = 0.048f;

									TrajectoryPredictor::Config tpCfgSp{};
									tpCfgSp.mover = smCfgSp;

									std::int32_t curC = -1;
									float curT = 0.0f;
									float playR = 1.0f;
									float prevMx = 0.0f;
									int   runLoopFrames = 0;
									int   lateRunLoopFrames = 0;
									int   invalidMatchCount = 0;
									float sumClipSpd = 0.0f;
									float sumFootSep = 0.0f;
									float maxCapSpd = 0.0f;
									const int period = holdFrames + gapFrames;

									if (initVelX > 2.5f) {
										// Pre-seed steady Run_Loop_F before spam begins.
										for (std::size_t c = 0; c < db.clips.size(); ++c) {
											if (db.clips[c].gait == ClipGait::kRunLoop && db.clips[c].slopeDir == 0) {
												curC = static_cast<std::int32_t>(c);
												break;
											}
										}
									}

									for (int step = 0; step < 240; ++step) {
										const int ph = step % period;
										const float mx = (ph < holdFrames)
											? (((step / period) % 2 == 0) ? -1.0f : 1.0f)
											: 0.0f;
										const bool inputChanged = (step > 0 && mx != prevMx);
										prevMx = mx;

										const auto out = smSp.Step(mx, 0.0f, false, false, 1.015f, hSp, dt, smCfgSp);
										hSp = OSF::Locomotion::Movement::Wrap2Pi(hSp + out.yawVelRadS * dt);
										xSp += out.velX * dt;
										ySp += out.velY * dt;
										maxCapSpd = std::max(maxCapSpd, out.speed);

										std::int32_t cf = 0;
										float clipSpd = 0.0f;
										float clipYawCcw = 0.0f;
										if (curC >= 0) {
											const auto& cRef = db.clips[static_cast<std::size_t>(curC)];
											curT = cRef.isLoop
												? std::fmod(curT + dt * playR, cRef.DurationSec())
												: std::min(cRef.DurationSec(), curT + dt * playR);
											cf = std::clamp<std::int32_t>(
												static_cast<std::int32_t>(std::lround(curT * cRef.fps)),
												0, static_cast<std::int32_t>(cRef.frameCount) - 1);
											const auto& mf = db.frames[cRef.startFrameIndex + cf];
											clipSpd = mf.rootSpeedXY;
											clipYawCcw = mf.rootYawRate;
											std::memcpy(qSp.lFootLocal, mf.lFootLocal, sizeof(qSp.lFootLocal));
											std::memcpy(qSp.rFootLocal, mf.rFootLocal, sizeof(qSp.rFootLocal));
											std::memcpy(qSp.lFootVel, mf.lFootVel, sizeof(qSp.lFootVel));
											std::memcpy(qSp.rFootVel, mf.rFootVel, sizeof(qSp.rFootVel));
											std::memcpy(qSp.hipsVel, mf.hipsVel, sizeof(qSp.hipsVel));
										}

										const float preVis = orbSp.VisualWorldHeading(hSp);
										tpSp.UpdateAndPredict({ .timeSec = step * dt, .capX = xSp, .capY = ySp,
											.headingRad = preVis, .camYawRad = 1.015f, .moveX = mx,
											.inReversalHint = out.inReversalPivot,
											.committedTurnSign = smSp.CommittedTurnSign() }, qSp, tpCfgSp);

										const bool curIsIdle = (curC >= 0) && (db.clips[static_cast<std::size_t>(curC)].gait == ClipGait::kIdle);
										const bool nearEnd = (curC >= 0) && !db.clips[static_cast<std::size_t>(curC)].isLoop &&
											(cf + 4 >= static_cast<std::int32_t>(db.clips[static_cast<std::size_t>(curC)].frameCount));
										const bool forceSw = (curC < 0) || nearEnd || (inputChanged && std::abs(mx) > 0.5f && curIsIdle);
										if (forceSw || (inputChanged && std::abs(mx) > 0.5f) || (step % 5 == 0)) {
											const auto m = MotionMatcher::Search(db, qSp, curC, cf, forceSw);
											if (!std::isfinite(m.cost)) {
												++invalidMatchCount;
											} else if (m.switched || curC < 0) {
												curC = m.clipIndex;
												curT = static_cast<float>(m.localFrame) / db.clips[static_cast<std::size_t>(curC)].fps;
											}
										}

										if (curC >= 0) {
											const auto& cRef = db.clips[static_cast<std::size_t>(curC)];
											const auto fIdx = static_cast<std::uint32_t>(std::clamp<int>(
												static_cast<int>(std::lround(curT * cRef.fps)),
												0, static_cast<int>(cRef.frameCount) - 1));
											const auto& mf = db.frames[cRef.startFrameIndex + fIdx];
											clipSpd = mf.rootSpeedXY;
											clipYawCcw = mf.rootYawRate;
											const float tgtRate = MotionMatcher::ComputePlayRate(qSp.actualSpeedXY, clipSpd);
											playR += (tgtRate - playR) * (1.0f - std::exp(-0.69314718f * dt / 0.080f));
											const bool acc = cRef.isStart || cRef.isTurn || cRef.gait == ClipGait::kIdle;
											(void)orbSp.Update(hSp, clipYawCcw, playR,
												acc ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
												cRef.isStart || cRef.isTurn180, dt);
											if (cRef.gait == ClipGait::kRunLoop) {
												++runLoopFrames;
												if (step >= 35) ++lateRunLoopFrames;
											}
											sumClipSpd += clipSpd;
											sumFootSep += std::hypot(
												mf.lFootLocal[0] - mf.rFootLocal[0],
												mf.lFootLocal[1] - mf.rFootLocal[1]);
										}
									}
									const float avgClipSpd = sumClipSpd / 240.0f;
									const float avgFootSep = sumFootSep / 240.0f;
									std::printf("  In-place A/D spam (%s): runLoop=%d (late=%d) avgClipSpd=%.2f m/s avgFootSep=%.2fm maxCapSpd=%.2f m/s invalid=%d\n",
										label, runLoopFrames, lateRunLoopFrames, avgClipSpd, avgFootSep, maxCapSpd, invalidMatchCount);
									Check(invalidMatchCount == 0, "In-place A/D spam always has a valid allowed clip (zero dead-zone)");
									if (initVelX < 0.5f) {
										Check(runLoopFrames == 0, "In-place A/D spam from rest NEVER enters Run_Loop_F");
										Check(avgFootSep < 0.48f, "In-place A/D spam keeps feet compact near idle stance (< 0.48m)");
										Check(avgClipSpd < 1.15f, "In-place A/D spam keeps average clip rootSpeed grounded (< 1.15 m/s)");
									} else {
										Check(lateRunLoopFrames == 0, "Dropping from 4.25 m/s jog into rapid A/D spam exits Run_Loop_F promptly");
									}
								};
								runInPlaceSpamAD(5, 1, 3.18f, 0.0f, "capture-123726 83ms+17ms");
								runInPlaceSpamAD(9, 1, 0.0f,  0.0f, "fast 150ms facing N");
								runInPlaceSpamAD(14, 1, 0.0f, 0.0f, "medium-fast 233ms facing N");
								runInPlaceSpamAD(5, 1, 1.57f, 4.25f, "4.25m/s jog -> 83ms spam");

								// 12h. Steady 90-deg launch from rest (facing N, hold D 1.0s): must enter Reface_Start_090_R,
								//      never double-hop into Start_F mid-launch, and transition cleanly to Run_Loop_F!
								{
									OSF::Locomotion::Movement::SmoothMover smL;
									TrajectoryPredictor tpL;
									QueryFeatures qL{};
									qL.lFootLocal[0] = -0.17f; qL.lFootLocal[1] =  0.01f; qL.lFootLocal[2] = 0.12f;
									qL.rFootLocal[0] =  0.16f; qL.rFootLocal[1] = -0.09f; qL.rFootLocal[2] = 0.12f;
									float xL = 0.0f, yL = 0.0f, hL = 0.0f;
									smL.SyncFromActual(0.0f, 0.0f, 0.0f, 0.0f);
									std::int32_t curCL = -1;
									float curTL = 0.0f;
									int startToStartHops = 0;
									bool reachedRunLoop = false;
									for (int step = 0; step < 60; ++step) {
										const auto out = smL.Step(1.0f, 0.0f, false, false, 0.0f, hL, dt);
										hL = OSF::Locomotion::Movement::Wrap2Pi(hL + out.yawVelRadS * dt);
										xL += out.velX * dt; yL += out.velY * dt;
										std::int32_t cf = 0;
										if (curCL >= 0) {
											const auto& cRef = db.clips[static_cast<std::size_t>(curCL)];
											curTL = cRef.isLoop ? std::fmod(curTL + dt, cRef.DurationSec()) : std::min(cRef.DurationSec(), curTL + dt);
											cf = std::clamp<std::int32_t>(static_cast<std::int32_t>(std::lround(curTL * cRef.fps)), 0, static_cast<std::int32_t>(cRef.frameCount) - 1);
											const auto& mf = db.frames[cRef.startFrameIndex + cf];
											std::memcpy(qL.lFootLocal, mf.lFootLocal, sizeof(qL.lFootLocal));
											std::memcpy(qL.rFootLocal, mf.rFootLocal, sizeof(qL.rFootLocal));
											std::memcpy(qL.lFootVel, mf.lFootVel, sizeof(qL.lFootVel));
											std::memcpy(qL.rFootVel, mf.rFootVel, sizeof(qL.rFootVel));
											std::memcpy(qL.hipsVel, mf.hipsVel, sizeof(qL.hipsVel));
										}
										tpL.UpdateAndPredict({ .timeSec = step * dt, .capX = xL, .capY = yL,
											.headingRad = hL, .moveX = 1.0f }, qL);
										if (step == 0 || (step % 5 == 0)) {
											const auto m = MotionMatcher::Search(db, qL, curCL, cf, step == 0);
											if (m.switched || curCL < 0) {
												if (curCL >= 0 && db.clips[static_cast<std::size_t>(curCL)].isStart && db.clips[m.clipIndex].isStart) {
													++startToStartHops;
												}
												curCL = m.clipIndex;
												curTL = static_cast<float>(m.localFrame) / db.clips[static_cast<std::size_t>(curCL)].fps;
												if (db.clips[static_cast<std::size_t>(curCL)].gait == ClipGait::kRunLoop) {
													reachedRunLoop = true;
												}
											}
										}
									}
									std::printf("  Steady 90d launch (N -> hold D): startToStartHops=%d reachedRunLoop=%d endClip=%s\n",
										startToStartHops, reachedRunLoop ? 1 : 0, db.clips[static_cast<std::size_t>(curCL)].name.c_str());
									Check(startToStartHops == 0, "Steady 90-deg launch preserves double-start lock (zero Start->Start hops)");
									Check(reachedRunLoop, "Steady 90-deg launch transitions cleanly from Reface_Start into Run_Loop_F");
								}
							}
						}
					}
				}
			}
		}
	}
	void TestPhaseBOptimizationEquivalence()
	{
		MotionDatabase db;
		std::string err;
		if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err)) {
			Check(false, "Phase B test failed to load holstered.mmdb");
			return;
		}
		Check(db.hasPrecomputedMeta && db.frameRemainingYawCcw.size() == db.frames.size(),
			"MotionDatabase precomputes apexFrame and remainingYawCcw suffix sums on load");

		// Following the recovered root velocity must keep the baked speed and end up where the
		// database independently says the root will be 0.2 s later.
		float worstSpeed = 0.0f, worstEndCm = 0.0f, straightEndCm = 0.0f;
		for (const auto& clip : db.clips) {
			if (clip.isLoop) continue;
			const auto* const pose = db.frames.data() + clip.startFrameIndex;
			const auto* const vel = db.frameRootVelXY.data() + clip.startFrameIndex;
			const auto ahead = static_cast<std::uint32_t>(std::lround(kTrajOffsetsSec[1] * clip.fps));
			for (std::uint32_t f = 0; f < clip.frameCount; ++f) {
				worstSpeed = std::max(worstSpeed, std::abs(std::hypot(vel[f][0], vel[f][1]) - pose[f].rootSpeedXY));
				if (!clip.isTurn || f == 0u || f + ahead + 1u >= clip.frameCount) continue;
				float x = 0.0f, y = 0.0f, straightX = 0.0f, straightY = 0.0f, yaw = 0.0f;
				for (std::uint32_t k = f; k <= f + ahead; ++k) {
					const float step = (k == f || k == f + ahead ? 0.5f : 1.0f) / clip.fps;
					const float c = std::cos(yaw), s = std::sin(yaw);
					x += (c * vel[k][0] - s * vel[k][1]) * step;
					y += (s * vel[k][0] + c * vel[k][1]) * step;
					straightX -= s * pose[k].rootSpeedXY * step;
					straightY += c * pose[k].rootSpeedXY * step;
					yaw += 0.5f * (pose[k].rootYawRate + pose[k + 1u].rootYawRate) / clip.fps;
				}
				const auto& end = pose[f].trajPosXY[1];
				worstEndCm = std::max(worstEndCm, std::hypot(x - end[0], y - end[1]) * 100.0f);
				straightEndCm = std::max(straightEndCm, std::hypot(straightX - end[0], straightY - end[1]) * 100.0f);
			}
		}
		std::printf("  Recovered root path: speed error %.6f m/s, worst miss after 0.2 s in turns %.2f cm (speed along facing: %.1f cm)\n",
			worstSpeed, worstEndCm, straightEndCm);
		Check(worstSpeed < 1e-3f, "Recovered root velocity keeps the baked speed on every clip");
		Check(straightEndCm > 20.0f && worstEndCm < 3.0f, "Recovered root velocity follows the authored path through turns");

		// 1. Verify O(1) precomputed ApexFrame & RemainingYawCcw match brute-force loop to < 1e-4 rad.
		MotionDatabase bruteDb = db;
		bruteDb.hasPrecomputedMeta = false;
		for (std::size_t c = 0; c < db.clips.size(); ++c) {
			const auto& clip = db.clips[c];
			if (!clip.isTurn) continue;
			Check(TurnPhaseMatcher::ApexFrame(db, clip) == TurnPhaseMatcher::ApexFrame(bruteDb, clip),
				"Precomputed ApexFrame matches brute-force scan");
			for (float frac : { 0.0f, 0.27f, 0.53f, 0.89f, 1.0f }) {
				const float t = clip.DurationSec() * frac;
				const float fastYaw = TurnPhaseMatcher::RemainingYawCcw(db, clip, t);
				const float bruteYaw = TurnPhaseMatcher::RemainingYawCcw(bruteDb, clip, t);
				Check(Near(fastYaw, bruteYaw, 1e-4f), "O(1) RemainingYawCcw matches brute-force loop");
			}
		}

		// 2. Verify TrajectoryPredictor::UpdateHistory + PredictFuture == UpdateAndPredict bit-for-bit.
		TrajectoryPredictor tpCombined, tpSplit;
		QueryFeatures qCombined{}, qSplit{};
		for (int i = 0; i < 30; ++i) {
			const double t = i / 60.0;
			const float x = static_cast<float>(0.8 * t);
			const float y = static_cast<float>(3.5 * t);
			tpCombined.UpdateAndPredict({ .timeSec = t, .capX = x, .capY = y, .headingRad = 0.2f, .camYawRad = 0.5f,
				.moveX = 0.7f, .moveY = 0.7f }, qCombined);
			tpSplit.UpdateHistory({ .timeSec = t, .capX = x, .capY = y, .headingRad = 0.2f, .camYawRad = 0.5f,
				.moveX = 0.7f, .moveY = 0.7f }, qSplit);
		}
		tpSplit.PredictFuture(qSplit);
		for (std::uint32_t s = 0; s < kMmdbTrajSamples; ++s) {
			Check(Near(qCombined.trajPosXY[s][0], qSplit.trajPosXY[s][0], 1e-6f) &&
			      Near(qCombined.trajPosXY[s][1], qSplit.trajPosXY[s][1], 1e-6f) &&
			      Near(qCombined.trajDirXY[s][0], qSplit.trajDirXY[s][0], 1e-6f) &&
			      Near(qCombined.trajDirXY[s][1], qSplit.trajDirXY[s][1], 1e-6f),
				"Split UpdateHistory + PredictFuture matches UpdateAndPredict");
		}

		// 3. Verify hoisted + early-out MotionMatcher::Search matches brute-force ScoreFrame exact winner.
		const MatchWeights w{};
		const auto bruteWinner = [&](const QueryFeatures& q) -> MatchResult {
			MatchResult best{};
			float bestCost = std::numeric_limits<float>::infinity();
			for (std::size_t c = 0; c < db.clips.size(); ++c) {
				const auto& clip = db.clips[c];
				if (!MotionMatcher::IsClipAllowedForQuery(clip, q, false, 0u)) continue;
				std::uint32_t startInc = 0u, endExc = 0u;
				MotionMatcher::EntryFrameWindow(clip, /*isCurrentClip=*/false, w, startInc, endExc, q.crispStops);
				const float tBias = clip.isTransition ? -0.85f : 0.0f;
				const bool isRev = clip.isTurn && clip.isTurn180;
				const bool isStop = clip.isStop && (q.desiredSpeedXY < 0.15f);
				for (std::uint32_t f = startInc; f < endExc; ++f) {
					const std::uint32_t g = clip.startFrameIndex + f;
					const float cost = std::max(0.0f, MotionMatcher::ScoreFrame(
						db.frames[g], q, w, clip.isLoop, isRev, clip.turnDir, isStop,
						clip.gait == ClipGait::kIdle, clip.isStart) + tBias);
					if (cost < bestCost) {
						bestCost = cost;
						best.clipIndex = static_cast<std::uint16_t>(c);
						best.localFrame = static_cast<std::uint16_t>(f);
						best.globalFrame = g;
						best.cost = cost;
					}
				}
			}
			return best;
		};

		// Test steady jog, start, stop, 180-deg reversal, and stationary idle (0.0 traj weight) queries.
		QueryFeatures qStart = qCombined;
		qStart.smoothedSpeedXY = 0.2f;
		qStart.actualSpeedXY = 0.2f;
		qStart.desiredSpeedXY = 3.75f;

		QueryFeatures qStop = qCombined;
		qStop.desiredSpeedXY = 0.0f;
		qStop.smoothedSpeedXY = 3.2f;
		qStop.actualSpeedXY = 3.6f;

		QueryFeatures qStopCrisp = qStop;
		qStopCrisp.crispStops = true;
		qStopCrisp.smoothedSpeedXY = 2.15f;
		qStopCrisp.actualSpeedXY = 2.45f;

		QueryFeatures qRev = qCombined;
		qRev.inReversal = true;
		qRev.turnAngleRad = 3.0f;
		qRev.turnDirHint = -1;
		qRev.smoothedSpeedXY = 3.5f;
		qRev.actualSpeedXY = 4.0f;

		QueryFeatures qIdle = qCombined;
		qIdle.desiredSpeedXY = 0.0f;
		qIdle.smoothedSpeedXY = 0.05f;
		qIdle.actualSpeedXY = 0.05f;

		for (const auto& q : { qCombined, qStart, qStop, qStopCrisp, qRev, qIdle }) {
			const auto fastRes = MotionMatcher::Search(db, q, -1, 0, true, w);
			const auto refRes = bruteWinner(q);
			Check(fastRes.clipIndex == refRes.clipIndex &&
			      fastRes.localFrame == refRes.localFrame &&
			      Near(fastRes.cost, refRes.cost, 1e-4f),
				"Hoisted early-out MotionMatcher::Search matches brute-force ScoreFrame exactly");
		}

		// 3b. Verify mmdb v1 baked UE 5.8 PoseSearchExcludeFromDatabase + BlockTransition entry windows
		//     and +1.0s trajectory horizon across the full database.
		{
			int bakedCount = 0;
			bool checkedReface = false, checkedTurn90 = false, checkedCrouchStop = false, checkedRunLoop = false;
			for (const auto& c : db.clips) {
				if (c.hasBakedEntryWindow) ++bakedCount;
				std::uint32_t s = 0u, e = 0u;
				MotionMatcher::EntryFrameWindow(c, false, w, s, e);
				if (c.name == "M_Relaxed_Run_Reface_Start_090_L_Lfoot") {
					Check(c.hasBakedEntryWindow && s == 0u && e == 5u,
						"mmdb v1 bakes exact [0, 5) UE 5.8 entry window for Run_Reface_Start_090_L_Lfoot");
					checkedReface = true;
				} else if (c.name == "M_Relaxed_Run_Turn_L_090_Lfoot") {
					Check(c.hasBakedEntryWindow && s == 20u && e == 28u,
						"mmdb v1 bakes exact [20, 28) UE 5.8 entry window for Run_Turn_L_090_Lfoot");
					checkedTurn90 = true;
				} else if (c.name == "M_Relaxed_Crouch_Stop_F_Lfoot") {
					Check(c.hasBakedEntryWindow && s == 50u && e == 63u,
						"mmdb v1 bakes exact [50, 63) UE 5.8 entry window for Crouch_Stop_F_Lfoot");
					checkedCrouchStop = true;
				} else if (c.name == "M_Relaxed_Run_Loop_F") {
					Check(c.hasBakedEntryWindow && s == 0u && e == 25u,
						"mmdb v1 bakes exact [0, 25) single-stride UE 5.8 entry window for Run_Loop_F");
					const auto& f0 = db.frames[c.startFrameIndex];
					Check(f0.trajPosXY[4][1] > f0.trajPosXY[3][1] + 1.2f,
						"mmdb v1 stores +1.0s trajectory horizon extending past +0.6s");
					checkedRunLoop = true;
				}
			}
			const float d06 = std::hypot(qCombined.trajPosXY[3][0], qCombined.trajPosXY[3][1]);
			const float d10 = std::hypot(qCombined.trajPosXY[4][0], qCombined.trajPosXY[4][1]);
			std::printf("  mmdb v1 baked entry windows: %d/%zu clips | +1.0s dist=%.2fm (vs +0.6s %.2fm)\n",
				bakedCount, db.clips.size(), d10, d06);
			Check(bakedCount >= 100 && checkedReface && checkedTurn90 && checkedCrouchStop && checkedRunLoop,
				"All UE 5.8 PoseSearch entry windows and +1.0s trajectory horizon verified");
			Check(d10 > d06 + 1.0f,
				"TrajectoryPredictor rolls out +1.0s horizon cleanly past +0.6s");
		}

		// 4. UE 5.8 IsMoving micro-tap hysteresis & PSS_Relaxed_Idle (0.0 trajectory weight):
		{
			TrajectoryPredictor tpIdle;
			TrajectoryPredictor::Config smoothTp{};
			smoothTp.startTapDebounceSec = 0.040f;
			smoothTp.idleInputExitThresh = 0.12f;
			QueryFeatures q{};
			constexpr double dt = 1.0 / 60.0;
			double t = 0.0;

			// Prime standstill Idle for 0.15s.
			for (int i = 0; i < 9; ++i) {
				tpIdle.UpdateAndPredict({ .timeSec = t }, q, smoothTp);
				t += dt;
			}
			Check(!q.isMoving && q.desiredSpeedXY == 0.0f, "Standstill Idle reports isMoving=false");
			const auto idleBase = MotionMatcher::Search(db, q, -1, 0, true, w);
			Check(Contains(db.clips[idleBase.clipIndex].name, "Stand_Idle"), "Standstill selects Stand_Idle_Loop");

			// 4a. Analog stick jitter below Schmitt exit threshold (0.10 < 0.12) for 0.20s stays calm in Idle!
			bool jitterBrokeIdle = false;
			for (int i = 0; i < 12; ++i) {
				tpIdle.UpdateAndPredict({ .timeSec = t, .moveY = 0.10f }, q, smoothTp);
				if (q.isMoving || q.desiredSpeedXY > 0.01f) jitterBrokeIdle = true;
				t += dt;
			}
			Check(!jitterBrokeIdle, "Analog stick drift (0.10 < 0.12 Schmitt thresh) stays calmly in Idle");

			// 4b. Accidental 33 ms micro-tap (2 frames @ 60 Hz < 40 ms Smooth debounce) stays in Stand_Idle_Loop!
			bool tapBrokeIdle = false;
			for (int i = 0; i < 2; ++i) {
				tpIdle.UpdateAndPredict({ .timeSec = t, .capY = 0.002f * static_cast<float>(i + 1),
					.moveY = 1.0f }, q, smoothTp);
				if (q.isMoving || q.desiredSpeedXY > 0.01f) tapBrokeIdle = true;
				const auto mTap = MotionMatcher::Search(db, q, idleBase.clipIndex, idleBase.localFrame, true, w);
				if (!Contains(db.clips[mTap.clipIndex].name, "Stand_Idle")) tapBrokeIdle = true;
				t += dt;
			}
			Check(!tapBrokeIdle, "Accidental 33ms micro-tap from Idle stays rock-solid in Stand_Idle_Loop (no Start twitch)");

			// Release tap -> hold counter resets cleanly.
			tpIdle.UpdateAndPredict({ .timeSec = t, .capY = 0.004f }, q, smoothTp);
			t += dt;

			// 4c. Intentional hold (>= 50 ms = 3 frames @ 60 Hz) raises isMoving=true and launches Run_Start_F!
			for (int i = 0; i < 3; ++i) {
				tpIdle.UpdateAndPredict({ .timeSec = t, .capY = 0.004f + 0.003f * static_cast<float>(i + 1),
					.moveY = 1.0f }, q, smoothTp);
				t += dt;
			}
			Check(q.isMoving && q.desiredSpeedXY > 3.0f, "Intentional >=50ms hold exits Idle immediately (isMoving=true)");
			const auto launchRes = MotionMatcher::Search(db, q, idleBase.clipIndex, idleBase.localFrame, true, w);
			Check(Contains(db.clips[launchRes.clipIndex].name, "Run_Start"),
				"Intentional hold out of Idle launches cleanly into Run_Start");

			// 4d. Once already moving, direction changes have 0 ms latency!
			tpIdle.UpdateAndPredict({ .timeSec = t, .capY = 0.04f, .moveX = 1.0f }, q, smoothTp);
			Check(q.isMoving && q.desiredSpeedXY > 3.0f, "Active movement direction change has 0 ms latency");

			// 4e. PSS_Relaxed_Idle 0.0 trajectory weight: past trajectory noise must NOT alter Idle pose cost!
			const MmdbFrame& idleF = db.frames[idleBase.globalFrame];
			QueryFeatures qCleanIdle{};
			std::memcpy(qCleanIdle.lFootLocal, idleF.lFootLocal, sizeof(qCleanIdle.lFootLocal));
			std::memcpy(qCleanIdle.rFootLocal, idleF.rFootLocal, sizeof(qCleanIdle.rFootLocal));
			qCleanIdle.actualSpeedXY = 0.08f;
			qCleanIdle.smoothedSpeedXY = 0.08f;
			qCleanIdle.desiredSpeedXY = 0.0f;

			QueryFeatures qNoisyIdle = qCleanIdle;
			qNoisyIdle.trajPosXY[0][0] = -0.45f;
			qNoisyIdle.trajPosXY[0][1] = 0.35f;
			qNoisyIdle.trajDirXY[0][0] = 0.80f;
			qNoisyIdle.trajDirXY[0][1] = -0.60f;
			const float cClean = MotionMatcher::ScoreFrame(idleF, qCleanIdle, w, true, false, 0, false, true);
			const float cNoisy = MotionMatcher::ScoreFrame(idleF, qNoisyIdle, w, true, false, 0, false, true);
			Check(Near(cClean, cNoisy, 1e-6f),
				"UE 5.8 PSS_Relaxed_Idle 0.0 trajectory weight ignores past-traj noise when scoring stationary Idle");

			// 4f. Idle -> Stop guard: minor 0.30 m/s physics nudge while standing in Idle never triggers Walk_Stop_F!
			QueryFeatures qBump = qCleanIdle;
			qBump.actualSpeedXY = 0.30f;
			qBump.smoothedSpeedXY = 0.30f;
			const auto bumpRes = MotionMatcher::Search(db, qBump, idleBase.clipIndex, idleBase.localFrame, true, w);
			Check(Contains(db.clips[bumpRes.clipIndex].name, "Stand_Idle"),
				"Minor physics nudge while in Idle never false-triggers Walk_Stop_F");
		}

		// 5. UE 5.8 Curved-Arc Locomotion Loops (12 clips: Walk_Arc + Run_Arc L/R Wide/Tight/Small):
		//    - Straight cruising stays strictly in pure M_Relaxed_{Walk,Run,Sprint}_Loop_F.
		//    - Sustained left/right curving at Run or Sprint selects the matching banked _Arc_*_{L,R} loop.
		//    - Straightening back out cleanly returns to straight M_Relaxed_*_Loop_F.
		{
			std::uint32_t arcL = 0, arcR = 0;
			for (const auto& c : db.clips) {
				if (c.isArcLoop) {
					if (c.arcDir < 0) ++arcL;
					else if (c.arcDir > 0) ++arcR;
				}
			}
			Check(arcL == 6u && arcR == 6u, "holstered.mmdb classifies all 12 curved-arc loops (6 Left + 6 Right)");

			// Helper to synthesize a circular-arc query at speed v and angular rate omegaCw (+right, -left).
			auto makeArcQuery = [](float spd, float omegaCw, bool sprint) -> QueryFeatures {
				QueryFeatures q{};
				q.isMoving = true;
				q.sprintHeld = sprint;
				q.actualSpeedXY = spd;
				q.smoothedSpeedXY = sprint ? 5.85f : 3.75f;
				q.desiredSpeedXY = q.smoothedSpeedXY;
				q.headingYawRateCw = omegaCw;
				q.sustainedCurveDir = (omegaCw >= 0.65f) ? 1 : ((omegaCw <= -0.65f) ? -1 : 0);
				for (int k = 0; k < 5; ++k) {
					const float t = kTrajOffsetsSec[k];
					const float ang = omegaCw * t;  // CW angle from +Y
					q.trajDirXY[k][0] = std::sin(ang);
					q.trajDirXY[k][1] = std::cos(ang);
					if (std::abs(omegaCw) > 0.05f) {
						const float r = q.smoothedSpeedXY / omegaCw;
						q.trajPosXY[k][0] = r * (1.0f - std::cos(ang));
						q.trajPosXY[k][1] = r * std::sin(ang);
					} else {
						q.trajPosXY[k][0] = 0.0f;
						q.trajPosXY[k][1] = q.smoothedSpeedXY * t;
					}
				}
				return q;
			};

			// Straight run -> pure M_Relaxed_Run_Loop_F (NEVER _Arc_!)
			const auto qStraight = makeArcQuery(4.25f, 0.0f, false);
			const auto mStraight = MotionMatcher::Search(db, qStraight, -1, 0, true);
			Check(db.clips[mStraight.clipIndex].name == "M_Relaxed_Run_Loop_F",
				"Straight forward jog stays strictly in M_Relaxed_Run_Loop_F (no _Arc_ leakage)");

			// Sustained LEFT run curve (~95 deg/s = -1.65 rad/s) -> picks banked Run_Arc_*_L!
			const auto qCurveL = makeArcQuery(4.25f, -1.65f, false);
			const auto mCurveL = MotionMatcher::Search(db, qCurveL, mStraight.clipIndex, mStraight.localFrame, true);
			Check(db.clips[mCurveL.clipIndex].isArcLoop && db.clips[mCurveL.clipIndex].arcDir < 0,
				"Sustained LEFT run curve selects banked M_Neutral_Run_Arc_*_L");

			// Sustained RIGHT sprint curve (~120 deg/s = +2.10 rad/s) -> picks banked Run_Arc_*_R!
			const auto qSprintR = makeArcQuery(6.35f, +2.10f, true);
			const auto mSprintR = MotionMatcher::Search(db, qSprintR, -1, 0, true);
			Check(db.clips[mSprintR.clipIndex].isArcLoop && db.clips[mSprintR.clipIndex].arcDir > 0,
				"Sustained RIGHT sprint curve selects banked M_Neutral_Run_Arc_*_R");

			// Straightening out from _Arc_ -> immediately exits back to M_Relaxed_Sprint_Loop_F!
			const auto qSprintStraight = makeArcQuery(6.35f, 0.0f, true);
			const auto mExitArc = MotionMatcher::Search(db, qSprintStraight, mSprintR.clipIndex, mSprintR.localFrame, true);
			Check(db.clips[mExitArc.clipIndex].name == "M_Relaxed_Sprint_Loop_F",
				"Straightening out from curved sprint arc returns cleanly to M_Relaxed_Sprint_Loop_F");
		}
	}

	void TestBackAndForthSpamRegressions()
	{
		MotionDatabase db;
		std::string err;
		if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err)) {
			Check(false, "Back-and-forth spam test failed to load holstered.mmdb");
			return;
		}

		// 1. Verify Reface_Start clips parse turnDir (-1 left / +1 right) while Start_F clips stay 0.
		int refaceL = 0, refaceR = 0, startFNonZero = 0;
		for (const auto& c : db.clips) {
			if (!c.isStart) continue;
			if (Contains(c.name, "Reface_Start")) {
				if (c.turnDir == -1) ++refaceL;
				else if (c.turnDir == 1) ++refaceR;
			} else if (c.turnDir != 0) {
				++startFNonZero;
			}
		}
		Check(refaceL >= 10 && refaceR >= 10 && startFNonZero == 0,
			"MotionDatabase parses turnDir (-1/+1) for all Reface_Start clips and keeps Start_F turnDir == 0");

		// 2. OffsetRootBone lag across +-180 deg with SmoothMover::ActiveTurnSign():
		//    Capsule at 4.4 deg turning RIGHT toward 145.4 deg (+141 deg CW) while OffsetRootBone lags -60 deg
		//    behind (preVisualHeading = 304.4 deg -> raw wrap = -159 deg LEFT!).
		//    Passing ActiveTurnSign (+1) MUST keep predicted trajectory turning RIGHT and forbid Reface_Start_*_L!
		{
			TrajectoryPredictor tp;
			QueryFeatures q{};
			q.lFootLocal[0] = -0.16f; q.lFootLocal[1] = 0.01f; q.lFootLocal[2] = 0.12f;
			q.rFootLocal[0] =  0.16f; q.rFootLocal[1] = -0.09f; q.rFootLocal[2] = 0.12f;
			constexpr float camYaw = 235.4f * (3.14159265f / 180.0f);
			constexpr float preVis = 304.4f * (3.14159265f / 180.0f);
			for (int i = 0; i < 6; ++i) {
				tp.UpdateAndPredict({ .timeSec = i / 60.0, .headingRad = preVis, .camYawRad = camYaw, .moveX = -1.0f,
					.hasAuthVel = true, .authVelX = 0.5f, .authVelY = 0.2f, .capsuleTurnSign = +1.0f }, q);
			}
			const auto res = MotionMatcher::Search(db, q, -1, 0, true);
			const auto& picked = db.clips[res.clipIndex];
			std::printf("  OffsetRoot -60d lag + RIGHT capsuleTurnDir -> %s (turnDir=%+d)\n",
				picked.name.c_str(), static_cast<int>(picked.turnDir));
			Check(q.capsuleTurnDir == 1, "TrajectoryPredictor preserves capsuleTurnDir == +1");
			Check(picked.turnDir >= 0, "Reface_Start never selects opposite-direction _L_ clip while capsule turns RIGHT");
		}

		// 3. IsTurn180Cancelled must NOT falsely abort right after apexFrame (f=37..39 on apex=36) while exiting cleanly!
		{
			const ClipEntry* turn180R = nullptr;
			for (const auto& c : db.clips) {
				if (c.name == "M_Relaxed_Run_Turn_R_180_Rfoot") {
					turn180R = &c;
					break;
				}
			}
			Check(turn180R != nullptr, "Found M_Relaxed_Run_Turn_R_180_Rfoot");
			if (turn180R) {
				QueryFeatures qPost{};
				qPost.desiredSpeedXY = 3.75f;
				qPost.actualSpeedXY = 0.95f;
				qPost.smoothedSpeedXY = 0.84f;
				qPost.inReversal = false;
				qPost.turnAngleRad = 0.35f;
				qPost.trajPosXY[2][1] = 0.85f;
				Check(!MotionMatcher::IsTurn180Cancelled(*turn180R, qPost, turn180R->apexFrame + 1u),
					"IsTurn180Cancelled never aborts Turn_180 right after apexFrame during clean forward exit");
				Check(MotionMatcher::IsTurn180Cancelled(*turn180R, qPost, turn180R->apexFrame - 6u),
					"IsTurn180Cancelled still aborts pre-apex when user abandons reversal early");
			}
		}

		// 4. ComputeGroundedPlayRate:
		//    - Forward-launching Start clip during opposing braking (velDot = -0.9) must NOT boost to 1.18x!
		//    - Low-speed running-in-place mismatch (0.20 m/s vs 2.00 m/s clip) eases smoothly below 0.60x!
		{
			const float brakingStartRate = MotionMatcher::ComputeGroundedPlayRate(
				1.36f, 0.85f, 1.0f, false, /*isStart=*/true, false, true, /*velDot=*/-0.90f);
			const float lowSpdRate = MotionMatcher::ComputeGroundedPlayRate(
				0.20f, 2.00f, 1.0f, false, /*isStart=*/true, false, true, /*velDot=*/+1.0f);
			const float normalJogRate = MotionMatcher::ComputeGroundedPlayRate(
				4.25f, 3.75f, 1.0f, false, false, /*isLoop=*/true, true, /*velDot=*/+1.0f);
			const float fadingOutTurnRate = MotionMatcher::ComputeGroundedPlayRate(
				0.35f, 3.80f, 1.0f, false, false, false, true, /*velDot=*/+0.2f, /*isFadingOut=*/true);
			std::printf("  ComputeGroundedPlayRate: brakingStart=%.2fx lowSpd=%.2fx normalJog=%.2fx fadingOut=%.2fx\n",
				brakingStartRate, lowSpdRate, normalJogRate, fadingOutTurnRate);
			Check(brakingStartRate <= 0.75f, "Opposing braking speed never boosts forward-launching Start clip to 1.18x");
			Check(lowSpdRate <= 0.55f, "Severe low-speed mismatch eases PlayRate smoothly below 0.55x");
			Check(Near(normalJogRate, 4.25f / 3.75f, 0.01f), "Normal calibrated jog keeps exact ~1.13x PlayRate");
			Check(fadingOutTurnRate <= 0.25f, "Fading-out high-speed outgoing slot slows cleanly to <= 0.25x during low-speed spam");
		}

		// 5. Natural-preset back-and-forth erratic spam closed-loop simulation:
		//    Replays rapid A <-> WA <-> WD <-> D <-> S oscillations (capturing the exact failure modes
		//    seen in locomotion_20261208_233301.csv):
		//      - Zero opposite-turn-direction Reface_Start frames (capsule CW vs clip CCW or vice versa)
		//      - Zero high-speed (> 1.0 m/s) same-clip selfStartRewinds
		//      - Zero mid-speed Run_Loop -> standstill Reface_Start hijacks
		//      - Zero 1..3 frame Run_Arc flickers
		{
			using namespace OSF::Locomotion::Config;
			const auto feel = FeelProfile::MakePreset(FeelPreset::kNatural);
			OSF::Locomotion::Movement::SmoothMover sm;
			TrajectoryPredictor tp;
			OffsetRootBoneController orb;
			TurnPhaseMatcher tpm;
			QueryFeatures q{};
			q.lFootLocal[0] = -0.16f; q.lFootLocal[1] = 0.01f; q.lFootLocal[2] = 0.12f;
			q.rFootLocal[0] =  0.16f; q.rFootLocal[1] = -0.09f; q.rFootLocal[2] = 0.12f;

			constexpr float dt = 1.0f / 60.0f;
			constexpr float camYaw = 4.1087f;
			float capX = 0.0f, capY = 0.0f, hdg = 0.9543f;
			sm.SyncFromActual(0.0f, 0.0f, 0.0f, 0.0f);
			orb.SyncCapsuleHeading(hdg);

			// Input script mirroring rapid back-and-forth + rolling diagonal spamming (600 frames = 10s).
			struct Seg { int frames; float mx; float my; };
			const Seg script[] = {
				{ 30, -1.0f,  0.0f }, { 40, +1.0f,  0.0f }, { 12,  0.0f, -1.0f }, { 14, -1.0f,  0.0f },
				{ 18, -0.7f, +0.7f }, { 10, +0.7f, +0.7f }, { 32, +1.0f,  0.0f }, {  3,  0.0f,  0.0f },
				{ 28, -1.0f,  0.0f }, {  8, -0.7f, +0.7f }, {  6,  0.0f, +1.0f }, { 30, +0.7f, +0.7f },
				{  3,  0.0f,  0.0f }, { 55, -1.0f,  0.0f }, { 50, +1.0f,  0.0f }, { 30, -1.0f,  0.0f },
				{  3,  0.0f,  0.0f }, { 25, +0.7f, -0.7f }, {  4,  0.0f,  0.0f }, { 30, -1.0f,  0.0f },
				{ 25, +1.0f,  0.0f }, { 18,  0.0f, +1.0f }, { 14, +0.7f, -0.7f }, { 25, -1.0f,  0.0f },
				{ 45, +1.0f,  0.0f }, { 20, -0.7f, +0.7f }, { 22, +1.0f,  0.0f },
			};

			std::int32_t curC = -1;
			float curT = 0.0f;
			float playR = 1.0f;
			double lastSwitchSec = -1.0;
			double lastSearchSec = -1.0;
			float prevMx = 0.0f, prevMy = 0.0f;
			bool prevRev = false;
			int wrongTurnDirFrames = 0;
			int highSpdSelfRewinds = 0;
			int loopToStartHijacks = 0;
			int shortArcFlickers = 0;
			int curArcRun = 0;
			int step = 0;

			for (const auto& seg : script) {
				for (int k = 0; k < seg.frames; ++k, ++step) {
					const double now = step * dt;
					const float mx = seg.mx, my = seg.my;
					const bool hasIn = (std::hypot(mx, my) > 0.08f);
					const bool inChanged = (step > 0) && (mx != prevMx || my != prevMy);
					prevMx = mx; prevMy = my;

					OSF::Locomotion::Movement::RootMotionDrive rm{};
					if (curC >= 0) {
						const auto& cRef = db.clips[static_cast<std::size_t>(curC)];
						const auto fIdx = static_cast<std::uint32_t>(std::clamp<int>(
							static_cast<int>(std::lround(curT * cRef.fps)), 0, static_cast<int>(cRef.frameCount) - 1));
						const auto& mf = db.frames[cRef.startFrameIndex + fIdx];
						if (cRef.isTurn && cRef.isTurn180 && hasIn && fIdx < 54u) {
							rm.mode = OSF::Locomotion::Movement::RootMotionMode::kTurn180;
							rm.speedMps = mf.rootSpeedXY * playR;
							rm.postApex = fIdx >= cRef.apexFrame;
							rm.yawRateCw = -mf.rootYawRate * playR;
							rm.hasYawRate = TurnPhaseMatcher::RemainingYawCcw(db, cRef, curT) != 0.0f;
						} else if (cRef.isStop && !hasIn) {
							rm.mode = OSF::Locomotion::Movement::RootMotionMode::kStop;
							rm.speedMps = mf.rootSpeedXY * playR;
						}
					}

					const auto out = sm.Step(mx, my, false, false, camYaw, hdg, dt, feel.mover, false, rm);
					const float prevHdg = hdg;
					hdg = OSF::Locomotion::Movement::Wrap2Pi(hdg + out.yawVelRadS * dt);
					capX += out.velX * dt;
					capY += out.velY * dt;

					std::int32_t cf = 0;
					if (curC >= 0) {
						const auto& cRef = db.clips[static_cast<std::size_t>(curC)];
						curT = cRef.isLoop
							? std::fmod(curT + dt * playR, cRef.DurationSec())
							: std::min(cRef.DurationSec(), curT + dt * playR);
						cf = std::clamp<std::int32_t>(static_cast<std::int32_t>(std::lround(curT * cRef.fps)),
							0, static_cast<std::int32_t>(cRef.frameCount) - 1);
						const auto& mf = db.frames[cRef.startFrameIndex + cf];
						std::memcpy(q.lFootLocal, mf.lFootLocal, sizeof(q.lFootLocal));
						std::memcpy(q.rFootLocal, mf.rFootLocal, sizeof(q.rFootLocal));
						std::memcpy(q.lFootVel, mf.lFootVel, sizeof(q.lFootVel));
						std::memcpy(q.rFootVel, mf.rFootVel, sizeof(q.rFootVel));
						std::memcpy(q.hipsVel, mf.hipsVel, sizeof(q.hipsVel));
					}

					const float preVis = orb.VisualWorldHeading(hdg);
					tp.UpdateAndPredict({ .timeSec = now, .capX = capX, .capY = capY, .headingRad = preVis,
						.camYawRad = camYaw, .moveX = mx, .moveY = my, .inReversalHint = out.inReversalPivot,
						.committedTurnSign = out.committedTurnSign, .hasAuthVel = true, .authVelX = out.velX,
						.authVelY = out.velY, .capsuleTurnSign = out.activeTurnSign }, q, feel.trajectory);

					const bool curIsT180 = (curC >= 0) && db.clips[curC].isTurn && db.clips[curC].isTurn180;
					const bool t180Canc = curIsT180 && q.isMoving &&
						MotionMatcher::IsTurn180Cancelled(db.clips[curC], q, static_cast<std::uint32_t>(std::max(0, cf)));
					const bool curCommitT180 = curIsT180 && q.isMoving && (cf <= 54) && !t180Canc;
					const bool effRev = out.inReversalPivot || q.inReversal;
					const bool revTrig = effRev && !prevRev;
					prevRev = effRev;
					const bool nearEnd = (curC >= 0) && !db.clips[curC].isLoop &&
						(cf + 4 >= static_cast<std::int32_t>(db.clips[curC].frameCount));
					const bool curIsIdle = (curC >= 0) && (db.clips[curC].gait == ClipGait::kIdle);
					const bool lowSpdStart = (curC >= 0) && db.clips[curC].isStart && (q.smoothedSpeedXY < 1.35f);
					const bool minHold = (lastSwitchSec < 0.0) || ((now - lastSwitchSec) >= 0.11);
					const bool allowForce = curIsIdle || (effRev && !curCommitT180 && (!lowSpdStart || minHold));
					const bool forceSw = (curC < 0) || nearEnd || t180Canc || (!curCommitT180 && revTrig) ||
						(inChanged && q.isMoving && allowForce);
					const bool cdClear = (lastSwitchSec < 0.0) || ((now - lastSwitchSec) >= 0.10);
					const bool searchDue = forceSw || (inChanged && q.isMoving) ||
						(cdClear && (lastSearchSec < 0.0 || (now - lastSearchSec) >= 0.035));

					if (searchDue) {
						lastSearchSec = now;
						const auto m = MotionMatcher::Search(db, q, curC, cf, forceSw);
						if (m.switched || curC < 0) {
							if (curC >= 0) {
								if (m.clipIndex == curC && static_cast<std::int32_t>(m.localFrame) < cf - 1 && out.speed > 1.0f) {
									++highSpdSelfRewinds;
								}
								if (db.clips[curC].isLoop && db.clips[curC].gait == ClipGait::kRunLoop &&
								    db.clips[m.clipIndex].isStart && out.speed >= 1.45f) {
									++loopToStartHijacks;
								}
							}
							curC = m.clipIndex;
							curT = static_cast<float>(m.localFrame) / db.clips[curC].fps;
							lastSwitchSec = now;
							tpm.Reset();
						}
					}

					if (curC >= 0) {
						const auto& cRef = db.clips[curC];
						const auto fIdx = static_cast<std::uint32_t>(std::clamp<int>(
							static_cast<int>(std::lround(curT * cRef.fps)), 0, static_cast<int>(cRef.frameCount) - 1));
						const auto& mf = db.frames[cRef.startFrameIndex + fIdx];
						const float desYaw = hasIn ? OSF::Locomotion::Movement::Wrap2Pi(camYaw + std::atan2(mx, my)) : preVis;
						const float vDot = (out.speed > 0.25f && hasIn)
							? std::clamp((out.velX * std::sin(desYaw) + out.velY * std::cos(desYaw)) / out.speed, -1.0f, 1.0f)
							: 1.0f;
						const float tgtRate = (cRef.isTurn && cRef.isTurn180)
							? tpm.Update(db, curC, cRef, curT, 54u, q.smoothedSpeedXY, vDot,
								OSF::Locomotion::Movement::WrapPi(desYaw - preVis), dt).playRate
							: MotionMatcher::ComputeGroundedPlayRate(
								out.speed, mf.rootSpeedXY, 1.0f, false, cRef.isStart, cRef.isLoop, q.isMoving, vDot);
						playR += (tgtRate - playR) * (1.0f - std::exp(-0.69314718f * dt / 0.080f));
						const bool acc = effRev || cRef.isTurn || cRef.isStart;
						(void)orb.Update(hdg, mf.rootYawRate * playR, 1.0f,
							acc ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
							effRev || (cRef.isTurn && cRef.isTurn180) || cRef.isStart, dt);

						const float capCwRate = OSF::Locomotion::Movement::WrapPi(hdg - prevHdg) / dt;
						const float clipCwRate = -mf.rootYawRate * playR;
						if (cRef.isStart && std::abs(capCwRate) > 1.5f && std::abs(clipCwRate) > 1.0f &&
						    (capCwRate * clipCwRate < 0.0f)) {
							if (wrongTurnDirFrames < 10) {
								std::printf("    [spam wrongDir step=%d] clip=%s f=%u capCw=%.2f clipCw=%.2f turnSign=%.0f qCapDir=%d spd=%.2f\n",
									step, cRef.name.c_str(), fIdx, capCwRate, clipCwRate, out.activeTurnSign, static_cast<int>(q.capsuleTurnDir), out.speed);
							}
							++wrongTurnDirFrames;
						}
						if (cRef.isArcLoop) {
							++curArcRun;
						} else {
							if (curArcRun > 0 && curArcRun <= 4) ++shortArcFlickers;
							curArcRun = 0;
						}
					}
				}
			}
			std::printf("  Natural erratic back-and-forth spam (10s): wrongTurnDir=%d highSpdRewinds=%d loopHijacks=%d shortArcs=%d\n",
				wrongTurnDirFrames, highSpdSelfRewinds, loopToStartHijacks, shortArcFlickers);
			Check(wrongTurnDirFrames == 0, "Natural spam has ZERO opposite-direction Reface_Start frames");
			Check(highSpdSelfRewinds == 0, "Natural spam has ZERO high-speed (> 1.0 m/s) selfStartRewinds");
			Check(loopToStartHijacks == 0, "Natural spam has ZERO mid-speed Run_Loop -> Reface_Start hijacks");
			Check(shortArcFlickers == 0, "Natural spam has ZERO 1..4 frame Run_Arc flickers");
		}
	}

	void TestDirectionalStops()
	{
		using namespace OSF::Locomotion::Movement;
		using OSF::Locomotion::Math::kDegToRad;
		MotionDatabase db;
		std::string err;
		if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err) || !db.hasDirectionalStops) {
			Check(false, "Directional stops require the expanded holstered bank");
			return;
		}
		struct Approach { StopStyle style; float travel; float facing; };
		const Approach cases[] = {
			{ StopStyle::kLeft, -90, 0 }, { StopStyle::kRight, 90, 0 }, { StopStyle::kBack, 180, 0 },
			{ StopStyle::kLeft90, 0, -80 }, { StopStyle::kRight90, 0, 108 },
			{ StopStyle::kLeft180, 0, -165 }, { StopStyle::kRight180, 0, 172 }
		};
		for (const auto& [style, travel, facing] : cases) {
			for (bool walking : { false, true }) {
				const float speed = walking ? 0.86f : 3.90f;
				const float angle = travel * kDegToRad;
				const float camera = facing * kDegToRad;
				const float vx = std::sin(angle) * speed, vy = std::cos(angle) * speed;
				constexpr float dt = 1.0f / 60;
				TrajectoryPredictor pred;
				QueryFeatures q{};
				for (int i = 0; i <= 30; ++i) {
					const float mag = i < 26 ? 1.0f : 0.0f;
					const float intent = i == 25 ? 0.0f : angle - camera;
					// Move the camera again during debounce. The release target must persist.
					pred.UpdateHistory({ .timeSec = i * dt, .capX = i * dt * vx, .capY = i * dt * vy,
						.camYawRad = i > 26 ? -camera : camera, .moveX = mag * std::sin(intent),
						.moveY = mag * std::cos(intent), .walkMode = walking, .hasAuthVel = true, .authVelX = vx,
						.authVelY = vy }, q);
				}
				pred.PredictFuture(q);
				Check(q.stopFacing.style == style && Near(q.trajDirXY[4][0], std::sin(camera)) &&
					Near(q.trajDirXY[4][1], std::cos(camera)), "Released approach predicts stable local travel and final facing");
				const auto match = MotionMatcher::Search(db, q, -1, 0, true);
				db.hasSearchIndex = false;
				const auto scalar = MotionMatcher::Search(db, q, -1, 0, true);
				db.hasSearchIndex = true;
				const auto& clip = db.clips[match.clipIndex];
				Check(match.globalFrame == scalar.globalFrame && clip.isStop && clip.stopStyle == style &&
					clip.gait == (walking ? ClipGait::kWalk : ClipGait::kRunStop),
					"Indexed and scalar search agree on direction, stopping gait and foot phase");
				const auto count = std::count_if(db.clips.begin(), db.clips.end(), [&](const ClipEntry& entry) {
					return entry.isStop && entry.gait == clip.gait && entry.stopStyle == style;
				});
				Check(count == 2, "Each directional stop has both foot variants");
				StopRotation rotation;
				rotation.Begin(db, clip, q.stopFacing, 0, match.localFrame / clip.fps);
				Check(rotation.Active() == (facing != 0), "Only forward reface clips turn on straight approaches");
				q.stopFacing = {};
				q.actualSpeedXY = q.smoothedSpeedXY = 0;
				const auto held = MotionMatcher::Search(db, q, match.clipIndex, clip.stopZeroSpeedFrame);
				Check(held.clipIndex == match.clipIndex && !held.switched, "Zero speed does not cut off a planted pivot");
				q.desiredSpeedXY = 3.8f;
				q.isMoving = true;
				const auto resumed = MotionMatcher::Search(db, q, match.clipIndex, clip.stopZeroSpeedFrame);
				Check(resumed.switched && !db.clips[resumed.clipIndex].isStop, "New input interrupts the stop");
			}
		}

		// F7 20261215_050639. Both S releases were straight relative to
		// the actor (96.4 degrees), with the camera held at 276.2 degrees.
		// The old view-based target selected opposite 180s on the two stops.
		for (const int held : { 35, 24 }) {
			for (const float keyYaw : { 3.14159265f, -1.57079633f, 1.57079633f, 0.0f }) {
				const float heading = 1.68256f;
				const float camera = 4.8213f + 3.14159265f - keyYaw;
				const float speed = held == 35 ? 4.18f : 3.15f;
				TrajectoryPredictor pred;
				QueryFeatures q{};
				const float vx = speed * std::sin(heading), vy = speed * std::cos(heading);
				for (int i = 0; i <= held + 3; ++i) {
					const float mag = i < held ? 1.0f : 0.0f;
					pred.UpdateHistory({ .timeSec = i / 60.0, .capX = i * vx / 60, .capY = i * vy / 60,
						.headingRad = heading, .camYawRad = camera, .moveX = mag * std::sin(keyYaw),
						.moveY = mag * std::cos(keyYaw), .hasAuthVel = true, .authVelX = vx, .authVelY = vy }, q);
				}
				pred.PredictFuture(q);
				const auto match = MotionMatcher::Search(db, q, -1, 0, true);
				const auto& clip = db.clips[match.clipIndex];
				Check(q.stopFacing.style == StopStyle::kForward && q.stopFacing.turnCw == 0.0f &&
					clip.isStop && clip.stopStyle == StopStyle::kForward,
					"A settled stride brakes along the body axis regardless of the held camera-relative key");
			}
		}

		const auto coast = StopFacing::Predict(0, 0, 0, 4, 2, 0);
		Check(coast.style == StopStyle::kForward && coast.Coast(0.05f) > 0.05f && coast.Coast(1) < 0.23f,
			"A curved approach carries bounded angular momentum");
		Check(StopFacing::Predict(0, -3.13f, 0, 4, 1.5f, 0).turnCw > 0 &&
			StopFacing::Predict(0, 3.13f, 0, 4, -1.5f, 0).turnCw < 0,
			"Rear seam follows the existing direction of turn");
		Check(StopFacing::Predict(0, 3.12f, 0, 4, 0, 0, -1).style == StopStyle::kLeft180 &&
			StopFacing::Predict(0, -3.12f, 0, 4, 0, 0, 1).style == StopStyle::kRight180,
			"A stop retains the reversal side even before the actor begins rotating");
		Check(StopFacing::Predict(0, 1.57f, 0, 0, 0, 0).style == StopStyle::kForward,
			"Idle camera orbit cannot request a pivot");
		// GASP Mover retains the requested direction at the plant, even
		// when the body has turned less than the capsule and travel is zero.
		using namespace OSF::Locomotion::Config;
		const auto natural = FeelProfile::MakePreset(FeelPreset::kNatural);
		// A short reverse tap from a jog can have the speed of a walk
		// brake before the running foot has had a chance to plant.
		{
			QueryFeatures q{};
			q.springStops = true;
			q.actualSpeedXY = 2.80f;
			q.predictedStopDistM = 0.40f;
			q.stopFacing = { .style = StopStyle::kLeft180, .turnCw = -173 * kDegToRad, .fromTurn = true };
			ClipEntry run{};
			run.isStop = true;
			run.stopStyle = q.stopFacing.style;
			run.gait = ClipGait::kRunStop;
			auto walk = run;
			walk.gait = ClipGait::kWalk;
			Check(MotionMatcher::IsClipAllowedForQuery(run, q) && !MotionMatcher::IsClipAllowedForQuery(walk, q),
				"Early release from a jogging reversal keeps the running brake");
			q.stopFacing.turnCw = -150 * kDegToRad;
			Check(MotionMatcher::IsClipAllowedForQuery(walk, q) && MotionMatcher::IsClipAllowedForQuery(run, q),
				"After the initial turn both braking gaits can compete");
			q.actualSpeedXY = 1.0f;
			q.stopFacing.turnCw = -173 * kDegToRad;
			Check(MotionMatcher::IsClipAllowedForQuery(walk, q) && !MotionMatcher::IsClipAllowedForQuery(run, q),
				"A slow reversal still selects a walking brake");
		}
		{
			const auto turn = std::find_if(db.clips.begin(), db.clips.end(), [](const auto& c) {
				return c.name == "M_Relaxed_Run_Turn_L_090_Rfoot";
			});
			Check(turn != db.clips.end(), "Jog restart fixture is available");
			if (turn != db.clips.end()) {
				const auto idx = static_cast<int>(turn - db.clips.begin());
				QueryFeatures q{};
				q.springStops = q.isMoving = true;
				q.actualSpeedXY = q.desiredSpeedXY = q.smoothedSpeedXY = OSF::Locomotion::Movement::kJogSpeedMps;
				Check(!MotionMatcher::Search(db, q, idx, 44).switched &&
					MotionMatcher::Search(db, q, idx, 47).switched,
					"Jog cut leaves the airborne handoff on the next plant");
				FootLockController::Config lock{};
				ConfigurePivotFootLock(lock, *turn, q, 1.0f);
				Check(lock.lockStrength > 0.95f, "High exit speed preserves support during a jog cut");
				q.slopeState = 1;
				FootLockController::Config slope{};
				ConfigurePivotFootLock(slope, *turn, q, 1.0f);
				Check(slope.lockStrength == 0.0f, "Flat pivot support stays out of slope handling");
				q.slopeState = 0;
				const auto footLock = [&](ClipGait gait, bool half, float speed, float weight = 1.0f) {
					const auto clip = std::find_if(db.clips.begin(), db.clips.end(), [&](const ClipEntry& c) {
						return c.isTurn && c.isTurn180 == half && c.gait == gait;
					});
					Check(clip != db.clips.end(), "Turn foot lock fixture is available");
					q.actualSpeedXY = speed;
					FootLockController::Config cfg{};
					if (clip != db.clips.end()) ConfigurePivotFootLock(cfg, *clip, q, weight);
					return cfg;
				};
				using OSF::Locomotion::Movement::kSprintSpeedMps;
				const float defaultDriftM = FootLockController::Config{}.maxHorizontalDriftM;
				for (const bool half : { false, true }) {
					const auto walk = footLock(ClipGait::kWalk, half, 1.2f);
					Check(walk.lockStrength == 1.0f && walk.maxHorizontalDriftM == 0.35f,
						"A walking turn keeps its planted foot through a wider drift");
				}
				Check(footLock(ClipGait::kSprint, false, kSprintSpeedMps).lockStrength == 1.0f, "A sprint cut locks its planted foot");
				Check(footLock(ClipGait::kSprint, false, kSprintSpeedMps, 0.4f).lockStrength == 0.0f,
					"A sprint cut leaves the swinging foot free until the turn owns the pose");
				Check(footLock(ClipGait::kSprint, true, kSprintSpeedMps).lockStrength == 0.0f, "A sprint reversal stays unlocked at speed");
				q.springStops = false;
				Check(footLock(ClipGait::kWalk, true, 1.2f).maxHorizontalDriftM == defaultDriftM &&
					footLock(ClipGait::kSprint, false, kSprintSpeedMps).lockStrength == 0.0f,
					"Presets without spring stops keep the ordinary turn foot lock");
				q.springStops = true;
				q.actualSpeedXY = OSF::Locomotion::Movement::kJogSpeedMps;
				q.desiredSpeedXY = 0;
				q.isMoving = false;
				q.stopFacing.style = StopStyle::kLeft90;
				const auto release = MotionMatcher::Search(db, q, idx, 44, true);
				Check(release.switched && db.clips[release.clipIndex].RefacingStop(),
					"Releasing during flight can brake before landing");
			}
		}
		for (int side : { -1, 1 }) {
			const auto it = std::find_if(db.clips.begin(), db.clips.end(), [side](const ClipEntry& c) {
				return c.isTurn && c.isTurn180 && c.gait == ClipGait::kWalk && c.turnDir == side;
			});
			if (it == db.clips.end()) {
				Check(false, "Walking reversals need both turn directions");
				continue;
			}
			const auto current = static_cast<std::int32_t>(it - db.clips.begin());
			for (int remaining : { 90, 165 }) {
				const float angle = side * remaining * kDegToRad;
				TrajectoryPredictor tp;
				QueryFeatures q{};
				for (int i = 0; i <= 24; ++i) {
					const float input = i < 24 ? 1.0f : 0.0f;
					tp.UpdateHistory({ .timeSec = i / 60.0, .moveX = input * std::sin(angle),
						.moveY = input * std::cos(angle), .walkMode = i < 24, .hasAuthVel = true, .simDtSec = 1.0f / 60,
						.outgoing = &*it }, q, natural.trajectory);
				}
				tp.PredictFuture(q);
				Check(q.stopFacing.fromTurn && Near(q.stopFacing.turnCw, angle),
					"Releasing at zero speed preserves the signed pivot target");
				const auto match = MotionMatcher::Search(db, q, current, 46, true);
				const auto& plant = db.clips[match.clipIndex];
				Check(match.switched && plant.isStandTurn && plant.turnDir == side &&
					plant.isTurn180 == (remaining == 165) && match.localFrame == 0,
					"A planted reversal selects the standing turn with the remaining angle and side");
				StopRotation rotation;
				rotation.Begin(db, plant, q.stopFacing, 0.50f * side, 0.0f);
				Check(Near(WrapPi(rotation.HeadingAt(db, plant, plant.DurationSec()) - angle), 0),
					"Standing turn finishes at the visual target without applying capsule yaw twice");
				q.predictedStopDistM = 0.18f;
				const auto brake = MotionMatcher::Search(db, q, current, 46, true);
				Check(db.clips[brake.clipIndex].RefacingStop(), "A travelling pivot needs a braking step");
				q.stopFacing = {};
				Check(!MotionMatcher::Search(db, q, match.clipIndex, 4).switched,
					"Plant finishes even after release history expires");
				q.isMoving = true;
				q.desiredSpeedXY = 1.65f;
				const auto resume = MotionMatcher::Search(db, q, match.clipIndex, 4, true);
				Check(resume.switched && !db.clips[resume.clipIndex].isStandTurn,
					"Movement interrupts a standing pivot immediately");
			}
			for (int hz : { 30, 60, 120, 144 }) {
				TrajectoryPredictor tp;
				QueryFeatures q{};
				const float dt = 1.0f / hz;
				int onset = -1;
				for (int i = -hz / 2; i <= hz / 10; ++i) {
					tp.UpdateHistory({ .timeSec = 1.0 + i * dt, .capY = i * dt, .moveX = i >= 0 ? float(side) : 0.0f,
						.moveY = i < 0 ? 1.0f : 0.0f, .walkMode = true, .hasAuthVel = true,
						.authVelY = 1 }, q, natural.trajectory);
					if (q.sustainedCut90 && onset < 0) onset = i;
				}
				Check(onset > 0 && onset * dt <= 0.032f + dt,
					"A walking cut filters the first input sample and responds within one step of 32 ms");
			}
		}
		const auto release = [](int heldFrames, bool sprint, bool crouch, int neutralFrames) {
			TrajectoryPredictor pred;
			QueryFeatures q{};
			const float speed = sprint ? 7.0f : 1.0f;
			for (int i = 0; i < heldFrames + neutralFrames; ++i) {
				const bool moving = i < heldFrames;
				pred.UpdateHistory({ .timeSec = i / 60.0, .capY = std::min(i, heldFrames) * speed / 60.0f,
					.camYawRad = 1.57f, .moveY = moving ? 1.0f : 0.0f, .sprintHeld = moving && sprint,
					.isCrouching = crouch, .hasAuthVel = true, .authVelY = moving ? speed : 0.0f }, q);
			}
			return q.stopFacing.style;
		};
		Check(release(24, false, false, 5) == StopStyle::kRight90 &&
			release(24, false, false, 14) == StopStyle::kForward,
			"Instant braking preserves the last stride through debounce only");
		Check(release(5, false, false, 1) == StopStyle::kForward &&
			release(24, true, false, 1) == StopStyle::kForward &&
			release(24, false, true, 1) == StopStyle::kForward,
			"Short taps, sprint releases and crouch do not request an upright pivot");
		for (const int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.0f / hz;
			SmoothMover brake, turn;
			brake.SeedVelocity(0, 4);
			turn.SeedVelocity(0, 4);
			RootMotionDrive drive{};
			drive.mode = RootMotionMode::kStopFacing;
			drive.stopHeadingRad = 1.5f;
			float heading = 0.0f;
			for (int i = 0; i < hz; ++i) {
				const float step = i == 2 ? 0.05f : dt;
				const auto plain = brake.Step(0, 0, false, false, 0, 0, step);
				const auto out = turn.Step(0, 0, false, false, 0, heading, step, {}, false, drive);
				// The captured native commit discarded yaw with neutral input.
				// Exercise both the fresh XY path and an already remapped delta.
				const float wanted = out.yawVelRadS * step;
				float yaw = 0, x = 0.03f, y = 0.06f;
				out.stopHeading.Commit(heading, step, 0.0f, yaw, true, x, y);
				Check(Near(yaw, wanted) && Near(x * std::cos(yaw) + y * std::sin(yaw), 0.03f) &&
					Near(-x * std::sin(yaw) + y * std::cos(yaw), 0.06f),
					"Stop commit restores neutral yaw and keeps the world-space delta intact");
				float nativeYaw = wanted;
				out.stopHeading.Commit(heading, step, 0.0f, nativeYaw, false, x, y);
				Check(Near(nativeYaw, yaw), "Stop commit does not double native rotation");
				float interrupted = -0.023f;
				out.stopHeading.Commit(heading, step, 1.0f, interrupted, true, x, y);
				Check(interrupted == -0.023f, "Input arriving between filter and commit cancels the stop correction");
				heading += yaw;
				Check(Near(plain.velX, out.velX) && Near(plain.velY, out.velY) && std::abs(out.yawVelRadS) <= 9.01f,
					"Heading drive preserves the entire braking trajectory and respects the rate limit");
			}
			Check(Near(heading, 1.5f), "Repeated target reads converge without accumulating extra rotation");
			drive.stopHeadingRad = -1.0f;
			Check(turn.Step(0, 0, false, false, 0, heading, dt, {}, true, drive).yawVelRadS == 0,
				"Changing stance suppresses a stale stop heading");
			Check(turn.Step(0, 1, false, false, heading, heading, dt, {}, false, drive).yawVelRadS == 0,
				"Resumed movement ignores stale stop heading");

			SmoothMover crouched;
			drive.mode = RootMotionMode::kCrouchStopFacing;
			drive.hasYawRate = true;
			drive.yawRateCw = -4.f;
			const auto& cfg = natural.mover;
			const auto plant = crouched.Step(0, 0, false, false, 0, 0, dt, cfg, true, drive);
			Check(plant.stopHeading.Active() && plant.stopHeading.crouching && plant.yawVelRadS < 0.f &&
				plant.speed == 0.f, "A crouch plant continues turning at rest without adding travel");
			Check(!crouched.Step(0, 0, false, false, 0, 0, dt, cfg, false, drive).stopHeading.Active() &&
				!crouched.Step(0, 0, false, false, 0, 0, dt, cfg, true, drive, 1.f, 0.f).stopHeading.Active() &&
				!crouched.Step(0, 1, false, false, 0, 0, dt, cfg, true, drive).stopHeading.Active(),
				"Standing up, locking movement or resuming input cancels the crouch heading");
		}
	}

	void TestStopFeelAndPhaseContinuity()
	{
		std::printf("Testing stop feel, foot-phase continuity, settle timing, and lean suppression...\n");
		MotionDatabase db;
		std::string err;
		if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err)) {
			std::fprintf(stderr, "FAIL: Could not load holstered.mmdb: %s\n", err.c_str());
			++g_failures;
			return;
		}

		// 1. Verify precomputed stopSettleFrame on all 34 standing Stop clips:
		//    must sit at ~0 m/s with both feet firmly planted AFTER the post-zero repositioning step,
		//    matching M_Relaxed_Stand_Idle_Loop feet within <= 4.5 cm (eliminates 14..25 cm Stop->Idle foot snap!).
		const auto idleClipIt = std::find_if(db.clips.begin(), db.clips.end(), [](const ClipEntry& c) {
			return c.name == "M_Relaxed_Stand_Idle_Loop";
		});
		Check(idleClipIt != db.clips.end(), "Found M_Relaxed_Stand_Idle_Loop for stopSettleFrame check");
		const auto& idleFr = db.frames[idleClipIt->startFrameIndex];
		int checkedStandingStops = 0;
		for (const auto& c : db.clips) {
			if (!c.isStop || c.isCrouch) continue;
			++checkedStandingStops;
			const std::uint32_t sf = MotionMatcher::StopSettleFrame(c);
			Check(c.stopSettleFrame > 0u && sf >= c.stopZeroSpeedFrame && sf < c.frameCount,
				"Standing Stop clip precomputes valid post-zero full-settle stopSettleFrame");
			const auto& fr = db.frames[c.startFrameIndex + std::min<std::uint32_t>(sf, c.frameCount - 1u)];
			const float dL = std::hypot(fr.lFootLocal[0] - idleFr.lFootLocal[0], fr.lFootLocal[1] - idleFr.lFootLocal[1]);
			const float dR = std::hypot(fr.rFootLocal[0] - idleFr.rFootLocal[0], fr.rFootLocal[1] - idleFr.rFootLocal[1]);
			Check(fr.rootSpeedXY < 0.05f && fr.contactL >= 0.75f && fr.contactR >= 0.75f &&
			      dL <= 0.045f && dR <= 0.045f,
				"Precomputed stopSettleFrame sits at 0 m/s with both feet planted within <= 4.5 cm of Stand_Idle_Loop");
			std::printf("  stopSettleFrame: %-30s -> f=%u (spd=%.2f, cL=%.2f, cR=%.2f, idleErr=%.1f/%.1f cm)\n",
				c.name.c_str(), sf, fr.rootSpeedXY, fr.contactL, fr.contactR, dL * 100.0f, dR * 100.0f);
		}
		Check(checkedStandingStops == 34, "Verified precomputed stopSettleFrame across all 34 standing Stop clips");

		// 2. Verify Snappy / Natural / Weighted Stop gait & foot-phase continuity!
		//    Use exact Run_Loop_F f=24 pose (L foot planted behind LFy=-0.16, R foot high in swing RFy=-0.49 z=0.54):
		//    - Weighted (Smooth) jog stop -> Run_Stop_F_Rfoot (exact matching leg, 0.86 m full GASP settle)
		//    - Natural jog stop -> upright plant on the incoming swing foot
		//    - Natural walk stop (1.70 m/s -> 45 ms debounce -> ~1.15 m/s) -> upright Walk_Stop_F
		//    - Snappy jog stop (4.25 m/s -> 35 ms debounce -> ~2.67 m/s) -> upright Walk_Stop_F (0.29 m arcade halt!)
		//    - Natural sprint stop (6.35 m/s -> 45 ms debounce -> ~5.21 m/s) -> Sprint_Stop_F
		std::int32_t runLoopIdx = -1;
		for (std::size_t i = 0; i < db.clips.size(); ++i) {
			if (db.clips[i].name == "M_Relaxed_Run_Loop_F") {
				runLoopIdx = static_cast<std::int32_t>(i);
				break;
			}
		}
		Check(runLoopIdx >= 0, "Found M_Relaxed_Run_Loop_F");
		if (runLoopIdx >= 0) {
			const auto snapCfg = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kSnappy);
			const auto respCfg = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kNatural);
			const auto smoothCfg = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kWeighted);
			Check(snapCfg.trajectory.crispStops && respCfg.trajectory.crispStops && !smoothCfg.trajectory.crispStops,
				"Snappy & Natural enable crispStops while Smooth preserves weighted UE5 GASP stops");

			const auto& rl24 = db.frames[db.clips[static_cast<std::size_t>(runLoopIdx)].startFrameIndex + 24u];
			constexpr float dt = 1.0f / 60.0f;

			// A 35 ms debounce falls between two neutral samples at 30 Hz.
			{
				QueryFeatures q{};
				q.crispStops = true;
				q.actualSpeedXY = 2.1f;
				q.profileJogSpeedMps = 3.83f;
				q.predictedStopDistM = 0.13f;
				q.predictedStopTimeSec = 0.13f;
				const auto ready = [&](double neutral, float step) {
					return MotionMatcher::StopReady(q, &db.clips[runLoopIdx], neutral, snapCfg.stopDebounceSec, step);
				};
				constexpr float tick = 1.0f / 30.0f;
				Check(!ready(0.0, tick) && !ready(0.0, 0.1f), "A single neutral sample cannot start a jog stop");
				Check(ready(tick, tick) && q.earlyJogStop, "Snappy uses the nearest neutral sample on a short jog brake");
				Check(!ready(2 * dt, dt) && !q.earlyJogStop && ready(3 * dt, dt) && !q.earlyJogStop,
					"60 Hz retains the full debounce and normal fade");
				q.walkMode = true;
				Check(!ready(tick, tick), "Walking retains the full debounce");
				q.walkMode = false;
				q.brakingFromSprint = true;
				Check(!ready(tick, tick), "A slowing sprint cannot become a short jog brake");
				q.brakingFromSprint = false;
				q.springStops = true;
				Check(!ready(tick, tick), "Natural retains the full debounce");
				q.springStops = false;
				q.crispStops = false;
				Check(!ready(tick, tick), "Weighted retains the full debounce");
			}

			// 2a. Smooth Weighted jog stop from Run_Loop f=24 (even after braking down to 2.5 m/s):
			//     must match Rfoot (not opposite-leg Lfoot 60cm away!).
			{
				TrajectoryPredictor tp;
				QueryFeatures q{};
				float y = 0.0f;
				for (int i = 0; i < 20; ++i) {
					y += 2.60f * dt;
					tp.UpdateAndPredict({ .timeSec = i * dt, .capY = y }, q, smoothCfg.trajectory);
				}
				std::memcpy(q.lFootLocal, rl24.lFootLocal, sizeof(q.lFootLocal));
				std::memcpy(q.rFootLocal, rl24.rFootLocal, sizeof(q.rFootLocal));
				std::memcpy(q.lFootVel, rl24.lFootVel, sizeof(q.lFootVel));
				std::memcpy(q.rFootVel, rl24.rFootVel, sizeof(q.rFootVel));
				const auto res = MotionMatcher::Search(db, q, runLoopIdx, 24, /*forceImmediateSwitch=*/true);
				const auto& chosen = db.clips[res.clipIndex];
				const auto& cFr = db.frames[chosen.startFrameIndex + res.localFrame];
				const float lfErr = std::hypot(cFr.lFootLocal[0] - rl24.lFootLocal[0], cFr.lFootLocal[1] - rl24.lFootLocal[1]);
				std::printf("  Smooth stop @ Run_Loop f=24 -> %s f=%u (LF_err=%.2fm)\n",
					chosen.name.c_str(), res.localFrame, lfErr);
				Check(Contains(chosen.name, "Run_Stop_F_Rfoot") && lfErr < 0.35f,
					"Smooth Weighted stop matches live foot phase (Run_Stop_F_Rfoot, zero 60cm opposite-foot slam)");
			}

			// 2b. On either side the raised foot is still behind at release, but lands next.
			for (const auto phase : { 13u, 24u }) {
				const bool rightSwing = phase == 24u;
				const auto& pose = db.frames[db.clips[runLoopIdx].startFrameIndex + phase];
				OSF::Locomotion::Movement::SmoothMover sm;
				TrajectoryPredictor tp;
				sm.SyncFromActual(0.0f, 0.0f, 0.0f, rightSwing ? 4.25f : OSF::Locomotion::Movement::kJogSpeedMps);
				QueryFeatures q{};
				float capY = 0.0f;
				const int debFrames = std::max(1, static_cast<int>(std::ceil(respCfg.stopDebounceSec / dt)));
				for (int i = 0; i < debFrames; ++i) {
					const auto o = sm.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, respCfg.mover);
					capY += o.velY * dt;
					const auto brakeState = sm.CapturePredictionState();
					tp.UpdateAndPredict({ .timeSec = i * dt, .capY = capY, .hasAuthVel = true, .authVelX = o.velX,
						.authVelY = o.velY, .simDtSec = dt, .moverState = &brakeState }, q, respCfg.trajectory);
				}
				std::memcpy(q.lFootLocal, pose.lFootLocal, sizeof(q.lFootLocal));
				std::memcpy(q.rFootLocal, pose.rFootLocal, sizeof(q.rFootLocal));
				std::memcpy(q.lFootVel, pose.lFootVel, sizeof(q.lFootVel));
				std::memcpy(q.rFootVel, pose.rFootVel, sizeof(q.rFootVel));
				const auto res = MotionMatcher::Search(db, q, runLoopIdx, phase, /*forceImmediateSwitch=*/true);
				const auto& chosen = db.clips[res.clipIndex];
				const auto& cFr = db.frames[chosen.startFrameIndex + res.localFrame];
				const auto* from = rightSwing ? pose.lFootLocal : pose.rFootLocal;
				const auto* to = rightSwing ? cFr.lFootLocal : cFr.rFootLocal;
				const float error = std::hypot(to[0] - from[0], to[1] - from[1]);
				std::printf("  Natural W-jog stop (spd=%.2f) -> %s f=%u (stance error=%.2fm, settle=%u)\n",
					q.actualSpeedXY, chosen.name.c_str(), res.localFrame, error, MotionMatcher::StopSettleFrame(chosen));
				Check(Contains(chosen.name, rightSwing ? "Run_Stop_F_Rfoot" : "Run_Stop_F_Lfoot") && error < 0.35f,
					"Natural W-jog stop matches the incoming running stride");
				q.predictedStopDistM = 1.0f;
				const auto longBrake = MotionMatcher::Search(db, q, runLoopIdx, phase, true);
				Check(db.clips[longBrake.clipIndex].gait == ClipGait::kRunStop,
					"A long braking distance still uses the full run stop");
			}

			// 2b2. Snappy normal W jog stop (4.25 m/s -> 35 ms debounce -> ~2.67 m/s):
			//      must pick crisp upright Walk_Stop_F for immediate 0.29 m action-RPG halt.
			{
				OSF::Locomotion::Movement::SmoothMover sm;
				TrajectoryPredictor tp;
				sm.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
				QueryFeatures q{};
				float capY = 0.0f;
				const int debFrames = std::max(1, static_cast<int>(std::ceil(snapCfg.stopDebounceSec / dt)));
				for (int i = 0; i < debFrames; ++i) {
					const auto o = sm.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, snapCfg.mover);
					capY += o.velY * dt;
					tp.UpdateAndPredict({ .timeSec = i * dt, .capY = capY, .hasAuthVel = true, .authVelX = o.velX,
						.authVelY = o.velY }, q, snapCfg.trajectory);
				}
				std::memcpy(q.lFootLocal, rl24.lFootLocal, sizeof(q.lFootLocal));
				std::memcpy(q.rFootLocal, rl24.rFootLocal, sizeof(q.rFootLocal));
				std::memcpy(q.lFootVel, rl24.lFootVel, sizeof(q.lFootVel));
				std::memcpy(q.rFootVel, rl24.rFootVel, sizeof(q.rFootVel));
				const auto res = MotionMatcher::Search(db, q, runLoopIdx, 24, /*forceImmediateSwitch=*/true);
				const auto& chosen = db.clips[res.clipIndex];
				std::printf("  Snappy W-jog stop (spd=%.2f) -> %s f=%u (settle=%u)\n",
					q.actualSpeedXY, chosen.name.c_str(), res.localFrame, MotionMatcher::StopSettleFrame(chosen));
				Check(Contains(chosen.name, "Walk_Stop_F") && res.localFrame >= 35u,
					"Snappy W-jog stop selects crisp upright Walk_Stop_F in braking window");
			}

			// 2c. Feed the last sprint sample before release. After debounce, speed
			// alone is ambiguous between a braking sprint and a full jog.
			{
				OSF::Locomotion::Movement::SmoothMover sm;
				TrajectoryPredictor tp;
				const float approach = respCfg.mover.sprintSpeedMps;
				sm.SyncFromActual(0.0f, 0.0f, 0.0f, approach);
				QueryFeatures q{};
				float capY = 0.0f;
				tp.UpdateAndPredict({ .capY = capY, .moveY = 1.0f, .sprintHeld = true, .hasAuthVel = true,
					.authVelY = approach }, q, respCfg.trajectory);
				const int debFrames = std::max(1, static_cast<int>(std::ceil(respCfg.stopDebounceSec / dt)));
				for (int i = 0; i < debFrames; ++i) {
					const auto o = sm.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, respCfg.mover);
					capY += o.velY * dt;
					const auto brakeState = sm.CapturePredictionState();
					tp.UpdateAndPredict({ .timeSec = (i + 1) * dt, .capY = capY, .hasAuthVel = true, .authVelX = o.velX,
						.authVelY = o.velY, .simDtSec = dt, .moverState = &brakeState }, q, respCfg.trajectory);
				}
				const auto res = MotionMatcher::Search(db, q, runLoopIdx, 24, /*forceImmediateSwitch=*/true);
				std::printf("  Natural Sprint stop (spd=%.2f) -> %s f=%u\n",
					q.actualSpeedXY, db.clips[res.clipIndex].name.c_str(), res.localFrame);
				Check(Contains(db.clips[res.clipIndex].name, "Sprint_Stop_F"),
					"Natural sprint release preserves Sprint_Stop_F through debounce");
			}
		}

		// 3. ComputeGroundedPlayRate on primary Stop clips: never drops into 0.72x slow-mo when capsule brakes ahead!
		{
			const float rateRespBrake = MotionMatcher::ComputeGroundedPlayRate(
				/*actual=*/0.15f, /*clipRoot=*/1.60f, 1.0f, false, false, false, false, 1.0f,
				/*fadingOut=*/false, /*isStop=*/true, /*crispStops=*/true);
			const float rateRespSettle = MotionMatcher::ComputeGroundedPlayRate(
				/*actual=*/0.0f, /*clipRoot=*/0.02f, 1.0f, false, false, false, false, 1.0f,
				/*fadingOut=*/false, /*isStop=*/true, /*crispStops=*/true);
			const float rateSmoothBrake = MotionMatcher::ComputeGroundedPlayRate(
				/*actual=*/0.20f, /*clipRoot=*/1.40f, 1.0f, false, false, false, false, 1.0f,
				/*fadingOut=*/false, /*isStop=*/true, /*crispStops=*/false);
			std::printf("  Stop PlayRate: respBrake=%.2fx respSettle=%.2fx smoothBrake=%.2fx\n",
				rateRespBrake, rateRespSettle, rateSmoothBrake);
			Check(rateRespBrake >= 1.20f && rateRespBrake <= 1.35f,
				"Natural primary Stop accelerates smoothly (1.20..1.35x) to catch up to stopped capsule");
			Check(rateRespSettle >= 1.05f && rateRespSettle <= 1.15f,
				"Natural Stop settle plays briskly (~1.08x) without sluggish slow-mo");
			Check(rateSmoothBrake >= 1.00f && rateSmoothBrake <= 1.15f,
				"Smooth primary Stop never drops into < 1.0x slow-motion");
		}

		// 4. AdditiveLeanAndLookController with leanWeight=0.0f during abrupt -14 m/s^2 stop produces zero brake whip.
		{
			AdditiveLeanAndLookController lean;
			UpperBodyChainIndices emptyChain{};
			std::vector<InertialPoseJoint> dummyPose;
			constexpr float dt = 1.0f / 60.0f;
			float v = 4.25f;
			for (int i = 0; i < 20; ++i) {
				v = std::max(0.0f, v - 14.0f * dt);
				lean.UpdateAndApply(dummyPose, emptyChain, 0.0f, 0.0f, v, 0.0f, 0.0f, 0.0f,
					/*hasMoveInput=*/false, dt, {}, nullptr, /*leanWeight=*/0.0f);
			}
			Check(std::abs(lean.MocapLeanY()) < 1e-4f && std::abs(lean.AccelPitchRad()) < 1e-4f,
				"Suppressing leanWeight=0 during stop braking yields exact 0.0 additive backward lean");
		}
	}

	// Run the same per-joint Ozz blend as the driver in both offline paths.
	struct StopBlendWeights
	{
		std::vector<ozz::math::SimdFloat4> factors;
		std::array<std::vector<ozz::math::SimdFloat4>, BlendStack::kMaxSlots> weights;

		StopBlendWeights(const std::unordered_map<std::string, int>& joints, std::size_t count)
		{
			std::vector<std::uint8_t> tiers(count * 4);
			for (const auto& [name, index] : joints) tiers[index] = BlendTier(name);
			BuildBlendTierFactors(tiers, count, factors);
			for (auto& w : weights) w.resize(count);
		}

		void Apply(ozz::animation::BlendingJob::Layer& layer, BlendStack& stack, std::size_t i)
		{
			const auto& slot = stack.MutableSlots()[i];
			layer.weight = slot.weight;
			if (!stack.HasSplitUpperWeights()) return;
			FillSplitJointWeights(factors, slot.weight, slot.upperWeight, weights[i]);
			layer.weight = 1.0f;
			layer.joint_weights = ozz::make_span(weights[i]);
		}
	};

	// Measure the composed foot independently of IK lock flags.
	struct JogStopTrace
	{
		float ankleDrift = 0.0f, toeDrift = 0.0f, peakSpeed = 0.0f;
		float swingPath = 0.0f, swingDetour = 0.0f;
		int samples = 0;
		bool lifted = false, replanted = false;
		Vec3 plantedAnkle{}, plantedToe{}, liftAnkle{};

		void Observe(float dt, float contact, const Vec3& prev, const Vec3& ankle, const Vec3& toe)
		{
			if (replanted) return;
			constexpr FootLockController::Config limits{};
			if (!lifted && contact < limits.releaseThreshold) {
				lifted = true;
				liftAnkle = prev;
			}
			if (!lifted) {
				// The step into the first sample still belongs to the landing.
				if (samples++ == 0) {
					plantedAnkle = ankle;
					plantedToe = toe;
				} else {
					peakSpeed = std::max(peakSpeed, LengthXY(ankle - prev) / dt);
				}
				ankleDrift = std::max(ankleDrift, LengthXY(ankle - plantedAnkle));
				toeDrift = std::max(toeDrift, LengthXY(toe - plantedToe));
			} else {
				swingPath += LengthXY(ankle - prev);
				if (contact >= limits.acquireThreshold) {
					replanted = true;
					swingDetour = swingPath - LengthXY(ankle - liftAnkle);
				}
			}
		}

		void Print() const
		{
			std::printf("  Braking plant: ankle %.2f cm, toe %.2f cm, peak %.2f m/s, swing detour %.2f cm, samples %d, replanted %d\n",
				100 * ankleDrift, 100 * toeDrift, peakSpeed, 100 * swingDetour, samples, replanted);
		}
	};

	Vec3 WorldToe(const Transform& actor, const LegFkSnapshot& fk, const InertialPoseJoint& toe)
	{
		return TransformPoint(actor, fk.footPos + OSF::Locomotion::RigMath::QuatRotate(fk.footRot, { toe.pos[0], toe.pos[1], toe.pos[2] }));
	}

	struct WalkStopTrace
	{
		int support = -1;
		Vec3 anchor{}, toe{}, forward{};
		bool toeDown = false;
		bool lifted = false;
		Vec3 landing{};
		float landingDrift = 0.0f, returnTravel = 0.0f;
		float drift = 0.0f, toeDrift = 0.0f, rise = 0.0f, separation = 0.0f, gap = 0.0f, retreat = 0.0f;
		int samples = 0;

		void Begin(int side, const Transform& root, Vec3 l, Vec3 r, Vec3 leadToe)
		{
			*this = {};
			support = side;
			anchor = side == 0 ? l : r;
			toe = leadToe;
			toeDown = toe.z <= 0.04f;
			forward = root.row1;
			separation = gap = Dot(anchor - (side == 0 ? r : l), forward);
		}

		void Observe(Vec3 l, Vec3 r, Vec3 leadToe, float recovery)
		{
			const auto lead = support == 0 ? l : r;
			if (recovery > 0.0f || lifted) {
				const auto other = support == 0 ? r : l;
				if (!lifted) landing = other;
				lifted = true;
				landingDrift = std::max(landingDrift, LengthXY(other - landing));
				returnTravel = std::max(returnTravel, Dot(anchor - lead, forward));
				return;
			}
			drift = std::max(drift, LengthXY(lead - anchor));
			// A heel strike starts with the ball above ground. Measure the
			// ankle immediately and the toe from its own first contact.
			if (!toeDown && leadToe.z <= 0.04f) {
				toe = leadToe;
				toeDown = true;
			}
			if (toeDown) toeDrift = std::max(toeDrift, LengthXY(leadToe - toe));
			rise = std::max(rise, lead.z - anchor.z);
			gap = Dot(anchor - (support == 0 ? r : l), forward);
			retreat = std::max(retreat, gap - separation);
			++samples;
		}

		void Print() const
		{
			std::printf("  Walk plant %c: ankle %.2f cm, toe %.2f cm, lift %.2f cm, gap %.1f -> %.1f cm, retreat %.1f cm, samples %d\n",
				support == 0 ? 'L' : 'R', 100 * drift, 100 * toeDrift, 100 * rise, 100 * separation, 100 * gap, 100 * retreat, samples);
			if (lifted) std::printf("  Walk recovery: step back %.2f cm, supporting ankle drift %.2f cm\n", returnTravel * 100, landingDrift * 100);
		}
	};

	// Measure from the last displayed stance, before the new clip gets a
	// chance to acquire its own pins. Test both feet independent of clip tags.
	struct WalkRestartTrace
	{
		Vec3 anchors[2]{}, forward{}, hips{};
		float retreat[2]{}, advance[2]{}, stanceDrift[2]{}, bodyRetreat = 0.0f;
		float duration = 0.0f;

		void Begin(Vec3 l, Vec3 r, Vec3 body, Vec3 dir)
		{
			*this = {};
			anchors[0] = l;
			anchors[1] = r;
			hips = body;
			forward = dir;
		}

		void Observe(float dt, Vec3 l, Vec3 r, Vec3 body)
		{
			duration += dt;
			for (int i = 0; i < 2; ++i) {
				const float travel = Dot((i == 0 ? l : r) - anchors[i], forward);
				retreat[i] = std::max(retreat[i], -travel);
				advance[i] = std::max(advance[i], travel);
				// One foot should support the first step for the entire interval.
				if (duration <= 0.30f)
					stanceDrift[i] = std::max(stanceDrift[i], LengthXY((i == 0 ? l : r) - anchors[i]));
			}
			bodyRetreat = std::max(bodyRetreat, Dot(hips - body, forward));
		}

		float SupportDrift() const { return std::min(stanceDrift[0], stanceDrift[1]); }

		void Print() const
		{
			std::printf("  Walk restart %.2fs: retreat L/R %.2f/%.2f cm, stance %.2f cm, hips %.2f cm, advance %.1f/%.1f cm\n",
				duration, retreat[0] * 100, retreat[1] * 100, SupportDrift() * 100, bodyRetreat * 100, advance[0] * 100, advance[1] * 100);
		}
	};

	struct ReplayRow
	{
		float dt, mx, my, camYaw, heading, capX, capY;
		double t;
		bool sprint = false;
		bool walk = false;
		bool crouch = false;
		bool jump = false;
		float floor = 0.0f;
	};
	struct ReplayFacing
	{
		float visual, capsule;
		bool arc, loop, turn, standing, refacing;
		Vec3 toe[2], ankle[2];
		float kneeWidth, thighGap;
		float pelvis, shoulders;
		float forwardSpeed;
		std::int32_t clip;
		bool landing;
		float contact[2];
	};

	// Records the replayed pose like an in-game bone capture, for tools/detect_pose_snaps.py.
	struct BoneRecorder
	{
		std::filesystem::path path;
		bool                  female = false;  // Arm clearance as the driver sets it up for a female player.

		ArmClearanceController   arms;
		ArmClearanceChainIndices armChain{};
		std::array<std::int16_t, OSF::Locomotion::Telemetry::kBoneTraceBoneCount> joints{};
		std::vector<OSF::Locomotion::Telemetry::BoneTraceFrame> frames;

		void Bind(const std::unordered_map<std::string, int>& byName, const ClipLibrary& lib)
		{
			namespace Trace = OSF::Locomotion::Telemetry;
			const auto find = [&](std::string_view name) {
				const auto it = byName.find(std::string(name));
				return it == byName.end() ? -1 : it->second;
			};
			for (std::size_t i = 0; i < joints.size(); ++i) joints[i] = static_cast<std::int16_t>(find(Trace::kBoneTraceNames[i]));
			armChain = ArmChain(byName, lib);
		}

		void Capture(const std::vector<InertialPoseJoint>& pose, const ClipLibrary& lib,
			OSF::Locomotion::Telemetry::BonePose* out, std::uint32_t& mask) const
		{
			OSF::Locomotion::Telemetry::CaptureActorSpacePose(pose.data(), lib.skeleton->joint_parents().data(), pose.size(), joints, out, mask);
		}

		void Capture(const std::vector<InertialPoseJoint>& pose, const ClipLibrary& lib, OSF::Locomotion::Telemetry::BoneTraceStage stage)
		{
			const auto i = static_cast<std::size_t>(stage);
			Capture(pose, lib, frames.back().stages[i], frames.back().validBoneMask[i]);
			frames.back().flags |= OSF::Locomotion::Telemetry::BoneTraceFlags::kHasStage0 << i;
		}

		// The game composes the final world pose. Here it is the placed pose at the actor's root.
		void PlaceInWorld()
		{
			using enum OSF::Locomotion::Telemetry::BoneTraceStage;
			auto& f = frames.back();
			constexpr auto local = static_cast<std::size_t>(kPostIK), world = static_cast<std::size_t>(kFinalWorld);
			const auto& root = f.actorRoot;
			for (std::size_t i = 0; i < joints.size(); ++i) {
				const auto& from = f.stages[local][i];
				auto& to = f.stages[world][i];
				const Vec3 p = OSF::Locomotion::RigMath::QuatRotate(root.rot, { from.pos[0], from.pos[1], from.pos[2] });
				to.pos[0] = root.pos[0] + p.x;
				to.pos[1] = root.pos[1] + p.y;
				to.pos[2] = root.pos[2] + p.z;
				OSF::Locomotion::Math::QuatMul(root.rot, from.rot, to.rot);
			}
			f.validBoneMask[world] = f.validBoneMask[local];
			f.flags |= OSF::Locomotion::Telemetry::BoneTraceFlags::kHasStage3;
		}
	};

	int ReplayMovement(const ResolvedBank& bank, const std::vector<ReplayRow>& rows,
		bool walk, std::vector<ReplayFacing>* facing, const std::filesystem::path& csvPath,
		bool verbose, const std::filesystem::path& posePath,
		const OSF::Locomotion::Config::FeelProfile& feel = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kNatural),
		BoneRecorder* bones = nullptr);

	int ReplayCaptureCsv(const std::filesystem::path& csvPath, bool verbose, bool walk,
		const std::filesystem::path& posePath, const std::filesystem::path& packPath,
		const std::filesystem::path& addonPath, const std::filesystem::path& bonesPath,
		Audience audience, float walkStride)
	{
		LocomotionPack pack;
		auto& db = pack.holsteredDb;
		auto& lib = pack.holsteredClips;
		std::string err;
		if (!packPath.empty()) {
			if (!pack.Load(packPath, err)) {
				std::fprintf(stderr, "Failed to load replay pack: %s\n", err.c_str());
				return 1;
			}
		} else {
			if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err)) {
				std::fprintf(stderr, "Failed to load holstered.mmdb: %s\n", err.c_str());
				return 1;
			}
			std::vector<std::string> rels;
			rels.reserve(db.clips.size());
			for (const auto& c : db.clips) rels.push_back(c.glbRelPath);
			if (!LoadClipLibrary(db.rootDir, rels, lib, err)) {
				std::fprintf(stderr, "Failed to load GLBs: %s\n", err.c_str());
				return 1;
			}
		}
		std::ifstream in(csvPath);
		if (!in) {
			std::fprintf(stderr, "Cannot open CSV: %s\n", csvPath.string().c_str());
			return 1;
		}
		std::string header;
		std::getline(in, header);
		std::unordered_map<std::string, std::size_t> columns;
		std::stringstream fields(header);
		std::size_t column = 0;
		for (std::string name; std::getline(fields, name, ',');)
			columns.emplace(name, column++);
		OSF::Locomotion::Movement::GaitSpeedResolver gait;
		std::vector<ReplayRow> rows;
		std::string line;
		while (std::getline(in, line)) {
			if (line.empty()) continue;
			std::vector<std::string> cols;
			std::stringstream ss(line);
			std::string tok;
			while (std::getline(ss, tok, ',')) cols.push_back(tok);
			if (cols.size() < 23) continue;
			// F7 records the raw input. A release can reach movement one sample
			// before that snapshot. Keep any newer direction change intact.
			const float mx = std::stof(cols[4]), my = std::stof(cols[5]);
			const auto value = [&](const char* key, float fallback = 0.0f) {
				const auto it = columns.find(key);
				if (it == columns.end() || it->second >= cols.size() || cols[it->second].empty()) return fallback;
				return std::stof(cols[it->second]);
			};
			const bool released = value("early_release") == 1 && !rows.empty() && rows.back().mx == mx && rows.back().my == my;
			// A held key can be denied by a walk cap. A toggled sprint can
			// continue long after key-up. Use the same keyboard gait resolver.
			const auto resolved = gait.Resolve({
				.inputMag = released ? 0.0f : std::hypot(mx, my),
				.sprinting = value("gv_sprint") > 0 || value("sprint") > 0,
				.vanillaOutSpeed = value("native_speed", 5.0f),
				.speedScale = value("speed_scale", 1.0f)
			});
			// F7 dt is wall time. During unobstructed movement the committed
			// local displacement has length |command| * simulation step.
			float dt = std::stof(cols[2]);
			const float speed = std::hypot(value("cmd_vel_x"), value("cmd_vel_y"));
			if (speed > 0.1f) {
				const float sim = std::hypot(value("commit_local_x"), value("commit_local_y")) / speed;
				if (sim >= 0.002f && sim <= 0.05f) dt = sim;
			}
			// The "crouch" input key can toggle a persistent stance. Read the stance separately.
			const bool crouching = value("crouching") > 0;
			rows.push_back({
				dt, released ? 0.0f : mx, released ? 0.0f : my,
				std::stof(cols[13]), std::stof(cols[22]), std::stof(cols[16]), std::stof(cols[17]),
				std::stod(cols[1]), !crouching && resolved.sprinting, !crouching && resolved.walkMode, crouching
			});
		}
		if (rows.empty()) return 1;
		ResolvedBank bank;
		bank.BindBase(BankKind::Holstered, std::move(db), std::move(lib));
		BoneRecorder bones{ .path = bonesPath };
		AnimPacks packs;
		const ResolvedBank* selected = &bank;
		if (audience != Audience::Universal) {
			ResolvedBank combat;
			combat.BindBase(BankKind::Combat, std::move(pack.combatDb), std::move(pack.combatClips));
			const auto report = packs.Load(addonPath, bank, combat);
			for (const auto& warning : report.warnings) std::fprintf(stderr, "Pack warning: %s\n", warning.c_str());
			if (report.loaded.empty() || !report.warnings.empty()) {
				std::fprintf(stderr, "Replay needs a valid, nonempty pack directory.\n");
				return 1;
			}
			bones.female = audience == Audience::Female;
			if (const auto* overrideBank = packs.Find(BankKind::Holstered, audience)) selected = overrideBank;
			if (verbose) {
				for (const auto& binding : selected->Bindings()) {
					if (binding.slot.empty()) continue;
					std::printf("Provider %.*s %s\n", static_cast<int>(binding.slot.size()), binding.slot.data(), binding.provider.c_str());
				}
			}
		} else if (!addonPath.empty() && !ApplyAddon(addonPath, bank, bones.female, err)) {
			std::fprintf(stderr, "Failed to load replay add-on: %s\n", err.c_str());
			return 1;
		}
		OSF::Locomotion::Config::Preferences prefs{};
		prefs.options.speedProfile = OSF::Locomotion::Config::SpeedProfile::kFastSprint;
		prefs.body.walkStride = walkStride;
		return ReplayMovement(*selected, rows, walk, nullptr, csvPath, verbose, posePath, prefs.Resolve(),
			bonesPath.empty() ? nullptr : &bones);
	}

	// Drive the shipped mover, clip selection and foot lock through recorded or scripted input.
	int ReplayMovement(const ResolvedBank& bank, const std::vector<ReplayRow>& rows,
		bool walk, std::vector<ReplayFacing>* facing, const std::filesystem::path& csvPath,
		bool verbose, const std::filesystem::path& posePath, const OSF::Locomotion::Config::FeelProfile& feel, BoneRecorder* bones)
	{
		const auto& db = bank.Database();
		const auto& lib = bank.Clips();
		auto byName = JointsByName(lib);
		if (!byName.contains("l_toe") || !byName.contains("r_toe")) {
			std::fprintf(stderr, "Replay requires both toe joints to measure foot contact.\n");
			return 1;
		}
		const LegChainIndices left{ byName["com"], byName["c_hips"], byName["l_thigh"], byName["l_calf"], byName["l_foot"], byName.at("l_toe") };
		const LegChainIndices right{ byName["com"], byName["c_hips"], byName["r_thigh"], byName["r_calf"], byName["r_foot"], byName.at("r_toe") };
		const int leftShoulder = byName.at("l_biceps"), rightShoulder = byName.at("r_biceps");
		const auto parents = lib.skeleton->joint_parents();
		if (bones) bones->Bind(byName, lib);
		JogStopTrace plantTrace;
		WalkStopTrace walkTrace;
		WalkRestartTrace restart;
		Vec3 prevHips{};
		bool restarting = false;

		std::ofstream pose;
		if (!posePath.empty()) {
			pose.open(posePath, std::ios::out | std::ios::noreplace);
			if (!pose) {
				std::fprintf(stderr, "Cannot create new pose trace %s\n", posePath.string().c_str());
				return 1;
			}
			pose << "frame,time_s,input_x,input_y,x_m,y_m,heading_rad,visual_rad,speed_mps,clip,phase,weight,"
			        "left_x_m,left_y_m,left_z_m,right_x_m,right_y_m,right_z_m,"
			        "left_contact,right_contact,left_lock,right_lock,"
			        "left_toe_x_m,left_toe_y_m,left_toe_z_m,right_toe_x_m,right_toe_y_m,right_toe_z_m,"
			        "sim_dt,body_rad,hips_x_m,hips_y_m,hips_z_m,knee_width_m,pelvis_rad,shoulders_rad\n";
		}

		using namespace OSF::Locomotion::Config;
		Body player(bank, feel, rows[0].capX, rows[0].capY, rows[0].heading);
		const auto& state = player.selection;
		const auto& bs = state->blendStack;
		const auto& orb = state->offsetRoot;
		const auto& footLock = state->footLock;
		auto& disp = player.Pose();
		const auto& sampled = player.sampled;
		const auto& q = player.query;
		const auto& out = player.move;
		FootSlipTracker slipTracker;

		int switches = 0, selfRewinds = 0, wrongDirFrames = 0, startAtHighSpd = 0, runInPlace = 0, shortArcs = 0, arcRun = 0;
		int highSlipContactFrames = 0;
		int slipWhileLocked = 0, slipWhileUnlockedLowStrength = 0, slipWhileUnlockedAwaiting = 0, slipWhileUnlockedOther = 0;
		int slipOnLoop = 0, slipOnTurn = 0, slipOnStart = 0, slipOnStop = 0;
		int slipPrinted = 0;
		bool hasPrevWorldFeet = false;
		Vec3 prevWL{}, prevWR{};
		bool prevContactL = false, prevContactR = false;
		std::size_t winStartL = 0, winStartR = 0;
		Vec3 winAnchorL{}, winAnchorR{};
		float winMaxL = 0.0f, winMaxR = 0.0f;

		for (std::size_t i = 0; i < rows.size(); ++i) {
			const auto& row = rows[i];
			const float dt = (i == 0) ? (1.0f / 60.0f) : std::clamp(row.dt, 0.002f, 0.05f);
			const double now = row.t;
			const float mx = row.mx, my = row.my, camYaw = row.camYaw;
			if (!player.Select({
					.timeSec = now,
					.dt = dt,
					.moveX = mx,
					.moveY = my,
					.cameraYaw = camYaw,
					.sprint = row.sprint,
					.walk = walk || row.walk,
					.crouch = row.crouch,
					.jump = row.jump,
					.floor = row.floor,
				})) {
				std::fprintf(stderr, "Clip selection produced no pose at frame %zu\n", i);
				return 1;
			}
			const auto& actClip = player.Clip();
			const bool walking = player.walking;
			const float capX = player.x, capY = player.y, hdg = player.heading, prevHdg = player.previousHeading;
			const std::int32_t prevC = player.previousClip, curC = state->currentClip;
			const float prevT = player.previousClipTime, curT = state->localTimeSec, playR = state->playRate;
			const auto cf = std::clamp<std::int32_t>(static_cast<std::int32_t>(std::lround(curT * actClip.fps)),
				0, static_cast<std::int32_t>(actClip.frameCount) - 1);
			if (sampled.SwitchedClip() && prevC >= 0) {
				++switches;
				const auto& from = db.clips[prevC];
				const auto fromFrame = std::min(static_cast<std::int32_t>(std::lround(prevT * from.fps)),
					static_cast<std::int32_t>(from.frameCount) - 1);
				const bool isSelfRw = curC == prevC && cf < fromFrame - 1;
				if (isSelfRw) ++selfRewinds;
				const float clipSpeed = db.frames[actClip.startFrameIndex + cf].rootSpeedXY;
				const bool isHiStart = actClip.isStart && out.speed > 1.0f && clipSpeed < 0.6f;
				if (isHiStart) ++startAtHighSpd;
				if (verbose) {
					std::printf("  [SW f=%4zu t=%5.2f] %s(f%d) -> %s(f%d) reason=%s spd=%.2f smSpd=%.2f mSpd=%.2f turnDir=%d capDir=%d%s%s\n",
						i, now - rows[0].t, from.name.c_str(), fromFrame, actClip.name.c_str(), cf, ToString(sampled.switchReason),
						out.speed, q.smoothedSpeedXY, clipSpeed,
						static_cast<int>(actClip.turnDir), static_cast<int>(q.capsuleTurnDir),
						isSelfRw ? " [SELF-RW]" : "", isHiStart ? " [HI-START]" : "");
				}
			}
			const float cL = sampled.contactL, cR = sampled.contactR;
			const float effSpd = sampled.effectiveRootSpeed;

			if (bones) {
				bones->frames.emplace_back();
				bones->Capture(disp, lib, OSF::Locomotion::Telemetry::BoneTraceStage::kPostBlend);
				bones->arms.UpdateAndApply(disp, bones->armChain, false, dt,
					bones->female ? ArmClearanceController::Config::Female() : ArmClearanceController::Config{}, q.actualSpeedXY);
				bones->Capture(disp, lib, OSF::Locomotion::Telemetry::BoneTraceStage::kPostWarp);
			}
			const auto placed = PlaceOnGround(*state, player.brake, player.SelectionInput(), q, actClip, sampled);
			const auto& aw = placed.actorWorld;
			const auto& ikCfg = placed.footLock;
			const auto& ikDbg = placed.ik;
			if (bones) {
				using namespace OSF::Locomotion::Telemetry;
				bones->Capture(disp, lib, BoneTraceStage::kPostIK);
				auto& f = bones->frames.back();
				f.timeSec = now;
				f.frameIndex = static_cast<std::uint32_t>(i);
				f.flags |= BoneTraceFlags::kMmActive | (sampled.SwitchedClip() ? BoneTraceFlags::kSwitchedClip : 0u) |
					(sampled.entering ? BoneTraceFlags::kEntering : 0u) |
					(ikDbg.lockedL ? BoneTraceFlags::kFootLockedL : 0u) | (ikDbg.lockedR ? BoneTraceFlags::kFootLockedR : 0u);
				f.clipIndex = curC;
				f.wallDtSec = f.simDtSec = f.filterDtSec = dt;
				f.localFrame = curT * actClip.fps;
				f.playRate = playR;
				f.clipRootSpeed = sampled.clipRootSpeed;
				f.effectiveRootSpeed = sampled.effectiveRootSpeed;
				f.speedXY = f.cmdSpeedXY = out.speed;
				f.actorHeadingRad = hdg;
				f.visualHeadingRad = orb.VisualWorldHeading(hdg);
				f.cameraYawRad = camYaw;
				f.offsetRootYawCw = sampled.offsetRootCw;
				f.offsetRootPosX = orb.WorldPosOffsetX();
				f.offsetRootPosY = orb.WorldPosOffsetY();
				f.orientWarpCw = sampled.orientWarpCw;
				f.lockWeightL = ikDbg.lockWeightL;
				f.lockWeightR = ikDbg.lockWeightR;
				f.actorRoot.pos[0] = capX;
				f.actorRoot.pos[1] = capY;
				// Headings turn clockwise.
				f.actorRoot.rot[2] = -std::sin(0.5f * hdg);
				f.actorRoot.rot[3] = std::cos(0.5f * hdg);
				f.activeBlendSlots = static_cast<std::uint8_t>(bs.ActiveCount());
				if (const auto* primary = bs.PrimarySlot()) {
					f.primarySlotWeight255 = static_cast<std::uint8_t>(std::lround(std::clamp(primary->weight, 0.0f, 1.0f) * 255.0f));
				}
				bones->PlaceInWorld();
			}

			const LegFkSnapshot postL = ComputeLegFk(disp, left);
			const LegFkSnapshot postR = ComputeLegFk(disp, right);
			const Vec3 curWL = TransformPoint(aw, postL.footPos);
			const Vec3 curWR = TransformPoint(aw, postR.footPos);
			const auto forward = OSF::Locomotion::RigMath::QuatRotate(disp[left.com].rot, { 0.0f, 1.0f, 0.0f });
			const float body = hdg + std::atan2(forward.x, forward.y);
			const auto hipAxis = OSF::Locomotion::RigMath::Normalize(postR.thighPos - postL.thighPos);
			const float kneeWidth = Dot(postR.calfPos - postL.calfPos, hipAxis);
			// Every point on a thigh projects between its two endpoints.
			// A positive interval gap bounds the 3D segment distance below.
			const float thighGap = std::min(Dot(postR.thighPos, hipAxis), Dot(postR.calfPos, hipAxis))
				- std::max(Dot(postL.thighPos, hipAxis), Dot(postL.calfPos, hipAxis));
			const float pelvisYaw = hdg + std::atan2(-hipAxis.y, hipAxis.x);
			float shoulderYaw = 0.0f;
			if (facing || pose.is_open()) {
				// Observe the two sides of the skeleton independently of the COM
				// heading. A clip can counter-rotate both branches beneath it.
				const auto shoulder = [&](int joint) {
					Vec3 point{};
					for (; joint >= 0; joint = parents[joint]) {
						const auto& bone = disp[joint];
						point = OSF::Locomotion::RigMath::QuatRotate(bone.rot, point) + Vec3{ bone.pos[0], bone.pos[1], bone.pos[2] };
					}
					return point;
				};
				const auto shoulderAxis = shoulder(rightShoulder) - shoulder(leftShoulder);
				shoulderYaw = hdg + std::atan2(-shoulderAxis.y, shoulderAxis.x);
			}
			if (facing) {
				facing->push_back({ body, hdg, actClip.isArcLoop, actClip.isLoop,
					actClip.isTurn, actClip.isStandTurn, actClip.RefacingStop(),
					{ WorldToe(aw, postL, disp[left.toe]), WorldToe(aw, postR, disp[right.toe]) },
					{ curWL, curWR }, kneeWidth, thighGap,
					pelvisYaw, shoulderYaw, out.velY,
					curC, player.airStep.isLandingPose, { cL, cR } });
			}
			if (pose.is_open()) {
				const auto* primary = bs.PrimarySlot();
				const auto toeL = WorldToe(aw, postL, disp[left.toe]);
				const auto toeR = WorldToe(aw, postR, disp[right.toe]);
				pose << i << ',' << now << ',' << mx << ',' << my << ',' << capX << ',' << capY << ','
				     << hdg << ',' << orb.VisualWorldHeading(hdg) << ',' << out.speed << ',' << actClip.name << ','
				     << curT * actClip.fps << ',' << (primary ? primary->weight : 0.0f) << ','
				     << curWL.x << ',' << curWL.y << ',' << curWL.z << ','
				     << curWR.x << ',' << curWR.y << ',' << curWR.z << ','
				     << cL << ',' << cR << ',' << ikDbg.lockWeightL << ',' << ikDbg.lockWeightR << ','
				     << toeL.x << ',' << toeL.y << ',' << toeL.z << ','
				     << toeR.x << ',' << toeR.y << ',' << toeR.z << ','
				     << dt << ',' << body << ',' << postL.hipsPos.x << ',' << postL.hipsPos.y << ',' << postL.hipsPos.z << ',' << kneeWidth << ',' << pelvisYaw << ',' << shoulderYaw << '\n';
			}
			if (walk) {
				const Vec3 hips = TransformPoint(aw, postL.hipsPos);
				if (restarting && (!walking || restart.duration >= 1.0f)) {
					restart.Print();
					restarting = false;
				}
				if (walking) {
					if (walkTrace.samples) {
						walkTrace.Print();
						const float desired = camYaw + std::atan2(mx, my);
						if (hasPrevWorldFeet && std::cos(desired - hdg) > 0.98f) {
							restart.Begin(prevWL, prevWR, prevHips, aw.row1);
							restarting = true;
						}
					}
					if (restarting) restart.Observe(dt, curWL, curWR, hips);
					const int side = footLock.WalkSupport();
					walkTrace.Begin(side, aw, curWL, curWR, WorldToe(aw, side == 0 ? postL : postR, disp[side == 0 ? left.toe : right.toe]));
				} else if (walkTrace.support >= 0) {
					const bool isLeft = walkTrace.support == 0;
					walkTrace.Observe(curWL, curWR, WorldToe(aw, isLeft ? postL : postR, disp[isLeft ? left.toe : right.toe]), ikCfg.walkStop.recovery);
				}
				prevHips = hips;
			}
			slipTracker.Update(dt, out.speed, 0.0f, curWL, curWR, 0.0f, 0.0f);
			if (hasPrevWorldFeet) {
				if ((MotionMatcher::IsUprightJogStop(actClip, q) || MotionMatcher::IsSpringRunStop(actClip, q)) && out.speed <= 0.08f) {
					const auto& plant = db.frames[actClip.startFrameIndex + actClip.stopZeroSpeedFrame];
					const bool isLeft = plant.contactL > plant.contactR;
					plantTrace.Observe(dt, isLeft ? cL : cR, isLeft ? prevWL : prevWR, isLeft ? curWL : curWR,
						WorldToe(aw, isLeft ? postL : postR, disp[isLeft ? left.toe : right.toe]));
				} else if (plantTrace.samples > 0 || plantTrace.lifted) {
					plantTrace.Print();
					plantTrace = {};
				}
				const float slipL = LengthXY(curWL - prevWL) / dt;
				const float slipR = LengthXY(curWR - prevWR) / dt;
				const bool badL = (cL >= 0.7f && slipL > 1.5f);
				const bool badR = (cR >= 0.7f && slipR > 1.5f);
				if (badL || badR) {
					++highSlipContactFrames;
					if (actClip.isLoop) ++slipOnLoop;
					else if (actClip.isTurn) ++slipOnTurn;
					else if (actClip.isStart) ++slipOnStart;
					else if (actClip.isStop) ++slipOnStop;
					const bool isL = badL && (!badR || slipL >= slipR);
					const bool lkd = isL ? ikDbg.lockedL : ikDbg.lockedR;
					const float lw = isL ? ikDbg.lockWeightL : ikDbg.lockWeightR;
					const float fz = isL ? postL.footPos.z : postR.footPos.z;
					const float sl = isL ? slipL : slipR;
					const float strength = ikCfg.stopSupport == (isL ? 0 : 1) ? ikCfg.stopSupportStrength : ikCfg.lockStrength;
					if (lkd && lw > 0.5f) ++slipWhileLocked;
					else if (strength < 0.5f) ++slipWhileUnlockedLowStrength;
					else if (lw <= 0.05f) ++slipWhileUnlockedAwaiting;
					else ++slipWhileUnlockedOther;
					if (verbose && (slipPrinted < 15 || actClip.isStop) && !actClip.isTurn) {
						++slipPrinted;
						std::printf("  [SLIP %s f=%4zu] clip=%s(f%d) sl=%.2f spd=%.2f eff=%.2f lkd=%d lw=%.2f str=%.2f z=%.3f c=%.2f bs=%zu\n",
							isL ? "L" : "R", i, actClip.name.c_str(), cf, sl, out.speed, effSpd,
							lkd ? 1 : 0, lw, strength, fz, isL ? cL : cR, bs.ActiveCount());
					}
				}
			}
			prevWL = curWL; prevWR = curWR; hasPrevWorldFeet = true;
			// Track FootSlipTracker-equivalent planted windows (z <= 0.145) to print worst > 40cm windows
			auto trackWin = [&](bool planted, const Vec3& wPos, bool& prevP, std::size_t& sIdx, Vec3& anc, float& mxD, const char* tag) {
				if (planted) {
					if (!prevP) { sIdx = i; anc = wPos; mxD = 0.0f; }
					else { mxD = std::max(mxD, LengthXY(wPos - anc)); }
				} else if (verbose && prevP && mxD > 0.40f) {
					std::printf("  [DRIFT %s f=%4zu..%4zu] drift=%.1fcm clip=%s spd=%.2f effSpd=%.2f\n",
						tag, sIdx, i - 1, mxD * 100.0f, actClip.name.c_str(), out.speed, effSpd);
				}
				prevP = planted;
			};
			trackWin(postL.footPos.z <= 0.145f, curWL, prevContactL, winStartL, winAnchorL, winMaxL, "L");
			trackWin(postR.footPos.z <= 0.145f, curWR, prevContactR, winStartR, winAnchorR, winMaxR, "R");

			const float capCw = OSF::Locomotion::Movement::WrapPi(hdg - prevHdg) / dt;
			const float clipCw = -sampled.effectiveYawRateCcw;
			if (i > 0 && std::abs(capCw) > 1.5f && std::abs(clipCw) > 1.0f && (capCw * clipCw < 0.0f)) {
				++wrongDirFrames;
				if (verbose) {
					std::printf("  [WRONG-DIR f=%4zu] clip=%s(f%d) capCw=%.2f clipCw=%.2f spd=%.2f capDir=%d\n",
						i, actClip.name.c_str(), cf, capCw, clipCw, out.speed, static_cast<int>(q.capsuleTurnDir));
				}
			}
			if (effSpd > 1.2f && out.speed < 0.7f) {
				++runInPlace;
				if (verbose && runInPlace <= 20) {
					std::printf("  [RUN-IN-PLACE f=%4zu] clip=%s(f%d) spd=%.2f cSpd=%.2f effSpd=%.2f rate=%.2f\n",
						i, actClip.name.c_str(), cf, out.speed, sampled.clipRootSpeed, effSpd, playR);
				}
			}
			if (actClip.isArcLoop) ++arcRun;
			else { if (arcRun > 0 && arcRun <= 4) ++shortArcs; arcRun = 0; }
		}

		if (facing) return 0;
		if (bones && !OSF::Locomotion::Telemetry::WriteBoneTraceFile(bones->path, bones->frames)) return 1;
		if (pose.is_open()) {
			pose.close();
			if (!pose) return 1;
		}
		if (plantTrace.samples > 0 || plantTrace.lifted) plantTrace.Print();
		if (walkTrace.samples) walkTrace.Print();
		if (restarting) restart.Print();
		std::printf("REPLAY %s (%zu frames):\n", csvPath.filename().string().c_str(), rows.size());
		std::printf("  switches=%d selfRewinds=%d wrongDirFrames=%d startAtHighSpd=%d runInPlace=%d shortArcs=%d contactSlip>1.5=%d\n",
			switches, selfRewinds, wrongDirFrames, startAtHighSpd, runInPlace, shortArcs, highSlipContactFrames);
		std::printf("  slipByClip: Loop=%d Turn=%d Start=%d Stop=%d | byIK: locked=%d lowStr=%d unlkLowW=%d other=%d\n",
			slipOnLoop, slipOnTurn, slipOnStart, slipOnStop,
			slipWhileLocked, slipWhileUnlockedLowStrength, slipWhileUnlockedAwaiting, slipWhileUnlockedOther);
		std::printf("  L_Foot: planted=%u win=%u maxWinDrift=%.1f cm peakSlip=%.2f m/s\n",
			slipTracker.Left().plantedFrames, slipTracker.Left().contactWindows,
			slipTracker.Left().maxWindowDriftM * 100.0f, slipTracker.Left().peakSlipSpeedMps);
		std::printf("  R_Foot: planted=%u win=%u maxWinDrift=%.1f cm peakSlip=%.2f m/s\n",
			slipTracker.Right().plantedFrames, slipTracker.Right().contactWindows,
			slipTracker.Right().maxWindowDriftM * 100.0f, slipTracker.Right().peakSlipSpeedMps);
		return 0;
	}
	void TestHolsteredMicroSteps()
	{
		MotionDatabase db;
		std::string err;
		if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err)) {
			Check(false, "Holstered micro-step test failed to load holstered.mmdb");
			return;
		}
		Check(db.hasMicroStepClips, "holstered.mmdb enables hasMicroStepClips");

		std::size_t nMicro = 0;
		std::int32_t idleClip = -1;
		std::int32_t walkStartClip = -1;
		std::int32_t walkLoopClip = -1;
		std::int32_t runLoopClip = -1;
		for (std::size_t i = 0; i < db.clips.size(); ++i) {
			const auto& c = db.clips[i];
			if (c.isMicroStep) {
				++nMicro;
				Check(c.microStepSettleFrame >= 16u && c.microStepSettleFrame <= 28u && c.microStepSettleFrame < c.frameCount,
					"Holstered 0.6m micro-step settles at first double-foot plant (no late backward stance shuffle)");
				Check(c.microStepZeroSpeedFrame >= 10u && c.microStepZeroSpeedFrame <= c.microStepSettleFrame,
					"Holstered 0.6m micro-step has valid precomputed microStepZeroSpeedFrame");
				const auto& sf = db.frames[c.startFrameIndex + c.microStepSettleFrame];
				Check(sf.contactL >= 0.5f && sf.contactR >= 0.5f && sf.rootSpeedXY < 0.15f,
					"Holstered 0.6m micro-step settles with both feet planted at rest");
				const float dLen = std::sqrt(c.microStepDirX * c.microStepDirX + c.microStepDirY * c.microStepDirY);
				Check(Near(dLen, 1.0f, 0.02f), "Holstered 0.6m micro-step has unit actor-local travel direction");
			}
			if (c.name == "M_Relaxed_Stand_Idle_Loop") idleClip = static_cast<std::int32_t>(i);
			if (c.name == "M_Relaxed_Walk_Start_F_Rfoot") walkStartClip = static_cast<std::int32_t>(i);
			if (c.name == "M_Relaxed_Walk_Loop_F") walkLoopClip = static_cast<std::int32_t>(i);
			if (c.name == "M_Relaxed_Run_Loop_F") runLoopClip = static_cast<std::int32_t>(i);
		}
		Check(nMicro == 8u, "holstered.mmdb classifies all 8 Avoidance 0.6m micro-step clips");
		Check(idleClip >= 0 && walkStartClip >= 0 && walkLoopClip >= 0 && runLoopClip >= 0,
			"Found Idle, Walk_Start, Walk_Loop, and Run_Loop in holstered.mmdb");
		if (nMicro != 8u || idleClip < 0 || walkStartClip < 0 || walkLoopClip < 0 || runLoopClip < 0) {
			return;
		}

		// 1. All 8 actor-local tap directions released from Start select exact directional 0.6m micro-step,
		//    stay committed through settle, immediately break out on re-input, and return cleanly to Idle.
		struct TapDir {
			const char* label;
			float       vx;
			float       vy;
			const char* expectedSubstr;
		};
		const TapDir dirs[] = {
			{ "F",   0.00f,  1.20f, "0_6m_F_" },
			{ "FL", -0.85f,  0.85f, "0_6m_FL_" },
			{ "FR",  0.85f,  0.85f, "0_6m_FR_" },
			{ "LL", -1.20f,  0.00f, "0_6m_LL_" },
			{ "RR",  1.20f,  0.00f, "0_6m_RR_" },
			{ "B",   0.00f, -1.20f, "0_6m_B_" },
			{ "BL", -0.85f, -0.85f, "0_6m_BL_" },
			{ "BR",  0.85f, -0.85f, "0_6m_BR_" },
		};
		for (const auto& d : dirs) {
			QueryFeatures q{};
			q.isMoving = false;
			q.desiredSpeedXY = 0.0f;
			q.actualSpeedXY = 1.20f;
			q.smoothedSpeedXY = 1.20f;
			q.speedScale = 1.0f;
			q.lFootLocal[0] = -0.16f; q.lFootLocal[1] =  0.05f; q.lFootLocal[2] = 0.115f;
			q.rFootLocal[0] =  0.16f; q.rFootLocal[1] = -0.05f; q.rFootLocal[2] = 0.115f;
			// Actor-local past (-0.2s) -> future (+0.2..+1.0s) short decelerating tap displacement.
			q.trajPosXY[0][0] = -d.vx * 0.14f; q.trajPosXY[0][1] = -d.vy * 0.14f;
			q.trajPosXY[1][0] =  d.vx * 0.18f; q.trajPosXY[1][1] =  d.vy * 0.18f;
			q.trajPosXY[2][0] =  d.vx * 0.32f; q.trajPosXY[2][1] =  d.vy * 0.32f;
			q.trajPosXY[3][0] =  d.vx * 0.40f; q.trajPosXY[3][1] =  d.vy * 0.40f;
			q.trajPosXY[4][0] =  d.vx * 0.42f; q.trajPosXY[4][1] =  d.vy * 0.42f;
			for (int k = 0; k < 5; ++k) {
				q.trajDirXY[k][0] = 0.0f;
				q.trajDirXY[k][1] = 1.0f;
			}

			const auto res = MotionMatcher::Search(db, q, walkStartClip, 6, true);
			const auto& mc = db.clips[res.clipIndex];
			if (!mc.isMicroStep || !Contains(mc.name, d.expectedSubstr)) {
				std::fprintf(stderr, "  Holstered micro-step %s picked '%s' (f=%u)\n",
					d.label, mc.name.c_str(), res.localFrame);
			}
			Check(mc.isMicroStep && Contains(mc.name, d.expectedSubstr) && res.localFrame < 12u,
				"Holstered brief tap release selects exact directional 0.6m micro-step");

			// Stationary early-abort: if capsule already stopped (0.05 m/s) while clip is still in its
			// 0.6m travel phase (f < microStepZeroSpeedFrame), yield immediately to Stand_Idle_Loop instead
			// of stepping 0.6m in place!
			QueryFeatures qSettle{};
			qSettle.isMoving = false;
			qSettle.desiredSpeedXY = 0.0f;
			qSettle.actualSpeedXY = 0.05f;
			qSettle.smoothedSpeedXY = 0.05f;
			qSettle.speedScale = 1.0f;
			qSettle.lFootLocal[0] = -0.18f; qSettle.lFootLocal[1] =  0.10f; qSettle.lFootLocal[2] = 0.115f;
			qSettle.rFootLocal[0] =  0.15f; qSettle.rFootLocal[1] = -0.15f; qSettle.rFootLocal[2] = 0.115f;
			for (int k = 0; k < 5; ++k) { qSettle.trajDirXY[k][1] = 1.0f; }
			const auto earlyAbort = MotionMatcher::Search(db, qSettle, res.clipIndex, 4, false);
			Check(earlyAbort.switched && db.clips[earlyAbort.clipIndex].gait == ClipGait::kIdle,
				"Stationary capsule aborts holstered micro-step travel phase to Idle (no stepping in place)");

			// Once already in the settle tail (>= microStepZeroSpeedFrame, < microStepSettleFrame),
			// stay committed cleanly through the trailing-foot plant.
			if (mc.microStepZeroSpeedFrame < mc.microStepSettleFrame) {
				const auto midHold = MotionMatcher::Search(
					db, qSettle, res.clipIndex, static_cast<std::int32_t>(mc.microStepZeroSpeedFrame), false);
				Check(!midHold.switched && midHold.clipIndex == res.clipIndex,
					"Active holstered micro-step settle tail commits cleanly through foot replant");
			}

			// Once past microStepSettleFrame at 0 m/s, hands cleanly back to Stand_Idle_Loop.
			const auto doneRes = MotionMatcher::Search(
				db, qSettle, res.clipIndex, static_cast<std::int32_t>(mc.microStepSettleFrame) + 1, false);
			Check(doneRes.switched && db.clips[doneRes.clipIndex].gait == ClipGait::kIdle,
				"Settled holstered micro-step hands cleanly back to Stand_Idle_Loop");

			// Re-pressing movement input mid-micro-step yields immediately on frame 0!
			QueryFeatures qResume = q;
			qResume.isMoving = true;
			qResume.desiredSpeedXY = 4.25f;
			qResume.trajPosXY[2][1] = 1.20f;
			qResume.trajPosXY[3][1] = 2.00f;
			qResume.trajPosXY[4][1] = 3.60f;
			const auto resumeRes = MotionMatcher::Search(db, qResume, res.clipIndex, 10, true);
			Check(resumeRes.switched && !db.clips[resumeRes.clipIndex].isMicroStep,
				"Re-pressing movement mid-micro-step immediately breaks out into active locomotion");
		}

		// 2. Sustained Walk_Loop_F release still selects Walk_Stop_F (NEVER hijacked by micro-step!).
		{
			TrajectoryPredictor tp;
			QueryFeatures q{};
			q.lFootLocal[0] = -0.12f; q.lFootLocal[1] =  0.12f; q.lFootLocal[2] = 0.115f;
			q.rFootLocal[0] =  0.12f; q.rFootLocal[1] = -0.12f; q.rFootLocal[2] = 0.115f;
			for (int i = 0; i < 30; ++i) {
				const double ti = i / 60.0;
				tp.UpdateAndPredict({ .timeSec = ti, .capY = static_cast<float>(1.65 * ti), .moveY = 1.0f,
					.walkMode = true }, q);
			}
			tp.UpdateAndPredict({ .timeSec = 30.0 / 60.0, .capY = 1.65f * 0.5f, .walkMode = true }, q);
			const auto stopRes = MotionMatcher::Search(db, q, walkLoopClip, 15, true);
			Check(db.clips[stopRes.clipIndex].isStop && !db.clips[stopRes.clipIndex].isMicroStep &&
			      Contains(db.clips[stopRes.clipIndex].name, "Walk_Stop"),
				"Sustained Walk_Loop_F release still selects Walk_Stop_F (never hijacked by micro-step)");

			// Late Walk_Start_F (e.g. >1 s of walking before loop handoff) must also select Walk_Stop_F, not 0.6m micro-step.
			const auto lateStartStop = MotionMatcher::Search(db, q, walkStartClip, 60, true);
			Check(db.clips[lateStartStop.clipIndex].isStop && !db.clips[lateStartStop.clipIndex].isMicroStep &&
			      Contains(db.clips[lateStartStop.clipIndex].name, "Walk_Stop"),
				"Late Walk_Start_F release selects Walk_Stop_F rather than a 0.6m micro-step");

			QueryFeatures resting{};
			resting.walkMode = resting.crispStops = true;
			resting.predictedStopDistM = 0.0f;
			const auto tap = MotionMatcher::Search(db, resting, walkStartClip, 6, true);
			Check(db.clips[tap.clipIndex].gait == ClipGait::kIdle, "A short tap at rest skips the full walk gather");
			const auto stride = MotionMatcher::Search(db, resting, walkStartClip, 77, true);
			Check(db.clips[stride.clipIndex].walkSupport >= 0, "An established walk start still gathers at zero speed");
		}

		// 3. Real SmoothMover 117ms holstered W-tap from Idle (Natural preset): capsule stops within
		//    ~3 cm (futureStopDist < 0.20 m), so it must NOT trigger a 0.6m micro-step in place —
		//    fall back cleanly to Walk_Stop_F (entering near braking plant) or Stand_Idle_Loop!
		{
			using namespace OSF::Locomotion::Config;
			using namespace OSF::Locomotion::Movement;
			const auto prof = FeelProfile::MakePreset(FeelPreset::kNatural);
			SmoothMover sm;
			TrajectoryPredictor tp;
			QueryFeatures q{};
			q.lFootLocal[0] = -0.16f; q.lFootLocal[1] =  0.01f; q.lFootLocal[2] = 0.115f;
			q.rFootLocal[0] =  0.16f; q.rFootLocal[1] = -0.09f; q.rFootLocal[2] = 0.115f;
			constexpr float dt = 1.0f / 60.0f;
			double t = 0.0;
			float px = 0.0f, py = 0.0f, hdg = 0.0f;
			for (int i = 0; i < 12; ++i) {
				tp.UpdateAndPredict({ .timeSec = t, .capX = px, .capY = py, .headingRad = hdg }, q, prof.trajectory);
				t += dt;
			}
			// 7-frame (~117 ms) tap forward
			for (int i = 0; i < 7; ++i) {
				const auto so = sm.Step(0.0f, 1.0f, false, false, 0.0f, hdg, dt, prof.mover);
				px += so.velX * dt; py += so.velY * dt;
				tp.UpdateAndPredict({ .timeSec = t, .capX = px, .capY = py, .headingRad = hdg,
					.moveY = 1.0f }, q, prof.trajectory);
				t += dt;
			}
			const auto launchRes = MotionMatcher::Search(db, q, idleClip, 0, true);
			// Release + 2 frames (~33 ms stop debounce)
			for (int i = 0; i < 2; ++i) {
				const auto so = sm.Step(0.0f, 0.0f, false, false, 0.0f, hdg, dt, prof.mover);
				px += so.velX * dt; py += so.velY * dt;
				tp.UpdateAndPredict({ .timeSec = t, .capX = px, .capY = py, .headingRad = hdg }, q, prof.trajectory);
				t += dt;
			}
			const auto tapRel = MotionMatcher::Search(db, q, launchRes.clipIndex, launchRes.localFrame, true);
			const auto& relClip = db.clips[tapRel.clipIndex];
			const auto& relFrame = db.frames[relClip.startFrameIndex + tapRel.localFrame];
			Check(!relClip.isMicroStep && (relClip.isStop || relClip.gait == ClipGait::kIdle),
				"Short Natural W-tap with < 20cm remaining coast falls back to Walk_Stop / Idle (no 0.6m step in place)");
			Check(relFrame.rootSpeedXY <= std::max(0.50f, q.actualSpeedXY * 1.20f),
				"Short-tap Walk_Stop fallback enters past the 1.7 m/s cruise prefix at a speed-matched braking frame");
		}
		std::printf("  [OK] Holstered 0.6m precision micro-steps (all 8 dirs + SmoothMover tap + Walk_Stop guard)\n");
	}

	void TestDistanceMatchedStops()
	{
		using namespace OSF::Locomotion::Config;
		using namespace OSF::Locomotion::Movement;

		MotionDatabase db;
		std::string err;
		if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err)) {
			std::fprintf(stderr, "FAIL: cannot load holstered.mmdb for TestDistanceMatchedStops: %s\n", err.c_str());
			++g_failures;
			return;
		}

		// 1. Precomputed frameRemainingStopDistM invariants on every Stop clip (stand + crouch).
		std::size_t stopCount = 0;
		for (const auto& c : db.clips) {
			if (!c.isStop || c.isMicroStep) continue;
			++stopCount;
			Check(c.stopZeroSpeedFrame > 0u && c.stopZeroSpeedFrame < c.frameCount,
				"Every Stop clip (stand + crouch) precomputes a valid stopZeroSpeedFrame");
			const float d0 = db.frameRemainingStopDistM[c.startFrameIndex];
			const float dZero = db.frameRemainingStopDistM[c.startFrameIndex + c.stopZeroSpeedFrame];
			Check(d0 > 0.25f && dZero == 0.0f,
				"Stop clip remaining distance starts > 0.25 m and reaches exact 0.0 m at stopZeroSpeedFrame");
			bool monotonic = true;
			for (std::uint32_t f = 1u; f <= c.stopZeroSpeedFrame; ++f) {
				if (db.frameRemainingStopDistM[c.startFrameIndex + f] >
				    db.frameRemainingStopDistM[c.startFrameIndex + f - 1u] + 1e-6f) {
					monotonic = false;
					break;
				}
			}
			Check(monotonic, "frameRemainingStopDistM is strictly non-increasing to stopZeroSpeedFrame");

			// Round-trip SampleRemainingStopDistM(FindStopTimeForRemainingDist(d)) == d.
			const float probeD = d0 * 0.42f;
			const float tMatch = db.FindStopTimeForRemainingDist(c, probeD, 0.0f);
			const float sampledD = db.SampleRemainingStopDistM(c, tMatch);
			Check(std::abs(sampledD - probeD) < 1e-3f,
				"FindStopTimeForRemainingDist round-trips SampleRemainingStopDistM within 1 mm");
		}
		Check(stopCount >= 6u, "Loaded all standing and crouching holstered Stop clips");

		// 2. Closed-form viscous+linear stopping distance vs actual SmoothMover::Step simulation
		//    across Natural, Smooth, Amp 1.35x, Sprint, and constant-decel (c->0 -> v^2/2a) limit.
		{
			const float pureConst = StopDistanceMatcher::ComputeSegmentStopDistM(4.0f, 0.0f, 0.0f, 8.0f);
			Check(std::abs(pureConst - 1.0f) < 1e-5f,
				"ComputeSegmentStopDistM reduces to exact v^2 / (2a) when drag == 0");

			constexpr float dt = 1.0f / 60.0f;
			auto verifyPrediction = [&](const char* label, FeelPreset preset, float initSpeed, float speedScale) {
				const auto prof = FeelProfile::MakePreset(preset);
				SmoothMover sm;
				sm.SeedVelocity(0.0f, initSpeed);
				const float predicted = prof.mover.brakeSmoothingSec > 0.0f ?
					prof.mover.BeginStop(initSpeed, speedScale).DistanceLeft() :
					StopDistanceMatcher::PredictRemainingStopDistM({
					.speedMps = initSpeed,
					.speedScale = speedScale,
					.stopDragRate = prof.mover.stopDragRate,
					.stopLinearDecelMps2 = prof.mover.stopLinearDecelMps2,
					.combatStrafeMode = false,
					.isCrouching = false,
					.discreteDtSec = dt,
				});
				float simDist = 0.0f;
				for (int i = 0; i < 120; ++i) {
					const auto so = sm.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, prof.mover, false, {}, speedScale);
					simDist += so.speed * dt;
					if (so.speed <= 1e-4f) break;
				}
				const float errM = std::abs(predicted - simDist);
				std::printf("  DistPred %-20s: pred=%.3fm sim=%.3fm err=%.1fmm\n", label, predicted, simDist, errM * 1000.0f);
				Check(errM < 0.005f, "Closed-form stopping distance matches simulated SmoothMover within 5 mm");
			};
			verifyPrediction("Snappy Jog 4.25", FeelPreset::kSnappy, 4.25f, 1.0f);
			verifyPrediction("Natural Jog 4.25", FeelPreset::kNatural, 4.25f, 1.0f);
			verifyPrediction("Smooth Jog 4.25", FeelPreset::kWeighted, 4.25f, 1.0f);
			verifyPrediction("Snappy Spr 6.35", FeelPreset::kSnappy, 6.35f, 1.0f);
			verifyPrediction("Natural Spr 6.35", FeelPreset::kNatural, 6.35f, 1.0f);
			verifyPrediction("Smooth Spr 6.35", FeelPreset::kWeighted, 6.35f, 1.0f);
			verifyPrediction("Amp 1.35x Jog 5.74", FeelPreset::kNatural, 5.74f, 1.35f);
			verifyPrediction("Partial Start 2.20", FeelPreset::kNatural, 2.20f, 1.0f);
		}

		// 3. End-to-end 60 Hz closed-loop Stop simulation: Natural Jog, Smooth Jog, Natural Sprint,
		//    Amp 1.35x Jog, and Partial Start — verify cursor hits stopZeroSpeedFrame tightly as v -> 0.0 m/s
		//    with strictly monotonic forward progression (zero rewinds) and brisk trailing-foot settle!
		{
			constexpr float dt = 1.0f / 60.0f;
			auto runStopSim = [&](const char* label, FeelPreset preset, bool sprint, float speedScale, int accelFrames) {
				const auto prof = FeelProfile::MakePreset(preset);
				SmoothMover sm;
				TrajectoryPredictor tp;
				QueryFeatures q{};
				// Seed realistic running stance feet
				q.lFootLocal[0] = -0.14f; q.lFootLocal[1] =  0.22f; q.lFootLocal[2] = 0.12f;
				q.rFootLocal[0] =  0.14f; q.rFootLocal[1] = -0.24f; q.rFootLocal[2] = 0.14f;
				float px = 0.0f, py = 0.0f;
				double t = 0.0;
				const float targetSpd = (sprint ? prof.mover.sprintSpeedMps : prof.mover.jogSpeedMps) * speedScale;
				for (int i = 0; i < accelFrames; ++i) {
					const auto so = sm.Step(0.0f, 1.0f, sprint, false, 0.0f, 0.0f, dt, prof.mover, false, {}, speedScale, targetSpd);
					px += so.velX * dt; py += so.velY * dt;
					tp.UpdateHistory({ .timeSec = t, .capX = px, .capY = py, .moveY = 1.0f, .sprintHeld = sprint,
						.hasAuthVel = true, .authVelX = so.velX, .authVelY = so.velY, .speedScale = speedScale,
						.desiredPhysSpeedMps = targetSpd }, q, prof.trajectory);
					tp.PredictFuture(q);
					t += dt;
				}
				const float releaseSpd = sm.Speed();
				// Preset stop debounce before Stop clip entry (matches live LocomotionDriver)
				const int debFrames = std::max(1, static_cast<int>(std::ceil(prof.stopDebounceSec / dt)));
				for (int i = 0; i < debFrames; ++i) {
					const auto so = sm.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, prof.mover, false, {}, speedScale);
					px += so.velX * dt; py += so.velY * dt;
					const auto movement = sm.CapturePredictionState();
					tp.UpdateHistory({ .timeSec = t, .capX = px, .capY = py, .hasAuthVel = true, .authVelX = so.velX,
						.authVelY = so.velY, .speedScale = speedScale, .simDtSec = dt,
						.moverState = &movement }, q, prof.trajectory);
					tp.PredictFuture(q);
					t += dt;
				}
				const auto entry = MotionMatcher::Search(db, q, -1, 0, true);
				const auto& sc = db.clips[entry.clipIndex];
				Check(sc.isStop && !sc.isMicroStep, "End-to-end stop simulation enters a valid Stop clip");
				if (!sc.isStop) return;

				float curTime = static_cast<float>(entry.localFrame) / sc.fps;
				float rate = StopDistanceMatcher::ComputeCursorPlayRate(
					db, sc, curTime, dt, q.actualSpeedXY, q.predictedStopDistM,
					q.speedScale, q.crispStops, false, q.predictedStopTimeSec).playRate;
				bool monotonicCursor = true;
				float frameAtZeroSpeed = -1.0f;
				float minRateSeen = rate;
				float maxRateSeen = rate;
				for (int i = 0; i < 80; ++i) {
					const auto so = sm.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, prof.mover, false, {}, speedScale);
					px += so.velX * dt; py += so.velY * dt;
					const auto movement = sm.CapturePredictionState();
					tp.UpdateHistory({ .timeSec = t, .capX = px, .capY = py, .hasAuthVel = true, .authVelX = so.velX,
						.authVelY = so.velY, .speedScale = speedScale, .simDtSec = dt,
						.moverState = &movement }, q, prof.trajectory);
					tp.PredictFuture(q);
					t += dt;

					const auto stepOut = StopDistanceMatcher::ComputeCursorPlayRate(
						db, sc, curTime, dt, q.actualSpeedXY, q.predictedStopDistM,
						q.speedScale, q.crispStops, false, q.predictedStopTimeSec);
					rate += (stepOut.playRate - rate) * OSF::Locomotion::Math::ExpAlpha(dt, 0.045f);
					const float nextTime = std::min(sc.DurationSec(), curTime + dt * rate);
					if (nextTime < curTime - 1e-6f) monotonicCursor = false;
					curTime = nextTime;
					minRateSeen = std::min(minRateSeen, rate);
					maxRateSeen = std::max(maxRateSeen, rate);

					if (frameAtZeroSpeed < 0.0f && so.speed <= 0.04f) {
						frameAtZeroSpeed = curTime * sc.fps;
					}
					if (frameAtZeroSpeed >= 0.0f && curTime * sc.fps >= static_cast<float>(MotionMatcher::StopSettleFrame(sc))) {
						break;
					}
				}
				const float zeroErrFrames = std::abs(frameAtZeroSpeed - static_cast<float>(sc.stopZeroSpeedFrame));
				std::printf("  DistStop %-18s: relSpd=%.2f clip=%-28s entryF=%2u zeroF=%2u at0=%.1f (err=%.1ff) rate=[%.2f,%.2f]\n",
					label, releaseSpd, sc.name.c_str(), entry.localFrame, sc.stopZeroSpeedFrame,
					frameAtZeroSpeed, zeroErrFrames, minRateSeen, maxRateSeen);
				Check(monotonicCursor, "Distance-matched Stop cursor advances strictly monotonically (zero rewinds)");
				Check(frameAtZeroSpeed >= 0.0f && zeroErrFrames <= 3.5f,
					"Distance-matched Stop hits stopZeroSpeedFrame within <= 3.5 frames of capsule reaching 0.0 m/s");
				Check(minRateSeen >= 0.85f && maxRateSeen <= 2.00f && (maxRateSeen - minRateSeen) <= 0.45f,
					"Distance-matched Stop playRate stays steady and athletic (zero 0.70x early freeze or rate yo-yo)");
			};

			runStopSim("Snappy Jog",       FeelPreset::kSnappy,     false, 1.00f, 35);
			runStopSim("Natural Jog",   FeelPreset::kNatural, false, 1.00f, 45);
			runStopSim("Smooth Jog",       FeelPreset::kWeighted,     false, 1.00f, 55);
			runStopSim("Snappy Spr",       FeelPreset::kSnappy,     true,  1.00f, 45);
			runStopSim("Natural Spr",   FeelPreset::kNatural, true,  1.00f, 55);
			runStopSim("Smooth Spr",       FeelPreset::kWeighted,     true,  1.00f, 65);
			runStopSim("Amp 1.35x Jog",    FeelPreset::kNatural, false, 1.35f, 45);
			runStopSim("Partial Start",    FeelPreset::kNatural, false, 1.00f, 14);
		}

		// 3b. Snappy Turn_180 root-motion speed scaling: completes 180-deg jog pivot ~15-25% faster
		//     than Natural while staying 1:1 yaw- and speed-coupled with SmoothMover.
		{
			constexpr float dt = 1.0f / 60.0f;
			int turn180Idx = -1;
			for (int i = 0; i < static_cast<int>(db.clips.size()); ++i) {
				if (db.clips[i].isTurn && db.clips[i].isTurn180 && db.clips[i].gait == ClipGait::kRunTurn) {
					turn180Idx = i;
					break;
				}
			}
			Check(turn180Idx >= 0, "Found Run_Turn_180 clip for Snappy pivot timing check");
			if (turn180Idx >= 0) {
				const auto& tc = db.clips[turn180Idx];
				const auto apexF = TurnPhaseMatcher::ApexFrame(db, tc);
				const auto exitF = MotionMatcher::TurnExitFrame(tc);
				const float mocapScale = 3.75f / 4.25f;
				auto simTurn180Frames = [&](FeelPreset preset, float& outAvgRate, float& outFinalYawErrDeg) {
					const auto prof = FeelProfile::MakePreset(preset);
					SmoothMover sm;
					sm.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
					float heading = 0.0f;
					TurnPhaseMatcher tpm;
					TurnPhaseMatcher::Config tcfg{};
					tcfg.baseRate = prof.turn180SpeedScale;
					tcfg.minRate = 0.90f * prof.turn180SpeedScale;
					tcfg.maxRate = 1.30f * prof.turn180SpeedScale;
					float tSec = static_cast<float>(tc.entryStartFrame) / tc.fps;
					float rate = prof.turn180SpeedScale;
					float sumRate = 0.0f;
					int frames = 0;
					for (int step = 0; step < 120; ++step) {
						const std::uint32_t fIdx = std::min<std::uint32_t>(
							static_cast<std::uint32_t>(std::lround(tSec * tc.fps)), tc.frameCount - 1u);
						const auto& mf = db.frames[tc.startFrameIndex + fIdx];
						const float desiredYaw = OSF::Locomotion::Math::kPi;
						const float remDesCw = OSF::Locomotion::Math::WrapPi(desiredYaw - heading);
						const float curSpd = sm.Speed();
						const float velDot = (curSpd > 0.25f) ? (-sm.VelY() / curSpd) : 1.0f;
						const auto tm = tpm.Update(db, turn180Idx, tc, tSec, exitF,
							curSpd * mocapScale, velDot, remDesCw, dt, tcfg);
						rate += (tm.playRate - rate) * OSF::Locomotion::Math::ExpAlpha(dt, 0.045f);
						RootMotionDrive rm{};
						rm.mode = RootMotionMode::kTurn180;
						rm.speedMps = mf.rootSpeedXY * rate;
						rm.postApex = fIdx >= apexF;
						rm.yawRateCw = -mf.rootYawRate * tm.yawScale * rate;
						rm.hasYawRate = tm.remainingClipYawRad >= 0.08f;
						const auto so = sm.Step(0.0f, -1.0f, false, false, 0.0f, heading, dt, prof.mover, false, rm);
						heading = OSF::Locomotion::Movement::Wrap2Pi(heading + so.yawVelRadS * dt);
						tSec += dt * rate;
						sumRate += rate;
						++frames;
						if (tSec * tc.fps >= static_cast<float>(exitF)) break;
					}
					outAvgRate = (frames > 0) ? (sumRate / static_cast<float>(frames)) : 1.0f;
					outFinalYawErrDeg = std::abs(OSF::Locomotion::Math::WrapPi(OSF::Locomotion::Math::kPi - heading)) *
					                    (180.0f / OSF::Locomotion::Math::kPi);
					return frames;
				};
				float rateResp = 0.0f, rateSnap = 0.0f, errResp = 0.0f, errSnap = 0.0f;
				const int fResp = simTurn180Frames(FeelPreset::kNatural, rateResp, errResp);
				const int fSnap = simTurn180Frames(FeelPreset::kSnappy, rateSnap, errSnap);
				std::printf("  Turn180 Snappy vs Natural: %df (%.2fx, err=%.1fd) vs %df (%.2fx, err=%.1fd)\n",
					fSnap, rateSnap, errSnap, fResp, rateResp, errResp);
				Check(fSnap < fResp && rateSnap > rateResp + 0.15f && errSnap <= errResp + 2.0f && errSnap < 20.0f,
					"Snappy completes Turn_180 faster than Natural at about 1.20x with clean alignment");
			}
		}

		// 4. Wall-impact safety guard: instantaneous 4.25 -> 0.0 m/s stop never rewinds or teleports.
		{
			const ClipEntry* runStop = nullptr;
			for (const auto& c : db.clips) {
				if (c.isStop && Contains(c.name, "Run_Stop_F")) { runStop = &c; break; }
			}
			Check(runStop != nullptr, "Found Run_Stop_F clip for wall-impact test");
			if (runStop) {
				const float entryT = static_cast<float>(runStop->entryStartFrame) / runStop->fps;
				const auto wallOut = StopDistanceMatcher::ComputeCursorPlayRate(
					db, *runStop, entryT, 1.0f / 60.0f, /*actualSpeed=*/0.0f, /*remDist=*/0.0f,
					1.0f, /*crispStops=*/true, false);
				Check(wallOut.playRate >= 1.12f && wallOut.playRate <= 1.90f,
					"Sudden wall-stop clamps cursor acceleration cleanly instead of teleporting feet");
				const float postZeroT = static_cast<float>(runStop->stopZeroSpeedFrame + 2u) / runStop->fps;
				const auto settleOut = StopDistanceMatcher::ComputeCursorPlayRate(
					db, *runStop, postZeroT, 1.0f / 60.0f, 0.0f, 0.0f, 1.0f, true, false);
				Check(!settleOut.inBrakingPhase && settleOut.playRate >= 1.05f && settleOut.playRate <= 1.25f,
					"Post-zero trailing-foot settle finishes briskly without slow-motion stall");
			}
		}

		// 4. Wall-clock arrival jitter (alternating 8.3 ms / 19.4 ms) with smooth simDt (13.89 ms @ 72 Hz):
		//    Passing simDtSec into UpdateHistory / UpdateHistoryStrafe eliminates alternating ~2.5 cm
		//    sawtooth oscillations in predictedStopDistM and predictedStopTimeSec!
		{
			TrajectoryPredictor tpFree, tpStrafe, tpRef;
			TrajectoryPredictor::Config cfg{};
			cfg.mover.stopDragRate = 4.2f;
			cfg.mover.stopLinearDecelMps2 = 6.5f;
			constexpr float simDt = 1.0f / 72.0f;
			double tJitter = 0.0;
			double tConst = 0.0;
			float y = 0.0f;
			float v = 4.25f;
			float prevDistFree = 99.0f;
			float prevTimeFree = 99.0f;
			float prevDistStrafe = 99.0f;
			float maxRefErrM = 0.0f;
			bool monoFree = true;
			bool monoStrafe = true;

			for (int i = 0; i < 24; ++i) {
				const double wallDt = (i % 2 == 0) ? 0.0083 : 0.0195;
				tJitter += wallDt;
				tConst += simDt;
				const bool braking = (i >= 4);
				if (braking) {
					const float decel = v * cfg.mover.stopDragRate + cfg.mover.stopLinearDecelMps2;
					v = std::max(0.0f, v - decel * simDt);
				}
				y += v * simDt;
				const float my = braking ? 0.0f : 1.0f;

				QueryFeatures qFree{}, qStrafe{}, qRef{};
				tpFree.UpdateHistory({ .timeSec = tJitter, .capY = y, .moveY = my, .hasAuthVel = true, .authVelY = v,
					.simDtSec = simDt }, qFree, cfg);
				tpStrafe.UpdateHistoryStrafe({ .timeSec = tJitter, .capY = y, .moveY = my, .hasAuthVel = true,
					.authVelY = v, .simDtSec = simDt }, qStrafe, cfg);
				tpRef.UpdateHistory({ .timeSec = tConst, .capY = y, .moveY = my, .hasAuthVel = true, .authVelY = v,
					.simDtSec = simDt }, qRef, cfg);

				if (braking && v > 0.10f) {
					if (qFree.predictedStopDistM > prevDistFree + 1e-5f || qFree.predictedStopTimeSec > prevTimeFree + 1e-5f) {
						monoFree = false;
					}
					if (qStrafe.predictedStopDistM > prevDistStrafe + 1e-5f) {
						monoStrafe = false;
					}
					maxRefErrM = std::max(maxRefErrM, std::abs(qFree.predictedStopDistM - qRef.predictedStopDistM));
					prevDistFree = qFree.predictedStopDistM;
					prevTimeFree = qFree.predictedStopTimeSec;
					prevDistStrafe = qStrafe.predictedStopDistM;
				}
			}
			Check(monoFree && monoStrafe && maxRefErrM < 1e-4f,
				"SimDt-fed TrajectoryPredictor eliminates alternating 8.3/19.5ms wall-clock sawtooth in stop prediction");
		}

		std::printf("  [OK] Distance-Matched Stops (precomputed curves, closed-form braking, 60 Hz closed-loop alignment)\n");
	}

	// End-to-end full-body ozz + BlendStack + OffsetRootBone + FootLockIK + PelvisDynamics stop fluidity test:
	// Runs W-hold cruise -> W-release -> Stop -> full settle -> Stand_Idle_Loop across multiple starting phases
	// and all 3 feel presets, guarding against:
	//   1. Stop -> Idle planted-foot slingshot (was 1.84..3.07 m/s from premature stopSettleFrame + 45ms release)
	//   2. Pelvis fore-aft yo-yo (was 4 reversals from OffsetRootBone kAccumulate during debounce/braking)
	//   3. Stacked -22 mm PelvisDynamics sag on top of authored Stop knee-bend
	//   4. High-speed Run_Loop -> Walk_Stop posture snap in Natural
	//   5. Braking foot skating forward at rest before its authored step back to idle
	void TestCameraSteering(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Math;
		for (int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.0f / hz;
			for (bool walk : { false, true }) {
				for (float sign : { -1.0f, 1.0f }) {
					const float rate = sign * (walk ? 90.0f : 120.0f) * kDegToRad;
					std::vector<ReplayRow> rows;
					const int release = 6 * hz + static_cast<int>(std::round(0.417f * hz));
					for (int i = -4 * hz; i <= 3 * hz; ++i) {
						const float t = i * dt;
						rows.push_back({ dt, 0, t >= -3.1f && i + 4 * hz < release ? 1.0f : 0.0f, rate * std::clamp(t, 0.0f, 2.0f),
							0, 0, 0, t + 4.0 });
					}
					std::vector<ReplayFacing> facing;
					if (ReplayMovement(bank, rows, walk, &facing, {}, false, {}) || facing.size() != rows.size()) {
						Check(false, "Camera sweep returned an incomplete pose trace");
						continue;
					}
					// Mover reached half the pan rate near 400 ms and 90% near
					// 870 ms. The old jog overshot, then slowed as the arc faded in.
					float peak = 0.0f, dip = 0.0f, minRate = 0.0f;
					bool sawArc = false;
					const auto fraction = [&](std::size_t i) {
						return WrapPi(facing[i].visual - facing[i - 1].visual) / (rate * dt);
					};
					for (int i = 4 * hz + 1; i <= 6 * hz; ++i) {
						const float ratio = fraction(i);
						peak = std::max(peak, ratio);
						dip = std::max(dip, peak - ratio);
						minRate = std::min(minRate, ratio);
						sawArc |= facing[i].arc;
					}
					const float early = fraction(4 * hz + 2 * hz / 5);
					const float lag = WrapPi(rows[6 * hz].camYaw - facing[6 * hz].visual) / rate;
					Check(walk || sawArc, "Sustained jogging pan reaches a curved running clip");
					Check(minRate > -0.01f && dip < 0.06f && peak < 1.05f && peak > 0.95f,
						"Camera pan accelerates through the clip blend without reversing or overshooting");
					Check(early > 0.38f && early < 0.65f && lag > 0.39f && lag < 0.52f,
						"Camera response eases in and holds the measured turn offset");
					float fastest = 0.0f, slowest = 0.0f;
					for (std::size_t i = release; i < rows.size(); ++i) {
						fastest = std::max(fastest, fraction(i));
						slowest = std::min(slowest, fraction(i));
					}
					const float lagAfter = WrapPi(rows.back().camYaw - facing.back().visual) / rate;
					Check(fastest > 0.25f && fastest < 0.45f && slowest > -0.05f && std::abs(lagAfter) < 0.03f,
						"Camera brake eases to the last direction without a second surge or recoil");
				}
			}
		}
	}

	// The recordings started mid-stride. Recreate both entry phases directly,
	// without asking a replay from idle to choose the same leading foot.
	void TestSprintSwing(const MotionDatabase& db, const ClipLibrary& lib, const LegChainIndices& left,
		const SpineChainIndices& spine)
	{
		const auto index = [&](std::string_view name) {
			return static_cast<int>(std::ranges::find(db.clips, name, &ClipEntry::name) - db.clips.begin());
		};
		const int loop = index("M_Relaxed_Sprint_Loop_F");
		const int turn = index("M_Relaxed_Sprint_Turn_180_L_Rfoot");
		if (loop >= static_cast<int>(db.clips.size()) || turn >= static_cast<int>(db.clips.size())) {
			Check(false, "Missing sprint reversal clips");
			return;
		}
		const auto& pivot = db.clips[turn];
		const auto& sprint = db.clips[loop];
		QueryFeatures held{};
		held.steerSprint = held.sprintHeld = true;
		for (bool early : { false, true }) {
			BlendStack stack;
			auto& from = stack.PushClip(loop, .8f, true, sprint.DurationSec(), early ? 1.2f : 1.f, .1f);
			stack.PushClip(turn, pivot.apexFrame / pivot.fps - (early ? .45f : .25f), false, pivot.DurationSec(), 1.f, .21f);
			BrakeOutgoingSprint(stack, db, pivot, held);
			Check(!from.isPrimary && from.fadeRateScale == 1.f, "An early pivot or natural sprint keeps its outgoing cadence");
		}
		const auto count = lib.skeleton->num_soa_joints();
		ozz::animation::SamplingJob::Context contexts[2];
		std::vector<ozz::math::SoaTransform> samples[2], output(count);
		for (auto& ctx : contexts) ctx.Resize(lib.NumJoints());
		for (auto& sample : samples) sample.resize(count);
		std::vector<InertialPoseJoint> pose;

		struct Entry { float loopFrame, turnFrame, speed; };
		for (const auto entry : { Entry{ 26.21f, 24.f, 6.65f }, Entry{ 25.81f, 23.f, 6.94f } }) {
			QueryFeatures q{};
			q.steerSprint = q.sprintHeld = true;
			q.actualSpeedXY = entry.speed;
			const float duration = MotionMatcher::TurnEntryBlendSec(pivot, q);
			constexpr float dt = .02f;
			BlendStack stack;
			stack.PushClip(loop, entry.loopFrame / db.clips[loop].fps, true, db.clips[loop].DurationSec(), 1.10f, .1f);
			stack.PushClip(turn, entry.turnFrame / pivot.fps, false, pivot.DurationSec(), .94f,
				duration, 0.f, BlendCurve::kQuintic, dt);
			BrakeOutgoingSprint(stack, db, pivot, q);
			float peak = 0.f;
			LegFkSnapshot prev{};
			for (int i = 0; i < 12; ++i) {
				if (i) stack.AdvanceSlots(dt);
				ozz::animation::BlendingJob::Layer layers[2]{};
				int n = 0;
				for (const auto& slot : stack.Slots()) {
					if (!slot.active || slot.weight <= 0.f) continue;
					ozz::animation::SamplingJob sample;
					sample.animation = lib.animations[slot.poseIndex].get();
					sample.context = &contexts[n];
					sample.ratio = slot.localTimeSec / slot.durationSec;
					sample.output = ozz::make_span(samples[n]);
					Check(sample.Run(), "Sample sprint pose");
					AlignSprintPivot(samples[n], lib.restPose, spine, db.clips[slot.poseIndex], q.steerSprint);
					layers[n].weight = slot.weight;
					layers[n].transform = ozz::make_span(samples[n]);
					++n;
				}
				ozz::animation::BlendingJob blend;
				blend.layers = ozz::span<const ozz::animation::BlendingJob::Layer>(layers, n);
				blend.rest_pose = lib.skeleton->joint_rest_poses();
				blend.output = ozz::make_span(output);
				Check(blend.Run(), "Blend sprint reversal");
				UnpackSoaToAoS(output, lib.NumJoints(), pose);
				const auto fk = ComputeLegFk(pose, left);
				if (i) {
					float dot = 0.f;
					for (int j = 0; j < 4; ++j) dot += prev.calfRot[j] * fk.calfRot[j];
					peak = std::max(peak, 2.f * std::acos(std::min(1.f, std::abs(dot))) * OSF::Locomotion::Math::kRadToDeg);
				}
				prev = fk;
			}
			std::printf("Sprint entry %.2f -> %.0f: peak calf step %.2f degrees at 50 Hz\n", entry.loopFrame, entry.turnFrame, peak);
			Check(peak > 0.f && peak < 25.f, "Sprint loop hands off without accelerating through the braking swing");
		}
	}

	// How far a toe travels in 50 ms while the boot stays on the floor.
	float LowToeDrift(const std::vector<ReplayFacing>& frames, int from, int to, int hz)
	{
		float drift = 0.0f;
		const int window = (hz + 19) / 20;
		for (int foot : { 0, 1 }) {
			int low = 0;
			for (int i = from; i <= to; ++i) {
				const auto& toe = frames[i].toe[foot];
				low = toe.z < 0.015f && frames[i].ankle[foot].z < 0.125f ? low + 1 : 0;
				if (low > window) drift = std::max(drift, LengthXY(toe - frames[i - window].toe[foot]));
			}
		}
		return drift;
	}

	void TestSprintPivotClearance(const ResolvedBank& bank)
	{
		MotionDatabase pair;
		pair.frames.resize(120);
		ClipEntry pivot{};
		pivot.isTurn = pivot.isTurn180 = true;
		pivot.gait = ClipGait::kSprint;
		pivot.turnDir = 1;
		pivot.apexFrame = 32;
		pivot.frameCount = 60;
		pair.clips.push_back(pivot);
		pivot.startFrameIndex = 60;
		pair.clips.push_back(pivot);
		pair.frames[32].contactR = pair.frames[92].contactL = 1.f;
		QueryFeatures held{};
		held.steerSprint = true;
		const auto toeLift = [&](float untilExit) {
			FootLockController::Config cfg{};
			BlendStack exiting;
			auto& slot = exiting.ReplaceWithSingleClip(0, 0.f, false, pivot.DurationSec(), 1.f);
			slot.localTimeSec = MotionMatcher::TurnExitFrame(pivot) / pivot.fps - untilExit;
			ConfigureSteeredPivot(cfg, pair, pair.clips[0], held, exiting);
			return cfg.pivotToeClearance;
		};
		Check(toeLift(.25f) > .049f && toeLift(.11f) > .02f && toeLift(.11f) < .03f &&
			toeLift(.02f) < .002f && toeLift(0.f) == 0.f, "Sprint toe lands continuously before the loop takes over");
		Check(SprintPivotPose(pair, 0, held) == 1 && SprintPivotPose(pair, 1, held) == 1,
			"Steered turns prefer support opposite the turn direction");
		Check(SprintPivotPose(pair, 0, {}) == 0, "Unsteered pivots retain the matched foot");
		pair.clips[1].apexFrame--;
		pair.frames[91].contactL = 1.f;
		Check(SprintPivotPose(pair, 0, held) == 0, "Different braking phases cannot exchange poses");
		pair.clips[1].apexFrame++;
		pair.frames[92].contactR = 1.f;
		Check(SprintPivotPose(pair, 0, held) == 0, "Ambiguous replacement contacts preserve the original clip");

		// Exercise the complete pose after blending and IK. A fast ankle above
		// the floor is a swing. Count drift only while the toe stays low.
		struct Trial { int approachMs; int gapMs; bool dropSprint = false; bool axial = false; };
		constexpr Trial trials[] = {
			{ 920, 0 }, { 920, 24 }, { 920, 48 }, { 1280, 0 }, { 1280, 48 },
			{ 1320, 48 }, { 1420, 0 }, { 820, 0, false, true }, { 1230, 0, false, true },
			{ 1420, 48, false, true },
			// These reverse while the turning start is still handing over to the sprint loop.
			{ 780, 48, true }, { 820, 0, true }, { 860, 24, true },
			{ 920, 48, true }, { 1120, 48, true }, { 1220, 0, true }, { 1220, 48, true },
			{ 1420, 48, true }, { 1520, 48, true }
		};
		for (int hz : { 30, 60, 75, 120, 144 }) {
			const float dt = 1.0f / hz;
			const auto ticks = [hz](int ms) { return (ms * hz + 500) / 1000; };
			for (const auto& [approach, gap, dropSprint, axial] : trials) {
				for (float side : { -1.0f, 1.0f }) {
					const int start = ticks(200);
					const int release = start + ticks(approach);
					const int change = release + ticks(gap);
					std::vector<ReplayRow> rows;
					for (int i = 0; i <= change + hz; ++i) {
						const float x = i < start ? 0.0f : (i < release ? side : (i < change ? 0.0f : -side));
						const float diagonal = dropSprint ? x * .70710678f : 0.f;
						const bool sprint = i >= start && (!dropSprint || i < release);
						const float moveX = axial ? 0.f : (dropSprint ? diagonal : x);
						rows.push_back({ dt, moveX, axial ? x : -diagonal, 0, 0, 0, 0, i * double(dt), sprint });
					}
					std::vector<ReplayFacing> frames;
					if (ReplayMovement(bank, rows, false, &frames, {}, false, {}) || frames.size() != rows.size()) {
						Check(false, "Sprint reversal returned an incomplete pose trace");
						continue;
					}
					Check(frames[change + ticks(30)].turn, "Sprint reversal enters the turn promptly");
					const float drift = LowToeDrift(frames, change, change + ticks(350), hz);
					constexpr float limit = 0.15f;
					if (drift > limit)
						std::printf("Sprint scrape: %d Hz, %d ms approach, %d ms gap, side %.0f, %.2f cm\n",
							hz, approach, gap, side, 100.0f * drift);
					Check(drift <= limit, "Sprint pivot clears the floor during the fast braking swing");
					if (dropSprint) continue;
					for (int i = change + ticks(100); i <= change + ticks(920); ++i) {
						if (!frames[i].turn) continue;
						if (frames[i].kneeWidth >= .08f && frames[i].thighGap > .04f) continue;
						std::printf("Sprint stance: %d Hz, %d ms approach, %d ms gap, %c %.0f, knees %.2f cm, thighs %.2f cm\n",
							hz, approach, gap, axial ? 'Y' : 'X', side, frames[i].kneeWidth * 100.f, frames[i].thighGap * 100.f);
						Check(false, "Sprint reversal keeps the knees ordered and thighs separated through push-off");
						break;
					}
					// The ankle can travel with the turning body well after the
					// braking blend. Measure both ends of each boot through push-off.
					float slide = 0.f;
					const int span = std::max(1, hz / 20);
					for (int foot : { 0, 1 }) {
						int low = 0;
						for (int i = change + ticks(250); i <= change + hz; ++i) {
							const auto& now = frames[i];
							// Include a raised heel while the forefoot still touches.
							low = now.toe[foot].z < .025f && now.ankle[foot].z < .17f ? low + 1 : 0;
							if (low <= span) continue;
							const auto& then = frames[i - span];
							slide = std::max({slide, LengthXY(now.toe[foot] - then.toe[foot]),
								LengthXY(now.ankle[foot] - then.ankle[foot])});
						}
					}
					if (slide > .08f)
						std::printf("Pivot slide: %d Hz, %d ms approach, %d ms gap, %c %.0f, %.2f cm\n",
							hz, approach, gap, axial ? 'Y' : 'X', side, 100.f * slide);
					Check(slide <= .08f, "Held sprint keeps the support foot planted through rotation");
				}
			}
		}
	}

	// Starts, stops, small steps and cuts all blend into each other here. No clip pair is special.
	void TestMovingBootClearance(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Math;
		// Degrees are clockwise from the camera. A turn of zero just keeps going.
		struct Trial { float direction; float turn; int approachMs; int gapMs; bool sprint; bool dropSprint; };
		constexpr Trial trials[] = {
			// Reversing a sprint in its first half second, through the braking swing and the push-off.
			{ 135, 180, 340, 80, true, true }, { 135, 180, 380, 24, true, true }, { 135, 180, 340, 48, true, true },
			{ 135, 180, 300, 48, true, true }, { 315, 180, 300, 80, true, true }, { 315, 180, 340, 80, true, true },
			{ 90, 180, 300, 48, true, false }, { 270, 180, 300, 48, true, false },
			// Minus 90 rather than 270, because rounding decides which way an exact half turn goes.
			{ -90, 180, 300, 0, true, false }, { -90, 180, 340, 80, true, false },
			// Reversing at full speed, where the support boot loses its pin just before it lifts.
			{ 315, 180, 1260, 80, true, true }, { 315, 180, 1300, 24, true, true },
			// Changing direction from a jog, then from a sprint.
			{ 225, 180, 940, 0, false, false }, { 270, 180, 860, 0, false, false }, { 270, 135, 860, 0, false, false },
			{ 0, 135, 1260, 0, false, false }, { 180, 90, 780, 0, true, false },
			// Turning again while still turning, which leaves the body sideways to a straight start.
			{ 180, 135, 300, 0, true, false },
			// Setting off sideways or diagonally and carrying on.
			{ 90, 0, 300, 0, true, false }, { 135, 0, 300, 0, true, false }, { 315, 0, 300, 0, true, false }
		};
		for (int hz : { 30, 60, 75, 120, 144 }) {
			const float dt = 1.0f / hz;
			const auto ticks = [hz](int ms) { return (ms * hz + 500) / 1000; };
			for (const auto& trial : trials) {
				const int start = ticks(200), release = start + ticks(trial.approachMs), change = release + ticks(trial.gapMs);
				std::vector<ReplayRow> rows;
				for (int i = 0; i <= change + hz; ++i) {
					const float yaw = (trial.direction + (i < change ? 0.0f : trial.turn)) * kDegToRad;
					const float held = i < start || (i >= release && i < change) ? 0.0f : 1.0f;
					rows.push_back({ dt, held * std::sin(yaw), held * std::cos(yaw), 0, 0, 0, 0, i * double(dt),
						trial.sprint && i >= start && (!trial.dropSprint || i < release) });
				}
				std::vector<ReplayFacing> frames;
				if (ReplayMovement(bank, rows, false, &frames, {}, false, {}) || frames.size() != rows.size()) {
					Check(false, "Early direction change returned an incomplete pose trace");
					continue;
				}
				const float drift = LowToeDrift(frames, change, change + ticks(700), hz);
				if (drift > 0.15f)
					std::printf("Boot drag: %d Hz, %.0f deg then %.0f after %d ms, %d ms gap, sprint %d/%d, %.1f cm\n",
						hz, trial.direction, trial.turn, trial.approachMs, trial.gapMs, trial.sprint, trial.dropSprint, 100.0f * drift);
				Check(drift <= 0.15f, "A boot that travels during a blend or a turn clears the floor");
			}
		}
	}

	// The feet follow a hill. The legs must not jerk where it starts and ends, and the boots stay on the ground.
	void TestHills(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Math;
		constexpr int kHz = 60;
		constexpr float dt = 1.0f / kHz;
		const auto feel = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kNatural);
		struct Walk { float jolt = 0.0f, lowestToe = 1.0f, plantedToe = 0.0f; };
		const auto walkOver = [&](float slopeDeg, bool walk, bool sprint) {
			Body player(bank, feel);
			player.footing.hills.slopeRad = slopeDeg * kDegToRad;
			const auto& hills = player.footing.hills;
			struct Leg { Vec3 parts[3]{}, before[3]{}; int planted = 0; };
			Leg legs[2]{};
			Walk result{};
			for (int i = 0; player.y < 2.0f * (hills.kLevelM + hills.kSlopeM) + 4.0f && i < 30 * kHz; ++i) {
				const BodyInput in{ .timeSec = i * double(dt), .dt = dt, .moveY = i < kHz ? 0.0f : 1.0f, .sprint = sprint, .walk = walk };
				if (!player.Select(in)) {
					Check(false, "The hills gave no pose");
					return result;
				}
				auto& state = *player.selection;
				const auto selection = player.SelectionInput();
				const auto& clip = player.Clip();
				(void)PlaceRoot(state, selection, player.query, clip, player.sampled);
				const auto placed = PlaceFeet(state, player.brake, selection, player.query, clip, player.sampled, false, &player.footing);
				const auto& pose = state.displayedPose;
				for (int side = 0; side < 2; ++side) {
					const auto& chain = side ? state.rightLegChain : state.leftLegChain;
					const auto fk = ComputeLegFk(pose, chain);
					const auto& toe = pose[chain.toe].pos;
					const Vec3 boot = QuatRotate(fk.footRot, { toe[0], toe[1], toe[2] });
					const Vec3 parts[]{ Normalize(fk.calfPos - fk.thighPos), Normalize(fk.footPos - fk.calfPos), Normalize(boot) };
					auto& leg = legs[side];
					const bool settled = i > 3 * kHz;
					for (int part = 0; part < 3; ++part) {
						if (settled) {
							const float jolt = Length(parts[part] - leg.parts[part] * 2.0f + leg.before[part]) * kHz * kRadToDeg;
							result.jolt = std::max(result.jolt, jolt);
						}
						leg.before[part] = leg.parts[part];
						leg.parts[part] = parts[part];
					}
					if (!settled) continue;
					const Vec3 tip = TransformPoint(placed.actorWorld, fk.footPos + boot);
					const float height = tip.z - hills.HeightAt(tip.y);
					result.lowestToe = std::min(result.lowestToe, height);
					// The toes come down after the heel.
					leg.planted = (side ? player.sampled.contactR : player.sampled.contactL) > 0.95f ? leg.planted + 1 : 0;
					if (leg.planted > kHz / 8) result.plantedToe = std::max(result.plantedToe, height);
				}
			}
			return result;
		};
		for (const auto& [name, walk, sprint] : { std::tuple{ "walk", true, false }, { "jog", false, false }, { "sprint", false, true } }) {
			const auto flat = walkOver(0.0f, walk, sprint);
			for (const float slope : { 12.0f, 20.0f }) {
				const auto hill = walkOver(slope, walk, sprint);
				std::printf("  Hills, %s at %.0f deg: legs jerk %.0f deg/s per frame (flat %.0f), toes %.1f cm at the lowest, %.1f cm when planted (flat %.1f)\n",
					name, slope, hill.jolt, flat.jolt, 100.0f * hill.lowestToe, 100.0f * hill.plantedToe, 100.0f * flat.plantedToe);
				Check(hill.jolt < flat.jolt * (sprint ? 2.0f : 1.3f), "The legs move over hills almost as smoothly as on the flat");
				Check(hill.lowestToe > -0.02f, "Boots stay out of the hill");
				Check(hill.plantedToe < flat.plantedToe + 0.04f, "Planted boots rest on the hill");
			}
		}
	}

	// Flick the camera while a stop with a raised weapon plays. The hips must follow it without a jump.
	void TestArmedStops(const ResolvedBank& holstered)
	{
		using namespace OSF::Locomotion::Math;
		MotionDatabase db;
		std::string error;
		if (!db.LoadFromFile("assets/gasp_combat/combat.mmdb", error)) return Check(false, "Load the combat clips for armed stops");
		std::vector<std::string> paths;
		for (const auto& clip : db.clips) paths.push_back(clip.glbRelPath);
		ClipLibrary clips;
		if (!LoadClipLibrary(db.rootDir, paths, clips, error)) return Check(false, "Load the combat clips for armed stops");
		ResolvedBank combat;
		combat.BindBase(BankKind::Combat, std::move(db), std::move(clips));

		constexpr float kFlickSec = 0.35f;
		float worst = 0.0f, slowest = 0.0f;
		for (const auto& [hz, runMps] : { std::pair{ 30, OSF::Locomotion::Movement::kJogSpeedMps }, { 60, OSF::Locomotion::Movement::kJogSpeedMps },
				{ 120, OSF::Locomotion::Movement::kJogSpeedMps }, { 60, 4.6f } }) {
			auto feel = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kNatural);
			feel.mover.jogSpeedMps = runMps;
			const float dt = 1.0f / hz;
			for (const float travel : { 0.0f, 0.5f * kPi, kPi }) {
				for (const float spin : { 6.0f, -10.0f }) {  // rad/s
					Body player(holstered, feel, 0.0f, 0.0f, 0.0f, &combat);
					player.selection->activeBankMode = BankMode::kCombatLowerBody;
					float camera = 0.0f, before = 0.0f, settledSec = 0.0f;
					for (int i = 0; i < 4 * hz; ++i) {
						const float sec = i * dt - 1.8f;  // Since letting go.
						const bool runs = sec > -0.8f && sec < 0.0f;
						if (sec >= 0.0f && sec < kFlickSec) camera += spin * dt;
						if (!player.Select({ .timeSec = i * double(dt), .dt = dt, .moveX = runs ? std::sin(travel) : 0.0f, .moveY = runs ? std::cos(travel) : 0.0f,
								.cameraYaw = Wrap2Pi(camera), .strafing = true, .nativeSpeedMps = runs ? 5.0f : 0.0f }))
							return Check(false, "An armed stop gave no pose");
						const float body = player.selection->offsetRoot.VisualWorldHeading(player.heading);
						if (sec > 0.0f) worst = std::max(worst, std::abs(WrapPi(body - before)) - std::max(8.0f, sec < kFlickSec ? std::abs(spin) + 4.0f : 0.0f) * dt);
						if (std::abs(WrapPi(camera - body)) > 0.6f) settledSec = sec;
						before = body;
					}
					slowest = std::max(slowest, settledSec);
				}
			}
		}
		std::printf("  Armed stops under a flick: the hips turn %.1f deg more per frame than allowed, and face it after %.2f s\n", worst * kRadToDeg, slowest);
		Check(worst < 5.0f * kDegToRad, "A flick of the camera does not throw the hips round at the end of an armed stop");
		Check(slowest < 1.0f, "The hips still come round to the camera after an armed stop");
	}

	// A stick can ask for a slow walk. It sets off once and then keeps walking, or the player limps from one start to the next.
	void TestSlowSticks(const ResolvedBank& holstered)
	{
		MotionDatabase db;
		std::string error;
		std::vector<std::string> files;
		ClipLibrary clips;
		if (db.LoadFromFile("assets/gasp_combat/combat.mmdb", error)) {
			for (const auto& clip : db.clips) files.push_back(clip.glbRelPath);
		}
		if (files.empty() || !LoadClipLibrary(db.rootDir, files, clips, error)) {
			Check(false, "TestSlowSticks: failed to load the combat clips");
			return;
		}
		ResolvedBank combat;
		combat.BindBase(BankKind::Combat, std::move(db), std::move(clips));

		constexpr int kHz = 60;
		constexpr float dt = 1.0f / kHz;
		const auto feel = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kNatural);
		constexpr float kRaisedWalkMps = 4.0f, kRaisedSneakMps = 1.74f;  // Starfield's speeds for a full stick
		for (const bool raised : { false, true }) {
			for (const bool sneak : { false, true }) {
				for (const float stick : { 0.12f, 0.2f, 0.3f, 0.5f }) {
					for (const float angle : { 0.0f, 0.5f * std::numbers::pi_v<float>, std::numbers::pi_v<float> }) {
						Body player(holstered, feel, 0.0f, 0.0f, 0.0f, &combat);
						if (raised) player.selection->activeBankMode = BankMode::kHolsteredStrafeFullBody;
						int shown = -1, restarts = 0;
						float shownSec = 0.0f;
						bool walksOn = false, straight = true;
						for (int i = 0; i < 7 * kHz; ++i) {
							const float push = i < kHz ? 0.0f : stick;
							const BodyInput in{ .timeSec = i * double(dt), .dt = dt, .moveX = push * std::sin(angle), .moveY = push * std::cos(angle),
								.crouch = sneak, .strafing = raised, .nativeSpeedMps = (sneak ? kRaisedSneakMps : kRaisedWalkMps) * push };
							if (!player.Select(in)) {
								Check(false, "A slow stick gave no pose");
								return;
							}
							const auto& clip = player.Clip();
							// Finding the right foot may take a moment.
							const bool changed = player.selection->currentClip != shown || player.selection->localTimeSec < shownSec;
							if (clip.isStart && changed && i > kHz + kHz / 3) ++restarts;
							shown = player.selection->currentClip;
							shownSec = player.selection->localTimeSec;
							walksOn = clip.isLoop && clip.gait != ClipGait::kIdle;
							if (raised && walksOn) {
								const auto& frame = player.selection->ActiveBank().Motion().Database().frames[clip.startFrameIndex];
								const float x = frame.trajPosXY[4][0], y = frame.trajPosXY[4][1];
								straight = (x * std::sin(angle) + y * std::cos(angle)) > 0.9f * std::hypot(x, y);
							}
						}
						if (restarts || !walksOn || !straight)
							std::printf("  Stick %.2f at %.0f deg, %s, %s: %d restarts, %s\n", stick, angle * 180.0f / std::numbers::pi_v<float>,
								raised ? "weapon raised" : "unarmed", sneak ? "sneaking" : "walking", restarts, player.Clip().name.c_str());
						Check(!restarts && walksOn, "A slow stick sets off once and then keeps walking");
						Check(straight, "A slow stick steps the way it points");
					}
				}
			}
		}
	}

	// Nothing leads into a crouch on the move, so the blend has to give the hips time to come down.
	void TestCrouchOnTheMove(const ResolvedBank& bank)
	{
		constexpr int kHz = 60;
		constexpr float dt = 1.0f / kHz;
		const auto feel = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kNatural);
		for (const float stick : { 0.2f, 0.5f, 1.0f }) {
			for (const bool down : { true, false }) {
				float fastest = 0.0f;
				for (int phase = 0; phase < 6; ++phase) {
					Body player(bank, feel);
					const int change = 4 * kHz + phase * kHz / 6;
					float before = 0.0f;
					for (int i = 0; i < change + kHz; ++i) {
						const BodyInput in{ .timeSec = i * double(dt), .dt = dt, .moveY = i < kHz ? 0.0f : stick, .walk = stick == 1.0f,
							.crouch = (i >= change) == down };
						if (!player.Select(in)) {
							Check(false, "Crouching on the move gave no pose");
							return;
						}
						const float hips = ComputeLegFk(player.Pose(), player.selection->leftLegChain).hipsPos.z;
						if (i > change) fastest = std::max(fastest, std::abs(hips - before) * kHz);
						before = hips;
					}
				}
				std::printf("  Crouch %s at stick %.1f: hips move at most %.1f m/s\n", down ? "down" : "up", stick, fastest);
				Check(fastest < 1.7f, "The hips take their time into and out of a crouch on the move");
			}
		}
	}

	// Low steps drag the same way when they blend. Turn a walk or a crouch, then let go.
	void TestLowStepClearance(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Math;
		struct Trial { bool crouch; float direction; float turn; int approachMs; };
		constexpr Trial trials[] = {
			{ false, 225, 135, 380 }, { false, 135, 180, 540 }, { false, 180, 180, 780 }, { false, 90, 135, 460 },
			{ false, 270, 90, 620 }, { false, 315, 180, 1100 },
			// Letting go of a straight walk with the braking boot still planted behind the body.
			{ false, 0, 0, 640 }, { false, 0, 0, 660 }, { false, 0, 0, 1160 },
			{ true, 0, 180, 460 }, { true, 270, 180, 540 }, { true, 90, 135, 1020 }, { true, 180, 135, 1420 },
			{ true, 45, 90, 1340 }, { true, 90, 90, 380 }
		};
		for (int hz : { 30, 60, 75, 120, 144 }) {
			const float dt = 1.0f / hz;
			const auto ticks = [hz](int ms) { return (ms * hz + 500) / 1000; };
			for (const auto& trial : trials) {
				const int start = ticks(200), change = start + ticks(trial.approachMs), release = change + hz;
				std::vector<ReplayRow> rows;
				for (int i = 0; i <= release + 2 * hz; ++i) {
					const float yaw = (trial.direction + (i < change ? 0.0f : trial.turn)) * kDegToRad;
					const float held = i < start || i > release ? 0.0f : 1.0f;
					rows.push_back({ dt, held * std::sin(yaw), held * std::cos(yaw), 0, 0, 0, 0, i * double(dt),
						false, !trial.crouch, trial.crouch });
				}
				std::vector<ReplayFacing> frames;
				if (ReplayMovement(bank, rows, false, &frames, {}, false, {}) || frames.size() != rows.size()) {
					Check(false, "Low step returned an incomplete pose trace");
					continue;
				}
				const float drift = LowToeDrift(frames, start, static_cast<int>(frames.size()) - 1, hz);
				if (drift > 0.13f)
					std::printf("Low boot drag: %d Hz, crouch %d, %.0f deg then %.0f after %d ms, %.1f cm\n",
						hz, trial.crouch, trial.direction, trial.turn, trial.approachMs, 100.0f * drift);
				Check(drift <= 0.13f, "A walking or crouching boot clears the floor through a turn and a stop");
			}
		}
	}

	// A walk landing ends with both feet behind the hips. Whichever boot is standing must hold still while the walk loop takes over.
	// Pressing sideways just before touchdown also turns the body over the boots as they take weight.
	// Shorter steps play the clip faster. That extra clip speed must not carry the body off the capsule.
	void TestWalkStrideStaysCentered(const ResolvedBank& bank)
	{
		const auto feel = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kNatural);
		const AirborneStepResult air{};
		int starts = 0;
		for (const auto& clip : bank.Database().clips) {
			if (clip.gait != ClipGait::kWalk || clip.isCrouch || !(clip.isLoop || (clip.isStart && clip.turnDir == 0))) continue;
			starts += clip.isStart;
			for (const auto& [combat, stride] : { std::pair{ false, 1.0f }, { false, 0.72f }, { true, 1.0f }, { true, 0.72f } }) {
				const auto state = StartSelection(bank);
				state->displayedPose.resize(static_cast<std::size_t>(bank.Clips().NumJoints()));
				QueryFeatures q{};
				q.isMoving = true;
				q.walkStrideScale = stride;
				q.actualSpeedXY = bank.ClipSpeeds().walk;
				SampledFrame sampled{};
				sampled.hasMoveInput = true;
				sampled.effectiveRootSpeed = q.actualSpeedXY / stride;
				float offset = 0.0f;
				for (int i = 0; i < 240; ++i) {
					const GroundContactInput contact{ .feelCfg = feel, .airStep = air,
						.capsulePos = { 0.0f, q.actualSpeedXY * i / 60.0f, 0.0f }, .deltaTime = 1.0f / 60, .combatMode = combat };
					(void)ApplyRootTranslation(*state, contact, q, clip, sampled);
					offset = std::max(offset, state->offsetRoot.PosOffsetMagnitude());
				}
				if (offset >= 0.005f)
					std::printf("%s, %.0f%% steps, combat %d: body drifts %.1f cm\n", clip.name.c_str(), 100 * stride, combat, 100 * offset);
				Check(offset < 0.005f, "Shorter walking steps keep the body over the capsule");
			}
		}
		Check(starts > 0, "Walk starts are covered");
	}

	void TestWalkLandings(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Config;
		const auto& db = bank.Database();
		struct Turn { float side; int leadMs; };
		constexpr Turn turns[] = { { 0, 0 }, { -1, 30 }, { -1, 80 }, { 1, 30 }, { 1, 80 } };
		bool landed[2][2]{};  // light or heavy, then left or right foot
		for (int hz : { 30, 60, 144 }) {
			const float dt = 1.0f / hz;
			const int window = hz / 10;
			for (float drop : { 0.0f, 1.6f, 5.0f, 7.0f }) {
				const int jump = 5 * hz / 2;
				int ground = jump;
				for (JumpArc arc{}; ground == jump || arc.inAir; ++ground) arc.Step(ground == jump, -drop, dt);
				for (float walkSpeed : { 1.09f, 1.69f, 2.0f }) {
					Preferences prefs{};
					prefs.options.speedProfile = SpeedProfile::kCustom;
					prefs.options.customSpeeds.walk = walkSpeed;
					const auto feel = prefs.Resolve();
					for (const auto& turn : turns) {
						std::vector<ReplayRow> rows;
						for (int i = 0; i <= jump + 4 * hz; ++i) {
							const bool turned = turn.side && i >= ground - turn.leadMs * hz / 1000;
							rows.push_back({ dt, turned ? turn.side : 0.0f, turned || i * dt < 0.2f ? 0.0f : 1.0f, 0, 0, 0, 0, i * double(dt),
								false, true, false, i == jump, i < jump ? 0.0f : -drop });
						}
						std::vector<ReplayFacing> frames;
						if (ReplayMovement(bank, rows, false, &frames, {}, false, {}, feel) || frames.size() != rows.size()) {
							Check(false, "Walking jump returned an incomplete pose trace");
							continue;
						}
						const auto touchdown = std::ranges::find(frames, true, &ReplayFacing::landing);
						if (touchdown == frames.end() || db.clips[touchdown->clip].jumpTargetGait != 1u) {
							Check(false, "A walking jump lands in a walk landing");
							continue;
						}
						const auto& clip = db.clips[touchdown->clip];
						if (!turn.side) landed[clip.jumpKind == JumpClipKind::kLandHeavy][clip.jumpFootSide > 0] = true;

						// How far a loaded boot travels in 100 ms, once the landing itself has settled.
						float slide = 0.0f;
						for (int foot : { 0, 1 }) {
							int planted = 0;
							for (auto i = touchdown - frames.begin() + window; i < std::ssize(frames); ++i) {
								const auto& now = frames[i];
								planted = now.contact[foot] >= 0.99f && now.ankle[foot].z < 0.14f && now.toe[foot].z < 0.05f ? planted + 1 : 0;
								if (planted <= window) continue;
								const auto& then = frames[i - window];
								slide = std::max(slide, std::min(LengthXY(now.ankle[foot] - then.ankle[foot]), LengthXY(now.toe[foot] - then.toe[foot])));
							}
						}
						const float limit = turn.side ? 0.03f : 0.02f;
						if (slide > limit)
							std::printf("Landing skate: %d Hz, %.1f m drop, %.2f m/s, side %.0f %d ms early, %s, %.1f cm\n",
								hz, drop, walkSpeed, turn.side, turn.leadMs, clip.name.c_str(), 100.0f * slide);
						Check(slide <= limit, "The standing boot holds still when a walk landing hands over to the walk");
					}
				}
			}
		}
		Check(landed[0][0] && landed[0][1] && landed[1][0] && landed[1][1], "Walk landings cover both feet, light and heavy");
	}

	void TestSprintSteering(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Math;
		// Hold W through a 160 ms mouse sweep. Repeat while dropping
		// to a jog during the braking stride or near the plant.
		struct Trial { float angle; float sprintUntil; };
		constexpr Trial trials[] = {
			{ -170, 2 }, { -95, 2 }, { 95, 2 }, { 170, 2 },
			{ -170, 0.42f }, { -95, 0.23f }, { 95, 0.41f }, { 170, 0.28f },
			{ -95, 0.61f }, { 95, 0.43f },
			// Late releases leave the turn part way through its last blend.
			{ -95, 0.58f }, { -95, 0.64f }, { -95, 0.76f }, { 95, 0.64f },
			{ -130, 0.37f }, { 130, 0.37f }, { -130, 0.40f }, { 130, 0.40f },
			// Early releases in a gentler sweep go through a curved running loop instead of a turn.
			{ -60, 0.16f }, { -60, 0.19f }
		};
		// How sharply part of the body changes its turning speed, between two spans of 1/30 s so
		// every frame rate is judged alike. Steady running reaches about 75 rad/s2.
		const auto snap = [](const std::vector<ReplayFacing>& facing, int i, int hz, float ReplayFacing::* yaw) {
			const auto at = [&](float frame) {
				const int whole = static_cast<int>(frame);
				const float from = facing[whole].*yaw;
				return frame > whole ? from + (frame - whole) * WrapPi(facing[whole + 1].*yaw - from) : from;
			};
			const float now = static_cast<float>(i), span = hz / 30.0f;
			const float step = WrapPi(at(now) - at(now - span));
			const float prior = WrapPi(at(now - span) - at(now - 2 * span));
			return std::abs(WrapPi(step - prior)) * 30.0f * 30.0f;
		};
		const auto matched = OSF::Locomotion::Config::FeelProfile::MakePreset(
			OSF::Locomotion::Config::FeelPreset::kNatural, OSF::Locomotion::Config::SpeedProfile::kMatched);
		for (int hz : { 30, 60, 75, 120, 144 }) {
			const float dt = 1.0f / hz;
			const int start = 3 * hz;
			for (const auto& [angle, sprintUntil] : trials) {
				const float side = std::copysign(1.0f, angle);
				std::vector<ReplayRow> rows;
				for (int i = -start; i <= hz; ++i) {
					const float pan = Smoothstep(0.0f, 0.16f, i * dt);
					rows.push_back({ dt, 0, i > -2 * hz ? 1.0f : 0.0f, Wrap2Pi(angle * kDegToRad * pan),
						0, 0, 0, (i + start) * double(dt), i > -2 * hz && i * dt < sprintUntil });
				}
				std::vector<ReplayFacing> facing;
				if (ReplayMovement(bank, rows, false, &facing, {}, false, {}, matched) || facing.size() != rows.size()) {
					Check(false, "Sprint sweep returned an incomplete pose trace");
					continue;
				}
				float peak = 0.0f, slowest = 100.0f, minCap = 100.0f;
				bool sawTurn = false;
				for (int i = start; i <= start + hz; ++i) {
					const float step = WrapPi(facing[i].visual - facing[i - 1].visual);
					// The centre of mass is not visible, and clips turn it against the hips and chest.
					peak = std::max({ peak, snap(facing, i, hz, &ReplayFacing::pelvis),
						snap(facing, i, hz, &ReplayFacing::shoulders) });
					sawTurn |= facing[i].turn;
					const float t = (i - start) * dt;
					if (t >= 0.16f && t <= 0.34f) {
						slowest = std::min(slowest, side * step / dt);
						minCap = std::min(minCap, side * WrapPi(facing[i].capsule - facing[i - 1].capsule) / dt);
					}
				}
				const float progress = side * WrapPi(facing[start + 2 * hz / 5].visual) * kRadToDeg;
				const float error = std::abs(WrapPi(facing.back().visual - angle * kDegToRad)) * kRadToDeg;
				const bool planted = std::abs(angle) >= 90.0f;
				Check(facing[start - 1].loop && (sawTurn || !planted), "Sprint sweep enters a planted turn from a steady loop");
				Check(!planted || (slowest > 1.5f && minCap > 1.5f), "Sprint capsule and body keep turning through the braking stride");
				if (peak >= 160.0f) std::printf("Sprint snap: %d Hz %.0f deg sprint %.2f, %.0f rad/s2\n", hz, angle, sprintUntil, peak);
				Check(peak < 160.0f, "Hips and shoulders do not snap on turn entry, push-off or sprint release");
				if (progress <= 0.30f * std::abs(angle) || error >= 5.0f)
					std::printf("Sprint sweep: %d Hz %.0f deg sprint %.2f progress %.2f error %.2f\n", hz, angle, sprintUntil, progress, error);
				Check(progress > 0.30f * std::abs(angle) && error < 5.0f, "Sprint steering reaches the target without excessive lag");
			}
		}
	}

	void TestWalkCutEntry(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Math;
		for (int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.0f / hz;
			for (float side : { -1.0f, 1.0f }) {
				std::vector<ReplayRow> rows;
				for (int i = -6 * hz; i <= hz; ++i)
					rows.push_back({ dt, i >= 0 ? side : 0.0f, i < 0 && i >= -5 * hz ? 1.0f : 0.0f,
						0, 0, 0, 0, (i + 6 * hz) * double(dt) });
				std::vector<ReplayFacing> facing;
				if (ReplayMovement(bank, rows, true, &facing, {}, false, {}) || facing.size() != rows.size()) {
					Check(false, "Walking cut returned an incomplete pose trace");
					continue;
				}
				const int start = 6 * hz;
				Check(facing[start - 1].loop && facing[start + hz / 8].turn,
					"Walking cut goes from a steady loop to the planted turn");
				float peak = 0.0f;
				for (int i = start; i <= start + hz / 10; ++i) {
					const float step = WrapPi(facing[i].visual - facing[i - 1].visual);
					const float prior = WrapPi(facing[i - 1].visual - facing[i - 2].visual);
					peak = std::max(peak, std::abs(step - prior));
				}
				Check(peak < 60.0f * dt * dt && side * WrapPi(facing.back().visual) > 1.35f,
					"Walking cut avoids the early yaw spike and still completes the turn");

				// Release at 417 ms. The lead foot is still stepping around the
				// corner. Starting a second turn adds about 150 ms on the right.
				const int release = start + static_cast<int>(std::round(25.0f * hz / 60.0f));
				for (int i = release; i <= start + hz; ++i) rows[i].mx = 0.0f;
				facing.clear();
				if (ReplayMovement(bank, rows, true, &facing, {}, false, {}) || facing.size() != rows.size()) {
					Check(false, "Interrupted walking cut returned an incomplete pose trace");
					continue;
				}
				const auto progress = [&](float time) {
					return side * WrapPi(facing[start + static_cast<int>(std::round(time * hz))].visual) * kRadToDeg;
				};
				if (progress(.6f) >= 76 || progress(.87f) < 81 || progress(1.f) > 92)
					std::printf("Walk cut: %d Hz %.0f progress %.2f %.2f %.2f\n", hz, side, progress(.6f), progress(.87f), progress(1.f));
				Check(progress(0.6f) < 76.0f && progress(0.87f) >= 81.0f && progress(1.0f) <= 92.0f,
					"Walking brake finishes a quarter turn without rushing or planting twice");
			}
		}
	}

	void TestTurnPoseSelection()
	{
		// Both feet translated together still represent the same stride.
		// The other pose is closer to the root but swaps the lead leg.
		MotionDatabase db;
		auto& clip = db.clips.emplace_back();
		clip.gait = ClipGait::kRunTurn;
		clip.isTurn = clip.hasBakedEntryWindow = true;
		clip.frameCount = clip.entryEndFrame = 2;
		clip.turnDir = 1;
		db.frames.resize(2);
		db.frames[0].lFootLocal[1] = .1f;
		db.frames[0].rFootLocal[1] = -.1f;
		db.frames[1].lFootLocal[1] = .2f;
		db.frames[1].rFootLocal[1] = .8f;
		db.BuildSearchIndex();
		const auto norm = db.turnNormalization[MotionDatabase::TurnGroup(clip.gait)];
		Check(std::abs(norm.separation - 6.25f) < .001f && norm.velocity == 1.0f,
			"Turn channels normalize the mean foot separation deviation and tolerate static velocities");
		QueryFeatures q{};
		q.isMoving = q.sustainedCut90 = q.matchPivotTiming = true;
		q.desiredSpeedXY = q.actualSpeedXY = q.smoothedSpeedXY = 3.8f;
		q.desiredFacingDeltaCw = q.turnAngleRad = 1.6f;
		q.lFootLocal[1] = -.3f;
		q.rFootLocal[1] = .3f;
		const auto indexed = MotionMatcher::Search(db, q, -1, 0);
		db.hasSearchIndex = false;
		const auto scalar = MotionMatcher::Search(db, q, -1, 0);
		Check(indexed.switched && indexed.localFrame == 1 && scalar.localFrame == indexed.localFrame &&
			std::abs(indexed.cost - scalar.cost) < .0001f, "Both search paths preserve the relative stance");
		q.camYawRateCw = 6.5f;
		Check(!MotionMatcher::IsClipAllowedForQuery(clip, q), "A fast camera sweep can pass through 90 without starting a cut");
		q.camYawRateCw = 0.f;
		Check(MotionMatcher::IsClipAllowedForQuery(clip, q), "An intentional 90 degree cut remains available");

		clip.isTurn180 = true;
		clip.apexFrame = 36;
		q.turnAngleRad = 0.f;
		Check(!MotionMatcher::IsTurn180Cancelled(clip, q, 33), "A moving plant keeps turning as the travel direction settles");
		q.desiredFacingDeltaCw = -.8f;
		Check(MotionMatcher::IsTurn180Cancelled(clip, q, 33), "Turning back still interrupts an abandoned plant");

		auto late = q;
		late.trajPosXY[2][1] = -0.25f;
		const auto boundary = MotionMatcher::Turn180PostApexStart(clip);
		Check(!MotionMatcher::IsTurn180Cancelled(clip, late, boundary - 1) &&
			MotionMatcher::IsTurn180Cancelled(clip, late, boundary),
			"Backward travel first affects cancellation at the post-apex boundary");
		late.inReversal = true;
		Check(!MotionMatcher::IsTurn180Cancelled(clip, late, boundary),
			"An active reversal ignores backward forecast samples");

		BlendStack stack;
		stack.PushClip(0, 0.f, true, 1.f, 1.f, .1f);
		stack.PushClip(1, 0.f, false, 1.f, 1.f, MotionMatcher::TurnEntryBlendSec(clip, q), 0.f,
			BlendCurve::kQuadraticInOut);
		// Relative turn weights from the 60 Hz Mover run.
		for (int tick = 1; tick <= 18; ++tick) {
			stack.AdvanceSlots(1.f / 60);
			const float w = stack.PrimarySlot()->weight;
			if (tick == 1 || tick % 3 == 0) {
				constexpr float expected[]{ .0062f, .0556f, .2222f, .5f, .7778f, .9444f, 1.f };
				Check(std::abs(w - expected[tick / 3]) < .0002f, "Turn blend follows the measured Mover weights");
			}
		}
	}

	void TestReversalMomentum(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Config;
		using OSF::Locomotion::Movement::SmoothMover;

		// Compare a variable frame cadence with the same interval in a
		// single step, including the state handed to trajectory prediction.
		const auto cfg = FeelProfile::MakePreset(FeelPreset::kNatural).mover;
		SmoothMover mover;
		mover.SeedVelocity(0.f, cfg.jogSpeedMps);
		const auto first = mover.Step(0.f, -1.f, false, false, 0.f, 0.f, .012f, cfg);
		SmoothMover forecast;
		forecast.RestorePredictionState(first.velX, first.velY, mover.CapturePredictionState());
		const auto predicted = forecast.Step(0.f, -1.f, false, false, 0.f, 0.f, .048f, cfg);
		const auto split = mover.Step(0.f, -1.f, false, false, 0.f, 0.f, .048f, cfg);
		mover.SeedVelocity(0.f, cfg.jogSpeedMps);
		const auto single = mover.Step(0.f, -1.f, false, false, 0.f, 0.f, .060f, cfg);
		Check(single.inReversalPivot && std::abs(split.velY - single.velY) < .001f &&
			std::abs(predicted.velY - single.velY) < .001f, "Variable steps and predicted reversals share the same brake clock");

		for (int hz : { 30, 60, 120, 144 }) {
			for (auto gait : { ClipGait::kWalk, ClipGait::kCrouch, ClipGait::kRunTurn, ClipGait::kSprint }) {
				const bool slow = gait == ClipGait::kWalk || gait == ClipGait::kCrouch;
				const bool sprint = gait == ClipGait::kSprint;
				const int start = 3 * hz;
				std::vector<ReplayRow> rows;
				for (int i = -start; i < hz; ++i) {
					const float y = i < -2 * hz ? 0.f : i < 0 ? 1.f : -1.f;
					rows.push_back({ 1.f / hz, 0.f, y, 0, 0, 0, 0, (i + start) / double(hz), sprint, false, gait == ClipGait::kCrouch });
				}
				std::vector<ReplayFacing> frames;
				if (ReplayMovement(bank, rows, gait == ClipGait::kWalk, &frames, {}, false, {}) || frames.size() != rows.size()) {
					Check(false, "Reversal momentum replay returned an incomplete trace");
					continue;
				}
				int plant = start;
				while (plant < start + hz && frames[plant].forwardSpeed > .01f) ++plant;
				const float duration = (plant + 1 - start) / float(hz);
				const float entry = frames[start - 1].forwardSpeed;
				const float speed = frames[start + int(std::round(.10f * hz)) - 1].forwardSpeed;
				const float target = sprint ? .417f : gait == ClipGait::kCrouch ? .217f : slow ? .267f : .30f;
				Check(frames[start + hz / 8].turn && frames.back().forwardSpeed < -.5f,
					"Each gait enters a moving pivot and pushes off in the new direction");
				Check(std::abs(duration - target) < .01f + 1.f / hz,
					"Reversal brakes through the gait's plant before changing direction");
				Check(speed > .62f * entry && speed < .98f * entry, "The first braking stride carries its approach momentum");
				// Measured 100 ms into the 60 Hz GASP W -> S reversals.
				if (hz == 60 && (gait == ClipGait::kWalk || gait == ClipGait::kRunTurn))
					Check(std::abs(speed - (slow ? 1.26f : 2.92f)) < .06f,
						"Walk and jog keep the Mover approach speed through the first braking step");
			}
		}
	}

	// 60 Hz Game Animation Sample Mover. Sample the visible body every
	// 200 ms from the input edge. The same W/S swap can land on either
	// foot and the two sprint variants differ by nearly half a second.
	void TestMoverHalfTurns(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Math;
		struct Route
		{
			int approach;
			bool late;
		};
		constexpr Route routes[] = {
			{ 101, false }, { 113, false }, { 124, true }, { 130, true },
			{ 136, false }, { 142, false }, { 148, false }, { 160, true }
		};
		// Rounded Mover headings relative to the approach, grouped by plant.
		constexpr float early[] = { 30, 104, 175, 180, 180, 180 };
		constexpr float late[] = { 0, 1, 20, 87, 171, 179 };
		constexpr float low[] = { 16, 59, 108, 151, 177, 180 };
		const auto matched = OSF::Locomotion::Config::FeelProfile::MakePreset(
			OSF::Locomotion::Config::FeelPreset::kNatural, OSF::Locomotion::Config::SpeedProfile::kMatched);
		const auto replay = [&](bool crouch, int approach, float direction, int hold, int gap = 0) {
			const int change = 89 + approach + gap;
			const float startYaw = direction < 0.f ? kPi : 0.f;
			std::vector<ReplayRow> rows;
			for (int i = 0; i <= change + hold + 105; ++i) {
				float y = 0.f;
				if (i >= 89 && i < change - gap) y = direction;
				if (i >= change && i < change + hold) y = -direction;
				rows.push_back({ 1.f / 60, 0.f, y, 0, startYaw, 0, 0, (i + 1) / 60.0,
					!crouch && i >= 75, false, crouch && i >= 23 });
			}
			std::vector<ReplayFacing> frames;
			if (ReplayMovement(bank, rows, false, &frames, {}, false, {}, matched) || frames.size() != rows.size()) {
				Check(false, "Mover half-turn replay returned an incomplete trace");
				frames.clear();
			}
			return frames;
		};
		float exitSpeed = 0.f;
		for (bool crouch : { false, true }) {
			for (const auto& route : routes) {
				const auto& reference = crouch ? low : route.late ? late : early;
				for (float direction : { 1.f, -1.f }) {
					const auto frames = replay(crouch, route.approach, direction, 105);
					if (frames.empty()) continue;
					const int change = 89 + route.approach;
					if (!crouch) exitSpeed -= direction * frames[change + 60].forwardSpeed;
					float error = 0.f;
					for (int j = 0; j < 6; ++j) {
						const float heading = frames[change + 12 * (j + 1)].visual - frames.front().visual;
						error += std::abs(WrapPi(heading + reference[j] * kDegToRad));
					}
					Check(error / 6.f < 12.f * kDegToRad,
						"Held sprint and crouch follow the captured lead foot and visible half-turn timing");

					// The same recording ends with release from the new heading.
					float travel = 0.f;
					for (std::size_t i = change + 105; i < frames.size(); ++i)
						travel -= direction * frames[i].forwardSpeed / 60.f;
					Check(std::abs(travel - (crouch ? .30f : 2.30f)) < (crouch ? .06f : .25f),
						"After push-off, releasing sprint or crouch reproduces the Mover stopping distance");
				}
			}
			for (int hold : { 6, 12, 18, 25, 45 }) {
				const auto frames = replay(crouch, 124, 1.f, hold);
				if (frames.empty()) continue;
				const auto& end = frames.back();
				Check(!end.turn && std::abs(WrapPi(end.visual)) > 160.f * kDegToRad &&
					std::abs(WrapPi(end.capsule)) > 160.f * kDegToRad,
					"Releasing a committed half turn finishes the plant and settles facing back");
			}
		}
		exitSpeed /= 2.f * std::size(routes);
		std::printf("  Mean sprint speed 1 s into held reversals %.3f m/s (Mover 4.55)\n", exitSpeed);
		Check(std::abs(exitSpeed - 4.55f) < .12f, "Held sprint recovers Mover push-off speed on both lead feet");

		// Mover key-up samples at 60 Hz. Travel is positive toward the
		// original approach. Yaw is relative to it at 250 ms intervals.
		struct SprintRelease
		{
			int approach, hold;
			float travel;
			float yaw[4];
			float backwardYaw[4]{}; // only where Mover chose a different braking stride
		};
		constexpr SprintRelease releases[] = {
			{ 124, 6, 1.09f, { 0, 19, 90, 161 } },
			{ 124, 12, .39f, { 18, 90, 161, 180 } },
			{ 124, 18, .11f, { 8, 53, 118, 169 } },
			{ 124, 25, -.06f, { 102, 180, 180, 180 } },
			{ 124, 32, -.29f, { 44, 80, 131, 171 } },
			{ 124, 45, -.93f, { 112, 141, 173, 179 } },
			{ 130, 6, 1.09f, { 3, 58, 137, 179 }, { 1, 49, 127, 178 } },
			{ 130, 12, .39f, { 1, 44, 122, 176 }, { 18, 90, 161, 180 } },
			{ 130, 39, -.60f, { 77, 125, 170, 180 } },
			{ 136, 6, 1.09f, { 33, 85, 151, 180 } },
			{ 136, 12, .39f, { 61, 89, 141, 177 } },
			{ 136, 15, .21f, { 98, 111, 140, 169 } },
			{ 136, 18, .11f, { 126, 161, 180, 180 } },
			{ 136, 32, -.29f, { 179, 180, 180, 180 } },
			{ 136, 45, -.94f, { 180, 180, 180, 180 } },
			{ 148, 6, 1.09f, { 27, 40, 99, 161 } }
		};
		for (float direction : { 1.f, -1.f }) {
			float totalYawError = 0.f, totalTravelError = 0.f;
			for (const auto& release : releases) {
				const auto frames = replay(false, release.approach, direction, release.hold);
				if (frames.empty()) continue;
				const int keyUp = 89 + release.approach + release.hold;
				float travel = 0.f, peakStep = 0.f;
				for (std::size_t i = keyUp; i < frames.size(); ++i) {
					travel += direction * frames[i].forwardSpeed / 60.f;
					peakStep = std::max(peakStep, std::abs(WrapPi(frames[i].visual - frames[i - 1].visual)));
				}
				const auto& yaw = direction < 0.f && release.backwardYaw[3] > 0.f ? release.backwardYaw : release.yaw;
				float error = 0.f;
				for (int j = 0; j < 4; ++j) {
					const float heading = frames[keyUp + 15 * (j + 1)].visual - frames.front().visual;
					error += std::abs(WrapPi(heading + yaw[j] * kDegToRad));
				}
				totalYawError += error / 4.f;
				totalTravelError += std::abs(travel - release.travel);
				Check(error / 4.f < 16.f * kDegToRad && peakStep < 11.f * kDegToRad,
					"Sprint release follows the braking foot through the turn without a heading snap");
				Check(std::abs(travel - release.travel) < .24f &&
					std::abs(WrapPi(frames.back().visual - frames.front().visual + kPi)) < 5.f * kDegToRad,
					"Sprint release stops on the expected side of the plant and settles facing back");
			}
			Check(totalYawError < std::size(releases) * 7.f * kDegToRad && totalTravelError < std::size(releases) * .10f,
				"Sprint releases average within seven degrees and ten centimetres of Mover");
		}

		// A gap between keys is still a moving reversal in all three
		// Mover sprints. Compare residual speed and yaw at the next step.
		struct Brake { int gap; float speed, turnAt600ms; };
		for (const auto brake : { Brake{ 6, 5.74f, 23.f }, Brake{ 15, 4.50f, 27.f }, Brake{ 24, 2.82f, 59.f } }) {
			const auto frames = replay(false, 124, 1.f, 105, brake.gap);
			if (frames.empty()) continue;
			const int change = 89 + 124 + brake.gap;
			Check(std::abs(frames[change - 1].forwardSpeed - brake.speed) < .5f &&
				frames[change + 12].turn && std::abs(WrapPi(frames[change + 36].visual) * kRadToDeg + brake.turnAt600ms) < 18.f,
				"Sprint key gaps retain momentum and finish the forward step before turning");
		}
	}

	// Hold W, then S, long enough to cover every stride phase. One walking half turn keeps its root
	// facing the approach until after the plant. If the body gets round before that clip does, its
	// next forward step lands beside the character.
	void TestWalkHalfTurns(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Math;
		const auto& db = bank.Database();
		struct Worst { int runs = 0; float spread = 0.0f, past = 0.0f, drag = 0.0f, settle = 0.0f; };
		std::map<std::int32_t, Worst> turns;
		for (int hz : { 30, 60, 120, 144 }) {
			for (float direction : { 1.0f, -1.0f }) {
				for (int approach = 90; approach < 126; approach += 3) {
					const int change = (30 + approach) * hz / 60;
					const float start = direction < 0.0f ? kPi : 0.0f, target = start + kPi;
					std::vector<ReplayRow> rows;
					for (int i = 0; i < change + 2 * hz; ++i) {
						const float y = i * 60 < 30 * hz ? 0.0f : i < change ? direction : -direction;
						rows.push_back({ 1.0f / hz, 0.0f, y, 0, start, 0, 0, (i + 1) / double(hz) });
					}
					std::vector<ReplayFacing> frames;
					if (ReplayMovement(bank, rows, true, &frames, {}, false, {}) || frames.size() != rows.size()) {
						Check(false, "Walking half turn returned an incomplete pose trace");
						continue;
					}
					const auto turn = std::find_if(frames.begin() + change, frames.end(), [&](const ReplayFacing& f) {
						return db.clips[f.clip].IsTurn180();
					});
					if (turn == frames.end()) {
						Check(false, "A walking reversal plays a half turn");
						continue;
					}
					auto& worst = turns[turn->clip];
					++worst.runs;
					const float side = static_cast<float>(db.clips[turn->clip].turnDir);
					float drag[2]{};
					for (int i = change; i < std::ssize(frames); ++i) {
						const auto& now = frames[i];
						if (std::abs(WrapPi(now.capsule - target)) < 5.0f * kDegToRad) {
							// Both feet belong under the body along the new line of travel.
							worst.spread = std::max(worst.spread, std::abs(now.ankle[1].x - now.ankle[0].x));
							worst.past = std::max(worst.past, side * WrapPi(now.pelvis - target) * kRadToDeg);
						}
						for (int foot : { 0, 1 }) {
							// From the plant onwards, how far a toe travels without lifting clear.
							const bool low = i > change + hz / 3 && now.toe[foot].z < 0.035f && now.ankle[foot].z < 0.15f;
							drag[foot] = low ? drag[foot] + LengthXY(now.toe[foot] - frames[i - 1].toe[foot]) : 0.0f;
							worst.drag = std::max(worst.drag, drag[foot]);
						}
					}
					worst.settle = std::max(worst.settle, std::abs(WrapPi(frames.back().visual - target)) * kRadToDeg);
				}
			}
		}
		int late = 0;
		for (const auto& [index, worst] : turns) {
			const auto& clip = db.clips[index];
			late += clip.turnsAfterPlant;
			std::printf("  %s%s: %d runs, feet %.0f cm apart, hips %.0f deg past, toe drag %.0f cm, settles within %.1f deg\n",
				clip.name.c_str(), clip.turnsAfterPlant ? " (late)" : "", worst.runs, 100.0f * worst.spread, worst.past, 100.0f * worst.drag, worst.settle);
			Check(worst.spread < 0.35f && worst.past < 20.0f, "A walking half turn brings the feet and hips round together");
			// A toe can graze the height limit for the whole step at 30 Hz.
			Check(worst.drag < 0.35f, "A walking half turn lifts each foot around instead of dragging it");
			Check(worst.settle < 2.0f, "A walking half turn ends facing the new direction");
		}
		Check(turns.size() == 4 && late == 1, "Walking reversals cover both feet and sides, one of which turns after its plant");
	}

	// Turning back at speed, holstered or with Starfield's arms on a lowered weapon. The body pivots over its boots
	// instead of scraping them round.
	void TestHalfTurnSupport(const ResolvedBank& bank)
	{
		const auto feel = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kNatural);
		const auto joints = JointsByName(bank.Clips());
		const auto chain = [&](const char* thigh, const char* calf, const char* foot, const char* toe) {
			return LegChainIndices{ joints.at("com"), joints.at("c_hips"), joints.at(thigh), joints.at(calf), joints.at(foot), joints.at(toe) };
		};
		const LegChainIndices legs[]{ chain("l_thigh", "l_calf", "l_foot", "l_toe"), chain("r_thigh", "r_calf", "r_foot", "r_toe") };
		for (const auto& [name, mode, sprint] : { std::tuple{ "holstered sprint", BankMode::kHolsteredFullBody, true },
				{ "holstered jog", BankMode::kHolsteredFullBody, false }, { "armed sprint", BankMode::kWeaponLowered360LowerBody, true },
				{ "armed jog", BankMode::kWeaponLowered360LowerBody, false } }) {
			std::vector<float> scrapes;
			for (const int hz : { 30, 60, 120 }) {
				const float dt = 1.0f / hz;
				for (const float side : { -0.03f, 0.03f }) {
					for (float approach = 2.0f; approach < 2.65f; approach += 0.1f) {
						Body player(bank, feel);
						player.selection->activeBankMode = mode;
						struct { bool low = false; float scrape = 0.0f; Vec3 toe{}; } boots[2];
						float longest = 0.0f;
						for (int i = 0; i * dt < approach + 1.5f; ++i) {
							const bool back = i * dt >= approach;
							if (!player.Select({ .timeSec = i * double(dt), .dt = dt, .moveX = back ? side : 0.0f, .moveY = back ? -1.0f : 1.0f, .sprint = sprint }))
								return Check(false, "A half turn gave no pose");
							auto& state = *player.selection;
							const auto placed = PlaceOnGround(state, player.brake, player.SelectionInput(), player.query, player.Clip(), player.sampled);
							for (const int foot : { 0, 1 }) {
								auto& boot = boots[foot];
								const auto fk = ComputeLegFk(state.displayedPose, legs[foot]);
								const auto toe = WorldToe(placed.actorWorld, fk, state.displayedPose[legs[foot].toe]);
								// A boot that lands during the skid may still slide to a halt.
								const bool low = back && toe.z < 0.03f && fk.footPos.z < 0.17f && player.query.actualSpeedXY < 4.0f;
								boot.scrape = low && boot.low ? boot.scrape + LengthXY(toe - boot.toe) : 0.0f;
								longest = std::max(longest, boot.scrape);
								boot.low = low;
								boot.toe = toe;
							}
						}
						scrapes.push_back(longest);
					}
				}
			}
			std::ranges::sort(scrapes);
			const float typical = scrapes[scrapes.size() / 2];
			std::printf("  Half turns, %s: a boot scrapes %.0f cm, %.0f cm at worst\n", name, 100.0f * typical, 100.0f * scrapes.back());
			Check(typical < (sprint ? 0.10f : 0.13f) && scrapes.back() < (sprint ? 0.20f : 0.40f), "A half turn at speed does not scrape a boot round with the body");
		}
	}

	void TestWalkLooks(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Math;
		// A quick look while walking turns the hips and shoulders to the new direction and not beyond it.
		float hips = 0.0f, shoulders = 0.0f;
		for (int hz : { 30, 60, 120 }) {
			for (float angle : { -90.0f, -45.0f, 45.0f, 90.0f }) {
				for (int approach = 90; approach < 154; approach += 4) {
					const int look = (30 + approach) * hz / 60;
					const float side = std::copysign(1.0f, angle), target = angle * kDegToRad;
					std::vector<ReplayRow> rows;
					for (int i = 0; i < look + 2 * hz; ++i) {
						const float pan = Smoothstep(0.0f, 0.15f, (i - look) / float(hz));
						rows.push_back({ 1.0f / hz, 0, i * 60 < 30 * hz ? 0.0f : 1.0f, Wrap2Pi(target * pan),
							0, 0, 0, (i + 1) / double(hz) });
					}
					std::vector<ReplayFacing> frames;
					if (ReplayMovement(bank, rows, true, &frames, {}, false, {}) || frames.size() != rows.size()) {
						Check(false, "Walking look returned an incomplete pose trace");
						continue;
					}
					for (const auto& now : std::span(frames).subspan(look)) {
						hips = std::max(hips, side * WrapPi(now.pelvis - target) * kRadToDeg);
						shoulders = std::max(shoulders, side * WrapPi(now.shoulders - target) * kRadToDeg);
					}
				}
			}
		}
		// The straight walk alone swings the hips 14 degrees and the shoulders 11 degrees to each side.
		std::printf("  Walking looks: hips %.0f deg and shoulders %.0f deg past the new direction\n", hips, shoulders);
		Check(hips < 25.0f && shoulders < 20.0f, "A look while walking does not swing the body past the new direction");
	}

	void TestPivotTiming(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Math;
		// Durations are in 60 Hz ticks. Repeat the push-off release with
		// both directions and a different stride phase.
		struct Trial { bool walk; float direction; int approach; int hold; };
		constexpr Trial trials[] = {
			{ false, 1, 98, 12 }, { false, 1, 98, 18 }, { false, 1, 98, 25 }, { false, 1, 98, 70 },
			{ false, -1, 98, 25 }, { false, 1, 119, 25 }, { false, -1, 119, 25 },
			{ false, -1, 98, 70 }, { false, 1, 119, 70 }, { false, -1, 119, 70 },
			{ true, 1, 98, 25 }, { true, -1, 98, 25 }
		};
		for (int hz : { 30, 60, 120, 144 }) {
			for (const auto& [walk, direction, approach, hold] : trials) {
				std::vector<ReplayRow> rows;
				for (int i = -4 * hz; i < 2 * hz; ++i) {
					const bool approaching = i < 0 && i * 60 >= -approach * hz;
					const bool reverse = i >= 0 && i * 60 < hold * hz;
					rows.push_back({ 1.0f / hz, 0, approaching ? direction : reverse ? -direction : 0.0f,
						0, 0, 0, 0, 4.0 + double(i) / hz });
				}
				std::vector<ReplayFacing> facing;
				if (ReplayMovement(bank, rows, walk, &facing, {}, false, {}) || facing.size() != rows.size()) {
					Check(false, "Pivot timing replay returned an incomplete pose trace");
					continue;
				}
				const int start = 4 * hz;
				const auto& handoff = facing[start + hz / 2];
				const auto yaw = [&](int ticks) {
					const auto delta = facing[start + (ticks * hz + 30) / 60].visual - facing[start - 1].visual;
					return std::abs(WrapPi(delta)) * kRadToDeg;
				};
				if (hold == 18) {
					Check(handoff.standing, "A jog released at the plant finishes in place");
				} else if (hold < 70) {
					Check(handoff.refacing, "A moving reversal release keeps its braking step");
					if (hold == 25 && (yaw(36) >= 162 || yaw(66) < 162))
						std::printf("Release: %d Hz %s %.0f approach %d progress %.2f %.2f\n", hz, walk ? "walk" : "jog", direction, approach, yaw(36), yaw(66));
					if (hold == 25)
						Check(yaw(36) < 162 && yaw(66) >= 162, "Push-off brake avoids an early finish or a second long pivot");
				} else {
					// Allow a frame of sampling error at about 300 degrees per second.
					const float maxAtPushOff = 105.0f + 300.0f / hz;
					Check(handoff.turn && yaw(24) > 75 && yaw(24) < maxAtPushOff && yaw(36) > 130 && yaw(36) < 162,
						"Held jog reversal plays the approach and push-off at the authored cadence");
					Check(yaw(45) >= 162, "Both jog leads reach 90 percent of the reversal within 750 ms");
				}
			}
		}
	}

	void TestPivotRelease(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Math;
		// Replay the 300 ms reversal and the 165 degree case that used to
		// select idle at 30 Hz after the capsule advanced past the brake threshold.
		for (int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.0f / hz;
			for (bool walk : { false, true }) {
				for (float angle : { -178.0f, 165.0f, 178.0f, 180.0f }) {
					const float target = angle * kDegToRad;
					std::vector<ReplayRow> rows;
					std::size_t release = 0;
					for (int i = 1; i < 6 * hz; ++i) {
						const int tick = i * 60;
						const bool forward = tick >= 90 * hz && tick < 188 * hz;
						const bool reverse = tick >= 188 * hz && tick < 206 * hz;
						if (reverse) release = rows.size() + 1;
						rows.push_back({ dt, reverse && angle < 180 ? std::sin(target) : 0.0f,
							forward ? 1.0f : reverse ? std::cos(target) : 0.0f, 0, 0, 0, 0, double(i) / hz });
					}
					std::vector<ReplayFacing> facing;
					if (ReplayMovement(bank, rows, walk, &facing, {}, false, {}) || facing.size() != rows.size()) {
						Check(false, "Pivot release returned an incomplete pose trace");
						continue;
					}
					const auto step = [&](std::size_t i) { return WrapPi(facing[i].visual - facing[i-1].visual); };
					const float prior = step(release - 1);
					const float capsule = WrapPi(facing[release].capsule - facing[release - 1].capsule);
					const float side = angle > 0.0f && angle < 180.0f ? 1.0f : -1.0f;
					Check(side * prior > 0 && side * capsule > 0,
						"Reversal uses the requested side for the body and capsule across the yaw seam");
					Check(std::abs(prior) > dt && prior * capsule > 0 && prior * step(release) > 0,
						"Releasing a reversal keeps both the capsule and the body turning");
					// UE5 peak change was about one degree per frame at 60 Hz.
					for (auto i = release; i <= release + 2; ++i)
						Check(std::abs(step(i) - step(i-1)) < 75.0f * dt * dt,
							"Reversal hands rotation to the stop without a catch-up frame");
					Check(std::abs(WrapPi(facing.back().visual - target)) < 3.0f * kDegToRad,
						"Short reversal settles at the requested heading");
				}
			}
		}
	}

	void CheckSprintReversal(std::span<const ReplayFacing> frames)
	{
		using namespace OSF::Locomotion::Math;
		// Leave room for the approach stride and the first arm swing on exit.
		// Between them the pelvis and shoulders should turn through the plant
		// without heading back toward the approach.
		const float start = frames.front().visual;
		float side = 0.f, peakHip = 0.f, peakShoulder = 0.f, recoil = 0.f;
		bool halfway = false;
		for (const auto& frame : frames) {
			const float turn = WrapPi(frame.visual - start);
			const float progress = std::abs(turn) * kRadToDeg;
			if (progress < 40.f || progress > 155.f) continue;
			if (side == 0.f) side = std::copysign(1.f, turn);
			const float hip = side * (turn + WrapPi(frame.pelvis - frame.visual)) * kRadToDeg;
			const float shoulder = side * (turn + WrapPi(frame.shoulders - frame.visual)) * kRadToDeg;
			recoil = std::max({ recoil, peakHip - hip, peakShoulder - shoulder });
			peakHip = std::max(peakHip, hip);
			peakShoulder = std::max(peakShoulder, shoulder);
			if (!halfway && progress >= 90.f) {
				Check(frame.turn && hip >= 40.f && shoulder >= 60.f,
					"Sprint reversal brings the hips and shoulders around by the midpoint");
				halfway = true;
			}
		}
		Check(recoil <= 5.f, "Sprint reversal keeps turning through the plant");
		Check(halfway && frames.back().loop && std::abs(WrapPi(frames.back().visual - start)) > 175.f * kDegToRad,
			"Sprint reversal completes the half-turn and returns to a stride");
	}

	void TestConsecutiveSprintReversals(const ResolvedBank& bank)
	{
		using namespace OSF::Locomotion::Config;
		// No neutral frame between directions. Cross the heading seam with
		// uneven steps and one 50 ms hitch in each braking stride.
		constexpr int kLeg = 120;
		std::vector<ReplayRow> rows;
		double time = 0;
		for (int i = 0; i < 3 * kLeg; ++i) {
			const float dt = i % kLeg == 20 ? .05f : (i % 2 ? .013f : .020f);
			const float y = i / kLeg == 1 ? -1.f : 1.f;
			rows.push_back({ dt, 0, y, .3f, .3f, 0, 0, time, true });
			time += dt;
		}
		const auto feel = FeelProfile::MakePreset(FeelPreset::kNatural, SpeedProfile::kFastSprint);
		std::vector<ReplayFacing> frames;
		if (ReplayMovement(bank, rows, false, &frames, {}, false, {}, feel) || frames.size() != rows.size()) {
			Check(false, "Incomplete W to S to W sprint replay");
			return;
		}
		for (int start : { kLeg, 2 * kLeg })
			CheckSprintReversal(std::span{ frames }.subspan(start - 1, kLeg + 1));
	}

	// Repeat both key changes with a one-frame release. The optional trace
	// also covers camera sweeps and the unsteered presets for comparison.
	void TestSprintTurns(const ResolvedBank& bank, std::ostream* trace = nullptr)
	{
		using namespace OSF::Locomotion::Config;
		if (trace) {
			trace->precision(std::numeric_limits<float>::max_digits10);
			*trace << "style,speed,hz,route,side,frame,heading,body,turn,knee_width,thigh_gap,lx,ly,lz,rx,ry,rz,ltz,rtz,pelvis,shoulders\n";
		}
		for (auto style : { FeelPreset::kNatural, FeelPreset::kSnappy, FeelPreset::kWeighted }) {
			if (!trace && style != FeelPreset::kNatural) continue;
			for (auto speed : { SpeedProfile::kMatched, SpeedProfile::kFastSprint, SpeedProfile::kVanilla }) {
				const auto feel = FeelProfile::MakePreset(style, speed);
				for (int hz : { 30, 52, 60, 120, 144 }) {
					for (bool mouse : { false, true }) {
						if (!trace && mouse) continue;
						for (float side : { -1.f, 1.f }) {
							std::vector<ReplayRow> rows;
							const float dt = 1.f / hz;
							for (int i = -2 * hz; i <= 3 * hz / 2; ++i) {
								const float heading = mouse ? side * 3.06f * OSF::Locomotion::Math::Smoothstep(0.f, .23f, i * dt) : 0.f;
								const float y = mouse ? 1.f : (i < -1 ? side : i < 0 ? 0.f : -side);
								rows.push_back({ dt, 0, y, heading, 0, 0, 0, (i + 2 * hz) * double(dt), true });
							}
							std::vector<ReplayFacing> frames;
							if (ReplayMovement(bank, rows, false, &frames, {}, false, {}, feel) || frames.size() != rows.size()) {
								Check(false, "Incomplete sprint trace");
								continue;
							}
							if (!mouse && style == FeelPreset::kNatural)
								CheckSprintReversal(std::span{ frames }.subspan(2 * hz - 1));
							if (!trace) continue;
							for (int i = 2 * hz - 1; i < static_cast<int>(frames.size()); ++i) {
								const auto& f = frames[i];
								*trace << FeelProfile::PresetName(style) << ',' << FeelProfile::SpeedProfileName(speed)
								      << ',' << hz << ',' << (mouse ? "mouse" : "keys") << ',' << side << ',' << i - 2 * hz
								      << ',' << f.capsule << ',' << f.visual << ',' << f.turn << ',' << f.kneeWidth << ',' << f.thighGap;
								for (auto p : f.ankle) *trace << ',' << p.x << ',' << p.y << ',' << p.z;
								*trace << ',' << f.toe[0].z << ',' << f.toe[1].z << ',' << f.pelvis << ',' << f.shoulders << '\n';
							}
						}
					}
				}
			}
		}
	}


	enum class PoseRun { kDefault, kBodyStops, kMenuStops, kSettingsTrace, kSprintTrace };

	void TestFullBodyStopFluidity(PoseRun run = PoseRun::kDefault, std::ostream* trace = nullptr, int shard = 0, int shards = 1)
	{
		using namespace OSF::Locomotion::Config;
		using namespace OSF::Locomotion::Movement;

		MotionDatabase loadedDb;
		std::string err;
		if (!loadedDb.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err)) {
			Check(false, "FullBodyStopFluidity: failed to load holstered.mmdb");
			return;
		}
		std::vector<std::string> rels;
		rels.reserve(loadedDb.clips.size());
		for (const auto& c : loadedDb.clips) rels.push_back(c.glbRelPath);
		ClipLibrary loadedClips;
		if (!LoadClipLibrary(loadedDb.rootDir, rels, loadedClips, err)) {
			Check(false, "FullBodyStopFluidity: failed to load GLBs");
			return;
		}
		ResolvedBank bank;
		bank.BindBase(BankKind::Holstered, std::move(loadedDb), std::move(loadedClips));
		const auto& db = bank.Database();
		const auto& lib = bank.Clips();
		if (run == PoseRun::kSprintTrace) {
			TestSprintTurns(bank, trace);
			return;
		}
		const bool sweepWeight = run == PoseRun::kBodyStops;
		const bool sweepMenu = run == PoseRun::kMenuStops;
		auto* settingsTrace = run == PoseRun::kSettingsTrace ? trace : nullptr;
		TestCameraSteering(bank);
		TestSprintSteering(bank);
		TestSprintTurns(bank);
		TestConsecutiveSprintReversals(bank);
		TestSprintPivotClearance(bank);
		TestMovingBootClearance(bank);
		TestLowStepClearance(bank);
		TestHills(bank);
		TestArmedStops(bank);
		TestSlowSticks(bank);
		TestCrouchOnTheMove(bank);
		TestWalkStrideStaysCentered(bank);
		TestWalkLandings(bank);
		TestWalkCutEntry(bank);
		TestTurnPoseSelection();
		TestReversalMomentum(bank);
		TestMoverHalfTurns(bank);
		TestWalkHalfTurns(bank);
		TestHalfTurnSupport(bank);
		TestWalkLooks(bank);
		TestPivotTiming(bank);
		TestPivotRelease(bank);
		auto byName = JointsByName(lib);
		if (!byName.contains("l_toe") || !byName.contains("r_toe")) {
			Check(false, "FullBodyStopFluidity: missing toe joints");
			return;
		}
		const LegChainIndices left{ byName["com"], byName["c_hips"], byName["l_thigh"], byName["l_calf"], byName["l_foot"], byName.at("l_toe") };
		const LegChainIndices right{ byName["com"], byName["c_hips"], byName["r_thigh"], byName["r_calf"], byName["r_foot"], byName.at("r_toe") };
		const auto allJoints = AllJoints(lib);

		TestSprintSwing(db, lib, left, { left.com, left.hips,
			{ byName.at("c_spine"), byName.at("c_spine1"), byName.at("c_spine2"), byName.at("c_chest") } });
		int walkPlants[2]{};
		int resumedStops[2]{};
		int latePlants[2]{};
		int jogRestarts[2]{};
		float worstWalkBrake = 0.0f, worstWalkDip = 0.0f;
		float worstWalkSettle = 0.0f;
		float interruptedSlip = 0.0f, interruptedStance = 0.0f;
		float maxRestartSlip = 0.0f, maxRestartHipRetreat = 0.0f, maxStanceDrift = 0.0f;
		int jogPlants[2]{};
		float peakPlantSpeed = 0.0f, maxJogRecovery = 0.0f;
		using StopCase = std::tuple<FeelPreset, SpeedProfile, bool, int>;
		using StopOutcome = std::tuple<std::string, std::uint32_t, int, int>;
		std::map<StopCase, StopOutcome> stops;
		int caseIndex = 0;
		auto runFullStop = [&](const char* label, FeelPreset preset, bool walkMode, int cruiseFrames,
			bool verbose = true, int hz = 60, float camera = 0.0f, int resumeFrame = 0,
			SpeedProfile speedProfile = SpeedProfile::kMatched, const FeelProfile* configured = nullptr,
			int tapFrame = 0, bool fromIdle = false, bool suited = false, bool checkToeRoll = false,
			int steerTicks = 1) {
			if (sweepMenu && caseIndex++ % shards != shard) return 0.0f;
			const int failuresBefore = g_failures;
			const auto feel = configured ? *configured : FeelProfile::MakePreset(preset, speedProfile);
			const float dt = 1.0f / hz;
			SmoothMover sm;
			const auto selection = StartSelection(bank);
			auto& state = *selection;
			auto& orb = state.offsetRoot;
			auto& footLock = state.footLock;
			auto& disp = state.displayedPose;
			SampledFrame sampled{};
			const AirborneStepResult noAir{};
			const auto trajectoryCfg = TrajectoryFor(feel, bank);

			float capX = 0.0f, capY = 0.0f, hdg = 0.0f;
			const float initSpd = walkMode ? feel.mover.walkSpeedMps : feel.mover.jogSpeedMps;
			sm.SyncFromActual(capX, capY, 0.0f, fromIdle ? 0.0f : initSpd);

			std::int32_t curC = -1;
			float curT = 0.0f, playR = 1.0f;
			double now = 0.0;
			float lastMoveX = 0.0f, lastMoveY = 0.0f;
			std::uint64_t inputChangeNs = 0;
			BrakeTracker brake;

			bool enteredStop = false, enteredIdleAfterStop = false;
			bool plantLeft = false;  // Braking foot followed by plantTrace.
			int restStep = -1, idleStep = -1;
			Vec3 restL{}, restR{};
			float recoveryM = 0.0f;
			std::string stopClipName;
			std::uint32_t stopEntryF = 0u;
			float worstStopToIdleFootSpd = 0.0f;
			JogStopTrace plantTrace;
			float worstStopRate = 0.0f;
			float worstStopFootStepCm = 0.0f;
			float worstStopHipsStepCm = 0.0f;
			float worstStop2ndFootCm = 0.0f;
			float worstStop2ndHipsCm = 0.0f;
			float worstSettleAnyFootSpd = 0.0f;
			int   worstDdFrame = -1;
			float worstDdSpd = 0.0f, worstDdRate = 0.0f, worstDdLockL = 0.0f, worstDdLockR = 0.0f;
			float worstDdPreFkCm = 0.0f;
			float worstPelDynMm = 0.0f;
			float worstSettlePelDynMm = 0.0f;
			// A start may leave the body trailing the capsule. A stop should only close that gap.
			float stopOffsetM = std::numeric_limits<float>::infinity(), stopOffsetGrowthM = 0.0f;
			float maxStopHipsY = -9.0f, minStopHipsY = 9.0f;
			int hipsYReversals = 0;
			float hipsYAnchor = 0.0f;
			int hipsYDir = 0;
			bool hasHipsYAnchor = false;
			bool hasPrevWF = false;
			bool hasPrevPrevL = false;
			Vec3 prevWL{}, prevWR{};
			Vec3 prevLocalL{}, prevLocalR{}, prevLocalH{};
			Vec3 prevStepL{}, prevStepR{}, prevStepH{};
			int idleFramesAfterStop = 0;
			float totalTurn = 0.0f;
			int heldSamples = 0;
			float worstHeldStep = 0.0f;
			float prevLockL = 0.0f, prevLockR = 0.0f;
			WalkStopTrace walkTrace;
			WalkRestartTrace restart;
			int resumeStep = -1;
			bool directStart = false;
			bool acceptedStart = false;
			bool tapped = false;
			float lowPeak = -1e6f, brakeRetreat = 0.0f;
			// A foot that comes down after the release and rises again did not land.
			struct Dip
			{
				float top = 0.0f, bottom = 1e6f, worst = 0.0f;

				void Observe(float z)
				{
					if (z < bottom) bottom = z;
					worst = std::max(worst, std::min(top - bottom, z - bottom));
					if (z > top) { top = z; bottom = z; }
				}
			} dips[2];
			// Match the external heel-rise measurement in travel.walk_retreat.
			// A low forefoot can still slide after the ankle leaves its low band.
			struct ToePass
			{
				int samples = 0;
				float peak = 0.0f, retreat = 0.0f;
			} toes[2]{};
			float toeRetreat = -1.0f;

			for (int step = fromIdle ? -hz : 0; step < cruiseFrames + 5 * hz; ++step) {
				const bool tap = tapFrame && !tapped && curC >= 0 && db.clips[curC].isStop &&
					curT * db.clips[curC].fps >= tapFrame;
				const bool holdingW = (step >= 0 && step < cruiseFrames) || resumeStep >= 0 || tap;
				// Keep travel along world +Y while changing camera-relative input.
				// Physics sees a held steer one tick after the animation does.
				const bool steering = camera != 0.0f && step < cruiseFrames && step + steerTicks > cruiseFrames && steerTicks > 1;
				const float mx = !holdingW || steering ? 0.0f : -std::sin(camera);
				const float my = steering ? 1.0f : holdingW ? std::cos(camera) : 0.0f;
				const float targetSpd = holdingW ? initSpd : -1.0f;

				const auto out = sm.Step(mx, my, false, walkMode, camera, hdg, dt, feel.mover, false, sampled.rootMotion, 1.0f, targetSpd);
				float commitYaw = holdingW ? out.yawVelRadS * dt : 0.0f;
				float localX = 0.0f, localY = 0.0f;
				out.stopHeading.Commit(hdg, dt, std::hypot(mx, my), commitYaw, false, localX, localY);
				totalTurn += commitYaw;
				hdg = Wrap2Pi(hdg + commitYaw);
				capX += out.velX * dt;
				capY += out.velY * dt;

				const float visualHeading = state.mode == DriveMode::kActive ? orb.VisualWorldHeading(hdg) : hdg;
				QueryFeatures q{};
				const auto movement = sm.CapturePredictionState();
				// A final steer towards the camera reaches the animation input
				// after the last physics tick, while momentum is still along +Y.
				const bool steer = camera != 0.0f && step < cruiseFrames && step + steerTicks >= cruiseFrames;
				const float turnSign = steer && std::abs(camera) > 3.0f ? std::copysign(1.0f, camera) : 0.0f;
				const bool nativeWalk = walkMode && holdingW;
				const float animX = steer ? 0.0f : mx;
				const float animY = steer ? 1.0f : my;
				if (animX != lastMoveX || animY != lastMoveY) {
					inputChangeNs = static_cast<std::uint64_t>((now + 1.0) * 1e9);
				}
				lastMoveX = animX;
				lastMoveY = animY;
				state.trajectory.UpdateHistory(TrajectoryPredictor::HistoryInput{
					.timeSec = now,
					.capX = capX,
					.capY = capY,
					.headingRad = visualHeading,
					.camYawRad = camera,
					.moveX = animX,
					.moveY = animY,
					.walkMode = nativeWalk,
					.inReversalHint = out.inReversalPivot,
					.committedTurnSign = steer ? turnSign : out.committedTurnSign,
					.hasAuthVel = true,
					.authVelX = out.velX,
					.authVelY = out.velY,
					.desiredPhysSpeedMps = targetSpd,
					.capsuleTurnSign = out.activeTurnSign,
					.simDtSec = dt,
					.moverState = &movement,
					.outgoing = db.FindPlayableClip(curC),
				}, q, trajectoryCfg);
				CarryWalkSupport(q, footLock);
				if (tap) {
					tapped = true;
					Check(!q.isMoving, "One tick of input during Weighted recovery stays inside the tap filter");
				}
				if (walkMode && !holdingW && step == cruiseFrames)
					Check(q.walkMode, "Neutral input retains the walk approach when native speed clears");

				(void)state.CopyFootPoseFeatures(q);
				const std::int32_t prevC = curC;
				const float prevT = curT + dt * playR;
				const ClipSelectionInput input{
					.feelCfg = feel,
					.airStep = noAir,
					.nowSec = now,
					.deltaTime = dt,
					.capsulePos = { capX, capY, 0.0f },
					.headingRad = hdg,
					.preVisualHeading = visualHeading,
					.cameraYawRad = camera,
					.moveX = animX,
					.moveY = animY,
					.moveMag = std::hypot(animX, animY),
					.lastInputChangeNs = inputChangeNs,
					.walkMode = nativeWalk,
					.inReversalPivot = out.inReversalPivot,
					.entryBlendSec = 0.0f,
					.recordJoints = &allJoints,
				};
				const auto* selected = SelectAndSampleClips(state, input, q, sampled);
				if (!selected) {
					Check(false, "FullBodyStopFluidity: clip selection produced no pose");
					return recoveryM;
				}
				const auto& actClip = *selected;
				curC = state.currentClip;
				curT = state.localTimeSec;
				playR = state.playRate;
				const auto cf = std::clamp<std::int32_t>(static_cast<std::int32_t>(std::lround(curT * actClip.fps)),
					0, static_cast<std::int32_t>(actClip.frameCount) - 1);

				const bool resumeEdge = resumeStep >= 0 && !acceptedStart && q.isMoving;
				acceptedStart |= resumeEdge;
				if (resumeEdge) {
					directStart = sampled.SwitchedClip() && actClip.isStart && actClip.turnDir == 0 && cf == 0 &&
						actClip.gait == (walkMode ? ClipGait::kWalk : ClipGait::kRunStart);
				}
				if (sampled.SwitchedClip() && !holdingW && actClip.isStop && !enteredStop) {
					enteredStop = true;
					stopClipName = actClip.name;
					stopEntryF = static_cast<std::uint32_t>(cf);
					if (walkTrace.support >= 0) {
						Check(actClip.walkSupport == walkTrace.support && stopEntryF >= actClip.entryStartFrame && stopEntryF < actClip.entryEndFrame,
							"Planted walk selects the matching foot inside the source entry window");
					}
				}
				if (sampled.SwitchedClip() && enteredStop && actClip.gait == ClipGait::kIdle) {
					if (!enteredIdleAfterStop && prevC >= 0 && MotionMatcher::FullForwardStop(db.clips[prevC], q)) {
						const auto& stop = db.clips[prevC];
						const auto remaining = (static_cast<float>(stop.frameCount) - 1.0f - std::round(prevT * stop.fps)) / stop.fps;
						Check(remaining >= 0.60f && remaining <= 0.71f && cf == 7,
							"Full stop enters relaxed idle at frame 7 after the return step");
					}
					enteredIdleAfterStop = true;
				}
				const float cL = sampled.contactL, cR = sampled.contactR;

				const LegFkSnapshot hL = ComputeLegFk(disp, left);
				const LegFkSnapshot hR = ComputeLegFk(disp, right);
				const auto placed = PlaceOnGround(state, brake, input, q, actClip, sampled, suited);
				const auto& aw = placed.actorWorld;
				const auto& ikDbg = placed.ik;
				if (!holdingW && (actClip.isStop || enteredStop)) {
					stopOffsetM = std::min(stopOffsetM, placed.offsetM);
					stopOffsetGrowthM = std::max(stopOffsetGrowthM, placed.offsetM - stopOffsetM);
				}

				const LegFkSnapshot postL = ComputeLegFk(disp, left);
				const LegFkSnapshot postR = ComputeLegFk(disp, right);
				const Vec3 curWL = TransformPoint(aw, postL.footPos);
				const Vec3 curWR = TransformPoint(aw, postR.footPos);

				if (settingsTrace) {
					*settingsTrace << label << ',' << FeelProfile::SpeedProfileName(feel.speedProfile) << ','
						<< FeelProfile::PresetName(feel.preset) << ',' << walkMode << ',' << hz << ',' << step << ','
						<< holdingW << ',' << capY << ',' << out.speed << ',' << q.predictedStopDistM << ','
						<< curC << ',' << curT << ',' << playR << ',' << cL << ',' << cR << ','
						<< ikDbg.lockWeightL << ',' << ikDbg.lockWeightR << ',' << ikDbg.pelvisDynZ;
					for (const auto point : { curWL, curWR, WorldToe(aw, postL, disp[left.toe]), WorldToe(aw, postR, disp[right.toe]) })
						*settingsTrace << ',' << point.x << ',' << point.y << ',' << point.z;
					*settingsTrace << '\n';
				}

				if (checkToeRoll && step >= cruiseFrames && (step - cruiseFrames) * dt <= 0.35f) {
					const auto observe = [&](ToePass& pass, Vec3 ankle, Vec3 toe) {
						if (ankle.z > 0.17f || toe.z > 0.025f) {
							pass = {};
							return;
						}
						pass.peak = pass.samples ? std::max(pass.peak, toe.y) : toe.y;
						pass.retreat = std::max(pass.retreat, pass.peak - toe.y);
						if (pass.samples * dt >= 0.03f)
							toeRetreat = std::max(toeRetreat, pass.retreat);
						++pass.samples;
					};
					observe(toes[0], curWL, WorldToe(aw, postL, disp[left.toe]));
					observe(toes[1], curWR, WorldToe(aw, postR, disp[right.toe]));
				}

				if (!holdingW && walkMode && camera == 0.0f && (step - cruiseFrames) * dt <= 0.45f) {
					dips[0].Observe(postL.footPos.z);
					dips[1].Observe(postR.footPos.z);
				}

				// Include the interval before IK finds support. A late pin can
				// look perfectly steady while hiding an earlier backward slide.
				if (!holdingW && walkMode && camera == 0.0f && actClip.walkSupport >= 0 &&
				    (step - cruiseFrames) * dt <= 0.35f) {
					const bool leftLead = actClip.walkSupport == 0;
					const float y = leftLead ? curWL.y : curWR.y;
					const float z = leftLead ? postL.footPos.z : postR.footPos.z;
					lowPeak = z <= 0.145f ? std::max(lowPeak, y) : -1e6f;
					brakeRetreat = std::max(brakeRetreat, lowPeak - y);
				}
				if (!walkMode && speedProfile == SpeedProfile::kCustom && step + 1 == cruiseFrames)
					Check(actClip.gait == ClipGait::kRunLoop, "Custom jog reaches a running loop before release");
				if (walkMode && camera == 0.0f && step + 1 == cruiseFrames) {
					const int side = footLock.WalkSupport();
					walkTrace.Begin(side, aw, curWL, curWR, WorldToe(aw, side == 0 ? postL : postR, disp[side == 0 ? left.toe : right.toe]));
				}
				if (!holdingW && walkMode && camera == 0.0f && walkTrace.support < 0 && footLock.WalkSupport() >= 0) {
					const int side = footLock.WalkSupport();
					++latePlants[side];
					walkTrace.Begin(side, aw, curWL, curWR, WorldToe(aw, side == 0 ? postL : postR, disp[side == 0 ? left.toe : right.toe]));
				}
				if (!holdingW && walkTrace.support >= 0) {
					const bool isLeft = walkTrace.support == 0;
					walkTrace.Observe(curWL, curWR, WorldToe(aw, isLeft ? postL : postR, disp[isLeft ? left.toe : right.toe]), placed.footLock.walkStop.recovery);
				}
				if (step >= cruiseFrames && !holdingW && restStep < 0 && q.predictedStopDistM >= 0.0f && q.predictedStopDistM <= 0.01f) {
					restStep = step;
					restL = curWL;
					restR = curWR;
				}
				if (restStep >= 0) {
					recoveryM = std::max({ recoveryM, LengthXY(curWL - restL), LengthXY(curWR - restR) });
					if (enteredIdleAfterStop && idleStep < 0) idleStep = step;
				}
				if (step >= cruiseFrames && !holdingW && hasPrevWF) {
					const float vL = LengthXY(curWL - prevWL) / dt;
					const float vR = LengthXY(curWR - prevWR) / dt;
					if (actClip.RefacingStop() && std::abs(out.yawVelRadS) > 0.5f) {
						if (std::min(prevLockL, ikDbg.lockWeightL) > 0.95f) {
							++heldSamples;
							worstHeldStep = std::max(worstHeldStep, vL * dt);
						}
						if (std::min(prevLockR, ikDbg.lockWeightR) > 0.95f) {
							++heldSamples;
							worstHeldStep = std::max(worstHeldStep, vR * dt);
						}
					}
					prevLockL = ikDbg.lockWeightL;
					prevLockR = ikDbg.lockWeightR;
					const Vec3 dL = postL.footPos - prevLocalL;
					const Vec3 dR = postR.footPos - prevLocalR;
					const Vec3 dH = postL.hipsPos - prevLocalH;
					if (actClip.isStop) {
						worstStopRate = std::max(worstStopRate, playR);
						const float stepW = std::max(LengthXY(curWL - prevWL), LengthXY(curWR - prevWR)) * 100.0f;
						worstStopFootStepCm = std::max(worstStopFootStepCm, stepW);
						worstStopHipsStepCm = std::max(worstStopHipsStepCm, Length(dH) * 100.0f);
						if (hasPrevPrevL) {
							const float ddFNow = std::max(Length(dL - prevStepL), Length(dR - prevStepR)) * 100.0f;
							if (ddFNow > worstStop2ndFootCm) {
								worstStop2ndFootCm = ddFNow;
								worstDdFrame = cf;
								worstDdSpd = out.speed;
								worstDdRate = playR;
								worstDdLockL = ikDbg.lockWeightL;
								worstDdLockR = ikDbg.lockWeightR;
								worstDdPreFkCm = std::max(Length(hL.footPos - prevLocalL), Length(hR.footPos - prevLocalR)) * 100.0f;
							}
							worstStop2ndHipsCm = std::max(worstStop2ndHipsCm, Length(dH - prevStepH) * 100.0f);
						}
						if (out.speed <= 0.03f && cf >= static_cast<std::int32_t>(actClip.stopZeroSpeedFrame + 6u)) {
							worstSettleAnyFootSpd = std::max({ worstSettleAnyFootSpd, vL, vR });
						}
					}
					if (enteredIdleAfterStop) {
						worstStopToIdleFootSpd = std::max({ worstStopToIdleFootSpd, vL, vR });
					}
					const bool stopPlant = !enteredIdleAfterStop && actClip.isStop && out.speed <= 0.08f && !walkMode && preset != FeelPreset::kWeighted;
					if (stopPlant) {
						// Follow the authored support foot even if IK mistakenly unlocks it.
						const auto& plant = db.frames[actClip.startFrameIndex + actClip.stopZeroSpeedFrame];
						plantLeft = plant.contactL > plant.contactR;
					}
					// The return step can touch down on the first ticks of the idle blend.
					if (stopPlant || (enteredIdleAfterStop && plantTrace.lifted)) {
						plantTrace.Observe(dt, plantLeft ? cL : cR, plantLeft ? prevWL : prevWR, plantLeft ? curWL : curWR,
							WorldToe(aw, plantLeft ? postL : postR, disp[plantLeft ? left.toe : right.toe]));
					}
					if (actClip.isStop) {
						worstPelDynMm = std::min(worstPelDynMm, ikDbg.pelvisDynZ * 1000.0f);
						if (out.speed < 0.25f) {
							worstSettlePelDynMm = std::min(worstSettlePelDynMm, ikDbg.pelvisDynZ * 1000.0f);
						}
					}
					const float hy = postL.hipsPos.y;
					maxStopHipsY = std::max(maxStopHipsY, hy);
					minStopHipsY = std::min(minStopHipsY, hy);
					if (!hasHipsYAnchor) {
						hipsYAnchor = hy;
						hasHipsYAnchor = true;
					} else {
						const float delta = hy - hipsYAnchor;
						if (hipsYDir == 0) {
							if (delta > 0.025f) { hipsYDir = +1; hipsYAnchor = hy; }
							else if (delta < -0.025f) { hipsYDir = -1; hipsYAnchor = hy; }
						} else if (hipsYDir > 0) {
							if (hy > hipsYAnchor) hipsYAnchor = hy;
							else if (hipsYAnchor - hy > 0.025f) { ++hipsYReversals; hipsYDir = -1; hipsYAnchor = hy; }
						} else {
							if (hy < hipsYAnchor) hipsYAnchor = hy;
							else if (hy - hipsYAnchor > 0.025f) { ++hipsYReversals; hipsYDir = +1; hipsYAnchor = hy; }
						}
					}
					prevStepL = dL; prevStepR = dR; prevStepH = dH; hasPrevPrevL = true;
				} else if (hasPrevWF) {
					prevStepL = postL.footPos - prevLocalL;
					prevStepR = postR.footPos - prevLocalR;
					prevStepH = postL.hipsPos - prevLocalH;
					hasPrevPrevL = true;
				}
				prevWL = curWL; prevWR = curWR;
				prevLocalL = postL.footPos; prevLocalR = postR.footPos; prevLocalH = postL.hipsPos;
				hasPrevWF = true;
				now += dt;
				if (resumeStep >= 0) {
					restart.Observe(dt, curWL, curWR, TransformPoint(aw, postL.hipsPos));
					if (restart.duration >= 1.0f) break;
				} else if (resumeFrame ? (actClip.isStop && curT * actClip.fps >= resumeFrame) :
				          (enteredIdleAfterStop && ++idleFramesAfterStop * dt >= 0.58f)) {
					if (!resumeFrame && walkTrace.support < 0) break;
					restart.Begin(curWL, curWR, TransformPoint(aw, postL.hipsPos), aw.row1);
					resumeStep = step + 1;
				}
			}

			if (tapFrame) Check(tapped, "The brief tap occurred during walk recovery");
			if (resumeStep >= 0)
				Check(directStart, "Straight continuation enters the forward start immediately at frame zero");
			if (resumeFrame) {
				Check(enteredStop && !enteredIdleAfterStop && resumeStep >= 0 && restart.duration >= 1.0f,
					"Interrupted stop goes directly into a full second of motion without an idle frame");
				if (walkMode) {
					if (walkTrace.support >= 0) ++resumedStops[walkTrace.support];
					interruptedSlip = std::max({ interruptedSlip, restart.retreat[0], restart.retreat[1] });
					interruptedStance = std::max(interruptedStance, restart.SupportDrift());
					Check(restart.SupportDrift() < 0.01f && std::max(restart.retreat[0], restart.retreat[1]) < 0.01f,
						"Interrupting a walk recovery preserves support and avoids backward skating");
					Check(restart.bodyRetreat < 0.02f && std::min(restart.advance[0], restart.advance[1]) > 0.25f,
						"Interrupted walk resumes forward without pulling hips back");
				} else {
					++jogRestarts[Contains(stopClipName, "Rfoot") ? 1 : 0];
					Check(std::max(restart.retreat[0], restart.retreat[1]) < 0.025f &&
						std::min(restart.advance[0], restart.advance[1]) > 0.5f,
						"Interrupted jog preserves the braking stance and advances both feet");
				}
				if (g_failures != failuresBefore) {
					std::printf("  Interrupt %s f%d %d Hz, phase %d, support %d\n", stopClipName.c_str(), resumeFrame, hz, cruiseFrames, walkTrace.support);
					restart.Print();
				}
				return recoveryM;
			}
			Check(enteredStop && enteredIdleAfterStop && restStep >= 0 && idleStep >= restStep,
				"Full-body stop cleanly enters Stop clip and settles into Stand_Idle_Loop");
			if (camera != 0.0f) {
				Check(Contains(stopClipName, "Reface_Stop") && std::abs(totalTurn - camera) < 0.035f,
					"Reface follows the signed turn to within two degrees before idle");
				if (steerTicks == 1) Check(std::abs(capX) < 0.001f, "Stop rotation does not turn the path of travel");
				Check(heldSamples > 0 && worstHeldStep < 0.01f, "Pivot has a locked plant with under 1 cm step drift");
			} else if (!walkMode && preset != FeelPreset::kWeighted) {
				if (preset == FeelPreset::kNatural) {
					Check(Contains(stopClipName, "Run_Stop_F") && recoveryM < 0.38f,
						"Natural keeps the running plant and limits the recovery step");
					Check(plantTrace.toeDrift < 0.002f, "Natural pivots on the forefoot within 2 mm");
				} else {
					// The left foot settles a little further ahead than Epic's, which lengthens its last step.
					Check(Contains(stopClipName, "Walk_Stop_F") && recoveryM < 0.32f,
						"Snappy keeps its short upright plant");
					if (Contains(stopClipName, "Lfoot")) ++jogPlants[0];
					if (Contains(stopClipName, "Rfoot")) ++jogPlants[1];
					peakPlantSpeed = std::max(peakPlantSpeed, plantTrace.peakSpeed);
					maxJogRecovery = std::max(maxJogRecovery, recoveryM);
				}
				const float idleDelay = (idleStep - restStep) * dt;
				Check(preset == FeelPreset::kNatural ? (idleDelay > 1.50f && idleDelay < 2.20f) : idleDelay < 1.0f,
					"Natural completes the run recovery and Snappy keeps its shorter brake");
				Check(plantTrace.samples * dt >= (preset == FeelPreset::kNatural ? 0.060f : 0.099f) && plantTrace.replanted, "Jog stop covers the braking plant and full return step");
				Check(plantTrace.ankleDrift < 0.010f && plantTrace.toeDrift < 0.020f && plantTrace.peakSpeed < 0.30f,
					"Jog stop holds the braking ankle within 1 cm and toe within 2 cm until lift");
				Check(plantTrace.swingDetour < 0.04f, "Jog recovery avoids a forward kick before the step back");
			} else if (!walkMode) {
				Check(Contains(stopClipName, "Run_Stop_F"),
					"Weighted keeps its full braking stride");
			}
			Check(worstStopToIdleFootSpd < (camera != 0.0f ? 0.32f : 0.30f),
				"Stop -> Idle transition has ZERO planted-foot slingshot (< 0.32 m/s turning, 0.30 m/s straight, vs legacy 3.07 m/s)");
			Check(worstStopRate <= (preset == FeelPreset::kSnappy ? 1.35f : 1.20f),
				"Stop clip playRate stays natural and athletic (no 1.58x fast-forward blur on Run_Stop)");
			Check(worstStop2ndHipsCm < 1.28f * std::max(1.0f, 3600.0f * dt * dt),
				"Stop entry hips 2nd-derivative stays smooth (< 1.28 cm/f^2 vs legacy 2.03 cm/f^2)");
			if (walkMode && camera == 0.0f) {
				worstWalkBrake = std::max(worstWalkBrake, brakeRetreat);
				worstWalkSettle = std::max(worstWalkSettle, worstSettleAnyFootSpd);
				Check(brakeRetreat < 0.01f, "Low walk heel avoids sliding back during the initial braking step");
				worstWalkDip = std::max({ worstWalkDip, dips[0].worst, dips[1].worst });
				Check(std::max(dips[0].worst, dips[1].worst) < 0.10f, "A foot that is about to land does not spring back up in a walk stop");
				if (checkToeRoll) {
					std::printf("  Snappy slow walk %d Hz, %d frames: heel-rise toe retreat %.2f cm\n", hz, cruiseFrames, 100 * toeRetreat);
					Check(toeRetreat >= 0.0f && toeRetreat < 0.02f,
						"Slow walk has a sustained low toe pass with less than 2 cm of retreat");
				}
				Check(std::abs(worstStopRate - 1.0f) < 0.001f, "Straight walk stop plays at source rate");
				if (walkTrace.support >= 0) {
					++walkPlants[walkTrace.support];
					maxRestartSlip = std::max({ maxRestartSlip, restart.retreat[0], restart.retreat[1] });
					maxRestartHipRetreat = std::max(maxRestartHipRetreat, restart.bodyRetreat);
					maxStanceDrift = std::max(maxStanceDrift, restart.SupportDrift());
					Check(restart.SupportDrift() < 0.01f, "First support stays planted within 1 cm during a walking restart");
					Check(restart.duration >= 1.0f && std::min(restart.advance[0], restart.advance[1]) > 0.25f,
						"Both feet take a forward step after a gathered walk stop");
					Check(std::max(restart.retreat[0], restart.retreat[1]) < 0.01f && restart.bodyRetreat < 0.02f,
						"Restart keeps the planted foot within 1 cm and avoids pulling the hips backward");
					if (g_failures != failuresBefore) restart.Print();
					// A lengthened stop can carry the body past the planted heel, which then comes up a little.
					const bool stretched = feel.mover.response.stopDistance > 1.0f;
					Check(walkTrace.drift < (stretched ? 0.016f : 0.01f) && walkTrace.toeDown &&
							walkTrace.toeDrift < (stretched ? 0.020f : 0.016f) && walkTrace.rise < (stretched ? 0.035f : 0.015f),
						"Walk holds the braking ankle and toe until lift");
					Check(walkTrace.gap < walkTrace.separation && walkTrace.retreat < 0.04f,
						"Trailing foot steps forward without a backward kick");
					Check(walkTrace.lifted && walkTrace.landingDrift < 0.025f,
						"The other foot supports the return step through idle");
				}
				if (walkTrace.samples && (verbose || g_failures != failuresBefore)) walkTrace.Print();
				Check(worstSettleAnyFootSpd < 1.00f,
					"Stationary Walk_Stop settle releases FootLockIK cleanly (< 1.00 m/s vs legacy 1.83 m/s snap)");
			}
			Check(worstPelDynMm > -12.5f && worstSettlePelDynMm > -6.5f,
				"PelvisDynamics attenuates redundant braking sag during authored Stop clips (> -6.5 mm at settle vs legacy -21.7 mm)");
			Check(stopOffsetGrowthM < 0.001f && hipsYReversals <= 3,
				"A stop never pushes the body away from the capsule (no 4-way pelvis fore-aft yo-yo)");
			if (sweepWeight) {
				const StopOutcome outcome{ stopClipName, stopEntryF, restStep, idleStep };
				const auto [it, inserted] = stops.try_emplace(StopCase{ preset, speedProfile, walkMode, hz }, outcome);
				Check(inserted || it->second == outcome,
					"Weight and outfit leave stop selection, entry frame, rest and idle timing unchanged");
			}
			if (settingsTrace || sweepWeight || sweepMenu) {
				std::printf("  %s %s %s %s %d Hz: heel retreat %.2f cm, stop %s, rest %d, idle %d, failures %d\n",
					label, FeelProfile::SpeedProfileName(feel.speedProfile), FeelProfile::PresetName(feel.preset),
					walkMode ? "walk" : "jog", hz, brakeRetreat * 100.0f,
					enteredStop ? stopClipName.c_str() : "none", restStep, idleStep, g_failures - failuresBefore);
			}
			if (verbose || g_failures != failuresBefore) {
				if (camera != 0.0f)
					std::printf("  %s %d Hz walk=%d camera=%.2f turn=%.2f locked=%d maxStep=%.4f\n",
						label, hz, walkMode, camera, totalTurn, heldSamples, worstHeldStep);
				std::printf("  FullStop %-14s: %-26s(f%2u) rMax=%.2f step(F=%.1f,H=%.1f)cm dd(F=%.2f@f%d r=%.2f spd=%.2f lk=%.2f/%.2f, H=%.2f)cm idleSpd=%.2f setlSpd=%.2f\n",
					label, stopClipName.c_str(), stopEntryF, worstStopRate,
					worstStopFootStepCm, worstStopHipsStepCm,
					worstStop2ndFootCm, worstDdFrame, worstDdRate, worstDdSpd, worstDdLockL, worstDdLockR,
					worstStop2ndHipsCm, worstStopToIdleFootSpd, worstSettleAnyFootSpd);
				if (plantTrace.samples) plantTrace.Print();
				std::printf("  Recovery %s after %d frames: %.1f cm, %.0f ms to idle blend after braking\n",
					label, cruiseFrames, 100 * recoveryM, (idleStep - restStep) * dt * 1000);
				std::printf("  Braking %s: pelvis %.2f mm, settle %.2f mm, offset growth %.2f cm, reversals %d\n",
					label, worstPelDynMm, worstSettlePelDynMm, stopOffsetGrowthM * 100.0f, hipsYReversals);
			}
			return recoveryM;
		};

		std::printf("Testing end-to-end full-body stop fluidity (ozz + BlendStack + OffsetRoot + FootLockIK + PelvisDynamics)...\n");
		if (sweepMenu) {
			Preferences prefs{};
			const auto replay = [&](const std::string& label) {
				const auto profile = prefs.Resolve();
				for (int hz : { 30, 60, 120, 144 })
					for (bool walk : { false, true })
						runFullStop(label.c_str(), profile.preset, walk, hz, false, hz, 0, 0,
							profile.speedProfile, &profile);
			};
			for (auto style : { FeelPreset::kNatural, FeelPreset::kSnappy, FeelPreset::kWeighted }) {
				prefs.options.preset = style;
				for (auto speed : { SpeedProfile::kMatched, SpeedProfile::kFastSprint, SpeedProfile::kVanilla }) {
					prefs.options.speedProfile = speed;
					for (int distance = 95; distance <= 120; distance += 5) {
						prefs.movement = {};
						prefs.movement.stopDistance = static_cast<float>(distance);
						replay("stop-" + std::to_string(distance));
					}
				}
				prefs.options.speedProfile = SpeedProfile::kCustom;
				prefs.movement = {};
				// Sweep the extra walk and jog speeds outside the original menu.
				for (bool walk : { true, false }) {
					const auto& range = kSpeedSettings[walk ? 0 : 1];
					for (auto tick = std::lround(100 * range.min); tick <= std::lround(100 * range.max); ++tick) {
						if (walk ? tick >= 109 && tick <= 169 : tick >= 383 && tick <= 500) continue;
						prefs.options.customSpeeds = {};
						prefs.options.customSpeeds.*range.field = tick / 100.0f;
						for (int distance = 95; distance <= 120; distance += 5) {
							prefs.movement.stopDistance = static_cast<float>(distance);
							const auto profile = prefs.Resolve();
							const auto label = "extended-" + std::to_string(tick) + "-d" + std::to_string(distance);
							for (int hz : { 30, 60, 120, 144 })
								runFullStop(label.c_str(), style, walk, hz, false, hz, 0, 0, SpeedProfile::kCustom, &profile);
						}
					}
				}
				prefs.movement = {};
				for (float walk : { 0.70f, 1.30f, 1.90f })
					for (float jog : { 2.00f, 3.70f, 5.40f })
						for (float sprint : { 5.75f, 7.88f, 10.0f }) {
							prefs.options.customSpeeds = { walk, jog, sprint };
							replay("mixed-" + std::to_string(walk) + "-" + std::to_string(jog) + "-" + std::to_string(sprint));
						}
				for (float walk : { 1.09f, 1.39f, 1.69f })
					for (float jog : { 3.83f, 4.42f, 5.0f })
						for (float sprint : { 5.98f, 6.87f, 7.75f }) {
							prefs.options.customSpeeds = { walk, jog, sprint };
							for (int acc : { 85, 100, 115 })
								for (int dist : { 95, 100, 120 }) {
									prefs.movement.acceleration = static_cast<float>(acc);
									prefs.movement.stopDistance = static_cast<float>(dist);
									prefs.body.weightTransfer = acc == 85 ? 0.0f : acc == 100 ? 100.0f : 105.0f;
									replay("gaits-" + std::to_string(int(walk * 100 + .5f)) + "-" +
										std::to_string(int(jog * 100 + .5f)) + "-" + std::to_string(int(sprint * 100 + .5f)) +
										"-a" + std::to_string(acc) + "-d" + std::to_string(dist));
								}
						}
				if (style == FeelPreset::kSnappy) {
					prefs.movement = {};
					for (auto jog = std::lround(100 * kSpeedSettings[1].min); jog <= std::lround(100 * kSpeedSettings[1].max); ++jog) {
						prefs.options.customSpeeds.jog = jog / 100.0f;
						for (int dist = 95; dist <= 120; dist += 5) {
							prefs.movement.stopDistance = static_cast<float>(dist);
							for (bool suit : { false, true }) {
								prefs.body.weightTransfer = suit ? 105.0f : 0.0f;
								const auto profile = prefs.Resolve();
								const auto label = (suit ? "suit" : "plain") + std::to_string(jog) + "-" + std::to_string(dist);
								for (int hz : { 30, 60, 120, 144 })
									runFullStop(label.c_str(), style, false, hz, false, hz, 0, 0,
										SpeedProfile::kCustom, &profile, 0, false, suit);
							}
						}
					}
				}
				prefs.body = {};
			}
			return;
		}
		if (sweepWeight) {
			// Weight transfer is the only new control that enters the leg solve.
			// Keep the existing stop limits at every selectable setting.
			for (const auto speed : { SpeedProfile::kMatched, SpeedProfile::kFastSprint, SpeedProfile::kVanilla }) {
				for (const auto preset : { FeelPreset::kNatural, FeelPreset::kSnappy, FeelPreset::kWeighted }) {
					Preferences prefs{};
					prefs.options.preset = preset;
					prefs.options.speedProfile = speed;
					for (int pct = 0; pct <= BodyPercentages::kMaxWeightTransfer; pct += 5) {
						prefs.body.weightTransfer = static_cast<float>(pct);
						const auto profile = prefs.Resolve();
						for (const bool suited : { false, true }) {
							const auto label = (suited ? "suit-" : "weight-") + std::to_string(pct);
							for (const int hz : { 30, 60, 120, 144 })
								for (const bool walk : { false, true })
									runFullStop(label.c_str(), preset, walk, hz, false, hz, 0.0f, 0, speed, &profile, 0, false, suited);
							if (preset == FeelPreset::kSnappy && speed == SpeedProfile::kVanilla) {
								// The jog-to-walk clip transition is sensitive to release timing.
								for (int hz = 31; hz < 144; ++hz) {
									if (hz == 60 || hz == 120) continue;
									runFullStop(label.c_str(), preset, false, hz, false, hz, 0.0f, 0, speed, &profile, 0, false, suited);
								}
							}
						}
					}
				}
			}
			return;
		}
		if (settingsTrace) {
			settingsTrace->precision(std::numeric_limits<float>::max_digits10);
			*settingsTrace << "fixture,speed,style,walk,hz,tick,held,y,mps,stop_m,clip,phase_s,rate,contact_l,contact_r,"
				"lock_l,lock_r,pelvis_z,left_x,left_y,left_z,right_x,right_y,right_z,lt_x,lt_y,lt_z,rt_x,rt_y,rt_z\n";
			const auto replay = [&](const char* label, const FeelProfile& profile) {
				for (const int hz : { 30, 60, 120, 144 })
					for (const bool walk : { false, true })
						runFullStop(label, profile.preset, walk, hz, false, hz, 0.0f, 0, profile.speedProfile, &profile);
			};
			for (const auto speed : { SpeedProfile::kMatched, SpeedProfile::kFastSprint, SpeedProfile::kVanilla }) {
				for (const auto preset : { FeelPreset::kNatural, FeelPreset::kSnappy, FeelPreset::kWeighted }) {
					const auto ini = std::string("[General]\nPreset=") + FeelProfile::PresetName(preset) +
						"\nSpeedProfile=" + FeelProfile::SpeedProfileName(speed) + "\n";
					FeelProfile profile{};
					Check(ParseIniText(ini, profile) && profile.preset == preset && profile.speedProfile == speed,
						"Settings replay resolves the requested preset and speed");
					replay("default", profile);
				}
			}
			FeelProfile tuned{};
			Check(ParseIniText("[General]\nPreset=Natural\nSpeedProfile=Custom\nCustomWalkMps=1.55\nPresetToggleKey=0x79\n"
				"LocomotionToggleKey=0x76\n[Tuning]\nAccelRate=6.4\nBlendDurationScale=0.95\n"
				"PelvisDynamicsScale=0.75\nSlopePostureScale=0.60\n", tuned) &&
				tuned.presetToggleVk == 0x79 && tuned.locomotionToggleVk == 0x76 && Near(tuned.walkSpeedMps, 1.55f),
				"Settings replay loads custom tuning and bindings");
			replay("tuned", tuned);
			return;
		}

		// The shortest brake exposes a late foot plant at 30 Hz (Natural) and 60 Hz (Snappy).
		Preferences slowJog{};
		slowJog.options.speedProfile = SpeedProfile::kCustom;
		slowJog.options.customSpeeds.jog = 2.00f;
		slowJog.movement.stopDistance = 95;
		for (auto style : { FeelPreset::kNatural, FeelPreset::kSnappy, FeelPreset::kWeighted }) {
			slowJog.options.preset = style;
			const auto profile = slowJog.Resolve();
			for (int hz : { 30, 60, 120, 144 })
				runFullStop("Slow jog", style, false, hz, false, hz, 0, 0, SpeedProfile::kCustom, &profile);
		}

		// Side-view repro and nearby releases, including the opposite support foot.
		Preferences slow{};
		slow.options.preset = FeelPreset::kSnappy;
		slow.options.speedProfile = SpeedProfile::kCustom;
		slow.options.customSpeeds = { 1.09f, 3.83f, 5.98f };
		slow.movement.acceleration = 85;
		slow.movement.stopDistance = 95;
		slow.body.weightTransfer = 0;
		const auto minimum = slow.Resolve();
		for (int hz : { 30, 60, 120, 144 }) {
			for (float seconds : { 7.35f, 8.0f, 8.05f, 8.10f })
				runFullStop("Snappy slow", minimum.preset, true, static_cast<int>(seconds * hz + 0.5f),
					false, hz, 0.0f, 0, minimum.speedProfile, &minimum, 0, true, true, true);
		}

		// Sweep every whole-Hz rate that can take the short debounce and
		// the first rate beyond it. Fast Sprint shares the Matched jog.
		for (const auto speed : { SpeedProfile::kMatched, SpeedProfile::kVanilla }) {
			const auto label = std::string("Snappy jog ") + FeelProfile::SpeedProfileName(speed);
			for (int hz = 29; hz <= 43; ++hz) {
				jogPlants[0] = jogPlants[1] = 0;
				peakPlantSpeed = maxJogRecovery = 0.0f;
				for (int phase = 0; phase < 3 * hz; ++phase) {
					runFullStop(label.c_str(), FeelPreset::kSnappy, false, hz + phase, false, hz, 0.0f, 0, speed);
					runFullStop(label.c_str(), FeelPreset::kSnappy, false, 3 * hz + phase, false, hz, 0.0f, 0, speed, nullptr, 0, true);
				}
				Check(jogPlants[0] && jogPlants[1], "Short jog stops exercise both braking feet at each rate");
				std::printf("  %s %d Hz, %d left, %d right, peak plant %.3f m/s, recovery %.2f cm\n",
					label.c_str(), hz, jogPlants[0], jogPlants[1], peakPlantSpeed, maxJogRecovery * 100.0f);
			}
		}
		runFullStop("FastSpr SnapJ", FeelPreset::kSnappy, false, 30, true, 30, 0.0f, 0, SpeedProfile::kFastSprint);

		runFullStop("Resp Jog ph0",  FeelPreset::kNatural, false, 45);
		runFullStop("Resp Jog ph1",  FeelPreset::kNatural, false, 52);
		runFullStop("Resp Jog ph2",  FeelPreset::kNatural, false, 59);
		runFullStop("Resp Jog ph3",  FeelPreset::kNatural, false, 66);
		runFullStop("Resp Walk",     FeelPreset::kNatural, true,  45);
		runFullStop("Snappy Jog",    FeelPreset::kSnappy,     false, 45);
		runFullStop("Weighted Jog",  FeelPreset::kWeighted,     false, 55);
		// Verify Vanilla and Fast Sprint speed profiles stay equally planted and smooth.
		runFullStop("Vanilla RespJ", FeelPreset::kNatural, false, 45, true, 60, 0.0f, 0, SpeedProfile::kVanilla);
		runFullStop("Vanilla RespW", FeelPreset::kNatural, true,  45, true, 60, 0.0f, 0, SpeedProfile::kVanilla);
		runFullStop("Vanilla SnapJ", FeelPreset::kSnappy,     false, 45, true, 60, 0.0f, 0, SpeedProfile::kVanilla);
		// The short jog brake must stay smooth even without a settling dip.
		auto noDip = FeelProfile::MakePreset(FeelPreset::kSnappy, SpeedProfile::kVanilla);
		noDip.pelvisDynamicsScale = 0;
		runFullStop("Snappy no dip", FeelPreset::kSnappy, false, 51, false, 51, 0, 0, SpeedProfile::kVanilla, &noDip);
		runFullStop("Vanilla WgtJ",  FeelPreset::kWeighted,     false, 55, true, 60, 0.0f, 0, SpeedProfile::kVanilla);
		runFullStop("FastSpr RespJ", FeelPreset::kNatural, false, 45, true, 60, 0.0f, 0, SpeedProfile::kFastSprint);
		runFullStop("FastSpr SnapJ", FeelPreset::kSnappy,     false, 45, true, 60, 0.0f, 0, SpeedProfile::kFastSprint);
		for (int hz : { 30, 60, 120, 144 }) {
			for (int phase = 0; phase < 28; ++phase) {
				runFullStop("Walk phase", FeelPreset::kNatural, true, hz + phase * hz / 20, false, hz);
			}
		}
		Check(walkPlants[0] >= 20 && walkPlants[1] >= 20, "Full-body walk stops exercise both lead feet throughout the stride");
		std::printf("  Full-body walk plants through return: %d left, %d right\n", walkPlants[0], walkPlants[1]);
		std::printf("  Maximum low walk heel retreat during braking: %.2f cm, swing dip %.2f cm\n", 100 * worstWalkBrake, 100 * worstWalkDip);
		std::printf("  Worst walk restart retreat: ankle %.2f cm, hips %.2f cm, stance drift %.2f cm\n",
			100 * maxRestartSlip, 100 * maxRestartHipRetreat, 100 * maxStanceDrift);
		// Exercise direct restarts before lift, mid-return and during
		// the final settle. Sweep the approach so both support feet occur.
		for (int hz : { 30, 60, 120, 144 }) {
			for (int phase = 0; phase < 14; ++phase) {
				for (int f : { 57, 59, 69, 78 })
					runFullStop("Resume", FeelPreset::kNatural, true, hz + phase * hz / 10, false, hz, 0.0f, f);
			}
			for (int f : { 37, 42, 48, 57, 89 })
				for (int phase : { 0, 1, 2, 3 })
					runFullStop("Resume jog", FeelPreset::kNatural, false, hz + phase * hz / 5, false, hz, 0.0f, f);
		}
		Check(latePlants[0] && latePlants[1], "Mid-stride releases acquire both braking feet after release");
		Check(jogRestarts[0] && jogRestarts[1], "Interrupted jog coverage includes both braking feet");
		Check(resumedStops[0] > 20 && resumedStops[1] > 20, "Both support feet exercised during stop interruptions");
		std::printf("  Interrupted walk plants: %d left, %d right. Worst retreat %.2f cm, stance drift %.2f cm\n",
			resumedStops[0], resumedStops[1], 100 * interruptedSlip, 100 * interruptedStance);
		// Repeat the approach and interruption sweeps for the other styles
		// at each distinct walking speed. Fast Sprint shares Matched's walk.
		for (const auto preset : { FeelPreset::kSnappy, FeelPreset::kWeighted }) {
			for (const auto speed : { SpeedProfile::kMatched, SpeedProfile::kVanilla }) {
				worstWalkBrake = worstWalkDip = worstWalkSettle = interruptedSlip = interruptedStance = 0.0f;
				for (int side : { 0, 1 }) walkPlants[side] = latePlants[side] = resumedStops[side] = 0;
				const auto name = std::string(FeelProfile::PresetName(preset)) + " " + FeelProfile::SpeedProfileName(speed);
				for (const int hz : { 30, 60, 120, 144 }) {
					// The travel course starts from rest and releases after 3.4 s.
					// Earlier releases also exercise the walk start before loop entry.
					for (const float duration : { 0.70f, 1.10f, 1.70f, 2.40f, 3.40f }) {
						const int frames = static_cast<int>(std::lround(hz * duration));
						runFullStop(name.c_str(), preset, true, frames, false, hz, 0.0f, 0, speed, nullptr, 0, true);
					}
					const auto walk = [&](int frames, int resume = 0, int tap = 0) {
						runFullStop(name.c_str(), preset, true, frames, false, hz, 0.0f, resume, speed, nullptr, tap);
					};
					if (preset == FeelPreset::kWeighted) {
						for (const int tap : { 59, 64, 69 }) walk(hz, 0, tap);
					}
					for (int phase = 0; phase < 28; ++phase) {
						const int frames = hz + phase * hz / 20;
						walk(frames);
						if (phase % 2 == 0) {
							for (const int resume : { 57, 59, 69, 78 }) walk(frames, resume);
						}
					}
				}
				for (int side : { 0, 1 }) {
					Check(walkPlants[side] >= 20 && latePlants[side] && resumedStops[side] >= 20,
						"Each style exercises both feet through late plants, holds and interruptions");
				}
				std::printf("  %s worst low heel retreat %.2f cm, swing dip %.2f cm, settle %.3f m/s, interrupted retreat %.2f cm, stance drift %.2f cm\n",
					name.c_str(), 100 * worstWalkBrake, 100 * worstWalkDip, worstWalkSettle, 100 * interruptedSlip, 100 * interruptedStance);
			}
		}
		for (int hz : { 30, 60, 120, 144 }) {
			for (bool walk : { false, true }) {
				for (float camera : { -3.12f, -1.57f, 1.57f, 3.12f }) {
					runFullStop("Reface", FeelPreset::kNatural, walk, hz, false, hz, camera);
					runFullStop("Reface", FeelPreset::kNatural, walk, hz + hz / 4, false, hz, camera);
					runFullStop("Snappy turn", FeelPreset::kSnappy, walk, hz, false, hz, camera);
					runFullStop("Weighted turn", FeelPreset::kWeighted, walk, hz, false, hz, camera);
				}
			}
		}
		// Hold the turn for 33 ms so the stop interrupts it while it is partly visible.
		for (auto preset : { FeelPreset::kNatural, FeelPreset::kSnappy, FeelPreset::kWeighted }) {
			for (int hz : { 30, 60, 120, 144 }) {
				for (bool walk : { false, true }) {
					for (float camera : { -3.12f, 3.12f }) {
						for (int phase = 0; phase < 8; ++phase) {
							runFullStop("Brief turn", preset, walk, hz + phase * hz / 8, false, hz, camera, 0,
								SpeedProfile::kMatched, nullptr, 0, false, false, false,
								static_cast<int>(std::lround(hz / 30.0f)));
						}
					}
				}
			}
		}
		// Check both left and right plants at other simulation rates.
		for (int hz : { 30, 120, 144 }) {
			const auto label = "Natural " + std::to_string(hz);
			for (int phase = 0; phase < 16; ++phase) {
				runFullStop(label.c_str(), FeelPreset::kNatural, false, hz + phase * hz / 24, false, hz);
			}
		}
		// Sweep a full left/right cycle after the travel course's 3.4 s jog.
		for (auto preset : { FeelPreset::kNatural, FeelPreset::kSnappy }) {
			const char* name = preset == FeelPreset::kNatural ? "Natural" : "Snappy";
			std::array<float, 40> recovery{};
			for (int i = 0; i < static_cast<int>(recovery.size()); ++i) {
				recovery[i] = runFullStop(name, preset, false, 204 + i, false);
			}
			const auto [lo, hi] = std::minmax_element(recovery.begin(), recovery.end());
			std::printf("  %s jog recovery over %zu release phases: %.1f to %.1f cm\n",
				name, recovery.size(), 100 * *lo, 100 * *hi);
		}
	}

	void TestWalkStartAndArcFlashRegressions()
	{
		std::printf("Testing walk-start Reface playRate floor and post-Reface Walk_Arc flash guard...\n");
		MotionDatabase db;
		std::string err;
		Check(db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err), "Load holstered.mmdb for walk-start/arc tests");
		if (db.clips.empty()) return;

		// 1. Active standstill 180-deg Walk_Reface_Start turnaround must keep a crisp >= 0.85x playRate
		//    instead of stalling into 0.57x slow-motion while capsule horizontal speed ramps from 0.25 m/s.
		const float refacePivotRate = MotionMatcher::ComputeGroundedPlayRate(
			/*actualSpeed=*/0.35f, /*clipRootSpeed=*/1.30f, /*speedScale=*/1.0f,
			/*combatMode=*/false, /*isStart=*/true, /*isLoop=*/false,
			/*hasMoveIntent=*/true, /*velDot=*/0.80f,
			/*isFadingOut=*/false, /*isStop=*/false, /*crispStops=*/true,
			/*isRefacePivot=*/true);
		const float nonRefaceLowRate = MotionMatcher::ComputeGroundedPlayRate(
			0.35f, 1.30f, 1.0f, false, true, false, true, 0.80f, false, false, true, false);
		const float opposingRefaceRate = MotionMatcher::ComputeGroundedPlayRate(
			0.35f, 1.30f, 1.0f, false, true, false, true, -0.60f, false, false, true, true);
		const float fadingRefaceRate = MotionMatcher::ComputeGroundedPlayRate(
			0.35f, 1.30f, 1.0f, false, true, false, true, 0.80f, true, false, true, true);
		std::printf("  WalkRefacePlayRate: pivot=%.2fx nonPivot=%.2fx opposing=%.2fx fading=%.2fx\n",
			refacePivotRate, nonRefaceLowRate, opposingRefaceRate, fadingRefaceRate);
		Check(refacePivotRate >= 0.84f,
			"Active standstill Reface_Start turnaround maintains >= 0.84x playRate (no 0.57x slow-mo)");
		Check(nonRefaceLowRate <= 0.55f,
			"Non-reface low-speed Start retains existing low-speed mismatch protection");
		Check(opposingRefaceRate <= 0.55f && fadingRefaceRate <= 0.30f,
			"Opposing momentum or fading-out Reface_Start still decelerates cleanly");

		// 2. Lingering sustainedCurveDir from a completed Walk_Reface_Start_180_L_Rfoot must NOT flash
		//    M_Neutral_Walk_Arc_F_Small_L once headingYawRateCw has straightened out (repro of 235512.csv f=100).
		int refaceWalkIdx = -1;
		for (std::size_t i = 0; i < db.clips.size(); ++i) {
			if (db.clips[i].name == "M_Relaxed_Walk_Reface_Start_180_L_Rfoot") {
				refaceWalkIdx = static_cast<int>(i);
				break;
			}
		}
		Check(refaceWalkIdx >= 0, "Found M_Relaxed_Walk_Reface_Start_180_L_Rfoot in holstered.mmdb");
		if (refaceWalkIdx >= 0) {
			auto makeWalkQuery = [&](float actualSpd, float smoothSpd, float omegaCw, int sustainedDir) {
				QueryFeatures q{};
				q.walkMode = true;
				q.actualSpeedXY = actualSpd;
				q.smoothedSpeedXY = smoothSpd;
				q.desiredSpeedXY = 1.70f;
				q.headingYawRateCw = omegaCw;
				q.sustainedCurveDir = static_cast<std::int8_t>(sustainedDir);
				for (int k = 0; k < 5; ++k) {
					const float t = kTrajOffsetsSec[k];
					const float ang = omegaCw * t;
					q.trajDirXY[k][0] = std::sin(ang);
					q.trajDirXY[k][1] = std::cos(ang);
					q.trajPosXY[k][0] = smoothSpd * t * std::sin(ang * 0.5f);
					q.trajPosXY[k][1] = smoothSpd * t * std::cos(ang * 0.5f);
				}
				return q;
			};

			// Frame 100 exact repro: exiting Reface_Start_180 at 1.05 m/s, straightened out (-0.20 rad/s),
			// stale sustainedCurveDir = -1 -> must pick M_Relaxed_Walk_Loop_F (NEVER Walk_Arc!).
			const auto qPostReface = makeWalkQuery(1.05f, 1.35f, -0.20f, -1);
			const auto mPostReface = MotionMatcher::Search(db, qPostReface, refaceWalkIdx, 45u, true);
			Check(!db.clips[mPostReface.clipIndex].isArcLoop,
				"Exiting Walk_Reface_Start_180 into straight walk never flashes M_Neutral_Walk_Arc");

			// Even at cruising walk speed (1.65 m/s), straightened yaw rate (-0.25 rad/s) blocks Walk_Arc.
			const auto qCruiseStraight = makeWalkQuery(1.65f, 1.65f, -0.25f, -1);
			const auto mCruiseStraight = MotionMatcher::Search(db, qCruiseStraight, -1, 0, true);
			Check(!db.clips[mCruiseStraight.clipIndex].isArcLoop,
				"Straightened cruising walk with lingering sustainedCurveDir stays in flat Walk_Loop_F");

			// Genuine tight sustained walk curve at cruising speed (1.65 m/s, -1.45 rad/s) still permits Walk_Arc.
			const auto qRealWalkCurve = makeWalkQuery(1.65f, 1.65f, -1.45f, -1);
			const auto mRealWalkCurve = MotionMatcher::Search(db, qRealWalkCurve, -1, 0, true);
			std::printf("  WalkArcGuard: postReface='%s', cruiseStraight='%s', realWalkCurve='%s'\n",
				db.clips[mPostReface.clipIndex].name.c_str(),
				db.clips[mCruiseStraight.clipIndex].name.c_str(),
				db.clips[mRealWalkCurve.clipIndex].name.c_str());
			Check(db.clips[mRealWalkCurve.clipIndex].isArcLoop && db.clips[mRealWalkCurve.clipIndex].arcDir < 0,
				"Genuine tight sustained cruising walk curve still selects M_Neutral_Walk_Arc_*_L");
		}

		// 3. Wall-blocked post-apex Turn_180 (repro of 065521.csv f=132..151):
		//    When pinned at 0.01 m/s against a cliff/wall well past apex, TurnPhaseMatcher relaxes
		//    minRate down from 0.90x so feet don't churn full-speed in place, and IsTurn180Cancelled unlocks.
		int runTurn180Idx = -1;
		for (std::size_t i = 0; i < db.clips.size(); ++i) {
			if (db.clips[i].name == "M_Relaxed_Run_Turn_R_180_Lfoot") {
				runTurn180Idx = static_cast<int>(i);
				break;
			}
		}
		Check(runTurn180Idx >= 0, "Found M_Relaxed_Run_Turn_R_180_Lfoot for wall-block test");
		if (runTurn180Idx >= 0) {
			const auto& turnClip = db.clips[static_cast<std::size_t>(runTurn180Idx)];
			TurnPhaseMatcher tpm;
			TurnPhaseMatcher::Config cfg{};
			cfg.baseRate = 1.0f;
			cfg.minRate = 0.90f;
			cfg.maxRate = 1.30f;
			const float postApexT = static_cast<float>(turnClip.apexFrame + 8u) / turnClip.fps;
			const auto outBlocked = tpm.Update(db, runTurn180Idx, turnClip, postApexT, 54u, 0.02f, 1.0f, 0.1f, 1.0f / 60.0f, cfg);
			const auto outNormal = tpm.Update(db, runTurn180Idx, turnClip, postApexT, 54u, 2.50f, 1.0f, 0.1f, 1.0f / 60.0f, cfg);

			QueryFeatures qBlocked{};
			qBlocked.desiredSpeedXY = 4.25f;
			qBlocked.actualSpeedXY = 0.02f;
			qBlocked.smoothedSpeedXY = 0.08f;
			qBlocked.inReversal = false;
			qBlocked.trajPosXY[2][1] = 0.50f;
			auto qNormal = qBlocked;
			qNormal.actualSpeedXY = 2.00f;
			qNormal.smoothedSpeedXY = 2.00f;
			const std::uint32_t checkF = turnClip.apexFrame + 10u;
			const bool cancelBlocked = MotionMatcher::IsTurn180Cancelled(turnClip, qBlocked, checkF);
			const bool cancelNormal = MotionMatcher::IsTurn180Cancelled(turnClip, qNormal, checkF);
			std::printf("  Turn180WallBlock: rate(blocked=%.2fx, normal=%.2fx) cancel(blocked=%d, normal=%d)\n",
				outBlocked.playRate, outNormal.playRate, cancelBlocked ? 1 : 0, cancelNormal ? 1 : 0);
			Check(outBlocked.playRate <= 0.45f && outNormal.playRate >= 0.90f,
				"Wall-blocked post-apex Turn_180 slows cleanly (<= 0.45x) while normal push-off stays >= 0.90x");
			Check(cancelBlocked && !cancelNormal,
				"Sustained post-apex wall-block unlocks Turn_180 without cancelling unobstructed pivots");
		}
	}
	void TestSimdSearchExactParity()
	{
		MotionDatabase hDbSimd;
		MotionDatabase cDbSimd;
		std::string err;
		if (!hDbSimd.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err) ||
		    !cDbSimd.LoadFromFile("assets/gasp_combat/combat.mmdb", err)) {
			Check(false, "TestSimdSearchExactParity loads holstered & combat .mmdb");
			return;
		}
		for (const auto* db : { &hDbSimd, &cDbSimd }) {
			auto ordinary = [&](const auto& bucket) {
				return std::all_of(bucket.begin(), bucket.end(), [&](auto index) {
					return index < db->clips.size() && !db->clips[index].RequiresGroundSelector();
				});
			};
			Check(ordinary(db->holsteredStandClips) && ordinary(db->holsteredStandMovingClips) &&
			      ordinary(db->holsteredCrouchClips) && ordinary(db->holsteredCrouchMovingClips) &&
			      ordinary(db->strafeStandIdleStopClips) && ordinary(db->strafeCrouchIdleStopClips) &&
			      ordinary(db->strafeCrouchMovingClips) &&
			      std::all_of(std::begin(db->strafeStandMovingByGait), std::end(db->strafeStandMovingByGait), ordinary),
				"Only general-search candidates enter the stance and gait buckets");
		}
		MotionDatabase hDbScalar = hDbSimd;
		hDbScalar.hasSearchIndex = false;
		MotionDatabase cDbScalar = cDbSimd;
		cDbScalar.hasSearchIndex = false;

		const MatchWeights w{};
		auto makeBaseQuery = [](float desiredSpd, float actualSpd, float vx, float vy, bool crouch, bool walk, bool sprint) {
			QueryFeatures q{};
			q.isMoving = desiredSpd > 0.2f;
			q.desiredSpeedXY = desiredSpd;
			q.actualSpeedXY = actualSpd;
			q.smoothedSpeedXY = actualSpd;
			q.isCrouching = crouch;
			q.walkMode = walk;
			q.sprintHeld = sprint;
			const float len = std::hypot(vx, vy);
			q.moveLocalX = (len > 1e-3f) ? (vx / len) : 0.0f;
			q.moveLocalY = (len > 1e-3f) ? (vy / len) : 1.0f;
			const float t[5]{ -0.2f, 0.2f, 0.4f, 0.6f, 1.0f };
			for (int i = 0; i < 5; ++i) {
				q.trajPosXY[i][0] = vx * t[i];
				q.trajPosXY[i][1] = vy * t[i];
				q.trajDirXY[i][0] = 0.0f;
				q.trajDirXY[i][1] = 1.0f;
			}
			q.lFootLocal[0] = -0.12f; q.lFootLocal[1] = 0.18f; q.lFootLocal[2] = 0.09f;
			q.rFootLocal[0] =  0.12f; q.rFootLocal[1] = -0.14f; q.rFootLocal[2] = 0.14f;
			q.lFootVel[1] = actualSpd * 0.4f;
			q.rFootVel[1] = actualSpd * 1.1f;
			q.hipsVel[1] = actualSpd;
			return q;
		};

		// 1. Holstered Search parity across steady, forced, turn, cut, stop, crouch, slope.
		int hMismatches = 0;
		auto checkHolstered = [&](const QueryFeatures& q, std::int32_t curC, std::int32_t curF, bool force) {
			const auto rSimd = MotionMatcher::Search(hDbSimd, q, curC, curF, force, w);
			const auto rScal = MotionMatcher::Search(hDbScalar, q, curC, curF, force, w);
			if (rSimd.clipIndex != rScal.clipIndex ||
			    rSimd.localFrame != rScal.localFrame ||
			    rSimd.globalFrame != rScal.globalFrame ||
			    rSimd.switched != rScal.switched ||
			    std::abs(rSimd.cost - rScal.cost) > 1e-3f) {
				++hMismatches;
			}
		};

		const auto qHIdle = makeBaseQuery(0.0f, 0.0f, 0.0f, 0.0f, false, false, false);
		const auto qHWalk = makeBaseQuery(1.7f, 1.7f, 0.0f, 1.7f, false, true, false);
		const auto qHRun  = makeBaseQuery(4.25f, 4.25f, 0.0f, 4.25f, false, false, false);
		const auto qHSpr  = makeBaseQuery(6.35f, 6.35f, 0.0f, 6.35f, false, false, true);
		auto qHRev = qHRun;
		qHRev.inReversal = true; qHRev.turnAngleRad = 2.95f; qHRev.turnDirHint = 1;
		qHRev.trajPosXY[2][1] = 0.3f; qHRev.trajPosXY[3][1] = -0.3f; qHRev.trajPosXY[4][1] = -1.6f;
		qHRev.trajDirXY[1][0] = 0.7f; qHRev.trajDirXY[1][1] = 0.7f;
		auto qHCut = qHRun;
		qHCut.sustainedCut90 = true; qHCut.turnAngleRad = 1.57f;
		qHCut.trajPosXY[2][0] = 0.8f; qHCut.trajPosXY[3][0] = 1.6f; qHCut.trajPosXY[4][0] = 3.0f;
		auto qHStop = makeBaseQuery(0.0f, 3.6f, 0.0f, 0.6f, false, false, false);
		qHStop.predictedStopDistM = 0.55f;
		const auto qHCrouch = makeBaseQuery(1.6f, 1.6f, 0.0f, 1.6f, true, false, false);
		auto qHSlope = qHRun; qHSlope.slopeState = 1;
		auto qHStart = makeBaseQuery(4.25f, 0.35f, 0.0f, 3.0f, false, false, false);

		for (bool force : { false, true }) {
			checkHolstered(qHIdle, 0, 10, force);
			checkHolstered(qHWalk, -1, 0, force);
			checkHolstered(qHRun, 0, 12, force);
			checkHolstered(qHSpr, -1, 0, force);
			checkHolstered(qHRev, 0, 12, force);
			checkHolstered(qHCut, 0, 12, force);
			checkHolstered(qHStop, 0, 12, force);
			checkHolstered(qHCrouch, -1, 0, force);
			checkHolstered(qHSlope, -1, 0, force);
			checkHolstered(qHStart, 0, 5, force);
			// A dedicated clip may still be the current clip when ordinary matching resumes.
			for (std::size_t i = 0; i < hDbSimd.clips.size(); ++i) {
				if (!hDbSimd.clips[i].RequiresGroundSelector()) continue;
				const auto clip = static_cast<std::int32_t>(i);
				checkHolstered(qHSpr, clip, 0, force);
				checkHolstered(qHStop, clip, 0, force);
				checkHolstered(qHRev, clip, 0, force);
			}
		}
		Check(hMismatches == 0, "Indexed holstered search matches the full scan including selector handoffs");

		// 2. Combat SearchStrafe parity across all strafe buckets & entry modes.
		int cMismatches = 0;
		auto checkCombat = [&](const QueryFeatures& q, std::int32_t curC, std::int32_t curF, bool force) {
			const auto rSimd = MotionMatcher::SearchStrafe(cDbSimd, q, curC, curF, force, w);
			const auto rScal = MotionMatcher::SearchStrafe(cDbScalar, q, curC, curF, force, w);
			if (rSimd.clipIndex != rScal.clipIndex ||
			    rSimd.localFrame != rScal.localFrame ||
			    rSimd.globalFrame != rScal.globalFrame ||
			    rSimd.switched != rScal.switched ||
			    std::abs(rSimd.cost - rScal.cost) > 1e-3f) {
				++cMismatches;
			}
		};

		const auto qCIdle = makeBaseQuery(0.0f, 0.0f, 0.0f, 0.0f, false, false, false);
		auto qCTurn = qCIdle; qCTurn.turnInPlaceDeltaCw = 1.45f; qCTurn.camErrCw = 1.45f;
		const auto qCWalkF = makeBaseQuery(1.7f, 1.7f, 0.0f, 1.7f, false, true, false);
		const auto qCRunF  = makeBaseQuery(4.25f, 4.25f, 0.0f, 4.25f, false, false, false);
		const auto qCRunL  = makeBaseQuery(4.0f, 4.0f, -4.0f, 0.0f, false, false, false);
		const auto qCSprF  = makeBaseQuery(6.35f, 6.35f, 0.0f, 6.35f, false, false, true);
		auto qCPiv = qCRunL; qCPiv.strafeReversal = true; qCPiv.trajPosXY[3][0] = 0.8f; qCPiv.trajPosXY[4][0] = 2.0f;
		auto qCBox = qCRunF; qCBox.strafeCut90 = true; qCBox.trajPosXY[3][0] = 1.2f; qCBox.trajPosXY[4][0] = 2.5f;
		auto qCStop = makeBaseQuery(0.0f, 3.2f, -1.0f, 0.0f, false, false, false);
		qCStop.predictedStopDistM = 0.45f;
		const auto qCCrouchMove = makeBaseQuery(1.6f, 1.6f, -1.1f, 1.1f, true, false, false);
		const auto qCCrouchIdle = makeBaseQuery(0.0f, 0.0f, 0.0f, 0.0f, true, false, false);

		for (bool force : { false, true }) {
			checkCombat(qCIdle, 0, 10, force);
			checkCombat(qCTurn, 0, 10, force);
			checkCombat(qCWalkF, -1, 0, force);
			checkCombat(qCRunF, 0, 12, force);
			checkCombat(qCRunL, 0, 12, force);
			checkCombat(qCSprF, -1, 0, force);
			checkCombat(qCPiv, 0, 12, force);
			checkCombat(qCBox, 0, 12, force);
			checkCombat(qCStop, 0, 12, force);
			checkCombat(qCCrouchMove, -1, 0, force);
			checkCombat(qCCrouchIdle, -1, 0, force);
		}
		Check(cMismatches == 0, "SIMD AoSoA MotionMatcher::SearchStrafe matches scalar scan bit-for-bit across 22 queries");
	}

	void TestOzzCacheRoundTripAndInvalidation()
	{
		MotionDatabase db;
		std::string err;
		if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err)) {
			Check(false, "TestOzzCacheRoundTripAndInvalidation loads holstered.mmdb");
			return;
		}
		std::vector<std::string> rels;
		for (std::size_t i = 0; i < std::min<std::size_t>(4u, db.clips.size()); ++i) {
			rels.push_back(db.clips[i].glbRelPath);
		}

		const auto cacheRoot = std::filesystem::temp_directory_path() / "osf_locomotion_test_cache_dir";
		const auto cachePath = cacheRoot / "nested" / "osf_locomotion_test_clips.ozzcache";
		std::error_code ec;
		std::filesystem::remove_all(cacheRoot, ec);

		// 1. Cold build populates cache file on disk.
		ClipLibrary coldLib;
		bool coldHit = true;
		Check(LoadClipLibrary(db.rootDir, rels, coldLib, err, cachePath, &coldHit) && !coldHit,
			"Cold LoadClipLibrary with ozzcache succeeds with cache miss");
		Check(std::filesystem::exists(cachePath, ec) && std::filesystem::file_size(cachePath, ec) > 1024u,
			"Cold LoadClipLibrary writes non-empty .ozzcache file");

		// 2. Warm load reads directly from cache and produces bit-exact sampled poses & restPose.
		ClipLibrary warmLib;
		bool warmHit = false;
		Check(LoadClipLibrary(db.rootDir, rels, warmLib, err, cachePath, &warmHit) && warmHit,
			"Warm LoadClipLibrary ACTUALLY hits .ozzcache on second load");
		Check(warmLib.NumJoints() == coldLib.NumJoints() &&
		      warmLib.animations.size() == coldLib.animations.size() &&
		      warmLib.restPose.size() == coldLib.restPose.size(),
			"Warm .ozzcache matches skeleton, animation count, and restPose size");

		bool exactSampleMatch = true;
		const int nJ = coldLib.NumJoints();
		const auto nSoa = static_cast<std::size_t>(coldLib.skeleton->num_soa_joints());
		ozz::animation::SamplingJob::Context ctxA(nJ), ctxB(nJ);
		std::vector<ozz::math::SoaTransform> soaA(nSoa), soaB(nSoa);
		std::vector<InertialPoseJoint> poseA, poseB;
		for (std::size_t ci = 0; ci < rels.size(); ++ci) {
			ozz::animation::SamplingJob jA;
			jA.animation = coldLib.animations[ci].get();
			jA.context = &ctxA;
			jA.ratio = 0.37f;
			jA.output = ozz::make_span(soaA);

			ozz::animation::SamplingJob jB;
			jB.animation = warmLib.animations[ci].get();
			jB.context = &ctxB;
			jB.ratio = 0.37f;
			jB.output = ozz::make_span(soaB);

			if (!jA.Run() || !jB.Run()) {
				exactSampleMatch = false;
				break;
			}
			UnpackSoaToAoS(soaA, nJ, poseA);
			UnpackSoaToAoS(soaB, nJ, poseB);
			for (int j = 0; j < nJ; ++j) {
				for (int k = 0; k < 3; ++k) {
					if (std::abs(poseA[j].pos[k] - poseB[j].pos[k]) > 1e-6f) exactSampleMatch = false;
				}
				for (int k = 0; k < 4; ++k) {
					if (std::abs(poseA[j].rot[k] - poseB[j].rot[k]) > 1e-6f) exactSampleMatch = false;
				}
			}
		}
		Check(exactSampleMatch, "Warm .ozzcache sampled poses match cold GLB poses bit-for-bit");

		// 3. Corrupted / truncated cache file is safely rejected and rebuilt without crashing.
		{
			std::ofstream corrupt(cachePath, std::ios::binary | std::ios::in | std::ios::out);
			if (corrupt) {
				corrupt.seekp(64);
				const char junk[4]{ 'B', 'A', 'D', '!' };
				corrupt.write(junk, 4);
			}
		}
		ClipLibrary healedLib;
		Check(LoadClipLibrary(db.rootDir, rels, healedLib, err, cachePath) &&
		      healedLib.animations.size() == rels.size(),
			"Corrupted .ozzcache is rejected via hash check and automatically rebuilt");

		// 4. Clip-list change invalidates cache cleanly.
		std::vector<std::string> rels2(rels.begin(), rels.begin() + 2);
		ClipLibrary resizedLib;
		Check(LoadClipLibrary(db.rootDir, rels2, resizedLib, err, cachePath) &&
		      resizedLib.animations.size() == 2u,
			"Changed clip list invalidates stale .ozzcache and rebuilds cleanly");

		std::filesystem::remove_all(cacheRoot, ec);
	}
	void TestClipKindClassification()
	{
		// 1. Verify synthetic roles cover every ClipKind and semantic helper.
		{
			auto roleFor = [](auto&& mutator) {
				ClipRole r{};
				mutator(r);
				return r;
			};
			Check(roleFor([](ClipRole& r) { r.isLoop = true; r.gait = ClipGait::kRunLoop; }).Kind() == ClipKind::kLoop,
				"ClipKind: run loop");
			Check(roleFor([](ClipRole& r) { r.isLoop = true; r.gait = ClipGait::kIdle; }).Kind() == ClipKind::kIdle,
				"ClipKind: idle loop");
			Check(roleFor([](ClipRole& r) { r.isIdleBreak = true; r.gait = ClipGait::kIdle; }).Kind() == ClipKind::kIdleBreak,
				"ClipKind: idle break beats kIdle");
			Check(roleFor([](ClipRole& r) { r.isStart = true; r.isTurn180 = true; }).Kind() == ClipKind::kStart,
				"ClipKind: reface start 180 is kStart");
			Check(!roleFor([](ClipRole& r) { r.isStart = true; r.isTurn180 = true; }).IsTurn180(),
				"ClipRole::IsTurn180 is false for Reface_Start_180");
			Check(roleFor([](ClipRole& r) { r.isStop = true; }).Kind() == ClipKind::kStop,
				"ClipKind: stop");
			Check(roleFor([](ClipRole& r) { r.isMicroStep = true; }).Kind() == ClipKind::kMicroStep,
				"ClipKind: micro-step");
			Check(roleFor([](ClipRole& r) { r.isTurn = true; r.isTurn180 = true; }).Kind() == ClipKind::kTurn,
				"ClipKind: turn 180");
			Check(roleFor([](ClipRole& r) { r.isTurn = true; r.isTurn180 = true; }).IsTurn180(),
				"ClipRole::IsTurn180 is true for moving Turn_180");
			Check(roleFor([](ClipRole& r) { r.isTurn = true; }).IsTurn90(),
				"ClipRole::IsTurn90 is true for moving Turn_090");
			Check(roleFor([](ClipRole& r) { r.isStandTurn = true; }).Kind() == ClipKind::kStandTurn,
				"ClipKind: stand turn");
			Check(roleFor([](ClipRole& r) { r.isPivot = true; }).Kind() == ClipKind::kPivot,
				"ClipKind: pivot");
			Check(roleFor([](ClipRole& r) { r.isBoxCut = true; }).Kind() == ClipKind::kBoxCut,
				"ClipKind: box cut");
			Check(roleFor([](ClipRole& r) { r.isTransition = true; }).Kind() == ClipKind::kGaitTransition,
				"ClipKind: gait transition");
			Check(roleFor([](ClipRole& r) { r.isTransition = true; r.isStanceTransition = true; }).Kind() == ClipKind::kStanceTransition,
				"ClipKind: stance transition takes precedence over isTransition");
			Check(roleFor([](ClipRole& r) { r.isJump = true; }).Kind() == ClipKind::kJump,
				"ClipKind: jump");
			Check(roleFor([](ClipRole& r) { r.isJump = true; }).IsExcludedFromGroundedSearch(),
				"ClipRole::IsExcludedFromGroundedSearch excludes jump");
			Check(roleFor([](ClipRole& r) { r.isStanceTransition = true; }).IsExcludedFromGroundedSearch(),
				"ClipRole::IsExcludedFromGroundedSearch excludes stance transition");
			Check(roleFor([](ClipRole& r) { r.isIdleBreak = true; }).IsExcludedFromGroundedSearch(),
				"ClipRole::IsExcludedFromGroundedSearch excludes idle break");
			Check(roleFor([](ClipRole& r) { r.sprintTrack = 0; }).IsExcludedFromGroundedSearch(),
				"ClipRole::IsExcludedFromGroundedSearch excludes ground-selector clips");
			Check(!roleFor([](ClipRole& r) { r.isLoop = true; r.gait = ClipGait::kSprint; }).IsExcludedFromGroundedSearch(),
				"ClipRole::IsExcludedFromGroundedSearch allows grounded sprint loop");
		}

		// 2. Verify bank-wide ClipKind exclusivity and invariants across both shipped banks.
		const char* bankPaths[2]{
			"assets/gasp_holstered/holstered.mmdb",
			"assets/gasp_combat/combat.mmdb",
		};
		for (const char* path : bankPaths) {
			MotionDatabase db;
			std::string err;
			Check(db.LoadFromFile(path, err), "ClipKind bank audit loaded .mmdb");
			bool exclusiveOk = true;
			bool loopKindOk = true;
			bool turnPartitionOk = true;
			bool loopGaitOk = true;
			for (const auto& c : db.clips) {
				const int primaryCount =
					(c.isJump ? 1 : 0) +
					(c.isStanceTransition ? 1 : 0) +
					(c.isIdleBreak ? 1 : 0) +
					((c.isTransition && !c.isStanceTransition) ? 1 : 0) +
					(c.isStandTurn ? 1 : 0) +
					(c.isPivot ? 1 : 0) +
					(c.isBoxCut ? 1 : 0) +
					(c.isTurn ? 1 : 0) +
					(c.isMicroStep ? 1 : 0) +
					(c.isStop ? 1 : 0) +
					(c.isStart ? 1 : 0);
				if (primaryCount > 1) {
					exclusiveOk = false;
				}
				const ClipKind kind = c.Kind();
				if (c.isStanceTransition && kind != ClipKind::kStanceTransition) {
					exclusiveOk = false;
				}
				if (c.isLoop && kind != ClipKind::kLoop && kind != ClipKind::kIdle &&
				    kind != ClipKind::kJump) {
					loopKindOk = false;
				}
				if (kind == ClipKind::kTurn) {
					if (c.IsTurn180() == c.IsTurn90()) turnPartitionOk = false;
				} else {
					if (c.IsTurn180() || c.IsTurn90()) turnPartitionOk = false;
				}
				const std::uint8_t expectedGait =
					(!c.isLoop) ? 0u :
					(c.gait == ClipGait::kWalk ? 1u :
					(c.gait == ClipGait::kRunLoop ? 2u :
					(c.gait == ClipGait::kSprint ? 3u : 0u)));
				if (c.LoopGaitId() != expectedGait) {
					loopGaitOk = false;
				}
			}
			Check(exclusiveOk, "Bank clips have mutually exclusive primary ClipKind");
			Check(loopKindOk, "All isLoop clips classify as kLoop, kIdle, or kJump");
			Check(turnPartitionOk, "IsTurn180/IsTurn90 cleanly partition ClipKind::kTurn");
			Check(loopGaitOk, "LoopGaitId matches looping Walk/Run/Sprint gait IDs");
		}
	}
}

int main(int argc, char** argv)
{
	if (argc >= 2 && std::string_view(argv[1]) == "--menu-stops") {
		int shard = 0, shards = 1;
		const auto integer = [](std::string_view text, int& value) {
			const auto end = text.data() + text.size();
			const auto result = std::from_chars(text.data(), end, value);
			return result.ec == std::errc{} && result.ptr == end;
		};
		if (argc != 2 && (argc != 4 || !integer(argv[2], shard) || !integer(argv[3], shards) ||
		    shard < 0 || shard >= shards || shards > 64)) {
			std::fprintf(stderr, "Expected an optional zero-based shard index and count (1-64).\n");
			return 2;
		}
		TestFullBodyStopFluidity(PoseRun::kMenuStops, nullptr, shard, shards);
		return g_failures ? 1 : 0;
	}
	if (argc == 2 && std::string_view(argv[1]) == "--body-stops") {
		TestFullBodyStopFluidity(PoseRun::kBodyStops);
		return g_failures ? 1 : 0;
	}
	if (argc > 1 && (std::string_view(argv[1]) == "--settings-trace" || std::string_view(argv[1]) == "--sprint-trace")) {
		if (argc != 3) return 2;
		std::ofstream trace(argv[2], std::ios::noreplace);
		if (!trace) {
			std::fprintf(stderr, "Use a new output file for the trace.\n");
			return 2;
		}
		TestFullBodyStopFluidity(std::string_view(argv[1]) == "--sprint-trace" ? PoseRun::kSprintTrace : PoseRun::kSettingsTrace, &trace);
		trace.close();
		return g_failures ? 1 : trace ? 0 : 2;
	}
	if (argc >= 3 && std::string_view(argv[1]) == "--replay") {
		using OSF::Locomotion::Animation::Audience;
		bool verbose = false, walk = false;
		std::filesystem::path posePath, packPath, addonPath, bonesPath;
		auto audience = Audience::Universal;
		float walkStride = 100.0f;
		for (int i = 3; i < argc; ++i) {
			if (std::string_view(argv[i]) == "--pack") {
				if (++i == argc || !*argv[i]) return 1;
				packPath = argv[i];
				continue;
			}
			const std::string_view option = argv[i];
			if (option == "--addon" || option == "--female-packs" || option == "--male-packs") {
				if (!addonPath.empty() || ++i == argc || !*argv[i]) return 1;
				addonPath = argv[i];
				if (option == "--female-packs") audience = Audience::Female;
				if (option == "--male-packs") audience = Audience::Male;
				continue;
			}
			if (option == "--walk-stride") {
				if (++i == argc) return 1;
				walkStride = std::stof(argv[i]);
				continue;
			}
			if (option == "--bones") {
				if (++i == argc || !*argv[i]) return 1;
				bonesPath = argv[i];
				continue;
			}
			if (std::string_view(argv[i]) == "--pose-csv") {
				if (++i == argc) return 1;
				posePath = argv[i];
				continue;
			}
			verbose |= std::string_view(argv[i]) == "--verbose";
			walk |= std::string_view(argv[i]) == "--walk";
		}
		if (audience != Audience::Universal && packPath.empty()) {
			std::fprintf(stderr, "Pack directory replay requires --pack for the base banks.\n");
			return 1;
		}
		return ReplayCaptureCsv(argv[2], verbose, walk, posePath, packPath, addonPath, bonesPath, audience, walkStride);
	}
	TestClipTableBounds();
	TestClipKindClassification();
	TestQuatMatrixRoundTrip();
	TestInertializerContinuityAndDecay();
	TestDatabaseClipLoadAndMatching();
	TestPhaseBOptimizationEquivalence();
	TestBackAndForthSpamRegressions();
	TestDirectionalStops();
	TestStopFeelAndPhaseContinuity();
	TestHolsteredMicroSteps();
	TestDistanceMatchedStops();
	TestFullBodyStopFluidity();
	TestWalkStartAndArcFlashRegressions();
	TestSimdSearchExactParity();
	TestOzzCacheRoundTripAndInvalidation();
	if (g_failures == 0) {
		std::printf("osf-locomotion-matching-test: PASS\n");
	}
	return g_failures;
}
