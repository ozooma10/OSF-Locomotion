#include "Suites.h"

#include "API/CharacterBusCore.h"
#include "Animation/AerialBodyDynamics.h"
#include "Animation/AirborneController.h"
#include "Animation/BlendStack.h"
#include "Animation/BodyDynamics.h"
#include "Animation/ClipLoader.h"
#include "Animation/ContextualGaze.h"
#include "Animation/CorridorShoulderTuck.h"
#include "Animation/FootLockIK.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/PoseWarping.h"
#include "Audio/FootstepController.h"
#include "Matching/Inertializer.h"
#include "Math/LocomotionMath.h"
#include "Telemetry/RigMath.h"

#include "ozz/animation/runtime/blending_job.h"
#include "ozz/animation/runtime/sampling_job.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Bench
{
	using namespace OSF::Locomotion::Animation;
	using namespace OSF::Locomotion::API;
	using namespace OSF::Locomotion::Audio;
	using namespace OSF::Locomotion::Matching;
	using namespace OSF::Locomotion::RigMath;

	// =========================================================================
	// Suite 5: Clip Sampling, BlendStack, Inertializer & Lower-Body Mask
	// =========================================================================
	void RunSuiteSamplingAndBlend(BenchRunner& a_runner, const BenchFixture& a_fx)
	{
		if (!a_runner.ShouldRunSuite("sampling_blend")) return;
		a_runner.BeginSuite("sampling_blend", "ozz SamplingJob/BlendingJob, SoA/AoS Unpack, BlendStack, Inertializer & WaistBridge");

		const auto& lib = a_fx.holsteredClips;
		const int numJoints = a_fx.numJoints;
		const std::size_t numSoa = a_fx.numSoaJoints;
		const float dt = 1.0f / 60.0f;

		std::array<ozz::animation::SamplingJob::Context, BlendStack::kMaxSlots> ctxs;
		std::array<std::vector<ozz::math::SoaTransform>, BlendStack::kMaxSlots> slotSoa;
		std::array<std::vector<ozz::math::SimdFloat4>, BlendStack::kMaxSlots> slotJw;
		for (std::size_t i = 0; i < BlendStack::kMaxSlots; ++i) {
			ctxs[i].Resize(numJoints);
			slotSoa[i].resize(numSoa);
			slotJw[i].assign(numSoa, ozz::math::simd_float4::one());
		}
		std::vector<ozz::math::SoaTransform> blendedSoa(numSoa);
		std::vector<InertialPoseJoint> outPose(static_cast<std::size_t>(numJoints));

		const std::int32_t sampleClips[BlendStack::kMaxSlots]{
			a_fx.idxRunLoop, a_fx.idxWalkLoop, a_fx.idxSprintLoop, a_fx.idxRunStart, a_fx.idxRunStop
		};

		// 1. ozz::SamplingJob sequential (hot keyframe cache) vs random seek
		float ratio = 0.0f;
		a_runner.Measure("sampling_blend", "ozz::SamplingJob(1_slot_sequential)", [&]() {
			ratio += 0.015f;
			if (ratio >= 1.0f) ratio -= 1.0f;
			ozz::animation::SamplingJob job;
			job.animation = lib.animations[static_cast<std::size_t>(sampleClips[0])].get();
			job.context = &ctxs[0];
			job.ratio = ratio;
			job.output = ozz::make_span(slotSoa[0]);
			const bool ok = job.Run();
			DoNotOptimize(ok);
			DoNotOptimize(slotSoa[0][0].translation.x);
		}, static_cast<double>(numJoints), "joint", "hot keyframe cursor");

		std::uint32_t rng = 0x12345678u;
		a_runner.Measure("sampling_blend", "ozz::SamplingJob(1_slot_random_seek)", [&]() {
			rng = rng * 1664525u + 1013904223u;
			const float r = static_cast<float>(rng & 0xFFFFu) / 65536.0f;
			ozz::animation::SamplingJob job;
			job.animation = lib.animations[static_cast<std::size_t>(sampleClips[0])].get();
			job.context = &ctxs[0];
			job.ratio = r;
			job.output = ozz::make_span(slotSoa[0]);
			const bool ok = job.Run();
			DoNotOptimize(ok);
		}, static_cast<double>(numJoints), "joint", "cold seek / clip switch");

		auto benchMultiSample = [&](const char* a_name, std::size_t a_slotCount) {
			float t = 0.0f;
			a_runner.Measure("sampling_blend", a_name, [&]() {
				t += 0.015f;
				if (t >= 1.0f) t -= 1.0f;
				for (std::size_t s = 0; s < a_slotCount; ++s) {
					ozz::animation::SamplingJob job;
					job.animation = lib.animations[static_cast<std::size_t>(sampleClips[s])].get();
					job.context = &ctxs[s];
					job.ratio = std::fmod(t + 0.17f * static_cast<float>(s), 1.0f);
					job.output = ozz::make_span(slotSoa[s]);
					(void)job.Run();
				}
				DoNotOptimize(slotSoa[a_slotCount - 1][0].rotation.w);
			}, static_cast<double>(a_slotCount), "slot", "concurrent BlendStack sample");
		};
		benchMultiSample("ozz::SamplingJob(2_slots)", 2);
		benchMultiSample("ozz::SamplingJob(4_slots)", 4);
		benchMultiSample("ozz::SamplingJob(5_slots_max)", BlendStack::kMaxSlots);

		// Populate all 5 slotSoa buffers for blending/unpack benchmarks
		for (std::size_t s = 0; s < BlendStack::kMaxSlots; ++s) {
			ozz::animation::SamplingJob job;
			job.animation = lib.animations[static_cast<std::size_t>(sampleClips[s])].get();
			job.context = &ctxs[s];
			job.ratio = 0.2f + 0.15f * static_cast<float>(s);
			job.output = ozz::make_span(slotSoa[s]);
			(void)job.Run();
		}

		// 2. ApplyOrientationWarpToSoa (1 slot vs 4 slots)
		auto soaWork = slotSoa;
		a_runner.Measure("sampling_blend", "ApplyOrientationWarpToSoa(1_slot)", [&]() {
			soaWork[0] = slotSoa[0];
			ApplyOrientationWarpToSoa(soaWork[0], numJoints, a_fx.spineChain, 0.35f);
			DoNotOptimize(soaWork[0][0].rotation.w);
		}, 1.0, "slot", "COM + 4 spine joints in SoA");

		a_runner.Measure("sampling_blend", "ApplyOrientationWarpToSoa(4_slots)", [&]() {
			for (std::size_t s = 0; s < 4; ++s) {
				soaWork[s] = slotSoa[s];
				ApplyOrientationWarpToSoa(soaWork[s], numJoints, a_fx.spineChain, 0.35f);
			}
			DoNotOptimize(soaWork[3][0].rotation.w);
		}, 4.0, "slot", "4 active slots warped");

		// 3. ozz::BlendingJob uniform weights (2, 4, 5 slots) + split upper/lower joint_weights!
		auto benchBlend = [&](const char* a_name, std::size_t a_slots, bool a_splitWeights) {
			ozz::animation::BlendingJob::Layer layers[BlendStack::kMaxSlots]{};
			const float wLow = 1.0f / static_cast<float>(a_slots);
			const float wUp = wLow * 0.85f;
			const float wMid = 0.5f * (wLow + wUp);
			a_runner.Measure("sampling_blend", a_name, [&]() {
				for (std::size_t s = 0; s < a_slots; ++s) {
					layers[s].transform = ozz::make_span(slotSoa[s]);
					if (a_splitWeights) {
						auto& jw = slotJw[s];
						for (std::size_t soaI = 0; soaI < numSoa; ++soaI) {
							float lanes[4]{ wLow, wLow, wLow, wLow };
							for (std::size_t lane = 0; lane < 4; ++lane) {
								const int j = static_cast<int>(soaI * 4 + lane);
								if (j < numJoints) {
									const std::uint8_t tier = a_fx.ozzJointBlendTier[static_cast<std::size_t>(j)];
									lanes[lane] = (tier == 2u) ? wUp : ((tier == 1u) ? wMid : wLow);
								}
							}
							jw[soaI] = ozz::math::simd_float4::Load(lanes[0], lanes[1], lanes[2], lanes[3]);
						}
						layers[s].weight = 1.0f;
						layers[s].joint_weights = ozz::make_span(jw);
					} else {
						layers[s].weight = wLow;
						layers[s].joint_weights = {};
					}
				}
				ozz::animation::BlendingJob job;
				job.threshold = 0.01f;
				job.layers = ozz::span<const ozz::animation::BlendingJob::Layer>(layers, a_slots);
				job.rest_pose = lib.skeleton->joint_rest_poses();
				job.output = ozz::make_span(blendedSoa);
				const bool ok = job.Run();
				DoNotOptimize(ok);
				DoNotOptimize(blendedSoa[0].rotation.w);
			}, static_cast<double>(a_slots), "slot", a_splitWeights ? "includes per-bone weight pack" : "uniform SIMD SoA blend");
		};
		benchBlend("ozz::BlendingJob(2_slots_uniform)", 2, false);
		benchBlend("ozz::BlendingJob(4_slots_uniform)", 4, false);
		benchBlend("ozz::BlendingJob(5_slots_uniform)", BlendStack::kMaxSlots, false);
		benchBlend("ozz::BlendingJob(4_slots_split_profile)", 4, true);

		// 4. SoA <-> AoS unpacking
		a_runner.Measure("sampling_blend", "UnpackSoaToAoS(full_skeleton)", [&]() {
			UnpackSoaToAoS(blendedSoa, numJoints, outPose);
			DoNotOptimize(outPose[0].rot[3]);
		}, static_cast<double>(numJoints), "joint", "all " + std::to_string(numJoints) + " ozz joints");

		// 5. BlendStack book-keeping & legacy AoS BlendPoses
		BlendStack bs;
		bs.PushClip(a_fx.idxRunLoop, 0.0f, true, 0.8f, 1.0f, 0.25f, 0.0f, BlendCurve::kQuintic, 0.0f, 1.38f);
		bs.PushClip(a_fx.idxWalkLoop, 0.1f, true, 1.0f, 1.0f, 0.25f, 0.1f, BlendCurve::kQuintic, 0.016f, 1.38f);
		bs.PushClip(a_fx.idxSprintLoop, 0.2f, true, 0.6f, 1.0f, 0.25f, -0.1f, BlendCurve::kQuintic, 0.016f, 1.38f);

		a_runner.Measure("sampling_blend", "BlendStack::AdvanceSlots(3_active)", [&]() {
			bs.AdvanceSlots(dt);
			if (bs.ActiveCount() < 3u) {
				bs.PushClip(a_fx.idxWalkLoop, 0.0f, true, 1.0f, 1.0f, 0.25f, 0.0f, BlendCurve::kQuintic, 0.016f, 1.38f);
				bs.PushClip(a_fx.idxSprintLoop, 0.0f, true, 0.6f, 1.0f, 0.25f, 0.0f, BlendCurve::kQuintic, 0.016f, 1.38f);
			}
			DoNotOptimize(bs.ActiveCount());
		}, 3.0, "slot");

		const std::vector<InertialPoseJoint>* aosPtrs[2]{ &a_fx.poseRunA, &a_fx.poseRunB };
		const float aosW[2]{ 0.6f, 0.4f };
		a_runner.Measure("sampling_blend", "BlendStack::BlendPoses_AoS(2_poses)", [&]() {
			BlendStack::BlendPoses(aosPtrs, aosW, 2, outPose);
			DoNotOptimize(outPose[0].rot[3]);
		}, static_cast<double>(numJoints), "joint", "AoS SLERP reference");

		// 6. Inertializer (Dead Blending)
		Inertializer iner;
		iner.Resize(static_cast<std::size_t>(numJoints));
		iner.SeedDisplayed(a_fx.poseRunA);
		iner.RecordFinalDisplayedPose(a_fx.poseRunB, dt);

		a_runner.Measure("sampling_blend", "Inertializer::TriggerTransition", [&]() {
			iner.TriggerTransition(a_fx.poseRunA, 0.18f);
			DoNotOptimize(iner.IsActive());
		}, static_cast<double>(numJoints), "joint");

		a_runner.Measure("sampling_blend", "Inertializer::Update(active_blending)", [&]() {
			iner.TriggerTransition(a_fx.poseRunA, 0.20f);
			iner.Update(a_fx.poseRunB, dt, outPose, /*a_recordHistory=*/false);
			DoNotOptimize(outPose[0].rot[3]);
		}, static_cast<double>(numJoints), "joint", "extrapolate + SLERP all joints");

		Inertializer inerIdle;
		inerIdle.Resize(static_cast<std::size_t>(numJoints));
		a_runner.Measure("sampling_blend", "Inertializer::Update(inactive_passthrough)", [&]() {
			inerIdle.Update(a_fx.poseRunB, dt, outPose, /*a_recordHistory=*/false);
			DoNotOptimize(outPose[0].rot[3]);
		}, static_cast<double>(numJoints), "joint");

		a_runner.Measure("sampling_blend", "Inertializer::RecordHistory(all_joints)", [&]() {
			iner.RecordFinalDisplayedPose(a_fx.poseRunA, dt);
			DoNotOptimize(iner.IsActive());
		}, static_cast<double>(numJoints), "joint", "full skeleton log-map");

		a_runner.Measure("sampling_blend", "Inertializer::RecordHistory(driven_66)", [&]() {
			iner.RecordFinalDisplayedPose(
				a_fx.poseRunA, dt,
				a_fx.drivenOzzIndices.data(), a_fx.drivenOzzIndices.size());
			DoNotOptimize(iner.IsActive());
		}, static_cast<double>(a_fx.drivenOzzIndices.size()), "bone", "holstered every-frame cost");

		a_runner.Measure("sampling_blend", "Inertializer::RecordHistory(lower_waist)", [&]() {
			iner.RecordFinalDisplayedPose(
				a_fx.poseRunA, dt,
				a_fx.lowerAndWaistOzzIndices.data(), a_fx.lowerAndWaistOzzIndices.size());
			DoNotOptimize(iner.IsActive());
		}, static_cast<double>(a_fx.lowerAndWaistOzzIndices.size()), "bone", "combat lower-body cost");

		// 7. LowerBodyMask waist bridge + UpperBodyReleaseBlender
		auto wbPose = a_fx.poseRunA;
		a_runner.Measure("sampling_blend", "LowerBodyMask::ApplyUpperBodyPreservation", [&]() {
			wbPose = a_fx.poseRunA;
			ApplyUpperBodyPreservation(wbPose, a_fx.poseVanillaLive, a_fx.waistBridge, 0.30f);
			DoNotOptimize(wbPose[static_cast<std::size_t>(a_fx.waistBridge.chest)].rot[3]);
		}, 4.0, "spine", "4-bone aim preservation");

		UpperBodyReleaseBlender ubRel;
		a_runner.Measure("sampling_blend", "UpperBodyReleaseBlender::UpdateAndBlend", [&]() {
			ubRel.Start(a_fx.poseRunA, 0.12f);
			wbPose = a_fx.poseRunB;
			const bool active = ubRel.UpdateAndBlend(
				a_fx.poseVanillaLive, a_fx.upperOnlyOzzIndices, a_fx.waistBridge, dt, wbPose);
			DoNotOptimize(active);
		}, static_cast<double>(a_fx.upperOnlyOzzIndices.size()), "bone", "weapon draw fade-out");
	}

	// =========================================================================
	// Suite 6: Pose Warping (OffsetRootBone, OrientationWarper, Lean/AimOffset, ArmClearance)
	// =========================================================================
	void RunSuitePoseWarping(BenchRunner& a_runner, const BenchFixture& a_fx)
	{
		if (!a_runner.ShouldRunSuite("pose_warping")) return;
		a_runner.BeginSuite("pose_warping", "OffsetRootBone, OrientationWarper, AdditiveLean (.mmlp), AimOffset (.mmao) & ArmClearance");

		const float dt = 1.0f / 60.0f;
		auto pose = a_fx.poseRunA;

		// 1. OffsetRootBoneController
		OffsetRootBoneController orb;
		orb.SyncCapsuleHeading(0.0f);
		orb.SyncCapsulePosition(0.0f, 0.0f);
		float capYaw = 0.0f;
		float capY = 0.0f;
		a_runner.Measure("pose_warping", "OffsetRootBone::Update+Trans+Apply", [&]() {
			capYaw = Math::Wrap2Pi(capYaw + 1.4f * dt);
			capY += 4.2f * dt;
			const float yawCw = orb.Update(capYaw, -1.1f, 1.0f, OffsetRootMode::kAccumulate, true, dt, a_fx.feelProfile.offsetRoot, false, 0.25f);
			const float posM = orb.UpdateTranslation(0.0f, capY, 3.8f, 1.0f, OffsetRootMode::kAccumulate, true, dt, a_fx.feelProfile.offsetRoot, false);
			pose[a_fx.comOzzIndex] = a_fx.poseRunA[a_fx.comOzzIndex];
			orb.ApplyToPose(pose, static_cast<int>(a_fx.comOzzIndex));
			orb.ApplyTranslationToPose(pose, static_cast<int>(a_fx.comOzzIndex), capYaw);
			DoNotOptimize(yawCw + posM + pose[a_fx.comOzzIndex].pos[1]);
		}, 1.0, "frame", "holstered rot+XY decouple");

		OffsetRootBoneController orbCombat;
		orbCombat.SyncCapsuleHeading(0.0f);
		a_runner.Measure("pose_warping", "OffsetRootBone::UpdateCombatStationary", [&]() {
			const float yawCw = orbCombat.UpdateCombatStationary(0.0f, 1.1f, -1.8f, true, 2.0f, dt, 1.31f, false, false);
			const float clamped = orbCombat.ClampCombatPelvisTwist(0.0f, 1.1f, 0.25f, 0.84f);
			DoNotOptimize(yawCw + clamped);
		}, 1.0, "frame", "combat turn-in-place");

		// 2. OrientationWarper
		float warpAng = 0.2f;
		a_runner.Measure("pose_warping", "OrientationWarper::Step+ApplyToPose", [&]() {
			warpAng = OrientationWarper::StepWarpAngle(warpAng, 1.4f, 3.9f, 0.0f, 0.0f, 0.75f, 1.0f, dt);
			pose = a_fx.poseRunA;
			OrientationWarper::ApplyWarpAngleToPose(pose, a_fx.spineChain, warpAng);
			DoNotOptimize(pose[static_cast<std::size_t>(a_fx.spineChain.spine[3])].rot[3]);
		}, 5.0, "joint", "COM + 4 spine counter-rot");

		// 3. AdditiveLeanLibrary (.mmlp)
		if (a_fx.leanLib.IsReady()) {
			a_runner.Measure("pose_warping", "AdditiveLeanLibrary::ApplyToPose(.mmlp)", [&]() {
				pose = a_fx.poseRunA;
				a_fx.leanLib.ApplyToPose(pose, static_cast<int>(a_fx.comOzzIndex), 0.65f, 0.40f, 0.85f, 0.60f);
				DoNotOptimize(pose[static_cast<std::size_t>(a_fx.upperBodyChain.head[2])].rot[3]);
			}, static_cast<double>(a_fx.leanLib.BoundBoneCount()), "bone", "2D diamond mocap lean");
		}

		// 4. AdditiveAimOffsetLibrary (.mmao)
		if (a_fx.aimOffsetLib.IsReady()) {
			a_runner.Measure("pose_warping", "AdditiveAimOffset::ApplyCascaded(.mmao)", [&]() {
				pose = a_fx.poseRunA;
				a_fx.aimOffsetLib.ApplyToPoseCascaded(
					pose, static_cast<int>(a_fx.comOzzIndex),
					32.0f, 12.0f, 48.0f, 16.0f, 0.0f, 1.0f, 1.0f);
				DoNotOptimize(pose[static_cast<std::size_t>(a_fx.upperBodyChain.head[2])].rot[3]);
			}, static_cast<double>(a_fx.aimOffsetLib.BoundBoneCount()), "bone", "bilinear 2D AimOffset");

			a_runner.Measure("pose_warping", "AdditiveAimOffset::ApplyCascaded(crouch_blend)", [&]() {
				pose = a_fx.poseCrouch;
				a_fx.aimOffsetLib.ApplyToPoseCascaded(
					pose, static_cast<int>(a_fx.comOzzIndex),
					-42.0f, -18.0f, -55.0f, -22.0f, 0.5f, 1.0f, 1.0f);
				DoNotOptimize(pose[static_cast<std::size_t>(a_fx.upperBodyChain.head[2])].rot[3]);
			}, static_cast<double>(a_fx.aimOffsetLib.BoundBoneCount()), "bone", "stand+crouch dual bilinear");
		}

		// 5. Full AdditiveLeanAndLookController (mocap tables vs procedural fallback)
		AdditiveLeanAndLookController leanCtrl;
		float camYaw = 0.6f;
		a_runner.Measure("pose_warping", "AdditiveLeanAndLook::UpdateAndApply(Full_Mocap)", [&]() {
			pose = a_fx.poseRunA;
			camYaw = Math::Wrap2Pi(camYaw + 0.02f);
			leanCtrl.UpdateAndApply(
				pose, a_fx.upperBodyChain, 0.0f, 1.2f, 4.0f,
				camYaw, 0.18f, 0.2f, true, dt, a_fx.feelProfile.leanAndLook,
				a_fx.leanLib.IsReady() ? &a_fx.leanLib : nullptr, 1.0f,
				a_fx.aimOffsetLib.IsReady() ? &a_fx.aimOffsetLib : nullptr, false, 1.0f,
				true, 28.0f, 8.0f, 0.75f);
			DoNotOptimize(pose[static_cast<std::size_t>(a_fx.upperBodyChain.head[2])].rot[3]);
		}, 1.0, "frame", "12 springs + mmlp + mmao + gaze");

		AdditiveLeanAndLookController leanProc;
		a_runner.Measure("pose_warping", "AdditiveLeanAndLook::UpdateAndApply(Procedural)", [&]() {
			pose = a_fx.poseRunA;
			leanProc.UpdateAndApply(
				pose, a_fx.upperBodyChain, 0.0f, 1.2f, 4.0f,
				0.6f, 0.18f, 0.2f, true, dt, a_fx.feelProfile.leanAndLook,
				nullptr, 1.0f, nullptr, false, 1.0f);
			DoNotOptimize(pose[static_cast<std::size_t>(a_fx.upperBodyChain.head[2])].rot[3]);
		}, 1.0, "frame", "no .mmlp/.mmao fallback");

		// 6. ArmClearanceController
		ArmClearanceController armCtrl;
		ArmClearanceController::Config armCfg{};
		armCfg.userAbductDeg = 2.5f;
		a_runner.Measure("pose_warping", "ArmClearance::UpdateAndApply(Spacesuit)", [&]() {
			pose = a_fx.poseRunA;
			armCtrl.UpdateAndApply(pose, a_fx.armClearanceChain, /*a_wearingSpacesuit=*/true, dt, armCfg);
			DoNotOptimize(pose[static_cast<std::size_t>(a_fx.armClearanceChain.lBiceps)].rot[3]);
		}, 1.0, "frame", "chest FK + L/R clav+biceps");
	}

	// =========================================================================
	// Suite 7: Secondary Motion (BodyDynamics, AerialDynamics, CorridorTuck, ContextualGaze)
	// =========================================================================
	void RunSuiteSecondaryMotion(BenchRunner& a_runner, const BenchFixture& a_fx)
	{
		if (!a_runner.ShouldRunSuite("secondary_motion")) return;
		a_runner.BeginSuite("secondary_motion", "GroundedBodyDynamics, AerialBodyDynamics, CorridorShoulderTuck & ContextualGaze");

		const float dt = 1.0f / 60.0f;
		auto pose = a_fx.poseRunA;

		// 1. GroundedBodyDynamicsController
		GroundedBodyDynamicsController gbd;
		GroundedBodyDynamicsInput gbdIn{};
		gbdIn.dt = dt;
		gbdIn.groundedActive = true;
		gbdIn.speedXY = 6.2f;
		gbdIn.velX = 0.8f;
		gbdIn.velY = 6.1f;
		gbdIn.isSprinting = true;
		gbdIn.wearingSpacesuit = true;
		gbdIn.effectiveGravityG = 1.45f;
		gbdIn.travelSlopeRad = 0.22f;
		gbdIn.hasGroundNormal = true;
		gbdIn.groundNormalWorld[0] = 0.18f;
		gbdIn.groundNormalWorld[1] = -0.15f;
		gbdIn.groundNormalWorld[2] = 0.972f;
		gbdIn.contactL = 1.0f;
		gbdIn.hasVitalExertion = true;
		gbdIn.vitalExertion = 0.65f;

		// Warm up exertion
		for (int i = 0; i < 60; ++i) (void)gbd.Update(gbdIn, a_fx.feelProfile.bodyDynamics);

		a_runner.Measure("secondary_motion", "GroundedBodyDynamics::Update", [&]() {
			const auto out = gbd.Update(gbdIn, a_fx.feelProfile.bodyDynamics);
			DoNotOptimize(out.breathChestPitchRad + out.postureFwdPitchRad);
		}, 1.0, "frame", "sprint+highG+slope+exertion");

		const auto gbdOut = gbd.Update(gbdIn, a_fx.feelProfile.bodyDynamics);
		a_runner.Measure("secondary_motion", "GroundedBodyDynamics::ApplyToPose", [&]() {
			pose = a_fx.poseRunA;
			GroundedBodyDynamicsController::ApplyToPose(
				pose, a_fx.groundedBodyChain, gbdOut, false, a_fx.feelProfile.bodyDynamics);
			DoNotOptimize(pose[static_cast<std::size_t>(a_fx.groundedBodyChain.lClavicle)].rot[3]);
		}, 1.0, "frame", "spine+head+clavicles");

		// 2. AerialBodyDynamicsController
		AerialBodyDynamicsController abd;
		AerialDynamicsInput abdIn{};
		abdIn.mode = AerialDynamicsMode::kFreefall;
		abdIn.dt = dt;
		abdIn.headingRad = 0.0f;
		abdIn.cameraYawRad = 0.35f;
		abdIn.cameraPitchRad = -0.25f;
		abdIn.velX = 1.8f;
		abdIn.velY = 4.2f;
		abdIn.velZ = -5.5f;
		abdIn.gravityScaleG = 0.38f;
		abdIn.wearingSpacesuit = true;

		for (int i = 0; i < 20; ++i) (void)abd.Update(abdIn);

		a_runner.Measure("secondary_motion", "AerialBodyDynamics::Update+Apply", [&]() {
			pose = a_fx.poseRunA;
			const auto out = abd.Update(abdIn);
			if (out.IsNonZero()) {
				AerialBodyDynamicsController::ApplyToPose(pose, a_fx.aerialChain, out, false, false, true, false);
			}
			DoNotOptimize(pose[static_cast<std::size_t>(a_fx.aerialChain.lThigh)].rot[3]);
		}, 1.0, "frame", "freefall bank + leg trail");

		// 3. CorridorShoulderTuckController
		CorridorShoulderTuckController tuck;
		const auto rays = CorridorShoulderTuckController::BuildWhiskerRays(
			{ 0.0f, 0.0f, 0.0f }, 0.0f, false, a_fx.feelProfile.corridorTuck);
		const CorridorRaySample hitTight{ true, 0.34f, { -1.0f, 0.0f, 0.0f } };
		const CorridorRaySample hitRight{ true, 0.42f, { 1.0f, 0.0f, 0.0f } };
		for (int i = 0; i < 6; ++i) {
			tuck.IngestProbeSample(static_cast<double>(i) * 0.1, 0.0f, rays, hitTight, hitRight, true, a_fx.feelProfile.corridorTuck);
		}
		for (int i = 0; i < 20; ++i) {
			(void)tuck.Update(dt, 2.5f, false, 1.0f, a_fx.feelProfile.corridorTuck);
		}

		a_runner.Measure("secondary_motion", "CorridorTuck::BuildRays+IngestSample", [&]() {
			const auto r = CorridorShoulderTuckController::BuildWhiskerRays(
				{ 1.0f, 2.0f, 0.0f }, 0.3f, false, a_fx.feelProfile.corridorTuck);
			tuck.IngestProbeSample(10.0, 0.3f, r, hitTight, hitRight, true, a_fx.feelProfile.corridorTuck);
			DoNotOptimize(r.left.endWorld.x);
		}, 1.0, "probe", "12 Hz ray math (excl. Havok)");

		a_runner.Measure("secondary_motion", "CorridorTuck::Update+Apply(DualWall)", [&]() {
			pose = a_fx.poseRunA;
			const auto st = tuck.Update(dt, 2.5f, false, 1.0f, a_fx.feelProfile.corridorTuck);
			if (st.IsNonZero()) {
				CorridorShoulderTuckController::ApplyToPose(
					pose, a_fx.corridorTuckChain, st, true, false, a_fx.feelProfile.corridorTuck);
			}
			DoNotOptimize(pose[static_cast<std::size_t>(a_fx.corridorTuckChain.lForearm)].rot[3]);
		}, 1.0, "frame", "spine + both arms tucked");

		// 4. ContextualGazeController
		ContextualGazeController gaze;
		ContextualGazeController::Input gazeIn{};
		gazeIn.enabled = true;
		gazeIn.grounded = true;
		gazeIn.hasMoveInput = true;
		gazeIn.speedXY = 1.6f;
		gazeIn.capsuleWorld[0] = 0.0f;
		gazeIn.capsuleWorld[1] = 0.0f;
		gazeIn.capsuleWorld[2] = 0.0f;

		GazePoiSnapshot emptySnap{};
		a_runner.Measure("secondary_motion", "ContextualGaze::Update(0_POIs)", [&]() {
			const auto out = gaze.Update(gazeIn, emptySnap, dt);
			DoNotOptimize(out.blendWeight);
		}, 1.0, "frame", "empty POI fast path");

		GazePoiSnapshot fullSnap{};
		fullSnap.count = static_cast<std::uint8_t>(GazePoiSnapshot::kMaxCandidates);
		fullSnap.generation = 1u;
		fullSnap.candidates[0] = { 0x1001u, { 1.4f, 2.2f, 1.65f }, true,  false, true };
		fullSnap.candidates[1] = { 0x1002u, { -2.0f, 3.1f, 1.68f }, false, true,  true };
		fullSnap.candidates[2] = { 0x1003u, { 0.8f, 4.5f, 1.62f }, false, false, true };
		fullSnap.candidates[3] = { 0x1004u, { -0.9f, 1.9f, 1.70f }, false, false, true };

		a_runner.Measure("secondary_motion", "ContextualGaze::Update(4_POIs_active)", [&]() {
			const auto out = gaze.Update(gazeIn, fullSnap, dt);
			DoNotOptimize(out.yawDeg + out.pitchDeg);
		}, 4.0, "poi", "full 4-candidate evaluation");
	}

	// =========================================================================
	// Suite 8: Foot-Lock IK, Stride Warping, Leg FK & Pelvis/Toe Dynamics
	// =========================================================================
	void RunSuiteFootIK(BenchRunner& a_runner, const BenchFixture& a_fx)
	{
		if (!a_runner.ShouldRunSuite("foot_ik")) return;
		a_runner.BeginSuite("foot_ik", "ComputeLegFk, SolveTwoBoneLeg, CrouchLift & FootLockController (Flat/Slope/Landing/Air)");

		const float dt = 1.0f / 60.0f;
		auto pose = a_fx.poseRunA;

		a_runner.Measure("foot_ik", "FootLockIK::ComputeLegFk(L+R_pair)", [&]() {
			const auto fl = ComputeLegFk(a_fx.poseRunA, a_fx.leftLegChain);
			const auto fr = ComputeLegFk(a_fx.poseRunA, a_fx.rightLegChain);
			DoNotOptimize(fl.footPos.z + fr.footPos.z);
		}, 2.0, "leg", "5-bone FK per leg");

		const LegFkSnapshot baseFkL = ComputeLegFk(a_fx.poseRunA, a_fx.leftLegChain);
		const Vec3 targetL{ baseFkL.footPos.x, baseFkL.footPos.y - 0.08f, baseFkL.footPos.z + 0.04f };
		float tiltQ[4]{ 0.08f, 0.05f, 0.0f, 0.9955f };
		Math::QuatNormalize(tiltQ);

		a_runner.Measure("foot_ik", "FootLockIK::SolveTwoBoneLeg(Flat)", [&]() {
			pose = a_fx.poseRunA;
			const bool ok = SolveTwoBoneLeg(pose, a_fx.leftLegChain, targetL, nullptr, &baseFkL);
			DoNotOptimize(ok);
			DoNotOptimize(pose[static_cast<std::size_t>(a_fx.leftLegChain.calf)].rot[3]);
		}, 1.0, "leg", "analytical 2-bone solver");

		a_runner.Measure("foot_ik", "FootLockIK::SolveTwoBoneLeg(TiltedAnkle)", [&]() {
			pose = a_fx.poseRunA;
			float finalFoot[4]{};
			const bool ok = SolveTwoBoneLeg(pose, a_fx.leftLegChain, targetL, tiltQ, &baseFkL, nullptr, finalFoot);
			DoNotOptimize(ok);
			DoNotOptimize(finalFoot[3]);
		}, 1.0, "leg", "2-bone + slope ankle align");

		a_runner.Measure("foot_ik", "FootLockIK::ApplyToeBendActorSpace", [&]() {
			pose = a_fx.poseRunA;
			const bool ok = ApplyToeBendActorSpace(pose, a_fx.leftLegChain, baseFkL.footRot, { 0.0f, -0.25f, 0.968f }, 0.22f);
			DoNotOptimize(ok);
		}, 1.0, "toe");

		a_runner.Measure("foot_ik", "FootLockIK::ApplyCombatCrouchComHeightLift", [&]() {
			pose = a_fx.poseCrouch;
			const float lift = ApplyCombatCrouchComHeightLift(pose, a_fx.leftLegChain, a_fx.rightLegChain, 0.80f, 1.0f);
			DoNotOptimize(lift);
		}, 1.0, "frame", "COM lift + dual leg re-solve");

		// Full FootLockController::Apply regimes
		const Transform actorWorld{};
		const LegFkSnapshot preRunL = ComputeLegFk(a_fx.poseRunA, a_fx.leftLegChain);
		const LegFkSnapshot preRunR = ComputeLegFk(a_fx.poseRunA, a_fx.rightLegChain);
		const LegFkSnapshot preIdleL = ComputeLegFk(a_fx.poseIdle, a_fx.leftLegChain);
		const LegFkSnapshot preIdleR = ComputeLegFk(a_fx.poseIdle, a_fx.rightLegChain);

		FootLockController flIdle;
		FootLockController::Config cfgIdle{};
		cfgIdle.lockStrength = 0.0f;
		a_runner.Measure("foot_ik", "FootLockController::Apply(Idle_Unlocked)", [&]() {
			pose = a_fx.poseIdle;
			const auto dbg = flIdle.Apply(
				pose, a_fx.leftLegChain, a_fx.rightLegChain, actorWorld,
				1.0f, 1.0f, 0.0f, 0.0f, dt, cfgIdle, { 0.0f, 1.0f, 0.0f }, {}, &preIdleL, &preIdleR, {});
			DoNotOptimize(dbg.strideScale);
		}, 1.0, "frame", "fast path (no IK solves)");

		FootLockController flRun;
		Transform awRun{};
		a_runner.Measure("foot_ik", "FootLockController::Apply(Run_SingleLock_Flat)", [&]() {
			pose = a_fx.poseRunA;
			awRun.pos.y = std::fmod(awRun.pos.y + 0.03f, 0.15f);
			const auto dbg = flRun.Apply(
				pose, a_fx.leftLegChain, a_fx.rightLegChain, awRun,
				1.0f, 0.0f, 4.25f, 3.75f, dt, {}, { 0.0f, 1.0f, 0.0f }, {}, &preRunL, &preRunR, {});
			DoNotOptimize(dbg.lockWeightL + dbg.strideScale);
		}, 1.0, "frame", "stride warp + 1 locked leg");

		FootLockController flSlope;
		TerrainInput slopeTerrain{};
		slopeTerrain.left = { true, 0.08f, { 0.12f, -0.32f, 0.940f } };
		slopeTerrain.right = { true, -0.09f, { 0.12f, -0.32f, 0.940f } };
		PelvisDynamicsInput dynRun{};
		dynRun.enabled = true;
		dynRun.gravityScaleG = 1.0f;
		dynRun.forwardDecelMps2 = 2.0f;
		a_runner.Measure("foot_ik", "FootLockController::Apply(Slope_DualIK+Toes)", [&]() {
			pose = a_fx.poseRunA;
			const auto dbg = flSlope.Apply(
				pose, a_fx.leftLegChain, a_fx.rightLegChain, actorWorld,
				1.0f, 0.85f, 3.6f, 3.75f, dt, {}, { 0.0f, 1.0f, 0.0f }, slopeTerrain, &preRunL, &preRunR, dynRun);
			DoNotOptimize(dbg.pelvisDynZ + dbg.toeBendDegL);
		}, 1.0, "frame", "terrain Z + pelvis drop + 2x IK + toes");

		FootLockController flLand;
		FootLockController::Config cfgLand{};
		cfgLand.clampAnkleFloor = true;
		PelvisDynamicsInput dynLand{};
		dynLand.enabled = true;
		dynLand.gravityScaleG = 1.0f;
		dynLand.isLandingPose = true;
		dynLand.isHeavyLanding = true;
		dynLand.impactSpeedMps = 7.8f;
		dynLand.forwardDecelMps2 = 12.0f;
		a_runner.Measure("foot_ik", "FootLockController::Apply(HeavyLand_PelvisDyn)", [&]() {
			pose = a_fx.poseRunA;
			dynLand.justTouchedDown = !dynLand.justTouchedDown;
			const auto dbg = flLand.Apply(
				pose, a_fx.leftLegChain, a_fx.rightLegChain, actorWorld,
				1.0f, 1.0f, 1.2f, 1.0f, dt, cfgLand, { 0.0f, 1.0f, 0.0f }, slopeTerrain, &preRunL, &preRunR, dynLand);
			DoNotOptimize(dbg.pelvisDynZ);
		}, 1.0, "frame", "impact spring + floor clamp + 2x IK");

		FootLockController flAir;
		a_runner.Measure("foot_ik", "FootLockController::ApplyAirborneRelease", [&]() {
			pose = a_fx.poseRunA;
			flAir.ApplyAirborneRelease(pose, a_fx.leftLegChain, a_fx.rightLegChain, actorWorld, dt);
			DoNotOptimize(pose[a_fx.comOzzIndex].pos[2]);
		}, 1.0, "frame", "airborne pin decay");
	}

	// =========================================================================
	// Suite 9: AirborneController, FootstepController & CharacterBusCore
	// =========================================================================
	void RunSuiteAirborneAndBus(BenchRunner& a_runner, const BenchFixture& a_fx)
	{
		if (!a_runner.ShouldRunSuite("airborne_bus")) return;
		a_runner.BeginSuite("airborne_bus", "AirborneController, FootstepController & CharacterBusCore");

		const float dt = 1.0f / 60.0f;

		// 1. AirborneController
		AirborneController airGrounded = a_fx.holsteredAirborne;
		AirborneInput airIn{};
		airIn.dt = dt;
		airIn.actualSpeedXY = 4.25f;
		airIn.desiredSpeedXY = 4.25f;
		airIn.hasMoveIntent = true;
		airIn.hasIsTouchingGround = true;
		airIn.isTouchingGround = true;
		airIn.hasSyncJumpState = true;
		airIn.syncJumpState = 0;
		airIn.hasGravityScale = true;
		airIn.nativeGravityScale = 1.0f;
		double airT = 0.0;

		a_runner.Measure("airborne_bus", "AirborneController::Update(Grounded_FastPath)", [&]() {
			airT += dt;
			airIn.nowSec = airT;
			const auto res = airGrounded.Update(a_fx.holsteredDb, airIn, a_fx.idxRunLoop, 0.35f);
			DoNotOptimize(res.ownsPose);
		}, 1.0, "frame", "every-frame grounded check");

		AirborneController airFall = a_fx.holsteredAirborne;
		AirborneInput fallIn = airIn;
		fallIn.inJumpState = true;
		fallIn.isInAir = true;
		fallIn.isTouchingGround = false;
		fallIn.syncJumpState = 2;
		fallIn.hasGroundDistance = true;
		fallIn.groundDistanceM = 3.2f;
		double fallT = 0.0;
		float fallZ = 10.0f;
		for (int i = 0; i < 10; ++i) {
			fallT += dt;
			fallZ -= 0.08f;
			fallIn.nowSec = fallT;
			fallIn.capsuleZ = fallZ;
			(void)airFall.Update(a_fx.holsteredDb, fallIn, a_fx.idxJumpFall, 0.2f);
		}

		a_runner.Measure("airborne_bus", "AirborneController::Update(FallLoop_Active)", [&]() {
			fallT += dt;
			fallZ -= 0.05f;
			if (fallZ < 1.0f) fallZ = 10.0f;
			fallIn.nowSec = fallT;
			fallIn.capsuleZ = fallZ;
			const auto res = airFall.Update(a_fx.holsteredDb, fallIn, a_fx.idxJumpFall, 0.25f);
			DoNotOptimize(res.playRate);
		}, 1.0, "frame", "mid-air state machine");

		// 2. FootstepController
		FootstepController fsc;
		float phase = 0.0f;
		a_runner.Measure("airborne_bus", "FootstepController::Update", [&]() {
			phase += 0.2f;
			const float cL = std::sin(phase) > 0.0f ? 1.0f : 0.0f;
			const float cR = std::sin(phase) <= 0.0f ? 1.0f : 0.0f;
			const auto k = fsc.Update(cL, cR, 4.25f, dt, false, false, false, false);
			DoNotOptimize(static_cast<int>(k));
		}, 1.0, "frame", "contact-edge detector");

		a_runner.Measure("airborne_bus", "FootstepController::IsLocomotionFootstepTag", [&]() {
			const bool m1 = FootstepController::IsLocomotionFootstepTag("FootLeft");
			const bool m2 = FootstepController::IsLocomotionFootstepTag("WeaponFire");
			DoNotOptimize(m1 ^ m2);
		}, 2.0, "event", "graph event filter");

		// 3. CharacterBusCore
		CharacterBusCore bus;
		OSFLocomotionBlackboardV1 bb{};
		bb.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
		bb.horizontalSpeedMps = 4.25f;
		bb.locomotionActive = 1u;

		a_runner.Measure("airborne_bus", "CharacterBus::Publish+CopyBlackboard", [&]() {
			bus.PublishBlackboard(bb);
			OSFLocomotionBlackboardV1 out{};
			out.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			const bool ok = bus.CopyBlackboard(&out);
			DoNotOptimize(ok);
			DoNotOptimize(out.horizontalSpeedMps);
		}, 1.0, "frame", "lock-protected snapshot");

		a_runner.Measure("airborne_bus", "CharacterBus::ActiveLeaseMask(0_leases_fast)", [&]() {
			const auto m = bus.ActiveLeaseMask(1'000'000'000ull);
			DoNotOptimize(m);
		}, 1.0, "frame", "lock-free empty fast path");

		// Register 4 active leases & 4 pose layers
		const std::uint64_t nowNs = 1'000'000'000ull;
		for (int i = 0; i < 4; ++i) {
			(void)bus.AcquireLease("BenchPlugin", kOSFLease_YieldHeadNeck, 60000u, 0u, nowNs);
			(void)bus.RegisterPoseLayer("BenchLayer", kOSFPoseStage_PostLocomotion, i * 10,
				[](const OSFPoseLayerContextV1*, void*) {}, nullptr);
		}
		std::array<PoseLayerDispatchEntry, CharacterBusCore::kMaxPoseLayers> layerBuf{};

		a_runner.Measure("airborne_bus", "CharacterBus::ActiveLeaseMask(4_leases)", [&]() {
			const auto m = bus.ActiveLeaseMask(nowNs + 5'000'000ull);
			DoNotOptimize(m);
		}, 4.0, "lease", "expiry scan + mask");

		a_runner.Measure("airborne_bus", "CharacterBus::SnapshotStageLayers(4_layers)", [&]() {
			const auto cnt = bus.SnapshotStageLayers(kOSFPoseStage_PostLocomotion, layerBuf);
			DoNotOptimize(cnt);
		}, 4.0, "layer", "stack snapshot for dispatch");
	}
}
