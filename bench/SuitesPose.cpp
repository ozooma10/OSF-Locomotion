#include "Suites.h"

#include "API/CharacterBusCore.h"
#include "Animation/AerialBodyDynamics.h"
#include "Animation/AirborneController.h"
#include "Animation/ArmHandOver.h"
#include "Animation/BlendStack.h"
#include "Animation/BodyDynamics.h"
#include "Animation/ClipLoader.h"
#include "Animation/FootLockIK.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/PoseWarping.h"
#include "Animation/TorsoLean.h"
#include "Animation/WeaponWeight.h"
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
	void RunSuiteSamplingAndBlend(BenchRunner& runner, const BenchFixture& fx)
	{
		if (!runner.ShouldRunSuite("sampling_blend")) return;
		runner.BeginSuite("sampling_blend", "ozz SamplingJob/BlendingJob, SoA/AoS Unpack, BlendStack, Inertializer & WaistBridge");

		const auto& lib = fx.holsteredClips;
		const int numJoints = fx.numJoints;
		const std::size_t numSoa = fx.numSoaJoints;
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
			fx.idxRunLoop, fx.idxWalkLoop, fx.idxSprintLoop, fx.idxRunStart, fx.idxRunStop
		};

		// 1. ozz::SamplingJob sequential (hot keyframe cache) vs random seek
		float ratio = 0.0f;
		runner.Measure("sampling_blend", "ozz::SamplingJob(1_slot_sequential)", [&]() {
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
		runner.Measure("sampling_blend", "ozz::SamplingJob(1_slot_random_seek)", [&]() {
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

		auto benchMultiSample = [&](const char* name, std::size_t slotCount) {
			float t = 0.0f;
			runner.Measure("sampling_blend", name, [&]() {
				t += 0.015f;
				if (t >= 1.0f) t -= 1.0f;
				for (std::size_t s = 0; s < slotCount; ++s) {
					ozz::animation::SamplingJob job;
					job.animation = lib.animations[static_cast<std::size_t>(sampleClips[s])].get();
					job.context = &ctxs[s];
					job.ratio = std::fmod(t + 0.17f * static_cast<float>(s), 1.0f);
					job.output = ozz::make_span(slotSoa[s]);
					(void)job.Run();
				}
				DoNotOptimize(slotSoa[slotCount - 1][0].rotation.w);
			}, static_cast<double>(slotCount), "slot", "concurrent BlendStack sample");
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
		runner.Measure("sampling_blend", "ApplyOrientationWarpToSoa(1_slot)", [&]() {
			soaWork[0] = slotSoa[0];
			ApplyOrientationWarpToSoa(soaWork[0], numJoints, fx.spineChain, 0.35f);
			DoNotOptimize(soaWork[0][0].rotation.w);
		}, 1.0, "slot", "COM + 4 spine joints in SoA");

		runner.Measure("sampling_blend", "ApplyOrientationWarpToSoa(4_slots)", [&]() {
			for (std::size_t s = 0; s < 4; ++s) {
				soaWork[s] = slotSoa[s];
				ApplyOrientationWarpToSoa(soaWork[s], numJoints, fx.spineChain, 0.35f);
			}
			DoNotOptimize(soaWork[3][0].rotation.w);
		}, 4.0, "slot", "4 active slots warped");

		// 3. ozz::BlendingJob uniform weights (2, 4, 5 slots) + split upper/lower joint_weights!
		auto benchBlend = [&](const char* name, std::size_t slots, bool splitWeights) {
			ozz::animation::BlendingJob::Layer layers[BlendStack::kMaxSlots]{};
			const float wLow = 1.0f / static_cast<float>(slots);
			const float wUp = wLow * 0.85f;
			runner.Measure("sampling_blend", name, [&]() {
				for (std::size_t s = 0; s < slots; ++s) {
					layers[s].transform = ozz::make_span(slotSoa[s]);
					if (splitWeights) {
						auto& jw = slotJw[s];
						FillSplitJointWeights(fx.ozzBlendTierFactor, wLow, wUp, jw);
						layers[s].weight = 1.0f;
						layers[s].joint_weights = ozz::make_span(jw);
					} else {
						layers[s].weight = wLow;
						layers[s].joint_weights = {};
					}
				}
				ozz::animation::BlendingJob job;
				job.threshold = 0.01f;
				job.layers = ozz::span<const ozz::animation::BlendingJob::Layer>(layers, slots);
				job.rest_pose = lib.skeleton->joint_rest_poses();
				job.output = ozz::make_span(blendedSoa);
				const bool ok = job.Run();
				DoNotOptimize(ok);
				DoNotOptimize(blendedSoa[0].rotation.w);
			}, static_cast<double>(slots), "slot", splitWeights ? "includes per-bone weight pack" : "uniform SIMD SoA blend");
		};
		benchBlend("ozz::BlendingJob(2_slots_uniform)", 2, false);
		benchBlend("ozz::BlendingJob(4_slots_uniform)", 4, false);
		benchBlend("ozz::BlendingJob(5_slots_uniform)", BlendStack::kMaxSlots, false);
		benchBlend("ozz::BlendingJob(4_slots_split_profile)", 4, true);

		// 4. SoA <-> AoS unpacking
		runner.Measure("sampling_blend", "UnpackSoaToAoS(full_skeleton)", [&]() {
			UnpackSoaToAoS(blendedSoa, numJoints, outPose);
			DoNotOptimize(outPose[0].rot[3]);
		}, static_cast<double>(numJoints), "joint", "all " + std::to_string(numJoints) + " ozz joints");

		// 5. BlendStack book-keeping & legacy AoS BlendPoses
		BlendStack bs;
		bs.PushClip(fx.idxRunLoop, 0.0f, true, 0.8f, 1.0f, 0.25f, 0.0f, BlendCurve::kQuintic, 0.0f, 1.38f);
		bs.PushClip(fx.idxWalkLoop, 0.1f, true, 1.0f, 1.0f, 0.25f, 0.1f, BlendCurve::kQuintic, 0.016f, 1.38f);
		bs.PushClip(fx.idxSprintLoop, 0.2f, true, 0.6f, 1.0f, 0.25f, -0.1f, BlendCurve::kQuintic, 0.016f, 1.38f);

		runner.Measure("sampling_blend", "BlendStack::AdvanceSlots(3_active)", [&]() {
			bs.AdvanceSlots(dt);
			if (bs.ActiveCount() < 3u) {
				bs.PushClip(fx.idxWalkLoop, 0.0f, true, 1.0f, 1.0f, 0.25f, 0.0f, BlendCurve::kQuintic, 0.016f, 1.38f);
				bs.PushClip(fx.idxSprintLoop, 0.0f, true, 0.6f, 1.0f, 0.25f, 0.0f, BlendCurve::kQuintic, 0.016f, 1.38f);
			}
			DoNotOptimize(bs.ActiveCount());
		}, 3.0, "slot");

		const std::vector<InertialPoseJoint>* aosPtrs[2]{ &fx.poseRunA, &fx.poseRunB };
		const float aosW[2]{ 0.6f, 0.4f };
		runner.Measure("sampling_blend", "BlendStack::BlendPoses_AoS(2_poses)", [&]() {
			BlendStack::BlendPoses(aosPtrs, aosW, 2, outPose);
			DoNotOptimize(outPose[0].rot[3]);
		}, static_cast<double>(numJoints), "joint", "AoS SLERP reference");

		// 6. Inertializer (Dead Blending)
		Inertializer iner;
		iner.Resize(static_cast<std::size_t>(numJoints));
		iner.SeedDisplayed(fx.poseRunA);
		iner.RecordFinalDisplayedPose(fx.poseRunB, dt);

		runner.Measure("sampling_blend", "Inertializer::TriggerTransition", [&]() {
			iner.TriggerTransition(fx.poseRunA, 0.18f);
			DoNotOptimize(iner.IsActive());
		}, static_cast<double>(numJoints), "joint");

		runner.Measure("sampling_blend", "Inertializer::Update(active_blending)", [&]() {
			iner.TriggerTransition(fx.poseRunA, 0.20f);
			iner.Update(fx.poseRunB, dt, outPose, /*recordHistory=*/false);
			DoNotOptimize(outPose[0].rot[3]);
		}, static_cast<double>(numJoints), "joint", "extrapolate + SLERP all joints");

		Inertializer inerIdle;
		inerIdle.Resize(static_cast<std::size_t>(numJoints));
		runner.Measure("sampling_blend", "Inertializer::Update(inactive_passthrough)", [&]() {
			inerIdle.Update(fx.poseRunB, dt, outPose, /*recordHistory=*/false);
			DoNotOptimize(outPose[0].rot[3]);
		}, static_cast<double>(numJoints), "joint");

		runner.Measure("sampling_blend", "Inertializer::RecordHistory(all_joints)", [&]() {
			iner.RecordFinalDisplayedPose(fx.poseRunA, dt);
			DoNotOptimize(iner.IsActive());
		}, static_cast<double>(numJoints), "joint", "full skeleton log-map");

		runner.Measure("sampling_blend", "Inertializer::RecordHistory(driven_66)", [&]() {
			iner.RecordFinalDisplayedPose(fx.poseRunA, dt, &fx.fullHistory);
			DoNotOptimize(iner.IsActive());
		}, static_cast<double>(fx.drivenOzzIndices.size()), "bone", "holstered every-frame cost");

		runner.Measure("sampling_blend", "Inertializer::RecordHistory(lower_waist)", [&]() {
			iner.RecordFinalDisplayedPose(fx.poseRunA, dt, &fx.lowerHistory);
			DoNotOptimize(iner.IsActive());
		}, static_cast<double>(fx.lowerAndWaistOzzIndices.size()), "bone", "combat lower-body cost");

		// 7. LowerBodyMask waist bridge + ArmHandOver
		auto wbPose = fx.poseRunA;
		runner.Measure("sampling_blend", "LowerBodyMask::ApplyUpperBodyPreservation", [&]() {
			wbPose = fx.poseRunA;
			ApplyUpperBodyPreservation(wbPose, fx.poseVanillaLive, fx.waistBridge, 0.30f);
			DoNotOptimize(wbPose[static_cast<std::size_t>(fx.waistBridge.chest)].rot[3]);
		}, 4.0, "spine", "4-bone aim preservation");

		ArmHandOver arms;
		arms.BindSkeleton(static_cast<std::size_t>(numJoints));
		int frame = 0;
		runner.Measure("sampling_blend", "ArmHandOver::SetSource+Apply", [&]() {
			wbPose = fx.poseRunB;
			arms.SetSource({ ArmSource::kStarfield, 0.18f }, frame++ % 10 == 0, fx.poseRunA, iner.History(), fx.aboveHips);
			arms.Apply(wbPose, dt);
			DoNotOptimize(wbPose[static_cast<std::size_t>(fx.waistBridge.chest)].rot[3]);
		}, static_cast<double>(fx.aboveHips.Count()), "bone", "weapon draw, a new blend every 10 frames");
	}

	// =========================================================================
	// Suite 6: Pose Warping (OffsetRootBone, OrientationWarper, Lean/AimOffset, ArmClearance, WeaponWeight, TorsoLean)
	// =========================================================================
	void RunSuitePoseWarping(BenchRunner& runner, const BenchFixture& fx)
	{
		if (!runner.ShouldRunSuite("pose_warping")) return;
		runner.BeginSuite("pose_warping", "OffsetRootBone, OrientationWarper, AdditiveLean (.mmlp), AimOffset (.mmao), ArmClearance, WeaponWeight & TorsoLean");

		const float dt = 1.0f / 60.0f;
		auto pose = fx.poseRunA;

		// 1. OffsetRootBoneController
		OffsetRootBoneController orb;
		orb.SyncCapsuleHeading(0.0f);
		orb.SyncCapsulePosition(0.0f, 0.0f);
		float capYaw = 0.0f;
		float capY = 0.0f;
		runner.Measure("pose_warping", "OffsetRootBone::Update+Trans+Apply", [&]() {
			capYaw = Math::Wrap2Pi(capYaw + 1.4f * dt);
			capY += 4.2f * dt;
			const float yawCw = orb.Update(capYaw, -1.1f, 1.0f, OffsetRootMode::kAccumulate, true, dt, fx.feelProfile.offsetRoot, false, 0.25f);
			const float posM = orb.UpdateTranslation(0.0f, capY, 3.8f, 1.0f, OffsetRootMode::kAccumulate, true, dt, fx.feelProfile.offsetRoot, false);
			pose[fx.comOzzIndex] = fx.poseRunA[fx.comOzzIndex];
			orb.ApplyToPose(pose, static_cast<int>(fx.comOzzIndex));
			orb.ApplyTranslationToPose(pose, static_cast<int>(fx.comOzzIndex), capYaw);
			DoNotOptimize(yawCw + posM + pose[fx.comOzzIndex].pos[1]);
		}, 1.0, "frame", "holstered rot+XY decouple");

		OffsetRootBoneController orbCombat;
		orbCombat.SyncCapsuleHeading(0.0f);
		runner.Measure("pose_warping", "OffsetRootBone::UpdateCombatStationary", [&]() {
			const float yawCw = orbCombat.UpdateCombatStationary(0.0f, 1.1f, -1.8f, true, 2.0f, dt, 1.31f, false, false);
			const float clamped = orbCombat.ClampCombatPelvisTwist(0.0f, 1.1f, 0.25f, 0.84f);
			DoNotOptimize(yawCw + clamped);
		}, 1.0, "frame", "combat turn-in-place");

		// 2. OrientationWarper
		float warpAng = 0.2f;
		runner.Measure("pose_warping", "OrientationWarper::Step+ApplyToPose", [&]() {
			warpAng = OrientationWarper::StepWarpAngle(warpAng, 1.4f, 3.9f, 0.0f, 0.0f, 0.75f, 1.0f, dt);
			pose = fx.poseRunA;
			OrientationWarper::ApplyWarpAngleToPose(pose, fx.spineChain, warpAng);
			DoNotOptimize(pose[static_cast<std::size_t>(fx.spineChain.spine[3])].rot[3]);
		}, 5.0, "joint", "COM + 4 spine counter-rot");

		// 3. AdditiveLeanLibrary (.mmlp)
		if (fx.leanLib.IsReady()) {
			runner.Measure("pose_warping", "AdditiveLeanLibrary::ApplyToPose(.mmlp)", [&]() {
				pose = fx.poseRunA;
				fx.leanLib.ApplyToPose(pose, static_cast<int>(fx.comOzzIndex), 0.65f, 0.40f, 0.85f, 0.60f);
				DoNotOptimize(pose[static_cast<std::size_t>(fx.upperBodyChain.head[2])].rot[3]);
			}, static_cast<double>(fx.leanLib.BoundBoneCount()), "bone", "2D diamond mocap lean");
		}

		// 4. AdditiveAimOffsetLibrary (.mmao)
		if (fx.aimOffsetLib.IsReady()) {
			runner.Measure("pose_warping", "AdditiveAimOffset::ApplyCascaded(.mmao)", [&]() {
				pose = fx.poseRunA;
				fx.aimOffsetLib.ApplyToPoseCascaded(
					pose, static_cast<int>(fx.comOzzIndex),
					32.0f, 12.0f, 48.0f, 16.0f, 0.0f, 1.0f, 1.0f);
				DoNotOptimize(pose[static_cast<std::size_t>(fx.upperBodyChain.head[2])].rot[3]);
			}, static_cast<double>(fx.aimOffsetLib.BoundBoneCount()), "bone", "bilinear 2D AimOffset");

			runner.Measure("pose_warping", "AdditiveAimOffset::ApplyCascaded(crouch_blend)", [&]() {
				pose = fx.poseCrouch;
				fx.aimOffsetLib.ApplyToPoseCascaded(
					pose, static_cast<int>(fx.comOzzIndex),
					-42.0f, -18.0f, -55.0f, -22.0f, 0.5f, 1.0f, 1.0f);
				DoNotOptimize(pose[static_cast<std::size_t>(fx.upperBodyChain.head[2])].rot[3]);
			}, static_cast<double>(fx.aimOffsetLib.BoundBoneCount()), "bone", "stand+crouch dual bilinear");
		}

		// 5. Full AdditiveLeanAndLookController (mocap tables vs procedural fallback)
		AdditiveLeanAndLookController leanCtrl;
		float camYaw = 0.6f;
		runner.Measure("pose_warping", "AdditiveLeanAndLook::UpdateAndApply(Full_Mocap)", [&]() {
			pose = fx.poseRunA;
			camYaw = Math::Wrap2Pi(camYaw + 0.02f);
			leanCtrl.UpdateAndApply(
				pose, fx.upperBodyChain, 0.0f, 1.2f, 4.0f,
				camYaw, 0.18f, 0.2f, true, dt, fx.feelProfile.leanAndLook,
				fx.leanLib.IsReady() ? &fx.leanLib : nullptr, 1.0f,
				fx.aimOffsetLib.IsReady() ? &fx.aimOffsetLib : nullptr, false, 1.0f,
				true, 28.0f, 8.0f, 0.75f);
			DoNotOptimize(pose[static_cast<std::size_t>(fx.upperBodyChain.head[2])].rot[3]);
		}, 1.0, "frame", "12 springs + mmlp + mmao + lookTarget");

		AdditiveLeanAndLookController leanProc;
		runner.Measure("pose_warping", "AdditiveLeanAndLook::UpdateAndApply(Procedural)", [&]() {
			pose = fx.poseRunA;
			leanProc.UpdateAndApply(
				pose, fx.upperBodyChain, 0.0f, 1.2f, 4.0f,
				0.6f, 0.18f, 0.2f, true, dt, fx.feelProfile.leanAndLook,
				nullptr, 1.0f, nullptr, false, 1.0f);
			DoNotOptimize(pose[static_cast<std::size_t>(fx.upperBodyChain.head[2])].rot[3]);
		}, 1.0, "frame", "no .mmlp/.mmao fallback");

		// 6. ArmClearanceController
		ArmClearanceController armCtrl;
		ArmClearanceController::Config armCfg{};
		armCfg.userAbductDeg = 2.5f;
		runner.Measure("pose_warping", "ArmClearance::UpdateAndApply(Spacesuit)", [&]() {
			pose = fx.poseRunA;
			armCtrl.UpdateAndApply(pose, fx.armClearanceChain, /*wearingSpacesuit=*/true, dt, armCfg, 4.25f);
			DoNotOptimize(pose[static_cast<std::size_t>(fx.armClearanceChain.lBiceps)].rot[3]);
		}, 1.0, "frame", "chest FK + L/R clav+biceps");

		// 7. WeaponWeight
		WeaponWeight weight;
		float        speed = 4.0f;
		runner.Measure("pose_warping", "WeaponWeight::Apply(both arms)", [&]() {
			pose = fx.poseRunA;
			speed = 8.0f - speed * 0.99f;
			weight.Apply(pose, fx.armClearanceChain, { .headingRad = 0.4f, .velY = speed, .deltaTime = dt, .bothArms = true });
			DoNotOptimize(pose[static_cast<std::size_t>(fx.armClearanceChain.lBiceps)].rot[3]);
		}, 1.0, "frame", "chest FK + two arms of IK");

		// 8. TorsoLean
		TorsoLean   lean;
		const float hipsRest[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
		int         frame = 0;
		auto        starfield = fx.poseRunA;
		lean.Bind({ .body = fx.upperBodyChain, .arms = fx.armClearanceChain }, hipsRest);
		runner.Measure("pose_warping", "TorsoLean::Apply(raised gun)", [&]() {
			pose = fx.poseRunA;
			frame = (frame + 1) % 60;
			Math::QuatPitchX(frame < 30 ? 0.2f : -0.2f, starfield[static_cast<std::size_t>(fx.upperBodyChain.hips)].rot);
			lean.Apply(pose, starfield, TorsoLean::kShare, dt);
			DoNotOptimize(pose[static_cast<std::size_t>(fx.armClearanceChain.lBiceps)].rot[3]);
		}, 1.0, "frame", "spine + head + two arms of IK");
	}

	// =========================================================================
	// Suite 7: Secondary Motion (BodyDynamics, AerialDynamics)
	// =========================================================================
	void RunSuiteSecondaryMotion(BenchRunner& runner, const BenchFixture& fx)
	{
		if (!runner.ShouldRunSuite("secondary_motion")) return;
		runner.BeginSuite("secondary_motion", "GroundedBodyDynamics & AerialBodyDynamics");

		const float dt = 1.0f / 60.0f;
		auto pose = fx.poseRunA;

		// 1. GroundedBodyDynamicsController (slope posture)
		GroundedBodyDynamicsController gbd;
		GroundedBodyDynamicsInput gbdIn{};
		gbdIn.dt = dt;
		gbdIn.groundedActive = true;
		gbdIn.speedXY = 6.2f;
		gbdIn.velX = 0.8f;
		gbdIn.velY = 6.1f;
		gbdIn.isSprinting = true;
		gbdIn.travelSlopeRad = 0.22f;
		gbdIn.hasGroundNormal = true;
		gbdIn.groundNormalWorld[0] = 0.18f;
		gbdIn.groundNormalWorld[1] = -0.15f;
		gbdIn.groundNormalWorld[2] = 0.972f;

		// Warm up slope smoothing
		for (int i = 0; i < 60; ++i) (void)gbd.Update(gbdIn, fx.feelProfile.bodyDynamics);

		runner.Measure("secondary_motion", "GroundedBodyDynamics::Update", [&]() {
			const auto out = gbd.Update(gbdIn, fx.feelProfile.bodyDynamics);
			DoNotOptimize(out.postureFwdPitchRad + out.crossSlopeRollRad);
		}, 1.0, "frame", "sprint+slope+crossSlope");

		const auto gbdOut = gbd.Update(gbdIn, fx.feelProfile.bodyDynamics);
		runner.Measure("secondary_motion", "GroundedBodyDynamics::ApplyToPose", [&]() {
			pose = fx.poseRunA;
			GroundedBodyDynamicsController::ApplyToPose(
				pose, fx.groundedBodyChain, gbdOut, false, fx.feelProfile.bodyDynamics);
			DoNotOptimize(pose[static_cast<std::size_t>(fx.groundedBodyChain.spine[3])].rot[3]);
		}, 1.0, "frame", "spine+head");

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
		abdIn.wearingSpacesuit = true;

		for (int i = 0; i < 20; ++i) (void)abd.Update(abdIn);

		runner.Measure("secondary_motion", "AerialBodyDynamics::Update+Apply", [&]() {
			pose = fx.poseRunA;
			const auto out = abd.Update(abdIn);
			if (out.IsNonZero()) {
				AerialBodyDynamicsController::ApplyToPose(pose, fx.aerialChain, out, false, false, true, false);
			}
			DoNotOptimize(pose[static_cast<std::size_t>(fx.aerialChain.lThigh)].rot[3]);
		}, 1.0, "frame", "freefall bank + leg trail");
	}

	// =========================================================================
	// Suite 8: Foot-Lock IK, Stride Warping, Leg FK & Pelvis/Toe Dynamics
	// =========================================================================
	void RunSuiteFootIK(BenchRunner& runner, const BenchFixture& fx)
	{
		if (!runner.ShouldRunSuite("foot_ik")) return;
		runner.BeginSuite("foot_ik", "ComputeLegFk, SolveTwoBoneLeg, CrouchLift & FootLockController (Flat/Slope/Landing/Air)");

		const float dt = 1.0f / 60.0f;
		auto pose = fx.poseRunA;

		runner.Measure("foot_ik", "FootLockIK::ComputeLegFk(L+R_pair)", [&]() {
			const auto [fl, fr] = ComputeLegPairFk(fx.poseRunA, fx.leftLegChain, fx.rightLegChain);
			DoNotOptimize(fl.footPos.z + fr.footPos.z);
		}, 2.0, "leg", "5-bone FK per leg");

		const LegFkSnapshot baseFkL = ComputeLegFk(fx.poseRunA, fx.leftLegChain);
		const Vec3 targetL{ baseFkL.footPos.x, baseFkL.footPos.y - 0.08f, baseFkL.footPos.z + 0.04f };
		float tiltQ[4]{ 0.08f, 0.05f, 0.0f, 0.9955f };
		Math::QuatNormalize(tiltQ);

		runner.Measure("foot_ik", "FootLockIK::SolveTwoBoneLeg(Flat)", [&]() {
			pose = fx.poseRunA;
			const bool ok = SolveTwoBoneLeg(pose, fx.leftLegChain, targetL, nullptr, &baseFkL);
			DoNotOptimize(ok);
			DoNotOptimize(pose[static_cast<std::size_t>(fx.leftLegChain.calf)].rot[3]);
		}, 1.0, "leg", "analytical 2-bone solver");

		runner.Measure("foot_ik", "FootLockIK::SolveTwoBoneLeg(TiltedAnkle)", [&]() {
			pose = fx.poseRunA;
			float finalFoot[4]{};
			const bool ok = SolveTwoBoneLeg(pose, fx.leftLegChain, targetL, tiltQ, &baseFkL, nullptr, finalFoot);
			DoNotOptimize(ok);
			DoNotOptimize(finalFoot[3]);
		}, 1.0, "leg", "2-bone + slope ankle align");

		runner.Measure("foot_ik", "FootLockIK::ApplyToeBendActorSpace", [&]() {
			pose = fx.poseRunA;
			const bool ok = ApplyToeBendActorSpace(pose, fx.leftLegChain, baseFkL.footRot, { 0.0f, -0.25f, 0.968f }, 0.22f);
			DoNotOptimize(ok);
		}, 1.0, "toe");

		runner.Measure("foot_ik", "FootLockIK::ApplyCombatCrouchComHeightLift", [&]() {
			pose = fx.poseCrouch;
			const float lift = ApplyCombatCrouchComHeightLift(pose, fx.leftLegChain, fx.rightLegChain, 0.80f, 1.0f);
			DoNotOptimize(lift);
		}, 1.0, "frame", "COM lift + dual leg re-solve");

		// Full FootLockController::Apply regimes
		const Transform actorWorld{};
		const auto [preRunL, preRunR] = ComputeLegPairFk(fx.poseRunA, fx.leftLegChain, fx.rightLegChain);
		const auto [preIdleL, preIdleR] = ComputeLegPairFk(fx.poseIdle, fx.leftLegChain, fx.rightLegChain);

		FootLockController flIdle;
		FootLockController::Config cfgIdle{};
		cfgIdle.lockStrength = 0.0f;
		runner.Measure("foot_ik", "FootLockController::Apply(Idle_Unlocked)", [&]() {
			pose = fx.poseIdle;
			const auto dbg = flIdle.Apply(
				pose, fx.leftLegChain, fx.rightLegChain, actorWorld,
				FootLockController::ApplyParams{
					.contactL = 1.0f,
					.contactR = 1.0f,
					.deltaTime = dt,
					.cfg = &cfgIdle,
					.preFkL = &preIdleL,
					.preFkR = &preIdleR,
				});
			DoNotOptimize(dbg.strideScale);
		}, 1.0, "frame", "fast path (no IK solves)");

		FootLockController flRun;
		Transform awRun{};
		runner.Measure("foot_ik", "FootLockController::Apply(Run_SingleLock_Flat)", [&]() {
			pose = fx.poseRunA;
			awRun.pos.y = std::fmod(awRun.pos.y + 0.03f, 0.15f);
			const auto dbg = flRun.Apply(
				pose, fx.leftLegChain, fx.rightLegChain, awRun,
				FootLockController::ApplyParams{
					.contactL = 1.0f,
					.actualSpeedMps = 4.25f,
					.effectiveClipSpeedMps = 3.75f,
					.deltaTime = dt,
					.preFkL = &preRunL,
					.preFkR = &preRunR,
				});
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
		runner.Measure("foot_ik", "FootLockController::Apply(Slope_DualIK+Toes)", [&]() {
			pose = fx.poseRunA;
			const auto dbg = flSlope.Apply(
				pose, fx.leftLegChain, fx.rightLegChain, actorWorld,
				FootLockController::ApplyParams{
					.contactL = 1.0f,
					.contactR = 0.85f,
					.actualSpeedMps = 3.6f,
					.effectiveClipSpeedMps = 3.75f,
					.deltaTime = dt,
					.terrain = &slopeTerrain,
					.preFkL = &preRunL,
					.preFkR = &preRunR,
					.dyn = &dynRun,
				});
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
		runner.Measure("foot_ik", "FootLockController::Apply(HeavyLand_PelvisDyn)", [&]() {
			pose = fx.poseRunA;
			dynLand.justTouchedDown = !dynLand.justTouchedDown;
			const auto dbg = flLand.Apply(
				pose, fx.leftLegChain, fx.rightLegChain, actorWorld,
				FootLockController::ApplyParams{
					.contactL = 1.0f,
					.contactR = 1.0f,
					.actualSpeedMps = 1.2f,
					.effectiveClipSpeedMps = 1.0f,
					.deltaTime = dt,
					.cfg = &cfgLand,
					.terrain = &slopeTerrain,
					.preFkL = &preRunL,
					.preFkR = &preRunR,
					.dyn = &dynLand,
				});
			DoNotOptimize(dbg.pelvisDynZ);
		}, 1.0, "frame", "impact spring + floor clamp + 2x IK");

		FootLockController flAir;
		runner.Measure("foot_ik", "FootLockController::ApplyAirborneRelease", [&]() {
			pose = fx.poseRunA;
			flAir.ApplyAirborneRelease(pose, fx.leftLegChain, fx.rightLegChain, actorWorld, dt);
			DoNotOptimize(pose[fx.comOzzIndex].pos[2]);
		}, 1.0, "frame", "airborne pin decay");
	}

	// =========================================================================
	// Suite 9: AirborneController, FootstepController & CharacterBusCore
	// =========================================================================
	void RunSuiteAirborneAndBus(BenchRunner& runner, const BenchFixture& fx)
	{
		if (!runner.ShouldRunSuite("airborne_bus")) return;
		runner.BeginSuite("airborne_bus", "AirborneController, FootstepController & CharacterBusCore");

		const float dt = 1.0f / 60.0f;

		// 1. AirborneController
		AirborneController airGrounded = fx.holsteredAirborne;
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

		runner.Measure("airborne_bus", "AirborneController::Update(Grounded_FastPath)", [&]() {
			airT += dt;
			airIn.nowSec = airT;
			const auto res = airGrounded.Update(fx.holsteredDb, airIn, fx.idxRunLoop, 0.35f);
			DoNotOptimize(res.ownsPose);
		}, 1.0, "frame", "every-frame grounded check");

		AirborneController airFall = fx.holsteredAirborne;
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
			(void)airFall.Update(fx.holsteredDb, fallIn, fx.idxJumpFall, 0.2f);
		}

		runner.Measure("airborne_bus", "AirborneController::Update(FallLoop_Active)", [&]() {
			fallT += dt;
			fallZ -= 0.05f;
			if (fallZ < 1.0f) fallZ = 10.0f;
			fallIn.nowSec = fallT;
			fallIn.capsuleZ = fallZ;
			const auto res = airFall.Update(fx.holsteredDb, fallIn, fx.idxJumpFall, 0.25f);
			DoNotOptimize(res.playRate);
		}, 1.0, "frame", "mid-air state machine");

		// 2. FootstepController
		FootstepController fsc;
		// Two steps forward and two back. Keep path generation outside the timed loop.
		constexpr std::size_t kSwingFrames = 16;
		std::array<std::array<FootMotion, 2>, 4 * kSwingFrames> cycle{};
		std::array<FootMotion, 2> feet{ FootMotion{ 0.1f }, FootMotion{ -0.1f } };
		for (std::size_t i = 0; i < cycle.size(); ++i) {
			const auto step = i / kSwingFrames;
			const float t = static_cast<float>(i % kSwingFrames + 1) / kSwingFrames;
			auto& boot = feet[step % 2];
			boot.y = 0.6f * (step < 2 ? t : 1.0f - t);
			boot.soleHeight = 0.4f * t * (1.0f - t);
			cycle[i] = feet;
		}
		std::size_t frame = 0;
		runner.Measure("airborne_bus", "FootstepController::Update", [&]() {
			const auto k = fsc.Update(cycle[frame++ % cycle.size()], dt, false, false);
			DoNotOptimize(static_cast<int>(k));
		}, 1.0, "frame", "boot motion detector, precomputed ankle paths");

		runner.Measure("airborne_bus", "FootstepController::IsLocomotionFootstepTag", [&]() {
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

		runner.Measure("airborne_bus", "CharacterBus::Publish+CopyBlackboard", [&]() {
			bus.PublishBlackboard(bb);
			OSFLocomotionBlackboardV1 out{};
			out.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			const bool ok = bus.CopyBlackboard(&out);
			DoNotOptimize(ok);
			DoNotOptimize(out.horizontalSpeedMps);
		}, 1.0, "frame", "lock-protected snapshot");

		runner.Measure("airborne_bus", "CharacterBus::ActiveLeaseMask(0_leases_fast)", [&]() {
			const auto m = bus.ActiveLeaseMask(1'000'000'000ull);
			DoNotOptimize(m);
		}, 1.0, "frame", "lock-free empty fast path");

		// Register 4 active leases & 4 pose layers
		const std::uint64_t nowNs = 1'000'000'000ull;
		for (int i = 0; i < 4; ++i) {
			(void)bus.AcquireLease(kOSFLease_YieldHeadNeck, 60000u, 0u, nowNs);
			(void)bus.RegisterPoseLayer(kOSFPoseStage_PostLocomotion, i * 10,
				[](const OSFPoseLayerContextV1*, void*) {}, nullptr);
		}
		std::array<PoseLayerDispatchEntry, CharacterBusCore::kMaxPoseLayers> layerBuf{};

		runner.Measure("airborne_bus", "CharacterBus::ActiveLeaseMask(4_leases)", [&]() {
			const auto m = bus.ActiveLeaseMask(nowNs + 5'000'000ull);
			DoNotOptimize(m);
		}, 4.0, "lease", "expiry scan + mask");

		runner.Measure("airborne_bus", "CharacterBus::SnapshotStageLayers(4_layers)", [&]() {
			const auto cnt = bus.SnapshotStageLayers(kOSFPoseStage_PostLocomotion, layerBuf);
			DoNotOptimize(cnt);
		}, 4.0, "layer", "stack snapshot for dispatch");
	}
}
