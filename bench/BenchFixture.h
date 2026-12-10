#pragma once

// Shared real-asset fixture for OSF Locomotion offline performance benchmarks.
// Loads genuine assets/gasp_holstered and assets/gasp_combat databases, GLB clips,
// additive lean/aimoffset tables, and binds every joint chain identically to LocomotionDriver.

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
#include "Config/LocomotionConfig.h"
#include "Matching/IdleBreakScheduler.h"
#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Matching/StopDistanceMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Matching/TurnPhaseMatcher.h"
#include "Math/LocomotionMath.h"
#include "Telemetry/RigMath.h"

#include "ozz/animation/runtime/sampling_job.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace OSF::Locomotion::Bench
{
	struct BenchFixture
	{
		// Real motion databases & clip libraries
		Matching::MotionDatabase             holsteredDb;
		Animation::ClipLibrary               holsteredClips;
		Matching::MotionDatabase             combatDb;
		Animation::ClipLibrary               combatClips;
		Animation::AdditiveLeanLibrary       leanLib;
		Animation::AdditiveAimOffsetLibrary  aimOffsetLib;
		Animation::AirborneController        holsteredAirborne;
		Animation::AirborneController        combatAirborne;
		Matching::IdleBreakScheduler         idleBreak;
		Config::FeelProfile                  feelProfile = Config::FeelProfile::MakePreset(Config::FeelPreset::kResponsive);

		// Exact joint chains matching LocomotionDriver::LoadDatabaseFrom
		int                                  numJoints = 0;
		std::size_t                          numSoaJoints = 0;
		std::uint16_t                        comOzzIndex = UINT16_MAX;
		std::unordered_map<std::string, int> ozzJointByLower;
		std::vector<std::string>             ozzNames;
		std::vector<std::uint8_t>            ozzJointBlendTier;
		std::vector<ozz::math::SimdFloat4>   ozzBlendTierFactor;
		std::vector<std::uint16_t>           drivenOzzIndices;
		std::vector<std::uint16_t>           lowerAndWaistOzzIndices;
		std::vector<std::uint16_t>           upperOnlyOzzIndices;

		Animation::LegChainIndices           leftLegChain{};
		Animation::LegChainIndices           rightLegChain{};
		Animation::SpineChainIndices         spineChain{};
		Animation::WaistBridgeIndices        waistBridge{};
		Animation::UpperBodyChainIndices     upperBodyChain{};
		Animation::GroundedBodyChainIndices  groundedBodyChain{};
		Animation::AerialBodyChainIndices    aerialChain{};
		Animation::ArmClearanceChainIndices  armClearanceChain{};
		Animation::CorridorTuckChainIndices  corridorTuckChain{};

		// Representative clip indices discovered from the real databases
		std::int32_t idxIdle = 0;
		std::int32_t idxWalkLoop = 0;
		std::int32_t idxRunLoop = 0;
		std::int32_t idxSprintLoop = 0;
		std::int32_t idxRunStart = 0;
		std::int32_t idxRunStop = 0;
		std::int32_t idxRunTurn180 = 0;
		std::int32_t idxCrouchLoop = 0;
		std::int32_t idxJumpFall = 0;
		std::int32_t idxJumpLand = 0;

		std::int32_t idxCombatIdle = 0;
		std::int32_t idxCombatRunF = 0;
		std::int32_t idxCombatRunL = 0;
		std::int32_t idxCombatStop = 0;
		std::int32_t idxCombatPivot = 0;
		std::int32_t idxCombatStandTurn = 0;

		// Pre-sampled realistic AoS poses on the real Starfield human rig
		std::vector<Matching::InertialPoseJoint> poseIdle;
		std::vector<Matching::InertialPoseJoint> poseRunA;
		std::vector<Matching::InertialPoseJoint> poseRunB;
		std::vector<Matching::InertialPoseJoint> poseCrouch;
		std::vector<Matching::InertialPoseJoint> poseVanillaLive;

		// Simulated Starfield 16-float/bone rig->local buffer + parent array for RigMath/stamping benches
		std::vector<float>         rigLocalBuf;
		std::vector<std::uint16_t> rigParents;
		std::vector<std::uint16_t> rigOrder;
		std::uint32_t             rigRootCount = 1;
		std::uint16_t             rigLFootIdx = 0;
		std::uint16_t             rigRFootIdx = 0;

		// Realistic QueryFeatures presets for MotionMatcher benchmarks
		Matching::QueryFeatures qIdle{};
		Matching::QueryFeatures qWalk{};
		Matching::QueryFeatures qRun{};
		Matching::QueryFeatures qSprint{};
		Matching::QueryFeatures qStartFromIdle{};
		Matching::QueryFeatures qTurn180{};
		Matching::QueryFeatures qCut90{};
		Matching::QueryFeatures qStopEntry{};
		Matching::QueryFeatures qCrouchWalk{};
		Matching::QueryFeatures qSlopeUp{};

		Matching::QueryFeatures qCombatIdle{};
		Matching::QueryFeatures qCombatStandTurn{};
		Matching::QueryFeatures qCombatStrafeF{};
		Matching::QueryFeatures qCombatStrafeL{};
		Matching::QueryFeatures qCombatStrafeRev{};
		Matching::QueryFeatures qCombatBoxCut{};
		Matching::QueryFeatures qCombatStop{};
		Matching::QueryFeatures qCombatCrouch{};

		// Initial asset load durations (ms) recorded during fixture setup
		double holsteredMmdbLoadMs = 0.0;
		double holsteredClipsLoadMs = 0.0;
		double combatMmdbLoadMs = 0.0;
		double combatClipsLoadMs = 0.0;

		bool loaded = false;

		[[nodiscard]] bool Load(bool a_loadCombatClips = true)
		{
			auto nowMs = []() noexcept -> double {
				using Clock = std::chrono::steady_clock;
				return std::chrono::duration<double, std::milli>(Clock::now().time_since_epoch()).count();
			};

			std::string err;
			const std::filesystem::path hMmdbPath = "assets/gasp_holstered/holstered.mmdb";
			const std::filesystem::path cMmdbPath = "assets/gasp_combat/combat.mmdb";

			double t0 = nowMs();
			if (!holsteredDb.LoadFromFile(hMmdbPath, err)) {
				std::fprintf(stderr, "ERROR: failed to load %s: %s\n", hMmdbPath.string().c_str(), err.c_str());
				return false;
			}
			holsteredMmdbLoadMs = nowMs() - t0;

			std::vector<std::string> hRels;
			hRels.reserve(holsteredDb.clips.size());
			for (const auto& c : holsteredDb.clips) hRels.push_back(c.glbRelPath);

			t0 = nowMs();
			if (!Animation::LoadClipLibrary(holsteredDb.rootDir, hRels, holsteredClips, err)) {
				std::fprintf(stderr, "ERROR: failed to load holstered ClipLibrary: %s\n", err.c_str());
				return false;
			}
			holsteredClipsLoadMs = nowMs() - t0;

			t0 = nowMs();
			if (!combatDb.LoadFromFile(cMmdbPath, err)) {
				std::fprintf(stderr, "ERROR: failed to load %s: %s\n", cMmdbPath.string().c_str(), err.c_str());
				return false;
			}
			combatMmdbLoadMs = nowMs() - t0;

			if (a_loadCombatClips) {
				std::vector<std::string> cRels;
				cRels.reserve(combatDb.clips.size());
				for (const auto& c : combatDb.clips) cRels.push_back(c.glbRelPath);
				t0 = nowMs();
				if (!Animation::LoadClipLibrary(combatDb.rootDir, cRels, combatClips, err)) {
					std::fprintf(stderr, "ERROR: failed to load combat ClipLibrary: %s\n", err.c_str());
					return false;
				}
				combatClipsLoadMs = nowMs() - t0;
			}

			BindSkeletonAndChains();

			const auto leansPath = hMmdbPath.parent_path() / "holstered_leans.mmlp";
			if (leanLib.LoadFromFile(leansPath, err)) {
				(void)leanLib.BindSkeleton(ozzNames);
			}
			const auto aoPath = hMmdbPath.parent_path() / "holstered_aimoffset.mmao";
			if (aimOffsetLib.LoadFromFile(aoPath, err)) {
				(void)aimOffsetLib.BindSkeleton(ozzNames);
			}

			holsteredAirborne.Configure(holsteredDb);
			combatAirborne.Configure(combatDb);
			idleBreak.Configure(holsteredDb, 0x5A17E3C1u);

			DiscoverClipIndices();
			SampleInitialPoses();
			BuildSimulatedRigBuffer();
			BuildQueryPresets();

			loaded = true;
			return true;
		}

		bool SampleClip(
			const Animation::ClipLibrary&           a_lib,
			std::int32_t                            a_clipIdx,
			float                                   a_ratio,
			std::vector<Matching::InertialPoseJoint>& a_out) const
		{
			if (!a_lib.Valid() || a_clipIdx < 0 || static_cast<std::size_t>(a_clipIdx) >= a_lib.animations.size()) {
				return false;
			}
			ozz::animation::SamplingJob::Context ctx(a_lib.NumJoints());
			std::vector<ozz::math::SoaTransform> soa(static_cast<std::size_t>(a_lib.skeleton->num_soa_joints()));
			ozz::animation::SamplingJob job;
			job.animation = a_lib.animations[static_cast<std::size_t>(a_clipIdx)].get();
			job.context = &ctx;
			job.ratio = std::clamp(a_ratio, 0.0f, 1.0f);
			job.output = ozz::make_span(soa);
			if (!job.Run()) return false;
			Animation::UnpackSoaToAoS(soa, a_lib.NumJoints(), a_out);
			return true;
		}

	private:
		void BindSkeletonAndChains()
		{
			static constexpr std::string_view kDrivenBones[] = {
				"com",
				"c_hips", "c_waist", "c_spine", "c_spine1", "c_spine2", "c_chest",
				"c_neck", "c_neck_twist", "c_neck1", "c_head",
				"l_thigh", "l_thigh_twist", "l_thigh_twist1", "l_calf", "l_foot", "l_toe",
				"r_thigh", "r_thigh_twist", "r_thigh_twist1", "r_calf", "r_foot", "r_toe",
				"l_clavicle", "l_biceps", "l_biceps_twist", "l_biceps_twist1",
				"l_forearm", "l_wrist_twist", "l_wrist_twist1", "l_wrist_twist2", "l_wrist",
				"r_clavicle", "r_biceps", "r_biceps_twist", "r_biceps_twist1",
				"r_forearm", "r_wrist_twist", "r_wrist_twist1", "r_wrist_twist2", "r_wrist",
				"l_thumb", "l_thumb1", "l_thumb2",
				"l_index", "l_index1", "l_index2",
				"l_middle", "l_middle1", "l_middle2",
				"l_ring", "l_ring1", "l_ring2",
				"l_pinky", "l_pinky1", "l_pinky2",
				"r_thumb", "r_thumb1", "r_thumb2",
				"r_index", "r_index1", "r_index2",
				"r_middle", "r_middle1", "r_middle2",
				"r_ring", "r_ring1", "r_ring2",
				"r_pinky", "r_pinky1", "r_pinky2",
			};
			auto isDriven = [](std::string_view a_lower) noexcept {
				for (const auto n : kDrivenBones) {
					if (a_lower == n) return true;
				}
				return false;
			};

			numJoints = holsteredClips.NumJoints();
			numSoaJoints = static_cast<std::size_t>(holsteredClips.skeleton->num_soa_joints());
			ozzJointBlendTier.assign(static_cast<std::size_t>(numJoints), 0u);
			ozzJointByLower.clear();
			ozzNames.clear();
			ozzNames.reserve(static_cast<std::size_t>(numJoints));
			drivenOzzIndices.clear();
			lowerAndWaistOzzIndices.clear();
			upperOnlyOzzIndices.clear();

			const auto names = holsteredClips.skeleton->joint_names();
			for (int i = 0; i < numJoints; ++i) {
				ozzNames.emplace_back(names[i]);
				const std::string lower = Math::ToLower(names[i]);
				ozzJointByLower[lower] = i;
				if (lower == "com") {
					comOzzIndex = static_cast<std::uint16_t>(i);
				}
				if (lower == "root" || Animation::IsLowerBodyBoneName(lower)) {
					ozzJointBlendTier[static_cast<std::size_t>(i)] = 0u;
				} else if (lower == "c_waist" || lower == "c_spine" || lower == "c_spine1" || lower == "c_spine2") {
					ozzJointBlendTier[static_cast<std::size_t>(i)] = 1u;
				} else {
					ozzJointBlendTier[static_cast<std::size_t>(i)] = 2u;
				}
				if (isDriven(lower)) {
					const auto idxU = static_cast<std::uint16_t>(i);
					drivenOzzIndices.push_back(idxU);
					const auto region = Animation::ClassifyDrivenBoneRegion(lower);
					if (region == Animation::BoneRegion::kLowerBody || region == Animation::BoneRegion::kWaistBridge) {
						lowerAndWaistOzzIndices.push_back(idxU);
					} else {
						upperOnlyOzzIndices.push_back(idxU);
					}
				}
			}
			Animation::BuildBlendTierFactors(ozzJointBlendTier, numSoaJoints, ozzBlendTierFactor);

			auto findJ = [&](const char* a_name) -> int {
				const auto it = ozzJointByLower.find(a_name);
				return it != ozzJointByLower.end() ? it->second : -1;
			};

			leftLegChain = {
				.com = findJ("com"),
				.hips = findJ("c_hips"),
				.thigh = findJ("l_thigh"),
				.calf = findJ("l_calf"),
				.foot = findJ("l_foot"),
				.toe = findJ("l_toe"),
			};
			rightLegChain = {
				.com = findJ("com"),
				.hips = findJ("c_hips"),
				.thigh = findJ("r_thigh"),
				.calf = findJ("r_calf"),
				.foot = findJ("r_foot"),
				.toe = findJ("r_toe"),
			};
			spineChain = {
				.com = findJ("com"),
				.hips = findJ("c_hips"),
				.spine = { findJ("c_spine"), findJ("c_spine1"), findJ("c_spine2"), findJ("c_chest") },
			};
			waistBridge = {
				.com = findJ("com"),
				.hips = findJ("c_hips"),
				.waist = findJ("c_waist"),
				.spine0 = findJ("c_spine"),
				.spine1 = findJ("c_spine1"),
				.spine2 = findJ("c_spine2"),
				.chest = findJ("c_chest"),
			};
			upperBodyChain = {
				.com = findJ("com"),
				.hips = findJ("c_hips"),
				.spine = spineChain.spine,
				.head = { findJ("c_neck"), findJ("c_neck1"), findJ("c_head") },
			};
			aerialChain = {
				.com = upperBodyChain.com,
				.hips = upperBodyChain.hips,
				.spine = upperBodyChain.spine,
				.head = upperBodyChain.head,
				.lThigh = leftLegChain.thigh,
				.rThigh = rightLegChain.thigh,
			};
			armClearanceChain = {
				.com = findJ("com"),
				.spine = spineChain.spine,
				.lClavicle = findJ("l_clavicle"),
				.lBiceps = findJ("l_biceps"),
				.lForearm = findJ("l_forearm"),
				.rClavicle = findJ("r_clavicle"),
				.rBiceps = findJ("r_biceps"),
				.rForearm = findJ("r_forearm"),
			};
			if (armClearanceChain.Valid()) {
				float bindW[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
				const auto comI = static_cast<std::size_t>(armClearanceChain.com);
				if (comI < holsteredClips.restPose.size()) {
					for (int k = 0; k < 4; ++k) bindW[k] = holsteredClips.restPose[comI].rot[k];
				}
				for (int idx : armClearanceChain.spine) {
					if (idx >= 0 && static_cast<std::size_t>(idx) < holsteredClips.restPose.size()) {
						float nextW[4]{};
						Matching::detail::QuatMul(bindW, holsteredClips.restPose[static_cast<std::size_t>(idx)].rot, nextW);
						for (int k = 0; k < 4; ++k) bindW[k] = nextW[k];
					}
				}
				for (int k = 0; k < 4; ++k) armClearanceChain.chestBindW[k] = bindW[k];
			}
			groundedBodyChain = {
				.com = upperBodyChain.com,
				.spine = upperBodyChain.spine,
				.head = upperBodyChain.head,
				.lClavicle = armClearanceChain.lClavicle,
				.rClavicle = armClearanceChain.rClavicle,
			};
			for (int k = 0; k < 4; ++k) groundedBodyChain.chestBindW[k] = armClearanceChain.chestBindW[k];

			corridorTuckChain = {
				.com = upperBodyChain.com,
				.spine = spineChain.spine,
				.head = upperBodyChain.head,
				.lClavicle = armClearanceChain.lClavicle,
				.lBiceps = armClearanceChain.lBiceps,
				.lForearm = armClearanceChain.lForearm,
				.lWrist = findJ("l_wrist"),
				.rClavicle = armClearanceChain.rClavicle,
				.rBiceps = armClearanceChain.rBiceps,
				.rForearm = armClearanceChain.rForearm,
				.rWrist = findJ("r_wrist"),
			};
			for (int k = 0; k < 4; ++k) corridorTuckChain.chestBindW[k] = armClearanceChain.chestBindW[k];
		}

		void DiscoverClipIndices()
		{
			auto findIn = [](const Matching::MotionDatabase& a_db, auto&& a_pred) -> std::int32_t {
				for (std::size_t i = 0; i < a_db.clips.size(); ++i) {
					if (a_pred(a_db.clips[i])) return static_cast<std::int32_t>(i);
				}
				return 0;
			};

			idxIdle = findIn(holsteredDb, [](const Matching::ClipEntry& c) {
				return c.gait == Matching::ClipGait::kIdle && c.isLoop && !c.isCrouch && !c.isIdleBreak;
			});
			idxWalkLoop = findIn(holsteredDb, [](const Matching::ClipEntry& c) {
				return c.gait == Matching::ClipGait::kWalk && c.isLoop && !c.isArcLoop && c.slopeDir == 0;
			});
			idxRunLoop = findIn(holsteredDb, [](const Matching::ClipEntry& c) {
				return c.gait == Matching::ClipGait::kRunLoop && c.isLoop && !c.isArcLoop && c.slopeDir == 0;
			});
			idxSprintLoop = findIn(holsteredDb, [](const Matching::ClipEntry& c) {
				return c.gait == Matching::ClipGait::kSprint && c.isLoop && !c.isArcLoop && c.slopeDir == 0;
			});
			idxRunStart = findIn(holsteredDb, [](const Matching::ClipEntry& c) {
				return c.gait == Matching::ClipGait::kRunStart && c.isStart && c.turnDir == 0;
			});
			idxRunStop = findIn(holsteredDb, [](const Matching::ClipEntry& c) {
				return c.gait == Matching::ClipGait::kRunStop && c.isStop && !c.isMicroStep;
			});
			idxRunTurn180 = findIn(holsteredDb, [](const Matching::ClipEntry& c) {
				return c.gait == Matching::ClipGait::kRunTurn && c.isTurn180;
			});
			idxCrouchLoop = findIn(holsteredDb, [](const Matching::ClipEntry& c) {
				return c.isCrouch && c.isLoop && c.gait == Matching::ClipGait::kCrouch;
			});
			idxJumpFall = findIn(holsteredDb, [](const Matching::ClipEntry& c) {
				return c.isJump && c.jumpKind == Matching::JumpClipKind::kFallLoop;
			});
			idxJumpLand = findIn(holsteredDb, [](const Matching::ClipEntry& c) {
				return c.isJump && c.jumpKind == Matching::JumpClipKind::kLandHeavy;
			});

			idxCombatIdle = findIn(combatDb, [](const Matching::ClipEntry& c) {
				return c.gait == Matching::ClipGait::kIdle && c.isLoop && !c.isCrouch;
			});
			idxCombatRunF = findIn(combatDb, [](const Matching::ClipEntry& c) {
				return c.gait == Matching::ClipGait::kRunLoop && c.isLoop && c.name.find("_F") != std::string::npos;
			});
			idxCombatRunL = findIn(combatDb, [](const Matching::ClipEntry& c) {
				return c.gait == Matching::ClipGait::kRunLoop && c.isLoop && c.name.find("_L") != std::string::npos;
			});
			idxCombatStop = findIn(combatDb, [](const Matching::ClipEntry& c) {
				return c.isStop && !c.isCrouch && !c.isMicroStep;
			});
			idxCombatPivot = findIn(combatDb, [](const Matching::ClipEntry& c) {
				return c.isPivot && !c.isCrouch;
			});
			idxCombatStandTurn = findIn(combatDb, [](const Matching::ClipEntry& c) {
				return c.isStandTurn && !c.isCrouch;
			});
		}

		void SampleInitialPoses()
		{
			(void)SampleClip(holsteredClips, idxIdle, 0.25f, poseIdle);
			(void)SampleClip(holsteredClips, idxRunLoop, 0.20f, poseRunA);
			(void)SampleClip(holsteredClips, idxRunLoop, 0.65f, poseRunB);
			(void)SampleClip(holsteredClips, idxCrouchLoop, 0.30f, poseCrouch);
			(void)SampleClip(holsteredClips, idxWalkLoop, 0.40f, poseVanillaLive);
		}

		void BuildSimulatedRigBuffer()
		{
			const auto parents = holsteredClips.skeleton->joint_parents();
			const std::size_t n = static_cast<std::size_t>(numJoints);
			rigLocalBuf.assign(n * 16u, 0.0f);
			rigParents.resize(n);
			rigOrder.clear();
			rigOrder.reserve(n);
			rigRootCount = 0;

			for (std::size_t i = 0; i < n; ++i) {
				if (parents[i] < 0) {
					rigParents[i] = UINT16_MAX;
					rigOrder.push_back(static_cast<std::uint16_t>(i));
					++rigRootCount;
				} else {
					rigParents[i] = static_cast<std::uint16_t>(parents[i]);
				}

				float* slot = rigLocalBuf.data() + i * 16u;
				const auto& j = poseRunA[i];
				RigMath::QuatToMatrix3x3(j.rot, slot);
				slot[12] = j.pos[0];
				slot[13] = j.pos[1];
				slot[14] = j.pos[2];
				slot[15] = 1.0f;
			}
			for (std::size_t i = 0; i < n; ++i) {
				if (parents[i] >= 0) {
					rigOrder.push_back(static_cast<std::uint16_t>(i));
				}
			}
			if (rigRootCount == 0) rigRootCount = 1;
			rigLFootIdx = static_cast<std::uint16_t>(std::max(0, leftLegChain.foot));
			rigRFootIdx = static_cast<std::uint16_t>(std::max(0, rightLegChain.foot));
		}

		void BuildQueryPresets()
		{
			auto copyPoseFeats = [](const Matching::MotionDatabase& a_db, std::int32_t a_clipIdx, float a_frac, Matching::QueryFeatures& a_q) {
				const auto& c = a_db.clips[static_cast<std::size_t>(a_clipIdx)];
				const std::uint32_t f = std::min<std::uint32_t>(
					static_cast<std::uint32_t>(static_cast<float>(c.frameCount) * a_frac),
					c.frameCount > 0 ? c.frameCount - 1u : 0u);
				const auto& mf = a_db.frames[c.startFrameIndex + f];
				std::memcpy(a_q.lFootLocal, mf.lFootLocal, sizeof(a_q.lFootLocal));
				std::memcpy(a_q.rFootLocal, mf.rFootLocal, sizeof(a_q.rFootLocal));
				std::memcpy(a_q.lFootVel, mf.lFootVel, sizeof(a_q.lFootVel));
				std::memcpy(a_q.rFootVel, mf.rFootVel, sizeof(a_q.rFootVel));
				std::memcpy(a_q.hipsVel, mf.hipsVel, sizeof(a_q.hipsVel));
			};

			auto runPred = [&](
				float a_speed, float a_moveX, float a_moveY,
				bool a_sprint, bool a_walk, bool a_crouch, bool a_rev,
				float a_camYaw, std::int32_t a_poseClip, Matching::QueryFeatures& a_out) {
				Matching::TrajectoryPredictor pred;
				const float dt = 1.0f / 60.0f;
				float x = 0.0f, y = 0.0f;
				for (int step = 0; step < 20; ++step) {
					y += a_speed * dt;
					pred.UpdateHistory(
						static_cast<double>(step) * dt, x, y, 0.0f, a_camYaw,
						a_moveX, a_moveY, a_sprint, a_walk, a_out,
						feelProfile.trajectory, a_rev, a_crouch, a_rev ? 1.0f : 0.0f,
						true, 0.0f, a_speed, 1.0f, -1.0f, 0.0f, dt);
				}
				pred.PredictFuture(a_out);
				copyPoseFeats(holsteredDb, a_poseClip, 0.35f, a_out);
			};

			runPred(0.0f, 0.0f, 0.0f, false, false, false, false, 0.0f, idxIdle, qIdle);
			runPred(1.70f, 0.0f, 1.0f, false, true, false, false, 0.0f, idxWalkLoop, qWalk);
			runPred(4.25f, 0.0f, 1.0f, false, false, false, false, 0.0f, idxRunLoop, qRun);
			runPred(6.35f, 0.0f, 1.0f, true, false, false, false, 0.0f, idxSprintLoop, qSprint);
			runPred(0.05f, 0.0f, 1.0f, false, false, false, false, 0.0f, idxIdle, qStartFromIdle);
			runPred(4.25f, 0.0f, -1.0f, false, false, false, true, 0.0f, idxRunLoop, qTurn180);
			qTurn180.inReversal = true;
			qTurn180.turnAngleRad = 3.05f;
			qTurn180.turnDirHint = 1;

			runPred(4.25f, 1.0f, 0.0f, false, false, false, false, 0.0f, idxRunLoop, qCut90);
			qCut90.sustainedCut90 = true;
			qCut90.turnAngleRad = 1.57f;

			runPred(3.80f, 0.0f, 0.0f, false, false, false, false, 0.0f, idxRunLoop, qStopEntry);
			qStopEntry.desiredSpeedXY = 0.0f;
			qStopEntry.isMoving = false;
			qStopEntry.predictedStopDistM = 0.65f;
			qStopEntry.predictedStopTimeSec = 0.34f;

			runPred(2.00f, 0.0f, 1.0f, false, false, true, false, 0.0f, idxCrouchLoop, qCrouchWalk);

			qSlopeUp = qRun;
			qSlopeUp.slopeState = 1;

			// Combat 8-way strafe query presets
			auto runStrafe = [&](
				float a_vx, float a_vy, float a_moveX, float a_moveY,
				bool a_crouch, float a_camYaw, std::int32_t a_poseClip, Matching::QueryFeatures& a_out) {
				Matching::TrajectoryPredictor pred;
				const float dt = 1.0f / 60.0f;
				float x = 0.0f, y = 0.0f;
				for (int step = 0; step < 20; ++step) {
					x += a_vx * dt;
					y += a_vy * dt;
					pred.UpdateHistoryStrafe(
						static_cast<double>(step) * dt, x, y, 0.0f, a_camYaw,
						a_moveX, a_moveY, false, false, a_out,
						feelProfile.trajectory, a_crouch, true, 3.75f, 0.0f,
						true, a_vx, a_vy, dt);
				}
				pred.PredictFutureStrafe(a_out);
				copyPoseFeats(combatDb, a_poseClip, 0.35f, a_out);
			};

			runStrafe(0.0f, 0.0f, 0.0f, 0.0f, false, 0.0f, idxCombatIdle, qCombatIdle);
			runStrafe(0.0f, 0.0f, 0.0f, 0.0f, false, 1.45f, idxCombatIdle, qCombatStandTurn);
			qCombatStandTurn.camErrCw = 1.45f;
			qCombatStandTurn.turnInPlaceDeltaCw = 1.45f;

			runStrafe(0.0f, 3.75f, 0.0f, 1.0f, false, 0.0f, idxCombatRunF, qCombatStrafeF);
			runStrafe(-3.50f, 0.0f, -1.0f, 0.0f, false, 0.0f, idxCombatRunL, qCombatStrafeL);
			runStrafe(-3.50f, 0.0f, 1.0f, 0.0f, false, 0.0f, idxCombatRunL, qCombatStrafeRev);
			qCombatStrafeRev.strafeReversal = true;

			runStrafe(0.0f, 3.75f, 1.0f, 0.0f, false, 0.0f, idxCombatRunF, qCombatBoxCut);
			qCombatBoxCut.strafeCut90 = true;

			runStrafe(0.0f, 3.50f, 0.0f, 0.0f, false, 0.0f, idxCombatRunF, qCombatStop);
			qCombatStop.desiredSpeedXY = 0.0f;
			qCombatStop.isMoving = false;
			qCombatStop.predictedStopDistM = 0.55f;
			qCombatStop.predictedStopTimeSec = 0.30f;

			runStrafe(-1.80f, 0.0f, -1.0f, 0.0f, true, 0.0f, idxCombatRunL, qCombatCrouch);
		}
	};
}
