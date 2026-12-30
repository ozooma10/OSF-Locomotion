#include "Suites.h"

#include "Animation/AerialBodyDynamics.h"
#include "Animation/AirborneController.h"
#include "Animation/ArmHandOver.h"
#include "Animation/BodyDynamics.h"
#include "Animation/ClipLoader.h"
#include "Animation/ClipSelection.h"
#include "Animation/FootLockIK.h"
#include "Animation/GroundContact.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/PoseWarping.h"
#include "Animation/StopFootLock.h"
#include "Audio/FootstepController.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Math/LocomotionMath.h"
#include "Movement/SmoothMover.h"
#include "Telemetry/RigMath.h"
#include "Telemetry/RuntimeProfiler.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace OSF::Locomotion::Bench
{
	using namespace OSF::Locomotion::Animation;
	using namespace OSF::Locomotion::Audio;
	using namespace OSF::Locomotion::Matching;
	using namespace OSF::Locomotion::Movement;
	using namespace OSF::Locomotion::RigMath;

	namespace
	{
		struct FeatureFlags
		{
			bool leanAndAimOffset = true;
			bool groundedBodyDyn = true;
			bool armClearance = true;
			bool footLockIK = true;
			bool finalPoseHistory = true;
			bool rigStamp = true;
		};

		enum class E2EStage : std::size_t
		{
			kSmoothMover = 0,
			kTrajectoryHistory,
			kAirborneUpdate,
			kTrajectoryPredict,
			kMotionMatcherSearch,
			kOzzSampleSlots,
			kSelectionLogic,
			kOffsetRootAndOrientWarp,
			kOzzBlendAndUnpack,
			kInertializerUpdate,
			kStackInertializerRecord,
			kPoseHistoryFk,
			kAdditiveLeanAndLook,
			kGroundedBodyDyn,
			kArmClearance,
			kAerialBodyDyn,
			kFootLockIK,
			kWaistBridge,
			kInertializerRecord,
			kRigStamp,
			kFootstepDetect,
			kCount
		};

		constexpr const char* kStageNames[static_cast<std::size_t>(E2EStage::kCount)] = {
			"01_SmoothMover",
			"02_TrajectoryHistory",
			"03_AirborneUpdate",
			"04_TrajectoryPredict",
			"05_MotionMatcherSearch",
			"06_OzzSampleSlots",
			"07_SelectionLogic",
			"08_OffsetRootAndOrientWarp",
			"09_OzzBlendAndUnpack",
			"10_InertializerUpdate",
			"10b_StackInertializerRecord",
			"11_PoseHistoryFk",
			"12_AdditiveLeanAndLook",
			"13_GroundedBodyDynamics",
			"14_ArmClearance",
			"15_AerialBodyDynamics",
			"16_FootLockIK",
			"17_LowerBodyWaistBridge",
			"18_InertializerRecord",
			"19_RigLocalStamp(66b)",
			"20_FootstepController",
		};

		struct StageDelta
		{
			std::int64_t  ticks = 0;
			std::uint64_t allocs = 0;
			std::uint64_t allocBytes = 0;
		};

		struct StageStamp
		{
			std::int64_t             ticks = 0;
			Telemetry::AllocCounters allocs{};

			[[nodiscard]] StageDelta operator-(const StageStamp& rhs) const noexcept
			{
				return StageDelta{
					ticks - rhs.ticks,
					allocs.allocs >= rhs.allocs.allocs ? (allocs.allocs - rhs.allocs.allocs) : 0u,
					allocs.bytes >= rhs.allocs.bytes ? (allocs.bytes - rhs.allocs.bytes) : 0u
				};
			}
		};

		struct StageCollector
		{
			std::array<std::vector<double>, static_cast<std::size_t>(E2EStage::kCount)> samples;
			std::array<std::uint64_t, static_cast<std::size_t>(E2EStage::kCount)>       allocs{};
			std::array<std::uint64_t, static_cast<std::size_t>(E2EStage::kCount)>       allocBytes{};
			bool enabled = false;

			void Reset(bool enable, std::size_t reserveFrames)
			{
				Telemetry::ScopedAllocIgnore ignoreAlloc{};
				enabled = enable;
				allocs.fill(0u);
				allocBytes.fill(0u);
				for (auto& v : samples) {
					v.clear();
					if (enable) v.reserve(reserveFrames);
				}
			}

			void Record(E2EStage stage, StageDelta delta, double usPerTick)
			{
				if (!enabled) return;
				Telemetry::ScopedAllocIgnore ignoreAlloc{};
				const auto idx = static_cast<std::size_t>(stage);
				samples[idx].push_back(static_cast<double>(delta.ticks) * usPerTick);
				allocs[idx] += delta.allocs;
				allocBytes[idx] += delta.allocBytes;
			}
		};

		// Wraps the shipped selection call. Time outside its inner scopes is reported as
		// kSelectionLogic, including about 0.05 us of timer cost per inner scope.
		constexpr auto kSelectionScope = Telemetry::PerfStage::kComposeDriverUpdate;

		[[nodiscard]] std::optional<E2EStage> SelectionStage(Telemetry::PerfStage stage) noexcept
		{
			using enum Telemetry::PerfStage;
			switch (stage) {
			case kDriverTrajectoryPredict:       return E2EStage::kTrajectoryPredict;
			case kDriverMotionMatcherSearch:     return E2EStage::kMotionMatcherSearch;
			case kDriverOzzSampleSlots:          return E2EStage::kOzzSampleSlots;
			case kDriverOffsetRootAndOrientWarp: return E2EStage::kOffsetRootAndOrientWarp;
			case kDriverBlendAndUnpack:          return E2EStage::kOzzBlendAndUnpack;
			case kDriverInertializerUpdate:      return E2EStage::kInertializerUpdate;
			case kDriverInertializerRecord:      return E2EStage::kStackInertializerRecord;
			case kDriverPoseHistoryFk:           return E2EStage::kPoseHistoryFk;
			default:                             return std::nullopt;
			}
		}

		// Collects the shipped scopes between construction and Finish().
		class SelectionTrace
		{
		public:
			SelectionTrace()
			{
				auto& profiler = Telemetry::RuntimeProfiler::GetSingleton();
				profiler.SetTraceRingCapacity(32768u);
				profiler.StartSession(Telemetry::ProfilerMode::kTrace, "bench");
			}

			void Finish(StageCollector& col, double usPerTick)
			{
				const auto trace = Telemetry::RuntimeProfiler::GetSingleton().StopAndSnapshot("bench");
				if (trace.traceMeta.ringWrapped || trace.traceMeta.tornEvents != 0u) {
					throw std::runtime_error("the pipeline benchmark lost selection timings");
				}
				StageDelta inner{};
				for (const auto& event : trace.traceEvents) {  // Inner scopes come before the one around them.
					const StageDelta delta{ event.endTicks - event.beginTicks, event.allocs, event.allocBytes };
					if (event.stage == kSelectionScope) {
						col.Record(E2EStage::kSelectionLogic, {
							std::max<std::int64_t>(0, delta.ticks - inner.ticks),
							delta.allocs - inner.allocs, delta.allocBytes - inner.allocBytes }, usPerTick);
						inner = {};
						continue;
					}
					const auto stage = SelectionStage(event.stage);
					if (!stage || event.depth != 1u) throw std::runtime_error("unexpected profiler scope in clip selection");
					col.Record(*stage, delta, usPerTick);
					inner.ticks += delta.ticks;
					inner.allocs += delta.allocs;
					inner.allocBytes += delta.allocBytes;
				}
			}
		};

		enum class SearchTiming
		{
			kShipped,  // Search exactly when the shipped code decides to.
			kHold,     // Postpone the periodic search.
			kDue,      // Make the periodic search due.
		};

		struct SimFrameInput
		{
			float moveX = 0.0f;
			float moveY = 0.0f;
			float camYaw = 0.0f;
			float camPitch = 0.08f;
			bool  sprint = false;
			bool  walk = false;
			bool  crouch = false;
			bool  spacesuit = false;
			bool  inAir = false;
			bool  isLanding = false;
			bool  slopedTerrain = false;
			float capsuleZ = 0.0f;
			float groundDistM = 0.0f;
			float gravityG = 1.0f;
			float slopeRad = 0.0f;
			SearchTiming search = SearchTiming::kShipped;
		};

		// Runs the shipped mover, trajectory, airborne and clip-selection code on the real banks.
		// The stages after selection call the shipped controllers, but PoseWarpingPass.cpp needs
		// the engine, so how they are called here only approximates the driver.
		class PipelineSimulator
		{
		public:
			PipelineSimulator(const BenchFixture& fx, bool combatMode) :
				m_fx(fx),
				m_combatMode(combatMode),
				m_rigBuf(fx.rigLocalBuf)
			{
				auto db = combatMode ? fx.combatDb : fx.holsteredDb;
				auto clips = combatMode ? fx.combatClips : fx.holsteredClips;
				auto& bank = combatMode ? m_sel.combatBank : m_sel.holsteredBank;
				bank.BindBase(combatMode ? BankKind::Combat : BankKind::Holstered, std::move(db), std::move(clips));
				bank.loaded = true;
				m_sel.activeBankMode = combatMode ? BankMode::kCombatLowerBody : BankMode::kHolsteredFullBody;
				m_sel.BindSkeleton(bank.Motion().Clips());
				m_strides.Resize(static_cast<std::size_t>(fx.numJoints));
				m_arms.BindSkeleton(static_cast<std::size_t>(fx.numJoints));
				m_arms.Cut(combatMode ? ArmSource::kStarfield : ArmSource::kClip);
				m_live.resize(static_cast<std::size_t>(fx.numJoints));
				m_sel.idleBreak.Configure(bank.Motion().Database(), 0x5A17E3C1u);
			}

			// Drops back to vanilla, so the next frame enters like a fresh takeover. Time keeps running.
			void Reset()
			{
				m_sel.mode = DriveMode::kInactive;
				m_sel.trajectory.Reset();
				m_sel.turnPhase.Reset();
				m_sel.stopRotation = {};
				m_sel.blendStack.Reset();
				m_sel.inertializer.Reset();
				m_sel.stackInertializer.Reset();
				m_sel.offsetRoot.Reset();
				m_sel.footLock.Reset();
				m_sel.combatTurnGate.Reset();
				m_sel.standTurnStalled = false;
				m_sel.stopDebouncePending = false;
				m_sel.zeroInputSinceSec = -1.0;
				m_sel.ActiveBank().airborne.Reset();

				m_mover.Reset();
				m_leanAndLook.Reset();
				m_groundedDyn.Reset();
				m_aerialDyn.Reset();
				m_armClearance.Reset();
				m_footstep.Reset();
				m_sampled = {};
				m_capX = 0.0f;
				m_capY = 0.0f;
				m_heading = 0.0f;
				m_moveX = 0.0f;
				m_moveY = 0.0f;
			}

			[[nodiscard]] bool SearchedLastFrame() const noexcept { return m_sel.lastSearchSec == m_nowSec; }

			void StepFrame(
				const SimFrameInput& in,
				const FeatureFlags&  flags,
				StageCollector&      col,
				float                deltaTime = 1.0f / 60.0f)
			{
				const double usPerTick = 1.0e6 / detail::QpcFreqHz();
				auto mark = [&]() noexcept -> StageStamp {
					if (!col.enabled) return {};
					return StageStamp{ detail::NowQpc(), Telemetry::CurrentThreadAllocs() };
				};

				m_nowSec += deltaTime;
				if (in.moveX != m_moveX || in.moveY != m_moveY) {
					m_moveX = in.moveX;
					m_moveY = in.moveY;
					m_inputChangeNs = static_cast<std::uint64_t>(m_nowSec * 1e9);
				}
				if (in.search == SearchTiming::kHold) {
					m_sel.lastSearchSec = m_nowSec - 0.001;
				} else if (in.search == SearchTiming::kDue) {
					m_sel.lastSearchSec = -1.0;
					m_sel.lastSwitchSec = std::min(m_sel.lastSwitchSec, m_nowSec - 0.2);
				}
				const auto& feel = m_fx.feelProfile;
				auto& bank = m_sel.ActiveBank();
				const auto& db = bank.Motion().Database();
				const float moveMag = Math::FastHypot(in.moveX, in.moveY);
				const bool sprinting = in.sprint && !in.crouch && moveMag > 0.08f;

				// Stage 01: SmoothMover
				auto t0 = mark();
				SmoothMover::StepOutput moveOut{};
				if (m_combatMode) {
					const float nativeSpd = in.crouch ? 2.0f : (in.walk ? 1.7f : 3.75f);
					moveOut = m_mover.StepStrafe(in.moveX, in.moveY, nativeSpd, in.camYaw, deltaTime, feel.mover, in.crouch, m_sampled.rootMotion);
					m_heading = in.camYaw;
				} else {
					moveOut = m_mover.Step(in.moveX, in.moveY, in.sprint, in.walk, in.camYaw, m_heading, deltaTime, feel.mover, in.crouch, m_sampled.rootMotion);
					float yaw = moveOut.yawVelRadS * deltaTime;
					(void)moveOut.stopHeading.Resolve(m_heading, deltaTime, Math::FastHypot(in.moveX, in.moveY), yaw);
					m_heading = Math::Wrap2Pi(m_heading + yaw);
				}
				m_capX += moveOut.velX * deltaTime;
				m_capY += moveOut.velY * deltaTime;
				m_mover.ObserveCapsulePosition(m_capX, m_capY, deltaTime, false);
				col.Record(E2EStage::kSmoothMover, mark() - t0, usPerTick);

				// Stage 02: TrajectoryHistory
				t0 = mark();
				const bool wasActive = m_sel.mode == DriveMode::kActive;
				const float offsetCw = wasActive ? m_sel.offsetRoot.VisualYawOffsetCw() : 0.0f;
				const float preVisualHeading = !wasActive ? m_heading
					: m_combatMode ? Math::Wrap2Pi(m_heading + offsetCw)
					: m_sel.offsetRoot.VisualWorldHeading(m_heading);
				const auto speeds = bank.Motion().ClipSpeeds();
				auto trajectoryCfg = feel.trajectory;
				trajectoryCfg.walkClipSpeedMps = speeds.walk;
				trajectoryCfg.jogClipSpeedMps = speeds.jog;
				trajectoryCfg.sprintClipSpeedMps = speeds.sprint;
				QueryFeatures query{};
				if (m_combatMode) {
					m_sel.trajectory.UpdateHistoryStrafe(
						TrajectoryPredictor::StrafeHistoryInput{
							.timeSec = m_nowSec,
							.capX = m_capX,
							.capY = m_capY,
							.headingRad = m_heading,
							.camYawRad = in.camYaw,
							.moveX = in.moveX,
							.moveY = in.moveY,
							.sprintHeld = sprinting,
							.walkMode = in.walk,
							.isCrouching = in.crouch,
							.hasNativeSpeed = true,
							.nativeSpeedMps = 3.75f,
							.offsetRootYawCw = offsetCw,
							.hasAuthVel = true,
							.authVelX = moveOut.velX,
							.authVelY = moveOut.velY,
							.simDtSec = deltaTime,
						},
						query, trajectoryCfg);
				} else {
					const auto prediction = m_mover.CapturePredictionState();
					m_sel.trajectory.UpdateHistory(
						TrajectoryPredictor::HistoryInput{
							.timeSec = m_nowSec,
							.capX = m_capX,
							.capY = m_capY,
							.headingRad = preVisualHeading,
							.camYawRad = in.camYaw,
							.moveX = in.moveX,
							.moveY = in.moveY,
							.sprintHeld = sprinting,
							.walkMode = in.walk,
							.inReversalHint = moveOut.inReversalPivot,
							.isCrouching = in.crouch,
							.committedTurnSign = moveOut.committedTurnSign,
							.hasAuthVel = true,
							.authVelX = moveOut.velX,
							.authVelY = moveOut.velY,
							.desiredPhysSpeedMps = moveOut.targetSpeed,
							.capsuleTurnSign = moveOut.activeTurnSign,
							.simDtSec = deltaTime,
							.moverState = &prediction,
							.outgoing = db.FindPlayableClip(m_sel.currentClip),
						},
						query, trajectoryCfg);
				}
				if (!m_combatMode) CarryWalkSupport(query, m_sel.footLock);
				query.slopeState = (!m_combatMode && in.slopedTerrain) ? 1 : 0;
				const bool hasFeet = m_sel.CopyFootPoseFeatures(query);
				col.Record(E2EStage::kTrajectoryHistory, mark() - t0, usPerTick);

				// Stage 03: AirborneUpdate
				t0 = mark();
				AirborneInput airIn{};
				airIn.nowSec = m_nowSec;
				airIn.dt = deltaTime;
				airIn.capsuleZ = in.capsuleZ;
				airIn.actualSpeedXY = query.actualSpeedXY;
				airIn.desiredSpeedXY = query.desiredSpeedXY;
				airIn.hasMoveIntent = query.isMoving;
				airIn.walkMode = in.walk;
				airIn.sprintHeld = in.sprint;
				airIn.isSneaking = in.crouch;
				airIn.inJumpState = in.inAir || in.isLanding;
				airIn.isInAir = in.inAir;
				airIn.isLandingGraph = in.isLanding;
				airIn.hasIsTouchingGround = true;
				airIn.isTouchingGround = !in.inAir;
				airIn.hasSyncJumpState = true;
				airIn.syncJumpState = in.inAir ? 2 : 0;
				airIn.hasGravityScale = true;
				airIn.nativeGravityScale = in.gravityG;
				airIn.hasGroundDistance = in.inAir || in.isLanding;
				airIn.groundDistanceM = in.groundDistM;
				airIn.enteringFromYield = !wasActive;
				airIn.hasLiveFeet3D = hasFeet;
				if (hasFeet) {
					airIn.liveLFootY = query.lFootLocal[1];
					airIn.liveRFootY = query.rFootLocal[1];
					std::copy_n(query.lFootLocal, 3, airIn.liveLFootLocal);
					std::copy_n(query.rFootLocal, 3, airIn.liveRFootLocal);
				}
				const AirborneStepResult airStep = bank.airborne.Update(
					db, airIn, m_sel.currentClip, m_sel.localTimeSec + deltaTime * m_sel.playRate);
				col.Record(E2EStage::kAirborneUpdate, mark() - t0, usPerTick);

				// Stages 04-11: shipped clip selection. Its own profiler scopes provide the timings.
				const auto& recordJoints = m_combatMode ? m_fx.lowerAndWaistOzzIndices : m_fx.drivenOzzIndices;
				const ClipSelectionInput selection{
					.feelCfg = feel,
					.airStep = airStep,
					.nowSec = m_nowSec,
					.deltaTime = deltaTime,
					.capsulePos = { m_capX, m_capY, in.capsuleZ },
					.headingRad = m_heading,
					.preVisualHeading = preVisualHeading,
					.cameraYawRad = in.camYaw,
					.moveX = in.moveX,
					.moveY = in.moveY,
					.moveMag = moveMag,
					.lastInputChangeNs = m_inputChangeNs,
					.isSneaking = in.crouch,
					.effectiveSprint = sprinting,
					.walkMode = in.walk,
					.inReversalPivot = !m_combatMode && moveOut.inReversalPivot,
					.combatMode = m_combatMode,
					.lowerBodyOnly = m_combatMode,
					.entryPose = m_combatMode ? &m_fx.poseVanillaLive : &m_fx.poseIdle,
					.recordJoints = m_combatMode ? &m_fx.lowerHistory : &m_fx.fullHistory,
				};
				const ClipEntry* selected = nullptr;
				{
					OSF_PERF_SCOPE(kSelectionScope);
					selected = SelectAndSampleClips(m_sel, selection, query, m_sampled);
				}
				if (!selected) throw std::runtime_error("clip selection failed in the pipeline benchmark");
				const auto& activeClip = *selected;
				auto& pose = m_sel.displayedPose;
				const float postVisualHeading = m_sampled.postVisualHeading;
				const float offsetRootCw = m_sampled.offsetRootCw;

				// Apply OffsetRootBone rot + translation
				m_sel.offsetRoot.ApplyToPose(pose, static_cast<int>(m_fx.comOzzIndex));
				const GroundContactInput contact{
					.feelCfg = feel,
					.airStep = airStep,
					.capsulePos = selection.capsulePos,
					.headingRad = m_heading,
					.deltaTime = deltaTime,
					.isSneaking = in.crouch,
					.combatMode = m_combatMode,
					.lowerBodyOnly = m_combatMode,
					.wearingSpacesuit = in.spacesuit,
				};
				(void)ApplyRootTranslation(m_sel, contact, query, activeClip, m_sampled);

				// Stage 12: AdditiveLeanAndLook (holstered full-body)
				if (!m_combatMode && flags.leanAndAimOffset) {
					t0 = mark();
					m_leanAndLook.UpdateAndApply(
						pose, m_fx.upperBodyChain, postVisualHeading,
						m_sel.trajectory.SmoothedVelX(), m_sel.trajectory.SmoothedVelY(),
						in.camYaw, in.camPitch, m_sampled.desiredWorldYaw, m_sampled.hasMoveInput, deltaTime, feel.leanAndLook,
						m_fx.leanLib.IsReady() ? &m_fx.leanLib : nullptr,
						std::clamp(1.0f - m_sampled.disableAdditiveLeans, 0.0f, 1.0f),
						m_fx.aimOffsetLib.IsReady() ? &m_fx.aimOffsetLib : nullptr,
						in.crouch, in.inAir ? 0.45f : 1.0f,
						false, 0.0f, 0.0f, 0.0f, offsetRootCw);
					col.Record(E2EStage::kAdditiveLeanAndLook, mark() - t0, usPerTick);
				}

				if (flags.finalPoseHistory) {
					t0 = mark();
					m_strides.Record(pose, deltaTime, &m_fx.hipsAndLegs);
					col.Record(E2EStage::kInertializerRecord, mark() - t0, usPerTick);
				}

				// Stage 13: GroundedBodyDynamics (slope posture)
				if (flags.groundedBodyDyn) {
					t0 = mark();
					GroundedBodyDynamicsInput gIn{};
					gIn.dt = deltaTime;
					gIn.groundedActive = !m_combatMode && !in.inAir;
					gIn.airbornePose = in.inAir;
					gIn.isLandingPose = in.isLanding;
					gIn.speedXY = query.actualSpeedXY;
					gIn.velX = m_sel.trajectory.SmoothedVelX();
					gIn.velY = m_sel.trajectory.SmoothedVelY();
					gIn.visualWorldHeadingRad = postVisualHeading;
					gIn.offsetRootYawCw = offsetRootCw;
					gIn.isSprinting = in.sprint;
					gIn.isSneaking = in.crouch;
					gIn.travelSlopeRad = in.slopeRad;
					gIn.hasGroundNormal = in.slopedTerrain;
					gIn.groundNormalWorld[0] = in.slopedTerrain ? 0.14f : 0.0f;
					gIn.groundNormalWorld[1] = in.slopedTerrain ? -0.22f : 0.0f;
					gIn.groundNormalWorld[2] = in.slopedTerrain ? 0.965f : 1.0f;
					const auto gOut = m_groundedDyn.Update(gIn, feel.bodyDynamics);
					if (!m_combatMode && gOut.IsNonZero()) {
						GroundedBodyDynamicsController::ApplyToPose(pose, m_fx.groundedBodyChain, gOut, false, feel.bodyDynamics);
					}
					col.Record(E2EStage::kGroundedBodyDyn, mark() - t0, usPerTick);
				}

				// Stage 14: ArmClearance
				if (!m_combatMode && flags.armClearance) {
					t0 = mark();
					ArmClearanceController::Config armCfg{};
					armCfg.userAbductDeg = feel.armCarriageDeg;
					m_armClearance.UpdateAndApply(pose, m_fx.armClearanceChain, in.spacesuit, deltaTime, armCfg, query.actualSpeedXY);
					col.Record(E2EStage::kArmClearance, mark() - t0, usPerTick);
				}

				// Stage 15: AerialBodyDynamics
				t0 = mark();
				AerialDynamicsInput aIn{};
				aIn.mode = in.inAir ? AerialDynamicsMode::kFreefall : AerialDynamicsMode::kOff;
				aIn.dt = deltaTime;
				aIn.headingRad = m_combatMode ? m_heading : postVisualHeading;
				aIn.offsetRootYawCw = m_combatMode ? 0.0f : offsetRootCw;
				aIn.cameraYawRad = in.camYaw;
				aIn.cameraPitchRad = in.camPitch;
				aIn.velX = m_sel.trajectory.SmoothedVelX();
				aIn.velY = m_sel.trajectory.SmoothedVelY();
				aIn.velZ = airStep.verticalVelMps;
				aIn.combatLowerOnly = m_combatMode;
				aIn.wearingSpacesuit = in.spacesuit;
				const auto aOut = m_aerialDyn.Update(aIn);
				if (aOut.IsNonZero()) {
					AerialBodyDynamicsController::ApplyToPose(pose, m_fx.aerialChain, aOut, m_combatMode, false, in.inAir, false);
				}
				col.Record(E2EStage::kAerialBodyDyn, mark() - t0, usPerTick);

				// Stage 16: FootLockIK (Stride Warp + Terrain + 2-Bone IK + PelvisDynamics + Toes)
				t0 = mark();
				Transform actorW{};
				actorW.pos = { m_capX, m_capY, in.capsuleZ };
				const float ch = std::cos(m_heading);
				const float sh = std::sin(m_heading);
				actorW.row0 = { ch, -sh, 0.0f };
				actorW.row1 = { sh, ch, 0.0f };
				actorW.row2 = { 0.0f, 0.0f, 1.0f };
				if (flags.footLockIK) {
					if (in.inAir) {
						m_brake.Reset();
						m_sel.footLock.ApplyAirborneRelease(pose, m_fx.leftLegChain, m_fx.rightLegChain, actorW, deltaTime);
					} else {
						if (m_combatMode && in.crouch) {
							(void)ApplyCombatCrouchComHeightLift(pose, m_fx.leftLegChain, m_fx.rightLegChain, 0.80f, 1.0f);
						}
						const auto [preL, preR] = ComputeLegPairFk(pose, m_fx.leftLegChain, m_fx.rightLegChain);
						TerrainInput terr{};
						if (in.slopedTerrain) {
							terr.left = { true, 0.06f, { 0.12f, -0.25f, 0.961f } };
							terr.right = { true, -0.07f, { 0.12f, -0.25f, 0.961f } };
						}
						m_brake.Update(query.actualSpeedXY, deltaTime);
						const auto pDyn = MakePelvisInput(contact, query, activeClip, m_sampled, m_brake.DecelMps2());
						const auto ikCfg = MakeFootLockConfig(m_sel, contact, query, activeClip, m_sampled);
						(void)m_sel.footLock.Apply(
							pose, m_fx.leftLegChain, m_fx.rightLegChain, actorW,
							FootLockController::ApplyParams{
								.contactL = m_sampled.contactL,
								.contactR = m_sampled.contactR,
								.actualSpeedMps = query.actualSpeedXY,
								.effectiveClipSpeedMps = m_sampled.effectiveRootSpeed,
								.deltaTime = deltaTime,
								.cfg = &ikCfg,
								.strideDirLocal = StrideDirection(m_sel, m_heading, query, offsetRootCw),
								.terrain = &terr,
								.preFkL = &preL,
								.preFkR = &preR,
								.dyn = &pDyn,
							});
					}
					col.Record(E2EStage::kFootLockIK, mark() - t0, usPerTick);
				}

				// Stage 17: Combat Lower-Body 4-bone Waist Bridge
				if (m_combatMode) {
					t0 = mark();
					m_live = m_fx.poseVanillaLive;
					for (const auto joint : m_fx.drivenOzzIndices) {
						MatrixToUnitQuat(m_fx.rigLocalBuf.data() + static_cast<std::size_t>(joint) * 16u, m_live[joint].rot);
					}
					m_arms.SetSource({ ArmSource::kStarfield, 0.18f }, false, m_sel.displayedPose, m_sel.inertializer.History(), m_fx.aboveHips);
					ApplyUpperBodyPreservation(pose, m_live, m_fx.waistBridge, 0.30f);
					for (const auto joint : m_fx.upperOnlyOzzIndices) pose[joint] = m_live[joint];
					m_arms.Apply(pose, deltaTime);
					col.Record(E2EStage::kWaistBridge, mark() - t0, usPerTick);
				}

				// Stage 18: Inertializer RecordFinalDisplayedPose
				if (flags.finalPoseHistory) {
					t0 = mark();
					m_sel.inertializer.RecordFinalDisplayedPose(pose, deltaTime, &m_fx.fullHistory);
					col.Record(E2EStage::kInertializerRecord, mark() - t0, usPerTick);
				}

				// Stage 19: StampDisplayedPose (write QuatToMatrix3x3 to simulated rig->local buffer)
				if (flags.rigStamp) {
					t0 = mark();
					for (std::uint16_t idx : recordJoints) {
						float* slot = m_rigBuf.data() + static_cast<std::size_t>(idx) * 16u;
						QuatToMatrix3x3(pose[idx].rot, slot);
						if (idx == m_fx.comOzzIndex) {
							slot[12] = pose[idx].pos[0];
							slot[13] = pose[idx].pos[1];
							slot[14] = pose[idx].pos[2];
						}
					}
					col.Record(E2EStage::kRigStamp, mark() - t0, usPerTick);
				}

				// Stage 20: FootstepController
				t0 = mark();
				if (airStep.isAirbornePose) {
					m_footstep.Reset();
				} else if (airStep.justTouchedDown) {
					m_footstep.ResetWithGrace(0.15f);
				} else {
					const auto feet = ComputeLegPairFk(pose, m_fx.leftLegChain, m_fx.rightLegChain);
					const auto motionOf = [&](std::size_t side, const LegChainIndices& leg) {
						const auto& fk = feet[side];
						const auto ankle = TransformPoint(actorW, fk.footPos);
						return FootMotion{ ankle.x, ankle.y, m_sel.footLock.SoleHeight(side, pose, leg, fk) };
					};
					const bool fidgeting = (activeClip.isIdleBreak || activeClip.isStanceTransition) && query.actualSpeedXY < 0.25f;
					const auto stepKind = m_footstep.Update(
						{ motionOf(0, m_fx.leftLegChain), motionOf(1, m_fx.rightLegChain) },
						deltaTime, in.crouch, in.sprint, fidgeting);
					DoNotOptimize(static_cast<int>(stepKind));
				}
				col.Record(E2EStage::kFootstepDetect, mark() - t0, usPerTick);
			}

		private:
			const BenchFixture& m_fx;
			bool                m_combatMode;
			std::vector<float>  m_rigBuf;

			ClipSelectionState m_sel;
			SampledFrame       m_sampled{};
			BrakeTracker       m_brake;

			SmoothMover                    m_mover;
			AdditiveLeanAndLookController  m_leanAndLook;
			GroundedBodyDynamicsController m_groundedDyn;
			AerialBodyDynamicsController   m_aerialDyn;
			ArmClearanceController         m_armClearance;
			PoseHistory                    m_strides;
			ArmHandOver                    m_arms;
			std::vector<InertialPoseJoint> m_live;
			FootstepController             m_footstep;

			double        m_nowSec = 0.0;
			std::uint64_t m_inputChangeNs = 1;
			float         m_capX = 0.0f;
			float         m_capY = 0.0f;
			float         m_heading = 0.0f;
			float         m_moveX = 0.0f;
			float         m_moveY = 0.0f;
		};

		std::vector<SimFrameInput> BuildHolsteredScript600()
		{
			std::vector<SimFrameInput> seq(600);
			float cam = 0.0f;
			float z = 0.0f;
			for (std::size_t f = 0; f < seq.size(); ++f) {
				auto& s = seq[f];
				s.spacesuit = (f >= 280 && f < 420);
				if (f < 60) {
					// Idle + camera orbit
					cam = Math::Wrap2Pi(cam + 0.015f);
					s.camYaw = cam;
				} else if (f < 120) {
					// Start -> Jog
					s.moveY = 1.0f;
					s.camYaw = cam;
				} else if (f < 220) {
					// S-curve carving
					s.moveY = 1.0f;
					cam = Math::Wrap2Pi(cam + std::sin(static_cast<float>(f - 120) * 0.08f) * 0.045f);
					s.camYaw = cam;
				} else if (f < 280) {
					// 180-deg reversal pivot!
					s.moveY = -1.0f;
					s.camYaw = cam;
				} else if (f < 360) {
					// Sprint uphill in spacesuit
					s.moveY = 1.0f;
					s.sprint = true;
					s.slopedTerrain = true;
					s.slopeRad = 0.24f;
					s.gravityG = 1.35f;
					s.camYaw = cam;
				} else if (f < 420) {
					// Stop braking to rest
					s.camYaw = cam;
				} else if (f < 480) {
					// Crouch walk
					s.moveY = 1.0f;
					s.moveX = 0.35f;
					s.crouch = true;
					s.camYaw = cam;
				} else if (f < 520) {
					// Jump -> Fall loop
					const float tAir = static_cast<float>(f - 480) / 60.0f;
					z = std::max(0.0f, 4.5f * tAir - 0.5f * 9.81f * tAir * tAir + 2.0f);
					s.moveY = 1.0f;
					s.inAir = true;
					s.capsuleZ = z;
					s.groundDistM = z;
					s.camYaw = cam;
				} else if (f < 545) {
					// Heavy landing settle
					z = 0.0f;
					s.moveY = 0.6f;
					s.isLanding = true;
					s.capsuleZ = 0.0f;
					s.groundDistM = 0.0f;
					s.camYaw = cam;
				} else {
					// Recovery run + stop
					s.moveY = (f < 575) ? 1.0f : 0.0f;
					s.camYaw = cam;
				}
			}
			return seq;
		}

		std::vector<SimFrameInput> BuildCombatScript360()
		{
			std::vector<SimFrameInput> seq(360);
			float cam = 0.0f;
			for (std::size_t f = 0; f < seq.size(); ++f) {
				auto& s = seq[f];
				if (f < 60) {
					// Stationary Stand Turn-In-Place
					cam = Math::Wrap2Pi(cam + 0.045f);
					s.camYaw = cam;
				} else if (f < 105) {
					// Forward strafe
					s.moveY = 1.0f;
					s.camYaw = cam;
				} else if (f < 150) {
					// 90-deg BoxCut left
					s.moveX = -1.0f;
					s.camYaw = cam;
				} else if (f < 195) {
					// 180-deg Strafe Reversal right
					s.moveX = 1.0f;
					s.camYaw = cam;
				} else if (f < 250) {
					// Diagonal backpedal on slope
					s.moveX = -0.7f;
					s.moveY = -0.7f;
					s.slopedTerrain = true;
					s.camYaw = cam;
				} else if (f < 300) {
					// Combat stop
					s.camYaw = cam;
				} else {
					// Combat crouch strafe
					s.moveX = 1.0f;
					s.crouch = true;
					s.slopedTerrain = true;
					s.camYaw = cam;
				}
			}
			return seq;
		}

		// Shows how many measured and warmup frames of the last benchmark really searched.
		class SearchCount
		{
		public:
			SearchCount(const BenchRunner& runner, const PipelineSimulator& sim) :
				m_listOnly(runner.Options().listOnly),
				m_sim(sim)
			{}

			void Add() noexcept
			{
				++m_frames;
				m_searched += m_sim.SearchedLastFrame() ? 1u : 0u;
			}

			void Print()
			{
				if (!m_listOnly && m_frames > 0u) std::printf("    searched on %u of %u frames\n", m_searched, m_frames);
				m_frames = m_searched = 0u;
			}

		private:
			bool                     m_listOnly;
			const PipelineSimulator& m_sim;
			std::uint32_t            m_frames = 0u;
			std::uint32_t            m_searched = 0u;
		};

		void PrintAndStoreStageBreakdown(
			BenchRunner&               runner,
			const char*                workloadName,
			std::uint32_t              totalFrames,
			StageCollector&            col)
		{
			double grandTotalUs = 0.0;
			for (auto& v : col.samples) {
				for (double x : v) grandTotalUs += x;
			}
			const double meanFrameUs = grandTotalUs / static_cast<double>(std::max<std::uint32_t>(1u, totalFrames));
			const double budgetUs = runner.Options().budgetUs;

			std::printf("\n  --- Per-Stage Breakdown: %s (%u frames, sum = %.2f us/frame = %.1f%% of %.0f us budget) ---\n",
				workloadName, totalFrames, meanFrameUs, (meanFrameUs / budgetUs) * 100.0, budgetUs);
			std::printf("  %-28s %6s %10s %10s %10s %10s %8s %8s\n",
				"Stage", "Calls", "Mean/Fr", "Mean/Call", "p95/Call", "p99/Call", "Alloc/Fr", "Share%");
			std::printf("  ----------------------------------------------------------------------------------------------------------\n");

			std::vector<PipelineStageSummary> rows;
			rows.reserve(static_cast<std::size_t>(E2EStage::kCount));
			const double invFrames = 1.0 / static_cast<double>(std::max<std::uint32_t>(1u, totalFrames));
			for (std::size_t i = 0; i < static_cast<std::size_t>(E2EStage::kCount); ++i) {
				auto& v = col.samples[i];
				if (v.empty()) continue;
				std::sort(v.begin(), v.end());
				double sum = 0.0;
				for (double x : v) sum += x;
				PipelineStageSummary s{};
				s.workload = workloadName;
				s.stage = kStageNames[i];
				s.calls = static_cast<std::uint32_t>(v.size());
				s.totalFrames = totalFrames;
				s.totalUs = sum;
				s.meanPerFrameUs = sum * invFrames;
				s.meanPerCallUs = sum / static_cast<double>(v.size());
				s.p50CallUs = detail::Percentile(v, 0.50);
				s.p95CallUs = detail::Percentile(v, 0.95);
				s.p99CallUs = detail::Percentile(v, 0.99);
				s.maxCallUs = v.back();
				s.pctOfTotal = (grandTotalUs > 1e-6) ? (sum / grandTotalUs) * 100.0 : 0.0;
				s.totalAllocs = col.allocs[i];
				s.totalAllocBytes = col.allocBytes[i];
				s.allocsPerFrame = static_cast<double>(s.totalAllocs) * invFrames;
				s.allocBytesPerFrame = static_cast<double>(s.totalAllocBytes) * invFrames;
				rows.push_back(s);
			}

			// Sort descending by meanPerFrameUs so top bottlenecks jump off the screen!
			std::sort(rows.begin(), rows.end(), [](const PipelineStageSummary& a, const PipelineStageSummary& b) {
				return a.meanPerFrameUs > b.meanPerFrameUs;
			});
			for (const auto& s : rows) {
				std::printf("  %-28s %6u %9.3fus %9.3fus %9.3fus %9.3fus %8.2f %7.1f%%\n",
					s.stage.c_str(), s.calls, s.meanPerFrameUs, s.meanPerCallUs,
					s.p95CallUs, s.p99CallUs, s.allocsPerFrame, s.pctOfTotal);
			}
			runner.AddPipelineStages(std::move(rows));
		}
	}

	// =========================================================================
	// Suite 10: End-to-End Full Frame Pipeline Simulation & Feature Ablation
	// =========================================================================
	void RunSuitePipelineE2E(BenchRunner& runner, const BenchFixture& fx)
	{
		if (!runner.ShouldRunSuite("pipeline_e2e")) return;
		runner.BeginSuite("pipeline_e2e", "Full LocomotionDriver PreComposeUpdate E2E Scenarios, Stage Breakdown & Feature Ablation");

		StageCollector noStageCol{};
		const FeatureFlags allOn{};
		const double usPerTick = 1.0e6 / detail::QpcFreqHz();

		// 1. Single-frame E2E scenarios (direct per-call timing -> true p95/p99/max!)
		{
			PipelineSimulator sim(fx, false);
			SimFrameInput runIn{};
			runIn.moveY = 1.0f;
			runIn.slopedTerrain = true;
			runIn.spacesuit = true;
			for (int i = 0; i < 40; ++i) sim.StepFrame(runIn, allOn, noStageCol);

			SearchCount searches{ runner, sim };
			runIn.search = SearchTiming::kHold;
			runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Holstered_Run_NoSearchFrame",
				[&]() {
					sim.StepFrame(runIn, allOn, noStageCol);
					searches.Add();
				},
				20, 240, 1.0, "frame", "periodic search held off");

			searches.Print();

			runIn.search = SearchTiming::kDue;
			runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Holstered_Run_SearchFrame",
				[&]() {
					sim.StepFrame(runIn, allOn, noStageCol);
					searches.Add();
				},
				20, 240, 1.0, "frame", "search-due frame");
			searches.Print();

			SimFrameInput revIn = runIn;
			revIn.moveY = -1.0f;
			runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Holstered_180Reversal_WorstCase",
				[&]() {
					revIn.moveY = -revIn.moveY;
					sim.StepFrame(revIn, allOn, noStageCol);
					searches.Add();
				},
				15, 180, 1.0, "frame", "input flips each frame");
			searches.Print();
		}

		{
			PipelineSimulator simC(fx, true);
			SimFrameInput cIn{};
			cIn.moveX = -1.0f;
			cIn.slopedTerrain = true;
			for (int i = 0; i < 40; ++i) simC.StepFrame(cIn, allOn, noStageCol);

			SearchCount searches{ runner, simC };
			cIn.search = SearchTiming::kHold;
			runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Combat_Strafe_NoSearchFrame",
				[&]() {
					simC.StepFrame(cIn, allOn, noStageCol);
					searches.Add();
				},
				20, 240, 1.0, "frame", "periodic search held off");

			searches.Print();

			cIn.search = SearchTiming::kDue;
			runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Combat_Strafe_SearchFrame",
				[&]() {
					cIn.moveX = -cIn.moveX;
					simC.StepFrame(cIn, allOn, noStageCol);
					searches.Add();
				},
				15, 180, 1.0, "frame", "search-due, input flips each frame");
			searches.Print();
		}

		if (runner.Options().listOnly) return;

		// Only run the multi-frame breakdown & ablation when pipeline_e2e isn't filtered down to one subcase
		if (!runner.Options().filter.empty()) return;

		// 2. Per-Stage Breakdown on 600-frame Holstered 10s Gameplay Script
		const auto hScript = BuildHolsteredScript600();
		{
			PipelineSimulator sim(fx, false);
			StageCollector col{};
			// Warmup pass
			for (const auto& f : hScript) sim.StepFrame(f, allOn, col);

			sim.Reset();
			col.Reset(true, hScript.size());
			SelectionTrace trace;
			for (const auto& f : hScript) sim.StepFrame(f, allOn, col);
			trace.Finish(col, usPerTick);
			PrintAndStoreStageBreakdown(runner, "Holstered_600f_10s", static_cast<std::uint32_t>(hScript.size()), col);
		}

		// 3. Per-Stage Breakdown on 360-frame Combat Lower-Body 6s Script
		const auto cScript = BuildCombatScript360();
		{
			PipelineSimulator simC(fx, true);
			StageCollector col{};
			for (const auto& f : cScript) simC.StepFrame(f, allOn, col);

			simC.Reset();
			col.Reset(true, cScript.size());
			SelectionTrace trace;
			for (const auto& f : cScript) simC.StepFrame(f, allOn, col);
			trace.Finish(col, usPerTick);
			PrintAndStoreStageBreakdown(runner, "Combat_360f_6s", static_cast<std::uint32_t>(cScript.size()), col);
		}

		// 4. Feature Toggle Ablation Matrix (zero per-stage timer overhead: pure whole-frame QPC!)
		{
			const std::size_t passes = runner.Options().quick ? 1u : 3u;

			auto runAblationWorkload = [&](const FeatureFlags& flags, double& meanUs, double& p95Us, double& p99Us, double& allocsFr, double& bytesFr) {
				PipelineSimulator sim(fx, false);
				StageCollector off{};
				// Warmup
				for (const auto& f : hScript) sim.StepFrame(f, flags, off);

				std::vector<double> frameUs;
				frameUs.reserve(hScript.size() * passes);
				std::uint64_t totalAllocs = 0;
				std::uint64_t totalBytes = 0;
				for (std::size_t p = 0; p < passes; ++p) {
					sim.Reset();
					for (const auto& f : hScript) {
						const auto a0 = Telemetry::CurrentThreadAllocs();
						const auto t0 = detail::NowQpc();
						sim.StepFrame(f, flags, off);
						const auto t1 = detail::NowQpc();
						const auto a1 = Telemetry::CurrentThreadAllocs();
						frameUs.push_back(static_cast<double>(t1 - t0) * usPerTick);
						totalAllocs += a1.allocs >= a0.allocs ? (a1.allocs - a0.allocs) : 0u;
						totalBytes += a1.bytes >= a0.bytes ? (a1.bytes - a0.bytes) : 0u;
					}
				}
				std::sort(frameUs.begin(), frameUs.end());
				double sum = 0.0;
				for (double x : frameUs) sum += x;
				const double invN = 1.0 / static_cast<double>(std::max<std::size_t>(1u, frameUs.size()));
				meanUs = sum * invN;
				p95Us = detail::Percentile(frameUs, 0.95);
				p99Us = detail::Percentile(frameUs, 0.99);
				allocsFr = static_cast<double>(totalAllocs) * invN;
				bytesFr = static_cast<double>(totalBytes) * invN;
			};

			double baseMean = 0.0, baseP95 = 0.0, baseP99 = 0.0, baseAllocs = 0.0, baseBytes = 0.0;
			runAblationWorkload(allOn, baseMean, baseP95, baseP99, baseAllocs, baseBytes);

			struct ToggleCase
			{
				const char*  label;
				FeatureFlags flags;
			};
			auto without = [&](auto memberPtr) {
				FeatureFlags f = allOn;
				f.*memberPtr = false;
				return f;
			};
			// Only stages after selection can be switched off. The stage table covers selection.
			const ToggleCase cases[] = {
				{ "FootLockIK + Terrain + Toes",  without(&FeatureFlags::footLockIK) },
				{ "AdditiveLean + AimOffset",     without(&FeatureFlags::leanAndAimOffset) },
				{ "Final Pose History Record",   without(&FeatureFlags::finalPoseHistory) },
				{ "Rig Local Stamp (66 bones)",   without(&FeatureFlags::rigStamp) },
				{ "GroundedBodyDynamics",         without(&FeatureFlags::groundedBodyDyn) },
				{ "ArmClearance",                 without(&FeatureFlags::armClearance) },
			};

			std::vector<AblationEntry> entries;
			entries.push_back({ "BASELINE (All Features ON)", baseMean, baseP95, baseP99, 0.0, 0.0, baseAllocs, baseBytes });

			std::vector<AblationEntry> deltas;
			for (const auto& tc : cases) {
				double m = 0.0, p95 = 0.0, p99 = 0.0, af = 0.0, bf = 0.0;
				runAblationWorkload(tc.flags, m, p95, p99, af, bf);
				const double delta = baseMean - m;
				const double pct = (baseMean > 1e-6) ? (delta / baseMean) * 100.0 : 0.0;
				deltas.push_back({ tc.label, m, p95, p99, delta, pct, af, bf });
			}
			std::sort(deltas.begin(), deltas.end(), [](const AblationEntry& a, const AblationEntry& b) {
				return a.deltaUs > b.deltaUs;
			});

			std::printf("\n  --- Feature Toggle Ablation Matrix (Holstered 600f script, BASELINE = %.2f us mean / %.2f us p95 / %.2f us p99) ---\n",
				baseMean, baseP95, baseP99);
			std::printf("  %-32s %11s %11s %11s %12s %9s\n",
				"Feature Disabled", "Mean/Fr", "p95/Fr", "p99/Fr", "Cost (us)", "Share%");
			std::printf("  ------------------------------------------------------------------------------------------------\n");
			for (const auto& e : deltas) {
				std::printf("  %-32s %10.3fus %10.3fus %10.3fus %+11.3fus %+8.1f%%\n",
					e.feature.c_str(), e.meanFrameUs, e.p95FrameUs, e.p99FrameUs, e.deltaUs, e.deltaPct);
				entries.push_back(e);
			}
			runner.AddAblationEntries(std::move(entries));
		}
	}
}
