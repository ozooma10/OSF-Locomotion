#include "Suites.h"

#include "Animation/AerialBodyDynamics.h"
#include "Animation/AirborneController.h"
#include "Animation/BlendStack.h"
#include "Animation/BlendSampleCache.h"
#include "Animation/BodyDynamics.h"
#include "Animation/ClipLoader.h"
#include "Animation/FootLockIK.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/PoseWarping.h"
#include "Audio/FootstepController.h"
#include "Matching/IdleBreakScheduler.h"
#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Matching/StopDistanceMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Matching/TurnPhaseMatcher.h"
#include "Math/LocomotionMath.h"
#include "Movement/SmoothMover.h"
#include "Telemetry/RigMath.h"

#include "ozz/animation/runtime/blending_job.h"
#include "ozz/animation/runtime/sampling_job.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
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
			bool motionSearch = true;
			bool multiSlotBlend = true;
			bool orientWarp = true;
			bool offsetRoot = true;
			bool leanAndAimOffset = true;
			bool groundedBodyDyn = true;
			bool armClearance = true;
			bool footLockIK = true;
			bool inertializerHistory = true;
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
			kTurnPhaseAndPlayRate,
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
			"07_TurnPhaseAndPlayRate",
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
			bool  forceSearch = false;
		};

		// Faithful engine-free replica of LocomotionDriver::PreComposeUpdate + SmoothMover
		// executing on real assets/gasp_holstered or assets/gasp_combat banks.
		class PipelineSimulator
		{
		public:
			PipelineSimulator(const BenchFixture& fx, bool combatMode) :
				m_fx(fx),
				m_combatMode(combatMode),
				m_db(combatMode ? fx.combatDb : fx.holsteredDb),
				m_clips(combatMode ? fx.combatClips : fx.holsteredClips)
			{
				const int numJoints = m_clips.NumJoints();
				const auto numSoa = static_cast<std::size_t>(m_clips.skeleton->num_soa_joints());
				for (auto& ctx : m_samplingCtxs) ctx.Resize(numJoints);
				m_sampleCache.Resize(numSoa);
				for (auto& soa : m_slotSoa) soa.resize(numSoa);
				for (auto& jw : m_slotJointWeights) jw.assign(numSoa, ozz::math::simd_float4::one());
				m_blendedSoa.resize(numSoa);
				m_targetPose.resize(static_cast<std::size_t>(numJoints));
				m_displayedPose = fx.poseIdle;
				m_inertializer.Resize(static_cast<std::size_t>(numJoints));
				m_stackInertializer.Resize(static_cast<std::size_t>(numJoints));
				m_airborne.Configure(m_db);
				m_idleBreak.Configure(m_db, 0x5A17E3C1u);
				m_rigBuf = fx.rigLocalBuf;

				Reset();
			}

			void Reset()
			{
				m_mover.Reset();
				m_sampleCache.Clear();
				m_trajectory.Reset();
				m_turnPhase.Reset();
				m_blendStack.Reset();
				m_inertializer.Reset();
				m_stackInertializer.Reset();
				m_offsetRoot.Reset();
				m_leanAndLook.Reset();
				m_groundedDyn.Reset();
				m_aerialDyn.Reset();
				m_armClearance.Reset();
				m_footLock.Reset();
				m_footstep.Reset();
				m_airborne.Reset();

				m_nowSec = 0.0;
				m_lastSearchSec = -1.0;
				m_lastSwitchSec = -1.0;
				m_capX = 0.0f;
				m_capY = 0.0f;
				m_heading = 0.0f;
				m_currentClip = m_combatMode ? m_fx.idxCombatIdle : m_fx.idxIdle;
				m_localTimeSec = 0.0f;
				m_playRate = 1.0f;
				m_hasPoseHist = false;
				m_entered = false;
				m_displayedPose = m_fx.poseIdle;
				m_inertializer.SeedDisplayed(m_displayedPose);

				const auto& c0 = m_db.clips[static_cast<std::size_t>(m_currentClip)];
				m_blendStack.PushClip(m_currentClip, 0.0f, c0.isLoop, c0.DurationSec(), 1.0f, 0.15f);
			}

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
				const auto& feel = m_fx.feelProfile;

				// Stage 01: SmoothMover
				auto t0 = mark();
				SmoothMover::StepOutput moveOut{};
				if (m_combatMode) {
					const float nativeSpd = in.crouch ? 2.0f : (in.walk ? 1.7f : 3.75f);
					moveOut = m_mover.StepStrafe(in.moveX, in.moveY, nativeSpd, in.camYaw, deltaTime, feel.mover, in.crouch, {});
					m_heading = in.camYaw;
				} else {
					moveOut = m_mover.Step(in.moveX, in.moveY, in.sprint, in.walk, in.camYaw, m_heading, deltaTime, feel.mover, in.crouch, {}, 1.0f);
					m_heading = Math::Wrap2Pi(m_heading + moveOut.yawVelRadS * deltaTime);
				}
				m_capX += moveOut.velX * deltaTime;
				m_capY += moveOut.velY * deltaTime;
				m_mover.ObserveCapsulePosition(m_capX, m_capY, deltaTime, false);
				col.Record(E2EStage::kSmoothMover, mark() - t0, usPerTick);

				// Stage 02: TrajectoryHistory
				t0 = mark();
				const float preVisualHeading = m_offsetRoot.VisualWorldHeading(m_heading);
				QueryFeatures query{};
				if (m_combatMode) {
					m_trajectory.UpdateHistoryStrafe(
						TrajectoryPredictor::StrafeHistoryInput{
							.timeSec = m_nowSec,
							.capX = m_capX,
							.capY = m_capY,
							.headingRad = m_heading,
							.camYawRad = in.camYaw,
							.moveX = in.moveX,
							.moveY = in.moveY,
							.sprintHeld = in.sprint,
							.walkMode = in.walk,
							.isCrouching = in.crouch,
							.hasNativeSpeed = true,
							.nativeSpeedMps = 3.75f,
							.offsetRootYawCw = m_offsetRoot.VisualYawOffsetCw(),
							.hasAuthVel = true,
							.authVelX = moveOut.velX,
							.authVelY = moveOut.velY,
							.simDtSec = deltaTime,
						},
						query, feel.trajectory);
				} else {
					m_trajectory.UpdateHistory(
						TrajectoryPredictor::HistoryInput{
							.timeSec = m_nowSec,
							.capX = m_capX,
							.capY = m_capY,
							.headingRad = preVisualHeading,
							.camYawRad = in.camYaw,
							.moveX = in.moveX,
							.moveY = in.moveY,
							.sprintHeld = in.sprint,
							.walkMode = in.walk,
							.inReversalHint = moveOut.inReversalPivot,
							.isCrouching = in.crouch,
							.committedTurnSign = moveOut.committedTurnSign,
							.hasAuthVel = true,
							.authVelX = moveOut.velX,
							.authVelY = moveOut.velY,
							.capsuleTurnSign = moveOut.activeTurnSign,
							.simDtSec = deltaTime,
						},
						query, feel.trajectory);
				}
				query.slopeState = (!m_combatMode && in.slopedTerrain) ? 1 : 0;
				if (m_hasPoseHist) {
					query.lFootLocal[0] = m_histLFoot.x; query.lFootLocal[1] = m_histLFoot.y; query.lFootLocal[2] = m_histLFoot.z;
					query.rFootLocal[0] = m_histRFoot.x; query.rFootLocal[1] = m_histRFoot.y; query.rFootLocal[2] = m_histRFoot.z;
					query.lFootVel[0] = m_histLFootVel.x; query.lFootVel[1] = m_histLFootVel.y; query.lFootVel[2] = m_histLFootVel.z;
					query.rFootVel[0] = m_histRFootVel.x; query.rFootVel[1] = m_histRFootVel.y; query.rFootVel[2] = m_histRFootVel.z;
					query.hipsVel[0] = m_histHipsVel.x; query.hipsVel[1] = m_histHipsVel.y; query.hipsVel[2] = m_histHipsVel.z;
				}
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
				airIn.hasLiveFeet3D = m_hasPoseHist;
				if (m_hasPoseHist) {
					airIn.liveLFootY = m_histLFoot.y;
					airIn.liveRFootY = m_histRFoot.y;
					airIn.liveLFootLocal[0] = m_histLFoot.x; airIn.liveLFootLocal[1] = m_histLFoot.y; airIn.liveLFootLocal[2] = m_histLFoot.z;
					airIn.liveRFootLocal[0] = m_histRFoot.x; airIn.liveRFootLocal[1] = m_histRFoot.y; airIn.liveRFootLocal[2] = m_histRFoot.z;
				}
				const AirborneStepResult airStep = m_airborne.Update(m_db, airIn, m_currentClip, m_localTimeSec + deltaTime * m_playRate);
				col.Record(E2EStage::kAirborneUpdate, mark() - t0, usPerTick);

				// Advance BlendStack
				m_blendStack.AdvanceSlots(deltaTime);
				if (const auto* prim = m_blendStack.PrimarySlot()) {
					m_currentClip = prim->clipIndex;
					m_localTimeSec = prim->localTimeSec;
				}

				const auto& curClip = m_db.clips[static_cast<std::size_t>(m_currentClip)];
				const std::int32_t curLocalF = std::clamp<int>(
					static_cast<int>(std::lround(m_localTimeSec * curClip.fps)),
					0, static_cast<int>(curClip.frameCount) - 1);

				// Stage 04 + 05: TrajectoryPredict + MotionMatcher::Search
				const bool cooldownClear = (m_lastSwitchSec < 0.0) || ((m_nowSec - m_lastSwitchSec) >= (m_combatMode ? 0.08 : 0.10));
				const bool periodicDue = (m_lastSearchSec < 0.0) || ((m_nowSec - m_lastSearchSec) >= 0.035);
				const bool searchDue = flags.motionSearch && !airStep.ownsPose &&
				                       (in.forceSearch || !m_entered || (cooldownClear && periodicDue));
				if (airStep.ownsPose && airStep.switchedClip && airStep.clipIndex >= 0) {
					m_currentClip = airStep.clipIndex;
					const auto& nc = m_db.clips[static_cast<std::size_t>(m_currentClip)];
					m_localTimeSec = std::clamp(airStep.entryTimeSec, 0.0f, nc.DurationSec());
					m_playRate = airStep.playRate;
					m_lastSwitchSec = m_nowSec;
					m_blendStack.PushClip(m_currentClip, m_localTimeSec, nc.isLoop, nc.DurationSec(), m_playRate,
						flags.multiSlotBlend ? 0.18f : 0.04f);
				} else if (searchDue) {
					t0 = mark();
					if (m_combatMode) {
						m_trajectory.PredictFutureStrafe(query);
					} else {
						m_trajectory.PredictFuture(query);
					}
					col.Record(E2EStage::kTrajectoryPredict, mark() - t0, usPerTick);

					t0 = mark();
					m_lastSearchSec = m_nowSec;
					const auto match = m_combatMode
						? MotionMatcher::SearchStrafe(m_db, query, m_entered ? m_currentClip : -1, m_entered ? curLocalF : 0, in.forceSearch)
						: MotionMatcher::Search(m_db, query, m_entered ? m_currentClip : -1, m_entered ? curLocalF : 0, in.forceSearch);
					col.Record(E2EStage::kMotionMatcherSearch, mark() - t0, usPerTick);

					if (!m_entered || match.switched) {
						m_currentClip = static_cast<std::int32_t>(match.clipIndex);
						const auto& nc = m_db.clips[match.clipIndex];
						m_localTimeSec = static_cast<float>(match.localFrame) / std::max(nc.fps, 1.0f);
						m_lastSwitchSec = m_nowSec;
						if (!flags.multiSlotBlend) m_blendStack.Reset();
						const float upperScale = m_combatMode ? 1.0f : 1.38f;
						m_blendStack.PushClip(
							m_currentClip, m_localTimeSec, nc.isLoop, nc.DurationSec(), 1.0f,
							flags.multiSlotBlend ? 0.22f : 0.04f, 0.0f, BlendCurve::kQuintic,
							deltaTime * 0.5f, upperScale);
						if (m_entered && m_blendStack.LastEvictedWeight() >= 0.03f) {
							m_stackInertializer.TriggerTransition(m_displayedPose, 0.09f);
						}
					}
					m_entered = true;
				}
				m_entered = true;

				const auto& activeClip = m_db.clips[static_cast<std::size_t>(m_currentClip)];

				// Stage 06: Sample active BlendStack slots into SoA + extract features
				t0 = mark();
				ozz::animation::BlendingJob::Layer blendLayers[BlendStack::kMaxSlots]{};
				std::size_t singleSlotIdx = 0;
				std::size_t sampledCount = 0;
				struct SlotFeat { bool ok = false; float rootSpd = 0.0f; float yawRate = 0.0f; float dx = 0.0f; float dy = 0.0f; float warp = 0.0f; };
				SlotFeat slotFeat[BlendStack::kMaxSlots]{};
				float clipRootSpd = 0.0f, effRootSpd = 0.0f, effYawCcw = 0.0f;
				float contactL = 0.0f, contactR = 0.0f, disableLeans = 0.0f, wSum = 0.0f;

				auto& slots = m_blendStack.MutableSlots();
				const int totalJoints = m_clips.NumJoints();
				const bool useBlendProfile = !m_combatMode && m_blendStack.HasSplitUpperWeights();
				const bool interrupted = m_blendStack.ActiveCount() > 2;

				for (std::size_t s = 0; s < BlendStack::kMaxSlots; ++s) {
					const auto& sl = slots[s];
					if (!sl.active || std::max(sl.weight, sl.upperWeight) <= 1e-4f) continue;
					const auto* anim = m_clips.animations[static_cast<std::size_t>(sl.clipIndex)].get();
					const float dur = anim->duration();
					ozz::animation::SamplingJob job;
					job.animation = anim;
					job.context = &m_samplingCtxs[s];
					job.ratio = (dur > 1e-5f) ? std::clamp(sl.localTimeSec / dur, 0.0f, 1.0f) : 0.0f;
					job.output = ozz::make_span(m_slotSoa[s]);
					if (!m_sampleCache.Sample(job, interrupted)) continue;

					blendLayers[sampledCount].transform = ozz::make_span(m_slotSoa[s]);
					if (useBlendProfile) {
						const float wLow = std::max(0.0f, sl.weight);
						const float wUp = std::max(0.0f, sl.upperWeight);
						auto& jw = m_slotJointWeights[s];
						FillSplitJointWeights(m_fx.ozzBlendTierFactor, wLow, wUp, jw);
						blendLayers[sampledCount].weight = 1.0f;
						blendLayers[sampledCount].joint_weights = ozz::make_span(jw);
					} else {
						blendLayers[sampledCount].weight = sl.weight;
						blendLayers[sampledCount].joint_weights = {};
					}
					singleSlotIdx = s;
					++sampledCount;

					const auto& sc = m_db.clips[static_cast<std::size_t>(sl.clipIndex)];
					const float ef = sl.localTimeSec * sc.fps;
					const auto sf0 = static_cast<std::uint32_t>(std::clamp<int>(static_cast<int>(std::floor(ef)), 0, static_cast<int>(sc.frameCount) - 1));
					const std::uint32_t sf1 = sc.isLoop ? ((sf0 + 1u) % sc.frameCount) : std::min<std::uint32_t>(sf0 + 1u, sc.frameCount - 1u);
					const float frac = std::clamp(ef - static_cast<float>(sf0), 0.0f, 1.0f);
					const auto& m0 = m_db.frames[sc.startFrameIndex + sf0];
					const auto& m1 = m_db.frames[sc.startFrameIndex + sf1];
					auto& sf = slotFeat[s];
					sf.ok = true;
					sf.rootSpd = m0.rootSpeedXY + (m1.rootSpeedXY - m0.rootSpeedXY) * frac;
					sf.yawRate = m0.rootYawRate + (m1.rootYawRate - m0.rootYawRate) * frac;
					sf.dx = m0.trajPosXY[1][0] + (m1.trajPosXY[1][0] - m0.trajPosXY[1][0]) * frac;
					sf.dy = m0.trajPosXY[1][1] + (m1.trajPosXY[1][1] - m0.trajPosXY[1][1]) * frac;
					sf.warp = m0.enableWarping + (m1.enableWarping - m0.enableWarping) * frac;

					clipRootSpd += sf.rootSpd * sl.weight;
					contactL += (m0.contactL + (m1.contactL - m0.contactL) * frac) * sl.weight;
					contactR += (m0.contactR + (m1.contactR - m0.contactR) * frac) * sl.weight;
					disableLeans += (m0.disableAdditiveLeans + (m1.disableAdditiveLeans - m0.disableAdditiveLeans) * frac) * sl.weight;
					wSum += sl.weight;
				}
				col.Record(E2EStage::kOzzSampleSlots, mark() - t0, usPerTick);
				if (sampledCount == 0) return;

				// Stage 07: TurnPhaseMatcher + Per-Slot Dynamic PlayRate
				t0 = mark();
				const bool hasMove = Math::FastHypot(in.moveX, in.moveY) > 0.08f;
				const float desYaw = hasMove ? Math::Wrap2Pi(in.camYaw + std::atan2(in.moveX, in.moveY)) : preVisualHeading;
				const float remTurnCw = Math::WrapPi(desYaw - preVisualHeading);
				const auto turnOut = m_turnPhase.Update(m_db, m_currentClip, activeClip, m_localTimeSec, 54u,
					query.smoothedSpeedXY, 0.8f, remTurnCw, deltaTime, {});
				for (std::size_t s = 0; s < BlendStack::kMaxSlots; ++s) {
					if (!slotFeat[s].ok) continue;
					const auto& sc = m_db.clips[static_cast<std::size_t>(slots[s].clipIndex)];
					const float rate = MotionMatcher::ComputeGroundedPlayRate(
						query.actualSpeedXY, slotFeat[s].rootSpd, 1.0f, m_combatMode,
						sc.isStart, sc.isLoop, hasMove, 0.9f, !slots[s].isPrimary, sc.isStop, false, false);
					m_blendStack.UpdateSlotPlayRate(s, rate, deltaTime, 0.08f);
					if (slots[s].isPrimary) m_playRate = slots[s].playRate;
					effRootSpd += slotFeat[s].rootSpd * slots[s].playRate * slots[s].weight;
					effYawCcw += slotFeat[s].yawRate * slots[s].playRate * slots[s].weight;
				}
				if (wSum > 1e-4f) {
					const float invW = 1.0f / wSum;
					clipRootSpd *= invW; effRootSpd *= invW; effYawCcw *= invW;
					contactL *= invW; contactR *= invW; disableLeans *= invW;
				}
				DoNotOptimize(turnOut.playRate);
				col.Record(E2EStage::kTurnPhaseAndPlayRate, mark() - t0, usPerTick);

				// Stage 08: OffsetRootBone update + Per-Slot OrientationWarping in SoA
				t0 = mark();
				float offsetRootCw = 0.0f;
				if (flags.offsetRoot) {
					offsetRootCw = m_offsetRoot.Update(
						m_heading, effYawCcw, 1.0f,
						(moveOut.inReversalPivot || activeClip.isTurn || activeClip.isStart)
							? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
						moveOut.inReversalPivot, deltaTime, feel.offsetRoot,
						activeClip.gait == ClipGait::kIdle || activeClip.isStop, 0.25f);
				}
				const float postVisualHeading = m_offsetRoot.VisualWorldHeading(m_heading);
				if (flags.orientWarp) {
					OrientationWarper::Config oCfg{};
					if (m_combatMode) oCfg.maxWarpRad = 0.26f;
					for (std::size_t s = 0; s < BlendStack::kMaxSlots; ++s) {
						if (!slotFeat[s].ok) continue;
						const float wCw = OrientationWarper::StepWarpAngle(
							slots[s].orientWarpCw, m_trajectory.SmoothedVelX(), m_trajectory.SmoothedVelY(),
							postVisualHeading, slotFeat[s].dx, slotFeat[s].dy,
							std::clamp(slotFeat[s].warp, 0.0f, 1.0f), deltaTime, oCfg);
						if (std::abs(wCw) >= 1e-4f) {
							ApplyOrientationWarpToSoa(m_slotSoa[s], totalJoints, m_fx.spineChain, wCw);
						}
					}
				}
				col.Record(E2EStage::kOffsetRootAndOrientWarp, mark() - t0, usPerTick);

				// Stage 09: ozz::BlendingJob + UnpackSoaToAoS
				t0 = mark();
				auto unpackInto = [&](std::vector<InertialPoseJoint>& dst) {
					if (sampledCount == 1) {
						UnpackSoaToAoS(m_slotSoa[singleSlotIdx], totalJoints, dst);
						return;
					}
					ozz::animation::BlendingJob bj;
					bj.threshold = 0.01f;
					bj.layers = ozz::span<const ozz::animation::BlendingJob::Layer>(blendLayers, sampledCount);
					bj.rest_pose = m_clips.skeleton->joint_rest_poses();
					bj.output = ozz::make_span(m_blendedSoa);
					if (bj.Run()) {
						UnpackSoaToAoS(m_blendedSoa, totalJoints, dst);
					} else {
						UnpackSoaToAoS(m_slotSoa[singleSlotIdx], totalJoints, dst);
					}
				};
				const bool anyInert = m_inertializer.IsActive() || m_stackInertializer.IsActive();
				if (anyInert) {
					unpackInto(m_targetPose);
				} else {
					unpackInto(m_displayedPose);
				}
				col.Record(E2EStage::kOzzBlendAndUnpack, mark() - t0, usPerTick);

				// Stage 10: Inertializer Update
				if (anyInert) {
					t0 = mark();
					if (m_inertializer.IsActive()) {
						m_inertializer.Update(m_targetPose, deltaTime, m_displayedPose, false);
						m_stackInertializer.Reset();
					} else {
						m_stackInertializer.Update(m_targetPose, deltaTime, m_displayedPose, false);
					}
					col.Record(E2EStage::kInertializerUpdate, mark() - t0, usPerTick);
				}

				if (flags.inertializerHistory) {
					t0 = mark();
					const auto& preIdx = m_combatMode ? m_fx.lowerAndWaistOzzIndices : m_fx.drivenOzzIndices;
					m_stackInertializer.RecordFinalDisplayedPose(m_displayedPose, deltaTime, preIdx.data(), preIdx.size());
					col.Record(E2EStage::kStackInertializerRecord, mark() - t0, usPerTick);
				}

				// Stage 11: PoseHistory FK
				t0 = mark();
				const LegFkSnapshot hL = ComputeLegFk(m_displayedPose, m_fx.leftLegChain);
				const LegFkSnapshot hR = ComputeLegFk(m_displayedPose, m_fx.rightLegChain);
				if (m_hasPoseHist) {
					const float invDt = 1.0f / deltaTime;
					m_histLFootVel = { (hL.footPos.x - m_histLFoot.x) * invDt, (hL.footPos.y - m_histLFoot.y) * invDt, (hL.footPos.z - m_histLFoot.z) * invDt };
					m_histRFootVel = { (hR.footPos.x - m_histRFoot.x) * invDt, (hR.footPos.y - m_histRFoot.y) * invDt, (hR.footPos.z - m_histRFoot.z) * invDt };
					m_histHipsVel = { (hL.hipsPos.x - m_histHips.x) * invDt, (hL.hipsPos.y - m_histHips.y) * invDt, (hL.hipsPos.z - m_histHips.z) * invDt };
				}
				m_histLFoot = hL.footPos;
				m_histRFoot = hR.footPos;
				m_histHips = hL.hipsPos;
				m_hasPoseHist = true;
				col.Record(E2EStage::kPoseHistoryFk, mark() - t0, usPerTick);

				// Apply OffsetRootBone rot + translation
				if (flags.offsetRoot) {
					m_offsetRoot.ApplyToPose(m_displayedPose, static_cast<int>(m_fx.comOzzIndex));
					const float offPosM = m_offsetRoot.UpdateTranslation(
						m_capX, m_capY, effRootSpd, 1.0f,
						(moveOut.inReversalPivot || activeClip.isTurn || activeClip.isStart)
							? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
						moveOut.inReversalPivot, deltaTime, feel.offsetRoot,
						activeClip.gait == ClipGait::kIdle || activeClip.isStop);
					if (offPosM > 1e-4f) {
						m_offsetRoot.ApplyTranslationToPose(m_displayedPose, static_cast<int>(m_fx.comOzzIndex), m_heading);
					}
				}

				// Stage 12: AdditiveLeanAndLook (holstered full-body)
				if (!m_combatMode && flags.leanAndAimOffset) {
					t0 = mark();
					m_leanAndLook.UpdateAndApply(
						m_displayedPose, m_fx.upperBodyChain, postVisualHeading,
						m_trajectory.SmoothedVelX(), m_trajectory.SmoothedVelY(),
						in.camYaw, in.camPitch, desYaw, hasMove, deltaTime, feel.leanAndLook,
						m_fx.leanLib.IsReady() ? &m_fx.leanLib : nullptr,
						std::clamp(1.0f - disableLeans, 0.0f, 1.0f),
						m_fx.aimOffsetLib.IsReady() ? &m_fx.aimOffsetLib : nullptr,
						in.crouch, in.inAir ? 0.45f : 1.0f);
					col.Record(E2EStage::kAdditiveLeanAndLook, mark() - t0, usPerTick);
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
					gIn.velX = m_trajectory.SmoothedVelX();
					gIn.velY = m_trajectory.SmoothedVelY();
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
						GroundedBodyDynamicsController::ApplyToPose(m_displayedPose, m_fx.groundedBodyChain, gOut, false, feel.bodyDynamics);
					}
					col.Record(E2EStage::kGroundedBodyDyn, mark() - t0, usPerTick);
				}

				// Stage 14: ArmClearance
				if (!m_combatMode && flags.armClearance) {
					t0 = mark();
					ArmClearanceController::Config armCfg{};
					armCfg.userAbductDeg = feel.armCarriageDeg;
					m_armClearance.UpdateAndApply(m_displayedPose, m_fx.armClearanceChain, in.spacesuit, deltaTime, armCfg);
					col.Record(E2EStage::kArmClearance, mark() - t0, usPerTick);
				}

				// Stage 15: AerialBodyDynamics
				t0 = mark();
				AerialDynamicsInput aIn{};
				aIn.mode = in.inAir ? AerialDynamicsMode::kFreefall : AerialDynamicsMode::kOff;
				aIn.dt = deltaTime;
				aIn.headingRad = m_combatMode ? m_heading : postVisualHeading;
				aIn.cameraYawRad = in.camYaw;
				aIn.cameraPitchRad = in.camPitch;
				aIn.velX = m_trajectory.SmoothedVelX();
				aIn.velY = m_trajectory.SmoothedVelY();
				aIn.velZ = airStep.verticalVelMps;
				aIn.gravityScaleG = in.gravityG;
				aIn.combatLowerOnly = m_combatMode;
				aIn.wearingSpacesuit = in.spacesuit;
				const auto aOut = m_aerialDyn.Update(aIn);
				if (aOut.IsNonZero()) {
					AerialBodyDynamicsController::ApplyToPose(m_displayedPose, m_fx.aerialChain, aOut, m_combatMode, false, in.inAir, false);
				}
				col.Record(E2EStage::kAerialBodyDyn, mark() - t0, usPerTick);

				// Stage 16: FootLockIK (Stride Warp + Terrain + 2-Bone IK + PelvisDynamics + Toes)
				if (flags.footLockIK) {
					t0 = mark();
					Transform actorW{};
					actorW.pos = { m_capX, m_capY, in.capsuleZ };
					const float ch = std::cos(m_heading);
					const float sh = std::sin(m_heading);
					actorW.row0 = { ch, -sh, 0.0f };
					actorW.row1 = { sh, ch, 0.0f };
					actorW.row2 = { 0.0f, 0.0f, 1.0f };
					if (in.inAir) {
						m_footLock.ApplyAirborneRelease(m_displayedPose, m_fx.leftLegChain, m_fx.rightLegChain, actorW, deltaTime);
					} else {
						if (m_combatMode && in.crouch) {
							(void)ApplyCombatCrouchComHeightLift(m_displayedPose, m_fx.leftLegChain, m_fx.rightLegChain, 0.80f, 1.0f);
						}
						const LegFkSnapshot preL = ComputeLegFk(m_displayedPose, m_fx.leftLegChain);
						const LegFkSnapshot preR = ComputeLegFk(m_displayedPose, m_fx.rightLegChain);
						TerrainInput terr{};
						if (in.slopedTerrain) {
							terr.left = { true, 0.06f, { 0.12f, -0.25f, 0.961f } };
							terr.right = { true, -0.07f, { 0.12f, -0.25f, 0.961f } };
						}
						PelvisDynamicsInput pDyn{};
						pDyn.enabled = true;
						pDyn.gravityScaleG = in.gravityG;
						pDyn.justTouchedDown = airStep.justTouchedDown;
						pDyn.isLandingPose = in.isLanding;
						pDyn.impactSpeedMps = airStep.peakImpactSpeedMps;
						pDyn.isHeavyLanding = airStep.isHeavyLanding;
						pDyn.inReversalBrake = moveOut.inReversalPivot;
						pDyn.isStopping = activeClip.isStop;
						pDyn.isCrouching = in.crouch;
						pDyn.isCombatLowerOnly = m_combatMode;
						pDyn.wearingSpacesuit = in.spacesuit;
						FootLockController::Config ikCfg{};
						ikCfg.isCrouching = in.crouch;
						ikCfg.clampAnkleFloor = in.isLanding;
						(void)m_footLock.Apply(
							m_displayedPose, m_fx.leftLegChain, m_fx.rightLegChain, actorW,
							FootLockController::ApplyParams{
								.contactL = contactL,
								.contactR = contactR,
								.actualSpeedMps = query.actualSpeedXY,
								.effectiveClipSpeedMps = effRootSpd,
								.deltaTime = deltaTime,
								.cfg = &ikCfg,
								.strideDirLocal = { std::sin(offsetRootCw), std::cos(offsetRootCw), 0.0f },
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
					ApplyUpperBodyPreservation(m_displayedPose, m_fx.poseVanillaLive, m_fx.waistBridge, 0.30f);
					col.Record(E2EStage::kWaistBridge, mark() - t0, usPerTick);
				}

				// Stage 18: Inertializer RecordFinalDisplayedPose
				if (flags.inertializerHistory) {
					t0 = mark();
					const auto& recIdx = m_combatMode ? m_fx.lowerAndWaistOzzIndices : m_fx.drivenOzzIndices;
					m_inertializer.RecordFinalDisplayedPose(m_displayedPose, deltaTime, recIdx.data(), recIdx.size());
					col.Record(E2EStage::kInertializerRecord, mark() - t0, usPerTick);
				}

				// Stage 19: StampDisplayedPose (write QuatToMatrix3x3 to simulated rig->local buffer)
				if (flags.rigStamp) {
					t0 = mark();
					const auto& stampIdx = m_combatMode ? m_fx.lowerAndWaistOzzIndices : m_fx.drivenOzzIndices;
					for (std::uint16_t idx : stampIdx) {
						float* slot = m_rigBuf.data() + static_cast<std::size_t>(idx) * 16u;
						QuatToMatrix3x3(m_displayedPose[idx].rot, slot);
						if (idx == m_fx.comOzzIndex) {
							slot[12] = m_displayedPose[idx].pos[0];
							slot[13] = m_displayedPose[idx].pos[1];
							slot[14] = m_displayedPose[idx].pos[2];
						}
					}
					col.Record(E2EStage::kRigStamp, mark() - t0, usPerTick);
				}

				// Stage 20: FootstepController
				t0 = mark();
				const auto stepKind = m_footstep.Update(
					contactL, contactR, query.actualSpeedXY, deltaTime,
					in.crouch, in.sprint, activeClip.isStart || activeClip.isStop || activeClip.isTurn,
					activeClip.gait == ClipGait::kIdle);
				DoNotOptimize(static_cast<int>(stepKind));
				col.Record(E2EStage::kFootstepDetect, mark() - t0, usPerTick);
			}

		private:
			const BenchFixture&                m_fx;
			bool                               m_combatMode;
			const Matching::MotionDatabase&    m_db;
			const Animation::ClipLibrary&      m_clips;

			std::array<ozz::animation::SamplingJob::Context, BlendStack::kMaxSlots> m_samplingCtxs;
			BlendSampleCache m_sampleCache;
			std::array<std::vector<ozz::math::SoaTransform>, BlendStack::kMaxSlots> m_slotSoa;
			std::array<std::vector<ozz::math::SimdFloat4>, BlendStack::kMaxSlots>   m_slotJointWeights;
			std::vector<ozz::math::SoaTransform>   m_blendedSoa;
			std::vector<InertialPoseJoint>         m_targetPose;
			std::vector<InertialPoseJoint>         m_displayedPose;
			std::vector<float>                     m_rigBuf;

			SmoothMover                    m_mover;
			TrajectoryPredictor            m_trajectory;
			TurnPhaseMatcher               m_turnPhase;
			IdleBreakScheduler             m_idleBreak;
			BlendStack                     m_blendStack;
			Inertializer                   m_inertializer;
			Inertializer                   m_stackInertializer;
			OffsetRootBoneController       m_offsetRoot;
			AdditiveLeanAndLookController  m_leanAndLook;
			GroundedBodyDynamicsController m_groundedDyn;
			AerialBodyDynamicsController   m_aerialDyn;
			ArmClearanceController         m_armClearance;
			FootLockController             m_footLock;
			FootstepController             m_footstep;
			AirborneController             m_airborne;

			double       m_nowSec = 0.0;
			double       m_lastSearchSec = -1.0;
			double       m_lastSwitchSec = -1.0;
			float        m_capX = 0.0f;
			float        m_capY = 0.0f;
			float        m_heading = 0.0f;
			std::int32_t m_currentClip = 0;
			float        m_localTimeSec = 0.0f;
			float        m_playRate = 1.0f;
			bool         m_hasPoseHist = false;
			bool         m_entered = false;
			Vec3         m_histLFoot{};
			Vec3         m_histRFoot{};
			Vec3         m_histHips{};
			Vec3         m_histLFootVel{};
			Vec3         m_histRFootVel{};
			Vec3         m_histHipsVel{};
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
					if (f == 220) s.forceSearch = true;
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
					if (f == 360) s.forceSearch = true;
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
					if (f == 105) s.forceSearch = true;
				} else if (f < 195) {
					// 180-deg Strafe Reversal right
					s.moveX = 1.0f;
					s.camYaw = cam;
					if (f == 150) s.forceSearch = true;
				} else if (f < 250) {
					// Diagonal backpedal on slope
					s.moveX = -0.7f;
					s.moveY = -0.7f;
					s.slopedTerrain = true;
					s.camYaw = cam;
				} else if (f < 300) {
					// Combat stop
					s.camYaw = cam;
					if (f == 250) s.forceSearch = true;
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

		// 1. Single-frame E2E scenarios (direct per-call timing -> true p95/p99/max!)
		{
			PipelineSimulator sim(fx, false);
			SimFrameInput runIn{};
			runIn.moveY = 1.0f;
			runIn.slopedTerrain = true;
			runIn.spacesuit = true;
			for (int i = 0; i < 40; ++i) sim.StepFrame(runIn, allOn, noStageCol);

			FeatureFlags noSearch = allOn;
			noSearch.motionSearch = false;
			runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Holstered_Run_NoSearchFrame",
				[&]() {
					sim.StepFrame(runIn, noSearch, noStageCol);
				},
				20, 240, 1.0, "frame", "non-search frame (full features)");

			runIn.forceSearch = true;
			runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Holstered_Run_SearchFrame",
				[&]() {
					sim.StepFrame(runIn, allOn, noStageCol);
				},
				20, 240, 1.0, "frame", "search-due frame (holstered 170c)");

			SimFrameInput revIn = runIn;
			revIn.moveY = -1.0f;
			revIn.forceSearch = true;
			runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Holstered_180Reversal_WorstCase",
				[&]() {
					revIn.moveY = -revIn.moveY;
					sim.StepFrame(revIn, allOn, noStageCol);
				},
				15, 180, 1.0, "frame", "reversal+search+multi-slot+IK");
		}

		{
			PipelineSimulator simC(fx, true);
			SimFrameInput cIn{};
			cIn.moveX = -1.0f;
			cIn.slopedTerrain = true;
			for (int i = 0; i < 40; ++i) simC.StepFrame(cIn, allOn, noStageCol);

			FeatureFlags noSearch = allOn;
			noSearch.motionSearch = false;
			runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Combat_Strafe_NoSearchFrame",
				[&]() {
					simC.StepFrame(cIn, noSearch, noStageCol);
				},
				20, 240, 1.0, "frame", "combat lower-body + waist bridge");

			cIn.forceSearch = true;
			runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Combat_Strafe_SearchFrame",
				[&]() {
					cIn.moveX = -cIn.moveX;
					simC.StepFrame(cIn, allOn, noStageCol);
				},
				15, 180, 1.0, "frame", "search-due (combat 296 clips!)");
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
			for (const auto& f : hScript) sim.StepFrame(f, allOn, col);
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
			for (const auto& f : cScript) simC.StepFrame(f, allOn, col);
			PrintAndStoreStageBreakdown(runner, "Combat_360f_6s", static_cast<std::uint32_t>(cScript.size()), col);
		}

		// 4. Feature Toggle Ablation Matrix (zero per-stage timer overhead: pure whole-frame QPC!)
		{
			const double usPerTick = 1.0e6 / detail::QpcFreqHz();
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
			const ToggleCase cases[] = {
				{ "MotionMatcher::Search",        without(&FeatureFlags::motionSearch) },
				{ "BlendStack Multi-Slot Blend",  without(&FeatureFlags::multiSlotBlend) },
				{ "FootLockIK + Terrain + Toes",  without(&FeatureFlags::footLockIK) },
				{ "AdditiveLean + AimOffset",     without(&FeatureFlags::leanAndAimOffset) },
				{ "Inertializer History Record",  without(&FeatureFlags::inertializerHistory) },
				{ "Rig Local Stamp (66 bones)",   without(&FeatureFlags::rigStamp) },
				{ "OrientationWarper (SoA)",      without(&FeatureFlags::orientWarp) },
				{ "GroundedBodyDynamics",         without(&FeatureFlags::groundedBodyDyn) },
				{ "ArmClearance",                 without(&FeatureFlags::armClearance) },
				{ "OffsetRootBone (Rot+XY)",      without(&FeatureFlags::offsetRoot) },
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
