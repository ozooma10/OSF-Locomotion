#include "Suites.h"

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
			bool contextualGaze = true;
			bool groundedBodyDyn = true;
			bool armClearance = true;
			bool corridorTuck = true;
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
			kAdditiveLeanAndGaze,
			kGroundedBodyDyn,
			kArmClearanceAndTuck,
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
			"12_AdditiveLeanAndGaze",
			"13_GroundedBodyDynamics",
			"14_ArmClearanceAndTuck",
			"15_AerialBodyDynamics",
			"16_FootLockIK",
			"17_LowerBodyWaistBridge",
			"18_InertializerRecord",
			"19_RigLocalStamp(66b)",
			"20_FootstepController",
		};

		struct StageCollector
		{
			std::array<std::vector<double>, static_cast<std::size_t>(E2EStage::kCount)> samples;
			bool enabled = false;

			void Reset(bool a_enable, std::size_t a_reserveFrames)
			{
				enabled = a_enable;
				for (auto& v : samples) {
					v.clear();
					if (a_enable) v.reserve(a_reserveFrames);
				}
			}

			void Record(E2EStage a_stage, std::int64_t a_dtTicks, double a_usPerTick)
			{
				if (!enabled) return;
				samples[static_cast<std::size_t>(a_stage)].push_back(static_cast<double>(a_dtTicks) * a_usPerTick);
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
			bool  corridorWalls = false;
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
			PipelineSimulator(const BenchFixture& a_fx, bool a_combatMode) :
				_fx(a_fx),
				_combatMode(a_combatMode),
				_db(a_combatMode ? a_fx.combatDb : a_fx.holsteredDb),
				_clips(a_combatMode ? a_fx.combatClips : a_fx.holsteredClips)
			{
				const int numJoints = _clips.NumJoints();
				const auto numSoa = static_cast<std::size_t>(_clips.skeleton->num_soa_joints());
				for (auto& ctx : _samplingCtxs) ctx.Resize(numJoints);
				for (auto& soa : _slotSoa) soa.resize(numSoa);
				for (auto& jw : _slotJointWeights) jw.assign(numSoa, ozz::math::simd_float4::one());
				_blendedSoa.resize(numSoa);
				_targetPose.resize(static_cast<std::size_t>(numJoints));
				_displayedPose = a_fx.poseIdle;
				_inertializer.Resize(static_cast<std::size_t>(numJoints));
				_stackInertializer.Resize(static_cast<std::size_t>(numJoints));
				_airborne.Configure(_db);
				_idleBreak.Configure(_db, 0x5A17E3C1u);
				_rigBuf = a_fx.rigLocalBuf;

				_gazeSnap.count = 4u;
				_gazeSnap.generation = 1u;
				_gazeSnap.candidates[0] = { 0x1001u, { 1.3f, 2.5f, 1.65f }, true,  false, true };
				_gazeSnap.candidates[1] = { 0x1002u, { -1.8f, 3.0f, 1.68f }, false, true,  true };
				_gazeSnap.candidates[2] = { 0x1003u, { 0.9f, 4.2f, 1.62f }, false, false, true };
				_gazeSnap.candidates[3] = { 0x1004u, { -1.0f, 1.8f, 1.70f }, false, false, true };

				Reset();
			}

			void Reset()
			{
				_mover.Reset();
				_trajectory.Reset();
				_turnPhase.Reset();
				_blendStack.Reset();
				_inertializer.Reset();
				_stackInertializer.Reset();
				_offsetRoot.Reset();
				_leanAndLook.Reset();
				_gaze.Reset();
				_groundedDyn.Reset();
				_aerialDyn.Reset();
				_armClearance.Reset();
				_corridorTuck.Reset();
				_footLock.Reset();
				_footstep.Reset();
				_airborne.Reset();

				_nowSec = 0.0;
				_lastSearchSec = -1.0;
				_lastSwitchSec = -1.0;
				_capX = 0.0f;
				_capY = 0.0f;
				_heading = 0.0f;
				_currentClip = _combatMode ? _fx.idxCombatIdle : _fx.idxIdle;
				_localTimeSec = 0.0f;
				_playRate = 1.0f;
				_hasPoseHist = false;
				_entered = false;
				_displayedPose = _fx.poseIdle;
				_inertializer.SeedDisplayed(_displayedPose);

				const auto& c0 = _db.clips[static_cast<std::size_t>(_currentClip)];
				_blendStack.PushClip(_currentClip, 0.0f, c0.isLoop, c0.DurationSec(), 1.0f, 0.15f);
			}

			void StepFrame(
				const SimFrameInput& a_in,
				const FeatureFlags&  a_flags,
				StageCollector&      a_col,
				float                a_dt = 1.0f / 60.0f)
			{
				const double usPerTick = 1.0e6 / detail::QpcFreqHz();
				auto mark = [&]() noexcept -> std::int64_t {
					return a_col.enabled ? detail::NowQpc() : 0;
				};

				_nowSec += a_dt;
				const auto& feel = _fx.feelProfile;

				// Stage 01: SmoothMover
				auto t0 = mark();
				SmoothMover::StepOutput moveOut{};
				if (_combatMode) {
					const float nativeSpd = a_in.crouch ? 2.0f : (a_in.walk ? 1.7f : 3.75f);
					moveOut = _mover.StepStrafe(a_in.moveX, a_in.moveY, nativeSpd, a_in.camYaw, a_dt, feel.mover, a_in.crouch, {});
					_heading = a_in.camYaw;
				} else {
					moveOut = _mover.Step(a_in.moveX, a_in.moveY, a_in.sprint, a_in.walk, a_in.camYaw, _heading, a_dt, feel.mover, a_in.crouch, {}, 1.0f);
					_heading = Math::Wrap2Pi(_heading + moveOut.yawVelRadS * a_dt);
				}
				_capX += moveOut.velX * a_dt;
				_capY += moveOut.velY * a_dt;
				_mover.ObserveCapsulePosition(_capX, _capY, a_dt, false);
				a_col.Record(E2EStage::kSmoothMover, mark() - t0, usPerTick);

				// Stage 02: TrajectoryHistory
				t0 = mark();
				const float preVisualHeading = _offsetRoot.VisualWorldHeading(_heading);
				QueryFeatures query{};
				if (_combatMode) {
					_trajectory.UpdateHistoryStrafe(
						_nowSec, _capX, _capY, _heading, a_in.camYaw, a_in.moveX, a_in.moveY,
						a_in.sprint, a_in.walk, query, feel.trajectory, a_in.crouch, true, 3.75f,
						_offsetRoot.VisualYawOffsetCw(), true, moveOut.velX, moveOut.velY, a_dt);
				} else {
					_trajectory.UpdateHistory(
						_nowSec, _capX, _capY, preVisualHeading, a_in.camYaw, a_in.moveX, a_in.moveY,
						a_in.sprint, a_in.walk, query, feel.trajectory, moveOut.inReversalPivot, a_in.crouch,
						moveOut.committedTurnSign, true, moveOut.velX, moveOut.velY, 1.0f, -1.0f,
						moveOut.activeTurnSign, a_dt);
				}
				query.slopeState = (!_combatMode && a_in.slopedTerrain) ? 1 : 0;
				if (_hasPoseHist) {
					query.lFootLocal[0] = _histLFoot.x; query.lFootLocal[1] = _histLFoot.y; query.lFootLocal[2] = _histLFoot.z;
					query.rFootLocal[0] = _histRFoot.x; query.rFootLocal[1] = _histRFoot.y; query.rFootLocal[2] = _histRFoot.z;
					query.lFootVel[0] = _histLFootVel.x; query.lFootVel[1] = _histLFootVel.y; query.lFootVel[2] = _histLFootVel.z;
					query.rFootVel[0] = _histRFootVel.x; query.rFootVel[1] = _histRFootVel.y; query.rFootVel[2] = _histRFootVel.z;
					query.hipsVel[0] = _histHipsVel.x; query.hipsVel[1] = _histHipsVel.y; query.hipsVel[2] = _histHipsVel.z;
				}
				a_col.Record(E2EStage::kTrajectoryHistory, mark() - t0, usPerTick);

				// Stage 03: AirborneUpdate
				t0 = mark();
				AirborneInput airIn{};
				airIn.nowSec = _nowSec;
				airIn.dt = a_dt;
				airIn.capsuleZ = a_in.capsuleZ;
				airIn.actualSpeedXY = query.actualSpeedXY;
				airIn.desiredSpeedXY = query.desiredSpeedXY;
				airIn.hasMoveIntent = query.isMoving;
				airIn.walkMode = a_in.walk;
				airIn.sprintHeld = a_in.sprint;
				airIn.isSneaking = a_in.crouch;
				airIn.inJumpState = a_in.inAir || a_in.isLanding;
				airIn.isInAir = a_in.inAir;
				airIn.isLandingGraph = a_in.isLanding;
				airIn.hasIsTouchingGround = true;
				airIn.isTouchingGround = !a_in.inAir;
				airIn.hasSyncJumpState = true;
				airIn.syncJumpState = a_in.inAir ? 2 : 0;
				airIn.hasGravityScale = true;
				airIn.nativeGravityScale = a_in.gravityG;
				airIn.hasGroundDistance = a_in.inAir || a_in.isLanding;
				airIn.groundDistanceM = a_in.groundDistM;
				airIn.hasLiveFeet3D = _hasPoseHist;
				if (_hasPoseHist) {
					airIn.liveLFootY = _histLFoot.y;
					airIn.liveRFootY = _histRFoot.y;
					airIn.liveLFootLocal[0] = _histLFoot.x; airIn.liveLFootLocal[1] = _histLFoot.y; airIn.liveLFootLocal[2] = _histLFoot.z;
					airIn.liveRFootLocal[0] = _histRFoot.x; airIn.liveRFootLocal[1] = _histRFoot.y; airIn.liveRFootLocal[2] = _histRFoot.z;
				}
				const AirborneStepResult airStep = _airborne.Update(_db, airIn, _currentClip, _localTimeSec + a_dt * _playRate);
				a_col.Record(E2EStage::kAirborneUpdate, mark() - t0, usPerTick);

				// Advance BlendStack
				_blendStack.AdvanceSlots(a_dt);
				if (const auto* prim = _blendStack.PrimarySlot()) {
					_currentClip = prim->clipIndex;
					_localTimeSec = prim->localTimeSec;
				}

				const auto& curClip = _db.clips[static_cast<std::size_t>(_currentClip)];
				const std::int32_t curLocalF = std::clamp<int>(
					static_cast<int>(std::lround(_localTimeSec * curClip.fps)),
					0, static_cast<int>(curClip.frameCount) - 1);

				// Stage 04 + 05: TrajectoryPredict + MotionMatcher::Search
				const bool cooldownClear = (_lastSwitchSec < 0.0) || ((_nowSec - _lastSwitchSec) >= (_combatMode ? 0.08 : 0.10));
				const bool periodicDue = (_lastSearchSec < 0.0) || ((_nowSec - _lastSearchSec) >= 0.035);
				const bool searchDue = a_flags.motionSearch && !airStep.ownsPose &&
				                       (a_in.forceSearch || !_entered || (cooldownClear && periodicDue));
				if (airStep.ownsPose && airStep.switchedClip && airStep.clipIndex >= 0) {
					_currentClip = airStep.clipIndex;
					const auto& nc = _db.clips[static_cast<std::size_t>(_currentClip)];
					_localTimeSec = std::clamp(airStep.entryTimeSec, 0.0f, nc.DurationSec());
					_playRate = airStep.playRate;
					_lastSwitchSec = _nowSec;
					_blendStack.PushClip(_currentClip, _localTimeSec, nc.isLoop, nc.DurationSec(), _playRate,
						a_flags.multiSlotBlend ? 0.18f : 0.04f);
				} else if (searchDue) {
					t0 = mark();
					if (_combatMode) {
						_trajectory.PredictFutureStrafe(query);
					} else {
						_trajectory.PredictFuture(query);
					}
					a_col.Record(E2EStage::kTrajectoryPredict, mark() - t0, usPerTick);

					t0 = mark();
					_lastSearchSec = _nowSec;
					const auto match = _combatMode
						? MotionMatcher::SearchStrafe(_db, query, _entered ? _currentClip : -1, _entered ? curLocalF : 0, a_in.forceSearch)
						: MotionMatcher::Search(_db, query, _entered ? _currentClip : -1, _entered ? curLocalF : 0, a_in.forceSearch);
					a_col.Record(E2EStage::kMotionMatcherSearch, mark() - t0, usPerTick);

					if (!_entered || match.switched) {
						_currentClip = static_cast<std::int32_t>(match.clipIndex);
						const auto& nc = _db.clips[match.clipIndex];
						_localTimeSec = static_cast<float>(match.localFrame) / std::max(nc.fps, 1.0f);
						_lastSwitchSec = _nowSec;
						if (!a_flags.multiSlotBlend) _blendStack.Reset();
						const float upperScale = _combatMode ? 1.0f : 1.38f;
						_blendStack.PushClip(
							_currentClip, _localTimeSec, nc.isLoop, nc.DurationSec(), 1.0f,
							a_flags.multiSlotBlend ? 0.22f : 0.04f, 0.0f, BlendCurve::kQuintic,
							a_dt * 0.5f, upperScale);
						if (_entered && _blendStack.LastEvictedWeight() >= 0.03f) {
							_stackInertializer.TriggerTransition(_displayedPose, 0.09f);
						}
					}
					_entered = true;
				}
				_entered = true;

				const auto& activeClip = _db.clips[static_cast<std::size_t>(_currentClip)];

				// Stage 06: Sample active BlendStack slots into SoA + extract features
				t0 = mark();
				ozz::animation::BlendingJob::Layer blendLayers[BlendStack::kMaxSlots]{};
				std::size_t singleSlotIdx = 0;
				std::size_t sampledCount = 0;
				struct SlotFeat { bool ok = false; float rootSpd = 0.0f; float yawRate = 0.0f; float dx = 0.0f; float dy = 0.0f; float warp = 0.0f; };
				SlotFeat slotFeat[BlendStack::kMaxSlots]{};
				float clipRootSpd = 0.0f, effRootSpd = 0.0f, effYawCcw = 0.0f;
				float contactL = 0.0f, contactR = 0.0f, disableLeans = 0.0f, wSum = 0.0f;

				auto& slots = _blendStack.MutableSlots();
				const int totalJoints = _clips.NumJoints();
				const std::size_t numSoa = static_cast<std::size_t>(_clips.skeleton->num_soa_joints());
				const bool useBlendProfile = !_combatMode && _blendStack.HasSplitUpperWeights();

				for (std::size_t s = 0; s < BlendStack::kMaxSlots; ++s) {
					const auto& sl = slots[s];
					if (!sl.active || std::max(sl.weight, sl.upperWeight) <= 1e-4f) continue;
					const auto* anim = _clips.animations[static_cast<std::size_t>(sl.clipIndex)].get();
					const float dur = anim->duration();
					ozz::animation::SamplingJob job;
					job.animation = anim;
					job.context = &_samplingCtxs[s];
					job.ratio = (dur > 1e-5f) ? std::clamp(sl.localTimeSec / dur, 0.0f, 1.0f) : 0.0f;
					job.output = ozz::make_span(_slotSoa[s]);
					if (!job.Run()) continue;

					blendLayers[sampledCount].transform = ozz::make_span(_slotSoa[s]);
					if (useBlendProfile) {
						const float wLow = std::max(0.0f, sl.weight);
						const float wUp = std::max(0.0f, sl.upperWeight);
						const float wMid = 0.5f * (wLow + wUp);
						auto& jw = _slotJointWeights[s];
						for (std::size_t soaI = 0; soaI < numSoa; ++soaI) {
							float lanes[4]{ wLow, wLow, wLow, wLow };
							for (std::size_t lane = 0; lane < 4; ++lane) {
								const int j = static_cast<int>(soaI * 4 + lane);
								if (j < totalJoints) {
									const std::uint8_t tier = _fx.ozzJointBlendTier[static_cast<std::size_t>(j)];
									lanes[lane] = (tier == 2u) ? wUp : ((tier == 1u) ? wMid : wLow);
								}
							}
							jw[soaI] = ozz::math::simd_float4::Load(lanes[0], lanes[1], lanes[2], lanes[3]);
						}
						blendLayers[sampledCount].weight = 1.0f;
						blendLayers[sampledCount].joint_weights = ozz::make_span(jw);
					} else {
						blendLayers[sampledCount].weight = sl.weight;
						blendLayers[sampledCount].joint_weights = {};
					}
					singleSlotIdx = s;
					++sampledCount;

					const auto& sc = _db.clips[static_cast<std::size_t>(sl.clipIndex)];
					const float ef = sl.localTimeSec * sc.fps;
					const auto sf0 = static_cast<std::uint32_t>(std::clamp<int>(static_cast<int>(std::floor(ef)), 0, static_cast<int>(sc.frameCount) - 1));
					const std::uint32_t sf1 = sc.isLoop ? ((sf0 + 1u) % sc.frameCount) : std::min<std::uint32_t>(sf0 + 1u, sc.frameCount - 1u);
					const float frac = std::clamp(ef - static_cast<float>(sf0), 0.0f, 1.0f);
					const auto& m0 = _db.frames[sc.startFrameIndex + sf0];
					const auto& m1 = _db.frames[sc.startFrameIndex + sf1];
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
				a_col.Record(E2EStage::kOzzSampleSlots, mark() - t0, usPerTick);
				if (sampledCount == 0) return;

				// Stage 07: TurnPhaseMatcher + Per-Slot Dynamic PlayRate
				t0 = mark();
				const bool hasMove = Math::FastHypot(a_in.moveX, a_in.moveY) > 0.08f;
				const float desYaw = hasMove ? Math::Wrap2Pi(a_in.camYaw + std::atan2(a_in.moveX, a_in.moveY)) : preVisualHeading;
				const float remTurnCw = Math::WrapPi(desYaw - preVisualHeading);
				const auto turnOut = _turnPhase.Update(_db, _currentClip, activeClip, _localTimeSec, 54u,
					query.smoothedSpeedXY, 0.8f, remTurnCw, a_dt, {});
				for (std::size_t s = 0; s < BlendStack::kMaxSlots; ++s) {
					if (!slotFeat[s].ok) continue;
					const auto& sc = _db.clips[static_cast<std::size_t>(slots[s].clipIndex)];
					const float rate = MotionMatcher::ComputeGroundedPlayRate(
						query.actualSpeedXY, slotFeat[s].rootSpd, 1.0f, _combatMode,
						sc.isStart, sc.isLoop, hasMove, 0.9f, !slots[s].isPrimary, sc.isStop, false, false);
					_blendStack.UpdateSlotPlayRate(s, rate, a_dt, 0.08f);
					if (slots[s].isPrimary) _playRate = slots[s].playRate;
					effRootSpd += slotFeat[s].rootSpd * slots[s].playRate * slots[s].weight;
					effYawCcw += slotFeat[s].yawRate * slots[s].playRate * slots[s].weight;
				}
				if (wSum > 1e-4f) {
					const float invW = 1.0f / wSum;
					clipRootSpd *= invW; effRootSpd *= invW; effYawCcw *= invW;
					contactL *= invW; contactR *= invW; disableLeans *= invW;
				}
				DoNotOptimize(turnOut.playRate);
				a_col.Record(E2EStage::kTurnPhaseAndPlayRate, mark() - t0, usPerTick);

				// Stage 08: OffsetRootBone update + Per-Slot OrientationWarping in SoA
				t0 = mark();
				float offsetRootCw = 0.0f;
				if (a_flags.offsetRoot) {
					offsetRootCw = _offsetRoot.Update(
						_heading, effYawCcw, 1.0f,
						(moveOut.inReversalPivot || activeClip.isTurn || activeClip.isStart)
							? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
						moveOut.inReversalPivot, a_dt, feel.offsetRoot,
						activeClip.gait == ClipGait::kIdle || activeClip.isStop, 0.25f);
				}
				const float postVisualHeading = _offsetRoot.VisualWorldHeading(_heading);
				if (a_flags.orientWarp) {
					OrientationWarper::Config oCfg{};
					if (_combatMode) oCfg.maxWarpRad = 0.26f;
					for (std::size_t s = 0; s < BlendStack::kMaxSlots; ++s) {
						if (!slotFeat[s].ok) continue;
						const float wCw = OrientationWarper::StepWarpAngle(
							slots[s].orientWarpCw, _trajectory.SmoothedVelX(), _trajectory.SmoothedVelY(),
							postVisualHeading, slotFeat[s].dx, slotFeat[s].dy,
							std::clamp(slotFeat[s].warp, 0.0f, 1.0f), a_dt, oCfg);
						if (std::abs(wCw) >= 1e-4f) {
							ApplyOrientationWarpToSoa(_slotSoa[s], totalJoints, _fx.spineChain, wCw);
						}
					}
				}
				a_col.Record(E2EStage::kOffsetRootAndOrientWarp, mark() - t0, usPerTick);

				// Stage 09: ozz::BlendingJob + UnpackSoaToAoS
				t0 = mark();
				auto unpackInto = [&](std::vector<InertialPoseJoint>& a_dst) {
					if (sampledCount == 1) {
						UnpackSoaToAoS(_slotSoa[singleSlotIdx], totalJoints, a_dst);
						return;
					}
					ozz::animation::BlendingJob bj;
					bj.threshold = 0.01f;
					bj.layers = ozz::span<const ozz::animation::BlendingJob::Layer>(blendLayers, sampledCount);
					bj.rest_pose = _clips.skeleton->joint_rest_poses();
					bj.output = ozz::make_span(_blendedSoa);
					if (bj.Run()) {
						UnpackSoaToAoS(_blendedSoa, totalJoints, a_dst);
					} else {
						UnpackSoaToAoS(_slotSoa[singleSlotIdx], totalJoints, a_dst);
					}
				};
				const bool anyInert = _inertializer.IsActive() || _stackInertializer.IsActive();
				if (anyInert) {
					unpackInto(_targetPose);
				} else {
					unpackInto(_displayedPose);
				}
				a_col.Record(E2EStage::kOzzBlendAndUnpack, mark() - t0, usPerTick);

				// Stage 10: Inertializer Update
				if (anyInert) {
					t0 = mark();
					if (_inertializer.IsActive()) {
						_inertializer.Update(_targetPose, a_dt, _displayedPose, false);
						_stackInertializer.Reset();
					} else {
						_stackInertializer.Update(_targetPose, a_dt, _displayedPose, false);
					}
					a_col.Record(E2EStage::kInertializerUpdate, mark() - t0, usPerTick);
				}

				if (a_flags.inertializerHistory) {
					t0 = mark();
					const auto& preIdx = _combatMode ? _fx.lowerAndWaistOzzIndices : _fx.drivenOzzIndices;
					_stackInertializer.RecordFinalDisplayedPose(_displayedPose, a_dt, preIdx.data(), preIdx.size());
					a_col.Record(E2EStage::kStackInertializerRecord, mark() - t0, usPerTick);
				}

				// Stage 11: PoseHistory FK
				t0 = mark();
				const LegFkSnapshot hL = ComputeLegFk(_displayedPose, _fx.leftLegChain);
				const LegFkSnapshot hR = ComputeLegFk(_displayedPose, _fx.rightLegChain);
				if (_hasPoseHist) {
					const float invDt = 1.0f / a_dt;
					_histLFootVel = { (hL.footPos.x - _histLFoot.x) * invDt, (hL.footPos.y - _histLFoot.y) * invDt, (hL.footPos.z - _histLFoot.z) * invDt };
					_histRFootVel = { (hR.footPos.x - _histRFoot.x) * invDt, (hR.footPos.y - _histRFoot.y) * invDt, (hR.footPos.z - _histRFoot.z) * invDt };
					_histHipsVel = { (hL.hipsPos.x - _histHips.x) * invDt, (hL.hipsPos.y - _histHips.y) * invDt, (hL.hipsPos.z - _histHips.z) * invDt };
				}
				_histLFoot = hL.footPos;
				_histRFoot = hR.footPos;
				_histHips = hL.hipsPos;
				_hasPoseHist = true;
				a_col.Record(E2EStage::kPoseHistoryFk, mark() - t0, usPerTick);

				// Apply OffsetRootBone rot + translation
				if (a_flags.offsetRoot) {
					_offsetRoot.ApplyToPose(_displayedPose, static_cast<int>(_fx.comOzzIndex));
					const float offPosM = _offsetRoot.UpdateTranslation(
						_capX, _capY, effRootSpd, 1.0f,
						(moveOut.inReversalPivot || activeClip.isTurn || activeClip.isStart)
							? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
						moveOut.inReversalPivot, a_dt, feel.offsetRoot,
						activeClip.gait == ClipGait::kIdle || activeClip.isStop);
					if (offPosM > 1e-4f) {
						_offsetRoot.ApplyTranslationToPose(_displayedPose, static_cast<int>(_fx.comOzzIndex), _heading);
					}
				}

				// Stage 12: AdditiveLeanAndLook + ContextualGaze (holstered full-body)
				if (!_combatMode && (a_flags.leanAndAimOffset || a_flags.contextualGaze)) {
					t0 = mark();
					ContextualGazeController::Output gazeOut{};
					if (a_flags.contextualGaze) {
						ContextualGazeController::Input gIn{};
						gIn.enabled = !a_in.inAir;
						gIn.grounded = !a_in.inAir;
						gIn.isCrouching = a_in.crouch;
						gIn.hasMoveInput = hasMove;
						gIn.capsuleWorld[0] = _capX;
						gIn.capsuleWorld[1] = _capY;
						gIn.capsuleWorld[2] = a_in.capsuleZ;
						gIn.visualWorldHeading = postVisualHeading;
						gIn.camWorldYaw = a_in.camYaw;
						gIn.camPitchRad = a_in.camPitch;
						gIn.desiredWorldYaw = desYaw;
						gIn.speedXY = query.actualSpeedXY;
						gazeOut = _gaze.Update(gIn, _gazeSnap, a_dt);
					}
					if (a_flags.leanAndAimOffset) {
						_leanAndLook.UpdateAndApply(
							_displayedPose, _fx.upperBodyChain, postVisualHeading,
							_trajectory.SmoothedVelX(), _trajectory.SmoothedVelY(),
							a_in.camYaw, a_in.camPitch, desYaw, hasMove, a_dt, feel.leanAndLook,
							_fx.leanLib.IsReady() ? &_fx.leanLib : nullptr,
							std::clamp(1.0f - disableLeans, 0.0f, 1.0f),
							_fx.aimOffsetLib.IsReady() ? &_fx.aimOffsetLib : nullptr,
							a_in.crouch, a_in.inAir ? 0.45f : 1.0f,
							gazeOut.active, gazeOut.yawDeg, gazeOut.pitchDeg, gazeOut.blendWeight);
					}
					a_col.Record(E2EStage::kAdditiveLeanAndGaze, mark() - t0, usPerTick);
				}

				// Stage 13: GroundedBodyDynamics
				if (a_flags.groundedBodyDyn) {
					t0 = mark();
					GroundedBodyDynamicsInput gIn{};
					gIn.dt = a_dt;
					gIn.groundedActive = !_combatMode && !a_in.inAir;
					gIn.airbornePose = a_in.inAir;
					gIn.isLandingPose = a_in.isLanding;
					gIn.justTouchedDown = airStep.justTouchedDown;
					gIn.isHeavyLanding = airStep.isHeavyLanding;
					gIn.landingImpactSpeedMps = airStep.peakImpactSpeedMps;
					gIn.speedXY = query.actualSpeedXY;
					gIn.velX = _trajectory.SmoothedVelX();
					gIn.velY = _trajectory.SmoothedVelY();
					gIn.visualWorldHeadingRad = postVisualHeading;
					gIn.offsetRootYawCw = offsetRootCw;
					gIn.isSprinting = a_in.sprint;
					gIn.isSneaking = a_in.crouch;
					gIn.wearingSpacesuit = a_in.spacesuit;
					gIn.effectiveGravityG = a_in.gravityG;
					gIn.travelSlopeRad = a_in.slopeRad;
					gIn.hasGroundNormal = a_in.slopedTerrain;
					gIn.groundNormalWorld[0] = a_in.slopedTerrain ? 0.14f : 0.0f;
					gIn.groundNormalWorld[1] = a_in.slopedTerrain ? -0.22f : 0.0f;
					gIn.groundNormalWorld[2] = a_in.slopedTerrain ? 0.965f : 1.0f;
					gIn.contactL = contactL;
					gIn.contactR = contactR;
					const auto gOut = _groundedDyn.Update(gIn, feel.bodyDynamics);
					if (!_combatMode && gOut.IsNonZero()) {
						GroundedBodyDynamicsController::ApplyToPose(_displayedPose, _fx.groundedBodyChain, gOut, false, feel.bodyDynamics);
					}
					a_col.Record(E2EStage::kGroundedBodyDyn, mark() - t0, usPerTick);
				}

				// Stage 14: ArmClearance + CorridorShoulderTuck
				if (!_combatMode && (a_flags.armClearance || a_flags.corridorTuck)) {
					t0 = mark();
					if (a_flags.armClearance) {
						ArmClearanceController::Config armCfg{};
						armCfg.userAbductDeg = feel.armCarriageDeg;
						_armClearance.UpdateAndApply(_displayedPose, _fx.armClearanceChain, a_in.spacesuit, a_dt, armCfg);
					}
					if (a_flags.corridorTuck) {
						if (a_in.corridorWalls && _corridorTuck.ShouldProbe(_nowSec, query.actualSpeedXY, postVisualHeading, feel.corridorTuck)) {
							const auto rays = CorridorShoulderTuckController::BuildWhiskerRays(
								{ _capX, _capY, a_in.capsuleZ }, postVisualHeading, a_in.crouch, feel.corridorTuck);
							const CorridorRaySample sL{ true, 0.36f, { -1.0f, 0.0f, 0.0f } };
							const CorridorRaySample sR{ true, 0.44f, { 1.0f, 0.0f, 0.0f } };
							_corridorTuck.IngestProbeSample(_nowSec, postVisualHeading, rays, sL, sR, a_in.spacesuit, feel.corridorTuck);
						} else if (!a_in.corridorWalls) {
							_corridorTuck.ClearTargets();
						}
						const auto tuckSt = _corridorTuck.Update(a_dt, query.actualSpeedXY, a_in.crouch, a_in.inAir ? 0.0f : 1.0f, feel.corridorTuck);
						if (tuckSt.IsNonZero()) {
							CorridorShoulderTuckController::ApplyToPose(_displayedPose, _fx.corridorTuckChain, tuckSt, a_in.spacesuit, false, feel.corridorTuck);
						}
					}
					a_col.Record(E2EStage::kArmClearanceAndTuck, mark() - t0, usPerTick);
				}

				// Stage 15: AerialBodyDynamics
				t0 = mark();
				AerialDynamicsInput aIn{};
				aIn.mode = a_in.inAir ? AerialDynamicsMode::kFreefall : AerialDynamicsMode::kOff;
				aIn.dt = a_dt;
				aIn.headingRad = _combatMode ? _heading : postVisualHeading;
				aIn.cameraYawRad = a_in.camYaw;
				aIn.cameraPitchRad = a_in.camPitch;
				aIn.velX = _trajectory.SmoothedVelX();
				aIn.velY = _trajectory.SmoothedVelY();
				aIn.velZ = airStep.verticalVelMps;
				aIn.gravityScaleG = a_in.gravityG;
				aIn.combatLowerOnly = _combatMode;
				aIn.wearingSpacesuit = a_in.spacesuit;
				const auto aOut = _aerialDyn.Update(aIn);
				if (aOut.IsNonZero()) {
					AerialBodyDynamicsController::ApplyToPose(_displayedPose, _fx.aerialChain, aOut, _combatMode, false, a_in.inAir, false);
				}
				a_col.Record(E2EStage::kAerialBodyDyn, mark() - t0, usPerTick);

				// Stage 16: FootLockIK (Stride Warp + Terrain + 2-Bone IK + PelvisDynamics + Toes)
				if (a_flags.footLockIK) {
					t0 = mark();
					Transform actorW{};
					actorW.pos = { _capX, _capY, a_in.capsuleZ };
					const float ch = std::cos(_heading);
					const float sh = std::sin(_heading);
					actorW.row0 = { ch, -sh, 0.0f };
					actorW.row1 = { sh, ch, 0.0f };
					actorW.row2 = { 0.0f, 0.0f, 1.0f };
					if (a_in.inAir) {
						_footLock.ApplyAirborneRelease(_displayedPose, _fx.leftLegChain, _fx.rightLegChain, actorW, a_dt);
					} else {
						if (_combatMode && a_in.crouch) {
							(void)ApplyCombatCrouchComHeightLift(_displayedPose, _fx.leftLegChain, _fx.rightLegChain, 0.80f, 1.0f);
						}
						const LegFkSnapshot preL = ComputeLegFk(_displayedPose, _fx.leftLegChain);
						const LegFkSnapshot preR = ComputeLegFk(_displayedPose, _fx.rightLegChain);
						TerrainInput terr{};
						if (a_in.slopedTerrain) {
							terr.left = { true, 0.06f, { 0.12f, -0.25f, 0.961f } };
							terr.right = { true, -0.07f, { 0.12f, -0.25f, 0.961f } };
						}
						PelvisDynamicsInput pDyn{};
						pDyn.enabled = true;
						pDyn.gravityScaleG = a_in.gravityG;
						pDyn.justTouchedDown = airStep.justTouchedDown;
						pDyn.isLandingPose = a_in.isLanding;
						pDyn.impactSpeedMps = airStep.peakImpactSpeedMps;
						pDyn.isHeavyLanding = airStep.isHeavyLanding;
						pDyn.inReversalBrake = moveOut.inReversalPivot;
						pDyn.isStopping = activeClip.isStop;
						pDyn.isCrouching = a_in.crouch;
						pDyn.isCombatLowerOnly = _combatMode;
						pDyn.wearingSpacesuit = a_in.spacesuit;
						FootLockController::Config ikCfg{};
						ikCfg.isCrouching = a_in.crouch;
						ikCfg.clampAnkleFloor = a_in.isLanding;
						(void)_footLock.Apply(
							_displayedPose, _fx.leftLegChain, _fx.rightLegChain, actorW,
							contactL, contactR, query.actualSpeedXY, effRootSpd, a_dt,
							ikCfg, { std::sin(offsetRootCw), std::cos(offsetRootCw), 0.0f },
							terr, &preL, &preR, pDyn);
					}
					a_col.Record(E2EStage::kFootLockIK, mark() - t0, usPerTick);
				}

				// Stage 17: Combat Lower-Body 4-bone Waist Bridge
				if (_combatMode) {
					t0 = mark();
					ApplyUpperBodyPreservation(_displayedPose, _fx.poseVanillaLive, _fx.waistBridge, 0.30f);
					a_col.Record(E2EStage::kWaistBridge, mark() - t0, usPerTick);
				}

				// Stage 18: Inertializer RecordFinalDisplayedPose
				if (a_flags.inertializerHistory) {
					t0 = mark();
					const auto& recIdx = _combatMode ? _fx.lowerAndWaistOzzIndices : _fx.drivenOzzIndices;
					_inertializer.RecordFinalDisplayedPose(_displayedPose, a_dt, recIdx.data(), recIdx.size());
					a_col.Record(E2EStage::kInertializerRecord, mark() - t0, usPerTick);
				}

				// Stage 19: StampDisplayedPose (write QuatToMatrix3x3 to simulated rig->local buffer)
				if (a_flags.rigStamp) {
					t0 = mark();
					const auto& stampIdx = _combatMode ? _fx.lowerAndWaistOzzIndices : _fx.drivenOzzIndices;
					for (std::uint16_t idx : stampIdx) {
						float* slot = _rigBuf.data() + static_cast<std::size_t>(idx) * 16u;
						QuatToMatrix3x3(_displayedPose[idx].rot, slot);
						if (idx == _fx.comOzzIndex) {
							slot[12] = _displayedPose[idx].pos[0];
							slot[13] = _displayedPose[idx].pos[1];
							slot[14] = _displayedPose[idx].pos[2];
						}
					}
					a_col.Record(E2EStage::kRigStamp, mark() - t0, usPerTick);
				}

				// Stage 20: FootstepController
				t0 = mark();
				const auto stepKind = _footstep.Update(
					contactL, contactR, query.actualSpeedXY, a_dt,
					a_in.crouch, a_in.sprint, activeClip.isStart || activeClip.isStop || activeClip.isTurn,
					activeClip.gait == ClipGait::kIdle);
				DoNotOptimize(static_cast<int>(stepKind));
				a_col.Record(E2EStage::kFootstepDetect, mark() - t0, usPerTick);
			}

		private:
			const BenchFixture&                _fx;
			bool                               _combatMode;
			const Matching::MotionDatabase&    _db;
			const Animation::ClipLibrary&      _clips;

			std::array<ozz::animation::SamplingJob::Context, BlendStack::kMaxSlots> _samplingCtxs;
			std::array<std::vector<ozz::math::SoaTransform>, BlendStack::kMaxSlots> _slotSoa;
			std::array<std::vector<ozz::math::SimdFloat4>, BlendStack::kMaxSlots>   _slotJointWeights;
			std::vector<ozz::math::SoaTransform>   _blendedSoa;
			std::vector<InertialPoseJoint>         _targetPose;
			std::vector<InertialPoseJoint>         _displayedPose;
			std::vector<float>                     _rigBuf;

			SmoothMover                    _mover;
			TrajectoryPredictor            _trajectory;
			TurnPhaseMatcher               _turnPhase;
			IdleBreakScheduler             _idleBreak;
			BlendStack                     _blendStack;
			Inertializer                   _inertializer;
			Inertializer                   _stackInertializer;
			OffsetRootBoneController       _offsetRoot;
			AdditiveLeanAndLookController  _leanAndLook;
			ContextualGazeController       _gaze;
			GazePoiSnapshot                _gazeSnap{};
			GroundedBodyDynamicsController _groundedDyn;
			AerialBodyDynamicsController   _aerialDyn;
			ArmClearanceController         _armClearance;
			CorridorShoulderTuckController _corridorTuck;
			FootLockController             _footLock;
			FootstepController             _footstep;
			AirborneController             _airborne;

			double       _nowSec = 0.0;
			double       _lastSearchSec = -1.0;
			double       _lastSwitchSec = -1.0;
			float        _capX = 0.0f;
			float        _capY = 0.0f;
			float        _heading = 0.0f;
			std::int32_t _currentClip = 0;
			float        _localTimeSec = 0.0f;
			float        _playRate = 1.0f;
			bool         _hasPoseHist = false;
			bool         _entered = false;
			Vec3         _histLFoot{};
			Vec3         _histRFoot{};
			Vec3         _histHips{};
			Vec3         _histLFootVel{};
			Vec3         _histRFootVel{};
			Vec3         _histHipsVel{};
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
					// S-curve + corridor walls
					s.moveY = 1.0f;
					cam = Math::Wrap2Pi(cam + std::sin(static_cast<float>(f - 120) * 0.08f) * 0.045f);
					s.camYaw = cam;
					s.corridorWalls = true;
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
					// Crouch walk + corridor
					s.moveY = 1.0f;
					s.moveX = 0.35f;
					s.crouch = true;
					s.corridorWalls = true;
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
			BenchRunner&               a_runner,
			const char*                a_workloadName,
			std::uint32_t              a_totalFrames,
			StageCollector&            a_col)
		{
			double grandTotalUs = 0.0;
			for (auto& v : a_col.samples) {
				for (double x : v) grandTotalUs += x;
			}
			const double meanFrameUs = grandTotalUs / static_cast<double>(std::max<std::uint32_t>(1u, a_totalFrames));
			const double budgetUs = a_runner.Options().budgetUs;

			std::printf("\n  --- Per-Stage Breakdown: %s (%u frames, sum = %.2f us/frame = %.1f%% of %.0f us budget) ---\n",
				a_workloadName, a_totalFrames, meanFrameUs, (meanFrameUs / budgetUs) * 100.0, budgetUs);
			std::printf("  %-28s %6s %10s %10s %10s %10s %10s %8s\n",
				"Stage", "Calls", "Mean/Fr", "Mean/Call", "p95/Call", "p99/Call", "Max/Call", "Share%");
			std::printf("  ----------------------------------------------------------------------------------------------------------\n");

			std::vector<PipelineStageSummary> rows;
			rows.reserve(static_cast<std::size_t>(E2EStage::kCount));
			for (std::size_t i = 0; i < static_cast<std::size_t>(E2EStage::kCount); ++i) {
				auto& v = a_col.samples[i];
				if (v.empty()) continue;
				std::sort(v.begin(), v.end());
				double sum = 0.0;
				for (double x : v) sum += x;
				PipelineStageSummary s{};
				s.workload = a_workloadName;
				s.stage = kStageNames[i];
				s.calls = static_cast<std::uint32_t>(v.size());
				s.totalFrames = a_totalFrames;
				s.totalUs = sum;
				s.meanPerFrameUs = sum / static_cast<double>(a_totalFrames);
				s.meanPerCallUs = sum / static_cast<double>(v.size());
				s.p50CallUs = detail::Percentile(v, 0.50);
				s.p95CallUs = detail::Percentile(v, 0.95);
				s.p99CallUs = detail::Percentile(v, 0.99);
				s.maxCallUs = v.back();
				s.pctOfTotal = (grandTotalUs > 1e-6) ? (sum / grandTotalUs) * 100.0 : 0.0;
				rows.push_back(s);
			}

			// Sort descending by meanPerFrameUs so top bottlenecks jump off the screen!
			std::sort(rows.begin(), rows.end(), [](const PipelineStageSummary& a, const PipelineStageSummary& b) {
				return a.meanPerFrameUs > b.meanPerFrameUs;
			});
			for (const auto& s : rows) {
				std::printf("  %-28s %6u %9.3fus %9.3fus %9.3fus %9.3fus %9.3fus %7.1f%%\n",
					s.stage.c_str(), s.calls, s.meanPerFrameUs, s.meanPerCallUs,
					s.p95CallUs, s.p99CallUs, s.maxCallUs, s.pctOfTotal);
			}
			a_runner.AddPipelineStages(std::move(rows));
		}
	}

	// =========================================================================
	// Suite 10: End-to-End Full Frame Pipeline Simulation & Feature Ablation
	// =========================================================================
	void RunSuitePipelineE2E(BenchRunner& a_runner, const BenchFixture& a_fx)
	{
		if (!a_runner.ShouldRunSuite("pipeline_e2e")) return;
		a_runner.BeginSuite("pipeline_e2e", "Full LocomotionDriver PreComposeUpdate E2E Scenarios, Stage Breakdown & Feature Ablation");

		StageCollector noStageCol{};
		const FeatureFlags allOn{};

		// 1. Single-frame E2E scenarios (direct per-call timing -> true p95/p99/max!)
		{
			PipelineSimulator sim(a_fx, false);
			SimFrameInput runIn{};
			runIn.moveY = 1.0f;
			runIn.slopedTerrain = true;
			runIn.corridorWalls = true;
			runIn.spacesuit = true;
			for (int i = 0; i < 40; ++i) sim.StepFrame(runIn, allOn, noStageCol);

			FeatureFlags noSearch = allOn;
			noSearch.motionSearch = false;
			a_runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Holstered_Run_NoSearchFrame",
				[&]() {
					sim.StepFrame(runIn, noSearch, noStageCol);
				},
				20, 240, 1.0, "frame", "non-search frame (full features)");

			runIn.forceSearch = true;
			a_runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Holstered_Run_SearchFrame",
				[&]() {
					sim.StepFrame(runIn, allOn, noStageCol);
				},
				20, 240, 1.0, "frame", "search-due frame (holstered 170c)");

			SimFrameInput revIn = runIn;
			revIn.moveY = -1.0f;
			revIn.forceSearch = true;
			a_runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Holstered_180Reversal_WorstCase",
				[&]() {
					revIn.moveY = -revIn.moveY;
					sim.StepFrame(revIn, allOn, noStageCol);
				},
				15, 180, 1.0, "frame", "reversal+search+multi-slot+IK+tuck");
		}

		{
			PipelineSimulator simC(a_fx, true);
			SimFrameInput cIn{};
			cIn.moveX = -1.0f;
			cIn.slopedTerrain = true;
			for (int i = 0; i < 40; ++i) simC.StepFrame(cIn, allOn, noStageCol);

			FeatureFlags noSearch = allOn;
			noSearch.motionSearch = false;
			a_runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Combat_Strafe_NoSearchFrame",
				[&]() {
					simC.StepFrame(cIn, noSearch, noStageCol);
				},
				20, 240, 1.0, "frame", "combat lower-body + waist bridge");

			cIn.forceSearch = true;
			a_runner.MeasurePerCall(
				"pipeline_e2e", "E2E_Combat_Strafe_SearchFrame",
				[&]() {
					cIn.moveX = -cIn.moveX;
					simC.StepFrame(cIn, allOn, noStageCol);
				},
				15, 180, 1.0, "frame", "search-due (combat 296 clips!)");
		}

		if (a_runner.Options().listOnly) return;

		// Only run the multi-frame breakdown & ablation when pipeline_e2e isn't filtered down to one subcase
		if (!a_runner.Options().filter.empty()) return;

		// 2. Per-Stage Breakdown on 600-frame Holstered 10s Gameplay Script
		const auto hScript = BuildHolsteredScript600();
		{
			PipelineSimulator sim(a_fx, false);
			StageCollector col{};
			// Warmup pass
			for (const auto& f : hScript) sim.StepFrame(f, allOn, col);

			sim.Reset();
			col.Reset(true, hScript.size());
			for (const auto& f : hScript) sim.StepFrame(f, allOn, col);
			PrintAndStoreStageBreakdown(a_runner, "Holstered_600f_10s", static_cast<std::uint32_t>(hScript.size()), col);
		}

		// 3. Per-Stage Breakdown on 360-frame Combat Lower-Body 6s Script
		const auto cScript = BuildCombatScript360();
		{
			PipelineSimulator simC(a_fx, true);
			StageCollector col{};
			for (const auto& f : cScript) simC.StepFrame(f, allOn, col);

			simC.Reset();
			col.Reset(true, cScript.size());
			for (const auto& f : cScript) simC.StepFrame(f, allOn, col);
			PrintAndStoreStageBreakdown(a_runner, "Combat_360f_6s", static_cast<std::uint32_t>(cScript.size()), col);
		}

		// 4. Feature Toggle Ablation Matrix (zero per-stage timer overhead: pure whole-frame QPC!)
		{
			const double usPerTick = 1.0e6 / detail::QpcFreqHz();
			const std::size_t passes = a_runner.Options().quick ? 1u : 3u;

			auto runAblationWorkload = [&](const FeatureFlags& a_flags, double& a_meanUs, double& a_p95Us, double& a_p99Us) {
				PipelineSimulator sim(a_fx, false);
				StageCollector off{};
				// Warmup
				for (const auto& f : hScript) sim.StepFrame(f, a_flags, off);

				std::vector<double> frameUs;
				frameUs.reserve(hScript.size() * passes);
				for (std::size_t p = 0; p < passes; ++p) {
					sim.Reset();
					for (const auto& f : hScript) {
						const auto t0 = detail::NowQpc();
						sim.StepFrame(f, a_flags, off);
						const auto t1 = detail::NowQpc();
						frameUs.push_back(static_cast<double>(t1 - t0) * usPerTick);
					}
				}
				std::sort(frameUs.begin(), frameUs.end());
				double sum = 0.0;
				for (double x : frameUs) sum += x;
				a_meanUs = sum / static_cast<double>(frameUs.size());
				a_p95Us = detail::Percentile(frameUs, 0.95);
				a_p99Us = detail::Percentile(frameUs, 0.99);
			};

			double baseMean = 0.0, baseP95 = 0.0, baseP99 = 0.0;
			runAblationWorkload(allOn, baseMean, baseP95, baseP99);

			struct ToggleCase
			{
				const char*  label;
				FeatureFlags flags;
			};
			auto without = [&](auto a_memberPtr) {
				FeatureFlags f = allOn;
				f.*a_memberPtr = false;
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
				{ "CorridorShoulderTuck",         without(&FeatureFlags::corridorTuck) },
				{ "ArmClearance",                 without(&FeatureFlags::armClearance) },
				{ "ContextualGaze (4 POIs)",      without(&FeatureFlags::contextualGaze) },
				{ "OffsetRootBone (Rot+XY)",      without(&FeatureFlags::offsetRoot) },
			};

			std::vector<AblationEntry> entries;
			entries.push_back({ "BASELINE (All Features ON)", baseMean, baseP95, baseP99, 0.0, 0.0 });

			std::vector<AblationEntry> deltas;
			for (const auto& tc : cases) {
				double m = 0.0, p95 = 0.0, p99 = 0.0;
				runAblationWorkload(tc.flags, m, p95, p99);
				const double delta = baseMean - m;
				const double pct = (baseMean > 1e-6) ? (delta / baseMean) * 100.0 : 0.0;
				deltas.push_back({ tc.label, m, p95, p99, delta, pct });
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
			a_runner.AddAblationEntries(std::move(entries));
		}
	}
}
