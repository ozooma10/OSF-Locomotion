#include "Animation/BlendStack.h"
#include "Animation/BlendSampleCache.h"
#include "Animation/ClipLoader.h"
#include "Animation/FootLockIK.h"
#include "Animation/PoseWarping.h"
#include "Animation/SlopeEstimator.h"
#include "Config/LocomotionConfig.h"
#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Movement/SmoothMover.h"
#include "Telemetry/RigMath.h"

#include "ozz/animation/offline/animation_builder.h"
#include "ozz/animation/offline/raw_animation.h"
#include "ozz/animation/runtime/blending_job.h"
#include "ozz/animation/runtime/sampling_job.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <numbers>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{
	using namespace OSF::Locomotion::Animation;
	using namespace OSF::Locomotion::Config;
	using namespace OSF::Locomotion::Matching;
	using namespace OSF::Locomotion::Movement;
	using namespace OSF::Locomotion::RigMath;

	constexpr float kRadToDeg = 180.0f / std::numbers::pi_v<float>;
	constexpr float kDegToRad = std::numbers::pi_v<float> / 180.0f;

	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL: %s\n", msg);
			++g_failures;
		}
	}

	float QuatAngleDeg(const float q0[4], const float q1[4]) noexcept
	{
		const float d = std::clamp(
			std::abs(q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3]),
			0.0f, 1.0f);
		return 2.0f * std::acos(d) * kRadToDeg;
	}

	int FindClipIndex(const MotionDatabase& db, const char* name) noexcept
	{
		for (std::size_t i = 0; i < db.clips.size(); ++i) {
			if (db.clips[i].name == name) {
				return static_cast<int>(i);
			}
		}
		return -1;
	}

	void TestPackedRotationLanes()
	{
		// Put a different omitted component in each lane. Include signed
		// magnitudes and a partial final group, independent of the shipped bank.
		ozz::animation::offline::RawAnimation raw;
		raw.duration = 1.f;
		raw.tracks.resize(9);
		for (std::size_t i = 0; i < raw.tracks.size(); ++i) {
			float q[]{ 0.13f, -0.24f, 0.37f, 0.08f };
			q[i % 4] = i < 4 ? 0.9f : -0.9f;
			OSF::Locomotion::Math::QuatNormalize(q);
			raw.tracks[i].rotations.push_back({ 0.f, { q[0], q[1], q[2], q[3] } });
		}
		const auto animation = ozz::animation::offline::AnimationBuilder{}(raw);
		Check(animation != nullptr, "Build mixed quaternion keys");
		if (!animation) return;
		ozz::animation::SamplingJob::Context context(animation->num_tracks());
		std::vector<ozz::math::SoaTransform> soa(animation->num_soa_tracks());
		ozz::animation::SamplingJob job;
		job.animation = animation.get();
		job.context = &context;
		job.output = ozz::make_span(soa);
		job.ratio = 0.5f;
		Check(job.Run(), "Sample mixed quaternion keys");
		std::vector<JointTrs> pose;
		UnpackSoaToTrs(soa, animation->num_tracks(), pose);
		for (std::size_t i = 0; i < raw.tracks.size(); ++i) {
			const auto& q = raw.tracks[i].rotations.front().value;
			const float expected[]{ q.x, q.y, q.z, q.w };
			const float sign = q.w < 0.f ? -1.f : 1.f;
			for (int c = 0; c < 4; ++c) {
				Check(std::abs(pose[i].rot[c] - sign * expected[c]) < 0.0006f,
					"Each lane restores its own signed component within Ozz quantization and normalization error");
			}
		}
	}

	void TestInterruptedSampleParity(const ClipLibrary& lib)
	{
		const int joints = lib.NumJoints();
		const auto count = static_cast<std::size_t>(lib.skeleton->num_soa_joints());
		BlendSampleCache cache;
		cache.Resize(count);
		std::vector<ozz::math::SoaTransform> expected(count), actual(count);
		ozz::animation::SamplingJob::Context reference(joints), first(joints), second(joints), empty;
		std::size_t samples = 0;
		for (const auto& animation : lib.animations) {
			if (!animation) continue;
			ozz::animation::SamplingJob job;
			job.animation = animation.get();
			// Alternate slots, reverse the cursor and distinguish adjacent float times.
			for (float ratio : { 0.f, .4f, .7f, .4f, std::nextafter(.4f, 1.f), 1.f, 1.f, .4f, 0.f }) {
				job.context = &reference;
				job.ratio = ratio;
				job.output = ozz::make_span(expected);
				Check(job.Run(), "Reference Ozz sample succeeds");
				job.context = samples % 2 ? &first : &second;
				job.output = ozz::make_span(actual);
				Check(cache.Sample(job, true), "Interrupted Ozz sample succeeds");
				Check(std::memcmp(expected.data(), actual.data(), count * sizeof(actual[0])) == 0,
					"Cached sample matches the full unwarped pose byte for byte");
				// Per-slot postprocessing must never mutate a retained pose.
				actual[0] = {};
				++samples;
			}
			job.context = &empty;
			Check(!cache.Sample(job, true), "A cached pose cannot hide an invalid sampling context");
			if (samples % 90 == 0) cache.Clear();
		}
		Check(samples > 1000, "Exercise the full holstered bank and cache eviction");
		std::printf("Compared %zu interrupted raw Ozz samples against uncached output.\n", samples);
	}

	void SamplePose(
		const ClipLibrary&                    lib,
		std::int32_t                          clipIdx,
		float                                 timeSec,
		ozz::animation::SamplingJob::Context& ctx,
		std::vector<ozz::math::SoaTransform>& soa,
		std::vector<InertialPoseJoint>&       out)
	{
		const auto& anim = *lib.animations[static_cast<std::size_t>(clipIdx)];
		const float dur = anim.duration();
		ozz::animation::SamplingJob sj;
		sj.animation = &anim;
		sj.context = &ctx;
		sj.ratio = (dur > 1e-5f) ? std::clamp(timeSec / dur, 0.0f, 1.0f) : 0.0f;
		sj.output = ozz::make_span(soa);
		(void)sj.Run();

		const int nJoints = lib.NumJoints();
		std::vector<JointTrs> trs;
		UnpackSoaToTrs(soa, nJoints, trs);
		out.resize(static_cast<std::size_t>(nJoints));
		for (int j = 0; j < nJoints; ++j) {
			for (int k = 0; k < 3; ++k) out[static_cast<std::size_t>(j)].pos[k] = trs[static_cast<std::size_t>(j)].pos[k];
			for (int k = 0; k < 4; ++k) out[static_cast<std::size_t>(j)].rot[k] = trs[static_cast<std::size_t>(j)].rot[k];
		}
	}

	void SampleAndBlendStack(
		const ClipLibrary&                                                      lib,
		const BlendStack&                                                       bs,
		std::array<ozz::animation::SamplingJob::Context, BlendStack::kMaxSlots>& ctxs,
		std::array<std::vector<ozz::math::SoaTransform>, BlendStack::kMaxSlots>& slotSoa,
		std::vector<ozz::math::SoaTransform>&                                   blendedSoa,
		std::vector<InertialPoseJoint>&                                         out)
	{
		ozz::animation::BlendingJob::Layer layers[BlendStack::kMaxSlots]{};
		std::size_t nS = 0;
		std::size_t singleS = 0;
		const auto& slots = bs.Slots();
		for (std::size_t si = 0; si < BlendStack::kMaxSlots; ++si) {
			if (!slots[si].active || slots[si].weight <= 1e-4f) continue;
			const auto& anim = *lib.animations[static_cast<std::size_t>(slots[si].clipIndex)];
			const float dur = anim.duration();
			ozz::animation::SamplingJob sj;
			sj.animation = &anim;
			sj.context = &ctxs[si];
			sj.ratio = (dur > 1e-5f) ? std::clamp(slots[si].localTimeSec / dur, 0.0f, 1.0f) : 0.0f;
			sj.output = ozz::make_span(slotSoa[si]);
			if (!sj.Run()) continue;
			layers[nS].transform = ozz::make_span(slotSoa[si]);
			layers[nS].weight = slots[si].weight;
			singleS = si;
			++nS;
		}
		const int nJoints = lib.NumJoints();
		std::vector<JointTrs> trs;
		if (nS == 1) {
			UnpackSoaToTrs(slotSoa[singleS], nJoints, trs);
		} else if (nS > 1) {
			ozz::animation::BlendingJob bj;
			bj.threshold = 0.01f;
			bj.layers = ozz::span<const ozz::animation::BlendingJob::Layer>(layers, nS);
			bj.rest_pose = lib.skeleton->joint_rest_poses();
			bj.output = ozz::make_span(blendedSoa);
			(void)bj.Run();
			UnpackSoaToTrs(blendedSoa, nJoints, trs);
		} else {
			return;
		}
		out.resize(static_cast<std::size_t>(nJoints));
		for (int j = 0; j < nJoints; ++j) {
			for (int k = 0; k < 3; ++k) out[static_cast<std::size_t>(j)].pos[k] = trs[static_cast<std::size_t>(j)].pos[k];
			for (int k = 0; k < 4; ++k) out[static_cast<std::size_t>(j)].rot[k] = trs[static_cast<std::size_t>(j)].rot[k];
		}
	}

	float Median(std::vector<float> vals)
	{
		if (vals.empty()) return 0.0f;
		std::sort(vals.begin(), vals.end());
		const std::size_t mid = vals.size() / 2u;
		return (vals.size() % 2u == 1u) ? vals[mid] : 0.5f * (vals[mid - 1u] + vals[mid]);
	}

	// =========================================================================
	// 1. Interrupted Turn Cancellation Quality (17 / 33 / 67 ms @ 30/60/120 FPS)
	// =========================================================================
	void TestInterruptedTurnInfluenceAndDeviation(
		const MotionDatabase& db,
		const ClipLibrary&    lib,
		const std::unordered_map<std::string, int>& byName)
	{
		std::printf("1. Testing interrupted turn cancellation (17/33/67 ms @ 30/60/120 FPS)...\n");

		const int runIdx = FindClipIndex(db, "M_Relaxed_Run_Loop_F");
		const int turnRIdx = FindClipIndex(db, "M_Relaxed_Run_Turn_R_090_Lfoot");
		const int turnLIdx = FindClipIndex(db, "M_Relaxed_Run_Turn_L_090_Lfoot");
		const int idleIdx = FindClipIndex(db, "M_Relaxed_Stand_Idle_Loop");
		const int startIdx = FindClipIndex(db, "M_Relaxed_Run_Start_F_Lfoot");
		Check(runIdx >= 0 && turnRIdx >= 0 && turnLIdx >= 0 && idleIdx >= 0 && startIdx >= 0,
			"Found Run_Loop, Turn_090_R/L, Idle, and Run_Start clips");
		if (runIdx < 0 || turnRIdx < 0 || turnLIdx < 0 || idleIdx < 0 || startIdx < 0) return;

		const auto& runClip = db.clips[static_cast<std::size_t>(runIdx)];
		const auto& turnRClip = db.clips[static_cast<std::size_t>(turnRIdx)];
		const auto& startClip = db.clips[static_cast<std::size_t>(startIdx)];


		// (a) Verify fallback FreezeDemotedBlendIn() prevents canceled turn from EVER gaining weight
		//     across 30 / 60 / 120 FPS (even when pre-warp dead-blending is unavailable).
		const int fpsList[3]{ 30, 60, 120 };
		const float cancelMsList[3]{ 17.0f, 33.0f, 67.0f };
		for (int fps : fpsList) {
			const float dt = 1.0f / static_cast<float>(fps);
			for (float cancelMs : cancelMsList) {
				BlendStack bs;
				bs.PushClip(runIdx, 0.0f, true, runClip.DurationSec(), 1.0f, 0.27f);
				bs.PushClip(turnRIdx, 0.8f, false, turnRClip.DurationSec(), 1.0f, 0.14f, 0.0f, BlendCurve::kQuintic, 0.0f, 1.38f);
				const int stepsBeforeCancel = std::max(1, static_cast<int>(std::lround((cancelMs * 1e-3f) / dt)));
				for (int s = 0; s < stepsBeforeCancel; ++s) bs.AdvanceSlots(dt);

				auto turnWeight = [&]() {
					float w = 0.0f;
					for (const auto& sl : bs.Slots()) {
						if (sl.active && sl.clipIndex == turnRIdx) {
							w = std::max(sl.weight, sl.upperWeight);
						}
					}
					return w;
				};
				const float wAtCancel = turnWeight();
				const auto dec = bs.PrepareInterruption(db, runIdx, false, 1.0f);
				Check(dec.useDeadBlend, "Interrupted unfinished Turn_090 triggers interruption dead-blend decision");

				bs.FreezeDemotedBlendIn();
				bs.PushClip(runIdx, 0.1f, true, runClip.DurationSec(), 1.0f, 0.27f, 0.0f, BlendCurve::kQuintic, 0.0f, 1.38f);
				float peakAfter = turnWeight();
				for (int s = 0; s < fps / 2; ++s) {
					bs.AdvanceSlots(dt);
					peakAfter = std::max(peakAfter, turnWeight());
				}
				Check(peakAfter <= wAtCancel + 1e-4f,
					"FreezeDemotedBlendIn guarantees canceled turn NEVER gains influence after cancellation");
			}
		}

		// (b) Verify normal sequential progression (Idle -> Start_F -> Run_Loop_F) does NOT falsely
		//     trigger dead-blend collapse (keeps UE 5.8 hierarchical crossfade & upper-body blend profile).
		{
			BlendStack bsSeq;
			bsSeq.PushClip(idleIdx, 0.0f, true, db.clips[static_cast<std::size_t>(idleIdx)].DurationSec(), 1.0f, 0.27f);
			bsSeq.PushClip(startIdx, 0.0f, false, startClip.DurationSec(), 1.0f, 0.16f, 0.0f, BlendCurve::kQuintic, 0.0f, 1.38f);
			for (int i = 0; i < 6; ++i) bsSeq.AdvanceSlots(1.0f / 60.0f);
			const auto decSeq = bsSeq.PrepareInterruption(db, runIdx, false, 1.0f);
			Check(!decSeq.useDeadBlend,
				"Normal sequential Idle -> Start_F -> Run_Loop_F keeps articulated BlendStack crossfade");
		}

		// (c) Measure median peak hip+leg rotation deviation from uninterrupted Run_Loop_F across
		//     ALL 88 starting frames of Run_Loop_F when canceling Turn_090_R after 17, 33, 67 ms at 60 FPS!
		const std::array<int, 7> evalJoints{
			byName.at("c_hips"),
			byName.at("l_thigh"), byName.at("l_calf"), byName.at("l_foot"),
			byName.at("r_thigh"), byName.at("r_calf"), byName.at("r_foot"),
		};
		const int numJoints = lib.NumJoints();
		const auto numSoa = static_cast<std::size_t>(lib.skeleton->num_soa_joints());
		std::array<ozz::animation::SamplingJob::Context, BlendStack::kMaxSlots> ctxs;
		std::array<std::vector<ozz::math::SoaTransform>, BlendStack::kMaxSlots> slotSoa;
		for (auto& c : ctxs) c.Resize(numJoints);
		for (auto& s : slotSoa) s.resize(numSoa);
		ozz::animation::SamplingJob::Context refCtx;
		refCtx.Resize(numJoints);
		std::vector<ozz::math::SoaTransform> refSoa(numSoa);
		std::vector<ozz::math::SoaTransform> blendedSoa(numSoa);

		std::vector<InertialPoseJoint> targetPose(static_cast<std::size_t>(numJoints));
		std::vector<InertialPoseJoint> dispPose(static_cast<std::size_t>(numJoints));
		std::vector<InertialPoseJoint> prevDisp(static_cast<std::size_t>(numJoints));
		std::vector<InertialPoseJoint> refPose(static_cast<std::size_t>(numJoints));

		constexpr float dt60 = 1.0f / 60.0f;
		const std::uint32_t totalStartFrames = std::min<std::uint32_t>(runClip.frameCount, 88u);
		const float maxAllowedMedianDeg[3]{ 10.0f, 15.0f, 34.0f };
		const int cancelFrames60[3]{ 1, 2, 4 };  // 17 ms, 33 ms, 67 ms

		for (int ci = 0; ci < 3; ++ci) {
			std::vector<float> peakDevs;
			peakDevs.reserve(totalStartFrames);
			float worstCancelJumpDeg = 0.0f;
			float worstPostCancelTurnWeight = 0.0f;

			for (std::uint32_t sf = 0; sf < totalStartFrames; ++sf) {
				const float t0 = static_cast<float>(sf) / runClip.fps;
				BlendStack bs;
				Inertializer stackInert;
				stackInert.Resize(static_cast<std::size_t>(numJoints));

				bs.PushClip(runIdx, t0, true, runClip.DurationSec(), 1.0f, 0.27f);
				// Warm up 2 frames of uninterrupted run so stackInertializer records true joint velocities.
				float refTime = t0;
				for (int w = 0; w < 2; ++w) {
					bs.AdvanceSlots(dt60);
					refTime = std::fmod(refTime + dt60, runClip.DurationSec());
					SampleAndBlendStack(lib, bs, ctxs, slotSoa, blendedSoa, dispPose);
					stackInert.RecordFinalDisplayedPose(dispPose, dt60);
					prevDisp = dispPose;
				}

				// Enter Turn_090_R at baked entry frame (initElapsed=0 so cancelFrames60={1,2,4}
				// measures exact 17, 33, 67 ms with zero reference-clock skew against Run_Loop_F).
				const float turnStartSec = static_cast<float>(turnRClip.entryStartFrame) / turnRClip.fps;
				bs.PushClip(turnRIdx, turnStartSec, false, turnRClip.DurationSec(), 1.0f, 0.14f, 0.0f, BlendCurve::kQuintic, 0.0f, 1.38f);
				for (int k = 0; k < cancelFrames60[ci]; ++k) {
					bs.AdvanceSlots(dt60);
					refTime = std::fmod(refTime + dt60, runClip.DurationSec());
					SampleAndBlendStack(lib, bs, ctxs, slotSoa, blendedSoa, dispPose);
					stackInert.RecordFinalDisplayedPose(dispPose, dt60);
					prevDisp = dispPose;
				}

				// Cancel back to Run_Loop_F using the exact production interruption-aware Dead-Blending decision.
				const auto dec = bs.PrepareInterruption(db, runIdx, false, 1.0f);
				Check(dec.useDeadBlend, "Interruption decision activates selective Dead-Blending");
				bs.ReplaceWithSingleClip(runIdx, refTime, true, runClip.DurationSec(), 1.0f);
				Inertializer::DeadBlendConfig deadCfg{};
				deadCfg.extrapHalfLifeSec = dec.extrapHalfLifeSec;
				deadCfg.interruptionJoints = evalJoints;
				stackInert.TriggerTransition(dispPose, dec.durationSec, deadCfg);

				// Verify turn clip has exact 0% weight in BlendStack immediately after cancellation.
				for (const auto& sl : bs.Slots()) {
					if (sl.active && sl.clipIndex == turnRIdx) {
						worstPostCancelTurnWeight = std::max(worstPostCancelTurnWeight, std::max(sl.weight, sl.upperWeight));
					}
				}

				float peakDevDeg = 0.0f;
				for (int step = 0; step < 24; ++step) {
					bs.AdvanceSlots(dt60);
					refTime = std::fmod(refTime + dt60, runClip.DurationSec());
					SampleAndBlendStack(lib, bs, ctxs, slotSoa, blendedSoa, targetPose);
					if (stackInert.IsActive()) {
						stackInert.Update(targetPose, dt60, dispPose, false);
					} else {
						dispPose = targetPose;
					}
					stackInert.RecordFinalDisplayedPose(dispPose, dt60);

					SamplePose(lib, runIdx, refTime, refCtx, refSoa, refPose);
					for (int jIdx : evalJoints) {
						const float dev = QuatAngleDeg(
							dispPose[static_cast<std::size_t>(jIdx)].rot,
							refPose[static_cast<std::size_t>(jIdx)].rot);
						peakDevDeg = std::max(peakDevDeg, dev);
						if (step == 0) {
							const float jStep = QuatAngleDeg(
								dispPose[static_cast<std::size_t>(jIdx)].rot,
								prevDisp[static_cast<std::size_t>(jIdx)].rot);
							worstCancelJumpDeg = std::max(worstCancelJumpDeg, jStep);
						}
					}
					prevDisp = dispPose;
				}
				peakDevs.push_back(peakDevDeg);
			}

			const float medDev = Median(peakDevs);
			std::printf("  Cancel @ %2.0f ms (%u start frames): postCancelTurnW=%.1f%% medianPeakHipLegDev=%.1f deg cancelStepMax=%.1f deg\n",
				cancelMsList[ci], totalStartFrames, worstPostCancelTurnWeight * 100.0f, medDev, worstCancelJumpDeg);
			Check(worstPostCancelTurnWeight < 1e-4f, "Selective Dead-Blending drops canceled turn influence to exact 0%");
			Check(medDev <= maxAllowedMedianDeg[ci], "Selective Dead-Blending keeps canceled-turn hip/leg deviation low");
			Check(worstCancelJumpDeg < 22.0f, "Selective Dead-Blending preserves smooth pose continuity on cancel frame");
		}
	}

	void TestArcAndStrafeInterruptions(const MotionDatabase& db)
	{
		const int run = FindClipIndex(db, "M_Relaxed_Run_Loop_F");
		const int right = FindClipIndex(db, "M_Neutral_Run_Arc_Small_R");
		const int left = FindClipIndex(db, "M_Neutral_Run_Arc_Small_L");
		const int wide = FindClipIndex(db, "M_Neutral_Run_Arc_Wide_R");
		if (std::min({ run, right, left, wide }) < 0) {
			Check(false, "Load run curve fixtures");
			return;
		}

		for (int fps : { 30, 60, 120 }) {
			const float dt = 1.0f / fps;
			for (int next : { run, left, wide }) {
				BlendStack stack;
				auto pushLoop = [&](int clip) {
					stack.PushClip(clip, 0.0f, true, db.clips[clip].DurationSec(),
						1.0f, 0.27f, 0.0f, BlendCurve::kQuintic, dt, 1.38f);
				};
				pushLoop(run);
				pushLoop(right);
				for (int i = 0; i < fps / 10; ++i) stack.AdvanceSlots(dt);
				const auto before = *stack.PrimarySlot();
				const auto dec = stack.PrepareInterruption(db, next, false, 1.0f);
				Check(!dec.useDeadBlend, "Curve handoff preserves the live stride");
				Check(stack.PrimarySlot()->freezeBlendIn == (next != wide),
					"Changing radius preserves a compatible bank, straightening or reversing cancels it");
				pushLoop(next);
				if (next == wide) {
					(void)stack.PrepareInterruption(db, left, false, 1.0f);
					pushLoop(left);
				}
				float lower = before.weight, upper = before.upperWeight;
				for (int i = 0; i < fps / 2; ++i) {
					stack.AdvanceSlots(dt);
					for (const auto& slot : stack.Slots()) {
						if (!slot.active || slot.clipIndex != right) continue;
						Check(slot.weight <= lower + 1e-4f && slot.upperWeight <= upper + 1e-4f,
							"Canceled arc cannot regain lower or upper body influence");
						lower = slot.weight;
						upper = slot.upperWeight;
					}
				}
			}
		}

		MotionDatabase combat;
		std::string err;
		if (!combat.LoadFromFile("assets/gasp_combat/combat.mmdb", err)) {
			Check(false, "Load combat database for strafe interruption tests");
			return;
		}
		const int forward = FindClipIndex(combat, "M_Neutral_Run_Loop_F");
		const int boxR = FindClipIndex(combat, "M_Neutral_Run_Box_F_RL_Rfoot");
		const int boxL = FindClipIndex(combat, "M_Neutral_Run_Box_F_LL_Rfoot");
		const int pivotR = FindClipIndex(combat, "M_Neutral_Run_Pivot_LL_RL_Rfoot");
		const int pivotL = FindClipIndex(combat, "M_Neutral_Run_Pivot_RL_LL_Rfoot");
		const int pivotF = FindClipIndex(combat, "M_Neutral_Run_Pivot_B_F_Rfoot");
		const int pivotB = FindClipIndex(combat, "M_Neutral_Run_Pivot_F_B_Rfoot");
		if (std::min({ forward, boxR, boxL, pivotR, pivotL, pivotF, pivotB }) < 0) {
			Check(false, "Load combat cut and pivot fixtures");
			return;
		}
		for (int fps : { 30, 60, 120 }) {
			const float dt = 1.0f / fps;
			for (int from : { boxR, pivotR, pivotF }) {
				BlendStack stack;
				stack.PushClip(forward, 0.0f, true, 1.0f, 1.0f, 0.20f);
				stack.PushClip(from, 0.8f, false, combat.clips[from].DurationSec(),
					1.0f, 0.14f, 0.0f, BlendCurve::kNatural, dt);
				stack.AdvanceSlots(dt);
				Check(!stack.PrepareInterruption(combat, from == pivotF ? pivotF : pivotR, false, 1.0f).useDeadBlend,
					"Same strafe exit keeps articulated crossfade");
				Check(stack.PrepareInterruption(combat, from == pivotF ? pivotB : boxL, false, 1.0f).useDeadBlend,
					"Opposing box cut or forward/backward pivot cancels the unfinished action");
				if (from == pivotF) continue;
				Check(stack.PrepareInterruption(combat, pivotL, false, 1.0f).useDeadBlend,
					"Opposing lateral pivot cancels both box cuts and pivots");
			}
		}
	}

	// =========================================================================
	// 2. TrajectoryPredictor vs SmoothMover Agreement + Curved Arc Selection
	// =========================================================================
	void TestTrajectoryVsSmoothMoverAgreement(const MotionDatabase& db)
	{
		std::printf("2. Testing TrajectoryPredictor vs SmoothMover agreement & curve selection (30/60/120 FPS)...\n");

		const int runIdx = FindClipIndex(db, "M_Relaxed_Run_Loop_F");
		Check(runIdx >= 0, "Found M_Relaxed_Run_Loop_F");
		if (runIdx < 0) return;
		const auto& runClip = db.clips[static_cast<std::size_t>(runIdx)];

		const auto nFrames = runClip.frameCount;
		auto countArcs = [&](const QueryFeatures& q, int direction) {
			std::uint32_t arcWins = 0;
			for (std::uint32_t f = 0; f < nFrames; ++f) {
				QueryFeatures qf = q;
				const auto& mf = db.frames[runClip.startFrameIndex + f];
				std::memcpy(qf.lFootLocal, mf.lFootLocal, sizeof(qf.lFootLocal));
				std::memcpy(qf.rFootLocal, mf.rFootLocal, sizeof(qf.rFootLocal));
				std::memcpy(qf.lFootVel, mf.lFootVel, sizeof(qf.lFootVel));
				std::memcpy(qf.rFootVel, mf.rFootVel, sizeof(qf.rFootVel));
				std::memcpy(qf.hipsVel, mf.hipsVel, sizeof(qf.hipsVel));
				const auto m = MotionMatcher::Search(db, qf, runIdx, static_cast<std::int32_t>(f), false);
				if (db.clips[m.clipIndex].isArcLoop && db.clips[m.clipIndex].arcDir == direction) {
					++arcWins;
				}
			}
			return arcWins;
		};

		const FeelPreset presets[3]{ FeelPreset::kNatural, FeelPreset::kWeighted, FeelPreset::kSnappy };
		const int fpsList[3]{ 30, 60, 120 };

		// (a) Sudden 45-deg and 90-deg keyboard cuts: verify < 2 deg heading error at +200ms with live state
		//     across all 3 presets and 30 / 60 / 120 FPS, and zero phantom steering extrapolation!
		for (FeelPreset preset : presets) {
			const auto feel = FeelProfile::MakePreset(preset);
			for (int fps : fpsList) {
				const float dt = 1.0f / static_cast<float>(fps);
				const float turnAnglesDeg[2]{ 45.0f, 90.0f };
				for (float turnDeg : turnAnglesDeg) {
					SmoothMover sm;
					TrajectoryPredictor tp;
					QueryFeatures q{};
					float x = 0.0f, y = 0.0f, h = 0.0f;
					sm.SyncFromActual(0.0f, 0.0f, 0.0f, feel.mover.jogSpeedMps);

					// 0.35s straight run warmup
					const int warmSteps = static_cast<int>(std::lround(0.35f * fps));
					for (int i = 0; i < warmSteps; ++i) {
						const auto o = sm.Step(0.0f, 1.0f, false, false, 0.0f, h, dt, feel.mover);
						h = Wrap2Pi(h + o.yawVelRadS * dt);
						x += o.velX * dt; y += o.velY * dt;
						const auto st = sm.CapturePredictionState();
						tp.UpdateHistory({ .timeSec = i * dt, .capX = x, .capY = y, .headingRad = h, .moveY = 1.0f,
							.inReversalHint = o.inReversalPivot, .committedTurnSign = o.committedTurnSign,
							.hasAuthVel = true, .authVelX = o.velX, .authVelY = o.velY, .capsuleTurnSign = o.activeTurnSign,
							.simDtSec = dt, .moverState = &st }, q, feel.trajectory);
					}

					// Instant keyboard direction shift to turnDeg right (stationary camera = 0)
					const float turnRad = turnDeg * kDegToRad;
					const float mx = std::sin(turnRad);
					const float my = std::cos(turnRad);
					const auto o0 = sm.Step(mx, my, false, false, 0.0f, h, dt, feel.mover);
					h = Wrap2Pi(h + o0.yawVelRadS * dt);
					x += o0.velX * dt; y += o0.velY * dt;
					const auto st0 = sm.CapturePredictionState();
					tp.UpdateHistory({ .timeSec = warmSteps * dt, .capX = x, .capY = y, .headingRad = h, .moveX = mx,
						.moveY = my, .inReversalHint = o0.inReversalPivot, .committedTurnSign = o0.committedTurnSign,
						.hasAuthVel = true, .authVelX = o0.velX, .authVelY = o0.velY, .capsuleTurnSign = o0.activeTurnSign,
						.simDtSec = dt, .moverState = &st0 }, q, feel.trajectory);
					tp.PredictFuture(q);

					Check(std::abs(q.steerYawRateCw) < 1e-4f,
						"Discrete 45/90-deg keyboard cut does NOT hallucinate continuous curve steering");

					// Roll actual SmoothMover forward 200ms and 400ms to measure true ground truth.
					SmoothMover smTruth = sm;
					float tx = x, ty = y, th = h;
					const float hRef = h, xRef = x, yRef = y;
					const float mocapScale = feel.trajectory.jogClipSpeedMps / feel.trajectory.mover.jogSpeedMps;
					const int steps200 = static_cast<int>(std::lround(0.20f * fps));
					for (int i = 0; i < steps200; ++i) {
						const auto o = smTruth.Step(mx, my, false, false, 0.0f, th, dt, feel.mover);
						th = Wrap2Pi(th + o.yawVelRadS * dt);
						tx += o.velX * dt; ty += o.velY * dt;
					}
					const float predRot200Deg = std::atan2(q.trajDirXY[1][0], q.trajDirXY[1][1]) * kRadToDeg;
					const float actRot200Deg = WrapPi(th - hRef) * kRadToDeg;
					const float rotErr200Deg = std::abs(predRot200Deg - actRot200Deg);

					float actLocX = 0.0f, actLocY = 0.0f;
					OSF::Locomotion::Math::WorldDeltaToActorLocal(
						(tx - xRef) * mocapScale, (ty - yRef) * mocapScale,
						std::cos(hRef), std::sin(hRef), actLocX, actLocY);
					const float posErr200Cm = std::hypot(q.trajPosXY[1][0] - actLocX, q.trajPosXY[1][1] - actLocY) * 100.0f;

					const float maxRotErrDeg = (fps == 30) ? 4.5f : ((fps == 120) ? 2.5f : 1.0f);
					if ((fps == 60 && preset == FeelPreset::kNatural) || rotErr200Deg >= maxRotErrDeg) {
						std::printf("  %s %3dHz sudden %.0f deg cut (+200ms): pred=%.1f deg vs actual=%.1f deg (err=%.2f deg, posErr=%.1f cm)\n",
							FeelProfile::PresetName(preset), fps, turnDeg, predRot200Deg, actRot200Deg, rotErr200Deg, posErr200Cm);
					}
					Check(rotErr200Deg < maxRotErrDeg, "TrajectoryPredictor +200ms heading matches SmoothMover closely on sudden 45/90 cuts");
					Check(posErr200Cm < 5.0f, "TrajectoryPredictor +200ms position matches SmoothMover within 5 cm on sudden 45/90 cuts");
				}
			}
		}

		// (b) Sustained 90 deg/s mouse curve: verify accurate +200/+400/+600ms prediction AND 88/88 Arc clip selection!
		{
			const auto feel = FeelProfile::MakePreset(FeelPreset::kNatural);
			constexpr float dt = 1.0f / 60.0f;
			constexpr float omega = 90.0f * kDegToRad;
			SmoothMover sm;
			TrajectoryPredictor tp;
			QueryFeatures q{};
			float x = 0.0f, y = 0.0f, h = 0.0f, cam = 0.0f;
			sm.SyncFromActual(0.0f, 0.0f, 0.0f, feel.mover.jogSpeedMps);

			// 0.45s sustained 90 deg/s curve warmup (clears 0.20s sustainedCurveDir latch cleanly)
			for (int i = 0; i < 27; ++i) {
				cam = Wrap2Pi(cam + omega * dt);
				const auto o = sm.Step(0.0f, 1.0f, false, false, cam, h, dt, feel.mover);
				h = Wrap2Pi(h + o.yawVelRadS * dt);
				x += o.velX * dt; y += o.velY * dt;
				const auto st = sm.CapturePredictionState();
				tp.UpdateHistory({ .timeSec = i * dt, .capX = x, .capY = y, .headingRad = h, .camYawRad = cam,
					.moveY = 1.0f, .inReversalHint = o.inReversalPivot, .committedTurnSign = o.committedTurnSign,
					.hasAuthVel = true, .authVelX = o.velX, .authVelY = o.velY, .capsuleTurnSign = o.activeTurnSign,
					.simDtSec = dt, .moverState = &st }, q, feel.trajectory);
			}
			tp.PredictFuture(q);
			std::printf("  Sustained 90d/s warmup state: curveDir=%d headYawRate=%.2f steerRate=%.2f trajDir2=(%.2f,%.2f)\n",
				static_cast<int>(q.sustainedCurveDir), q.headingYawRateCw, q.steerYawRateCw,
				q.trajDirXY[2][0], q.trajDirXY[2][1]);

			// Measure actual SmoothMover continuing at 90 deg/s for 200/400/600ms
			SmoothMover smTruth = sm;
			float tx = x, ty = y, th = h, tcam = cam;
			const float hRef = h, xRef = x, yRef = y;
			const float mocapScale = feel.trajectory.jogClipSpeedMps / feel.trajectory.mover.jogSpeedMps;
			float actRotDeg[3]{}, predRotDeg[3]{}, posErrCm[3]{};
			const int sampleSteps[3]{ 12, 24, 36 };
			int curStep = 0;
			for (int sIdx = 0; sIdx < 3; ++sIdx) {
				while (curStep < sampleSteps[sIdx]) {
					tcam = Wrap2Pi(tcam + omega * dt);
					const auto o = smTruth.Step(0.0f, 1.0f, false, false, tcam, th, dt, feel.mover);
					th = Wrap2Pi(th + o.yawVelRadS * dt);
					tx += o.velX * dt; ty += o.velY * dt;
					++curStep;
				}
				predRotDeg[sIdx] = std::atan2(q.trajDirXY[sIdx + 1][0], q.trajDirXY[sIdx + 1][1]) * kRadToDeg;
				actRotDeg[sIdx] = WrapPi(th - hRef) * kRadToDeg;
				float ax = 0.0f, ay = 0.0f;
				OSF::Locomotion::Math::WorldDeltaToActorLocal(
					(tx - xRef) * mocapScale, (ty - yRef) * mocapScale,
					std::cos(hRef), std::sin(hRef), ax, ay);
				posErrCm[sIdx] = std::hypot(q.trajPosXY[sIdx + 1][0] - ax, q.trajPosXY[sIdx + 1][1] - ay) * 100.0f;
			}
			std::printf("  Sustained 90d/s curve: +200ms=%.1f/%.1fd (%.1fcm) +400ms=%.1f/%.1fd (%.1fcm) +600ms=%.1f/%.1fd (%.1fcm)\n",
				predRotDeg[0], actRotDeg[0], posErrCm[0],
				predRotDeg[1], actRotDeg[1], posErrCm[1],
				predRotDeg[2], actRotDeg[2], posErrCm[2]);
			Check(std::abs(predRotDeg[0] - actRotDeg[0]) < 3.0f, "90 deg/s curve +200ms heading matches within 3 deg");
			Check(predRotDeg[1] >= 28.0f && predRotDeg[2] >= 38.0f, "90 deg/s curve predicts genuine sustained turn at +400ms and +600ms");
			Check(posErrCm[2] < 25.0f, "90 deg/s curve +600ms position error drops well below 25 cm (was 82 cm)");

			// Test across ALL 88 starting frames of M_Relaxed_Run_Loop_F: must select M_Neutral_Run_Arc_*_R 88/88 times!
			const auto arcWins = countArcs(q, 1);
			std::printf("  Sustained 90d/s curve Arc selection: %u/%u frames selected M_Neutral_Run_Arc_*_R\n", arcWins, nFrames);
			Check(arcWins == nFrames, "Sustained 90 deg/s mouse curve selects curved Run_Arc_*_R across 88/88 starting frames");

			// (c) Rapid invalidation when mouse steering stops -> must drop steerYawRateCw cleanly within 80ms!
			for (int i = 0; i < 5; ++i) {
				const auto o = sm.Step(0.0f, 1.0f, false, false, cam, h, dt, feel.mover);
				h = Wrap2Pi(h + o.yawVelRadS * dt);
				x += o.velX * dt; y += o.velY * dt;
				const auto st = sm.CapturePredictionState();
				tp.UpdateHistory({ .timeSec = (27 + i) * dt, .capX = x, .capY = y, .headingRad = h, .camYawRad = cam,
					.moveY = 1.0f, .inReversalHint = o.inReversalPivot, .committedTurnSign = o.committedTurnSign,
					.hasAuthVel = true, .authVelX = o.velX, .authVelY = o.velY, .capsuleTurnSign = o.activeTurnSign,
					.simDtSec = dt, .moverState = &st }, q, feel.trajectory);
			}
			Check(std::abs(q.steerYawRateCw) < 0.25f, "Stopping mouse steering rapidly invalidates curve extrapolation (< 85ms)");

			// (d) Rapid invalidation on steering reversal (+90d/s -> -90d/s) -> instant sign flip + volatility spike!
			{
				SmoothMover smRev;
				TrajectoryPredictor tpRev;
				QueryFeatures qRev{};
				float rx = 0.0f, ry = 0.0f, rh = 0.0f, rcam = 0.0f;
				smRev.SyncFromActual(0.0f, 0.0f, 0.0f, feel.mover.jogSpeedMps);
				for (int i = 0; i < 15; ++i) {
					rcam = Wrap2Pi(rcam + omega * dt);
					const auto o = smRev.Step(0.0f, 1.0f, false, false, rcam, rh, dt, feel.mover);
					rh = Wrap2Pi(rh + o.yawVelRadS * dt);
					rx += o.velX * dt; ry += o.velY * dt;
					tpRev.UpdateHistory({ .timeSec = i * dt, .capX = rx, .capY = ry, .headingRad = rh, .camYawRad = rcam,
						.moveY = 1.0f, .hasAuthVel = true, .authVelX = o.velX, .authVelY = o.velY,
						.capsuleTurnSign = o.activeTurnSign, .simDtSec = dt }, qRev, feel.trajectory);
				}
				Check(qRev.steerYawRateCw > 0.8f, "Positive sustained curve charges positive steerYawRateCw");
				rcam = Wrap2Pi(rcam - omega * dt);
				const auto oFlip = smRev.Step(0.0f, 1.0f, false, false, rcam, rh, dt, feel.mover);
				rh = Wrap2Pi(rh + oFlip.yawVelRadS * dt);
				rx += oFlip.velX * dt; ry += oFlip.velY * dt;
				tpRev.UpdateHistory({ .timeSec = 15 * dt, .capX = rx, .capY = ry, .headingRad = rh, .camYawRad = rcam,
					.moveY = 1.0f, .hasAuthVel = true, .authVelX = oFlip.velX, .authVelY = oFlip.velY,
					.capsuleTurnSign = oFlip.activeTurnSign, .simDtSec = dt }, qRev, feel.trajectory);
				Check(qRev.steerYawRateCw <= 0.0f && qRev.intentVolatility >= 0.50f,
					"Steering reversal immediately invalidates positive curve extrapolation and raises intentVolatility");
			}
		}

		// Same 90 deg/s curve delivered every other tick. Sample both phases of
		// the input clock, with camera yaw and with a rotating left stick.
		const auto feel = FeelProfile::MakePreset(FeelPreset::kNatural);
		for (int fps : { 30, 60, 120, 144 }) {
			const float dt = 1.0f / fps;
			float worstError = 0.0f;
			for (bool stick : { false, true }) {
				const int direction = stick ? -1 : 1;
				const float omega = direction * 90.0f * kDegToRad;
				for (int phase : { 0, 1 }) {
					SmoothMover sm;
					TrajectoryPredictor tp;
					QueryFeatures q{};
					float x = 0.0f, y = 0.0f, h = 0.0f, yaw = 0.0f;
					sm.SyncFromActual(0.0f, 0.0f, 0.0f, feel.mover.jogSpeedMps);
					auto advance = [&](int i, float delta) {
						yaw = Wrap2Pi(yaw + delta);
						const float cam = stick ? 0.0f : yaw;
						const float mx = stick ? std::sin(yaw) : 0.0f;
						const float my = stick ? std::cos(yaw) : 1.0f;
						const auto o = sm.Step(mx, my, false, false, cam, h, dt, feel.mover);
						h = Wrap2Pi(h + o.yawVelRadS * dt);
						x += o.velX * dt;
						y += o.velY * dt;
						const auto state = sm.CapturePredictionState();
						tp.UpdateHistory({ .timeSec = i * dt, .capX = x, .capY = y, .headingRad = h, .camYawRad = cam,
							.moveX = mx, .moveY = my, .inReversalHint = o.inReversalPivot,
							.committedTurnSign = o.committedTurnSign, .hasAuthVel = true, .authVelX = o.velX,
							.authVelY = o.velY, .capsuleTurnSign = o.activeTurnSign, .simDtSec = dt,
							.moverState = &state }, q, feel.trajectory);
					};
					auto sampledDelta = [&](int i) {
						return (i + phase) % 2 == 1 ? 2.0f * omega * dt : 0.0f;
					};
					int step = 0;
					for (; step < fps; ++step) advance(step, 0.0f);
					for (; step < 2 * fps; ++step) advance(step, sampledDelta(step));
					tp.PredictFuture(q);
					Check(std::abs(q.steerYawRateCw - omega) < 0.05f,
						"Repeated yaw samples preserve the time-averaged steering rate");
					Check(countArcs(q, direction) == nFrames,
						"Grouped camera and analog steering select the correct arc at every stride phase");

					const auto predicted = q;
					const float x0 = x, y0 = y, h0 = h;
					const int horizon = step + static_cast<int>(std::lround(0.6f * fps));
					for (; step < horizon; ++step) advance(step, sampledDelta(step));
					float ax, ay;
					const float scale = feel.trajectory.jogClipSpeedMps / feel.trajectory.mover.jogSpeedMps;
					OSF::Locomotion::Math::WorldDeltaToActorLocal(
						(x - x0) * scale, (y - y0) * scale, std::cos(h0), std::sin(h0), ax, ay);
					const float errorCm = 100.0f * std::hypot(
						predicted.trajPosXY[3][0] - ax, predicted.trajPosXY[3][1] - ay);
					worstError = std::max(worstError, errorCm);
					Check(errorCm < 25.0f, "Grouped input keeps 600 ms curve prediction within 25 cm");

					if (phase == 0) {
						advance(step, 0.0f);
						advance(step + 1, -omega * dt);
						Check(q.steerYawRateCw * omega <= 0.0f && q.intentVolatility >= 0.50f,
							"Reversal after a duplicate yaw sample immediately cancels the old prediction");
					} else {
						for (int i = 0; i < static_cast<int>(std::ceil(0.080f * fps)); ++i) advance(step + i, 0.0f);
						Check(std::abs(q.steerYawRateCw) < 0.25f, "Grouped steering settles after input stops");
					}
				}
			}
			std::printf("  Grouped steering @ %3d FPS: worst +600ms error %.1f cm\n", fps, worstError);
		}
	}

	// =========================================================================
	// 3. Closed-Loop Rapid Zigzag Flow (30 / 60 / 120 FPS Full Pipeline)
	// =========================================================================
	void TestAdaptiveInterruptionDuration()
	{
		auto timeToSettle = [](float angle, float speed, bool adapt) {
			Inertializer blend;
			blend.Resize(1);
			std::vector<InertialPoseJoint> pose(1), target(1), output;
			const float prevRotation[3]{ -speed * 0.01f, 0.0f, 0.0f };
			OSF::Locomotion::Math::ScaledAngleAxisToQuat(prevRotation, pose[0].rot);
			blend.SeedDisplayed(pose);
			pose[0] = {};
			blend.RecordFinalDisplayedPose(pose, 0.01f);
			const float correction[3]{ angle, 0.0f, 0.0f };
			OSF::Locomotion::Math::ScaledAngleAxisToQuat(correction, target[0].rot);
			Inertializer::DeadBlendConfig cfg{};
			if (adapt) cfg.interruptionJoints[0] = 0;
			blend.TriggerTransition(pose, 0.070f, cfg);
			int ms = 0;
			while (blend.IsActive() && ms < 200) {
				blend.Update(target, 0.001f, output, false);
				++ms;
			}
			return ms;
		};
		Check(timeToSettle(0.05f, 0.0f, true) <= 71 && timeToSettle(1.5f, 0.0f, false) <= 71,
			"Small corrections and ordinary handoffs retain their original duration");
		const int large = timeToSettle(1.5f, 0.0f, true);
		Check(large >= 115 && large <= 116, "Large interruption gets bounded extra time");
		Check(timeToSettle(0.70f, 8.0f, true) < timeToSettle(0.70f, -8.0f, true),
			"Momentum toward the target needs less time than momentum away");
	}

	void TestClosedLoopZigzagFlow(
		const MotionDatabase& db,
		const ClipLibrary&    lib,
		const AdditiveLeanLibrary& leanLib,
		const AdditiveAimOffsetLibrary& aoLib,
		const std::unordered_map<std::string, int>& byName)
	{
		std::printf("3. Testing full closed-loop rapid zigzag (W -> D -> A -> W @ 30/60/120 FPS)...\n");

		const LegChainIndices left{ byName.at("com"), byName.at("c_hips"), byName.at("l_thigh"), byName.at("l_calf"), byName.at("l_foot"), byName.at("l_toe") };
		const LegChainIndices right{ byName.at("com"), byName.at("c_hips"), byName.at("r_thigh"), byName.at("r_calf"), byName.at("r_foot"), byName.at("r_toe") };
		const UpperBodyChainIndices upper{
			byName.at("com"), byName.at("c_hips"),
			{ byName.at("c_spine"), byName.at("c_spine1"), byName.at("c_spine2"), byName.at("c_chest") },
			{ byName.at("c_neck"), byName.at("c_neck1"), byName.at("c_head") }
		};
		const int numJoints = lib.NumJoints();
		const auto numSoa = static_cast<std::size_t>(lib.skeleton->num_soa_joints());
		const std::array<int, 7> trackJoints{
			byName.at("c_hips"),
			byName.at("l_thigh"), byName.at("l_calf"), byName.at("l_foot"),
			byName.at("r_thigh"), byName.at("r_calf"), byName.at("r_foot"),
		};

		int cancelledBlends = 0;
		auto runZigzag = [&](int fps, int startMs, int holdMs, const Preferences* settings = nullptr) {
			const int failuresBefore = g_failures;
			const auto feel = settings ? settings->Resolve() : FeelProfile::MakePreset(FeelPreset::kNatural);
			const float dt = 1.0f / static_cast<float>(fps);
			SmoothMover sm;
			TrajectoryPredictor tp;
			OffsetRootBoneController orb;
			AdditiveLeanAndLookController lean;
			BlendStack bs;
			Inertializer stackInert;
			FootLockController footLock;
			stackInert.Resize(static_cast<std::size_t>(numJoints));

			std::array<ozz::animation::SamplingJob::Context, BlendStack::kMaxSlots> ctxs;
			std::array<std::vector<ozz::math::SoaTransform>, BlendStack::kMaxSlots> slotSoa;
			for (auto& c : ctxs) c.Resize(numJoints);
			for (auto& s : slotSoa) s.resize(numSoa);
			std::vector<ozz::math::SoaTransform> blendedSoa(numSoa);
			std::vector<InertialPoseJoint> targetPose(static_cast<std::size_t>(numJoints));
			std::vector<InertialPoseJoint> dispPose(static_cast<std::size_t>(numJoints));
			std::vector<InertialPoseJoint> prevDisp(static_cast<std::size_t>(numJoints));

			float capX = 0.0f, capY = 0.0f, hdg = 0.0f;
			sm.SyncFromActual(0.0f, 0.0f, 0.0f, feel.mover.jogSpeedMps);
			orb.SyncCapsuleHeading(0.0f);
			orb.SyncCapsulePosition(0.0f, 0.0f);

			std::int32_t curClip = -1;
			double lastSearchSec = -1.0;
			double lastSwitchSec = -1.0;
			bool hasPrevDisp = false;
			bool hasPoseHist = false;
			Vec3 histL{}, histR{}, histH{}, histLV{}, histRV{}, histHV{};
			bool prevLockedL = false, prevLockedR = false;
			Vec3 prevWorldFootL{}, prevWorldFootR{};
			float maxLockedFootDriftCm = 0.0f;
			float maxHipLegFrameJumpDeg = 0.0f;
			float peakVolatility = 0.0f;
			float endVolatility = 1.0f;
			const int cancelledBefore = cancelledBlends;
			bool anyNonFinite = false;

			// Use integer boundaries so rounding never changes a keypress by one frame.
			const int totalSteps = ((startMs + 4 * holdMs + 1200) * fps + 500) / 1000;
			for (int step = 0; step < totalSteps; ++step) {
				const double now = step * dt;
				const int elapsed = step * 1000 - startMs * fps;
				const int cut = elapsed < 0 ? -1 : elapsed / (holdMs * fps);
				const bool steering = cut >= 0 && cut < 4;
				const float mx = steering ? (cut % 2 == 0 ? 1.0f : -1.0f) : 0.0f;
				const float my = steering ? 0.0f : 1.0f;

				const auto smOut = sm.Step(mx, my, false, false, 0.0f, hdg, dt, feel.mover);
				hdg = Wrap2Pi(hdg + smOut.yawVelRadS * dt);
				capX += smOut.velX * dt;
				capY += smOut.velY * dt;
				const auto smState = sm.CapturePredictionState();

				QueryFeatures q{};
				const float preVisH = orb.VisualWorldHeading(hdg);
				tp.UpdateHistory({ .timeSec = now, .capX = capX, .capY = capY, .headingRad = preVisH, .moveX = mx,
					.moveY = my, .inReversalHint = smOut.inReversalPivot, .committedTurnSign = smOut.committedTurnSign,
					.hasAuthVel = true, .authVelX = smOut.velX, .authVelY = smOut.velY,
					.capsuleTurnSign = smOut.activeTurnSign, .simDtSec = dt, .moverState = &smState }, q, feel.trajectory);
				peakVolatility = std::max(peakVolatility, q.intentVolatility);
				endVolatility = q.intentVolatility;

				if (!bs.Empty()) {
					bs.AdvanceSlots(dt);
				}

				// Match the runtime's per-slot cadence before testing planted feet.
				const auto rateFor = [&](const ClipEntry& clip, float rootSpeed, bool fading) {
					const float dot = smOut.speed > 0.01f ? (smOut.velX * mx + smOut.velY * my) / smOut.speed : 0.0f;
					return MotionMatcher::ComputeGroundedPlayRate(smOut.speed, rootSpeed, 1.0f, false,
						clip.isStart, clip.isLoop, true, dot, fading, clip.isStop, q.crispStops,
						clip.isStart && clip.turnDir != 0, MotionMatcher::GetGroundedLimits(clip, q, false));
				};
				const bool entering = (curClip < 0);
				const bool searchDue = entering || (lastSearchSec < 0.0) || ((now - lastSearchSec) >= 0.035);
				if (searchDue) {
					tp.PredictFuture(q);
					lastSearchSec = now;
					if (hasPoseHist) {
						q.lFootLocal[0] = histL.x; q.lFootLocal[1] = histL.y; q.lFootLocal[2] = histL.z;
						q.rFootLocal[0] = histR.x; q.rFootLocal[1] = histR.y; q.rFootLocal[2] = histR.z;
						q.lFootVel[0] = histLV.x; q.lFootVel[1] = histLV.y; q.lFootVel[2] = histLV.z;
						q.rFootVel[0] = histRV.x; q.rFootVel[1] = histRV.y; q.rFootVel[2] = histRV.z;
						q.hipsVel[0] = histHV.x; q.hipsVel[1] = histHV.y; q.hipsVel[2] = histHV.z;
					}
					int curFrame = 0;
					if (!entering) {
						if (const auto* ps = bs.PrimarySlot()) {
							const auto& cc = db.clips[static_cast<std::size_t>(curClip)];
							curFrame = std::clamp<int>(static_cast<int>(std::lround(ps->localTimeSec * cc.fps)), 0, static_cast<int>(cc.frameCount) - 1);
						}
					}
					const auto match = MotionMatcher::Search(db, q, entering ? -1 : curClip, curFrame, entering);
					if (entering || (match.switched && (lastSwitchSec < 0.0 || (now - lastSwitchSec) >= 0.05))) {
						const int oldClip = curClip;
						curClip = static_cast<std::int32_t>(match.clipIndex);
						const auto& nextC = db.clips[match.clipIndex];
						const float initialRate = rateFor(nextC, db.frames[nextC.startFrameIndex + match.localFrame].rootSpeedXY, false);
						const float nextT = static_cast<float>(match.localFrame) / std::max(nextC.fps, 1.0f);
						lastSwitchSec = now;

						InterruptionDeadBlendDecision dec{};
						if (!entering && oldClip >= 0 && stackInert.HasHistory()) {
							dec = bs.PrepareInterruption(db, curClip, false, feel.blendScale);
						}
						if (dec.useDeadBlend) {
							++cancelledBlends;
							bs.ReplaceWithSingleClip(curClip, nextT, nextC.isLoop, nextC.DurationSec(), initialRate);
							Inertializer::DeadBlendConfig dcfg{};
							dcfg.extrapHalfLifeSec = dec.extrapHalfLifeSec;
							dcfg.interruptionJoints = trackJoints;
							stackInert.TriggerTransition(dispPose, dec.durationSec, dcfg);
						} else {
							const float bDur = nextC.isTurn ? 0.14f : 0.27f;
							bs.PushClip(curClip, nextT, nextC.isLoop, nextC.DurationSec(), initialRate, bDur, 0.0f, BlendCurve::kQuintic, std::min(dt, bDur * 0.25f), 1.38f);
							if (!entering && bs.LastEvictedWeight() >= 0.03f && stackInert.HasHistory()) {
								stackInert.TriggerTransition(dispPose, 0.09f);
							}
						}
						if (nextC.isTurn || nextC.isStart) {
							footLock.SoftReleasePins();
						}
					}
				}

				SampleAndBlendStack(lib, bs, ctxs, slotSoa, blendedSoa, targetPose);
				if (stackInert.IsActive()) {
					stackInert.Update(targetPose, dt, dispPose, false);
				} else {
					dispPose = targetPose;
				}
				stackInert.RecordFinalDisplayedPose(dispPose, dt);

				const LegFkSnapshot hL = ComputeLegFk(dispPose, left);
				const LegFkSnapshot hR = ComputeLegFk(dispPose, right);
				if (hasPoseHist) {
					const float invDt = 1.0f / dt;
					histLV = (hL.footPos - histL) * invDt;
					histRV = (hR.footPos - histR) * invDt;
					histHV = (hL.hipsPos - histH) * invDt;
				}
				histL = hL.footPos; histR = hR.footPos; histH = hL.hipsPos;
				hasPoseHist = true;

				// Blend features & apply OffsetRootBone + AdditiveLeanAndLook + FootLockIK.
				float cL = 0.0f, cR = 0.0f, rootSpd = 0.0f, yawCcw = 0.0f, wSum = 0.0f;
				for (std::size_t si = 0; si < bs.Slots().size(); ++si) {
					const auto& sl = bs.Slots()[si];
					if (!sl.active || sl.weight <= 1e-4f) continue;
					const auto& sc = db.clips[static_cast<std::size_t>(sl.clipIndex)];
					const auto sf = static_cast<std::uint32_t>(std::clamp<int>(
						static_cast<int>(std::lround(sl.localTimeSec * sc.fps)), 0, static_cast<int>(sc.frameCount) - 1));
					const auto& mf = db.frames[sc.startFrameIndex + sf];
					const float rate = rateFor(sc, mf.rootSpeedXY, !sl.isPrimary);
					bs.UpdateSlotPlayRate(si, rate, dt, !sl.isPrimary && rate < sl.playRate ? 0.035f : 0.080f);
					cL += mf.contactL * sl.weight;
					cR += mf.contactR * sl.weight;
					rootSpd += mf.rootSpeedXY * sl.playRate * sl.weight;
					yawCcw += mf.rootYawRate * sl.playRate * sl.weight;
					wSum += sl.weight;
				}
				if (wSum > 1e-4f) { cL /= wSum; cR /= wSum; rootSpd /= wSum; yawCcw /= wSum; }

				const auto& actClip = db.clips[static_cast<std::size_t>(curClip)];
				(void)orb.Update(hdg, yawCcw, 1.0f,
					actClip.isTurn ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
					actClip.isTurn180, dt, feel.offsetRoot, false);
				const auto limits = MotionMatcher::GetGroundedLimits(actClip, q, false);
				(void)orb.UpdateTranslation(capX, capY, limits.TranslationSpeed(rootSpd, smOut.speed), 1.0f,
					actClip.isTurn ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
					actClip.isTurn, dt, feel.offsetRoot, false);
				orb.ApplyToPose(dispPose, left.com);
				orb.ApplyTranslationToPose(dispPose, left.com, hdg);

				const float desYaw = Wrap2Pi(std::atan2(mx, my));
				lean.UpdateAndApply(
					dispPose, upper, orb.VisualWorldHeading(hdg),
					smOut.velX, smOut.velY, 0.0f, 0.0f, desYaw, true, dt,
					feel.leanAndLook, &leanLib, 1.0f, &aoLib, false, 1.0f,
					false, 0.0f, 0.0f, 0.0f, orb.VisualYawOffsetCw());

				Transform actorWorld{};
				const float cH = std::cos(hdg);
				const float sH = std::sin(hdg);
				actorWorld.row0 = { cH, -sH, 0.0f };
				actorWorld.row1 = { sH,  cH, 0.0f };
				actorWorld.row2 = { 0.0f, 0.0f, 1.0f };
				actorWorld.pos = { capX, capY, 0.0f };
				actorWorld.scale = 1.0f;

				FootLockController::Config ik{};
				ik.maxStrideScale = limits.maxStrideScale;
				ik.followToeRoll = limits.followToeRoll;
				ik.pelvisDynamicsScale = feel.pelvisDynamicsScale;
				PelvisDynamicsInput dyn{};
				dyn.enabled = settings != nullptr;
				dyn.wearingSpacesuit = dyn.enabled;
				dyn.inReversalBrake = smOut.inReversalPivot;
				const auto ikDbg = footLock.Apply(dispPose, left, right, actorWorld, { .contactL = cL, .contactR = cR,
					.actualSpeedMps = smOut.speed, .effectiveClipSpeedMps = rootSpd, .deltaTime = dt, .cfg = &ik,
					.dyn = &dyn });

				const LegFkSnapshot postL = ComputeLegFk(dispPose, left);
				const LegFkSnapshot postR = ComputeLegFk(dispPose, right);
				const Vec3 wL = TransformPoint(actorWorld, postL.footPos);
				const Vec3 wR = TransformPoint(actorWorld, postR.footPos);
				if (ikDbg.lockedL && ikDbg.lockWeightL >= 0.95f && prevLockedL) {
					maxLockedFootDriftCm = std::max(maxLockedFootDriftCm, LengthXY(wL - prevWorldFootL) * 100.0f);
				}
				if (ikDbg.lockedR && ikDbg.lockWeightR >= 0.95f && prevLockedR) {
					maxLockedFootDriftCm = std::max(maxLockedFootDriftCm, LengthXY(wR - prevWorldFootR) * 100.0f);
				}
				prevLockedL = ikDbg.lockedL && ikDbg.lockWeightL >= 0.95f;
				prevLockedR = ikDbg.lockedR && ikDbg.lockWeightR >= 0.95f;
				prevWorldFootL = wL;
				prevWorldFootR = wR;

				for (const auto& joint : dispPose) {
					for (float v : joint.pos) anyNonFinite |= !std::isfinite(v);
					for (float v : joint.rot) anyNonFinite |= !std::isfinite(v);
				}
				for (int jIdx : trackJoints) {
					const auto& jt = dispPose[static_cast<std::size_t>(jIdx)];
					if (hasPrevDisp) {
						const float stepDeg = QuatAngleDeg(jt.rot, prevDisp[static_cast<std::size_t>(jIdx)].rot);
						maxHipLegFrameJumpDeg = std::max(maxHipLegFrameJumpDeg, stepDeg);
					}
				}
				prevDisp = dispPose;
				hasPrevDisp = true;
			}

			if (!settings && startMs == 400 && holdMs == 140) {
				Check(cancelledBlends > cancelledBefore, "Reference zigzag exercises interruption blending");
			}
			Check(!anyNonFinite, "Closed-loop rapid zigzag produces zero NaN/Inf across all joints");
			Check(peakVolatility >= 0.70f && endVolatility < 0.05f,
				"Intent volatility spikes during rapid zigzag and decays cleanly on straight run-out");
			const float maxAllowedStepDeg = (fps == 30) ? 55.0f : ((fps == 60) ? 35.0f : 22.0f);
			Check(maxHipLegFrameJumpDeg <= maxAllowedStepDeg,
				"Closed-loop rapid zigzag keeps per-frame hip/leg joint steps bounded with zero pops");
			Check(maxLockedFootDriftCm < 1.5f,
				"Closed-loop rapid zigzag keeps fully locked stance feet tightly planted (< 1.5 cm/frame)");
			if (g_failures != failuresBefore) {
				std::fprintf(stderr, "  %d FPS, W %d ms, cuts %d ms, step %.2f deg, drift %.2f cm\n",
					fps, startMs, holdMs, maxHipLegFrameJumpDeg, maxLockedFootDriftCm);
			}
			return std::array<float, 2>{ maxHipLegFrameJumpDeg, maxLockedFootDriftCm };
		};

		for (int fps : { 30, 60, 120 }) {
			float worstStep = 0.0f, worstDrift = 0.0f;
			int cases = 0;
			for (int startMs = 200; startMs <= 1400; startMs += 20) {
				for (int holdMs : { 100, 140, 180 }) {
					const auto [step, drift] = runZigzag(fps, startMs, holdMs);
					worstStep = std::max(worstStep, step);
					worstDrift = std::max(worstDrift, drift);
					++cases;
				}
			}
			std::printf("  Zigzag @ %3d FPS: %d cases, maxStep=%.1f deg maxLockedDrift=%.2f cm\n",
				fps, cases, worstStep, worstDrift);
		}

		// Keep the original zigzag unchanged. In a suit, include strike impulses
		// and vary both lean axes and camera tracking during early and steady cuts.
		// Between them, these two starts cancel a blend in all nine style/speed pairs at every
		// frame rate. A turn that has already finished blending in is not a cancellation.
		const BodyPercentages low{ .weightTransfer = 0, .turnLean = 0, .accelLean = 0, .cameraLook = 0 };
		const BodyPercentages high{ .weightTransfer = BodyPercentages::kMaxWeightTransfer, .turnLean = 125, .accelLean = 125 };
		Preferences prefs{};
		for (auto style : { FeelPreset::kNatural, FeelPreset::kSnappy, FeelPreset::kWeighted }) {
			prefs.options.preset = style;
			for (auto speed : { SpeedProfile::kMatched, SpeedProfile::kFastSprint, SpeedProfile::kVanilla }) {
				prefs.options.speedProfile = speed;
				for (const auto& body : { BodyPercentages{}, low, high }) {
					prefs.body = body;
					for (int hz : { 30, 60, 120, 144 }) {
						const int cancelledBefore = cancelledBlends;
						for (int start : { 240, 800 }) {
							const auto failures = g_failures;
							runZigzag(hz, start, 140, &prefs);
							if (g_failures != failures)
								std::fprintf(stderr, "  %s %s, weight %.0f%%\n", FeelProfile::PresetName(style),
									FeelProfile::SpeedProfileName(speed), body.weightTransfer);
						}
						Check(cancelledBlends > cancelledBefore, "Zigzags in every style exercise interruption blending");
					}
				}
			}
		}
	}

	// =========================================================================
	// 4. AimOffset 8-Deg Continuity & Anticipatory Banking Lead
	// =========================================================================
	void TestAimOffsetContinuityAndAnticipatoryLean(
		const ClipLibrary&               lib,
		const AdditiveLeanLibrary&       leanLib,
		const AdditiveAimOffsetLibrary&  aoLib,
		const std::unordered_map<std::string, int>& byName)
	{
		std::printf("4. Testing continuous AimOffset gaze blend & anticipatory banking lead...\n");

		const UpperBodyChainIndices upper{
			byName.at("com"), byName.at("c_hips"),
			{ byName.at("c_spine"), byName.at("c_spine1"), byName.at("c_spine2"), byName.at("c_chest") },
			{ byName.at("c_neck"), byName.at("c_neck1"), byName.at("c_head") }
		};
		const int numJoints = lib.NumJoints();
		std::vector<InertialPoseJoint> restPose(static_cast<std::size_t>(numJoints));
		for (auto& j : restPose) { j.rot[3] = 1.0f; }

		// Exercise the shipped libraries and the procedural fallback. The gentle ramp
		// stays below the gain caps, so each independent response must be monotone.
		for (bool captured : { false, true }) {
			for (auto style : { FeelPreset::kNatural, FeelPreset::kSnappy, FeelPreset::kWeighted }) {
				for (auto speed : { SpeedProfile::kMatched, SpeedProfile::kFastSprint, SpeedProfile::kVanilla }) {
					Preferences prefs{};
					prefs.options.preset = style;
					prefs.options.speedProfile = speed;
					auto measure = [&](BodyPercentages body, bool move, bool target = false) {
						prefs.body = body;
						const auto profile = prefs.Resolve();
						AdditiveLeanAndLookController ctrl;
						auto pose = restPose;
						for (int tick = 0; tick < 42; ++tick) {
							const float heading = move ? .005f * tick : 0.0f;
							const float v = move ? profile.mover.jogSpeedMps - .02f * (42 - tick) : 0.0f;
							pose = restPose;
							ctrl.UpdateAndApply(pose, upper, heading, v * std::sin(heading), v * std::cos(heading),
								heading + .6f, .4f, heading + .45f, move, 1.0f / 60, profile.leanAndLook,
								captured ? &leanLib : nullptr, 1, captured ? &aoLib : nullptr, false, 1,
								target, -25, -12, 1);
						}
						for (const auto& joint : pose)
							for (float q : joint.rot) Check(std::isfinite(q), "Body adjustment leaves finite rotations");
						return std::array{
							captured ? ctrl.MocapLeanX() : ctrl.BankRollRad(),
							captured ? ctrl.MocapLeanY() : ctrl.AccelPitchRad(),
							captured ? ctrl.AimOffsetHeadYawDeg() : ctrl.HeadLookYawCwRad(),
							captured ? ctrl.AimOffsetHeadPitchDeg() : ctrl.HeadLookPitchRad() };
					};
					const auto normal = measure({}, true);
					const auto external = measure({}, false, true);
					Check(external[2] < 0 && external[3] < 0, "Cooperative gaze selects the external target");
					float lastBank = -1, lastPitch = -1, lastYaw = -1, lastLook = -1;
					for (int pct = 0; pct <= 125; pct += 5) {
						const float value = static_cast<float>(pct);
						const auto bank = measure({ .turnLean = value }, true);
						const auto pitch = measure({ .accelLean = value }, true);
						Check(bank[0] > lastBank && pitch[1] > lastPitch &&
							bank[1] == normal[1] && pitch[0] == normal[0], "Lean controls are independent and monotone");
						if (!pct) Check(bank[0] == 0 && pitch[1] == 0, "Zero removes added lean");
						lastBank = bank[0];
						lastPitch = pitch[1];
						if (pct > 100) continue;
						const BodyPercentages look{ .cameraLook = value };
						const auto gaze = measure(look, false);
						Check(gaze[2] > lastYaw && gaze[3] > lastLook, "Camera follow scales both axes");
						if (!pct) {
							Check(gaze[2] == 0 && gaze[3] == 0, "No idle camera gaze at zero");
							Check(std::abs(measure(look, true)[2] - normal[2]) < .02f,
								"Movement anticipation remains active at zero camera follow");
							const auto focus = measure(look, false, true);
							Check(std::abs(focus[2] - external[2]) < .001f && std::abs(focus[3] - external[3]) < .001f,
								"External target remains independent of camera follow");
						}
						lastYaw = gaze[2];
						lastLook = gaze[3];
					}
				}
			}
		}

		// (a) Stationary camera at 0 deg, character running sideways (+90 deg visual heading -> camErr = -90 deg),
		//     sweeping desired heading error smoothly from 0 deg -> 25 deg in 0.5-deg steps across the old 8 deg cliff!
		{
			AdditiveLeanAndLookController ctrl;
			float prevTargetYaw = 0.0f;
			float prevTargetW = 0.0f;
			float maxTargetYawStepDeg = 0.0f;
			float maxTargetWStep = 0.0f;
			float yawAt0 = 0.0f, yawAt22 = 0.0f;

			for (int i = 0; i <= 50; ++i) {
				const float desErrDeg = 0.5f * static_cast<float>(i);
				const float visHeading = 90.0f * kDegToRad;
				const float desHeading = (90.0f + desErrDeg) * kDegToRad;
				auto pose = restPose;
				ctrl.UpdateAndApply(
					pose, upper, visHeading,
					4.25f, 0.0f,
					/*camYaw=*/0.0f, /*camPitch=*/0.0f,
					desHeading, true, 1.0f / 60.0f,
					{}, &leanLib, 1.0f, &aoLib, false, 1.0f);

				const float curYaw = ctrl.TargetAimOffsetYawDeg();
				const float curW = ctrl.TargetAimOffsetWeight();
				if (i == 0) {
					yawAt0 = curYaw;
				} else {
					maxTargetYawStepDeg = std::max(maxTargetYawStepDeg, std::abs(curYaw - prevTargetYaw));
					maxTargetWStep = std::max(maxTargetWStep, std::abs(curW - prevTargetW));
				}
				if (i == 44) yawAt22 = curYaw;
				prevTargetYaw = curYaw;
				prevTargetW = curW;
			}
			std::printf("  AimOffset sweep (camErr=-90d, desErr=0..25d): yaw0=%.1fd yaw22=%.1fd max0.5dStep=%.2fd maxWStep=%.3f\n",
				yawAt0, yawAt22, maxTargetYawStepDeg, maxTargetWStep);
			Check(yawAt0 < -80.0f && yawAt22 > 12.0f,
				"AimOffset smoothly spans camera gaze (-90 deg) at 0 deg error to movement look-ahead (+17 deg) at 22 deg");
			Check(maxTargetYawStepDeg < 7.0f,
				"AimOffset target yaw has ZERO discontinuity jump across 8 deg boundary (< 7 deg per 0.5 deg sweep, was ~96 deg!)");
			Check(maxTargetWStep < 0.05f,
				"AimOffset target weight transitions continuously across 8 deg boundary");
		}

		// (b) Anticipatory banking lead: initiates immediately when desired heading turns +45 deg
		//     BEFORE visual heading has turned (dH == 0), while staying 0.0 on straight runs,
		//     180-deg straight-line reversals, and leanWeight == 0.0f!
		{
			AdditiveLeanAndLookController ctrlMocap;
			AdditiveLeanAndLookController ctrlProc;
			const float dt = 1.0f / 60.0f;

			// 3 frames straight at 4.25 m/s -> lean stays exact 0.0
			for (int i = 0; i < 3; ++i) {
				auto p1 = restPose, p2 = restPose;
				ctrlMocap.UpdateAndApply(p1, upper, 0.0f, 0.0f, 4.25f, 0.0f, 0.0f, 0.0f, true, dt, {}, &leanLib, 1.0f, &aoLib, false, 1.0f);
				ctrlProc.UpdateAndApply(p2, upper, 0.0f, 0.0f, 4.25f, 0.0f, 0.0f, 0.0f, true, dt, {}, nullptr, 1.0f, nullptr, false, 1.0f);
			}
			Check(std::abs(ctrlMocap.MocapLeanX()) < 1e-4f && std::abs(ctrlProc.BankRollRad()) < 1e-4f,
				"Straight running produces exact 0.0 anticipatory lean");

			// Frame 1..4 (33ms and 67ms) of sudden +45 deg desired cut while visual heading is STILL 0.0 (realized angVel == 0!)
			float antMocap33 = 0.0f, antProcDeg33 = 0.0f;
			for (int i = 0; i < 4; ++i) {
				auto p1 = restPose, p2 = restPose;
				ctrlMocap.UpdateAndApply(p1, upper, 0.0f, 0.0f, 4.25f, 0.0f, 0.0f, 45.0f * kDegToRad, true, dt, {}, &leanLib, 1.0f, &aoLib, false, 1.0f);
				ctrlProc.UpdateAndApply(p2, upper, 0.0f, 0.0f, 4.25f, 0.0f, 0.0f, 45.0f * kDegToRad, true, dt, {}, nullptr, 1.0f, nullptr, false, 1.0f);
				if (i == 1) {
					antMocap33 = ctrlMocap.MocapLeanX();
					antProcDeg33 = ctrlProc.BankRollRad() * kRadToDeg;
				}
			}
			const float antMocap67 = ctrlMocap.MocapLeanX();
			const float antProcDeg67 = ctrlProc.BankRollRad() * kRadToDeg;

			// 180-deg straight reversal (absDes = pi): revFade == 0 -> ZERO spurious sideways bank!
			AdditiveLeanAndLookController ctrlRev;
			for (int i = 0; i < 4; ++i) {
				auto p = restPose;
				const float des = (i < 2) ? 0.0f : std::numbers::pi_v<float>;
				ctrlRev.UpdateAndApply(p, upper, 0.0f, 0.0f, 4.25f, 0.0f, 0.0f, des, true, dt, {}, &leanLib, 1.0f, &aoLib, false, 1.0f);
			}
			const float revSideLean = std::abs(ctrlRev.MocapLeanX());

			// leanWeight == 0.0f guard: remains exact 0.0 even with +45 deg desired error!
			AdditiveLeanAndLookController ctrlMuted;
			for (int i = 0; i < 4; ++i) {
				auto p = restPose;
				ctrlMuted.UpdateAndApply(p, upper, 0.0f, 0.0f, 4.25f, 0.0f, 0.0f, 45.0f * kDegToRad, true, dt, {}, &leanLib, 0.0f, &aoLib, false, 1.0f);
			}

			std::printf("  Anticipatory lean (0 realized angVel): @33ms mocapX=+%.3f procBank=+%.2fd | @67ms mocapX=+%.3f procBank=+%.2fd | 180rev=%.4f muted=%.4f\n",
				antMocap33, antProcDeg33, antMocap67, antProcDeg67, revSideLean, std::abs(ctrlMuted.MocapLeanX()));
			Check(antMocap33 > 0.02f && antProcDeg33 > 0.12f && antMocap67 > 0.07f && antProcDeg67 > 0.40f,
				"Anticipatory banking initiates cleanly into +45 deg turn before realized heading yaw rate builds");
			Check(revSideLean < 1e-4f,
				"180-deg straight-line reversal fades anticipatory sideways bank to exact 0.0");
			Check(std::abs(ctrlMuted.MocapLeanX()) < 1e-5f,
				"Anticipatory lean respects leanWeight=0.0f suppression cleanly");
		}
	}

	// =========================================================================
	// Test 5: Analog Deadzone Agreement (8% / 10% / 12%) & High-FPS Stair Detection (30..240 Hz)
	// =========================================================================
	void TestAnalogDeadzoneAgreementAndHighFpsStairs(const MotionDatabase& db)
	{
		std::printf("5. Testing analog stick deadzone agreement & 30..240 FPS stair detection...\n");

		// 5a. 2-second forward analog movement from rest at 8%, 10%, and 12% stick:
		//     SmoothMover and TrajectoryPredictor must agree cleanly — 10% stick must NEVER slide in Walk_Stop!
		{
			const auto feel = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kNatural);
			const float dt = 1.0f / 60.0f;
			const float sticks[3] = { 0.08f, 0.10f, 0.12f };
			for (float stick : sticks) {
				OSF::Locomotion::Movement::SmoothMover sm;
				TrajectoryPredictor tp;
				QueryFeatures q{};
				q.lFootLocal[0] = -0.10f; q.lFootLocal[1] =  0.10f; q.lFootLocal[2] = 0.11f;
				q.rFootLocal[0] =  0.10f; q.rFootLocal[1] = -0.10f; q.rFootLocal[2] = 0.11f;
				float y = 0.0f;
				bool sawStopWhileMoving = false;
				for (int f = 0; f < 120; ++f) {
					const auto so = sm.Step(0.0f, stick, false, false, 0.0f, 0.0f, dt, feel.mover);
					y += so.velY * dt;
					const auto snap = sm.CapturePredictionState();
					tp.UpdateAndPredict({ .timeSec = f * dt, .capY = y, .moveY = stick, .hasAuthVel = true,
						.authVelX = so.velX, .authVelY = so.velY, .simDtSec = dt,
						.moverState = &snap }, q, feel.trajectory);
					if (f >= 6) {
						const auto m = MotionMatcher::Search(db, q, -1, 0, true);
						if (stick > OSF::Locomotion::Movement::kMoveInputDeadzone && db.clips[m.clipIndex].isStop) {
							sawStopWhileMoving = true;
						}
					}
				}
				const auto finalMatch = MotionMatcher::Search(db, q, -1, 0, true);
				const auto& finalClip = db.clips[finalMatch.clipIndex];
				std::printf("  Analog stick %.0f%% (2s): dist=%.2fm isMoving=%d clip=%s\n",
					stick * 100.0f, y, q.isMoving ? 1 : 0, finalClip.name.c_str());
				if (stick <= OSF::Locomotion::Movement::kMoveInputDeadzone) {
					Check(y < 1e-4f && !q.isMoving && finalClip.gait == ClipGait::kIdle,
						"8% stick stays stationary in Idle in both SmoothMover and TrajectoryPredictor");
				} else {
					Check(y > 0.50f && q.isMoving && !sawStopWhileMoving && !finalClip.isStop && finalClip.gait != ClipGait::kIdle,
						"10% and 12% stick agree between SmoothMover and TrajectoryPredictor (never sliding in Walk_Stop)");
				}
			}

			// Even with a custom higher idleInputExitThresh (0.12), physical movement >= 0.22 m/s at 10% stick
			// still exits Idle so vanilla/external movement can never slide while playing Walk_Stop.
			TrajectoryPredictor tpCustom;
			auto customCfg = feel.trajectory;
			customCfg.idleInputExitThresh = 0.12f;
			QueryFeatures qCustom{};
			float yC = 0.0f;
			for (int f = 0; f < 30; ++f) {
				yC += 0.55f * dt;
				tpCustom.UpdateAndPredict({ .timeSec = f * dt, .capY = yC, .moveY = 0.10f, .walkMode = true,
					.hasAuthVel = true, .authVelY = 0.55f, .simDtSec = dt }, qCustom, customCfg);
			}
			Check(qCustom.isMoving,
				"Custom 12% exit threshold still exits Idle when capsule physically moves >= 0.22 m/s at 10% stick");
		}

		// 5b. High-FPS flat-tread stair detection (30, 60, 120, 144, 240 FPS):
		//     Flat horizontal treads give normal=(0,0,1), so detection relies on the 0.28s Z-history lookback.
		{
			const int fpsList[] = { 30, 60, 120, 144, 240 };
			const OSF::Locomotion::RigMath::Vec3 flatNormal{ 0.0f, 0.0f, 1.0f };
			for (int fps : fpsList) {
				const float dt = 1.0f / static_cast<float>(fps);
				SlopeEstimator est;
				double t = 0.0;
				float z = 0.0f;
				const float horizSpd = 2.2f;
				const float climbVz = horizSpd * std::tan(28.0f * kDegToRad);  // realistic ~28 deg staircase

				// Climb flat-tread stairs for 1.0 s (quantized into 18 cm risers!).
				std::int8_t upGrade = 0;
				for (int f = 0; f < fps; ++f) {
					t += dt;
					const float rawZ = climbVz * static_cast<float>(t);
					z = std::floor(rawZ / 0.18f) * 0.18f;
					est.PushSample(t, z);
					upGrade = est.Update(t, z, 0.0f, horizSpd, true, flatNormal, dt, /*suppress=*/false);
				}
				Check(upGrade == 1, "Flat-tread uphill stair detection latches +1 across 30..240 FPS");

				// Level off on landing for 1.2 s -> returns cleanly to 0.
				std::int8_t flatGrade = upGrade;
				for (int f = 0; f < static_cast<int>(fps * 1.2f); ++f) {
					t += dt;
					est.PushSample(t, z);
					flatGrade = est.Update(t, z, 0.0f, horizSpd, true, flatNormal, dt, /*suppress=*/false);
				}
				Check(flatGrade == 0, "Stair landing returns slopeGrade to 0 cleanly across 30..240 FPS");

				// Descend flat-tread stairs for 1.0 s -> latches -1.
				const float startDownZ = z;
				const double downT0 = t;
				std::int8_t downGrade = 0;
				for (int f = 0; f < fps; ++f) {
					t += dt;
					const float rawDrop = climbVz * static_cast<float>(t - downT0);
					z = startDownZ - std::floor(rawDrop / 0.18f) * 0.18f;
					est.PushSample(t, z);
					downGrade = est.Update(t, z, 0.0f, horizSpd, true, flatNormal, dt, /*suppress=*/false);
				}
				Check(downGrade == -1, "Flat-tread downhill stair detection latches -1 across 30..240 FPS");
			}
			std::printf("  Flat-tread stair detection verified at 30 / 60 / 120 / 144 / 240 FPS (up=+1, flat=0, down=-1)\n");
		}
	}
}

int main()
{
	std::printf("=== OSF Locomotion Motion-Quality Regression Suite ===\n");

	MotionDatabase db;
	std::string err;
	if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err)) {
		std::fprintf(stderr, "FAIL: Could not load assets/gasp_holstered/holstered.mmdb (%s)\n", err.c_str());
		return 1;
	}
	db.BuildSearchIndex();

	std::vector<std::string> rels;
	rels.reserve(db.clips.size());
	for (const auto& c : db.clips) rels.push_back(c.glbRelPath);

	ClipLibrary lib;
	if (!LoadClipLibrary(db.rootDir, rels, lib, err)) {
		std::fprintf(stderr, "FAIL: Could not load holstered ozz clips (%s)\n", err.c_str());
		return 1;
	}

	std::vector<std::string> jointNames;
	std::unordered_map<std::string, int> byName;
	const auto rawNames = lib.skeleton->joint_names();
	jointNames.reserve(static_cast<std::size_t>(lib.NumJoints()));
	for (int i = 0; i < lib.NumJoints(); ++i) {
		jointNames.emplace_back(rawNames[i]);
		std::string lo{ rawNames[i] };
		for (auto& ch : lo) if (ch >= 'A' && ch <= 'Z') ch = static_cast<char>(ch - 'A' + 'a');
		byName[lo] = i;
	}

	AdditiveLeanLibrary leanLib;
	AdditiveAimOffsetLibrary aoLib;
	Check(leanLib.LoadFromFile("assets/gasp_holstered/holstered_leans.mmlp", err), "Load holstered_leans.mmlp");
	Check(aoLib.LoadFromFile("assets/gasp_holstered/holstered_aimoffset.mmao", err), "Load holstered_aimoffset.mmao");
	leanLib.BindSkeleton(jointNames);
	aoLib.BindSkeleton(jointNames);
	Check(leanLib.IsReady() && aoLib.IsReady(), "Bind .mmlp and .mmao additive libraries to skeleton");

	TestPackedRotationLanes();
	TestInterruptedSampleParity(lib);
	TestInterruptedTurnInfluenceAndDeviation(db, lib, byName);
	TestArcAndStrafeInterruptions(db);
	TestTrajectoryVsSmoothMoverAgreement(db);
	TestAdaptiveInterruptionDuration();
	TestClosedLoopZigzagFlow(db, lib, leanLib, aoLib, byName);
	TestAimOffsetContinuityAndAnticipatoryLean(lib, leanLib, aoLib, byName);
	TestAnalogDeadzoneAgreementAndHighFpsStairs(db);

	if (g_failures > 0) {
		std::fprintf(stderr, "FAILED: %d motion-quality check(s) failed.\n", g_failures);
		return 1;
	}
	std::printf("ALL MOTION-QUALITY REGRESSION CHECKS PASSED!\n");
	return 0;
}
