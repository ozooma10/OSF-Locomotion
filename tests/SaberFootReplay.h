#pragma once

#include "Animation/FootLockIK.h"
#include "Animation/StopFootLock.h"
#include "Telemetry/BoneTrace.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

namespace OSF::Locomotion::SaberFootReplay
{
	using RigMath::Vec3;
	using Toes = std::array<Vec3, 2>;

	// Score the same world-space toes over fixed windows, even when the new solver
	// releases earlier. Travel above the ground counts as a step, not a skid.
	struct Motion
	{
		float path = 0.f;
		float lowPath = 0.f;
		float maxDrift = 0.f;
		float maxKink = 0.f;
	};

	inline Motion Measure(const std::vector<Toes>& track, int side, int first, int last)
	{
		Motion result{};
		auto previous = track[first][side] - track[first - 1][side];
		for (int i = first + 1; i <= last; ++i) {
			const auto from = track[i - 1][side];
			const auto to = track[i][side];
			const auto step = to - from;
			result.path += LengthXY(step);
			if ((from.z + to.z) * .5f < .04f) result.lowPath += LengthXY(step);
			result.maxDrift = std::max(result.maxDrift, LengthXY(to - track[first][side]));
			result.maxKink = std::max(result.maxKink, LengthXY(step - previous));
			previous = step;
		}
		return result;
	}

	// Private F4 fixture bones_20261230_143059.bin. The trace stores FK, not
	// animation channels. Rebuild only the two parent chains feeding the solver.
	inline int Run(const std::filesystem::path& path)
	{
		using namespace Animation;
		using namespace Telemetry;
		BoneTraceHeader header{};
		std::vector<BoneTraceFrame> frames;
		std::string error;
		if (!ReadBoneTraceFile(path, header, frames, error) || frames.size() != 441 ||
		    frames.front().engineFrameStamp == frames.back().engineFrameStamp ||
		    std::abs(frames[281].timeSec - 4.6834) > .001 || std::abs(frames[374].timeSec - 6.2336) > .001) {
			std::fprintf(stderr, "Need the 441-frame 143059 saber capture. %s\n", error.c_str());
			return 2;
		}
		constexpr auto warp = static_cast<unsigned>(BoneTraceStage::kPostWarp);
		constexpr auto world = static_cast<unsigned>(BoneTraceStage::kFinalWorld);
		constexpr LegChainIndices legs[]{ { 0, 1, 8, 9, 10, 11 }, { 0, 1, 12, 13, 14, 15 } };
		const auto point = [](const BonePose& p) { return Vec3{ p.pos[0], p.pos[1], p.pos[2] }; };
		std::vector<Toes> recorded(frames.size()), replay(frames.size());
		std::vector<float> recordedYaw(frames.size()), replayYaw(frames.size());
		std::vector<Math::PoseJoint> pose(kBoneTraceBoneCount);
		FootLockController controller;
		FootLockController::Config cfg{};
		cfg.EnableBallPivots();
		cfg.minAnkleFloorZ = .095f;
		cfg.swingClearance = kMovingBootClearanceM;
		const TerrainInput ground{ { .valid = true }, { .valid = true } };
		Vec3 previous{};
		for (std::size_t i = 0; i < frames.size(); ++i) {
			const auto& frame = frames[i];
			constexpr unsigned required = 0xff03;  // COM, hips, thighs to toes
			float matrix[16]{};
			RigMath::QuatToMatrix3x3(frame.actorRoot.rot, matrix);
			std::copy_n(frame.actorRoot.pos, 3, matrix + 12);
			matrix[15] = frame.actorRootScale;
			const auto root = RigMath::ReadNiTransform(matrix);
			if (!root || frame.frameIndex != i || frame.bankMode != 2 ||
			    (frame.validBoneMask[warp] & frame.validBoneMask[world] & required) != required ||
			    !(frame.simDtSec > 0.f && frame.simDtSec <= .1f)) {
				std::fprintf(stderr, "Incomplete saber frame %zu\n", i);
				return 2;
			}
			const auto* stage = frame.stages[warp];
			const BonePose identity{};
			for (const int j : { 0, 1, 8, 9, 10, 11, 12, 13, 14, 15 }) {
				const auto& parent = j == 0 ? identity : stage[j == 8 || j == 12 ? 1 : j - 1];
				float inverse[4];
				Math::QuatConj(parent.rot, inverse);
				const auto local = RigMath::QuatRotate(inverse, point(stage[j]) - point(parent));
				pose[j] = { { local.x, local.y, local.z } };
				Math::QuatMul(inverse, stage[j].rot, pose[j].rot);
			}
			// The trace lacks smoothed velocity and the composed contact curves.
			// Estimate travel from the root and use the recorded latch bits as
			// binary contacts. Let Apply compute its own weights, pins and release.
			Vec3 stride{ 0.f, 1.f, 0.f };
			if (i && frame.cmdSpeedXY > .85f) {
				const auto travel = RigMath::InversePoint(*root, previous);
				if (LengthXY(travel) > .001f)
					stride = travel * ((travel.y < 0.f ? -1.f : 1.f) / LengthXY(travel));
			}
			previous = root->pos;
			(void)controller.Apply(pose, legs[0], legs[1], *root, {
				.contactL = (frame.flags & BoneTraceFlags::kFootLockedL) ? 1.f : 0.f,
				.contactR = (frame.flags & BoneTraceFlags::kFootLockedR) ? 1.f : 0.f,
				.actualSpeedMps = frame.cmdSpeedXY,
				.effectiveClipSpeedMps = frame.effectiveRootSpeed,
				.deltaTime = frame.simDtSec,
				.cfg = &cfg,
				.strideDirLocal = stride,
				.terrain = &ground,
			});
			const auto feet = ComputeLegPairFk(pose, legs[0], legs[1]);
			for (int side = 0; side < 2; ++side) {
				const auto& fk = feet[side];
				const int toe = legs[side].toe;
				const auto& t = pose[toe].pos;
				const auto arm = RigMath::QuatRotate(fk.footRot, { t[0], t[1], t[2] });
				replay[i][side] = TransformPoint(*root, fk.footPos + arm);
				recorded[i][side] = point(frame.stages[world][toe]);
				if (side == 1) {
					const auto before = recorded[i][side] - point(frame.stages[world][legs[side].foot]);
					const auto after = RigMath::RotateRowVec(*root, arm);
					recordedYaw[i] = std::atan2(before.y, before.x);
					replayYaw[i] = std::atan2(after.y, after.x);
				}
				if (!recorded[i][side].IsFinite() || !replay[i][side].IsFinite()) {
					std::fprintf(stderr, "Invalid toe position at frame %zu\n", i);
					return 1;
				}
			}
		}

		std::puts("Horizontal toe motion in cm, recorded -> replay (inferred contacts, flat ground).");
		std::puts("Low path uses midpoint height < 4 cm. Kink is the largest change in displacement per tick.");
		int failures = 0;
		const auto check = [&](const char* event, int side, int start, int end, float Motion::*metric, float limit) {
			const auto a = Measure(recorded, side, start, end);
			const auto b = Measure(replay, side, start, end);
			const bool pass = b.*metric <= (limit > 0.f ? limit : a.*metric - .005f);
			std::printf("%s %c %3d-%3d %-8s path %.2f->%.2f low %.2f->%.2f drift %.2f->%.2f kink %.2f->%.2f\n",
				pass ? "PASS" : "FAIL", side ? 'R' : 'L', start, end, event,
				a.path * 100.f, b.path * 100.f, a.lowPath * 100.f, b.lowPath * 100.f,
				a.maxDrift * 100.f, b.maxDrift * 100.f, a.maxKink * 100.f, b.maxKink * 100.f);
			if (!pass) ++failures;
		};
		// Include the approach and departure so moving a jolt a tick
		// earlier, or a low slide a tick later, can't hide a regression.
		check("stutter", 0, 45, 52, &Motion::path, .02f);
		check("approach", 0, 117, 124, &Motion::maxKink, .12f);
		check("approach", 0, 237, 244, &Motion::maxKink, .12f);
		check("landing", 0, 121, 124, &Motion::maxKink, 0.f);
		check("landing", 0, 241, 244, &Motion::maxKink, 0.f);
		check("release", 0, 281, 284, &Motion::path, .02f);
		check("release", 1, 374, 378, &Motion::path, .02f);
		check("toe off", 0, 281, 290, &Motion::lowPath, .04f);
		check("toe off", 1, 374, 388, &Motion::lowPath, .04f);
		check("push", 0, 281, 290, &Motion::maxKink, .07f);
		check("push", 1, 374, 388, &Motion::maxKink, .055f);
		check("turn in", 0, 92, 103, &Motion::maxKink, .09f);
		check("pivot", 0, 92, 103, &Motion::maxDrift, .01f);
		check("pivot", 1, 320, 334, &Motion::maxDrift, .01f);
		// A fixed ball can hide a twisting boot. Measure the right foot
		// through the whole plant and check the first airborne steps too.
		const auto turn = [](const std::vector<float>& yaw, int start, int end) {
			float total = 0.f, peak = 0.f;
			for (int i = start + 1; i <= end; ++i) {
				const float step = std::abs(Math::WrapPi(yaw[i] - yaw[i-1])) * (180.f / Math::kPi);
				total += step;
				peak = std::max(peak, step);
			}
			return std::pair{ total, peak };
		};
		const auto [oldTurn, oldPeak] = turn(recordedYaw, 320, 334);
		const auto [newTurn, newPeak] = turn(replayYaw, 320, 334);
		const float oldRelease = turn(recordedYaw, 334, 342).second;
		const float newRelease = turn(replayYaw, 334, 342).second;
		const bool smooth = newTurn < 55.f && newPeak < 12.f && newRelease < oldRelease + 2.f;
		std::printf("%s R 320-334 yaw %.1f->%.1f deg, peak %.1f->%.1f deg/tick, departure peak %.1f->%.1f deg/tick\n",
			smooth ? "PASS" : "FAIL", oldTurn, newTurn, oldPeak, newPeak, oldRelease, newRelease);
		if (!smooth) ++failures;
		return failures ? 1 : 0;
	}
}
