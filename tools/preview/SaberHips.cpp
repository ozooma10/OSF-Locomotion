#include "SaberHips.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace OSF::Locomotion::Offline
{
	using namespace Animation;
	using Math::PoseJoint;
	using RigMath::Vec3;

	namespace
	{
		constexpr float kDeg = Math::kDegToRad;
		constexpr float kRunMps = 4.0f;  // From here on a run counts as a full one.

		// From the hips that the legs have. Above the first share of it a turn gets softer.
		constexpr float kStandTurnRad = 55.0f * kDeg, kRunTurnRad = 40.0f * kDeg, kSoftFrom = 0.6f;
		constexpr float kAimShare = 0.55f;       // Of the aim, the rest is up to the waist.
		constexpr float kLegReach = 0.985f, kReachDropM = 0.08f;
		// Between the hips and the chest.
		constexpr float kWaistFreeRad = 40.0f * kDeg, kWaistMostRad = 65.0f * kDeg;

		constexpr float kSlowest = 0.75f, kFastest = 1.35f;
		constexpr float kAfterStepSec = 0.02f;   // The weight is on the foot when the blade lands.
		constexpr float kPaceHalfLifeSec = 0.04f;
		constexpr float kSameStepSec = 0.12f;

		// Headings here are counterclockwise from ahead, like the rotations.
		[[nodiscard]] float YawOf(const float (&rot)[4], const Vec3& axis) noexcept
		{
			const auto way = RigMath::QuatRotate(rot, axis);
			return std::atan2(-way.x, way.y);
		}
		constexpr Vec3 kHipsAhead{ 0.0f, -1.0f, 0.0f }, kChestAhead{ 0.0f, 1.0f, 0.0f };

		void TurnBefore(const float (&turn)[4], float (&rot)[4]) noexcept
		{
			Math::QuatMul(turn, rot, rot);
			Math::QuatNormalize(rot);
		}
	}

	Vec2 SaberHips::Apply(std::vector<PoseJoint>& pose, const SaberPose& slash, float speedMps, float aimRad, Vec2 lean)
	{
		const auto& wanted = slash.SlashHips();
		if (wanted.share <= 0.0f) return {};
		lean = lean * wanted.share;
		const auto before = ComputeLegPairFk(pose, m_left, m_right);
		const float run = std::clamp(speedMps / kRunMps, 0.0f, 1.0f);
		auto& com = pose[static_cast<std::size_t>(m_waist.com)];

		const float most = std::lerp(kStandTurnRad, kRunTurnRad, run);
		const float aim = -aimRad * wanted.share;
		const float turned = Math::SoftClampKnee(wanted.turnRad + kAimShare * aim, kSoftFrom * most, most);
		float turn[4];
		Math::QuatYawZ(turned, turn);
		TurnBefore(turn, com.rot);
		com.pos[0] += lean.x;
		com.pos[1] += lean.y;
		com.pos[2] -= wanted.sinkM;

		// The legs keep their feet and the way their knees point.
		const auto after = ComputeLegPairFk(pose, m_left, m_right);
		auto moved = before;
		float drop = 0.0f;
		for (std::size_t i = 0; i < moved.size(); ++i) {
			auto& leg = moved[i];
			const Vec3 by = after[i].thighPos - leg.thighPos;
			for (auto* joint : { &leg.thighPos, &leg.calfPos, &leg.footPos }) *joint = *joint + by;
			std::copy_n(after[i].hipsRot, 4, leg.hipsRot);
			const Vec3  toFoot = before[i].footPos - leg.thighPos;
			const float reach = std::max((leg.upperLen + leg.lowerLen) * kLegReach, RigMath::Length(before[i].footPos - before[i].thighPos));
			const float flat = RigMath::LengthXY(toFoot);
			drop = std::max(drop, -toFoot.z - std::sqrt(std::max(0.0f, reach * reach - flat * flat)));
		}
		drop = std::min(drop, kReachDropM);
		com.pos[2] -= drop;
		for (std::size_t i = 0; i < moved.size(); ++i) {
			for (auto* joint : { &moved[i].thighPos, &moved[i].calfPos, &moved[i].footPos }) joint->z -= drop;
			(void)SolveTwoBoneLeg(pose, i == 0 ? m_left : m_right, before[i].footPos, nullptr, &moved[i]);
		}

		// The waist takes the rest of the turn, up to what one can.
		m_chest = slash.Joints();
		auto& chestCom = m_chest[static_cast<std::size_t>(m_waist.com)];
		std::copy_n(wanted.com, 4, chestCom.rot);
		float chest[4];
		std::copy_n(chestCom.rot, 4, chest);
		for (const int joint : { m_waist.spine0, m_waist.spine1, m_waist.spine2, m_waist.chest }) {
			Math::QuatMul(chest, m_chest[static_cast<std::size_t>(joint)].rot, chest);
		}
		const float twist = Math::WrapPi(YawOf(chest, kChestAhead) + aim - YawOf(before[0].hipsRot, kHipsAhead) - turned);
		Math::QuatYawZ(aim + (Math::SoftClampKnee(twist, kWaistFreeRad, kWaistMostRad) - twist) * wanted.share, turn);
		TurnBefore(turn, chestCom.rot);
		ApplyUpperBodyPreservation(pose, m_chest, m_waist, 0.30f);
		return lean;
	}

	float SaberTempo::Pace(const ClipSelectionState& legs, float left, float dt)
	{
		constexpr float kLookAheadSec = 0.9f;
		m_stepInSec -= dt;
		float best = -1.0f, nearest = 1e3f;
		const auto& motion = legs.ActiveBank().Motion().Database();
		if (legs.currentClip >= 0 && legs.playRate > 0.2f && left > 0.0f) {
			const auto& clip = motion.clips[static_cast<std::size_t>(legs.currentClip)];
			const int   last = static_cast<int>(clip.frameCount) - 1;
			const float at = legs.localTimeSec * clip.fps, perSec = clip.fps * legs.playRate;
			const auto  stands = [&](int frame, int foot) {
				const auto& of = motion.frames[clip.startFrameIndex + static_cast<std::uint32_t>(clip.isLoop ? frame % last : std::min(frame, last))];
				return (foot == 0 ? of.contactL : of.contactR) >= 0.5f;
			};
			for (int frame = static_cast<int>(at) + 1; last > 1; ++frame) {
				const float in = (static_cast<float>(frame) - at) / perSec;
				if (in > kLookAheadSec || (!clip.isLoop && frame > last)) break;
				if (!(stands(frame, 0) && !stands(frame - 1, 0)) && !(stands(frame, 1) && !stands(frame - 1, 1))) continue;
				const float pace = left / (in + kAfterStepSec);
				if (pace < kSlowest || pace > kFastest) continue;
				// The step chosen before stays the one, else the pace nearest to the clip's.
				const float off = std::abs(in - m_stepInSec) < kSameStepSec ? 0.0f : 1.0f + std::abs(std::log(pace));
				if (off >= nearest) continue;
				nearest = off;
				best = in;
			}
		}
		m_stepInSec = best;
		const float wanted = best >= 0.0f ? left / (best + kAfterStepSec) : 1.0f;
		m_pace = std::exchange(m_runs, true) ? m_pace + (wanted - m_pace) * Math::ExpAlpha(dt, kPaceHalfLifeSec) : wanted;
		return m_pace;
	}
}
