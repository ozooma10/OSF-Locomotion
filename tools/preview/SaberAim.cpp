#include "SaberAim.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Offline
{
	namespace
	{
		using Math::WrapPi;

		constexpr float kDeg = Math::kDegToRad;

		// Turning the body and the chest.
		constexpr float kLookHalfLifeSec = 0.06f, kLookRadS = 11.0f;
		constexpr float kMostYaw = 35.0f * kDeg, kYawStep = 2.5f * kDeg;
		constexpr float kAimHalfLifeSec = 0.035f, kAimRadS = 8.0f;
		constexpr float kRestHalfLifeSec = 0.10f;
		constexpr float kCameraHalfLifeSec = 0.05f;

		// A slash enters its windup this long before it lands, later if the blade first has to come around.
		constexpr std::array kWindupsSec{ 0.200f, 0.233f, 0.267f, 0.300f, 0.333f, 0.400f, 0.467f };
		constexpr float kUsualWindupSec = 0.233f;
		constexpr float kBladeMps = 10.0f;  // On its way into the slash.
		constexpr float kShortestBlendSec = 0.075f, kCleanSec = 0.07f;

		// What a choice costs.
		constexpr float kDeepM = 0.08f;           // The blade should pass this deep through a body.
		constexpr float kPerMissedM = 15.0f, kPerLeanM = 2.0f, kPerYaw = 0.25f / kMostYaw, kPerTurned = 0.5f / kMostYaw;
		constexpr float kPerLook = 0.5f / (60.0f * kDeg), kPerTravelM = 0.35f, kPerLateSec = 2.5f;
		constexpr float kRepeats = 0.5f, kFinishes = 0.6f;
		constexpr float kGivesUpM = 0.45f;        // Further off the slash is not meant for anybody.
		constexpr float kSeesRad = 65.0f * kDeg, kAsideRad = 120.0f * kDeg;  // From the camera at the press, from the body at the hit.
		constexpr float kFastSec = 0.075f;        // Before and after its hit a blade cuts. Later it only swings out.

		// The step is only for a run that does not lead away. Letting go or another direction ends it.
		constexpr float kStepM = 0.18f, kStepMps = 0.8f, kStepPerMps = 0.25f;
		constexpr float kLeanM = 0.14f, kLeanHalfLifeSec = 0.05f;  // Comes before the step.
		constexpr float kPushed = 0.25f, kKeepsRad = 12.0f * kDeg;
		constexpr float kClosesRad = 105.0f * kDeg;  // Around somebody counts, away from them does not.

		[[nodiscard]] Point Moved(const Point& a, const Point& by) noexcept { return { a[0] + by[0], a[1] + by[1], a[2] + by[2] }; }
		[[nodiscard]] Strike::Blade Moved(const Strike::Blade& blade, const Point& by) noexcept { return { Moved(blade.hilt, by), Moved(blade.tip, by) }; }

		// How far the tip travels from one blade to the other, on the way around that an arm takes.
		[[nodiscard]] float Travel(const Strike::Blade& a, const Strike::Blade& b) noexcept
		{
			float shift = 0.0f, dot = 0.0f;
			for (std::size_t axis = 0; axis < 3; ++axis) {
				shift += (a.hilt[axis] - b.hilt[axis]) * (a.hilt[axis] - b.hilt[axis]);
				dot += (a.tip[axis] - a.hilt[axis]) * (b.tip[axis] - b.hilt[axis]);
			}
			constexpr float kBlade = SaberFight::kBladeM;
			return std::sqrt(shift) + kBlade * std::acos(std::clamp(dot / (kBlade * kBlade), -1.0f, 1.0f));
		}
	}

	float SaberAim::Turned(float heading, float cameraYaw, float dt) const noexcept
	{
		constexpr float kBehindSec = kLookHalfLifeSec / 0.693f;  // Of a steady turn, without the lead.
		const float turn = WrapPi(cameraYaw + m_cameraRadS * kBehindSec - heading) * Math::ExpAlpha(dt, kLookHalfLifeSec);
		return Math::Wrap2Pi(heading + std::clamp(turn, -kLookRadS * dt, kLookRadS * dt));
	}

	SaberAim::Headings SaberAim::TurnsAhead(const Look& look) const noexcept
	{
		Headings headings;
		float    heading = Turned(look), camera = look.cameraYaw;
		for (auto& at : headings) {
			at = heading;
			camera += m_cameraRadS * Forecast::kStepSec;
			heading = Turned(heading, camera, Forecast::kStepSec);
		}
		return headings;
	}

	void SaberAim::Watch(float cameraYaw, float dt) noexcept
	{
		m_cameraRadS += (WrapPi(cameraYaw - m_cameraYaw) / dt - m_cameraRadS) * Math::ExpAlpha(dt, kCameraHalfLifeSec);
		m_cameraYaw = cameraYaw;
	}

	void SaberAim::Rest() noexcept
	{
		Release();
		m_yaw = 0.0f;
		m_lean = {};
	}

	void SaberAim::Release() noexcept
	{
		m_target = -1;
		m_stepLeftM = 0.0f;
	}

	Vec2 SaberAim::From(const Look& look, const Headings& headings, std::size_t dummy, float sec) const noexcept
	{
		const float step = std::clamp(sec / Forecast::kStepSec, 0.0f, static_cast<float>(Forecast::kSteps - 1));
		const auto  first = std::min(static_cast<std::size_t>(step), Forecast::kSteps - 2);
		const float share = step - static_cast<float>(first);
		const Vec2  at = look.way.at[first] + (look.way.at[first + 1] - look.way.at[first]) * share;
		const auto& who = m_fight.Dummies()[dummy];
		const Vec2  way = Offline::Turned(who.at + who.speed * std::min(sec, 0.25f) - at,
			-headings[first] - WrapPi(headings[first + 1] - headings[first]) * share);
		// Two bodies do not get closer than their collision lets them.
		const float distance = way.Length();
		return distance >= SaberFight::kApartM || distance < 1e-3f ? way : way * (SaberFight::kApartM / distance);
	}

	SaberAim::Solution SaberAim::Solve(const Look& look, const Headings& headings, const Encounter& encounter) const
	{
		// Finer than the fastest blade needs to cross a body.
		constexpr int kPerSec = 120;
		constexpr int kSpan = static_cast<int>(kFastSec * kPerSec);
		struct Moment
		{
			Vec2          way{};
			Strike::Blade blade{};
		};
		std::array<Moment, 2 * kSpan + 1> moments;
		std::size_t count = 0;
		for (int i = -kSpan; i <= kSpan; ++i) {
			const float sec = static_cast<float>(i) / kPerSec;
			if (encounter.toHitSec + sec < 0.0f) continue;
			moments[count++] = { From(look, headings, encounter.dummy, encounter.toHitSec + sec), Moved(encounter.strike->BladeAt(encounter.strike->hitSec + sec), look.hips) };
		}
		Solution best{ .missM = 1e3f, .cost = 1e3f };
		const int most = static_cast<int>(kMostYaw / kYawStep);
		for (int i = -most; i <= most; ++i) {
			const float yaw = static_cast<float>(i) * kYawStep;
			float miss = 1e3f;
			for (std::size_t k = 0; k < count; ++k) {
				miss = std::min(miss, SaberFight::Gap(moments[k].blade, Offline::Turned(moments[k].way, -yaw)));
			}
			const float shortM = std::max(0.0f, miss + kDeepM);
			const float cost = kPerLeanM * std::min(shortM, kLeanM) + kPerMissedM * std::max(0.0f, shortM - kLeanM) + kPerYaw * std::abs(yaw) + kPerTurned * std::abs(yaw - m_yaw);
			if (cost < best.cost) best = { yaw, miss, cost };
		}
		return best;
	}

	SaberFight::Cut SaberAim::Pick(const Look& look, const Strike::Blade& shown)
	{
		const auto lights = m_fight.Lights();
		const bool finishes = m_fight.ChainLength() + 1 == lights.size();
		const auto headings = TurnsAhead(look);
		SaberFight::Cut best{};
		float lowest = 1e6f;
		Release();
		for (std::size_t i = 0; i < lights.size(); ++i) {
			const auto& light = lights[i];
			for (const float wanted : kWindupsSec) {
				const float windup = std::min(wanted, light.hitSec), fromSec = light.hitSec - windup;
				const bool  whole = fromSec <= 0.0f;
				const float travel = Travel(Moved(light.BladeAt(fromSec), look.hips), shown);
				const float blendSec = std::max(travel / kBladeMps, kShortestBlendSec);
				if (blendSec > windup - kCleanSec && !whole) continue;
				const float cost = kPerTravelM * travel + kPerLateSec * std::abs(windup - kUsualWindupSec) + (i == m_last ? kRepeats : 0.0f) -
					(finishes ? kFinishes * light.downward : 0.0f);
				const SaberFight::Cut cut{ i, fromSec, std::min(blendSec, std::max(windup - kCleanSec, kShortestBlendSec)) };
				const auto take = [&](float total, int target) {
					if (total >= lowest) return;
					lowest = total;
					best = cut;
					m_target = target;
				};
				take(cost + kPerMissedM * (kDeepM + kGivesUpM), -1);
				for (std::size_t dummy = 0; dummy < SaberFight::kDummies; ++dummy) {
					if (std::abs(WrapPi((m_fight.Dummies()[dummy].at - look.way.at[0]).Heading() - look.cameraYaw)) > kSeesRad) continue;
					const Vec2  way = From(look, headings, dummy, windup);
					const float aside = std::abs(way.Heading());
					if (aside > kAsideRad || way.Length() > light.reachM + kGivesUpM + SaberFight::kBodyRadiusM) continue;
					const auto solution = Solve(look, headings, { &light, dummy, windup });
					if (solution.missM > kGivesUpM) continue;
					take(cost + solution.cost + kPerLook * aside, static_cast<int>(dummy));
				}
				if (whole) break;
			}
		}
		m_last = best.light;
		m_pressed = Offline::Turned(look.stick, -look.cameraYaw);
		m_stepLeftM = m_target >= 0 && look.stick.Length() > kPushed ? kStepM : 0.0f;
		return best;
	}

	void SaberAim::Follow(const Look& look)
	{
		const float dt = look.dt;
		const auto* strike = m_fight.Current();
		const bool  cuts = strike && !strike->wholeBody;
		const float toHit = cuts ? m_fight.SecToHit() : -1e3f;
		m_stepBy = {};
		if (toHit < -SaberFight::kReachToSec) Release();
		float wanted = 0.0f, halfLifeSec = kRestHalfLifeSec, leanHalfLifeSec = kRestHalfLifeSec;
		Vec2  lean{};
		if (m_target >= 0) {
			const auto dummy = static_cast<std::size_t>(m_target);
			if (m_fight.HasTouched(dummy)) return;  // The cut goes through. It does not chase the recoil.
			const auto headings = TurnsAhead(look);
			const auto solution = Solve(look, headings, { strike, dummy, toHit });
			if (solution.missM <= kGivesUpM) {
				wanted = solution.yaw;
				halfLifeSec = kAimHalfLifeSec;
				const Vec2  way = From(look, headings, dummy, std::max(toHit, 0.0f));
				const float shortM = std::max(solution.missM + kDeepM, 0.0f);
				lean = way.Limited(std::min(shortM, kLeanM));
				leanHalfLifeSec = kLeanHalfLifeSec;
				if (toHit > 0.0f) StepTo(look, Offline::Turned(way, look.heading), shortM - lean.Length());
			} else {
				Release();
			}
		}
		m_lean = m_lean + (lean - m_lean) * Math::ExpAlpha(dt, leanHalfLifeSec);
		m_yaw += std::clamp((wanted - m_yaw) * Math::ExpAlpha(dt, halfLifeSec), -kAimRadS * dt, kAimRadS * dt);
	}

	// No speed is left over from it, so a change of mind is answered at once.
	void SaberAim::StepTo(const Look& look, Vec2 way, float shortM)
	{
		if (look.stick.Length() <= kPushed || Offline::Between(Offline::Turned(look.stick, -look.cameraYaw), m_pressed) > kKeepsRad) m_stepLeftM = 0.0f;
		if (m_stepLeftM <= 0.0f || Offline::Between(look.velocity, way) > kClosesRad || Offline::Between(look.stick, way) > kClosesRad) return;
		m_stepBy = way.Limited(std::min({ shortM, m_stepLeftM, std::min(kStepMps, kStepPerMps * look.velocity.Length()) * look.dt }));
		m_stepLeftM -= m_stepBy.Length();
	}
}
