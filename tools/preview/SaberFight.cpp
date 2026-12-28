#include "SaberFight.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace OSF::Locomotion::Offline
{
	namespace
	{
		// Genesis's animation graph.
		constexpr double kComboKeptSec = 0.45;      // After a slash ended.
		constexpr double kSprintKeptSec = 0.135;
		constexpr float  kVaultFromMps = 1.5f;
		constexpr float  kEndBlendSec = 0.12f;
		constexpr std::size_t kLightAfterHeavy = 1;

		constexpr double kPressKeptSec = 0.35;      // A press this early still counts.

		// Contact is possible from three frames before a hit to five after it.
		constexpr float kReachFromSec = -3.0f / Strike::kFps, kReachToSec = 5.0f / Strike::kFps;
		constexpr float kBodyHeightM = 1.75f;

		// The game takes the enemy ahead of the body, not the one the blade meets. From recordings and its code. It is only
		// noted here: the dummies react to the blade.
		constexpr float kGameReachM = 3.2f, kGameHeavyReachM = 4.0f;
		constexpr float kGameConeRad = 35.0f * Math::kDegToRad;

		constexpr float kPushM = 0.45f, kHeavyPushM = 0.90f;
		constexpr float kPushHalfLifeSec = 0.05f, kReturnHalfLifeSec = 3.0f;
		constexpr float kRoundM = 0.9f, kRoundRadS = 1.2f;
		constexpr float kToRoundSec = 1.0f;         // From their place onto the circle and back.

		constexpr std::array<Vec2, SaberFight::kDummies> kHomes{ { { 0.0f, 4.0f }, { 3.4f, 5.6f }, { -3.6f, 3.4f }, { 2.8f, -1.6f }, { -1.4f, 8.2f } } };

		// How far the part of the blade at the height of a body stays from its middle.
		[[nodiscard]] float DistanceFrom(const float (&hilt)[3], const float (&tip)[3], Vec2 body) noexcept
		{
			float from = 0.0f, to = 1.0f;
			if (const float rise = tip[2] - hilt[2]; std::abs(rise) > 1e-4f) {
				const float low = -hilt[2] / rise, high = (kBodyHeightM - hilt[2]) / rise;
				from = std::max(from, std::min(low, high));
				to = std::min(to, std::max(low, high));
			} else if (hilt[2] < 0.0f || hilt[2] > kBodyHeightM) {
				return 1e3f;
			}
			if (from > to) return 1e3f;
			const Vec2 start{ hilt[0], hilt[1] }, along = Vec2{ tip[0], tip[1] } - start, away = body - start;
			const float length = along.x * along.x + along.y * along.y;
			const float at = std::clamp(length > 1e-8f ? (away.x * along.x + away.y * along.y) / length : 0.0f, from, to);
			return (away - along * at).Length();
		}
	}

	SaberFight::SaberFight(const SaberMoves& moves)
		: m_moves(moves)
	{
		for (std::size_t i = 0; i < kDummies; ++i) m_dummies[i] = { .home = kHomes[i], .at = kHomes[i] };
	}

	void SaberFight::Update(const Input& in)
	{
		MoveDummies(in);
		if (in.light && !m_lightHeld) m_lightAtSec = in.nowSec;
		if (in.heavy && !m_heavyHeld) m_heavyAtSec = in.nowSec;
		m_lightHeld = in.light;
		m_heavyHeld = in.heavy;
		if (in.sprinting) m_sprintedAtSec = in.nowSec;

		m_started = false;
		m_swing.sec += in.dt;
		m_swingBefore.sec += in.dt;
		for (auto& layer : m_layers) {
			layer.sec += in.dt;
			layer.weight = std::clamp(layer.weight + (layer.leaving ? -in.dt / kEndBlendSec : in.dt / layer.strike->blendSec), 0.0f, 1.0f);
		}
		if (m_strike && Sec() >= m_strike->DurationSec()) {
			m_strike = nullptr;
			m_layers.back().leaving = true;
			m_comboUntilSec = in.nowSec + kComboKeptSec;
		}
		std::erase_if(m_layers, [](const auto& layer) { return layer.leaving && layer.weight <= 0.0f; });
		// Nobody sees a slash below one that has blended in.
		for (auto top = m_layers.end(); top != m_layers.begin();) {
			if ((--top)->weight < 1.0f) continue;
			const bool coversLegs = top->strike->wholeBody;
			m_layers.erase(std::remove_if(m_layers.begin(), top, [&](const auto& layer) { return coversLegs || !layer.strike->wholeBody; }), top);
			break;
		}

		if (!in.mayStrike || (m_strike && Sec() < m_strike->nextSec)) return;
		if (!m_strike && in.nowSec > m_comboUntilSec) m_nextLight = 0;
		const auto pressed = [&](double atSec) { return atSec >= 0.0 && in.nowSec - atSec <= kPressKeptSec; };
		const auto strikes = m_moves.Strikes();
		if (pressed(m_heavyAtSec)) {
			const bool runs = in.velocity.Length() > kVaultFromMps;
			const bool ahead = std::abs(Math::WrapPi(in.velocity.Heading() - in.heading)) <= Math::kPi / 4.0f;
			const bool sprinted = m_sprintedAtSec >= 0.0 && in.nowSec - m_sprintedAtSec <= kSprintKeptSec;
			Start(strikes[m_moves.ComboLength() + (!runs ? 0 : sprinted ? 2 : ahead ? 1 : 0)]);
			m_nextLight = kLightAfterHeavy;
		} else if (pressed(m_lightAtSec)) {
			Start(strikes[m_nextLight]);
			m_nextLight = (m_nextLight + 1) % m_moves.ComboLength();
		}
	}

	void SaberFight::Start(const Strike& strike)
	{
		// The legs of a heavy move do not wait for the light slash that follows it.
		if (!strike.wholeBody) {
			for (auto& layer : m_layers) layer.leaving |= layer.strike->wholeBody;
		}
		m_strike = &strike;
		m_started = true;
		m_layers.push_back({ .strike = &strike });
		m_lightAtSec = m_heavyAtSec = -1.0;
		m_swingBefore = std::exchange(m_swing, { .strike = &strike });
	}

	void SaberFight::MoveDummies(const Input& in)
	{
		m_giveWay = in.dummiesGiveWay;
		m_round = std::clamp(m_round + (in.dummiesMove ? in.dt : -in.dt) / kToRoundSec, 0.0f, 1.0f);
		for (std::size_t i = 0; i < kDummies; ++i) {
			auto& dummy = m_dummies[i];
			dummy.sinceHitSec += in.dt;
			dummy.pushTo = dummy.pushTo * Math::ExpDecay(in.dt, kReturnHalfLifeSec);
			dummy.push = dummy.push + (dummy.pushTo - dummy.push) * Math::ExpAlpha(in.dt, kPushHalfLifeSec);
			const float round = static_cast<float>(in.nowSec) * kRoundRadS * (i % 2 ? -1.0f : 1.0f) + static_cast<float>(i) * 1.7f;
			const Vec2 before = std::exchange(dummy.at, dummy.home + dummy.push + Ahead(round) * (kRoundM * m_round));
			dummy.speed = (dummy.at - before) * (1.0f / in.dt);
		}
	}

	void SaberFight::Land(const Math::PoseJoint& saberInWorld, Vec2 at, float heading)
	{
		m_touchedNow = m_countedNow = 0;
		const auto before = std::exchange(m_saber, saberInWorld);
		const bool isFirst = !std::exchange(m_hasSaber, true);
		if (isFirst) return;

		for (auto* swing : { &m_swingBefore, &m_swing }) {
			Count(*swing, at, heading);
			Sweep(*swing, before, at);
		}
	}

	void SaberFight::Count(Swing& swing, Vec2 at, float heading)
	{
		if (!swing.strike || swing.sec < swing.strike->hitSec || std::exchange(swing.counted, true)) return;
		float nearest = swing.strike->wholeBody ? kGameHeavyReachM : kGameReachM;
		int picked = -1;
		for (std::size_t i = 0; i < kDummies; ++i) {
			const Vec2 way = m_dummies[i].at - at;
			if (way.Length() > nearest || std::abs(Math::WrapPi(way.Heading() - heading)) > kGameConeRad) continue;
			nearest = way.Length();
			picked = static_cast<int>(i);
		}
		if (picked >= 0) m_countedNow |= 1u << picked;
	}

	void SaberFight::Sweep(Swing& swing, const Math::PoseJoint& before, Vec2 at)
	{
		if (!swing.strike || swing.sec < swing.strike->hitSec + kReachFromSec || swing.sec > swing.strike->hitSec + kReachToSec) return;
		// A tip can move further in a frame than a body is wide.
		constexpr int kSteps = 6;
		for (int step = 1; step <= kSteps; ++step) {
			const float share = static_cast<float>(step) / kSteps;
			float hilt[3], turned[4], tip[3];
			for (int axis = 0; axis < 3; ++axis) hilt[axis] = std::lerp(before.pos[axis], m_saber.pos[axis], share);
			Math::QuatSlerp(before.rot, m_saber.rot, share, turned);
			constexpr float kBlade[3]{ 0.0f, 0.0f, kBladeM };
			Math::QuatRotVec(turned, kBlade, tip);
			for (int axis = 0; axis < 3; ++axis) tip[axis] += hilt[axis];
			for (std::size_t i = 0; i < kDummies; ++i) {
				const auto bit = 1u << i;
				if ((swing.touched & bit) || DistanceFrom(hilt, tip, m_dummies[i].at) > kBodyRadiusM) continue;
				swing.touched |= bit;
				m_touchedNow |= bit;
				Hit(*swing.strike, i, at);
			}
		}
	}

	void SaberFight::Hit(const Strike& strike, std::size_t dummy, Vec2 from)
	{
		auto& hit = m_dummies[dummy];
		const Vec2 way = hit.at - from;
		hit.sinceHitSec = 0.0f;
		hit.blowHeading = way.Heading();
		if (m_giveWay && way.Length() > 1e-3f) hit.pushTo = hit.pushTo + way * ((strike.wholeBody ? kHeavyPushM : kPushM) / way.Length());
	}

	Vec2 SaberFight::KeepApart(Vec2 at) const noexcept
	{
		for (const auto& dummy : m_dummies) {
			const Vec2 away = at - dummy.at;
			const float distance = away.Length();
			if (distance >= kApartM) continue;
			at = distance > 1e-4f ? dummy.at + away * (kApartM / distance) : dummy.at + Vec2{ 0.0f, -kApartM };
		}
		// The amber ring on the deck leaves room for the camera outside it.
		constexpr Vec2 kCenter{ 0.0f, 3.0f };
		constexpr float kRadiusM = 12.0f;
		return kCenter + (at - kCenter).Limited(kRadiusM);
	}
}
