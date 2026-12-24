#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

namespace OSF::Locomotion::Movement
{
	// CastEnd is the handoff for every dash tier. In Phased Time a short
	// dash can occupy the native graph for more than a second of wall time.
	class PowerCast
	{
	public:
		enum class Event { kSelf, kTarget, kBegin, kFire, kDash, kEnd };
		enum class State { kIdle, kCasting, kAiming, kDash };

		State Observe(Event event, std::uint64_t nowNs = 0) noexcept
		{
			m_lastNs = nowNs;
			switch (event) {
			case Event::kSelf:
			case Event::kTarget:
				m_state = event == Event::kSelf ? State::kCasting : State::kAiming;
				m_remaining = 0.35f;  // Unconfirmed request, e.g. insufficient energy.
				m_followThrough = 0.0f;
				break;
			case Event::kDash:
				m_state = State::kDash;
				m_remaining = 2.0f;
				m_followThrough = 0.0f;
				break;
			case Event::kBegin:
			case Event::kFire:
				if (m_state == State::kDash) break;  // Dash fires with no BeginCastLeft.
				if (event == Event::kBegin && m_state == State::kIdle) m_state = State::kCasting;
				if (m_state == State::kIdle) break;
				m_remaining = 4.0f;  // Recovery if an interruption drops CastEnd.
				if (event == Event::kFire && m_state == State::kAiming && m_followThrough == 0.0f)
					m_followThrough = 0.40f;
				break;
			case Event::kEnd:
				*this = {};
				break;
			}
			return m_state;
		}

		// Only compose supplies a simulation step. Input can still recover a missing
		// CastEnd if the player model stops composing altogether.
		State Sample(std::uint64_t nowNs, std::optional<float> composeStep = {}) noexcept
		{
			if (m_state == State::kIdle || nowNs <= m_lastNs) return m_state;
			const auto elapsed = nowNs - m_lastNs;
			if (!composeStep && elapsed < 100'000'000ull) return m_state;
			m_lastNs = nowNs;
			return Advance(composeStep.value_or(0.0f), static_cast<float>(elapsed) * 1e-9f);
		}

		// Stationary casts can suspend the
		// movement filter, so use bounded elapsed time only for missing samples.
		State Advance(float simDelta, float elapsed) noexcept
		{
			const float dt = simDelta > 0.0f && simDelta < 0.08f ? simDelta :
				(std::isfinite(elapsed) ? std::clamp(elapsed, 0.0f, 0.1f) : 0.0f);
			m_remaining -= dt;
			if (m_remaining <= 0.0f) return Observe(Event::kEnd);
			if (m_followThrough > 0.0f && (m_followThrough -= dt) <= 0.0f)
				m_state = State::kCasting;
			return m_state;
		}

	private:
		std::uint64_t m_lastNs = 0;
		State m_state = State::kIdle;
		float m_remaining = 0.0f;
		float m_followThrough = 0.0f;
	};
}
