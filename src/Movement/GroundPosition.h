#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

namespace OSF::Locomotion::Movement
{
	// The game projects the actor past the last collision-tested position.
	// Interpolate the last completed horizontal step instead. A render frame
	// with no physics tick advances through the same segment.
	class GroundPosition
	{
	public:
		struct XY
		{
			float x, y;
		};

		void Reset() noexcept { *this = {}; }

		[[nodiscard]] bool HasDelay() const noexcept { return m_delay.x != 0 || m_delay.y != 0; }

		// Returning directly to native projection at takeoff pays back an entire
		// physics tick in one render frame. Fade only the last measured XY lag.
		// Keep using the live position so collision and vertical motion stay native.
		[[nodiscard]] std::optional<XY> ReleaseToTraversal(XY native, float dt) noexcept
		{
			constexpr float duration = 0.10f;
			const float dx = native.x - m_native.x, dy = native.y - m_native.y;
			const float limit = 32.0f * dt;
			if (!HasDelay() || !(dt > 0 && dt <= 0.05f) || !std::isfinite(dx) || !std::isfinite(dy) ||
				dx * dx + dy * dy > limit * limit || (m_releaseTime + dt) >= duration) {
				Reset();
				return std::nullopt;
			}
			m_native = native;
			m_releaseTime += dt;
			const float u = m_releaseTime / duration;
			const float remaining = 1.0f - u * u * (3.0f - 2.0f * u);
			return XY{ native.x - m_delay.x * remaining, native.y - m_delay.y * remaining };
		}

		[[nodiscard]] std::optional<XY> Sample(
			XY end, XY native, std::uint32_t steps, float deltaTime, float remainder, bool locked) noexcept
		{
			if (!std::isfinite(end.x) || !std::isfinite(end.y) ||
				!std::isfinite(native.x) || !std::isfinite(native.y) ||
				!(deltaTime > 0.0f && deltaTime <= 0.05f && remainder >= 0.0f && remainder < deltaTime) ||
				steps > 4) {
				Reset();
				return std::nullopt;
			}

			if (m_releaseTime > 0) Reset();
			const XY delta{ end.x - m_end.x, end.y - m_end.y };
			m_end = end;
			m_native = native;
			if (locked || m_dt != deltaTime) {
				// Settle immediately on a scripted stop, including zero-tick
				// frames. A landing instead starts at the outgoing native pose.
				m_dt = deltaTime;
				m_step = {};
				m_delay = {};
				m_remainder = remainder;
				m_weight = locked ? 1.0f : 0.0f;
				return locked ? end : native;
			}

			if (steps) {
				// A long frame can cover several ticks. Only the final tick
				// contributes to the display delay, even at low render rates.
				m_step = { delta.x / steps, delta.y / steps };
				const float limit = 32.0f * deltaTime;  // well above a 225% sprint
				if (m_step.x * m_step.x + m_step.y * m_step.y > limit * limit) {
					Reset();
					return std::nullopt;
				}
			} else if (remainder < m_remainder || delta.x != 0.0f || delta.y != 0.0f) {
				// Discontinuous clock or an external reposition between ticks.
				Reset();
				return std::nullopt;
			}
			// Jump and scene handback can arrive mid-stride with a native
			// position ahead of the controller. Introduce the one-tick delay
			// over six ticks so we never subtract it all on the first frame.
			const float ticks = steps + (remainder - m_remainder) / deltaTime;
			m_weight = std::min(1.0f, m_weight + ticks / 6.0f);
			m_remainder = remainder;
			const float pending = 1.0f - remainder / deltaTime;
			const XY result{
				std::lerp(native.x, end.x - m_step.x * pending, m_weight),
				std::lerp(native.y, end.y - m_step.y * pending, m_weight)
			};
			m_delay = { native.x - result.x, native.y - result.y };
			// Never carry a large projection error or a wall correction into a jump.
			const float limit = 12.0f * deltaTime;
			if (m_delay.x * m_delay.x + m_delay.y * m_delay.y > limit * limit ||
				m_delay.x * m_step.x + m_delay.y * m_step.y <= 0.0f) m_delay = {};
			return result;
		}

	private:
		XY    m_end{};
		XY    m_step{};
		XY    m_native{};
		XY    m_delay{};
		float m_releaseTime{};
		float m_dt{};
		float m_remainder{};
		float m_weight{};
	};
}
