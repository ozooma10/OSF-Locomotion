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

		[[nodiscard]] std::optional<XY> Sample(
			XY a_end, XY a_native, std::uint32_t a_steps, float a_dt, float a_remainder, bool a_locked) noexcept
		{
			if (!std::isfinite(a_end.x) || !std::isfinite(a_end.y) ||
				!std::isfinite(a_native.x) || !std::isfinite(a_native.y) ||
				!(a_dt > 0.0f && a_dt <= 0.05f && a_remainder >= 0.0f && a_remainder < a_dt) ||
				a_steps > 4) {
				Reset();
				return std::nullopt;
			}

			const XY delta{ a_end.x - _end.x, a_end.y - _end.y };
			_end = a_end;
			if (a_locked || _dt != a_dt) {
				// Settle immediately on a scripted stop, including zero-tick
				// frames. A landing instead starts at the outgoing native pose.
				_dt = a_dt;
				_step = {};
				_remainder = a_remainder;
				_weight = a_locked ? 1.0f : 0.0f;
				return a_locked ? a_end : a_native;
			}

			if (a_steps) {
				// A long frame can cover several ticks. Only the final tick
				// contributes to the display delay, even at low render rates.
				_step = { delta.x / a_steps, delta.y / a_steps };
				const float limit = 32.0f * a_dt;  // well above a 225% sprint
				if (_step.x * _step.x + _step.y * _step.y > limit * limit) {
					Reset();
					return std::nullopt;
				}
			} else if (a_remainder < _remainder || delta.x != 0.0f || delta.y != 0.0f) {
				// Discontinuous clock or an external reposition between ticks.
				Reset();
				return std::nullopt;
			}
			// Jump and scene handback can arrive mid-stride with a native
			// position ahead of the controller. Introduce the one-tick delay
			// over six ticks so we never subtract it all on the first frame.
			const float ticks = a_steps + (a_remainder - _remainder) / a_dt;
			_weight = std::min(1.0f, _weight + ticks / 6.0f);
			_remainder = a_remainder;
			const float pending = 1.0f - a_remainder / a_dt;
			return XY{
				std::lerp(a_native.x, a_end.x - _step.x * pending, _weight),
				std::lerp(a_native.y, a_end.y - _step.y * pending, _weight)
			};
		}

	private:
		XY    _end{};
		XY    _step{};
		float _dt{};
		float _remainder{};
		float _weight{};
	};
}
