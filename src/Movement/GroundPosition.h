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

		[[nodiscard]] bool HasDelay() const noexcept { return _delay.x != 0 || _delay.y != 0; }

		// Returning directly to native projection at takeoff pays back an entire
		// physics tick in one render frame. Fade only the last measured XY lag.
		// Keep using the live position so collision and vertical motion stay native.
		[[nodiscard]] std::optional<XY> ReleaseToTraversal(XY native, float dt) noexcept
		{
			constexpr float duration = 0.10f;
			const float dx = native.x - _native.x, dy = native.y - _native.y;
			const float limit = 32.0f * dt;
			if (!HasDelay() || !(dt > 0 && dt <= 0.05f) || !std::isfinite(dx) || !std::isfinite(dy) ||
				dx * dx + dy * dy > limit * limit || (_releaseTime + dt) >= duration) {
				Reset();
				return std::nullopt;
			}
			_native = native;
			_releaseTime += dt;
			const float u = _releaseTime / duration;
			const float remaining = 1.0f - u * u * (3.0f - 2.0f * u);
			return XY{ native.x - _delay.x * remaining, native.y - _delay.y * remaining };
		}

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

			if (_releaseTime > 0) Reset();
			const XY delta{ a_end.x - _end.x, a_end.y - _end.y };
			_end = a_end;
			_native = a_native;
			if (a_locked || _dt != a_dt) {
				// Settle immediately on a scripted stop, including zero-tick
				// frames. A landing instead starts at the outgoing native pose.
				_dt = a_dt;
				_step = {};
				_delay = {};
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
			const XY result{
				std::lerp(a_native.x, a_end.x - _step.x * pending, _weight),
				std::lerp(a_native.y, a_end.y - _step.y * pending, _weight)
			};
			_delay = { a_native.x - result.x, a_native.y - result.y };
			// Never carry a large projection error or a wall correction into a jump.
			const float limit = 12.0f * a_dt;
			if (_delay.x * _delay.x + _delay.y * _delay.y > limit * limit ||
				_delay.x * _step.x + _delay.y * _step.y <= 0.0f) _delay = {};
			return result;
		}

	private:
		XY    _end{};
		XY    _step{};
		XY    _native{};
		XY    _delay{};
		float _releaseTime{};
		float _dt{};
		float _remainder{};
		float _weight{};
	};
}
