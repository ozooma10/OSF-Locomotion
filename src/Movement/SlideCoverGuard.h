#pragma once

#include <cstdint>

namespace OSF::Locomotion::Movement
{
	// Resolve once per player pose update so movement, camera, pose and Bus readers agree.
	class SlideCoverGuard
	{
	public:
		enum class Event : std::uint8_t { kNone, kStart, kEnd };

		struct State
		{
			bool sliding;
			bool inCover;
		};

		void Reset() noexcept { *this = {}; }
		void Pause() noexcept { _lastNs = 0; }

		[[nodiscard]] State Update(std::uint64_t a_nowNs, bool a_sliding, bool a_cover, Event a_event) noexcept
		{
			// A pause invalidates the time sample, leaving the remaining grace periods intact.
			if (a_nowNs < _lastNs) Reset();
			const auto elapsed = _lastNs ? a_nowNs - _lastNs : 0;
			_lastNs = a_nowNs;
			auto decay = [elapsed](std::uint64_t& a_remaining) {
				a_remaining = a_remaining > elapsed ? a_remaining - elapsed : 0;
			};
			decay(_slideNs);
			decay(_coverNs);
			if (a_cover) _coverNs = kGraceNs;

			// The event fallback covers graphs without bIsSliding. Once observed, the
			// graph determines duration even for slides shorter or longer than the fallback.
			if (a_event == Event::kStart) {
				_ignoreSlideUntilClear = false;
				_slideNs = kEventFallbackNs;
			} else if (a_event == Event::kEnd) {
				_slideNs = 0;
				_ignoreSlideUntilClear = a_sliding;
			}
			if (!a_sliding) _ignoreSlideUntilClear = false;
			if (a_sliding && !_ignoreSlideUntilClear) _slideNs = kGraceNs;
			return { _slideNs != 0, _coverNs != 0 };
		}

	private:
		static constexpr std::uint64_t kGraceNs = 200'000'000;
		static constexpr std::uint64_t kEventFallbackNs = 950'000'000;
		std::uint64_t _lastNs = 0;
		std::uint64_t _slideNs = 0;
		std::uint64_t _coverNs = 0;
		bool _ignoreSlideUntilClear = false;
	};
}
