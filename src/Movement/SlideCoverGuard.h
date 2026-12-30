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
			bool evading;
		};

		void Reset() noexcept { *this = {}; }
		void Pause() noexcept { m_lastNs = 0; }

		// A roll has no graph variable, only events. The limit ends one whose end event never arrives.
		void StartEvade(std::uint64_t limitNs) noexcept { m_evadeNs = limitNs; }
		void EndEvade() noexcept { m_evadeNs = 0; }

		[[nodiscard]] State Update(std::uint64_t nowNs, bool sliding, bool cover, Event event) noexcept
		{
			// A pause invalidates the time sample, leaving the remaining grace periods intact.
			if (nowNs < m_lastNs) Reset();
			const auto elapsed = m_lastNs ? nowNs - m_lastNs : 0;
			m_lastNs = nowNs;
			auto decay = [elapsed](std::uint64_t& remaining) {
				remaining = remaining > elapsed ? remaining - elapsed : 0;
			};
			decay(m_slideNs);
			decay(m_coverNs);
			decay(m_evadeNs);
			if (cover) m_coverNs = kGraceNs;

			// The event fallback covers graphs without bIsSliding. Once observed, the
			// graph determines duration even for slides shorter or longer than the fallback.
			if (event == Event::kStart) {
				m_ignoreSlideUntilClear = false;
				m_slideNs = kEventFallbackNs;
			} else if (event == Event::kEnd) {
				m_slideNs = 0;
				m_ignoreSlideUntilClear = sliding;
			}
			if (!sliding) m_ignoreSlideUntilClear = false;
			if (sliding && !m_ignoreSlideUntilClear) m_slideNs = kGraceNs;
			return { m_slideNs != 0, m_coverNs != 0, m_evadeNs != 0 };
		}

	private:
		static constexpr std::uint64_t kGraceNs = 200'000'000;
		static constexpr std::uint64_t kEventFallbackNs = 950'000'000;
		std::uint64_t m_lastNs = 0;
		std::uint64_t m_slideNs = 0;
		std::uint64_t m_coverNs = 0;
		std::uint64_t m_evadeNs = 0;
		bool m_ignoreSlideUntilClear = false;
	};
}
