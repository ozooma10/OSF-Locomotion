#pragma once

// Engine-free UE 5.8 GASP-style Idle Break scheduler.
// Plays subtle non-repeating Stand_Idle_Break clips on a randomized stationary cooldown
// while standing in Stand_Idle_Loop, with zero motion-matching search overhead and
// instant frame-0 cancellation on movement or gameplay interrupts.

#include "Matching/MotionDatabase.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Matching
{
	class IdleBreakScheduler
	{
	public:
		struct Config
		{
			float minIntervalSec = 6.0f;   // minimum steady idle time before next break
			float maxIntervalSec = 12.0f;  // maximum steady idle time before next break
			float maxIdleSpeedMps = 0.12f; // speed ceiling to consider character stationary
		};

		void Configure(const MotionDatabase& a_db, std::uint32_t a_seed = 0x5A17E3C1u)
		{
			_breakClips.clear();
			_bag.clear();
			_lastPlayedClip = -1;
			_rngState = (a_seed != 0u) ? a_seed : 0x5A17E3C1u;

			for (std::size_t i = 0; i < a_db.clips.size(); ++i) {
				if (a_db.clips[i].isIdleBreak) {
					_breakClips.push_back(static_cast<std::int32_t>(i));
				}
			}
			Reset();
		}

		void Reseed(std::uint32_t a_seed) noexcept
		{
			_rngState = (a_seed != 0u) ? a_seed : 0x5A17E3C1u;
		}

		void Reset(const Config& a_cfg = {}) noexcept
		{
			_idleElapsedSec = 0.0f;
			_nextIntervalSec = RollInterval(a_cfg);
		}

		// Advances the stationary idle timer. Returns true and outputs the chosen break clip
		// index when an idle break should start from frame 0.
		bool Tick(
			bool          a_inIdleLoop,
			bool          a_hasMoveInput,
			float         a_actualSpeedXY,
			float         a_dt,
			std::int32_t& a_outBreakClip,
			const Config& a_cfg = {})
		{
			a_outBreakClip = -1;
			if (_breakClips.empty() || !a_inIdleLoop || a_hasMoveInput || a_actualSpeedXY > a_cfg.maxIdleSpeedMps) {
				_idleElapsedSec = 0.0f;
				return false;
			}

			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			_idleElapsedSec += dt;
			if (_idleElapsedSec < _nextIntervalSec) {
				return false;
			}

			a_outBreakClip = PickNextClip();
			_idleElapsedSec = 0.0f;
			_nextIntervalSec = RollInterval(a_cfg);
			return a_outBreakClip >= 0;
		}

		[[nodiscard]] std::size_t BreakClipCount() const noexcept { return _breakClips.size(); }
		[[nodiscard]] float IdleElapsedSec() const noexcept { return _idleElapsedSec; }
		[[nodiscard]] float NextIntervalSec() const noexcept { return _nextIntervalSec; }
		[[nodiscard]] std::int32_t LastPlayedClip() const noexcept { return _lastPlayedClip; }

	private:
		std::uint32_t NextRandU32() noexcept
		{
			std::uint32_t x = _rngState;
			x ^= x << 13;
			x ^= x >> 17;
			x ^= x << 5;
			_rngState = (x != 0u) ? x : 0x6D2B79F5u;
			return _rngState;
		}

		float NextRandUnit() noexcept
		{
			return static_cast<float>(NextRandU32() & 0x00FFFFFFu) / static_cast<float>(0x01000000u);
		}

		float RollInterval(const Config& a_cfg) noexcept
		{
			const float lo = std::max(0.5f, a_cfg.minIntervalSec);
			const float hi = std::max(lo, a_cfg.maxIntervalSec);
			return lo + (hi - lo) * NextRandUnit();
		}

		std::int32_t PickNextClip()
		{
			if (_breakClips.empty()) {
				return -1;
			}
			if (_bag.empty()) {
				_bag = _breakClips;
				// Fisher-Yates shuffle so every break plays once per cycle.
				for (std::size_t i = _bag.size(); i > 1; --i) {
					const std::size_t j = static_cast<std::size_t>(NextRandU32()) % i;
					std::swap(_bag[i - 1], _bag[j]);
				}
				// Avoid repeating the previous cycle's last clip back-to-back across bag boundaries.
				if (_bag.size() > 1 && _bag.back() == _lastPlayedClip) {
					std::swap(_bag.back(), _bag.front());
				}
			}
			const std::int32_t chosen = _bag.back();
			_bag.pop_back();
			_lastPlayedClip = chosen;
			return chosen;
		}

		std::vector<std::int32_t> _breakClips;
		std::vector<std::int32_t> _bag;
		std::int32_t              _lastPlayedClip = -1;
		std::uint32_t             _rngState = 0x5A17E3C1u;
		float                     _idleElapsedSec = 0.0f;
		float                     _nextIntervalSec = 8.0f;
	};
}
