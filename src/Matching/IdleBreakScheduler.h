#pragma once

// Engine-free UE 5.8 GASP-style Idle Break scheduler.
// Plays non-repeating Stand_Idle_Break & Crouch_Idle_Break clips on a randomized stationary
// cooldown (calibrated to UE 5.8 Mover ABP's 3.0 s Idle Loop -> Idle Break threshold) while
// standing or crouching in an Idle_Loop, with zero motion-matching search overhead and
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
			float minIntervalSec = 3.0f;   // UE 5.8 GASP Mover ABP Idle Loop -> Idle Break threshold (3.0 s)
			float maxIntervalSec = 5.5f;   // gentle randomized ceiling so consecutive breaks feel organic
			float maxIdleSpeedMps = 0.12f; // speed ceiling to consider character stationary
		};

		void Configure(const MotionDatabase& a_db, std::uint32_t a_seed = 0x5A17E3C1u)
		{
			_standBreakClips.clear();
			_crouchBreakClips.clear();
			_standBag.clear();
			_crouchBag.clear();
			_lastPlayedStandClip = -1;
			_lastPlayedCrouchClip = -1;
			_lastPlayedClip = -1;
			_lastTickCrouching = false;
			_rngState = (a_seed != 0u) ? a_seed : 0x5A17E3C1u;

			for (std::size_t i = 0; i < a_db.clips.size(); ++i) {
				if (a_db.clips[i].isIdleBreak) {
					if (a_db.clips[i].isCrouch) {
						_crouchBreakClips.push_back(static_cast<std::int32_t>(i));
					} else {
						_standBreakClips.push_back(static_cast<std::int32_t>(i));
					}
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

		// Advances the stationary idle timer for the active stance (standing or crouching).
		// Returns true and outputs the chosen break clip index when an idle break should start from frame 0.
		bool Tick(
			bool          a_inIdleLoop,
			bool          a_hasMoveInput,
			float         a_actualSpeedXY,
			float         a_dt,
			std::int32_t& a_outBreakClip,
			const Config& a_cfg = {},
			bool          a_isCrouching = false)
		{
			a_outBreakClip = -1;
			const auto& pool = a_isCrouching ? _crouchBreakClips : _standBreakClips;
			if (pool.empty() || !a_inIdleLoop || a_hasMoveInput || a_actualSpeedXY > a_cfg.maxIdleSpeedMps) {
				_idleElapsedSec = 0.0f;
				_lastTickCrouching = a_isCrouching;
				return false;
			}
			if (a_isCrouching != _lastTickCrouching) {
				_idleElapsedSec = 0.0f;
				_lastTickCrouching = a_isCrouching;
			}

			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			_idleElapsedSec += dt;
			if (_idleElapsedSec < _nextIntervalSec) {
				return false;
			}

			a_outBreakClip = a_isCrouching
				? PickNextClip(_crouchBreakClips, _crouchBag, _lastPlayedCrouchClip)
				: PickNextClip(_standBreakClips, _standBag, _lastPlayedStandClip);
			_lastPlayedClip = a_outBreakClip;
			_idleElapsedSec = 0.0f;
			_nextIntervalSec = RollInterval(a_cfg);
			return a_outBreakClip >= 0;
		}

		[[nodiscard]] std::size_t BreakClipCount() const noexcept { return _standBreakClips.size() + _crouchBreakClips.size(); }
		[[nodiscard]] std::size_t StandBreakClipCount() const noexcept { return _standBreakClips.size(); }
		[[nodiscard]] std::size_t CrouchBreakClipCount() const noexcept { return _crouchBreakClips.size(); }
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

		std::int32_t PickNextClip(
			const std::vector<std::int32_t>& a_pool,
			std::vector<std::int32_t>&       a_bag,
			std::int32_t&                    a_lastPlayed)
		{
			if (a_pool.empty()) {
				return -1;
			}
			if (a_bag.empty()) {
				a_bag = a_pool;
				// Fisher-Yates shuffle so every break plays once per cycle.
				for (std::size_t i = a_bag.size(); i > 1; --i) {
					const std::size_t j = static_cast<std::size_t>(NextRandU32()) % i;
					std::swap(a_bag[i - 1], a_bag[j]);
				}
				// Avoid repeating the previous cycle's last clip back-to-back across bag boundaries.
				if (a_bag.size() > 1 && a_bag.back() == a_lastPlayed) {
					std::swap(a_bag.back(), a_bag.front());
				}
			}
			const std::int32_t chosen = a_bag.back();
			a_bag.pop_back();
			a_lastPlayed = chosen;
			return chosen;
		}

		std::vector<std::int32_t> _standBreakClips;
		std::vector<std::int32_t> _crouchBreakClips;
		std::vector<std::int32_t> _standBag;
		std::vector<std::int32_t> _crouchBag;
		std::int32_t              _lastPlayedStandClip = -1;
		std::int32_t              _lastPlayedCrouchClip = -1;
		std::int32_t              _lastPlayedClip = -1;
		bool                      _lastTickCrouching = false;
		std::uint32_t             _rngState = 0x5A17E3C1u;
		float                     _idleElapsedSec = 0.0f;
		float                     _nextIntervalSec = 4.0f;
	};
}
