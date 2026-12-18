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

		void Configure(const MotionDatabase& db, std::uint32_t seed = 0x5A17E3C1u)
		{
			m_standBreakClips.clear();
			m_crouchBreakClips.clear();
			m_standBag.clear();
			m_crouchBag.clear();
			m_lastPlayedStandClip = -1;
			m_lastPlayedCrouchClip = -1;
			m_lastPlayedClip = -1;
			m_lastTickCrouching = false;
			m_rngState = (seed != 0u) ? seed : 0x5A17E3C1u;

			for (std::size_t i = 0; i < db.clips.size(); ++i) {
				if (db.clips[i].isIdleBreak) {
					if (db.clips[i].isCrouch) {
						m_crouchBreakClips.push_back(static_cast<std::int32_t>(i));
					} else {
						m_standBreakClips.push_back(static_cast<std::int32_t>(i));
					}
				}
			}
			Reset();
		}

		void Reseed(std::uint32_t seed) noexcept
		{
			m_rngState = (seed != 0u) ? seed : 0x5A17E3C1u;
		}

		void Reset(const Config& cfg = {}) noexcept
		{
			m_idleElapsedSec = 0.0f;
			m_nextIntervalSec = RollInterval(cfg);
		}

		// Advances the stationary idle timer for the active stance (standing or crouching).
		// Returns true and outputs the chosen break clip index when an idle break should start from frame 0.
		bool Tick(
			bool          inIdleLoop,
			bool          hasMoveInput,
			float         actualSpeedXY,
			float         deltaTime,
			std::int32_t& outBreakClip,
			const Config& cfg = {},
			bool          isCrouching = false)
		{
			outBreakClip = -1;
			const auto& pool = isCrouching ? m_crouchBreakClips : m_standBreakClips;
			if (pool.empty() || !inIdleLoop || hasMoveInput || actualSpeedXY > cfg.maxIdleSpeedMps) {
				m_idleElapsedSec = 0.0f;
				m_lastTickCrouching = isCrouching;
				return false;
			}
			if (isCrouching != m_lastTickCrouching) {
				m_idleElapsedSec = 0.0f;
				m_lastTickCrouching = isCrouching;
			}

			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			m_idleElapsedSec += dt;
			if (m_idleElapsedSec < m_nextIntervalSec) {
				return false;
			}

			outBreakClip = isCrouching
				? PickNextClip(m_crouchBreakClips, m_crouchBag, m_lastPlayedCrouchClip)
				: PickNextClip(m_standBreakClips, m_standBag, m_lastPlayedStandClip);
			m_lastPlayedClip = outBreakClip;
			m_idleElapsedSec = 0.0f;
			m_nextIntervalSec = RollInterval(cfg);
			return outBreakClip >= 0;
		}

		[[nodiscard]] std::size_t BreakClipCount() const noexcept { return m_standBreakClips.size() + m_crouchBreakClips.size(); }
		[[nodiscard]] std::size_t StandBreakClipCount() const noexcept { return m_standBreakClips.size(); }
		[[nodiscard]] std::size_t CrouchBreakClipCount() const noexcept { return m_crouchBreakClips.size(); }
		[[nodiscard]] float IdleElapsedSec() const noexcept { return m_idleElapsedSec; }
		[[nodiscard]] float NextIntervalSec() const noexcept { return m_nextIntervalSec; }
		[[nodiscard]] std::int32_t LastPlayedClip() const noexcept { return m_lastPlayedClip; }

	private:
		std::uint32_t NextRandU32() noexcept
		{
			std::uint32_t x = m_rngState;
			x ^= x << 13;
			x ^= x >> 17;
			x ^= x << 5;
			m_rngState = (x != 0u) ? x : 0x6D2B79F5u;
			return m_rngState;
		}

		float NextRandUnit() noexcept
		{
			return static_cast<float>(NextRandU32() & 0x00FFFFFFu) / static_cast<float>(0x01000000u);
		}

		float RollInterval(const Config& cfg) noexcept
		{
			const float lo = std::max(0.5f, cfg.minIntervalSec);
			const float hi = std::max(lo, cfg.maxIntervalSec);
			return lo + (hi - lo) * NextRandUnit();
		}

		std::int32_t PickNextClip(
			const std::vector<std::int32_t>& pool,
			std::vector<std::int32_t>&       bag,
			std::int32_t&                    lastPlayed)
		{
			if (pool.empty()) {
				return -1;
			}
			if (bag.empty()) {
				bag = pool;
				// Fisher-Yates shuffle so every break plays once per cycle.
				for (std::size_t i = bag.size(); i > 1; --i) {
					const std::size_t j = static_cast<std::size_t>(NextRandU32()) % i;
					std::swap(bag[i - 1], bag[j]);
				}
				// Avoid repeating the previous cycle's last clip back-to-back across bag boundaries.
				if (bag.size() > 1 && bag.back() == lastPlayed) {
					std::swap(bag.back(), bag.front());
				}
			}
			const std::int32_t chosen = bag.back();
			bag.pop_back();
			lastPlayed = chosen;
			return chosen;
		}

		std::vector<std::int32_t> m_standBreakClips;
		std::vector<std::int32_t> m_crouchBreakClips;
		std::vector<std::int32_t> m_standBag;
		std::vector<std::int32_t> m_crouchBag;
		std::int32_t              m_lastPlayedStandClip = -1;
		std::int32_t              m_lastPlayedCrouchClip = -1;
		std::int32_t              m_lastPlayedClip = -1;
		bool                      m_lastTickCrouching = false;
		std::uint32_t             m_rngState = 0x5A17E3C1u;
		float                     m_idleElapsedSec = 0.0f;
		float                     m_nextIntervalSec = 4.0f;
	};
}
