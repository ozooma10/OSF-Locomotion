#pragma once

#include "OSF/MeleePoseAPI.h"

#include <atomic>
#include <chrono>
#include <mutex>

namespace OSF::Locomotion::API
{
	// Publish after the world transforms have caught up to this tick.
	// Replaying a cached pose neither advances nor renews the attack.
	class MeleePoses
	{
	public:
		using Clock = std::chrono::steady_clock;

		[[nodiscard]] std::uint64_t Generation() const noexcept { return m_generation.load(); }

		void Reset() noexcept
		{
			const std::scoped_lock lock{ m_lock };
			++m_generation;
			m_pose = {};
		}

		void Publish(std::uint64_t generation, OSFMeleePoseV1 pose, bool entering, Clock::time_point now) noexcept
		{
			const std::scoped_lock lock{ m_lock };
			if (generation != m_generation || now < m_time) return;
			m_time = now;
			if (!pose.weapon || !pose.lead || !(pose.frame >= 0.f && pose.frame < pose.freeFrame)) {
				m_pose = {};
				return;
			}
			if (entering || m_pose.weapon != pose.weapon || m_pose.lead != pose.lead) {
				if (!++m_sequence) ++m_sequence;
			}
			pose.sequence = m_sequence;
			m_pose = pose;
		}

		[[nodiscard]] bool Read(OSFMeleePoseV1& out, Clock::time_point now) const noexcept
		{
			const std::scoped_lock lock{ m_lock };
			if (!m_pose.sequence || now - m_time > std::chrono::milliseconds{ 150 }) return false;
			out = m_pose;
			return true;
		}

	private:
		mutable std::mutex m_lock;
		std::atomic<std::uint64_t> m_generation{};
		std::uint32_t m_sequence{};
		Clock::time_point m_time{};
		OSFMeleePoseV1 m_pose{};
	};

	inline MeleePoses g_meleePoses;
}
