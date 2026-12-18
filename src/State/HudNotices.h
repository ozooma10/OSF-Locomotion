#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace OSF::Locomotion::State
{
	// Keep ownership until the engine actually drains the request. A rejected
	// post can retry without copying its messages or reordering later ones.
	class HudNotices
	{
	public:
		using Batch = std::vector<std::string>;

		void Enqueue(std::string_view text)
		{
			std::scoped_lock lock{ m_lock };
			if (m_messages.size() >= 8) return;
			m_messages.emplace_back(text);
			if (!m_posted) m_ready.store(true);
		}

		[[nodiscard]] bool Current(std::uint64_t world) const noexcept { return m_world.load() == world; }
		[[nodiscard]] bool Ready() const noexcept { return m_ready.load(); }

		[[nodiscard]] std::uint64_t Claim()
		{
			std::scoped_lock lock{ m_lock };
			if (!m_ready.exchange(false)) return 0;
			m_posted = true;
			return m_world;
		}

		[[nodiscard]] Batch Finish(std::uint64_t world, bool canDeliver)
		{
			std::scoped_lock lock{ m_lock };
			if (!Current(world) || !m_posted) return {};
			m_posted = false;
			if (canDeliver) return std::exchange(m_messages, {});
			m_ready.store(true);
			return {};
		}

		void Reset()
		{
			std::scoped_lock lock{ m_lock };
			++m_world;
			m_messages.clear();
			m_posted = false;
			m_ready.store(false);
		}

	private:
		std::mutex m_lock;
		Batch m_messages;
		std::atomic_uint64_t m_world{ 1 };
		bool m_posted{};
		std::atomic_bool m_ready{};
	};
}
