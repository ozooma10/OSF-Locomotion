#pragma once

#include <atomic>
#include <cstdint>
#include <string>
#include <utility>

namespace OSF::Locomotion::Telemetry
{
	// The worker owns the command string during file I/O. The input callback
	// takes it once, then applies the command on the original profiler thread.
	class ProfilerCommands
	{
	public:
		[[nodiscard]] bool BeginPoll() noexcept
		{
			auto expected = State::kIdle;
			return m_state.compare_exchange_strong(expected, State::kBusy);
		}

		void Publish(std::string command) noexcept
		{
			m_command = std::move(command);
			m_state.store(m_command.empty() ? State::kIdle : State::kReady);
		}

		[[nodiscard]] std::string Take() noexcept
		{
			if (m_state.load() != State::kReady) return {};
			auto expected = State::kReady;
			if (!m_state.compare_exchange_strong(expected, State::kBusy)) return {};
			auto command = std::move(m_command);
			m_state.store(State::kIdle);
			return command;
		}

	private:
		enum class State : std::uint8_t { kIdle, kBusy, kReady };
		std::atomic<State> m_state{ State::kIdle };
		std::string m_command;
	};
}
