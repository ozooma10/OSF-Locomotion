#pragma once

#include "Animation/AnimPacks.h"

#include <atomic>

namespace OSF::Locomotion::Animation::PackEquipment
{
	// One producer under the driver's lock. The game thread publishes just a
	// form ID against a ticket. A reset or timed-out request retires that ticket.
	class SampleCache
	{
	public:
		void Reset() noexcept
		{
			_current = kUnknownWeapon;
			_requested = -1.0;
			_result.store(Pack(++_ticket, kUnknownWeapon));
		}

		bool Pending(std::uint32_t ticket) const noexcept
		{
			return _result.load() == Pack(ticket, kPending);
		}

		void Publish(std::uint32_t ticket, std::uint32_t id) noexcept
		{
			auto expected = Pack(ticket, kPending);
			_result.compare_exchange_strong(expected, Pack(ticket, id));
		}

		template <class Submit>
		std::uint32_t Poll(double now, Submit submit)
		{
			const auto age = now - _requested;
			const auto last = static_cast<std::uint32_t>(_result.load());
			if (_requested < 0 || age < 0 || age >= 0.5) {
				_current = kUnknownWeapon;
			} else {
				if (last == kPending) return _current;
				_current = last;
				if (age < 0.1) return _current;
			}
			_requested = now;
			_result.store(Pack(++_ticket, kPending));
			if (!submit(_ticket)) {
				Publish(_ticket, kUnknownWeapon);
				_current = kUnknownWeapon;
			}
			return _current;
		}

	private:
		static constexpr std::uint32_t kPending = UINT32_MAX - 1;
		static constexpr std::uint64_t Pack(std::uint32_t ticket, std::uint32_t id) noexcept
		{
			return (static_cast<std::uint64_t>(ticket) << 32) | id;
		}
		std::atomic<std::uint64_t> _result{ kUnknownWeapon };
		std::uint32_t _ticket = 0;
		std::uint32_t _current = kUnknownWeapon;
		double _requested = -1.0;
	};

	constexpr std::uint32_t FormID(std::uint8_t index, std::uint8_t medium, std::uint16_t small, std::uint32_t local)
	{
		if (!local || index == 0xff) return 0;
		if (index == 0xfe) return small < 4096 && local <= 0xfff ? 0xfe000000u | (small << 12) | local : 0;
		if (index == 0xfd) return local <= 0xffff ? 0xfd000000u | (medium << 16) | local : 0;
		return local <= 0xffffff ? (std::uint32_t(index) << 24) | local : 0;
	}

	std::uint32_t Resolve(std::string_view plugin, std::uint32_t local);
	bool Available();
	std::uint32_t Sample(double now);
	void Reset() noexcept;
}
