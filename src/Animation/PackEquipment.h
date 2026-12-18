#pragma once

#include "Animation/AnimPacks.h"

#include <atomic>

namespace OSF::Locomotion::Animation::PackEquipment
{
	// Starfield.esm KYWD local IDs, independent of individual WEAP records.
	struct TypeKeywords
	{
		struct Entry { std::uint32_t local; WeaponType type; };
		static constexpr Entry entries[]{
			{ 0x04A0A0, WeaponType::Pistol },
			{ 0x04A0A1, WeaponType::Rifle },
			{ 0x226455, WeaponType::Rifle },  // WeaponTypeAssaultRifle
			{ 0x1E325D, WeaponType::Rifle },  // WeaponTypeSniper
			{ 0x226454, WeaponType::Shotgun },
			{ 0x04A0A3, WeaponType::Heavy },
			{ 0x03165E, WeaponType::Heavy },  // WeaponTypeMinigun
			{ 0x04A0A4, WeaponType::Melee },  // WeaponTypeMelee1H
			{ 0x04A0A5, WeaponType::Melee }   // WeaponTypeMelee2H
		};
		std::array<std::uint32_t, std::size(entries)> ids{};

		bool Bind(ResolveWeapon resolve)
		{
			for (std::size_t i = 0; i < ids.size(); ++i) {
				ids[i] = resolve("starfield.esm", entries[i].local);
				if (!ids[i]) return false;
			}
			return true;
		}

		template <class Range, class GetID>
		WeaponType Classify(const Range& keywords, GetID getID) const
		{
			WeaponType result{};
			for (const auto& keyword : keywords) {
				const auto id = getID(keyword);
				if (!id) continue;
				for (std::size_t i = 0; i < ids.size(); ++i) {
					if (ids[i] != id) continue;
					// A conflicting set has no reliable category, regardless of order.
					if (result != WeaponType::Unknown && result != entries[i].type) return WeaponType::Unknown;
					result = entries[i].type;
					break;
				}
			}
			return result;
		}
	};

	struct Primary
	{
		std::uint32_t id = kUnknownWeapon;
		WeaponType type{};
	};

	// Publish ID and category together. A reset or timed-out request retires
	// the ticket, so a late reply cannot blend data from different worlds.
	class SampleCache
	{
	public:
		void Reset() noexcept
		{
			m_current = {};
			m_requested = -1.0;
			m_result.store(Pack(++m_ticket, kUnknownWeapon));
		}

		bool Pending(std::uint32_t ticket) const noexcept
		{
			return m_result.load() == Pack(ticket, kPending);
		}

		void Publish(std::uint32_t ticket, std::uint32_t id, WeaponType type = WeaponType::Unknown) noexcept
		{
			auto expected = Pack(ticket, kPending);
			m_result.compare_exchange_strong(expected, Pack(ticket, id, type));
		}

		template <class Submit>
		Primary Poll(double now, Submit submit)
		{
			const auto age = now - m_requested;
			const auto last = m_result.load();
			if (m_requested < 0 || age < 0 || age >= 0.5) {
				m_current = {};
			} else {
				if (static_cast<std::uint32_t>(last) == kPending) return m_current;
				m_current = { static_cast<std::uint32_t>(last), static_cast<WeaponType>((last >> 32) & 0xff) };
				if (age < 0.1) return m_current;
			}
			m_requested = now;
			m_result.store(Pack(++m_ticket, kPending));
			if (!submit(m_ticket)) {
				Publish(m_ticket, kUnknownWeapon);
				m_current = {};
			}
			return m_current;
		}

	private:
		static constexpr std::uint32_t kPending = UINT32_MAX - 1;
		static constexpr std::uint64_t Pack(std::uint32_t ticket, std::uint32_t id,
			WeaponType type = WeaponType::Unknown) noexcept
		{
			return (static_cast<std::uint64_t>(ticket) << 40) | (static_cast<std::uint64_t>(type) << 32) | id;
		}
		std::atomic<std::uint64_t> m_result{ kUnknownWeapon };
		std::uint32_t m_ticket = 0;
		Primary m_current{};
		double m_requested = -1.0;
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
	Primary Sample(double now, const TypeKeywords* types);
	void Reset() noexcept;
}
