#pragma once

#include "Animation/AnimPacks.h"

#include <atomic>
#include <utility>

namespace OSF::Locomotion::Animation::PackEquipment
{
	struct Category
	{
		WeaponType type{};
		bool carried = false;  // Our arms can take it along while it is lowered.

		// A blade swings with the stride. These arms hold still instead: the right one for a pistol, both for a heavy weapon.
		[[nodiscard]] constexpr std::uint8_t ArmsHeldStill() const noexcept
		{
			return type == WeaponType::Pistol ? 1u : type == WeaponType::Heavy ? 2u : 0u;
		}

		[[nodiscard]] constexpr bool IsGun() const noexcept
		{
			return type == WeaponType::Pistol || type == WeaponType::Rifle || type == WeaponType::Shotgun || type == WeaponType::Heavy;
		}
	};

	// Starfield.esm KYWD local IDs, independent of individual WEAP records.
	struct TypeKeywords
	{
		struct Entry { std::uint32_t local; WeaponType type; bool carried = false; };
		static constexpr Entry entries[]{
			{ 0x04A0A0, WeaponType::Pistol, true },
			{ 0x04A0A1, WeaponType::Rifle },
			{ 0x226455, WeaponType::Rifle },  // WeaponTypeAssaultRifle
			{ 0x1E325D, WeaponType::Rifle },  // WeaponTypeSniper
			{ 0x226454, WeaponType::Shotgun },
			{ 0x04A0A3, WeaponType::Heavy, true },
			{ 0x03165E, WeaponType::Heavy, true },  // WeaponTypeMinigun
			{ 0x04A0A4, WeaponType::Melee, true },  // WeaponTypeMelee1H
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
		Category Classify(const Range& keywords, GetID getID) const
		{
			Category result{};
			for (const auto& keyword : keywords) {
				const auto id = getID(keyword);
				if (!id) continue;
				for (std::size_t i = 0; i < ids.size(); ++i) {
					if (ids[i] != id) continue;
					// A conflicting set has no reliable category, regardless of order.
					const bool first = result.type == WeaponType::Unknown;
					if (!first && result.type != entries[i].type) return {};
					result = { entries[i].type, entries[i].carried && (first || result.carried) };
					break;
				}
			}
			return result;
		}
	};

	struct Primary
	{
		std::uint32_t id = kUnknownWeapon;
		Category category{};

		[[nodiscard]] bool CanSwingArms(bool lowered, bool canHoldWeapon) const noexcept
		{
			return id == 0u || (id != kUnknownWeapon && lowered && category.carried && canHoldWeapon);
		}

		// Fists and blades block where guns aim.
		[[nodiscard]] bool Blocks() const noexcept { return id == 0u || category.type == WeaponType::Melee; }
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
			m_result.store(Pack(++m_ticket, {}));
		}

		bool Pending(std::uint32_t ticket) const noexcept
		{
			return m_result.load() == Pack(ticket, { kPending });
		}

		void Publish(std::uint32_t ticket, const Primary& primary) noexcept
		{
			auto expected = Pack(ticket, { kPending });
			m_result.compare_exchange_strong(expected, Pack(ticket, primary));
		}

		template <class Submit>
		Primary Poll(double now, Submit submit)
		{
			const auto age = now - m_requested;
			const auto last = m_result.load();
			// Nobody polls while the game is paused. The last answer then stands until the next one comes.
			const bool resumed = now - std::exchange(m_polled, now) >= 0.5;
			if (m_requested < 0 || age < 0 || (age >= 0.5 && !resumed)) {
				m_current = {};
			} else {
				const bool pending = static_cast<std::uint32_t>(last) == kPending;
				if (pending && !resumed) return m_current;
				if (!pending) {
					m_current = { static_cast<std::uint32_t>(last),
						{ static_cast<WeaponType>((last >> 32) & 0x7f), ((last >> 39) & 1) != 0 } };
				}
				if (age < 0.1) return m_current;
			}
			m_requested = now;
			m_result.store(Pack(++m_ticket, { kPending }));
			if (!submit(m_ticket)) {
				Publish(m_ticket, {});
				m_current = {};
			}
			return m_current;
		}

	private:
		static constexpr std::uint32_t kPending = UINT32_MAX - 1;
		static constexpr std::uint64_t Pack(std::uint32_t ticket, const Primary& primary) noexcept
		{
			return (static_cast<std::uint64_t>(ticket) << 40) |
				(static_cast<std::uint64_t>(primary.category.carried) << 39) |
				(static_cast<std::uint64_t>(primary.category.type) << 32) | primary.id;
		}
		std::atomic<std::uint64_t> m_result{ kUnknownWeapon };
		std::uint32_t m_ticket = 0;
		Primary m_current{};
		double m_requested = -1.0;
		double m_polled = -1.0;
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
