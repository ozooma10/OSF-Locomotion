#pragma once

#include "Animation/ResolvedBank.h"
#include "Surface.h"

#include <array>
#include <map>

namespace OSF::Locomotion::Animation
{
	// Unknown player sex uses only universal replacements.
	enum class Audience : std::uint32_t { Universal, Male, Female };

	// Runtime IDs are session-local. Only plugin:local keys go on disk.
	inline constexpr std::uint32_t kUnknownWeapon = UINT32_MAX;
	using ResolveWeapon = std::uint32_t (*)(std::string_view plugin, std::uint32_t local);

	enum class WeaponType : std::uint8_t { Unknown, Pistol, Rifle, Shotgun, Heavy, Melee };
	inline constexpr std::array<std::string_view, 6> kWeaponTypes{
		"unknown", "pistol", "rifle", "shotgun", "heavy", "melee"
	};

	struct PackState
	{
		Audience player = Audience::Universal;
		bool spacesuit = false;
		bool weaponDrawn = false;
		std::optional<bool> lowGravity;
		std::uint32_t weapon = kUnknownWeapon;  // Zero means confirmed empty.
		WeaponType weaponType{};
		std::string_view surface{};

		static std::optional<bool> LowGravity(bool known, float g, bool zeroG) noexcept
		{
			if (!known || !std::isfinite(g) || zeroG || g <= 0.02f) return {};
			return g < 0.8f;
		}
	};

	// OSFA v2 inserts this fixed-size record immediately after the v1 header.
	enum class ConditionTest : std::uint32_t { Ignore, No, Yes };
	struct AddonConditions
	{
		ConditionTest spacesuit{};
		ConditionTest weaponDrawn{};
		ConditionTest lowGravity{};
		char equippedWeapon[268]{};  // Empty, any, none, Plugin.esm:localHex, or type:name
	};
	static_assert(sizeof(AddonConditions) == 280);

	// OSFA v1, little-endian. Header, one record per slot, consecutive MMDB v3
	// frames in record order, then one Ozz archive with the same clip order.
	struct AddonHeader
	{
		std::uint64_t checksum = 0;  // All following bytes.
		char magic[4] = { 'O', 'S', 'F', 'A' };
		std::uint32_t version = 1;
		Audience audience = Audience::Universal;
		std::int32_t priority = 0;
		std::uint32_t count = 0;
		std::uint32_t frames = 0;
		char id[64]{};
	};
	static_assert(sizeof(AddonHeader) == 96);

	struct AddonClip
	{
		char slot[64]{};
		char name[64]{};
		float fps = 0;
		std::uint32_t frameCount = 0;
		std::uint32_t loop = 0;
		std::uint32_t entryStart = 0;
		std::uint32_t entryEnd = 0;  // Zero for unbounded entry.
	};
	static_assert(sizeof(AddonClip) == 148);

	// OSFA v3 adds a set count and one header followed by count uint32
	// clip indices per set. All sets reference the same slot/clip table.
	inline constexpr std::uint32_t kMaxAddonSets = 128;
	inline constexpr std::uint32_t kMaxAddonClips = 4096;  // ReadClipArchive limit
	struct AddonSetHeader
	{
		Audience audience{};
		std::int32_t priority = 0;
		AddonConditions when{};
		std::uint32_t count = 0;
	};
	static_assert(sizeof(AddonSetHeader) == 292);

	// OSFA v5 stores a 64-byte surface selector after each v3 set header.
	// Empty selectors have no surface constraint.
	struct AnimSet
	{
		AddonSetHeader rule;
		SurfaceKey surface;
		std::vector<std::uint32_t> indices;
		WeaponType weaponType{};
		std::uint32_t weaponID = kUnknownWeapon;
		std::uint32_t localID = 0;
		std::string plugin;
	};

	struct AnimPack
	{
		std::string id;
		std::vector<AnimSet> sets;
		std::vector<std::string> slots;
		Matching::MotionDatabase source;
		ClipLibrary animations;

		[[nodiscard]] bool Load(const std::filesystem::path& path, std::string& error);
		[[nodiscard]] ResolvedBank::Override Item(std::size_t i) const
		{
			return { id, slots[i], source, animations, i };
		}
	};

	// Startup only. Every non-null result owns its data for the driver's lifetime.
	class AnimPacks
	{
	public:
		struct Report
		{
			std::vector<std::string> loaded;
			std::vector<std::string> warnings;
		};

		struct Selection
		{
			const ResolvedBank* holstered = nullptr;
			const ResolvedBank* combat = nullptr;
			bool operator==(const Selection&) const = default;
		};

		Report Load(const std::filesystem::path& folder, const ResolvedBank& holstered, const ResolvedBank& combat,
			ResolveWeapon resolve = nullptr);
		[[nodiscard]] bool HasSexOverrides() const noexcept { return m_bySex; }
		[[nodiscard]] bool HasConditions() const noexcept { return !m_states.empty(); }
		[[nodiscard]] bool HasSurfaces() const noexcept { return m_bySurface; }
		[[nodiscard]] bool NeedsEquipment() const noexcept { return m_states.size() > 1; }
		[[nodiscard]] bool NeedsWeaponType() const noexcept { return m_byWeaponType; }
		[[nodiscard]] Selection Select(const PackState& state) const noexcept;
		[[nodiscard]] const ResolvedBank* Find(BankKind kind, Audience player) const noexcept
		{
			const auto selected = Select({ player });
			return kind == BankKind::Combat ? selected.combat : selected.holstered;
		}

	private:
		bool m_bySex = false;
		bool m_byWeaponType = false;
		bool m_bySurface = false;
		std::array<Selection, 3> m_defaults{};
		// 3 audiences x 2 visible outfits x 2 draw states x 3 gravity states.
		using EquipmentKey = std::pair<std::uint32_t, WeaponType>;
		using Table = std::array<Selection, 36>;
		struct Tables
		{
			Table ordinary{};
			std::map<std::string, Table, std::less<>> surfaces;
		};
		std::map<EquipmentKey, Tables> m_states;
		std::vector<std::unique_ptr<ResolvedBank>> m_variants;
	};
}
