#pragma once

#include "Animation/MeleeMotion.h"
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

	enum class ConditionTest : std::uint32_t { Ignore, No, Yes };
	struct AddonConditions
	{
		ConditionTest spacesuit{};
		ConditionTest weaponDrawn{};
		ConditionTest lowGravity{};
		char equippedWeapon[268]{};  // Empty, any, none, Plugin.esm:localHex, or type:name
	};
	static_assert(sizeof(AddonConditions) == 280);

	// OSFA v1, little-endian: header, set count, per-set header + clip indices,
	// slot/clip table, consecutive MMDB v1 frames, then one Ozz archive.
	struct AddonHeader
	{
		std::uint64_t checksum = 0;  // All following bytes.
		char magic[4] = { 'O', 'S', 'F', 'A' };
		std::uint32_t version = 1;
		std::uint32_t count = 0;
		std::uint32_t frames = 0;
		char id[64]{};
	};
	static_assert(sizeof(AddonHeader) == 88);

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

	inline constexpr std::uint32_t kMaxAddonSets = 128;
	inline constexpr std::uint32_t kMaxAddonClips = 4096;  // ReadClipArchive limit
	struct AddonSetHeader
	{
		Audience audience{};
		std::int32_t priority = 0;
		AddonConditions when{};
		SurfaceKey surface{};  // Empty for no surface constraint.
		std::uint32_t count = 0;
	};
	static_assert(sizeof(AddonSetHeader) == 356);

	struct AnimSet
	{
		AddonSetHeader rule;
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
			unsigned transitions = 0;
			unsigned entryPhases = 0;
		};

		struct Selection
		{
			const ResolvedBank* holstered = nullptr;
			const ResolvedBank* combat = nullptr;
			const ResolvedBank* firstPerson = nullptr;  // Also without any pack. Null if the combat bank is missing.
			bool fullBodyMelee = false;  // The provider of combat.idle.standing requests native attack footwork.
			const MeleeMotions* melee = nullptr;
			bool operator==(const Selection&) const = default;

			[[nodiscard]] bool UsesNativeMelee(const PackState& state, bool thirdPerson) const noexcept
			{
				return fullBodyMelee && thirdPerson && state.weaponDrawn && state.weaponType == WeaponType::Melee;
			}
		};

		Report Load(const std::filesystem::path& folder, const ResolvedBank& holstered, const ResolvedBank& combat,
			ResolveWeapon resolve = nullptr);
		[[nodiscard]] bool HasSexOverrides() const noexcept { return m_bySex; }
		[[nodiscard]] bool HasConditions() const noexcept { return !m_states.empty(); }
		[[nodiscard]] bool HasSurfaces() const noexcept { return m_bySurface; }
		[[nodiscard]] bool NeedsEquipment() const noexcept { return m_states.size() > 1; }
		[[nodiscard]] Selection Defaults(Audience player) const noexcept
		{
			if (player > Audience::Female) player = Audience::Universal;
			return m_defaults[static_cast<unsigned>(player)];
		}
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
		std::map<std::string, MeleeMotions, std::less<>> m_melee;
		std::vector<std::unique_ptr<ResolvedBank>> m_variants;
	};
}
