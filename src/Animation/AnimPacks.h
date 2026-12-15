#pragma once

#include "Animation/ResolvedBank.h"

#include <array>

namespace OSF::Locomotion::Animation
{
	// Unknown player sex uses only universal replacements.
	enum class Audience : std::uint32_t { Universal, Male, Female };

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

	struct AnimPack
	{
		std::string id;
		Audience audience{};
		std::int32_t priority = 0;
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

		Report Load(const std::filesystem::path& folder, const ResolvedBank& holstered, const ResolvedBank& combat);
		[[nodiscard]] bool HasSexOverrides() const noexcept;
		[[nodiscard]] const ResolvedBank* Find(BankKind kind, Audience player) const noexcept;

	private:
		using Variants = std::array<std::unique_ptr<ResolvedBank>, 3>;
		Variants _holstered, _combat;
	};
}
