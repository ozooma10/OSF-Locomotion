#pragma once

#include <span>

namespace OSF::Locomotion::Animation
{
	enum class BankKind { Holstered, Combat };

	struct ClipSpec
	{
		const char* slot;
		const char* name;
		const char* path;
		bool        loop;
	};

#include "PackClips.inc"

	[[nodiscard]] inline std::span<const ClipSpec> BaseCatalog(BankKind kind) noexcept
	{
		if (kind == BankKind::Holstered) return kHolstered;
		return kCombat;
	}
}
