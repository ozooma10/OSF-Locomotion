#pragma once

#include "Matching/MotionDatabase.h"

#include <span>
#include <string>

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

	[[nodiscard]] inline bool ValidateBaseBank(const Matching::MotionDatabase& db, BankKind kind, std::string& error)
	{
		const bool holstered = kind == BankKind::Holstered;
		const std::string bank = holstered ? "holstered" : "combat";
		const auto expected = BaseCatalog(kind);
		if (db.clips.size() != expected.size()) {
			error = bank + " expected " + std::to_string(expected.size()) + " clips, found " + std::to_string(db.clips.size());
			return false;
		}
		for (std::size_t i = 0; i < expected.size(); ++i) {
			const auto& clip = db.clips[i];
			const auto& spec = expected[i];
			if (clip.name != spec.name || clip.glbRelPath != spec.path || clip.isLoop != spec.loop) {
				error = bank + " clip " + std::to_string(i) + " must match " + spec.path +
					(spec.loop ? " (loop)" : " (one shot)") + ", found " + clip.name + " at " + clip.glbRelPath;
				return false;
			}
		}
		return true;
	}
}
