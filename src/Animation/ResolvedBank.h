#pragma once

#include "Animation/BaseCatalog.h"
#include "Animation/ClipLoader.h"
#include "Matching/MotionDatabase.h"

#include <cmath>
#include <cstring>
#include <optional>

namespace OSF::Locomotion::Animation
{
	// Slot is a static catalog key. Source index belongs to the provider, while
	// the index into Bindings(), Database() and Clips() stays bank-local.
	struct ClipBinding
	{
		std::string_view slot;
		std::string      provider;
		std::size_t      sourceIndex;
	};

	// Assemble before configuring the driver. All consumers (including jumps,
	// stance changes and idle breaks) then see the same dense table.
	class ResolvedBank
	{
	public:
		[[nodiscard]] const Matching::MotionDatabase& Database() const noexcept { return _db; }
		[[nodiscard]] const ClipLibrary& Clips() const noexcept { return _clips; }
		[[nodiscard]] std::span<const ClipBinding> Bindings() const noexcept { return _bindings; }

		// Both loaders already validate the base animation count. Preserve legacy
		// or partial banks, leaving unrecognized clips playable but untargetable.
		void BindBase(BankKind kind, Matching::MotionDatabase&& db, ClipLibrary&& clips)
		{
			const auto catalog = BaseCatalog(kind);
			std::vector<ClipBinding> bindings;
			bindings.reserve(db.clips.size());
			for (std::size_t i = 0; i < db.clips.size(); ++i) {
				const auto& clip = db.clips[i];
				const auto matches = [&](const ClipSpec& spec) {
					return clip.name == spec.name && clip.isLoop == spec.loop;
				};
				std::string_view slot;
				if (i < catalog.size() && matches(catalog[i])) {
					slot = catalog[i].slot;
				} else if (auto it = std::find_if(catalog.begin(), catalog.end(), matches); it != catalog.end()) {
					slot = it->slot;
				}
				bindings.push_back({ slot, "base", i });
			}
			_bindings = std::move(bindings);
			_db = std::move(db);
			_clips = std::move(clips);
		}

		[[nodiscard]] std::optional<std::size_t> FindSlot(std::string_view slot) const noexcept
		{
			if (slot.empty()) return {};
			std::optional<std::size_t> result;
			for (std::size_t i = 0; i < _bindings.size(); ++i) {
				if (_bindings[i].slot != slot) continue;
				if (result) return {};  // Ambiguous legacy bank.
				result = i;
			}
			return result;
		}

		// Load-time only. One target key per decoded source clip, in source
		// order. A rejected set leaves all previously bound providers intact.
		[[nodiscard]] bool ApplyOverrides(std::string_view provider, std::span<const std::string_view> slots,
			const Matching::MotionDatabase& source, ClipLibrary&& animations, std::string& error)
		{
			if (provider.empty() || provider == "base" || slots.empty() || slots.size() > _bindings.size() ||
			    slots.size() != source.clips.size() || slots.size() != animations.animations.size() ||
			    !_clips.Valid() || !animations.Valid() || !SameSkeleton(*_clips.skeleton, *animations.skeleton)) {
				error = "invalid provider, clip count or skeleton";
				return false;
			}

			auto bindings = _bindings;
			const auto absent = slots.size();
			std::vector<std::size_t> selected(_bindings.size(), absent);
			for (std::size_t i = 0; i < slots.size(); ++i) {
				const auto index = FindSlot(slots[i]);
				if (!index || selected[*index] != absent) {
					error = "unknown or duplicate animation slot " + std::string(slots[i]);
					return false;
				}
				const auto& entry = source.clips[i];
				const auto& anim = animations.animations[i];
				if (!anim || anim->num_tracks() != _clips.NumJoints() ||
				    entry.isLoop != _db.clips[*index].isLoop || !std::isfinite(entry.fps) || entry.fps <= 0 ||
				    entry.frameCount < 2 || entry.frameCount > 65536 || entry.startFrameIndex >= source.frames.size() ||
				    entry.frameCount > source.frames.size() - entry.startFrameIndex ||
				    !(std::abs(anim->duration() - entry.DurationSec()) <= 0.0001f) ||
				    (entry.hasBakedEntryWindow && (entry.entryStartFrame >= entry.entryEndFrame ||
				                                   entry.entryEndFrame > entry.frameCount))) {
					error = "incompatible animation or feature range for " + std::string(slots[i]);
					return false;
				}
				selected[*index] = i;
				bindings[*index].provider = provider;
				bindings[*index].sourceIndex = i;
			}

			Matching::MotionDatabase next;
			next.clips.reserve(_bindings.size());
			next.frames.reserve(_db.frames.size());
			for (std::size_t i = 0; i < selected.size(); ++i) {
				const bool replace = selected[i] != absent;
				const auto& input = replace ? source : _db;
				const auto& clip = input.clips[replace ? selected[i] : i];
				if (next.frames.size() + clip.frameCount > 1'000'000) {
					error = "combined bank exceeds MMDB frame limit";
					return false;
				}
				// Copy only authored data. A new clip can have a different duration,
				// entry window and braking phase, regardless of its filename.
				Matching::ClipEntry e;
				static_cast<Matching::ClipRole&>(e) = _db.clips[i];
				e.name = clip.name;
				e.glbRelPath = clip.glbRelPath;
				e.fps = clip.fps;
				e.startFrameIndex = static_cast<std::uint32_t>(next.frames.size());
				e.frameCount = clip.frameCount;
				e.hasBakedEntryWindow = clip.hasBakedEntryWindow;
				e.entryStartFrame = clip.entryStartFrame;
				e.entryEndFrame = clip.entryEndFrame;
				next.clips.push_back(std::move(e));
				const auto first = input.frames.begin() + clip.startFrameIndex;
				next.frames.insert(next.frames.end(), first, first + clip.frameCount);
			}
			next.BuildFrameMetadata();

			// No further validation or allocations after taking ownership of poses.
			for (std::size_t i = 0; i < selected.size(); ++i) {
				if (selected[i] != absent) _clips.animations[i] = std::move(animations.animations[selected[i]]);
			}
			_db = std::move(next);
			_bindings = std::move(bindings);
			return true;
		}

	private:
		static bool SameSkeleton(const ozz::animation::Skeleton& a, const ozz::animation::Skeleton& b)
		{
			if (a.num_joints() != b.num_joints()) return false;
			for (int i = 0; i < a.num_joints(); ++i) {
				if (a.joint_parents()[i] != b.joint_parents()[i] ||
				    std::strcmp(a.joint_names()[i], b.joint_names()[i]) != 0) return false;
			}
			return true;
		}

		Matching::MotionDatabase _db;
		ClipLibrary              _clips;
		std::vector<ClipBinding> _bindings;
	};
}
