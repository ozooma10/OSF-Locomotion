#pragma once

#include "Animation/BaseCatalog.h"
#include "Animation/ClipLoader.h"
#include "Matching/MotionDatabase.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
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
		struct GaitClipSpeeds
		{
			float walk = 1.69f;
			float jog = 3.83f;
			float sprint = 5.98f;
		};

		[[nodiscard]] const Matching::MotionDatabase& Database() const noexcept { return m_db; }
		[[nodiscard]] const ClipLibrary& Clips() const noexcept { return m_clips; }
		[[nodiscard]] std::span<const ClipBinding> Bindings() const noexcept { return m_bindings; }
		// Whether the standing idle is ours. Packs can replace it.
		[[nodiscard]] bool HasBuiltInIdle() const noexcept { return m_builtInIdle; }
		// When a built-in clip comes to rest in that idle, in seconds from its start. Negative infinity for clips
		// that stand throughout, and infinity for those that end some other way.
		[[nodiscard]] float RestSec(std::int32_t index) const noexcept
		{
			return index >= 0 && static_cast<std::size_t>(index) < m_restSec.size() ? m_restSec[index] : kNeverRests;
		}
		[[nodiscard]] GaitClipSpeeds ClipSpeeds() const noexcept { return m_clipSpeeds; }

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
			m_bindings = std::move(bindings);
			m_db = std::move(db);
			m_clips = std::move(clips);
			RefreshClipSpeeds();
			RefreshRest();
		}

		[[nodiscard]] std::optional<std::size_t> FindSlot(std::string_view slot) const noexcept
		{
			if (slot.empty()) return {};
			std::optional<std::size_t> result;
			for (std::size_t i = 0; i < m_bindings.size(); ++i) {
				if (m_bindings[i].slot != slot) continue;
				if (result) return {};  // Ambiguous legacy bank.
				result = i;
			}
			return result;
		}

		// Borrows decoded input only during startup. The resolved result owns all
		// feature rows, binding strings and shared references to its Ozz tracks.
		struct Override
		{
			std::string_view provider;
			std::string_view slot;
			const Matching::MotionDatabase& source;
			const ClipLibrary& animations;
			std::size_t index;
		};

		[[nodiscard]] bool Accepts(const Override& item, std::string& error) const
		{
			const auto target = FindSlot(item.slot);
			const auto& source = item.source;
			const auto& animations = item.animations;
			if (!target || item.provider.empty() || item.provider == "base" ||
			    item.index >= source.clips.size() || source.clips.size() != animations.animations.size() ||
			    !m_clips.Valid() || !animations.Valid() || !SameSkeleton(*m_clips.skeleton, *animations.skeleton)) {
				error = "unknown slot, invalid provider or incompatible skeleton for " + std::string(item.slot);
				return false;
			}
			const auto& entry = source.clips[item.index];
			const auto& anim = animations.animations[item.index];
			if (!anim || anim->num_tracks() != m_clips.NumJoints() ||
			    entry.isLoop != m_db.clips[*target].isLoop || !std::isfinite(entry.fps) || entry.fps <= 0 ||
			    entry.frameCount < 2 || entry.frameCount > 65536 || entry.startFrameIndex >= source.frames.size() ||
			    entry.frameCount > source.frames.size() - entry.startFrameIndex ||
			    !(std::abs(anim->duration() - entry.DurationSec()) <= 0.0001f) ||
			    (entry.hasBakedEntryWindow && (entry.entryStartFrame >= entry.entryEndFrame ||
			                                   entry.entryEndFrame > entry.frameCount))) {
				error = "incompatible animation or feature range for " + std::string(item.slot);
				return false;
			}
			return true;
		}

		// Resolve all winners at once so even a large pack stack builds just one
		// search index per distinct set. Leave the destination intact on failure.
		[[nodiscard]] bool ApplyOverrides(std::span<const Override> winners, ResolvedBank& out, std::string& error,
			std::size_t frameLimit = 1'000'000) const
		{
			if (winners.empty() || winners.size() > m_bindings.size()) {
				error = "invalid override count";
				return false;
			}
			std::vector<const Override*> selected(m_bindings.size());
			std::size_t totalFrames = m_db.frames.size();
			for (const auto& item : winners) {
				if (!Accepts(item, error)) return false;
				const auto index = *FindSlot(item.slot);
				if (selected[index]) {
					error = "duplicate slot " + std::string(item.slot);
					return false;
				}
				selected[index] = &item;
				totalFrames += item.source.clips[item.index].frameCount;
				totalFrames -= m_db.clips[index].frameCount;
			}
			if (totalFrames > frameLimit) {
				error = "resolved animation banks exceed frame budget, using unconditional fallback";
				return false;
			}
			ResolvedBank result;
			result.m_clips = m_clips;
			result.m_bindings = m_bindings;
			auto& next = result.m_db;
			next.clips.reserve(m_bindings.size());
			next.frames.reserve(totalFrames);
			for (std::size_t i = 0; i < selected.size(); ++i) {
				const auto* item = selected[i];
				const auto& input = item ? item->source : m_db;
				const auto& clip = input.clips[item ? item->index : i];
				if (item) {
					auto& binding = result.m_bindings[i];
					binding.provider = item->provider;
					binding.sourceIndex = item->index;
					result.m_clips.animations[i] = item->animations.animations[item->index];
				}
				// Recompute frame-dependent metadata for the destination role.
				Matching::ClipEntry e;
				static_cast<Matching::ClipRole&>(e) = m_db.clips[i];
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
			result.RefreshClipSpeeds();
			result.RefreshRest();
			out = std::move(result);
			return true;
		}

	private:
		void RefreshClipSpeeds() noexcept
		{
			m_clipSpeeds = {};
			auto meanSpeed = [&](std::string_view slotA, std::string_view slotB, float fallback) noexcept -> float {
				auto idx = FindSlot(slotA);
				if (!idx) idx = FindSlot(slotB);
				if (!idx || *idx >= m_db.clips.size()) return fallback;
				const auto& c = m_db.clips[*idx];
				if (c.frameCount == 0u || c.startFrameIndex + c.frameCount > m_db.frames.size()) return fallback;
				double sum = 0.0;
				for (std::uint32_t f = 0; f < c.frameCount; ++f) {
					sum += m_db.frames[c.startFrameIndex + f].rootSpeedXY;
				}
				const float avg = static_cast<float>(sum / static_cast<double>(c.frameCount));
				return (std::isfinite(avg) && avg > 0.25f) ? avg : fallback;
			};
			m_clipSpeeds.walk = meanSpeed("walk.forward", "combat.walk.forward", 1.69f);
			m_clipSpeeds.jog = meanSpeed("run.forward", "combat.run.forward", 3.83f);
			m_clipSpeeds.sprint = meanSpeed("sprint.forward", "combat.sprint.forward", 5.98f);
		}

		void RefreshRest()
		{
			using Matching::ClipKind;
			const auto builtIn = [&](std::size_t i) { return m_bindings[i].provider == "base"; };
			const auto standing = [](const Matching::ClipEntry& clip) {
				return clip.Kind() == ClipKind::kIdle && clip.isLoop && !clip.isCrouch;
			};
			m_restSec.assign(m_db.clips.size(), kNeverRests);
			const auto idle = std::ranges::find_if(m_db.clips, standing);
			m_builtInIdle = idle != m_db.clips.end() && builtIn(static_cast<std::size_t>(idle - m_db.clips.begin()));
			if (!m_builtInIdle) return;

			// A landing or a rise from a crouch is over once the hips are still.
			const auto hipsStill = [&](const Matching::ClipEntry& clip) {
				auto frame = clip.frameCount;
				while (frame > 0) {
					const auto& v = m_db.frames[clip.startFrameIndex + frame - 1].hipsVel;
					if (std::hypot(v[0], v[1], v[2]) > 0.2f) break;
					--frame;
				}
				return static_cast<float>(frame) / clip.fps;
			};
			for (std::size_t i = 0; i < m_db.clips.size(); ++i) {
				const auto& clip = m_db.clips[i];
				if (!builtIn(i) || clip.isCrouch) continue;
				switch (clip.Kind()) {
				case ClipKind::kIdle:
					if (clip.isLoop) m_restSec[i] = -kNeverRests;
					break;
				case ClipKind::kStandTurn:
				case ClipKind::kMicroStep:
					m_restSec[i] = -kNeverRests;
					break;
				case ClipKind::kStop:
					if (clip.stopZeroSpeedFrame > 0) m_restSec[i] = static_cast<float>(clip.stopZeroSpeedFrame) / clip.fps;
					break;
				case ClipKind::kStanceTransition:
					m_restSec[i] = hipsStill(clip);
					break;
				case ClipKind::kJump:
					if (clip.jumpKind >= Matching::JumpClipKind::kLandLight && clip.jumpTargetGait == 0) m_restSec[i] = hipsStill(clip);
					break;
				default:
					break;
				}
			}
		}
		static bool SameSkeleton(const ozz::animation::Skeleton& a, const ozz::animation::Skeleton& b)
		{
			if (a.num_joints() != b.num_joints()) return false;
			for (int i = 0; i < a.num_joints(); ++i) {
				if (a.joint_parents()[i] != b.joint_parents()[i] ||
				    std::strcmp(a.joint_names()[i], b.joint_names()[i]) != 0) return false;
			}
			return true;
		}

		Matching::MotionDatabase m_db;
		ClipLibrary              m_clips;
		std::vector<ClipBinding> m_bindings;
		GaitClipSpeeds           m_clipSpeeds{};
		static constexpr float   kNeverRests = std::numeric_limits<float>::infinity();
		std::vector<float>       m_restSec;
		bool                     m_builtInIdle = false;
	};
}
