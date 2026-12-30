#pragma once

#include "Animation/BaseCatalog.h"
#include "Animation/ClipLoader.h"
#include "Animation/StepTracks.h"
#include "Matching/MotionDatabase.h"

#include <array>
#include <cmath>
#include <numbers>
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
		[[nodiscard]] const Matching::MotionDatabase& Database() const noexcept { return m_db; }
		[[nodiscard]] const ClipLibrary& Clips() const noexcept { return m_clips; }
		[[nodiscard]] std::span<const ClipBinding> Bindings() const noexcept { return m_bindings; }
		[[nodiscard]] Matching::GaitClipSpeeds ClipSpeeds() const noexcept { return m_clipSpeeds; }
		// Use the authored run speed only where the same style supplied both
		// the movement loop and the combat idle. A missing direction stays native.
		[[nodiscard]] float CombatRunSpeed(float right, float forward) const noexcept
		{
			if (!std::isfinite(right) || !std::isfinite(forward) || (right == 0 && forward == 0)) return 0.0f;
			const auto sector = std::lround(std::atan2(right, forward) * (4.0f / std::numbers::pi_v<float>));
			return m_combatRuns[(sector + 8) % 8];
		}

		// The same provider check as CombatRunSpeed. A directional strike can
		// hide a change of gait through a reversal and land straight on this loop.
		[[nodiscard]] int CombatRunLoop(float right, float forward) const noexcept
		{
			if (CombatRunSpeed(right, forward) <= 0.f) return -1;
			const auto sector = std::lround(std::atan2(right, forward) * (4.0f / std::numbers::pi_v<float>));
			return m_combatRunLoops[(sector + 8) % 8];
		}

		[[nodiscard]] int CombatIdleLoop(std::string_view provider) const noexcept
		{
			return m_combatIdle >= 0 && m_bindings[m_combatIdle].provider == provider ? m_combatIdle : -1;
		}

		[[nodiscard]] int CombatWalkLoop(float right, float forward) const noexcept
		{
			if (!std::isfinite(right) || !std::isfinite(forward) || (right == 0 && forward == 0)) return -1;
			const auto sector = std::lround(std::atan2(right, forward) * (4.0f / std::numbers::pi_v<float>));
			return m_combatWalkLoops[(sector + 8) % 8].value_or(-1);
		}

		// Only a first-person bank has these. Its other directions keep the pace in ClipSpeeds().
		[[nodiscard]] const std::optional<Matching::GaitClipSpeeds>& ForwardClips() const noexcept { return m_forwardClips; }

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
			return Assemble(winners, false, out, error, frameLimit);
		}

		// This strafe bank for first person. The body turns into its travel there and goes ahead with the holstered clips,
		// as in third person, but backs away with the strafe clips. Clips that first person never plays keep their index
		// but no frames, which leaves a fifth of the bank.
		[[nodiscard]] bool BuildFirstPerson(const ResolvedBank& holstered, ResolvedBank& out, std::string& error,
			std::size_t frameLimit = 1'000'000) const
		{
			static constexpr std::array<std::pair<std::string_view, std::string_view>, 4> kForward{ {
				{ "walk.forward", "combat.walk.forward" },
				{ "run.forward", "combat.run.forward" },
				{ "sprint.forward", "combat.sprint.forward" },
				{ "crouch.forward", "combat.crouch.forward" },
			} };
			std::vector<Override> forward;
			for (const auto& [from, to] : kForward) {
				const auto index = holstered.FindSlot(from);
				if (!index) {
					error = "no " + std::string(from) + " for first person";
					return false;
				}
				const std::string_view provider = holstered.m_bindings[*index].provider;
				forward.push_back({ provider == "base" ? "base.holstered" : provider, to, holstered.m_db, holstered.m_clips, *index });
			}
			if (!Assemble(forward, true, out, error, frameLimit)) return false;
			out.m_clipSpeeds = m_clipSpeeds;
			out.m_forwardClips = holstered.m_clipSpeeds;
			return true;
		}

	private:
		[[nodiscard]] bool Assemble(std::span<const Override> winners, bool firstPerson, ResolvedBank& out, std::string& error,
			std::size_t frameLimit) const
		{
			std::vector<const Override*> selected(m_bindings.size());
			for (const auto& item : winners) {
				if (!Accepts(item, error)) return false;
				const auto index = *FindSlot(item.slot);
				if (selected[index]) {
					error = "duplicate slot " + std::string(item.slot);
					return false;
				}
				selected[index] = &item;
			}
			const auto frameCount = [&](std::size_t i) -> std::uint32_t {
				if (firstPerson && !m_db.clips[i].PlaysInFirstPerson()) return 0;
				return selected[i] ? selected[i]->source.clips[selected[i]->index].frameCount : m_db.clips[i].frameCount;
			};
			std::size_t totalFrames = 0;
			for (std::size_t i = 0; i < selected.size(); ++i) totalFrames += frameCount(i);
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
				e.frameCount = frameCount(i);
				e.hasBakedEntryWindow = clip.hasBakedEntryWindow;
				e.entryStartFrame = clip.entryStartFrame;
				e.entryEndFrame = clip.entryEndFrame;
				next.clips.push_back(std::move(e));
				const auto first = input.frames.begin() + clip.startFrameIndex;
				next.frames.insert(next.frames.end(), first, first + e.frameCount);
			}
			next.BuildFrameMetadata();
			result.RefreshClipSpeeds();
			out = std::move(result);
			return true;
		}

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
			m_combatRuns = {};
			m_combatWalkLoops = {};
			m_combatIdle = -1;
			if (const auto idle = FindSlot("combat.idle.standing"); idle && m_bindings[*idle].provider != "base") {
				m_combatIdle = static_cast<int>(*idle);
				for (std::size_t i = 0; i < m_combatRuns.size(); ++i) {
					const auto walk = FindSlot(StepTracks::kSlots[1 + i]);
					if (walk && m_bindings[*walk].provider == m_bindings[*idle].provider) {
						m_combatWalkLoops[i] = static_cast<int>(*walk);
					}
					const auto run = StepTracks::kSlots[9 + i];
					if (const auto index = FindSlot(run); index && m_bindings[*index].provider == m_bindings[*idle].provider) {
						m_combatRuns[i] = meanSpeed(run, {}, 0.0f);
						m_combatRunLoops[i] = static_cast<int>(*index);
					}
				}
			}
			m_clipSpeeds.walk = meanSpeed("walk.forward", "combat.walk.forward", 1.69f);
			m_clipSpeeds.jog = meanSpeed("run.forward", "combat.run.forward", 3.83f);
			m_clipSpeeds.sprint = meanSpeed("sprint.forward", "combat.sprint.forward", 5.98f);
			m_clipSpeeds.crouch = meanSpeed("crouch.forward", "combat.crouch.forward", 1.69f);

			// Our female walk keeps the footfalls of Epic's male one, which are long steps for her.
			// Other packs keep the step they were authored with.
			const auto walk = FindSlot("walk.forward");
			if (walk && m_bindings[*walk].provider == "osf_locomotion_female") m_clipSpeeds.walkStride = 0.90f;
		}

		Matching::MotionDatabase m_db;
		ClipLibrary              m_clips;
		std::vector<ClipBinding> m_bindings;
		Matching::GaitClipSpeeds m_clipSpeeds{};
		std::array<float, 8>     m_combatRuns{};
		int                      m_combatIdle = -1;
		std::array<int, 8>       m_combatRunLoops{};
		std::array<std::optional<int>, 8> m_combatWalkLoops{};
		std::optional<Matching::GaitClipSpeeds> m_forwardClips;
	};
}
