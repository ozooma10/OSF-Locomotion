#include "Animation/AnimPacks.h"
#include "Animation/BinaryFile.h"

#include <bit>
#include <charconv>
#include <map>
#include <set>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		constexpr std::size_t kMaxAddonBytes = 256u * 1024u * 1024u;
		constexpr std::size_t kMaxTotalBytes = 512u * 1024u * 1024u;

		bool ValidId(std::string_view id)
		{
			return !id.empty() && id != "base" && id.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_-") == id.npos;
		}

		const ClipSpec* Lookup(std::string_view slot)
		{
			const auto catalog = BaseCatalog(slot.starts_with("combat.") ? BankKind::Combat : BankKind::Holstered);
			for (const auto& spec : catalog) {
				if (slot == spec.slot) return &spec;
			}
			return nullptr;
		}

		constexpr std::uint32_t kOtherWeapon = UINT32_MAX - 1;

		unsigned Specificity(const AnimSet& set)
		{
			const auto& c = set.rule.when;
			return (c.spacesuit != ConditionTest::Ignore) + (c.lowGravity != ConditionTest::Ignore) +
				(c.weaponDrawn != ConditionTest::Ignore) + (c.equippedWeapon[0] != 0) +
				!set.rule.surface.View().empty();
		}

		bool DecodeConditions(AnimSet& set)
		{
			const auto& c = set.rule.when;
			if (c.spacesuit > ConditionTest::Yes || c.weaponDrawn > ConditionTest::Yes ||
				c.lowGravity > ConditionTest::Yes ||
				c.equippedWeapon[sizeof(c.equippedWeapon) - 1]) return false;
			const std::string_view key(c.equippedWeapon);
			if (key.empty() || key == "any" || key == "none") return true;
			if (key.starts_with("type:")) {
				for (std::size_t i = 1; i < kWeaponTypes.size(); ++i) {
					if (key.substr(5) == kWeaponTypes[i]) {
						set.weaponType = static_cast<WeaponType>(i);
						return true;
					}
				}
				return false;
			}
			const auto colon = key.find(':');
			if (colon == key.npos || colon == 0 || colon > 259 || key.size() - colon > 7) return false;
			const auto file = key.substr(0, colon);
			if (file.find_first_of("/\\") != file.npos) return false;
			set.plugin = Math::ToLower(std::string(file));
			if (!set.plugin.ends_with(".esm") && !set.plugin.ends_with(".esp") && !set.plugin.ends_with(".esl")) return false;
			const auto end = key.data() + key.size();
			const auto parsed = std::from_chars(key.data() + colon + 1, end, set.localID, 16);
			return parsed.ec == std::errc{} && parsed.ptr == end && set.localID != 0;
		}

		bool Matches(const AnimSet& set, const PackState& state)
		{
			auto matches = [](ConditionTest test, std::optional<bool> value) {
				return test == ConditionTest::Ignore || (value && *value == (test == ConditionTest::Yes));
			};
			const auto& c = set.rule.when;
			if (!matches(c.spacesuit, state.spacesuit) || !matches(c.lowGravity, state.lowGravity) ||
				!matches(c.weaponDrawn, state.weaponDrawn) ||
				(!set.rule.surface.View().empty() && set.rule.surface.View() != state.surface)) return false;
			if (!c.equippedWeapon[0]) return true;
			if (state.weapon == kUnknownWeapon) return false;
			if (set.weaponType != WeaponType::Unknown) return state.weapon != 0 && set.weaponType == state.weaponType;
			if (!set.plugin.empty()) return state.weapon == set.weaponID;
			return (std::string_view(c.equippedWeapon) == "any") == (state.weapon != 0);
		}

		bool ReadSets(const AddonHeader& header, std::span<const std::byte>& data, std::vector<AnimSet>& sets)
		{
			auto read = [&](auto& value) {
				if (data.size() < sizeof(value)) return false;
				std::memcpy(&value, data.data(), sizeof(value));
				data = data.subspan(sizeof(value));
				return true;
			};

			std::uint32_t count = 0;
			if (!read(count) || !count || count > kMaxAddonSets) return false;
			sets.resize(count);
			for (auto& set : sets) {
				auto& rule = set.rule;
				if (!read(rule)) return false;
				if (rule.surface.bytes.back()) return false;
				SurfaceKey canonical{};
				if (rule.surface.bytes[0] && !canonical.Assign(rule.surface.bytes.data())) return false;
				if (canonical.bytes != rule.surface.bytes) return false;  // canonical, zero-padded
				if (rule.audience > Audience::Female || !DecodeConditions(set) ||
					!rule.count || rule.count > header.count ||
					rule.count > std::size(kHolstered) + std::size(kCombat)) return false;
				set.indices.resize(rule.count);
				for (auto& index : set.indices)
					if (!read(index) || index >= header.count) return false;
			}
			return true;
		}

		struct Candidate
		{
			const AnimPack* pack;
			const AnimSet* set;
		};

		std::size_t Index(const PackState& state) noexcept
		{
			const unsigned gravity = !state.lowGravity ? 0 : *state.lowGravity ? 1 : 2;
			return static_cast<unsigned>(state.player) * 12 + state.spacesuit * 6 + state.weaponDrawn * 3 + gravity;
		}

		// Cache by provider ID and file-wide record index. Different
		// game states with identical winners share a single motion search index.
		struct VariantBuilder
		{
			std::vector<std::unique_ptr<ResolvedBank>>& variants;
			AnimPacks::Report& report;
			std::map<std::vector<std::pair<std::string_view, std::size_t>>, const ResolvedBank*> cache;
			std::map<std::pair<const ResolvedBank*, const ResolvedBank*>, const ResolvedBank*> firstPerson;
			std::size_t remaining = 1'000'000;
			std::size_t remainingFirstPerson = 1'000'000;

			void Warn(const std::string& error)
			{
				if (std::ranges::find(report.warnings, error) == report.warnings.end()) report.warnings.push_back(error);
			}

			const ResolvedBank* Resolve(const ResolvedBank& base, BankKind kind, const PackState& state,
				const std::vector<Candidate>& candidates, bool unconditional, const ResolvedBank* fallback)
			{
				std::vector<ResolvedBank::Override> winners;
				std::vector<std::pair<std::string_view, std::size_t>> key;
				std::set<std::string_view> taken;
				for (const auto& [pack, set] : candidates) {
					const auto& rule = set->rule;
					if (rule.audience != Audience::Universal && rule.audience != state.player) continue;
					if (unconditional ? Specificity(*set) != 0 : !Matches(*set, state)) continue;
					for (auto i : set->indices) {
						const auto& slot = pack->slots[i];
						if (slot.starts_with("combat.") != (kind == BankKind::Combat) || !taken.insert(slot).second) continue;
						winners.push_back(pack->Item(i));
						key.emplace_back(pack->id, i);
					}
				}
				if (winners.empty()) return nullptr;
				std::sort(key.begin(), key.end());  // Same slots can win in a different order.
				if (const auto it = cache.find(key); it != cache.end()) return it->second;
				auto result = std::make_unique<ResolvedBank>();
				std::string error;
				if (!base.ApplyOverrides(winners, *result, error, unconditional ? 1'000'000 : remaining)) {
					Warn(error);
					return fallback;
				}
				if (!unconditional) remaining -= result->Database().frames.size();
				cache.emplace(std::move(key), result.get());
				return variants.emplace_back(std::move(result)).get();
			}

			const ResolvedBank* ResolveFirstPerson(const ResolvedBank& holstered, const ResolvedBank& combat, const ResolvedBank* fallback)
			{
				if (combat.Bindings().empty()) return nullptr;
				const std::pair key{ &holstered, &combat };
				if (const auto it = firstPerson.find(key); it != firstPerson.end()) return it->second;
				auto result = std::make_unique<ResolvedBank>();
				std::string error;
				if (!combat.BuildFirstPerson(holstered, *result, error, remainingFirstPerson)) {
					Warn(error);
					return fallback;
				}
				remainingFirstPerson -= result->Database().frames.size();
				firstPerson.emplace(key, result.get());
				return variants.emplace_back(std::move(result)).get();
			}
		};
	}

	namespace
	{
		struct TrackReader
		{
			MappedReadOnlyFile file;
			std::span<const std::byte> data;
			unsigned count = 0;
			unsigned version = 0;

			bool Read(auto& value)
			{
				if (data.size() < sizeof(value)) return false;
				std::memcpy(&value, data.data(), sizeof(value));
				data = data.subspan(sizeof(value));
				return true;
			}

			bool Open(const std::filesystem::path& path, const char* tag, std::size_t limit, unsigned latest = 1)
			{
				if (!file.Open(path, 16, limit)) return false;
				data = std::as_bytes(std::span{ file.Data(), file.Size() });
				char magic[4];
				unsigned bones;
				if (!Read(magic) || std::memcmp(magic, tag, 4) || !Read(version) || !version || version > latest ||
				    !Read(bones) || bones != kDrivenLocomotionBones.size() || !Read(count)) return false;
				for (const auto expected : kDrivenLocomotionBones) {
					char name[32];
					if (!Read(name) || name[31] || expected != name) return false;
				}
				return true;
			}
		};

		bool UnitRotation(const float* q)
		{
			const float norm = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
			return std::abs(norm - 1.0f) < 0.002f;
		}

		bool BoundedPosition(const auto& v)
		{
			return std::ranges::all_of(v, [](float x) { return std::abs(x) <= 4.0f; });
		}

		bool ReadAttackFrames(TrackReader& reader, MeleeClip& clip, unsigned frames)
		{
			clip.frames.resize(frames);
			for (auto& f : clip.frames) {
				if (!reader.Read(f) || !BoundedPosition(f.root) || !BoundedPosition(f.com) || !BoundedPosition(f.gripPos) ||
					!UnitRotation(f.gripRot) || !std::ranges::all_of(f.rotations, UnitRotation)) return false;
			}
			return true;
		}

		bool ReadLightTiming(TrackReader& reader, DirectionalLight& light, unsigned cut, const MeleeClip& clip)
		{
			using Entry = DirectionalLight::Entry;
			light.end = clip.free;
			if (reader.version < 6) {
				// Original packs have no timing record. Preserve their exact
				// layout and the original B12 to C0 spin.
				constexpr unsigned kHits[] = { 12, 7, 11 };
				constexpr unsigned kEnds[] = { 30, 24, 29 };
				if (clip.hit != kHits[cut] || clip.free != kEnds[cut]) return false;
				using Support = DirectionalLight::Support;
				constexpr Support kSupport[] = { Support::kNone, Support::kLeft, Support::kRight };
				light.support = kSupport[cut];
				light.entryStart = cut == 1 ? kMeleeLeadFrame : cut == 0 ? .75f : 0.f;
				light.entryEnd = cut == 2 ? 3.f : cut == 0 ? 6.f : 5.f;
				if (cut == 1) light.releaseMask = 1;
				if (cut == 2) light.chainEntry = Entry::kChainSpin;
			} else {
				if (!reader.Read(light.entryStart) || !reader.Read(light.entryEnd) ||
					!reader.Read(light.releaseMask) || !reader.Read(light.secondHit)) return false;
				if (!(light.entryStart >= 0.f && light.entryStart < light.entryEnd && light.entryEnd <= clip.hit) ||
					light.releaseMask > 3 || (!cut && light.releaseMask) ||
					(light.secondHit && light.secondHit <= clip.hit)) return false;
				// Never start the four-frame fade before the last authored hit.
				const auto lastHit = std::max(clip.hit, light.secondHit);
				if (lastHit > clip.free || clip.free - lastHit < 4) return false;
			}
			if (reader.version >= 7) {
				auto& travel = light.travelFrames;
				travel.resize(light.end + 1);
				if (!reader.Read(travel.front()) || travel.front() != 0.f) return false;
				for (unsigned i = 1; i <= light.end; ++i) {
					if (!reader.Read(travel[i])) return false;
					const float pace = travel[i] - travel[i - 1];
					if (!(pace >= .1999f && pace <= 1.3001f)) return false;
					if ((i == 1 || i == light.end) && std::abs(pace - 1.f) > .0001f) return false;
				}
			}
			if (light.releaseMask) light.chainEntry = Entry::kTransfer;
			return true;
		}

		bool ReadFootwork(TrackReader& reader, StepTracks::Clip& clip, unsigned frames)
		{
			auto& track = clip.frames;
			if (!track.empty()) return false;
			track.resize(frames);
			Math::Vec2 previous{};
			for (auto& f : track) {
				// A long v6 run travels farther than the four-metre pose bound.
				// Its cumulative path is bounded by the frame count and speed.
				if (!reader.Read(f) || (reader.version < 6 && !BoundedPosition(f.root)) || !BoundedPosition(f.com) ||
				    !std::ranges::all_of(f.contact, [](float x) { return x >= 0.f && x <= 1.f; }) ||
				    !std::ranges::all_of(f.rotations, UnitRotation)) return false;
				const Math::Vec2 root{ f.root[0], f.root[1] };
				if (!((root - previous).Length() * StepTracks::kFps <= 8.f)) return false;
				previous = root;
			}
			return track.front().root[0] == 0.f && track.front().root[1] == 0.f;
		}
	}

	bool StepTracks::Load(const std::filesystem::path& path)
	{
		TrackReader reader;
		if (!reader.Open(path, "OSFT", 32u * 1024u * 1024u, 2) || reader.count < kCount ||
		    reader.count > kCount + 2048 || (reader.version == 1 && reader.count != kCount)) return false;
		StepTracks next;
		next.clips.resize(2 * kStates * kStates);
		if (reader.version >= 2) next.extra.resize(kStates * kStates);
		unsigned primary = 0;
		for (unsigned i = 0; i < reader.count; ++i) {
			unsigned from, to, foot, frames;
			if (!reader.Read(from) || from >= kStates || !reader.Read(to) || to >= kStates ||
			    from == to || !reader.Read(foot) || foot > 1 || !reader.Read(frames) || frames < 3 || frames > 31) return false;
			const auto index = Index(from, to, foot != 0);
			unsigned tag = 0;
			if (reader.version >= 2 && (!reader.Read(tag) || tag > 128)) return false;
			if (tag) {
				auto& group = next.extra[index / 2];
				if (std::ranges::any_of(group, [tag](const Clip& c) { return c.phaseTag == tag; })) return false;
				++next.phaseCount;
			} else {
				++primary;
			}
			auto& clip = tag ? next.extra[index / 2].emplace_back() : next.clips[index];
			clip.phaseTag = tag;
			if (!reader.Read(clip.landingPhase) || !(clip.landingPhase >= 0.f && clip.landingPhase < 1.f)) return false;
			if (!reader.Read(clip.ankleSpan) || !BoundedPosition(clip.ankleSpan)) return false;
			if (reader.version >= 2 && (!reader.Read(clip.midpoint) || !BoundedPosition(clip.midpoint))) return false;
			if (!ReadFootwork(reader, clip, frames)) return false;
		}
		if (!reader.data.empty() || primary != kCount) return false;
		*this = std::move(next);
		return true;
	}

	bool MeleeMotions::Load(const std::filesystem::path& path)
	{
		TrackReader reader;
		if (!reader.Open(path, "OSFM", 8u * 1024u * 1024u, 7) || !reader.count || reader.count > 12) return false;
		MeleeMotions next;
		next.freeformLights = reader.version >= 2;
		next.faceTravel = reader.version >= 5;
		next.timedLights = reader.version >= 6;
		for (unsigned i = 0; i < reader.count; ++i) {
			MeleeClip clip;
			unsigned frames;
			if (!reader.Read(clip.audience) || clip.audience < 1 || clip.audience > 2 ||
				!reader.Read(clip.lead) || !((clip.lead >= 11 && clip.lead <= 13) || clip.lead == 16 || clip.lead == 17 || clip.lead == 22) ||
				next.Find(clip.audience, clip.lead) || !reader.Read(frames) || frames > 300 ||
				!reader.Read(clip.hit) || !reader.Read(clip.free) || clip.hit < 2 || clip.hit >= clip.free || clip.free >= frames ||
				!reader.Read(clip.fps) || clip.fps != 30.0f || clip.free > 90) return false;
			if (!ReadAttackFrames(reader, clip, frames)) return false;
			next.clips.push_back(std::move(clip));
		}
		// v3 only appended A. v4 stores A, B and C in graph order. The
		// shared tracks must match both rigs' hit and release markers.
		const unsigned sets = reader.version >= 4 ? 3u : reader.version == 3 ? 1u : 0u;
		for (unsigned cut = 0; cut < sets; ++cut) {
			auto& light = next.lights[cut];
			const auto* male = next.Find(1, 11 + cut);
			const auto* female = next.Find(2, 11 + cut);
			if (!male || !female || male->hit != female->hit || male->free != female->free ||
				!ReadLightTiming(reader, light, cut, *male)) return false;
			light.tracks.resize(DirectionalLight::kTracks);
			for (unsigned i = 0; auto& clip : light.tracks) {
				if (!reader.Read(clip.landingPhase) || !(clip.landingPhase >= 0.f && clip.landingPhase < 1.f) ||
				    !ReadFootwork(reader, clip, light.end + 1)) return false;
				const auto velocity = light.NominalVelocity(clip);
				const auto speed = velocity.Length();
				if (i == 0 ? speed != 0.f : i <= 8 ? (speed < .1f || speed > 2.f) : speed < 2.1f) return false;
				for (std::size_t j = 0; j < light.travelFrames.size(); ++j) {
					const auto& root = clip.frames[j].root;
					const auto expected = velocity * (light.travelFrames[j] / StepTracks::kFps);
					if ((Math::Vec2{ root[0], root[1] } - expected).Length() > .001f) return false;
				}
				++i;
			}
			if (next.timedLights) light.MeasureSpin(male->hit);
			// A single-hit spin can start on the exact outgoing B12 stance.
			// Only apply that timing to a matching splice. Independent twin
			// contacts and ordinary transfers use their own entry windows.
			if (reader.version >= 7 && cut == 2 && light.spinSign != 0.f && male->hit == 11 &&
				!light.secondHit && !light.releaseMask && light.entryStart == 0.f) {
				const auto& before = next.lights[1].tracks.front().frames;
				const auto& start = light.tracks.front().frames.front();
				constexpr auto join = DirectionalLight::kSpinJoinFrame;
				if (before.size() > join && std::ranges::equal(before[join].com, start.com)) {
					light.chainEntry = DirectionalLight::Entry::kChainSpin;
				}
			}
		}
		if (reader.version >= 4) {
			next.guard.fps = StepTracks::kFps;
			// The guard bridge samples through 270 ms and interpolates
			// against the next key. At 30 Hz it needs at least ten keys.
			unsigned frames = 21;
			if (reader.version >= 6 && (!reader.Read(frames) || frames < 10 || frames > 90)) return false;
			if (!ReadAttackFrames(reader, next.guard, frames)) return false;
		}
		if (!reader.data.empty()) return false;
		*this = std::move(next);
		return true;
	}

	bool AnimPack::Load(const std::filesystem::path& path, std::string& error)
	{
		MappedReadOnlyFile file;
		AddonHeader header;
		if (!file.Open(path, sizeof(header), kMaxAddonBytes)) {
			error = "missing, unreadable or incorrectly sized add-on";
			return false;
		}
		std::memcpy(&header, file.Data(), sizeof(header));
		const auto* hashStart = file.Data() + sizeof(header.checksum);
		if (std::memcmp(header.magic, "OSFA", 4) || header.version != 1 ||
		    !header.count || header.count > kMaxAddonClips ||
		    !header.frames || header.frames > 1'000'000 || header.id[63] || !ValidId(header.id) ||
		    header.checksum != FastHash64(hashStart, file.Size() - sizeof(header.checksum))) {
			error = "invalid OSFA header, ID or checksum";
			return false;
		}
		const auto tableSize = header.count * sizeof(AddonClip);
		const auto frameSize = header.frames * sizeof(Matching::MmdbFrame);
		AnimPack next;
		next.id = header.id;
		auto data = std::span{ file.Data(), file.Size() }.subspan(sizeof(header));
		if (!ReadSets(header, data, next.sets)) {
			error = "invalid animation set, condition or clip index";
			return false;
		}
		const auto archiveOffset = tableSize + frameSize;
		if (archiveOffset >= data.size()) {
			error = "truncated add-on";
			return false;
		}
		std::uint32_t cursor = 0;
		const auto* records = data.data();
		for (std::size_t i = 0; i < header.count; ++i) {
			AddonClip row;
			std::memcpy(&row, records + i * sizeof(row), sizeof(row));
			const auto* spec = row.slot[63] ? nullptr : Lookup(row.slot);
			if (!spec || row.name[63] || !row.name[0] ||
			    row.loop != static_cast<unsigned>(spec->loop) || !std::isfinite(row.fps) || row.fps <= 0 ||
			    row.frameCount < 2 || row.frameCount > 65536 || row.frameCount > header.frames - cursor ||
			    ((row.entryStart || row.entryEnd) && (row.entryStart >= row.entryEnd || row.entryEnd > row.frameCount))) {
				error = "unknown or incompatible slot at record " + std::to_string(i);
				return false;
			}
			next.slots.emplace_back(row.slot);
			auto& clip = next.source.clips.emplace_back();
			clip.name = row.name;
			clip.isLoop = spec->loop;
			clip.fps = row.fps;
			clip.startFrameIndex = cursor;
			clip.frameCount = row.frameCount;
			clip.hasBakedEntryWindow = row.entryEnd != 0;
			clip.entryStartFrame = row.entryStart;
			clip.entryEndFrame = row.entryEnd;
			cursor += row.frameCount;
		}
		std::vector<bool> used(header.count);
		for (const auto& set : next.sets) {
			std::set<std::string_view> seen;
			for (auto index : set.indices) {
				if (!seen.insert(next.slots[index]).second) {
					error = "duplicate slot within a set: " + next.slots[index];
					return false;
				}
				used[index] = true;
			}
		}
		if (std::find(used.begin(), used.end(), false) != used.end()) {
			error = "unreferenced animation in pack";
			return false;
		}
		if (cursor != header.frames) {
			error = "add-on frame count mismatch";
			return false;
		}
		next.source.frames.resize(cursor);
		std::memcpy(next.source.frames.data(), records + tableSize, frameSize);
		for (const auto& frame : next.source.frames) {
			for (float v : std::bit_cast<std::array<float, sizeof(frame) / sizeof(float)>>(frame)) {
				if (!std::isfinite(v)) {
					error = "non-finite motion feature";
					return false;
				}
			}
		}
		if (!ReadClipArchive(data.subspan(archiveOffset), header.count, next.animations)) {
			error = "invalid add-on Ozz data";
			return false;
		}
		for (std::size_t i = 0; i < header.count; ++i) {
			if (std::abs(next.animations.animations[i]->duration() - next.source.clips[i].DurationSec()) > 0.0001f) {
				error = "motion and pose durations differ for " + next.slots[i];
				return false;
			}
		}
		*this = std::move(next);
		return true;
	}

	AnimPacks::Report AnimPacks::Load(const std::filesystem::path& folder,
		const ResolvedBank& holstered, const ResolvedBank& combat, ResolveWeapon resolve)
	{
		*this = {};
		Report report;
		std::vector<std::filesystem::path> paths;
		std::error_code ec;
		for (std::filesystem::directory_iterator it(folder, ec), end; !ec && it != end; it.increment(ec)) {
			if (Math::ToLower(it->path().extension().string()) == ".ozzpack") paths.push_back(it->path());
		}
		if (ec && ec != std::errc::no_such_file_or_directory) report.warnings.push_back("Packs directory: " + ec.message());
		std::sort(paths.begin(), paths.end());
		std::size_t bytes = 0;
		std::vector<AnimPack> packs;
		std::map<std::string, unsigned> counts;
		std::set<std::string> fullBodyMelee;
		for (const auto& path : paths) {
			try {
				std::string error;
				AnimPack pack;
				const auto size = std::filesystem::file_size(path, ec);
				if (ec || size > kMaxTotalBytes - bytes) {
					error = "unreadable add-on or combined file size exceeded";
				} else if (pack.Load(path, error)) {
					for (std::size_t i = 0; i < pack.slots.size(); ++i) {
						const auto& base = pack.slots[i].starts_with("combat.") ? combat : holstered;
						if (!base.Accepts(pack.Item(i), error)) break;
					}
					if (error.empty()) {
						auto marker = path;
						marker.replace_extension(".fullbody");
						if (std::filesystem::is_regular_file(marker, ec)) {
							fullBodyMelee.insert(pack.id);
							marker.replace_extension(".melee");
							if (std::filesystem::is_regular_file(marker, ec)) {
								const auto motionSize = std::filesystem::file_size(marker, ec);
								MeleeMotions motions;
								if (!ec && motionSize <= kMaxTotalBytes - bytes - size && motions.Load(marker)) {
									marker.replace_extension(".steps");
									if (std::filesystem::is_regular_file(marker, ec)) {
										const auto stepSize = std::filesystem::file_size(marker, ec);
										if (!ec && stepSize <= kMaxTotalBytes - bytes - size - motionSize && motions.steps.Load(marker)) {
											bytes += stepSize;
											report.transitions += StepTracks::kCount;
											report.entryPhases += motions.steps.phaseCount;
										} else {
											report.warnings.push_back(marker.filename().string() + ": invalid transitions, using ordinary matching");
										}
									}
									motions.provider = pack.id;
									// Only this pack opts into paired, travel-facing pivots.
									motions.travelPivots = motions.faceTravel && pack.id == "osf_single_saber_survivor";
									m_melee.emplace(pack.id, std::move(motions));
									bytes += motionSize;
								} else {
									report.warnings.push_back(marker.filename().string() + ": invalid attack tracks, using native attacks");
								}
							}
						}
						bytes += size;
						++counts[pack.id];
						packs.push_back(std::move(pack));
						continue;
					}
				}
				report.warnings.push_back(path.filename().string() + ": " + error);
			} catch (const std::exception& ex) {
				report.warnings.push_back(std::string("could not read add-on: ") + ex.what());
			}
		}
		for (const auto& [id, count] : counts) {
			if (count > 1) report.warnings.push_back("skipping duplicate pack ID " + id);
		}
		std::erase_if(packs, [&](const auto& pack) { return counts.at(pack.id) > 1; });
		// Storage is stable from here through the last table build. An absent
		// optional plugin disables only the sets referencing that plugin.
		std::vector<Candidate> candidates;
		std::set<std::uint32_t> weapons;
		std::set<WeaponType> types;
		std::set<std::string_view> surfaces;
		for (auto& pack : packs) {
			const auto before = candidates.size();
			for (std::size_t i = 0; i < pack.sets.size(); ++i) {
				auto& set = pack.sets[i];
				const auto& when = set.rule.when;
				if (!set.plugin.empty()) {
					set.weaponID = resolve ? resolve(set.plugin, set.localID) : 0;
					if (!set.weaponID || set.weaponID >= 0xff000000u) {
						report.warnings.push_back(pack.id + " set " + std::to_string(i + 1) +
							": unavailable equippedWeapon " + when.equippedWeapon);
						continue;
					}
					weapons.insert(set.weaponID);
				}
				if (set.weaponType != WeaponType::Unknown) types.insert(set.weaponType);
				if (when.equippedWeapon[0]) {
					weapons.insert(0);
					weapons.insert(kOtherWeapon);
				}
				if (Specificity(set)) weapons.insert(kUnknownWeapon);
				if (!set.rule.surface.View().empty()) surfaces.insert(set.rule.surface.View());
				candidates.push_back({ &pack, &set });
			}
			if (candidates.size() != before) report.loaded.push_back(pack.id);
		}
		// Preserve manifest order as the final tie-break within one pack.
		std::stable_sort(candidates.begin(), candidates.end(), [](const Candidate& lhs, const Candidate& rhs) {
			const auto& a = lhs.set->rule;
			const auto& b = rhs.set->rule;
			if (a.priority != b.priority) return a.priority > b.priority;
			if ((a.audience == Audience::Universal) != (b.audience == Audience::Universal))
				return b.audience == Audience::Universal;
			if (Specificity(*lhs.set) != Specificity(*rhs.set)) return Specificity(*lhs.set) > Specificity(*rhs.set);
			if (lhs.set->plugin.empty() != rhs.set->plugin.empty()) return !lhs.set->plugin.empty();
			if ((lhs.set->weaponType == WeaponType::Unknown) != (rhs.set->weaponType == WeaponType::Unknown))
				return rhs.set->weaponType == WeaponType::Unknown;
			return lhs.pack->id < rhs.pack->id;
		});

		VariantBuilder builder{ m_variants, report, {} };
		const auto standing = combat.FindSlot("combat.idle.standing");
		auto build = [&](const PackState& state, bool unconditional) {
			const auto fallback = m_defaults[static_cast<unsigned>(state.player)];
			Selection selection{
				builder.Resolve(holstered, BankKind::Holstered, state, candidates, unconditional, fallback.holstered),
				builder.Resolve(combat, BankKind::Combat, state, candidates, unconditional, fallback.combat)
			};
			selection.firstPerson = builder.ResolveFirstPerson(selection.holstered ? *selection.holstered : holstered,
				selection.combat ? *selection.combat : combat, fallback.firstPerson);
			if (standing && selection.combat) {
				const auto& provider = selection.combat->Bindings()[*standing].provider;
				selection.fullBodyMelee = fullBodyMelee.contains(provider);
				const auto it = m_melee.find(provider);
				if (it != m_melee.end()) selection.melee = &it->second;
			}
			return selection;
		};
		for (unsigned i = 0; i < m_defaults.size(); ++i) {
			m_defaults[i] = build({ static_cast<Audience>(i) }, true);
			m_bySex |= m_defaults[i] != m_defaults[0];
		}
		// Preserve exact matches and fill their omitted slots from type rules.
		// Materialize only types requested by an installed pack.
		m_byWeaponType = !types.empty();
		auto buildTable = [&](std::uint32_t weapon, WeaponType type) {
			auto& tables = m_states[{ weapon, type }];
			auto fill = [&](Table& table, std::string_view surface) {
				for (bool suit : { false, true }) {
					for (bool drawn : { false, true }) {
						for (auto low : { std::optional<bool>{}, std::optional{ true }, std::optional{ false } }) {
							PackState state{ Audience::Universal, suit, drawn, low, weapon, type, surface };
							const auto universal = build(state, false);
							table[Index(state)] = universal;
							for (auto sex : { Audience::Male, Audience::Female }) {
								state.player = sex;
								const auto selection = build(state, false);
								table[Index(state)] = selection;
								m_bySex |= selection != universal;
							}
						}
					}
				}
			};
			fill(tables.ordinary, {});
			// One mutually exclusive key per state. Never build combinations of
			// providers or store a table identical to the ordinary equipment case.
			for (auto name : surfaces) {
				Table table{};
				fill(table, name);
				if (table != tables.ordinary) {
					tables.surfaces.emplace(name, table);
					m_bySurface = true;
				}
			}
		};
		for (auto weapon : weapons) buildTable(weapon, WeaponType::Unknown);
		for (auto type : types) {
			for (auto weapon : weapons) {
				if (weapon != 0 && weapon != kUnknownWeapon) buildTable(weapon, type);
			}
		}
		return report;
	}

	AnimPacks::Selection AnimPacks::Select(const PackState& state) const noexcept
	{
		if (!HasConditions()) return Defaults(state.player);
		PackState safe = state;
		if (safe.player > Audience::Female) safe.player = Audience::Universal;
		const auto weapon = NeedsEquipment() ? safe.weapon : kUnknownWeapon;
		auto type = safe.weaponType;
		if (!m_byWeaponType || !weapon || weapon == kUnknownWeapon || !m_states.contains({ kOtherWeapon, type }))
			type = WeaponType::Unknown;
		auto it = m_states.find({ weapon, type });
		if (it == m_states.end()) it = m_states.find({ kOtherWeapon, type });
		const auto& tables = it->second;
		if (!state.surface.empty() && !tables.surfaces.empty()) {
			const auto found = tables.surfaces.find(state.surface);
			if (found != tables.surfaces.end()) return found->second[Index(safe)];
		}
		return tables.ordinary[Index(safe)];
	}
}
