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

		unsigned Specificity(const AddonConditions& c)
		{
			return (c.spacesuit != ConditionTest::Ignore) + (c.lowGravity != ConditionTest::Ignore) +
				(c.weaponDrawn != ConditionTest::Ignore) + (c.equippedWeapon[0] != 0);
		}

		bool DecodeConditions(AnimPack& pack)
		{
			const auto& c = pack.when;
			if (!Specificity(c) || c.spacesuit > ConditionTest::Yes || c.weaponDrawn > ConditionTest::Yes ||
				c.lowGravity > ConditionTest::Yes || c.equippedWeapon[sizeof(c.equippedWeapon) - 1]) return false;
			const std::string_view key(c.equippedWeapon);
			if (key.empty() || key == "any" || key == "none") return true;
			// The type: namespace cannot be mistaken for a plugin key by v2 readers.
			if (key.starts_with("type:")) {
				for (std::size_t i = 1; i < kWeaponTypes.size(); ++i) {
					if (key.substr(5) == kWeaponTypes[i]) {
						pack.weaponType = static_cast<WeaponType>(i);
						return true;
					}
				}
				return false;
			}
			const auto colon = key.find(':');
			if (colon == key.npos || colon == 0 || colon > 259 || key.size() - colon > 7) return false;
			const auto file = key.substr(0, colon);
			if (file.find_first_of("/\\") != file.npos) return false;
			pack.plugin = Math::ToLower(std::string(file));
			if (!pack.plugin.ends_with(".esm") && !pack.plugin.ends_with(".esp") && !pack.plugin.ends_with(".esl")) return false;
			const auto end = key.data() + key.size();
			const auto parsed = std::from_chars(key.data() + colon + 1, end, pack.localID, 16);
			return parsed.ec == std::errc{} && parsed.ptr == end && pack.localID != 0;
		}

		bool Matches(const AnimPack& pack, const PackState& state)
		{
			auto matches = [](ConditionTest test, std::optional<bool> value) {
				return test == ConditionTest::Ignore || (value && *value == (test == ConditionTest::Yes));
			};
			const auto& c = pack.when;
			if (!matches(c.spacesuit, state.spacesuit) || !matches(c.lowGravity, state.lowGravity) ||
				!matches(c.weaponDrawn, state.weaponDrawn)) return false;
			if (!c.equippedWeapon[0]) return true;
			if (state.weapon == kUnknownWeapon) return false;
			if (pack.weaponType != WeaponType::Unknown) return state.weapon != 0 && pack.weaponType == state.weaponType;
			if (!pack.plugin.empty()) return state.weapon == pack.weaponID;
			return (std::string_view(c.equippedWeapon) == "any") == (state.weapon != 0);
		}

		std::size_t Index(const PackState& state) noexcept
		{
			const unsigned gravity = !state.lowGravity ? 0 : *state.lowGravity ? 1 : 2;
			return static_cast<unsigned>(state.player) * 12 + state.spacesuit * 6 + state.weaponDrawn * 3 + gravity;
		}

		// Keys use unique provider/slot pairs in precedence order. Different
		// game states with identical winners share a single motion search index.
		struct VariantBuilder
		{
			std::vector<std::unique_ptr<ResolvedBank>>& variants;
			AnimPacks::Report& report;
			std::map<std::vector<std::pair<std::string_view, std::size_t>>, const ResolvedBank*> cache;
			std::size_t remaining = 1'000'000;

			const ResolvedBank* Resolve(const ResolvedBank& base, BankKind kind, const PackState& state,
				const std::vector<AnimPack>& packs, bool unconditional, const ResolvedBank* fallback)
			{
				std::vector<ResolvedBank::Override> winners;
				std::vector<std::pair<std::string_view, std::size_t>> key;
				std::set<std::string_view> taken;
				for (const auto& pack : packs) {
					if (pack.audience != Audience::Universal && pack.audience != state.player) continue;
					if (unconditional ? Specificity(pack.when) != 0 : !Matches(pack, state)) continue;
					for (std::size_t i = 0; i < pack.slots.size(); ++i) {
						const auto& slot = pack.slots[i];
						if (slot.starts_with("combat.") != (kind == BankKind::Combat) || !taken.insert(slot).second) continue;
						winners.push_back(pack.Item(i));
						key.emplace_back(pack.id, i);
					}
				}
				if (winners.empty()) return nullptr;
				if (const auto it = cache.find(key); it != cache.end()) return it->second;
				auto result = std::make_unique<ResolvedBank>();
				std::string error;
				if (!base.ApplyOverrides(winners, *result, error, unconditional ? 1'000'000 : remaining)) {
					if (std::ranges::find(report.warnings, error) == report.warnings.end()) report.warnings.push_back(error);
					return fallback;
				}
				if (!unconditional) remaining -= result->Database().frames.size();
				cache.emplace(std::move(key), result.get());
				return variants.emplace_back(std::move(result)).get();
			}
		};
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
		if (std::memcmp(header.magic, "OSFA", 4) || (header.version != 1 && header.version != 2) || header.audience > Audience::Female ||
		    !header.count || header.count > std::size(kHolstered) + std::size(kCombat) ||
		    !header.frames || header.frames > 1'000'000 || header.id[63] || !ValidId(header.id) ||
		    header.checksum != FastHash64(hashStart, file.Size() - sizeof(header.checksum))) {
			error = "invalid OSFA header, ID, audience or checksum";
			return false;
		}
		const auto tableSize = header.count * sizeof(AddonClip);
		const auto frameSize = header.frames * sizeof(Matching::MmdbFrame);
		const auto recordsOffset = sizeof(header) + (header.version == 2 ? sizeof(AddonConditions) : 0);
		const auto archiveOffset = recordsOffset + tableSize + frameSize;
		if (archiveOffset >= file.Size()) {
			error = "truncated add-on";
			return false;
		}
		AnimPack next;
		next.id = header.id;
		next.audience = header.audience;
		next.priority = header.priority;
		std::set<std::string> seen;
		std::uint32_t cursor = 0;
		if (header.version == 2) {
			std::memcpy(&next.when, file.Data() + sizeof(header), sizeof(next.when));
			if (!DecodeConditions(next)) {
				error = "invalid animation pack conditions or equippedWeapon key";
				return false;
			}
		}
		const auto* records = file.Data() + recordsOffset;
		for (std::size_t i = 0; i < header.count; ++i) {
			AddonClip row;
			std::memcpy(&row, records + i * sizeof(row), sizeof(row));
			const auto* spec = row.slot[63] ? nullptr : Lookup(row.slot);
			if (!spec || !seen.insert(row.slot).second || row.name[63] || !row.name[0] ||
			    row.loop != static_cast<unsigned>(spec->loop) || !std::isfinite(row.fps) || row.fps <= 0 ||
			    row.frameCount < 2 || row.frameCount > 65536 || row.frameCount > header.frames - cursor ||
			    ((row.entryStart || row.entryEnd) && (row.entryStart >= row.entryEnd || row.entryEnd > row.frameCount))) {
				error = "unknown, duplicate or incompatible slot at record " + std::to_string(i);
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
		if (!ReadClipArchive({ file.Data() + archiveOffset, file.Size() - archiveOffset }, header.count, next.animations)) {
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
		if (paths.empty()) return report;
		std::sort(paths.begin(), paths.end());
		std::size_t bytes = 0;
		std::vector<AnimPack> packs;
		std::map<std::string, unsigned> counts;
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
		std::sort(packs.begin(), packs.end(), [](const AnimPack& a, const AnimPack& b) {
			if (a.priority != b.priority) return a.priority > b.priority;
			if ((a.audience == Audience::Universal) != (b.audience == Audience::Universal))
				return b.audience == Audience::Universal;
			if (Specificity(a.when) != Specificity(b.when)) return Specificity(a.when) > Specificity(b.when);
			if (a.plugin.empty() != b.plugin.empty()) return !a.plugin.empty();
			if ((a.weaponType == WeaponType::Unknown) != (b.weaponType == WeaponType::Unknown))
				return b.weaponType == WeaponType::Unknown;
			return a.id < b.id;
		});
		// Missing plugin keys cannot match. Never turn one into an "empty" rule.
		std::set<std::uint32_t> weapons;
		std::set<WeaponType> types;
		for (auto& pack : packs) {
			if (!pack.plugin.empty()) {
				pack.weaponID = resolve ? resolve(pack.plugin, pack.localID) : 0;
				if (!pack.weaponID || pack.weaponID >= 0xff000000u) {
					report.warnings.push_back(pack.id + ": unavailable equippedWeapon " + pack.when.equippedWeapon);
					continue;
				}
				weapons.insert(pack.weaponID);
			}
			if (pack.weaponType != WeaponType::Unknown) types.insert(pack.weaponType);
			if (pack.when.equippedWeapon[0]) {
				weapons.insert(0);
				weapons.insert(kOtherWeapon);
			}
			if (Specificity(pack.when)) weapons.insert(kUnknownWeapon);
			report.loaded.push_back(pack.id);
		}
		std::erase_if(packs, [](const auto& pack) {
			return !pack.plugin.empty() && (!pack.weaponID || pack.weaponID >= 0xff000000u);
		});

		VariantBuilder builder{ _variants, report, {} };
		auto build = [&](const PackState& state, bool unconditional) {
			const auto fallback = _defaults[static_cast<unsigned>(state.player)];
			return Selection{
				builder.Resolve(holstered, BankKind::Holstered, state, packs, unconditional, fallback.holstered),
				builder.Resolve(combat, BankKind::Combat, state, packs, unconditional, fallback.combat)
			};
		};
		for (unsigned i = 0; i < _defaults.size(); ++i) {
			_defaults[i] = build({ static_cast<Audience>(i) }, true);
			_bySex |= _defaults[i] != _defaults[0];
		}
		// Preserve exact matches and fill their omitted slots from type rules.
		// Materialize only types requested by an installed pack.
		_byWeaponType = !types.empty();
		auto buildTable = [&](std::uint32_t weapon, WeaponType type) {
			auto& table = _states[{ weapon, type }];
			for (bool suit : { false, true }) {
				for (bool drawn : { false, true }) {
					for (auto low : { std::optional<bool>{}, std::optional{ true }, std::optional{ false } }) {
						PackState state{ Audience::Universal, suit, drawn, low, weapon, type };
						auto& universal = table[Index(state)];
						universal = build(state, false);
						for (auto sex : { Audience::Male, Audience::Female }) {
							state.player = sex;
							auto& selection = table[Index(state)];
							selection = build(state, false);
							_bySex |= selection != universal;
						}
					}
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
		PackState safe = state;
		if (safe.player > Audience::Female) safe.player = Audience::Universal;
		if (_states.empty()) return _defaults[static_cast<unsigned>(safe.player)];
		const auto weapon = NeedsEquipment() ? safe.weapon : kUnknownWeapon;
		auto type = safe.weaponType;
		if (!_byWeaponType || !weapon || weapon == kUnknownWeapon || !_states.contains({ kOtherWeapon, type }))
			type = WeaponType::Unknown;
		auto it = _states.find({ weapon, type });
		if (it == _states.end()) it = _states.find({ kOtherWeapon, type });
		return it->second[Index(safe)];
	}
}
