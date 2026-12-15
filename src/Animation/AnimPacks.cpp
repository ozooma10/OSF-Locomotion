#include "Animation/AnimPacks.h"
#include "Animation/BinaryFile.h"

#include <bit>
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

		// Sorted by priority, then specificity, then ID. First eligible writer
		// wins each slot, so an omitted slot still sees lower-priority providers.
		std::unique_ptr<ResolvedBank> Resolve(const ResolvedBank& base, BankKind kind, Audience player,
			const std::vector<AnimPack>& packs, AnimPacks::Report& report)
		{
			std::unique_ptr<ResolvedBank> result;
			std::vector<ResolvedBank::Override> winners;
			std::set<std::string_view> taken;
			bool specific = false;
			for (const auto& pack : packs) {
				if (pack.audience != Audience::Universal && pack.audience != player) continue;
				for (std::size_t i = 0; i < pack.slots.size(); ++i) {
					const auto& slot = pack.slots[i];
					if (slot.starts_with("combat.") != (kind == BankKind::Combat) || !taken.insert(slot).second) continue;
					winners.push_back(pack.Item(i));
					specific |= pack.audience != Audience::Universal;
				}
			}
			if (winners.empty() || (player != Audience::Universal && !specific)) return result;
			result = std::make_unique<ResolvedBank>();
			std::string error;
			if (!base.ApplyOverrides(winners, *result, error)) {
				report.warnings.push_back(error);
				result.reset();
			}
			return result;
		}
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
		if (std::memcmp(header.magic, "OSFA", 4) || header.version != 1 || header.audience > Audience::Female ||
		    !header.count || header.count > std::size(kHolstered) + std::size(kCombat) ||
		    !header.frames || header.frames > 1'000'000 || header.id[63] || !ValidId(header.id) ||
		    header.checksum != FastHash64(hashStart, file.Size() - sizeof(header.checksum))) {
			error = "invalid OSFA header, ID, audience or checksum";
			return false;
		}
		const auto tableSize = header.count * sizeof(AddonClip);
		const auto frameSize = header.frames * sizeof(Matching::MmdbFrame);
		const auto archiveOffset = sizeof(header) + tableSize + frameSize;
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
		const auto* records = file.Data() + sizeof(header);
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
		const ResolvedBank& holstered, const ResolvedBank& combat)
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
			return a.id < b.id;
		});
		for (const auto& pack : packs) report.loaded.push_back(pack.id);
		for (auto player : { Audience::Universal, Audience::Male, Audience::Female }) {
			const auto i = static_cast<std::size_t>(player);
			_holstered[i] = Resolve(holstered, BankKind::Holstered, player, packs, report);
			_combat[i] = Resolve(combat, BankKind::Combat, player, packs, report);
		}
		return report;
	}

	bool AnimPacks::HasSexOverrides() const noexcept
	{
		return _holstered[1] || _holstered[2] || _combat[1] || _combat[2];
	}

	const ResolvedBank* AnimPacks::Find(BankKind kind, Audience player) const noexcept
	{
		const auto& banks = kind == BankKind::Combat ? _combat : _holstered;
		const auto i = static_cast<std::size_t>(player);
		return i < banks.size() && banks[i] ? banks[i].get() : banks[0].get();
	}
}
