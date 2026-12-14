#include "PackBuilder.h"
#include "Animation/BinaryFile.h"

#include <span>
#include <spanstream>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		using H = PackHeader;
		struct ClipSpec
		{
			const char* name;
			const char* path;
			bool loop;
		};
#include "PackClips.inc"

		struct Builder
		{
			H header;
			std::vector<std::byte> bytes{ sizeof(H) };

			bool AppendFile(const std::filesystem::path& path, H::Section section, std::string& error)
			{
				MappedReadOnlyFile file;
				if (!file.Open(path, 1, kMaxPackBytes - bytes.size())) {
					error = "cannot read required asset " + path.string();
					return false;
				}
				header.sizes[section] = static_cast<std::uint32_t>(file.Size());
				bytes.insert(bytes.end(), file.Data(), file.Data() + file.Size());
				return true;
			}

			bool AppendBank(const std::filesystem::path& path, H::Section dbSection, H::Section clipsSection, std::string& error)
			{
				const auto start = bytes.size();
				if (!AppendFile(path, dbSection, error)) return false;
				std::vector<std::string> paths;
				{
					std::ispanstream stream{ std::string_view(reinterpret_cast<const char*>(bytes.data() + start), bytes.size() - start) };
					Matching::MotionDatabase db;
					if (!db.LoadFromStream(stream, error) || !ValidateReleaseBank(db, dbSection, error)) return false;
					for (const auto& clip : db.clips) paths.push_back(clip.glbRelPath);
				}

				// Compile the exact ordered database inputs on every release. Never
				// consume a local cache whose fingerprint depends on file metadata.
				ClipLibrary clips;
				if (!LoadClipLibrary(path.parent_path(), paths, clips, error)) return false;
				const auto offset = bytes.size();
				if (!AppendClipArchive(bytes, clips) || bytes.size() > kMaxPackBytes) {
					error = "failed to serialize " + path.string();
					return false;
				}
				header.sizes[clipsSection] = static_cast<std::uint32_t>(bytes.size() - offset);
				return true;
			}
		};
	}

	bool ValidateReleaseBank(const Matching::MotionDatabase& db, PackHeader::Section section, std::string& error)
	{
		const bool holstered = section == H::HolsteredDb;
		const std::string bank = holstered ? "holstered" : "combat";
		const std::span<const ClipSpec> expected = holstered
			? std::span<const ClipSpec>{ kHolstered } : std::span<const ClipSpec>{ kCombat };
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

	bool BuildLocomotionPack(const std::filesystem::path& assets, const std::filesystem::path& output, std::string& error)
	{
		Builder builder;
		auto& bytes = builder.bytes;
		bytes.reserve(36u * 1024u * 1024u);
		const auto holstered = assets / "gasp_holstered";
		if (!builder.AppendBank(holstered / "holstered.mmdb", H::HolsteredDb, H::HolsteredClips, error) ||
		    !builder.AppendBank(assets / "gasp_combat" / "combat.mmdb", H::CombatDb, H::CombatClips, error) ||
		    !builder.AppendFile(holstered / "holstered_leans.mmlp", H::Leans, error) ||
		    !builder.AppendFile(holstered / "holstered_aimoffset.mmao", H::AimOffset, error)) return false;

		std::memcpy(bytes.data(), &builder.header, sizeof(H));
		const auto hashed = std::span(bytes).subspan(sizeof(builder.header.checksum));
		builder.header.checksum = FastHash64(hashed.data(), hashed.size());
		std::memcpy(bytes.data(), &builder.header, sizeof(H));

		auto pending = output;
		pending += ".pending";
		std::ofstream out(pending, std::ios::binary | std::ios::trunc);
		out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
		out.close();
		std::error_code ec;
		LocomotionPack check;
		if (!out) {
			error = "failed writing " + pending.string();
		} else if (check.Load(pending, error)) {
			std::filesystem::rename(pending, output, ec);
			if (!ec) return true;
			error = "cannot publish validated pack: " + ec.message();
		}
		std::filesystem::remove(pending, ec);
		return false;
	}
}
