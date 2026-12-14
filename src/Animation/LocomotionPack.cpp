#include "Animation/LocomotionPack.h"
#include "Animation/BinaryFile.h"

#include <spanstream>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		using Bytes = std::span<const std::byte>;

		template <class T>
		bool ReadTable(Bytes bytes, T& table, std::string& error)
		{
			std::ispanstream stream{ std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size()) };
			if (!table.LoadFromStream(stream, error)) return false;
			if (stream.peek() != std::char_traits<char>::eof()) {
				error = "unexpected trailing bytes in packed table";
				return false;
			}
			return true;
		}
	}

	bool LocomotionPack::Load(const std::filesystem::path& path, std::string& error)
	{
		MappedReadOnlyFile file;
		if (!file.Open(path, sizeof(PackHeader), kMaxPackBytes)) {
			error = "missing, unreadable or incorrectly sized locomotion pack";
			return false;
		}
		using H = PackHeader;
		H header;
		std::memcpy(&header, file.Data(), sizeof(header));
		if (std::memcmp(header.magic, H{}.magic, 4) != 0 || header.version != H{}.version) {
			error = "invalid locomotion pack magic or version";
			return false;
		}
		const Bytes bytes{ file.Data(), file.Size() };
		auto remaining = bytes.subspan(sizeof(header));
		std::array<Bytes, H::Count> parts;
		for (std::size_t i = 0; i < parts.size(); ++i) {
			const auto size = header.sizes[i];
			if (!size || size > remaining.size()) {
				error = "empty or truncated pack section " + std::to_string(i);
				return false;
			}
			parts[i] = remaining.first(size);
			remaining = remaining.subspan(size);
		}
		const auto hashed = bytes.subspan(sizeof(header.checksum));
		if (!remaining.empty() || FastHash64(hashed.data(), hashed.size()) != header.checksum) {
			error = "locomotion pack length or checksum mismatch";
			return false;
		}

		LocomotionPack next;
		if (!ReadTable(parts[H::HolsteredDb], next.holsteredDb, error) ||
		    !ReadTable(parts[H::CombatDb], next.combatDb, error) ||
		    !ReadTable(parts[H::Leans], next.leans, error) ||
		    !ReadTable(parts[H::AimOffset], next.aimOffset, error)) return false;
		if (!ReadClipArchive(parts[H::HolsteredClips], next.holsteredDb.clips.size(), next.holsteredClips) ||
		    !ReadClipArchive(parts[H::CombatClips], next.combatDb.clips.size(), next.combatClips)) {
			error = "invalid Ozz archive or clip count mismatch";
			return false;
		}
		const auto& h = *next.holsteredClips.skeleton;
		const auto& c = *next.combatClips.skeleton;
		if (h.num_joints() != c.num_joints()) {
			error = "packed banks have different joint counts";
			return false;
		}
		std::vector<std::string> names;
		for (int i = 0; i < h.num_joints(); ++i) {
			if (std::strcmp(h.joint_names()[i], c.joint_names()[i]) != 0 ||
			    h.joint_parents()[i] != c.joint_parents()[i]) {
				error = "packed banks have incompatible skeletons";
				return false;
			}
			names.emplace_back(h.joint_names()[i]);
		}
		if (next.leans.BindSkeleton(names) != next.leans.BoneCount() || !next.leans.IsReady() ||
		    next.aimOffset.BindSkeleton(names) != next.aimOffset.BoneCount() || !next.aimOffset.IsReady()) {
			error = "packed additive tables do not match the skeleton";
			return false;
		}
		next.checksum = header.checksum;
		*this = std::move(next);
		return true;
	}
}
