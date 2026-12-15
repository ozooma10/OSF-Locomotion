#include "PackBuilder.h"
#include "Animation/AnimPacks.h"
#include "Animation/BinaryFile.h"

#include <nlohmann/json.hpp>

#include <map>
#include <set>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		using Json = nlohmann::json;

		void Require(bool condition, const std::string& message)
		{
			if (!condition) throw std::runtime_error(message);
		}

		template <std::size_t N>
		void CopyText(char (&dst)[N], const std::string& text)
		{
			Require(!text.empty() && text.size() < N && !text.contains('\0'), "empty or overlong add-on field");
			std::memcpy(dst, text.c_str(), text.size() + 1);
		}

		Json Manifest(const std::filesystem::path& path, AddonHeader& header, AddonConditions& when)
		{
			MappedReadOnlyFile file;
			Require(file.Open(path, 1, 128 * 1024), "cannot open manifest or manifest exceeds 128 KiB");
			const auto* start = reinterpret_cast<const char*>(file.Data());
			std::set<std::pair<int, std::string>> keys;
			const auto doc = Json::parse(start, start + file.Size(), [&](int depth, Json::parse_event_t event, Json& value) {
				Require(depth <= 2, "unexpected nested manifest value");
				if (event == Json::parse_event_t::key)
					Require(keys.emplace(depth, value.get<std::string>()).second, "duplicate manifest key");
				return true;
			});
			Require(doc.is_object() && doc.at("version").is_number_integer() && (doc.at("version") == 1 || doc.at("version") == 2),
				"expected manifest version 1 or 2");
			header.version = doc.at("version").get<std::uint32_t>();
			for (const auto& [key, value] : doc.items()) {
				Require(key == "id" || key == "version" || key == "sex" || key == "priority" || key == "overrides" ||
					(header.version == 2 && key == "when"),
					"unknown manifest field " + key);
			}
			CopyText(header.id, doc.at("id").get<std::string>());
			const auto sex = doc.value("sex", std::string("universal"));
			if (sex == "male") header.audience = Audience::Male;
			else if (sex == "female") header.audience = Audience::Female;
			else Require(sex == "universal", "sex must be male, female or universal");
			if (doc.contains("priority")) {
				const auto& priority = doc.at("priority");
				Require(priority.is_number_integer() && priority >= INT32_MIN && priority <= INT32_MAX, "invalid priority");
				header.priority = priority.get<std::int32_t>();
			}
			if (header.version == 2) {
				const auto& conditions = doc.at("when");
				Require(conditions.is_object() && !conditions.empty(), "version 2 requires a nonempty when object");
				for (const auto& [key, value] : conditions.items()) {
					if (key == "equippedWeapon" || key == "weaponType") {
						Require(!when.equippedWeapon[0], "use either weaponType or equippedWeapon per pack");
						const auto selector = value.get<std::string>();
						if (key == "weaponType") {
							Require(std::find(kWeaponTypes.begin() + 1, kWeaponTypes.end(), selector) != kWeaponTypes.end(),
								"weaponType must be pistol, rifle, shotgun, heavy or melee");
							CopyText(when.equippedWeapon, "type:" + selector);
						} else {
							Require(!selector.starts_with("type:"), "use weaponType for a category");
							CopyText(when.equippedWeapon, selector);
						}
						continue;
					}
					Require(value.is_boolean(), "expected boolean condition " + key);
					const auto test = value.get<bool>() ? ConditionTest::Yes : ConditionTest::No;
					if (key == "spacesuit") when.spacesuit = test;
					else if (key == "weaponDrawn") when.weaponDrawn = test;
					else if (key == "lowGravity") when.lowGravity = test;
					else Require(false, "unknown condition " + key);
				}
			}
			const auto& overrides = doc.at("overrides");
			Require(overrides.is_object() && !overrides.empty() && overrides.size() <= std::size(kHolstered) + std::size(kCombat),
				"expected a nonempty overrides object");
			return overrides;
		}
	}

	bool BuildAddon(const std::filesystem::path& manifest, const std::filesystem::path& database,
		const std::filesystem::path& output, std::string& error)
	try {
		Require(Math::ToLower(output.extension().string()) == ".ozzpack" &&
			Math::ToLower(output.filename().string()) != "locomotion.ozzpack",
			"choose a separate <pack-id>.ozzpack output");
		AddonHeader header;
		AddonConditions when;
		const auto overrides = Manifest(manifest, header, when);
		Matching::MotionDatabase db;
		if (!db.LoadFromFile(database, error)) return false;
		std::map<std::string, const Matching::ClipEntry*> byName;
		for (const auto& clip : db.clips)
			Require(byName.emplace(clip.name, &clip).second, "duplicate clip name " + clip.name);
		std::vector<std::string> paths;
		std::vector<AddonClip> records;
		std::vector<Matching::MmdbFrame> frames;
		for (const auto& [slot, value] : overrides.items()) {
			const auto name = value.get<std::string>();
			Require(byName.contains(name), "missing MMDB clip " + name);
			const auto& clip = *byName.at(name);
			const auto catalog = BaseCatalog(slot.starts_with("combat.") ? BankKind::Combat : BankKind::Holstered);
			Require(std::any_of(catalog.begin(), catalog.end(), [&](const auto& spec) {
				return slot == spec.slot && clip.isLoop == spec.loop;
			}), "unknown slot or wrong loop flag for " + slot);
			const std::filesystem::path path(clip.glbRelPath);
			Require(!path.has_root_path() && path.extension() == ".glb" &&
				std::find(path.begin(), path.end(), "..") == path.end(), "expected a relative GLB path");
			paths.push_back(clip.glbRelPath);
			auto& record = records.emplace_back();
			CopyText(record.slot, slot);
			CopyText(record.name, name);
			record.fps = clip.fps;
			record.frameCount = clip.frameCount;
			record.loop = clip.isLoop;
			record.entryStart = clip.entryStartFrame;
			record.entryEnd = clip.entryEndFrame;
			Require(frames.size() + clip.frameCount <= 1'000'000, "too many frames in add-on");
			const auto first = db.frames.begin() + clip.startFrameIndex;
			frames.insert(frames.end(), first, first + clip.frameCount);
		}
		ClipLibrary library;
		if (!LoadClipLibrary(database.parent_path(), paths, library, error)) return false;
		header.count = static_cast<std::uint32_t>(records.size());
		header.frames = static_cast<std::uint32_t>(frames.size());
		std::vector<std::byte> bytes(sizeof(header));
		auto append = [&](const auto& data) {
			const auto part = std::as_bytes(std::span(data));
			bytes.insert(bytes.end(), part.begin(), part.end());
		};
		if (header.version == 2) append(std::span{ &when, 1 });
		append(records);
		append(frames);
		Require(AppendClipArchive(bytes, library), "failed to serialize add-on");
		std::memcpy(bytes.data(), &header, sizeof(header));
		header.checksum = FastHash64(bytes.data() + sizeof(header.checksum), bytes.size() - sizeof(header.checksum));
		std::memcpy(bytes.data(), &header, sizeof(header));

		auto pending = output;
		pending += ".pending";
		std::ofstream out(pending, std::ios::binary | std::ios::trunc);
		out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
		out.close();
		AnimPack check;
		std::error_code ec;
		if (!out) error = "cannot write " + pending.string();
		else if (check.Load(pending, error)) {
			std::filesystem::rename(pending, output, ec);
			if (!ec) return true;
			error = "cannot publish add-on: " + ec.message();
		}
		std::filesystem::remove(pending, ec);
		return false;
	} catch (const std::exception& ex) {
		error = ex.what();
		return false;
	}
}
