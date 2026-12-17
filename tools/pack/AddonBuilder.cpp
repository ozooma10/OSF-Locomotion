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

		// Translate author shortcuts before validation so every path uses the
		// existing slot checks, condition parser, clip sharing and archive writer.
		Json ExpandShortcuts(Json doc)
		{
			Require(doc.contains("id") && doc.at("id").is_string(), "expected a pack id");
			doc["id"] = Math::ToLower(doc.at("id").get<std::string>());
			Json sets = Json::array();
			if (doc.contains("sets")) {
				sets = std::move(doc.at("sets"));
				doc.erase("sets");
				Require(sets.is_array(), "sets must be an array");
				for (auto& entry : sets) {
					if (!entry.contains("when") || !entry.at("when").contains("sex")) continue;
					Require(!entry.contains("sex"), "specify sex only once in a set");
					auto& when = entry.at("when");
					entry["sex"] = std::move(when.at("sex"));
					when.erase("sex");
					if (when.empty()) entry.erase("when");
				}
			}

			// Advanced sets win otherwise equal ties. Shortcut order is stable
			// even when an editor reorders the JSON object.
			const bool advanced = !sets.empty();
			auto add = [&](const std::string& key, Json entry) {
				auto it = doc.find(key);
				if (it == doc.end()) return;
				Require(it->is_object() && !it->empty(), key + " must be a nonempty map of slots to clips");
				entry["overrides"] = std::move(*it);
				sets.push_back(std::move(entry));
				doc.erase(it);
			};
			add("default", Json::object());
			for (const auto* sex : { "male", "female" }) add(sex, { { "sex", sex } });
			for (auto type : kWeaponTypes) {
				if (type != "unknown") add(std::string(type), { { "when", { { "weaponType", type } } } });
			}
			for (const auto* key : { "spacesuit", "lowGravity", "weaponDrawn" })
				add(key, { { "when", { { key, true } } } });
			add("holstered", { { "when", { { "weaponDrawn", false } } } });
			add("unarmed", { { "when", { { "equippedWeapon", "none" } } } });
			for (const auto& [key, value] : doc.items())
				Require(key == "id" || key == "priority", "unknown manifest field " + key);
			Require(!sets.empty(), "expected at least one animation shortcut or advanced set");
			bool needsV5 = false;
			for (const auto& entry : sets) {
				if (entry.contains("when") && entry.at("when").contains("surface")) {
					needsV5 = true;
					break;
				}
			}
			if (needsV5) {
				doc["version"] = 5;
				doc["sets"] = std::move(sets);
			} else if (!advanced && sets.size() == 1) {
				doc["version"] = sets.front().contains("when") ? 2 : 1;
				doc.update(sets.front());
			} else {
				doc["version"] = 3;
				doc["sets"] = std::move(sets);
			}
			return doc;
		}

		Json Manifest(std::string_view text, AddonHeader& header)
		{
			std::vector<std::set<std::string>> keys;
			auto doc = Json::parse(text.begin(), text.end(), [&](int depth, Json::parse_event_t event, Json& value) {
				Require(depth <= 4, "unexpected nested manifest value");
				// Sibling sets can repeat keys. Reject duplicates within each object.
				if (event == Json::parse_event_t::object_start) keys.emplace_back();
				if (event == Json::parse_event_t::object_end) keys.pop_back();
				if (event == Json::parse_event_t::key)
					Require(keys.back().insert(value.get<std::string>()).second, "duplicate manifest key");
				return true;
			});
			Require(doc.is_object(), "expected a manifest object");
			if (!doc.contains("version")) doc = ExpandShortcuts(std::move(doc));
			Require(doc.at("version").is_number_integer() &&
				(doc.at("version") == 1 || doc.at("version") == 2 || doc.at("version") == 3 || doc.at("version") == 5),
				"expected manifest version 1, 2, 3 or 5");
			header.version = doc.at("version").get<std::uint32_t>();
			for (const auto& [key, value] : doc.items()) {
				Require(key == "id" || key == "version" || key == "sex" || key == "priority" ||
					(header.version >= 3 ? key == "sets" : key == "overrides") ||
					(header.version == 2 && key == "when"),
					"unknown manifest field " + key);
			}
			CopyText(header.id, doc.at("id").get<std::string>());
			Require(header.version != 2 || doc.contains("when"), "version 2 requires when");
			return doc;
		}

		void Defaults(const Json& doc, Audience& audience, std::int32_t& priority)
		{
			if (doc.contains("sex")) {
				const auto sex = doc.at("sex").get<std::string>();
				if (sex == "male") audience = Audience::Male;
				else if (sex == "female") audience = Audience::Female;
				else if (sex == "universal") audience = Audience::Universal;
				else Require(false, "sex must be male, female or universal");
			}
			if (doc.contains("priority")) {
				const auto& value = doc.at("priority");
				Require(value.is_number_integer() && value >= INT32_MIN && value <= INT32_MAX, "invalid priority");
				priority = value.get<std::int32_t>();
			}
		}

		const Json& Overrides(const Json& doc, AddonConditions& when, SurfaceKey& surface, std::uint32_t version)
		{
			if (doc.contains("when")) {
				const auto& conditions = doc.at("when");
				Require(conditions.is_object() && !conditions.empty(), "expected a nonempty when object");
				for (const auto& [key, value] : conditions.items()) {
					if (key == "equippedWeapon" || key == "weaponType") {
						Require(!when.equippedWeapon[0], "use either weaponType or equippedWeapon per set");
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
					if (key == "surface") {
						Require(version == 5 && value.is_string() && surface.Assign(value.get<std::string>()),
							"surface needs a Provider.State name (3-63 ASCII bytes) and a v5 or unversioned manifest");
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
		MappedReadOnlyFile file;
		Require(file.Open(manifest, 1, 1024 * 1024), "cannot open manifest or manifest exceeds 1 MiB");
		Matching::MotionDatabase db;
		if (!db.LoadFromFile(database, error)) return false;
		return BuildAddon(std::string_view(reinterpret_cast<const char*>(file.Data()), file.Size()), db,
			[&](const std::vector<std::string>& paths, ClipLibrary& library, std::string& loadError) {
				return LoadClipLibrary(database.parent_path(), paths, library, loadError);
			}, output, error);
	} catch (const std::exception& ex) {
		error = ex.what();
		return false;
	}

	bool BuildAddon(std::string_view manifest, const Matching::MotionDatabase& db, const LoadAddonClips& loadClips,
		const std::filesystem::path& output, std::string& error)
	try {
		Require(Math::ToLower(output.extension().string()) == ".ozzpack" &&
			Math::ToLower(output.filename().string()) != "locomotion.ozzpack",
			"choose a separate <pack-id>.ozzpack output");
		AddonHeader header;
		const auto doc = Manifest(manifest, header);
		Defaults(doc, header.audience, header.priority);
		using SlotClip = std::pair<std::string, std::string>;
		std::vector<SlotClip> clips;
		std::map<SlotClip, std::uint32_t> indices;
		std::vector<AnimSet> sets;
		auto addSet = [&](const Json& entry) {
			auto& set = sets.emplace_back();
			set.rule.audience = header.audience;
			set.rule.priority = header.priority;
			if (header.version >= 3) {
				Require(entry.is_object(), "expected an animation set object");
				for (const auto& [key, value] : entry.items())
					Require(key == "sex" || key == "priority" || key == "when" || key == "overrides",
						"unknown set field " + key);
				Defaults(entry, set.rule.audience, set.rule.priority);
			}
			for (const auto& [slot, value] : Overrides(entry, set.rule.when, set.surface, header.version).items()) {
				const SlotClip key{ slot, value.get<std::string>() };
				const auto [it, added] = indices.emplace(key, static_cast<std::uint32_t>(clips.size()));
				if (added) {
					Require(clips.size() < kMaxAddonClips, "too many distinct slot/clip pairs");
					clips.push_back(key);
				}
				set.indices.push_back(it->second);
			}
			set.rule.count = static_cast<std::uint32_t>(set.indices.size());
		};
		if (header.version < 3) {
			addSet(doc);
		} else {
			const auto& entries = doc.at("sets");
			Require(entries.is_array() && !entries.empty() && entries.size() <= kMaxAddonSets,
				"expected 1 to 128 animation sets");
			for (const auto& entry : entries) {
				try {
					addSet(entry);
				} catch (const std::exception& ex) {
					throw std::runtime_error("set " + std::to_string(sets.size()) + ": " + ex.what());
				}
			}
		}
		std::map<std::string, const Matching::ClipEntry*> byName;
		for (const auto& clip : db.clips)
			Require(byName.emplace(clip.name, &clip).second, "duplicate clip name " + clip.name);
		std::vector<std::string> paths;
		std::vector<AddonClip> records;
		std::vector<Matching::MmdbFrame> frames;
		for (const auto& [slot, name] : clips) {
			Require(byName.contains(name), "missing MMDB clip " + name);
			const auto& clip = *byName.at(name);
			const auto catalog = BaseCatalog(slot.starts_with("combat.") ? BankKind::Combat : BankKind::Holstered);
			Require(std::any_of(catalog.begin(), catalog.end(), [&](const auto& spec) {
				return slot == spec.slot && clip.isLoop == spec.loop;
			}), "unknown slot or wrong loop flag for " + slot);
			const std::filesystem::path path(clip.glbRelPath);
			Require(!path.has_root_path() && Math::ToLower(path.extension().string()) == ".glb" &&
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
		if (!loadClips(paths, library, error)) return false;
		header.count = static_cast<std::uint32_t>(records.size());
		header.frames = static_cast<std::uint32_t>(frames.size());
		std::vector<std::byte> bytes(sizeof(header));
		auto append = [&](const auto& data) {
			const auto part = std::as_bytes(std::span(data));
			bytes.insert(bytes.end(), part.begin(), part.end());
		};
		if (header.version == 2) append(std::span{ &sets.front().rule.when, 1 });
		if (header.version >= 3) {
			const auto count = static_cast<std::uint32_t>(sets.size());
			append(std::span{ &count, 1 });
			for (const auto& set : sets) {
				append(std::span{ &set.rule, 1 });
				if (header.version == 5) append(set.surface.bytes);
				append(set.indices);
			}
		}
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
