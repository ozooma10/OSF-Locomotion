// Moves a player without the game, for the workbench in OSF Animation Tools.
//
//   osf-locomotion-preview --pack Locomotion.ozzpack [--addon changed.ozzpack]...
//       [--run-side 5.0] [--run-back 4.4] [--weapon rifle.poses]
//
// The player can only draw a weapon with a file of Starfield's poses for it, which OSF Animation Tools writes.
// The two speeds, in m/s, are for running sideways and backward while it is raised. Both start at Starfield's.
//
// Writes one line of JSON that names the joints and clips. Then it answers commands from standard input:
// 'R' puts the player back at the start. 'S', a 32-bit count and as many Input records advance the player and
// return one Frame and the actor-space pose of every joint (JointPose) for each. All numbers are little-endian.

#include "PreviewPlayer.h"

#include <charconv>
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <fcntl.h>
#include <io.h>

namespace
{
	using namespace OSF::Locomotion;
	using namespace OSF::Locomotion::Animation;
	using namespace OSF::Locomotion::Offline;

	template <class T>
	[[nodiscard]] bool Read(std::vector<T>& into)
	{
		return std::fread(into.data(), sizeof(T), into.size(), stdin) == into.size();
	}

	void Write(const void* data, std::size_t size)
	{
		if (std::fwrite(data, 1, size, stdout) != size) throw std::runtime_error("the workbench closed the pipe");
	}

	// Joint and clip names are plain identifiers, so they need no escaping.
	[[nodiscard]] std::string Describe(const PlayerAssets& assets)
	{
		std::string text = "{\"joints\":[";
		const auto& skeleton = *assets.holstered.Clips().skeleton;
		const auto addJoint = [&](std::string_view name, int parent) {
			text += (text.ends_with('[') ? "{\"name\":\"" : ",{\"name\":\"") + std::string(name) + "\",\"parent\":" + std::to_string(parent) + "}";
		};
		for (int i = 0; i < skeleton.num_joints(); ++i) addJoint(skeleton.joint_names()[i], skeleton.joint_parents()[i]);
		if (assets.hasWeapon) addJoint("Weapon", JointsByName(assets.holstered.Clips()).at("c_chest"));
		text += "],\"clips\":[";
		const auto addClips = [&](const ResolvedBank& bank) {
			for (std::size_t i = 0; i < bank.Bindings().size(); ++i) {
				const auto& clip = bank.Database().clips[i];
				text += (text.ends_with('[') ? "{\"slot\":\"" : ",{\"slot\":\"") + std::string(bank.Bindings()[i].slot) + "\",\"name\":\"" + clip.name +
					"\",\"frames\":" + std::to_string(clip.frameCount) + ",\"fps\":" + std::to_string(clip.fps) + "}";
			}
		};
		addClips(assets.holstered);
		if (assets.hasWeapon) addClips(assets.combat);
		text += "],\"reasons\":[";
		for (auto reason = SwitchReason::kNone; reason <= SwitchReason::kEntry; reason = static_cast<SwitchReason>(static_cast<int>(reason) + 1))
			text += (reason == SwitchReason::kNone ? "\"" : ",\"") + std::string(ToString(reason)) + "\"";
		return text + "]}\n";
	}

	[[nodiscard]] float ParseSpeed(std::string_view text)
	{
		float speed = 0.0f;
		const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), speed);
		if (error != std::errc{} || end != text.data() + text.size() || !(speed >= 1.5f && speed <= 8.0f)) {
			throw std::runtime_error("a running speed is a number from 1.5 to 8 m/s");
		}
		return speed;
	}

	[[nodiscard]] PlayerAssets Load(int argc, char** argv)
	{
		PlayerAssets assets;
		std::string error;
		for (int i = 1; i < argc; i += 2) {
			std::string_view option = argv[i];
			if (i + 1 == argc || (option == "--pack") != (i == 1) || assets.hasWeapon) option = {};
			if (option == "--pack") {
				if (!assets.pack.Load(argv[i + 1], error)) throw std::runtime_error(error);
				assets.holstered.BindBase(BankKind::Holstered, std::move(assets.pack.holsteredDb), std::move(assets.pack.holsteredClips));
				assets.combat.BindBase(BankKind::Combat, std::move(assets.pack.combatDb), std::move(assets.pack.combatClips));
			} else if (option == "--addon") {
				for (auto* bank : { &assets.holstered, &assets.combat }) {
					if (!ApplyAddon(argv[i + 1], *bank, assets.female, error)) throw std::runtime_error(error);
				}
			} else if (option == "--run-side" || option == "--run-back") {
				(option == "--run-side" ? assets.armedRun.side : assets.armedRun.back) = ParseSpeed(argv[i + 1]);
			} else if (option == "--weapon") {
				if (!assets.weapon.Load(argv[i + 1], JointsByName(assets.holstered.Clips()), error)) throw std::runtime_error(error);
				assets.hasWeapon = true;
			} else {
				throw std::runtime_error("usage: osf-locomotion-preview --pack base.ozzpack [--addon changed.ozzpack]... "
					"[--run-side 5.0] [--run-back 4.4] [--weapon rifle.poses]");
			}
		}
		if (assets.holstered.Bindings().empty()) throw std::runtime_error("no pack");
		return assets;
	}

	void Run(int argc, char** argv)
	{
		const auto assets = Load(argc, argv);
		(void)_setmode(_fileno(stdin), _O_BINARY);
		(void)_setmode(_fileno(stdout), _O_BINARY);
		const auto description = Describe(assets);
		Write(description.data(), description.size());
		std::fflush(stdout);

		std::optional<PreviewPlayer> player;
		player.emplace(assets);
		std::vector<char> frames;
		for (int command; (command = std::getchar()) != EOF;) {
			if (command == 'R') {
				player.emplace(assets);
				continue;
			}
			std::vector<std::uint32_t> count(1);
			if (command != 'S' || !Read(count) || count[0] > 60u * 60u * 60u) throw std::runtime_error("unknown command");
			std::vector<Input> inputs(count[0]);
			if (!Read(inputs)) throw std::runtime_error("incomplete input");
			frames.clear();
			for (const auto& input : inputs) player->Step(input, frames);
			Write(frames.data(), frames.size());
			std::fflush(stdout);
		}
	}
}

int main(int argc, char** argv)
{
	try {
		Run(argc, argv);
		return 0;
	} catch (const std::exception& e) {
		std::fprintf(stderr, "%s\n", e.what());
		return 1;
	}
}
