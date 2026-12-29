// Moves a player without the game, for the workbench in OSF Animation Tools.
//
//   osf-locomotion-preview --pack Locomotion.ozzpack [--addon changed.ozzpack]...
//       [--run-side 5.0] [--run-back 4.4] [--hills 20] [--steps 17] [--gravity 1.0] [--jump 6.1,9.7,14.0] [--saber genesis.slashes] [--weapon rifle.poses]
//
// The player can only draw a weapon with a file of Starfield's poses for it, which OSF Animation Tools writes.
// The two speeds, in m/s, are for running sideways and backward while it is raised. Both start at Starfield's.
//
// The number for the hills is how steep they are in degrees. Heading 0 leads straight over them (Hills in OfflineBody.h).
// The number for the steps makes stairs of the hills. It is the height of a step in centimetres.
//
// --gravity is the planet's in g, as Starfield reports it to the mod. The jump itself follows --jump: the launch in m/s and
// the pull on the way up and down in m/s^2. The two are separate because Starfield's falls do not match the reported gravity.
//
// --saber puts the player among dummies, with the slashes of Star Wars Genesis and Starfield's speeds. It needs the poses of a
// blade as well.
//
// Writes one line of JSON that names the joints and clips. Then it answers commands from standard input:
// 'F' and nine floats set PreviewPlayer::GameFeel, with angles in degrees. It outlasts a reset.
// 'R' puts the player back at the start. 'S', a 32-bit count and as many Input records advance the player and
// return one Frame and the actor-space pose of every joint (JointPose) for each, in the saber arena with an ArenaFrame
// behind them. All numbers are little-endian.

#include "PreviewPlayer.h"

#include <algorithm>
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
		if (assets.saber.Loaded()) {
			text += "],\"dummies\":" + std::to_string(SaberFight::kDummies) +
				",\"blade\":" + std::to_string(SaberFight::kBladeM) + ",\"combo\":" + std::to_string(assets.saber.ComboLength()) +
				",\"modes\":[" + std::to_string(kFreeform) + "," + std::to_string(kAdaptive) + "," +
				std::to_string(kSteered) + "," + std::to_string(kDynamic) + "," + std::to_string(kDuelist) + "," + std::to_string(kInGame) + "],\"strikes\":[";
			for (const auto& strike : assets.saber.Strikes()) {
				text += (text.ends_with('[') ? "{\"hit\":" : ",{\"hit\":") + std::to_string(strike.hitSec) + "}";
			}
		}
		return text + "]}\n";
	}

	[[nodiscard]] float ParseNumber(std::string_view text, float low, float high, const char* rule)
	{
		float value = 0.0f;
		const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
		if (error != std::errc{} || end != text.data() + text.size() || !(value >= low && value <= high)) throw std::runtime_error(rule);
		return value;
	}

	[[nodiscard]] JumpPhysics ParseJump(std::string_view text)
	{
		constexpr auto rule = "a jump is three numbers from 1 to 30: launch, pull going up, pull coming down";
		JumpPhysics jump;
		for (float* value : { &jump.launch, &jump.rise, &jump.fall }) {
			const auto comma = value == &jump.fall ? text.size() : text.find(',');
			if (comma == std::string_view::npos) throw std::runtime_error(rule);
			*value = ParseNumber(text.substr(0, comma), 1.0f, 30.0f, rule);
			text.remove_prefix(std::min(comma + 1, text.size()));
		}
		return jump;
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
				(option == "--run-side" ? assets.armedRun.side : assets.armedRun.back) =
					ParseNumber(argv[i + 1], 1.5f, 8.0f, "a running speed is a number from 1.5 to 8 m/s");
			} else if (option == "--hills") {
				assets.hills.slopeRad = ParseNumber(argv[i + 1], 0.0f, 45.0f, "hills are 0 to 45 degrees steep") * Math::kDegToRad;
			} else if (option == "--steps") {
				assets.hills.stepM = ParseNumber(argv[i + 1], 0.0f, 30.0f, "a step is 0 to 30 cm high") * 0.01f;
			} else if (option == "--gravity") {
				assets.gravityG = ParseNumber(argv[i + 1], 0.05f, 3.0f, "gravity is a number from 0.05 to 3 g");
			} else if (option == "--jump") {
				assets.jump = ParseJump(argv[i + 1]);
			} else if (option == "--saber") {
				assets.saber.Load(argv[i + 1], assets.holstered.Clips());
			} else if (option == "--weapon") {
				if (!assets.weapon.Load(argv[i + 1], JointsByName(assets.holstered.Clips()), error)) throw std::runtime_error(error);
				assets.hasWeapon = true;
			} else {
				throw std::runtime_error("usage: osf-locomotion-preview --pack base.ozzpack [--addon changed.ozzpack]... "
					"[--run-side 5.0] [--run-back 4.4] [--hills 20] [--steps 17] [--gravity 1.0] [--jump 6.1,9.7,14.0] [--saber genesis.slashes] [--weapon rifle.poses]");
			}
		}
		if (assets.holstered.Bindings().empty()) throw std::runtime_error("no pack");
		if (assets.saber.Loaded() && !(assets.hasWeapon && assets.weapon.Grip() == WeaponGrip::kMelee)) throw std::runtime_error("a saber needs the poses of a blade");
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
		PreviewPlayer::GameFeel feel;
		std::vector<char> frames;
		for (int command; (command = std::getchar()) != EOF;) {
			if (command == 'R') {
				player.emplace(assets);
				player->Tune(feel);
				continue;
			}
			if (command == 'F') {
				std::vector<float> values(9);
				if (!Read(values)) throw std::runtime_error("incomplete feel");
				feel = {
					.assist = {
						.pullM = values[0],
						.turnRadS = values[1] * Math::kDegToRad,
						.aimRad = values[2] * Math::kDegToRad,
						.twistRad = values[3] * Math::kDegToRad,
						.triesM = values[4],
						.facesM = values[5],
						.byCamera = values[6] != 0.0f,
					},
					.steers = values[7] != 0.0f,
					.plansSteps = values[8] != 0.0f,
				};
				player->Tune(feel);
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
