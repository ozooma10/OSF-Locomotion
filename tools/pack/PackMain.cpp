#include "PackBuilder.h"
#include "Animation/AnimPacks.h"
#include "Animation/BaseCatalog.h"

#include <iostream>
#include <span>

#include <Windows.h>

namespace
{
	// Dropping a folder on the program opens a console that closes on exit.
	// Keep it open so the author can read the result.
	struct HoldConsole
	{
		~HoldConsole()
		{
			DWORD process = 0;
			if (::GetConsoleProcessList(&process, 1) != 1) return;
			std::cout << "\nPress Enter to close.";
			std::cin.get();
		}
	};

	std::filesystem::path ProgramFolder()
	{
		std::wstring path(32768, L'\0');
		path.resize(::GetModuleFileNameW(nullptr, path.data(), static_cast<DWORD>(path.size())));
		return std::filesystem::path(path).parent_path();
	}

	// The plugin trusts the clip order of the standard pack, so compare it with the slot list here.
	bool CheckStandardPack(const char* path, std::string& error)
	{
		using namespace OSF::Locomotion::Animation;
		LocomotionPack pack;
		return pack.Load(path, error) && ValidateBaseBank(pack.holsteredDb, BankKind::Holstered, error) &&
			ValidateBaseBank(pack.combatDb, BankKind::Combat, error);
	}

	bool CheckPacks(std::span<char*> paths)
	{
		for (std::size_t i = 0; i < paths.size(); ++i) {
			std::string error;
			if (i ? !OSF::Locomotion::Animation::AnimPack{}.Load(paths[i], error) : !CheckStandardPack(paths[i], error)) {
				std::cerr << "Cannot use " << paths[i] << ": " << error << '\n';
				return false;
			}
			std::cout << "Verified " << paths[i] << '\n';
		}
		return true;
	}
}

int main(int argc, char** argv)
{
	using namespace OSF::Locomotion::Animation;
	const HoldConsole hold;
	if (argc == 2 && std::string_view(argv[1]) == "--slots") {
		for (auto bank : { BankKind::Holstered, BankKind::Combat })
			for (const auto& spec : BaseCatalog(bank))
				std::cout << spec.slot << '\t' << spec.name << '\t' << (spec.loop ? "loop" : "once") << '\n';
		return 0;
	}
	if (argc >= 3 && std::string_view(argv[1]) == "--check") return CheckPacks({ argv + 2, argv + argc }) ? 0 : 1;
	const bool folder = argc == 2 && !std::string_view(argv[1]).starts_with("-");
	const bool addon = argc == 5 && std::string_view(argv[1]) == "--addon";
	if (!folder && !addon && argc != 3) {
		std::cerr << "Usage: osf-locomotion-pack <folder of slot-named GLBs>\n"
			"       osf-locomotion-pack <assets> <output.ozzpack>\n"
			"       osf-locomotion-pack --addon <manifest.json> <source.mmdb> <output.ozzpack>\n"
			"       osf-locomotion-pack --check <Locomotion.ozzpack> [add-on.ozzpack ...]\n"
			"       osf-locomotion-pack --slots\n";
		return 2;
	}
	std::string error;
	std::filesystem::path output = argv[argc - 1];
	const bool ok = folder ? BuildFolder(argv[1], ProgramFolder() / "skeleton.glb", output, std::cout, error) :
		addon ? BuildAddon(argv[2], argv[3], output, error) : BuildLocomotionPack(argv[1], output, error);
	if (!ok) {
		std::cerr << "Pack build failed: " << error << '\n';
		return 1;
	}
	std::cout << "Verified " << output.string() << " (" << std::filesystem::file_size(output) << " bytes)\n";
}
