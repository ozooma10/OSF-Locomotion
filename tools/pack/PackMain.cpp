#include "PackBuilder.h"
#include "Animation/BaseCatalog.h"

#include <iostream>

int main(int argc, char** argv)
{
	using namespace OSF::Locomotion::Animation;
	if (argc == 2 && std::string_view(argv[1]) == "--slots") {
		for (auto bank : { BankKind::Holstered, BankKind::Combat })
			for (const auto& spec : BaseCatalog(bank))
				std::cout << spec.slot << '\t' << spec.name << '\t' << (spec.loop ? "loop" : "once") << '\n';
		return 0;
	}
	const bool addon = argc == 5 && std::string_view(argv[1]) == "--addon";
	if (!addon && argc != 3) {
		std::cerr << "Usage: osf-locomotion-pack <assets> <output.ozzpack>\n"
			"       osf-locomotion-pack --addon <manifest.json> <source.mmdb> <output.ozzpack>\n"
			"       osf-locomotion-pack --slots\n";
		return 2;
	}
	std::string error;
	const auto output = argv[argc - 1];
	if (!(addon ? BuildAddon(argv[2], argv[3], output, error) : BuildLocomotionPack(argv[1], output, error))) {
		std::cerr << "Pack build failed: " << error << '\n';
		return 1;
	}
	std::cout << "Verified " << output << " (" << std::filesystem::file_size(output) << " bytes)\n";
}
