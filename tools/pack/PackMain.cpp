#include "PackBuilder.h"

#include <iostream>

int main(int argc, char** argv)
{
	if (argc != 3) {
		std::cerr << "Usage: osf-locomotion-pack <assets> <output.ozzpack>\n";
		return 2;
	}
	std::string error;
	if (!OSF::Locomotion::Animation::BuildLocomotionPack(argv[1], argv[2], error)) {
		std::cerr << "Pack build failed: " << error << '\n';
		return 1;
	}
	std::cout << "Verified " << argv[2] << " (" << std::filesystem::file_size(argv[2]) << " bytes)\n";
}
