#include "API/MeleePose.h"

extern "C" __declspec(dllexport) std::uint32_t OSF_ReadMeleePoseV1(OSFMeleePoseV1* out, std::uint32_t size) noexcept
{
	using namespace OSF::Locomotion::API;
	return out && size == sizeof(*out) && g_meleePoses.Read(*out, MeleePoses::Clock::now());
}
