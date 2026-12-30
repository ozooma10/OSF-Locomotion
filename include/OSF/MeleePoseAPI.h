#pragma once

#include <cstdint>

// Optional Windows x64 export of OSF Locomotion.dll. Read after the player
// compose. This is a copy, with no engine or pack pointers. A zero return
// means no recent third-person attack. Compare sequence only for equality.
struct OSFMeleePoseV1
{
	std::uint32_t weapon;    // Runtime form ID in this world.
	std::uint32_t sequence;  // Nonzero, one per attack including linked cuts.
	std::uint32_t lead;      // OSFM clip selector.
	float frame;             // Authored attack clock, including speed changes.
	std::uint32_t hitFrame;  // Native event, not the start of contact.
	std::uint32_t freeFrame; // Exclusive end of the driven pose.
};
static_assert(sizeof(OSFMeleePoseV1) == 24);

using OSFReadMeleePoseV1 = std::uint32_t (*)(OSFMeleePoseV1* out, std::uint32_t size) noexcept;
inline constexpr auto kOSFReadMeleePoseV1 = "OSF_ReadMeleePoseV1";
