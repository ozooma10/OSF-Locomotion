#pragma once

#include "RE/B/BSFixedString.h"
#include "REL/TEntryHook.h"
#include "SFSE/Version.h"

namespace RE
{
	class Actor;
	class IAnimationGraphManagerHolder;
}

namespace OSF::Locomotion::Entry
{
	// Steam 1.16.244.0 entries missing from RE::Entry. Each span covers whole,
	// position-independent instructions verified by tools/workbench/verify_hooks.py.
	inline constexpr REL::EntryPoint<bool(RE::IAnimationGraphManagerHolder*, const RE::BSFixedString&, bool), 5> kNotifyAnimationGraph{
		REL::ID{ 73218 }, SFSE::RUNTIME_SF_1_16_244, { 0x48, 0x89, 0x5C, 0x24, 0x10 }
	};
	inline constexpr REL::EntryPoint<bool(RE::Actor*), 6> kIsUsingScreenSpaceMovement{
		REL::ID{ 100943 }, SFSE::RUNTIME_SF_1_16_244, { 0x40, 0x53, 0x48, 0x83, 0xEC, 0x20 }
	};
	inline constexpr REL::EntryPoint<void(void*, void*), 7> kThirdPersonUpdate{
		REL::ID{ 113492 }, SFSE::RUNTIME_SF_1_16_244, { 0x48, 0x8B, 0xC4, 0x48, 0x89, 0x58, 0x10 }
	};
}
