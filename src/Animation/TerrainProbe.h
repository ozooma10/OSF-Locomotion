#pragma once

// Native Starfield 1.16.244.0 Foot-IK terrain raycaster backed directly by Starfield's own
// BGSFootIkImplementation -> CastFootIKRay (AddressLib ID 104441, 0x141b03ff0).
//
// Uses Starfield's exact Havok hknpBSFootIKCollector + 8-point hknpBSFootIKMultiCollector
// stair/ledge fallback, ignoring the player's own collision group automatically and running
// safely from Starfield's worker threads inside BGSModelNode::Update.

#include "RE/P/PlayerCharacter.h"
#include "REL/Relocation.h"
#include "Telemetry/RigMath.h"

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace OSF::Locomotion::Animation
{
	struct TerrainProbeHit
	{
		bool          valid = false;
		float         groundWorldZ = 0.0f;
		RigMath::Vec3 normalWorld{ 0.0f, 0.0f, 1.0f };
	};

	class StarfieldTerrainProbe
	{
	public:
		// All IDs & offsets statically verified on Starfield 1.16.244.0 (versionlib-1-16-244-0.bin):
		//   - CastFootIKRay:           ID 104441 (RVA 0x1b03ff0), called from BGSFootIkImplementation::slot[1] @ 0x141b045e6
		//   - GetCellPhysicsWorld:     ID  44831 (RVA 0x05105c0), called @ 0x141b042be for interior cells ((cell+0x48)&1)
		//   - ExteriorPhysicsWorldPtr: ID 938080 (RVA 0x61df6e8), double-dereferenced @ 0x141b042c8..0x141b042cf
		//   - TESObjectREFR::parentCell = +0xB0, TESObjectCELL interior flag = +0x48 bit 0, world arg = +0x50
		static constexpr REL::ID        kCastFootIKRayId{ 104441 };
		static constexpr REL::ID        kGetCellPhysicsWorldId{ 44831 };
		static constexpr REL::ID        kExteriorPhysicsWorldPtrId{ 938080 };
		static constexpr std::ptrdiff_t kActorParentCellOffset = 0xB0;
		static constexpr std::ptrdiff_t kCellFlagsOffset = 0x48;
		static constexpr std::ptrdiff_t kCellInteriorWorldArgOffset = 0x50;

		[[nodiscard]] static void* ResolvePhysicsWorld(RE::PlayerCharacter* a_player) noexcept
		{
			if (!a_player) {
				return nullptr;
			}
			const auto* cell = *reinterpret_cast<const std::byte* const*>(
				reinterpret_cast<const std::byte*>(a_player) + kActorParentCellOffset);
			if (!cell) {
				return nullptr;
			}
			if ((static_cast<std::uint8_t>(cell[kCellFlagsOffset]) & 0x01u) != 0u) {
				void* arg = *reinterpret_cast<void* const*>(cell + kCellInteriorWorldArgOffset);
				if (!arg) {
					return nullptr;
				}
				using GetCellWorld_t = void*(void*);
				static const REL::Relocation<GetCellWorld_t> getCellWorld{ kGetCellPhysicsWorldId };
				return getCellWorld(arg);
			}

			// Exterior worldspace: global @ 0x1461df6e8 stores void** -> *ptr is bhkWorld* (verified @ 0x141b042c8).
			static const REL::Relocation<void***> extWorldPtr{ kExteriorPhysicsWorldPtrId };
			auto* const* slot = extWorldPtr.get();
			if (!slot || !*slot) {
				return nullptr;
			}
			return **slot;
		}

		[[nodiscard]] static TerrainProbeHit CastFootRay(
			RE::PlayerCharacter* a_player,
			void*                a_physicsWorld,
			const RigMath::Vec3& a_footWorld,
			float                a_rayUpM = 0.50f,
			float                a_rayDownM = 0.65f,
			bool                 a_allowMultiRay = true) noexcept
		{
			TerrainProbeHit out{};
			if (!a_player || !a_physicsWorld || !a_footWorld.IsFinite()) {
				return out;
			}

			alignas(16) const float rayStart[4]{ a_footWorld.x, a_footWorld.y, a_footWorld.z + a_rayUpM, 0.0f };
			alignas(16) const float rayEnd[4]{ a_footWorld.x, a_footWorld.y, a_footWorld.z - a_rayDownM, 0.0f };
			alignas(16) float hitPos[4]{ 0.0f, 0.0f, 0.0f, 0.0f };
			alignas(16) float hitNormal[4]{ 0.0f, 0.0f, 1.0f, 0.0f };
			bool hitSingle = false;

			using CastFootIKRay_t = bool(
				RE::Actor*, void*, const float*, const float*, float*, float*, bool, bool*);
			static const REL::Relocation<CastFootIKRay_t> castFootRay{ kCastFootIKRayId };

			if (!castFootRay(a_player, a_physicsWorld, rayStart, rayEnd, hitPos, hitNormal, a_allowMultiRay, &hitSingle)) {
				return out;
			}
			if (!std::isfinite(hitPos[2]) || !std::isfinite(hitNormal[0]) ||
			    !std::isfinite(hitNormal[1]) || !std::isfinite(hitNormal[2])) {
				return out;
			}

			const float nLen = std::sqrt(
				hitNormal[0] * hitNormal[0] + hitNormal[1] * hitNormal[1] + hitNormal[2] * hitNormal[2]);
			if (nLen < 0.25f) {
				return out;
			}
			const float invN = 1.0f / nLen;
			const RigMath::Vec3 nrm{ hitNormal[0] * invN, hitNormal[1] * invN, hitNormal[2] * invN };
			// Reject steep walls (> 63 deg) that cannot support a walkable foot sole.
			if (nrm.z < 0.45f) {
				return out;
			}

			out.valid = true;
			out.groundWorldZ = hitPos[2];
			out.normalWorld = nrm;
			return out;
		}
	};
}
