#pragma once

// Native Starfield 1.16.244.0 Foot-IK & World Havok raycaster backed directly by Starfield's
// own BGSFootIkImplementation -> CastFootIKRay (AddressLib ID 104441, 0x141b03ff0).
//
// Uses Starfield's exact Havok hknpBSFootIKCollector + optional 8-point
// hknpBSFootIKMultiCollector stair/ledge fallback, ignoring the player's own collision group
// automatically and running safely from Starfield's worker threads inside BGSModelNode::Update.

#include "RE/P/PlayerCharacter.h"
#include "REL/Relocation.h"
#include "Telemetry/RigMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

namespace OSF::Locomotion::Animation
{
	struct TerrainProbeHit
	{
		bool          valid = false;
		float         groundWorldZ = 0.0f;
		RigMath::Vec3 normalWorld{ 0.0f, 0.0f, 1.0f };
	};

	struct WorldRayHit
	{
		bool          valid = false;
		bool          hitSingleRay = false;
		RigMath::Vec3 posWorld{};
		RigMath::Vec3 normalWorld{ 0.0f, 0.0f, 1.0f };
		float         distanceM = 0.0f;
		float         fraction = 0.0f;
	};

	struct WorldSphereSweepHit
	{
		bool          valid = false;
		bool          initialPenetration = false;
		bool          isStaticOrKeyframed = false;
		RigMath::Vec3 posWorld{};
		RigMath::Vec3 normalWorld{ 0.0f, 0.0f, 1.0f };
		RigMath::Vec3 centerAtHit{};
		float         distanceM = 0.0f;
		float         fraction = 0.0f;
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
		// Native Havok sphere-cast symbols verified on Starfield 1.16.244.0 (from PlayerCharacter::TryStartMantle):
		static constexpr REL::ID        kHknpWorldCastShapeId{ 125111 };          // RVA 0x2362840
		static constexpr REL::ID        kHknpSphereShapeCreateId{ 160356 };       // RVA 0x3048b40
		static constexpr REL::ID        kHknpInplaceShapeBufVtblId{ 299516 };     // RVA 0x3bbb0d8
		static constexpr REL::ID        kHknpBSCustomFilterVtblId{ 395152 };      // RVA 0x4b07680
		static constexpr REL::ID        kHknpClosestHitCollectorVtblId{ 299749 }; // RVA 0x3bbcd78
		static constexpr REL::ID        kHknpFilterGlobalId{ 937689 };            // RVA 0x5fdce60
		static constexpr REL::ID        kHknpShapeCastConfigId{ 777942 };         // RVA 0x587a7e0
		static constexpr REL::ID        kHknpCollectorInit16Id{ 777947 };         // RVA 0x587a830
		static constexpr std::ptrdiff_t kActorParentCellOffset = 0xB0;
		static constexpr std::ptrdiff_t kCellFlagsOffset = 0x48;
		static constexpr std::ptrdiff_t kCellInteriorWorldArgOffset = 0x50;
		static constexpr std::ptrdiff_t kBhkWorldHknpWorldOffset = 0x50;          // verified @ 0x141a2ee13 / 0x142355dd5
		static constexpr std::ptrdiff_t kFilterGlobalLayerMaskOffset = 0x2A8;     // verified @ 0x141a2f143
		static constexpr std::uint64_t  kMantleLayerKeepMask = 0xFFFFFFFDBF1FEEFFull;
		static constexpr float          kMaxRayLengthM = 32.0f;
		static constexpr float          kMaxSweepLengthM = 16.0f;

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

		[[nodiscard]] static WorldRayHit CastWorldRay(
			RE::PlayerCharacter* a_player,
			void*                a_physicsWorld,
			const RigMath::Vec3& a_startWorld,
			const RigMath::Vec3& a_endWorld,
			bool                 a_allowMultiRay = false,
			float                a_minNormalZ = -1.0f) noexcept
		{
			WorldRayHit out{};
			if (!a_player || !a_physicsWorld || !a_startWorld.IsFinite() || !a_endWorld.IsFinite()) {
				return out;
			}

			float dx = a_endWorld.x - a_startWorld.x;
			float dy = a_endWorld.y - a_startWorld.y;
			float dz = a_endWorld.z - a_startWorld.z;
			const float segLenSq = dx * dx + dy * dy + dz * dz;
			if (!std::isfinite(segLenSq) || segLenSq < 1e-8f) {
				return out;
			}
			float segLen = std::sqrt(segLenSq);
			RigMath::Vec3 clampedEnd = a_endWorld;
			if (segLen > kMaxRayLengthM) {
				const float scale = kMaxRayLengthM / segLen;
				clampedEnd.x = a_startWorld.x + dx * scale;
				clampedEnd.y = a_startWorld.y + dy * scale;
				clampedEnd.z = a_startWorld.z + dz * scale;
				segLen = kMaxRayLengthM;
			}

			alignas(16) const float rayStart[4]{ a_startWorld.x, a_startWorld.y, a_startWorld.z, 0.0f };
			alignas(16) const float rayEnd[4]{ clampedEnd.x, clampedEnd.y, clampedEnd.z, 0.0f };
			alignas(16) float hitPos[4]{ 0.0f, 0.0f, 0.0f, 0.0f };
			alignas(16) float hitNormal[4]{ 0.0f, 0.0f, 1.0f, 0.0f };
			bool hitSingle = false;

			using CastFootIKRay_t = bool(
				RE::Actor*, void*, const float*, const float*, float*, float*, bool, bool*);
			static const REL::Relocation<CastFootIKRay_t> castFootRay{ kCastFootIKRayId };

			if (!castFootRay(a_player, a_physicsWorld, rayStart, rayEnd, hitPos, hitNormal, a_allowMultiRay, &hitSingle)) {
				return out;
			}
			if (!std::isfinite(hitPos[0]) || !std::isfinite(hitPos[1]) || !std::isfinite(hitPos[2]) ||
			    !std::isfinite(hitNormal[0]) || !std::isfinite(hitNormal[1]) || !std::isfinite(hitNormal[2])) {
				return out;
			}

			const float nLen = std::sqrt(
				hitNormal[0] * hitNormal[0] + hitNormal[1] * hitNormal[1] + hitNormal[2] * hitNormal[2]);
			if (nLen < 0.25f) {
				return out;
			}
			const float invN = 1.0f / nLen;
			const RigMath::Vec3 nrm{ hitNormal[0] * invN, hitNormal[1] * invN, hitNormal[2] * invN };
			if (std::isfinite(a_minNormalZ) && nrm.z < a_minNormalZ) {
				return out;
			}

			const float hx = hitPos[0] - a_startWorld.x;
			const float hy = hitPos[1] - a_startWorld.y;
			const float hz = hitPos[2] - a_startWorld.z;
			const float dist = std::sqrt(hx * hx + hy * hy + hz * hz);

			out.valid = true;
			out.hitSingleRay = hitSingle;
			out.posWorld = { hitPos[0], hitPos[1], hitPos[2] };
			out.normalWorld = nrm;
			out.distanceM = dist;
			out.fraction = std::clamp(dist / segLen, 0.0f, 1.0f);
			return out;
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
			const RigMath::Vec3 start{ a_footWorld.x, a_footWorld.y, a_footWorld.z + a_rayUpM };
			const RigMath::Vec3 end{ a_footWorld.x, a_footWorld.y, a_footWorld.z - a_rayDownM };
			// Reject steep walls (> 63 deg) that cannot support a walkable foot sole.
			const auto hit = CastWorldRay(a_player, a_physicsWorld, start, end, a_allowMultiRay, 0.45f);
			if (!hit.valid) {
				return out;
			}
			out.valid = true;
			out.groundWorldZ = hit.posWorld.z;
			out.normalWorld = hit.normalWorld;
			return out;
		}

		// Native Starfield 1.16.244.0 Havok sphere sweep using the exact hknpWorld::castShape +
		// hknpSphereShape + hknpBSCustomCollisionFilter + hknpClosestHitCollector layout from
		// PlayerCharacter::TryStartMantle (0x141a2ef84..0x141a2f476). Completely stack-allocated,
		// player-ignoring (excludes L_CHARCONTROLLER/L_BIPED), and reports initial penetration.
		[[nodiscard]] static WorldSphereSweepHit SweepWorldSphere(
			void*                a_physicsWorld,
			const RigMath::Vec3& a_startWorld,
			const RigMath::Vec3& a_endWorld,
			float                a_radiusM,
			float                a_minNormalZ = -1.0f,
			bool                 a_staticOrKeyframedOnly = false) noexcept
		{
			WorldSphereSweepHit out{};
			if (!a_physicsWorld || !a_startWorld.IsFinite() || !a_endWorld.IsFinite() || !std::isfinite(a_radiusM)) {
				return out;
			}
			const float radiusM = std::clamp(a_radiusM, 0.05f, 0.75f);

			float dx = a_endWorld.x - a_startWorld.x;
			float dy = a_endWorld.y - a_startWorld.y;
			float dz = a_endWorld.z - a_startWorld.z;
			const float segLenSq = dx * dx + dy * dy + dz * dz;
			if (!std::isfinite(segLenSq)) {
				return out;
			}
			float segLen = std::sqrt(segLenSq);
			if (segLen > kMaxSweepLengthM) {
				const float scale = kMaxSweepLengthM / segLen;
				dx *= scale;
				dy *= scale;
				dz *= scale;
				segLen = kMaxSweepLengthM;
			}

			void* hknpWorld = *reinterpret_cast<void* const*>(
				reinterpret_cast<const std::byte*>(a_physicsWorld) + kBhkWorldHknpWorldOffset);
			if (!hknpWorld) {
				return out;
			}
			auto* queryIface = reinterpret_cast<std::byte*>(hknpWorld) + 0x20;
			auto* const* queryVtbl = *reinterpret_cast<void* const* const*>(queryIface);
			if (!queryVtbl) {
				return out;
			}

			static const REL::Relocation<const std::byte* const*> filterGlobal{ kHknpFilterGlobalId };
			const std::byte* fg = *filterGlobal;
			if (!fg) {
				return out;
			}
			const std::uint64_t layerMask =
				(*reinterpret_cast<const std::uint64_t*>(fg + kFilterGlobalLayerMaskOffset)) & kMantleLayerKeepMask;

			struct alignas(16) HknpInplaceShapeBuffer
			{
				std::uintptr_t vptr;
				void*          shapePtr;
				void*          bufPtr;
				std::uint32_t  bufSize;
				std::uint32_t  pad1C;
				alignas(16) std::uint8_t storage[0xB0];
			};
			static_assert(offsetof(HknpInplaceShapeBuffer, storage) == 0x20);

			struct alignas(8) HknpBSCustomCollisionFilter
			{
				std::uintptr_t vptr;
				std::uint64_t  unk08;
				std::uint64_t  unk10;
				std::uint8_t   unk18;
				std::uint8_t   pad19[7];
				std::uint64_t  layerMask;
				std::uint32_t  filterInfo;
				std::uint32_t  unk2C;
			};
			static_assert(offsetof(HknpBSCustomCollisionFilter, layerMask) == 0x20);
			static_assert(offsetof(HknpBSCustomCollisionFilter, filterInfo) == 0x28);
			static_assert(sizeof(HknpBSCustomCollisionFilter) == 0x30);

			struct alignas(16) HknpShapeCastQuery
			{
				void*         filterData;
				void*         filter;
				std::uint16_t levelOfDetail;
				std::uint16_t pad12;
				std::uint32_t filterInfo;
				std::uint64_t userData;
				std::uint16_t flags;
				std::uint8_t  unk22;
				std::uint8_t  pad23[5];
				void*         shape;
				float         startPos[4];
				float         delta[4];
				float         invDelta[4];
				float         tolerance;
				float         pad64;
				float         pad68;
				std::uint32_t mode;
				std::uint64_t unk70;
				float         maxExtraPen;
				std::uint32_t pad7C;
				float         rot[4];
				float         pad90[4];
			};
			static_assert(offsetof(HknpShapeCastQuery, shape) == 0x28);
			static_assert(offsetof(HknpShapeCastQuery, startPos) == 0x30);
			static_assert(offsetof(HknpShapeCastQuery, delta) == 0x40);
			static_assert(offsetof(HknpShapeCastQuery, invDelta) == 0x50);
			static_assert(offsetof(HknpShapeCastQuery, tolerance) == 0x60);
			static_assert(offsetof(HknpShapeCastQuery, maxExtraPen) == 0x78);
			static_assert(sizeof(HknpShapeCastQuery) == 0xA0);

			struct alignas(16) HknpClosestHitCollector
			{
				std::uintptr_t vptr;
				std::uint8_t   earlyOut;
				std::uint8_t   pad09[3];
				std::int32_t   numHits;
				std::uint8_t   init10[16];
				std::uint8_t   unk20;
				std::uint8_t   pad21[15];
				float          hitPos[4];
				float          hitNormal[4];
				float          fraction;
				std::uint32_t  pad54;
				std::uint32_t  queryBodyId;
				std::uint32_t  queryShapeKey;
				std::uint8_t   queryMat;
				std::uint8_t   pad61[7];
				std::uint16_t  queryShapeKeyMask;
				std::uint16_t  pad6A;
				std::uint32_t  pad6C;
				std::uint64_t  unk70;
				std::uint32_t  hitBodyId;
				std::uint32_t  hitShapeKey;
				std::uint8_t   hitMat;
				std::uint8_t   pad81[7];
				std::uint16_t  hitShapeKeyMask;
				std::uint16_t  pad8A;
				std::uint32_t  pad8C;
				std::uint64_t  unk90;
				std::uint64_t  unk98;
			};
			static_assert(offsetof(HknpClosestHitCollector, numHits) == 0x0C);
			static_assert(offsetof(HknpClosestHitCollector, hitPos) == 0x30);
			static_assert(offsetof(HknpClosestHitCollector, hitNormal) == 0x40);
			static_assert(offsetof(HknpClosestHitCollector, fraction) == 0x50);
			static_assert(offsetof(HknpClosestHitCollector, hitBodyId) == 0x78);
			static_assert(sizeof(HknpClosestHitCollector) == 0xA0);

			static const auto kShapeBufVtbl = REL::Relocation<std::uintptr_t>{ kHknpInplaceShapeBufVtblId }.address();
			static const auto kFilterVtbl = REL::Relocation<std::uintptr_t>{ kHknpBSCustomFilterVtblId }.address();
			static const auto kCollectorVtbl = REL::Relocation<std::uintptr_t>{ kHknpClosestHitCollectorVtblId }.address();
			static const REL::Relocation<const void*> kCastConfig{ kHknpShapeCastConfigId };
			static const REL::Relocation<const std::uint8_t*> kCollectorInit16{ kHknpCollectorInit16Id };

			using CreateSphereInPlace_t = void*(void*, const float*, float);
			using CastShape_t = void(void*, const void*, const void*, void*, void*);
			static const REL::Relocation<CreateSphereInPlace_t> createSphere{ kHknpSphereShapeCreateId };
			static const REL::Relocation<CastShape_t> castShape{ kHknpWorldCastShapeId };

			HknpInplaceShapeBuffer shapeBuf{};
			shapeBuf.vptr = kShapeBufVtbl;
			shapeBuf.shapePtr = nullptr;
			shapeBuf.bufPtr = shapeBuf.storage;
			shapeBuf.bufSize = 0xB0u;

			alignas(16) const float sphereCenter[4]{ 0.0f, 0.0f, 0.0f, 0.0f };
			void* shape = createSphere(&shapeBuf, sphereCenter, radiusM);
			if (!shape) {
				return out;
			}
			struct ShapeGuard
			{
				void* shapePtr;
				~ShapeGuard() noexcept
				{
					if (shapePtr) {
						auto* const* vtbl = *reinterpret_cast<void* const* const*>(shapePtr);
						if (vtbl && vtbl[1]) {
							using Dtor_t = void(*)(void*, std::uint32_t);
							reinterpret_cast<Dtor_t>(vtbl[1])(shapePtr, 0u);
						}
					}
				}
			} shapeGuard{ shape };

			HknpBSCustomCollisionFilter filter{};
			filter.vptr = kFilterVtbl;
			filter.unk08 = 0xFFFFFFFFull;
			filter.unk10 = 1ull;
			filter.unk18 = 4u;
			filter.layerMask = layerMask;
			filter.filterInfo = 0xA0000u;

			using GetFilterData_t = void*(*)(void*);
			void* filterData = reinterpret_cast<GetFilterData_t>(queryVtbl[3])(queryIface);

			constexpr float kFltMax = 3.402820018375656e+38f;
			HknpShapeCastQuery query{};
			query.filterData = filterData;
			query.filter = &filter;
			query.levelOfDetail = 0xFFFFu;
			query.filterInfo = 0xFFFFFFFFu;
			query.flags = 1u;
			query.unk22 = 0xFBu;
			query.shape = shape;
			query.startPos[0] = a_startWorld.x;
			query.startPos[1] = a_startWorld.y;
			query.startPos[2] = a_startWorld.z;
			query.delta[0] = dx;
			query.delta[1] = dy;
			query.delta[2] = dz;
			query.delta[3] = 1.0f;  // Havok hknpRay/hknpShapeCastQuery max cast fraction (verified @ 0x141a2f0d0..0x141a2f111).
			query.invDelta[0] = (std::abs(dx) > 1e-12f) ? (1.0f / dx) : kFltMax;
			query.invDelta[1] = (std::abs(dy) > 1e-12f) ? (1.0f / dy) : kFltMax;
			query.invDelta[2] = (std::abs(dz) > 1e-12f) ? (1.0f / dz) : kFltMax;
			query.invDelta[3] = 1.0f;
			query.tolerance = 0.001f;
			query.mode = 0x100u;
			query.maxExtraPen = kFltMax;

			HknpClosestHitCollector collector{};
			collector.vptr = kCollectorVtbl;
			std::memcpy(collector.init10, kCollectorInit16.get(), 16u);
			collector.fraction = kFltMax;
			collector.queryBodyId = 0x00FFFFFFu;
			collector.queryShapeKey = 0xFFFFFFFFu;
			collector.queryMat = 0x0Fu;
			collector.queryShapeKeyMask = 0xFFFFu;
			collector.hitBodyId = 0x00FFFFFFu;
			collector.hitShapeKey = 0xFFFFFFFFu;
			collector.hitMat = 0x0Fu;
			collector.hitShapeKeyMask = 0xFFFFu;

			castShape(hknpWorld, &query, kCastConfig.get(), &collector, nullptr);
			if (collector.numHits <= 0) {
				return out;
			}

			bool isStaticOrKeyframed = false;
			if (collector.hitBodyId != 0x00FFFFFFu && queryVtbl[0x58 / 8] && queryVtbl[0x70 / 8]) {
				using IsValidBody_t = int(*)(void*, std::uint32_t);
				using GetBody_t = const std::byte*(*)(void*, std::uint32_t);
				if (reinterpret_cast<IsValidBody_t>(queryVtbl[0x58 / 8])(queryIface, collector.hitBodyId) != 0) {
					const auto* body = reinterpret_cast<GetBody_t>(queryVtbl[0x70 / 8])(queryIface, collector.hitBodyId);
					if (body) {
						const auto bodyFlags = *reinterpret_cast<const std::uint32_t*>(body + 0x54);
						isStaticOrKeyframed = ((bodyFlags & 5u) != 0u);
					}
				}
			}
			if (a_staticOrKeyframedOnly && !isStaticOrKeyframed) {
				return out;
			}

			const bool initPen = (!std::isfinite(collector.fraction) || collector.fraction <= 0.0f);
			const float frac = initPen ? 0.0f : std::clamp(collector.fraction, 0.0f, 1.0f);

			RigMath::Vec3 nrm{ 0.0f, 0.0f, 1.0f };
			if (std::isfinite(collector.hitNormal[0]) && std::isfinite(collector.hitNormal[1]) &&
			    std::isfinite(collector.hitNormal[2])) {
				const float nLen = std::sqrt(
					collector.hitNormal[0] * collector.hitNormal[0] +
					collector.hitNormal[1] * collector.hitNormal[1] +
					collector.hitNormal[2] * collector.hitNormal[2]);
				if (nLen > 0.25f) {
					const float invN = 1.0f / nLen;
					nrm = { collector.hitNormal[0] * invN, collector.hitNormal[1] * invN, collector.hitNormal[2] * invN };
				}
			}
			if (!initPen && std::isfinite(a_minNormalZ) && nrm.z < a_minNormalZ) {
				return out;
			}

			const RigMath::Vec3 centerAtHit{
				a_startWorld.x + dx * frac,
				a_startWorld.y + dy * frac,
				a_startWorld.z + dz * frac
			};
			RigMath::Vec3 hitPos{
				centerAtHit.x - nrm.x * radiusM,
				centerAtHit.y - nrm.y * radiusM,
				centerAtHit.z - nrm.z * radiusM
			};
			if (std::isfinite(collector.hitPos[0]) && std::isfinite(collector.hitPos[1]) &&
			    std::isfinite(collector.hitPos[2]) &&
			    (collector.hitPos[0] != 0.0f || collector.hitPos[1] != 0.0f || collector.hitPos[2] != 0.0f)) {
				hitPos = { collector.hitPos[0], collector.hitPos[1], collector.hitPos[2] };
			}

			out.valid = true;
			out.initialPenetration = initPen;
			out.isStaticOrKeyframed = isStaticOrKeyframed;
			out.posWorld = hitPos;
			out.normalWorld = nrm;
			out.centerAtHit = centerAtHit;
			out.distanceM = segLen * frac;
			out.fraction = frac;
			return out;
		}
	};
}
