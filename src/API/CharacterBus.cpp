#include "API/CharacterBus.h"

#include "Animation/TerrainProbe.h"
#include "Audio/FootstepAudioBridge.h"
#include "Movement/DirectionalController.h"
#include "RE/B/BGSModelNode.h"
#include "RE/N/NiAVObject.h"
#include "RE/P/PlayerCharacter.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cstring>

namespace OSF::Locomotion::API
{
	namespace
	{
		constexpr std::uint32_t kMaxWorldRaysPerCall = 32u;

		std::atomic_bool           g_rawLayoutSupported{ false };
		std::atomic<std::uint32_t> g_callbackErrorLogs{ 0u };
		std::atomic<std::uint32_t> g_graphEventErrorLogs{ 0u };

		bool EqualsIgnoreCaseAscii(const char* a_lhs, const char* a_rhs) noexcept
		{
			if (!a_lhs || !a_rhs) {
				return false;
			}
			while (*a_lhs && *a_rhs) {
				const auto cl = static_cast<unsigned char>(*a_lhs);
				const auto cr = static_cast<unsigned char>(*a_rhs);
				const unsigned char ll = (cl >= 'A' && cl <= 'Z') ? static_cast<unsigned char>(cl + ('a' - 'A')) : cl;
				const unsigned char lr = (cr >= 'A' && cr <= 'Z') ? static_cast<unsigned char>(cr + ('a' - 'A')) : cr;
				if (ll != lr) {
					return false;
				}
				++a_lhs;
				++a_rhs;
			}
			return *a_lhs == '\0' && *a_rhs == '\0';
		}

		uint8_t __cdecl ApiGetPlayerBlackboard(OSFLocomotionBlackboardV1* a_out)
		{
			return CharacterBus::GetSingleton().Core().CopyBlackboard(a_out) ? 1u : 0u;
		}

		OSFLocomotionLeaseHandle __cdecl ApiAcquireLease(
			const char* a_ownerTag,
			uint32_t    a_flags,
			uint32_t    a_ttlMs,
			uint32_t    a_options)
		{
			const auto handle = CharacterBus::GetSingleton().Core().AcquireLease(
				a_ownerTag, a_flags, a_ttlMs, a_options, CharacterBus::NowSteadyNs());
			if (handle != OSF_LOCOMOTION_INVALID_HANDLE) {
				REX::DEBUG("[Bus] Lease #{} acquired by '{}' (flags={:#x}, ttl={}ms, opts={:#x})",
					handle, (a_ownerTag && a_ownerTag[0]) ? a_ownerTag : "anonymous", a_flags, a_ttlMs, a_options);
			}
			return handle;
		}

		uint8_t __cdecl ApiRefreshLease(
			OSFLocomotionLeaseHandle a_handle,
			uint32_t                 a_flags,
			uint32_t                 a_ttlMs)
		{
			return CharacterBus::GetSingleton().Core().RefreshLease(
				a_handle, a_flags, a_ttlMs, CharacterBus::NowSteadyNs()) ? 1u : 0u;
		}

		void __cdecl ApiReleaseLease(OSFLocomotionLeaseHandle a_handle)
		{
			if (CharacterBus::GetSingleton().Core().ReleaseLease(a_handle)) {
				REX::DEBUG("[Bus] Lease #{} released", a_handle);
			}
		}

		uint32_t __cdecl ApiGetActiveLeaseMask()
		{
			return CharacterBus::GetSingleton().ActiveLeaseMask();
		}

		void __cdecl ApiNotifyTeleportCarry(
			float    a_velX,
			float    a_velY,
			uint8_t  a_hasVelocity,
			uint32_t a_durationMs)
		{
			CharacterBus::GetSingleton().Core().NotifyTeleportCarry(
				a_velX, a_velY, a_hasVelocity != 0u, a_durationMs, CharacterBus::NowSteadyNs());
		}

		OSFMovementDriveHandle __cdecl ApiSubmitMovementDrive(
			const char*               a_ownerTag,
			const OSFMovementDriveV1* a_drive)
		{
			const auto handle = CharacterBus::GetSingleton().Core().SubmitMovementDrive(
				a_ownerTag, a_drive, CharacterBus::NowSteadyNs());
			if (handle != OSF_LOCOMOTION_INVALID_HANDLE && a_drive) {
				REX::DEBUG("[Bus] MovementDrive #{} submitted by '{}' (flags={:#x}, prio={}, ttl={}ms)",
					handle, (a_ownerTag && a_ownerTag[0]) ? a_ownerTag : "anonymous",
					a_drive->flags, a_drive->priority, a_drive->ttlMs);
			}
			return handle;
		}

		uint8_t __cdecl ApiUpdateMovementDrive(
			OSFMovementDriveHandle    a_handle,
			const OSFMovementDriveV1* a_drive)
		{
			return CharacterBus::GetSingleton().Core().UpdateMovementDrive(
				a_handle, a_drive, CharacterBus::NowSteadyNs()) ? 1u : 0u;
		}

		void __cdecl ApiReleaseMovementDrive(OSFMovementDriveHandle a_handle)
		{
			if (CharacterBus::GetSingleton().Core().ReleaseMovementDrive(a_handle, CharacterBus::NowSteadyNs())) {
				REX::DEBUG("[Bus] MovementDrive #{} released", a_handle);
			}
		}

		OSFPoseLayerHandle __cdecl ApiRegisterPoseLayer(
			const char*            a_ownerTag,
			uint32_t               a_stage,
			int32_t                a_priority,
			OSFPoseLayerCallbackV1 a_callback,
			void*                  a_userData)
		{
			const auto handle = CharacterBus::GetSingleton().Core().RegisterPoseLayer(
				a_ownerTag, a_stage, a_priority, a_callback, a_userData);
			if (handle != OSF_LOCOMOTION_INVALID_HANDLE) {
				REX::INFO("[Bus] PoseLayer #{} registered by '{}' (stage={}, priority={})",
					handle, (a_ownerTag && a_ownerTag[0]) ? a_ownerTag : "anonymous", a_stage, a_priority);
			}
			return handle;
		}

		void __cdecl ApiUnregisterPoseLayer(OSFPoseLayerHandle a_handle)
		{
			if (CharacterBus::GetSingleton().Core().UnregisterPoseLayer(a_handle)) {
				REX::INFO("[Bus] PoseLayer #{} unregistered", a_handle);
			}
		}

		void __cdecl ApiSetPoseHandoffBlend(
			float    a_entryBlendSec,
			float    a_exitBlendSec,
			uint32_t a_ttlMs)
		{
			CharacterBus::GetSingleton().Core().SetPoseHandoffBlend(
				a_entryBlendSec, a_exitBlendSec, a_ttlMs, CharacterBus::NowSteadyNs());
		}

		int32_t __cdecl ApiFindBoneRigIndex(const void* a_bgsModelNode, const char* a_boneName)
		{
			if (!a_bgsModelNode || !a_boneName || a_boneName[0] == '\0') {
				return -1;
			}
			const auto* model = reinterpret_cast<const RE::BGSModelNode*>(a_bgsModelNode);
			if (!model->nodes.data() || model->rigBoneCount == 0u) {
				return -1;
			}
			const std::uint32_t count = model->nodes.size();
			for (std::uint32_t i = 0u; i < count; ++i) {
				const auto& entry = model->nodes[i];
				if (!entry.node || entry.rigIndex >= model->rigBoneCount) {
					continue;
				}
				if (EqualsIgnoreCaseAscii(entry.node->name.c_str(), a_boneName)) {
					return static_cast<int32_t>(entry.rigIndex);
				}
			}
			return -1;
		}

		int32_t __cdecl ApiGetBoneParentIndex(const void* a_bgsModelNode, uint16_t a_rigIndex)
		{
			if (!a_bgsModelNode) {
				return -1;
			}
			const auto* model = reinterpret_cast<const RE::BGSModelNode*>(a_bgsModelNode);
			if (!model->rig || !model->rig->parents || a_rigIndex >= model->rigBoneCount) {
				return -1;
			}
			const std::int16_t parent = model->rig->parents[a_rigIndex];
			if (parent < 0 || static_cast<std::uint16_t>(parent) >= model->rigBoneCount) {
				return -1;
			}
			return static_cast<int32_t>(parent);
		}

		uint8_t __cdecl ApiGetBoneName(
			const void* a_bgsModelNode,
			uint16_t    a_rigIndex,
			char*       a_outName,
			uint32_t    a_outCapacity)
		{
			if (!a_bgsModelNode || !a_outName || a_outCapacity == 0u) {
				return 0u;
			}
			a_outName[0] = '\0';
			const auto* model = reinterpret_cast<const RE::BGSModelNode*>(a_bgsModelNode);
			if (!model->nodes.data() || a_rigIndex >= model->rigBoneCount) {
				return 0u;
			}
			const std::uint32_t count = model->nodes.size();
			for (std::uint32_t i = 0u; i < count; ++i) {
				const auto& entry = model->nodes[i];
				if (entry.rigIndex == a_rigIndex && entry.node) {
					const char* src = entry.node->name.c_str();
					if (!src) {
						return 0u;
					}
					const std::size_t maxCopy = static_cast<std::size_t>(a_outCapacity - 1u);
					const std::size_t copyLen = strnlen(src, maxCopy);
					if (copyLen > 0u) {
						std::memcpy(a_outName, src, copyLen);
					}
					a_outName[copyLen] = '\0';
					return 1u;
				}
			}
			return 0u;
		}

		uint8_t __cdecl ApiMirrorBoneLocalToNode(
			void*    a_bgsModelNode,
			uint16_t a_rigIndex,
			uint8_t  a_copyTranslation)
		{
			if (!a_bgsModelNode) {
				return 0u;
			}
			auto* model = reinterpret_cast<RE::BGSModelNode*>(a_bgsModelNode);
			if (!model->rig || !model->rig->local || !model->rig->local->data ||
			    a_rigIndex >= model->rigBoneCount || !model->nodes.data()) {
				return 0u;
			}
			const float* slot = reinterpret_cast<const float*>(model->rig->local->data) +
			                    static_cast<std::size_t>(a_rigIndex) * 16u;
			const std::uint32_t count = model->nodes.size();
			for (std::uint32_t i = 0u; i < count; ++i) {
				const auto& entry = model->nodes[i];
				if (entry.rigIndex == a_rigIndex && entry.node) {
					float* nodeLocal = reinterpret_cast<float*>(&entry.node->local);
					std::memcpy(nodeLocal, slot, 12u * sizeof(float));
					if (a_copyTranslation != 0u) {
						nodeLocal[12] = slot[12];
						nodeLocal[13] = slot[13];
						nodeLocal[14] = slot[14];
					}
					return 1u;
				}
			}
			return 0u;
		}

		uint32_t __cdecl ApiCastWorldRays(
			const OSFWorldRayRequestV1* a_requests,
			OSFWorldRayHitV1*           a_outHits,
			uint32_t                    a_count)
		{
			if (!a_requests || !a_outHits || a_count == 0u) {
				return 0u;
			}
			const std::uint32_t clampedCount = std::min(a_count, kMaxWorldRaysPerCall);
			std::memset(a_outHits, 0, static_cast<std::size_t>(clampedCount) * sizeof(OSFWorldRayHitV1));
			if (!g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				return 0u;
			}
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player) {
				return 0u;
			}
			void* physicsWorld = Animation::StarfieldTerrainProbe::ResolvePhysicsWorld(player);
			if (!physicsWorld) {
				return 0u;
			}

			std::uint32_t hitCount = 0u;
			for (std::uint32_t i = 0u; i < clampedCount; ++i) {
				const auto& req = a_requests[i];
				const RigMath::Vec3 start{ req.startWorld[0], req.startWorld[1], req.startWorld[2] };
				const RigMath::Vec3 end{ req.endWorld[0], req.endWorld[1], req.endWorld[2] };
				const bool allowMulti = (req.flags & kOSFRay_AllowMultiRay) != 0u;
				const auto res = Animation::StarfieldTerrainProbe::CastWorldRay(
					player, physicsWorld, start, end, allowMulti, req.minNormalZ);
				if (res.valid) {
					auto& out = a_outHits[i];
					out.hit = 1u;
					out.hitSingleRay = res.hitSingleRay ? 1u : 0u;
					out.hitPos[0] = res.posWorld.x;
					out.hitPos[1] = res.posWorld.y;
					out.hitPos[2] = res.posWorld.z;
					out.hitNormal[0] = res.normalWorld.x;
					out.hitNormal[1] = res.normalWorld.y;
					out.hitNormal[2] = res.normalWorld.z;
					out.distanceM = res.distanceM;
					out.fraction = res.fraction;
					++hitCount;
				}
			}
			return hitCount;
		}

		OSFGraphEventHandle __cdecl ApiRegisterGraphEventListener(
			const char*             a_ownerTag,
			uint32_t                a_sourceMask,
			OSFGraphEventCallbackV1 a_callback,
			void*                   a_userData)
		{
			const auto handle = CharacterBus::GetSingleton().Core().RegisterGraphEventListener(
				a_ownerTag, a_sourceMask, a_callback, a_userData);
			if (handle != OSF_LOCOMOTION_INVALID_HANDLE) {
				REX::INFO("[Bus] GraphEventListener #{} registered by '{}' (sourceMask={:#x})",
					handle, (a_ownerTag && a_ownerTag[0]) ? a_ownerTag : "anonymous", a_sourceMask);
			}
			return handle;
		}

		void __cdecl ApiUnregisterGraphEventListener(OSFGraphEventHandle a_handle)
		{
			if (CharacterBus::GetSingleton().Core().UnregisterGraphEventListener(a_handle)) {
				REX::INFO("[Bus] GraphEventListener #{} unregistered", a_handle);
			}
		}

		uint8_t __cdecl ApiEmitFootstep(uint32_t a_soundKind)
		{
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player) {
				return 0u;
			}
			return Audio::FootstepAudioBridge::GetSingleton().EmitBusSoundKind(player, a_soundKind) ? 1u : 0u;
		}

		uint8_t __cdecl ApiNotifyPlayerAnimGraph(const char* a_eventTag)
		{
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player || !a_eventTag || a_eventTag[0] == '\0') {
				return 0u;
			}
			return Audio::FootstepAudioBridge::GetSingleton().NotifyPlayerAnimGraph(player, a_eventTag) ? 1u : 0u;
		}

		uint32_t __cdecl ApiSweepWorldSpheres(
			const OSFWorldSphereSweepRequestV1* a_requests,
			OSFWorldSphereSweepHitV1*           a_outHits,
			uint32_t                            a_count)
		{
			if (!a_requests || !a_outHits || a_count == 0u) {
				return 0u;
			}
			const std::uint32_t clampedCount = std::min(a_count, kMaxWorldRaysPerCall);
			std::memset(a_outHits, 0, static_cast<std::size_t>(clampedCount) * sizeof(OSFWorldSphereSweepHitV1));
			if (!g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				return 0u;
			}
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player) {
				return 0u;
			}
			void* physicsWorld = Animation::StarfieldTerrainProbe::ResolvePhysicsWorld(player);
			if (!physicsWorld) {
				return 0u;
			}
			const auto contact = Movement::DirectionalController::GetSingleton().ReadPlayerHavokContact();
			const float defaultRadius = contact.valid ? contact.capsuleRadiusM : 0.35f;

			std::uint32_t hitCount = 0u;
			for (std::uint32_t i = 0u; i < clampedCount; ++i) {
				const auto& req = a_requests[i];
				const RigMath::Vec3 start{ req.startWorld[0], req.startWorld[1], req.startWorld[2] };
				const RigMath::Vec3 end{ req.endWorld[0], req.endWorld[1], req.endWorld[2] };
				const float rad = (std::isfinite(req.radiusM) && req.radiusM > 0.0f) ? req.radiusM : defaultRadius;
				const bool staticOnly = (req.flags & kOSFSweep_StaticOrKeyframedOnly) != 0u;
				const auto res = Animation::StarfieldTerrainProbe::SweepWorldSphere(
					physicsWorld, start, end, rad, req.minNormalZ, staticOnly);
				if (res.valid) {
					auto& out = a_outHits[i];
					out.hit = 1u;
					out.initialPenetration = res.initialPenetration ? 1u : 0u;
					out.isStaticOrKeyframed = res.isStaticOrKeyframed ? 1u : 0u;
					out.hitPos[0] = res.posWorld.x;
					out.hitPos[1] = res.posWorld.y;
					out.hitPos[2] = res.posWorld.z;
					out.hitNormal[0] = res.normalWorld.x;
					out.hitNormal[1] = res.normalWorld.y;
					out.hitNormal[2] = res.normalWorld.z;
					out.centerAtHit[0] = res.centerAtHit.x;
					out.centerAtHit[1] = res.centerAtHit.y;
					out.centerAtHit[2] = res.centerAtHit.z;
					out.distanceM = res.distanceM;
					out.fraction = res.fraction;
					++hitCount;
#if OSF_LOCOMOTION_DEV_TELEMETRY
					static std::atomic_bool s_loggedFirstSweepHit{ false };
					if (!s_loggedFirstSweepHit.exchange(true, std::memory_order_relaxed)) {
						REX::INFO("[Bus] Native hknpWorld::castShape active (r={:.2f}m, frac={:.3f}, pen={}, static={}, nZ={:+.2f})",
							rad, res.fraction, res.initialPenetration ? 1 : 0, res.isStaticOrKeyframed ? 1 : 0, res.normalWorld.z);
					}
#endif
				}
			}
			return hitCount;
		}

		OSFActionOwnerHandle __cdecl ApiRegisterActionOwner(const char* tag,
			OSFActionInterruptedCallbackV1 callback, void* data) noexcept
		{
			try {
				return CharacterBus::GetSingleton().Core().RegisterActionOwner(tag, callback, data);
			} catch (...) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
		}

		void __cdecl ApiUnregisterActionOwner(OSFActionOwnerHandle owner) noexcept
		{
			CharacterBus::GetSingleton().Core().UnregisterActionOwner(owner);
		}

		OSFActionHandle __cdecl ApiAcquireAction(OSFActionOwnerHandle owner, const OSFActionRequestV1* request,
			const OSFMovementDriveV1* drive) noexcept
		{
			return CharacterBus::GetSingleton().Core().AcquireAction(owner, request, drive, CharacterBus::NowSteadyNs());
		}

		uint8_t __cdecl ApiUpdateAction(OSFActionHandle action, uint32_t ttlMs, const OSFMovementDriveV1* drive) noexcept
		{
			return CharacterBus::GetSingleton().Core().UpdateAction(action, ttlMs, drive, CharacterBus::NowSteadyNs());
		}

		uint8_t __cdecl ApiReleaseAction(OSFActionHandle action, uint8_t completed) noexcept
		{
			return CharacterBus::GetSingleton().Core().ReleaseAction(action, completed == 1u, CharacterBus::NowSteadyNs());
		}

		uint32_t __cdecl ApiGetActionPriority(OSFActionHandle action) noexcept
		{
			return CharacterBus::GetSingleton().Core().GetActionPriority(action, CharacterBus::NowSteadyNs());
		}

		OSFSurfaceHandle __cdecl ApiSubmitSurfaceModifierV2(const char* owner, const OSFSurfaceModifierV2* mod) noexcept
		{
			try {
				const auto handle = CharacterBus::GetSingleton().Core().SubmitSurfaceModifier(mod, CharacterBus::NowSteadyNs());
				if (handle) REX::DEBUG("[Bus] Surface modifier #{} submitted by '{}'", handle, owner ? owner : "anonymous");
				return handle;
			} catch (...) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
		}

		uint8_t __cdecl ApiUpdateSurfaceModifierV2(OSFSurfaceHandle handle, const OSFSurfaceModifierV2* mod) noexcept
		{
			try {
				return CharacterBus::GetSingleton().Core().UpdateSurfaceModifier(handle, mod, CharacterBus::NowSteadyNs());
			} catch (...) {
				return 0;
			}
		}

		OSFSurfaceHandle __cdecl ApiSubmitSurfaceModifier(const char* owner, const OSFSurfaceModifierV1* old) noexcept
		{
			const auto mod = CharacterBusCore::UniformSurface(old);
			return ApiSubmitSurfaceModifierV2(owner, &mod);
		}

		uint8_t __cdecl ApiUpdateSurfaceModifier(OSFSurfaceHandle handle, const OSFSurfaceModifierV1* old) noexcept
		{
			const auto mod = CharacterBusCore::UniformSurface(old);
			return ApiUpdateSurfaceModifierV2(handle, &mod);
		}

		void __cdecl ApiReleaseSurfaceModifier(OSFSurfaceHandle a_handle) noexcept
		{
			try {
				if (CharacterBus::GetSingleton().Core().ReleaseSurfaceModifier(a_handle)) {
					REX::DEBUG("[Bus] SurfaceModifier #{} released", a_handle);
				}
			} catch (...) {}
		}

		OSFLookTargetHandle __cdecl ApiSubmitLookTarget(const char* a_owner, const OSFLookTargetV1* a_target) noexcept
		{
			try {
				const auto handle = CharacterBus::GetSingleton().Core().SubmitLookTarget(a_target, CharacterBus::NowSteadyNs());
				if (handle) REX::DEBUG("[Bus] LookTarget #{} submitted by '{}'", handle, a_owner ? a_owner : "anonymous");
				return handle;
			} catch (...) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
		}

		uint8_t __cdecl ApiUpdateLookTarget(OSFLookTargetHandle a_handle, const OSFLookTargetV1* a_target) noexcept
		{
			try {
				return CharacterBus::GetSingleton().Core().UpdateLookTarget(a_handle, a_target, CharacterBus::NowSteadyNs()) ? 1u : 0u;
			} catch (...) {
				return 0u;
			}
		}

		void __cdecl ApiReleaseLookTarget(OSFLookTargetHandle a_handle) noexcept
		{
			try {
				if (CharacterBus::GetSingleton().Core().ReleaseLookTarget(a_handle)) {
					REX::DEBUG("[Bus] LookTarget #{} released", a_handle);
				}
			} catch (...) {}
		}

		constexpr OSFLocomotionAPIv1 kApiTableV1{
			.structSize = static_cast<uint32_t>(sizeof(OSFLocomotionAPIv1)),
			.apiVersion = OSF_LOCOMOTION_API_VERSION_1_5,
			.GetPlayerBlackboard = &ApiGetPlayerBlackboard,
			.AcquireLease = &ApiAcquireLease,
			.RefreshLease = &ApiRefreshLease,
			.ReleaseLease = &ApiReleaseLease,
			.GetActiveLeaseMask = &ApiGetActiveLeaseMask,
			.NotifyTeleportCarry = &ApiNotifyTeleportCarry,
			.SubmitMovementDrive = &ApiSubmitMovementDrive,
			.UpdateMovementDrive = &ApiUpdateMovementDrive,
			.ReleaseMovementDrive = &ApiReleaseMovementDrive,
			.RegisterPoseLayer = &ApiRegisterPoseLayer,
			.UnregisterPoseLayer = &ApiUnregisterPoseLayer,
			.SetPoseHandoffBlend = &ApiSetPoseHandoffBlend,
			.FindBoneRigIndex = &ApiFindBoneRigIndex,
			.GetBoneParentIndex = &ApiGetBoneParentIndex,
			.GetBoneName = &ApiGetBoneName,
			.MirrorBoneLocalToNode = &ApiMirrorBoneLocalToNode,
			.CastWorldRays = &ApiCastWorldRays,
			.RegisterGraphEventListener = &ApiRegisterGraphEventListener,
			.UnregisterGraphEventListener = &ApiUnregisterGraphEventListener,
			.EmitFootstep = &ApiEmitFootstep,
			.NotifyPlayerAnimGraph = &ApiNotifyPlayerAnimGraph,
			.SweepWorldSpheres = &ApiSweepWorldSpheres,
			.RegisterActionOwner = &ApiRegisterActionOwner,
			.UnregisterActionOwner = &ApiUnregisterActionOwner,
			.AcquireAction = &ApiAcquireAction,
			.UpdateAction = &ApiUpdateAction,
			.ReleaseAction = &ApiReleaseAction,
			.GetActionPriority = &ApiGetActionPriority,
			.SubmitSurfaceModifier = &ApiSubmitSurfaceModifier,
			.UpdateSurfaceModifier = &ApiUpdateSurfaceModifier,
			.ReleaseSurfaceModifier = &ApiReleaseSurfaceModifier,
			.SubmitSurfaceModifierV2 = &ApiSubmitSurfaceModifierV2,
			.UpdateSurfaceModifierV2 = &ApiUpdateSurfaceModifierV2,
			.SubmitLookTarget = &ApiSubmitLookTarget,
			.UpdateLookTarget = &ApiUpdateLookTarget,
			.ReleaseLookTarget = &ApiReleaseLookTarget,
		};
	}

	CharacterBus& CharacterBus::GetSingleton() noexcept
	{
		static CharacterBus instance;
		return instance;
	}

	void CharacterBus::SetRawLayoutSupport(bool a_supported) noexcept
	{
		g_rawLayoutSupported.store(a_supported, std::memory_order_relaxed);
	}

	std::uint64_t CharacterBus::NowSteadyNs() noexcept
	{
		return static_cast<std::uint64_t>(
			std::chrono::duration_cast<std::chrono::nanoseconds>(
				std::chrono::steady_clock::now().time_since_epoch())
				.count());
	}

	std::uint32_t CharacterBus::ActiveLeaseMask() noexcept
	{
		return _core.ActiveLeaseMask(NowSteadyNs());
	}

	TeleportCarrySnapshot CharacterBus::QueryTeleportCarry(bool a_consumeVelocity) noexcept
	{
		return _core.QueryTeleportCarry(NowSteadyNs(), a_consumeVelocity);
	}

	ActiveMovementDriveSnapshot CharacterBus::QueryActiveMovementDrive() noexcept
	{
		return _core.QueryActiveMovementDrive(NowSteadyNs());
	}

	SurfaceModifierSnapshot CharacterBus::QuerySurfaceModifier() noexcept
	{
		return _core.QuerySurfaceModifier(NowSteadyNs());
	}

	LookTargetSnapshot CharacterBus::QueryLookTarget() noexcept
	{
		return _core.QueryLookTarget(NowSteadyNs());
	}

	ExitVelocitySnapshot CharacterBus::ConsumePendingExitVelocity() noexcept
	{
		return _core.ConsumePendingExitVelocity();
	}

	bool CharacterBus::ConsumeEntryBlendSec(float& a_outSec) noexcept
	{
		return _core.ConsumeEntryBlendSec(NowSteadyNs(), a_outSec);
	}

	bool CharacterBus::ConsumeExitBlendSec(float& a_outSec) noexcept
	{
		return _core.ConsumeExitBlendSec(NowSteadyNs(), a_outSec);
	}

	void CharacterBus::PublishBlackboard(const OSFLocomotionBlackboardV1& a_bb) noexcept
	{
		_core.PublishBlackboard(a_bb);
	}

	void CharacterBus::DispatchPoseStage(
		std::uint32_t                    a_stage,
		RE::PlayerCharacter*             a_player,
		RE::BGSModelNode*                a_modelNode,
		const OSFLocomotionBlackboardV1& a_blackboard,
		const float*                     a_actorRootWorld16) noexcept
	{
		if (!_core.HasStageLayers(a_stage) || !a_modelNode || !a_modelNode->rig ||
		    !a_modelNode->rig->local || !a_modelNode->rig->local->data ||
		    a_modelNode->rigBoneCount == 0u) {
			return;
		}

		std::array<PoseLayerDispatchEntry, CharacterBusCore::kMaxPoseLayers> entries{};
		const std::size_t count = _core.SnapshotStageLayers(a_stage, entries);
		if (count == 0u) {
			return;
		}

		OSFPoseLayerContextV1 ctx{};
		ctx.structSize = static_cast<uint32_t>(sizeof(OSFPoseLayerContextV1));
		ctx.stage = a_stage;
		ctx.playerActor = static_cast<void*>(a_player);
		ctx.bgsModelNode = static_cast<void*>(a_modelNode);
		ctx.rigLocalTransforms = reinterpret_cast<float*>(a_modelNode->rig->local->data);
		ctx.rigBoneCount = a_modelNode->rigBoneCount;
		ctx.blackboard = &a_blackboard;
		if (a_actorRootWorld16) {
			ctx.hasActorRootWorld = 1u;
			std::memcpy(ctx.actorRootWorld, a_actorRootWorld16, 16u * sizeof(float));
		}

		for (std::size_t i = 0u; i < count; ++i) {
			const auto& entry = entries[i];
			try {
				_core.InvokePoseLayer(entry.handle, &ctx);
			} catch (...) {
				const auto errCount = g_callbackErrorLogs.fetch_add(1u, std::memory_order_relaxed);
				if (errCount < 8u) {
					REX::WARN("[Bus] PoseLayer #{} threw an exception in stage {} (suppressed)",
						entry.handle, a_stage);
				}
			}
		}
	}

	void CharacterBus::DispatchGraphEvent(
		std::uint32_t a_sourceBit,
		const char*   a_tag,
		const char*   a_payload) noexcept
	{
		if ((_core.GraphEventSourceMask() & a_sourceBit) == 0u || !a_tag) {
			return;
		}
		std::array<GraphEventDispatchEntry, CharacterBusCore::kMaxGraphEventListeners> entries{};
		const std::size_t count = _core.SnapshotGraphEventListeners(a_sourceBit, entries);
		if (count == 0u) {
			return;
		}

		OSFGraphEventV1 evt{};
		evt.structSize = static_cast<uint32_t>(sizeof(OSFGraphEventV1));
		evt.source = a_sourceBit;
		evt.tag = a_tag;
		evt.payload = a_payload ? a_payload : "";

		for (std::size_t i = 0u; i < count; ++i) {
			const auto& entry = entries[i];
			try {
				_core.InvokeGraphEventListener(entry.handle, &evt);
			} catch (...) {
				const auto errCount = g_graphEventErrorLogs.fetch_add(1u, std::memory_order_relaxed);
				if (errCount < 8u) {
					REX::WARN("[Bus] GraphEventListener #{} threw an exception on '{}' (suppressed)",
						entry.handle, a_tag);
				}
			}
		}
	}

	void CharacterBus::OnWorldReset() noexcept
	{
		_core.OnWorldReset();
		g_callbackErrorLogs.store(0u, std::memory_order_relaxed);
		g_graphEventErrorLogs.store(0u, std::memory_order_relaxed);
	}
}

extern "C" __declspec(dllexport) const OSFLocomotionAPIv1* __cdecl OSF_RequestLocomotionAPI(uint32_t a_requestedVersion) noexcept
{
	if ((a_requestedVersion >> 16) != OSF_LOCOMOTION_API_MAJOR) {
		return nullptr;
	}
	return &OSF::Locomotion::API::kApiTableV1;
}
