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

		bool EqualsIgnoreCaseAscii(const char* lhs, const char* rhs) noexcept
		{
			if (!lhs || !rhs) {
				return false;
			}
			while (*lhs && *rhs) {
				const auto cl = static_cast<unsigned char>(*lhs);
				const auto cr = static_cast<unsigned char>(*rhs);
				const unsigned char ll = (cl >= 'A' && cl <= 'Z') ? static_cast<unsigned char>(cl + ('a' - 'A')) : cl;
				const unsigned char lr = (cr >= 'A' && cr <= 'Z') ? static_cast<unsigned char>(cr + ('a' - 'A')) : cr;
				if (ll != lr) {
					return false;
				}
				++lhs;
				++rhs;
			}
			return *lhs == '\0' && *rhs == '\0';
		}

		uint8_t __cdecl ApiGetPlayerBlackboard(OSFLocomotionBlackboardV1* out)
		{
			return CharacterBus::GetSingleton().Core().CopyBlackboard(out) ? 1u : 0u;
		}

		OSFLocomotionLeaseHandle __cdecl ApiAcquireLease(
			const char* ownerTag,
			uint32_t    flags,
			uint32_t    ttlMs,
			uint32_t    options)
		{
			const auto handle = CharacterBus::GetSingleton().Core().AcquireLease(
				ownerTag, flags, ttlMs, options, CharacterBus::NowSteadyNs());
			if (handle != OSF_LOCOMOTION_INVALID_HANDLE) {
				REX::DEBUG("[Bus] Lease #{} acquired by '{}' (flags={:#x}, ttl={}ms, opts={:#x})",
					handle, (ownerTag && ownerTag[0]) ? ownerTag : "anonymous", flags, ttlMs, options);
			}
			return handle;
		}

		uint8_t __cdecl ApiRefreshLease(
			OSFLocomotionLeaseHandle handle,
			uint32_t                 flags,
			uint32_t                 ttlMs)
		{
			return CharacterBus::GetSingleton().Core().RefreshLease(
				handle, flags, ttlMs, CharacterBus::NowSteadyNs()) ? 1u : 0u;
		}

		void __cdecl ApiReleaseLease(OSFLocomotionLeaseHandle handle)
		{
			if (CharacterBus::GetSingleton().Core().ReleaseLease(handle)) {
				REX::DEBUG("[Bus] Lease #{} released", handle);
			}
		}

		uint32_t __cdecl ApiGetActiveLeaseMask()
		{
			return CharacterBus::GetSingleton().ActiveLeaseMask();
		}

		void __cdecl ApiNotifyTeleportCarry(
			float    velX,
			float    velY,
			uint8_t  hasVelocity,
			uint32_t durationMs)
		{
			CharacterBus::GetSingleton().Core().NotifyTeleportCarry(
				velX, velY, hasVelocity != 0u, durationMs, CharacterBus::NowSteadyNs());
		}

		OSFMovementDriveHandle __cdecl ApiSubmitMovementDrive(
			const char*               ownerTag,
			const OSFMovementDriveV1* drive)
		{
			const auto handle = CharacterBus::GetSingleton().Core().SubmitMovementDrive(
				ownerTag, drive, CharacterBus::NowSteadyNs());
			if (handle != OSF_LOCOMOTION_INVALID_HANDLE && drive) {
				REX::DEBUG("[Bus] MovementDrive #{} submitted by '{}' (flags={:#x}, prio={}, ttl={}ms)",
					handle, (ownerTag && ownerTag[0]) ? ownerTag : "anonymous",
					drive->flags, drive->priority, drive->ttlMs);
			}
			return handle;
		}

		uint8_t __cdecl ApiUpdateMovementDrive(
			OSFMovementDriveHandle    handle,
			const OSFMovementDriveV1* drive)
		{
			return CharacterBus::GetSingleton().Core().UpdateMovementDrive(
				handle, drive, CharacterBus::NowSteadyNs()) ? 1u : 0u;
		}

		void __cdecl ApiReleaseMovementDrive(OSFMovementDriveHandle handle)
		{
			if (CharacterBus::GetSingleton().Core().ReleaseMovementDrive(handle, CharacterBus::NowSteadyNs())) {
				REX::DEBUG("[Bus] MovementDrive #{} released", handle);
			}
		}

		OSFPoseLayerHandle __cdecl ApiRegisterPoseLayer(
			const char*            ownerTag,
			uint32_t               stage,
			int32_t                priority,
			OSFPoseLayerCallbackV1 callback,
			void*                  userData)
		{
			const auto handle = CharacterBus::GetSingleton().Core().RegisterPoseLayer(
				ownerTag, stage, priority, callback, userData);
			if (handle != OSF_LOCOMOTION_INVALID_HANDLE) {
				REX::INFO("[Bus] PoseLayer #{} registered by '{}' (stage={}, priority={})",
					handle, (ownerTag && ownerTag[0]) ? ownerTag : "anonymous", stage, priority);
			}
			return handle;
		}

		void __cdecl ApiUnregisterPoseLayer(OSFPoseLayerHandle handle)
		{
			if (CharacterBus::GetSingleton().Core().UnregisterPoseLayer(handle)) {
				REX::INFO("[Bus] PoseLayer #{} unregistered", handle);
			}
		}

		void __cdecl ApiSetPoseHandoffBlend(
			float    entryBlendSec,
			float    exitBlendSec,
			uint32_t ttlMs)
		{
			CharacterBus::GetSingleton().Core().SetPoseHandoffBlend(
				entryBlendSec, exitBlendSec, ttlMs, CharacterBus::NowSteadyNs());
		}

		int32_t __cdecl ApiFindBoneRigIndex(const void* bgsModelNode, const char* boneName)
		{
			if (!bgsModelNode || !boneName || boneName[0] == '\0') {
				return -1;
			}
			const auto* model = reinterpret_cast<const RE::BGSModelNode*>(bgsModelNode);
			if (!model->nodes.data() || model->rigBoneCount == 0u) {
				return -1;
			}
			const std::uint32_t count = model->nodes.size();
			for (std::uint32_t i = 0u; i < count; ++i) {
				const auto& entry = model->nodes[i];
				if (!entry.node || entry.rigIndex >= model->rigBoneCount) {
					continue;
				}
				if (EqualsIgnoreCaseAscii(entry.node->name.c_str(), boneName)) {
					return static_cast<int32_t>(entry.rigIndex);
				}
			}
			return -1;
		}

		int32_t __cdecl ApiGetBoneParentIndex(const void* bgsModelNode, uint16_t rigIndex)
		{
			if (!bgsModelNode) {
				return -1;
			}
			const auto* model = reinterpret_cast<const RE::BGSModelNode*>(bgsModelNode);
			if (!model->rig || !model->rig->parents || rigIndex >= model->rigBoneCount) {
				return -1;
			}
			const std::int16_t parent = model->rig->parents[rigIndex];
			if (parent < 0 || static_cast<std::uint16_t>(parent) >= model->rigBoneCount) {
				return -1;
			}
			return static_cast<int32_t>(parent);
		}

		uint8_t __cdecl ApiGetBoneName(
			const void* bgsModelNode,
			uint16_t    rigIndex,
			char*       outName,
			uint32_t    outCapacity)
		{
			if (!bgsModelNode || !outName || outCapacity == 0u) {
				return 0u;
			}
			outName[0] = '\0';
			const auto* model = reinterpret_cast<const RE::BGSModelNode*>(bgsModelNode);
			if (!model->nodes.data() || rigIndex >= model->rigBoneCount) {
				return 0u;
			}
			const std::uint32_t count = model->nodes.size();
			for (std::uint32_t i = 0u; i < count; ++i) {
				const auto& entry = model->nodes[i];
				if (entry.rigIndex == rigIndex && entry.node) {
					const char* src = entry.node->name.c_str();
					if (!src) {
						return 0u;
					}
					const std::size_t maxCopy = static_cast<std::size_t>(outCapacity - 1u);
					const std::size_t copyLen = strnlen(src, maxCopy);
					if (copyLen > 0u) {
						std::memcpy(outName, src, copyLen);
					}
					outName[copyLen] = '\0';
					return 1u;
				}
			}
			return 0u;
		}

		uint8_t __cdecl ApiMirrorBoneLocalToNode(
			void*    bgsModelNode,
			uint16_t rigIndex,
			uint8_t  copyTranslation)
		{
			if (!bgsModelNode) {
				return 0u;
			}
			auto* model = reinterpret_cast<RE::BGSModelNode*>(bgsModelNode);
			if (!model->rig || !model->rig->local || !model->rig->local->data ||
			    rigIndex >= model->rigBoneCount || !model->nodes.data()) {
				return 0u;
			}
			const float* slot = reinterpret_cast<const float*>(model->rig->local->data) +
			                    static_cast<std::size_t>(rigIndex) * 16u;
			const std::uint32_t count = model->nodes.size();
			for (std::uint32_t i = 0u; i < count; ++i) {
				const auto& entry = model->nodes[i];
				if (entry.rigIndex == rigIndex && entry.node) {
					float* nodeLocal = reinterpret_cast<float*>(&entry.node->local);
					std::memcpy(nodeLocal, slot, 12u * sizeof(float));
					if (copyTranslation != 0u) {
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
			const OSFWorldRayRequestV1* requests,
			OSFWorldRayHitV1*           outHits,
			uint32_t                    count)
		{
			if (!requests || !outHits || count == 0u) {
				return 0u;
			}
			const std::uint32_t clampedCount = std::min(count, kMaxWorldRaysPerCall);
			std::memset(outHits, 0, static_cast<std::size_t>(clampedCount) * sizeof(OSFWorldRayHitV1));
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
				const auto& req = requests[i];
				const RigMath::Vec3 start{ req.startWorld[0], req.startWorld[1], req.startWorld[2] };
				const RigMath::Vec3 end{ req.endWorld[0], req.endWorld[1], req.endWorld[2] };
				const bool allowMulti = (req.flags & kOSFRay_AllowMultiRay) != 0u;
				const auto res = Animation::StarfieldTerrainProbe::CastWorldRay(
					player, physicsWorld, start, end, allowMulti, req.minNormalZ);
				if (res.valid) {
					auto& out = outHits[i];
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
			const char*             ownerTag,
			uint32_t                sourceMask,
			OSFGraphEventCallbackV1 callback,
			void*                   userData)
		{
			const auto handle = CharacterBus::GetSingleton().Core().RegisterGraphEventListener(
				ownerTag, sourceMask, callback, userData);
			if (handle != OSF_LOCOMOTION_INVALID_HANDLE) {
				REX::INFO("[Bus] GraphEventListener #{} registered by '{}' (sourceMask={:#x})",
					handle, (ownerTag && ownerTag[0]) ? ownerTag : "anonymous", sourceMask);
			}
			return handle;
		}

		void __cdecl ApiUnregisterGraphEventListener(OSFGraphEventHandle handle)
		{
			if (CharacterBus::GetSingleton().Core().UnregisterGraphEventListener(handle)) {
				REX::INFO("[Bus] GraphEventListener #{} unregistered", handle);
			}
		}

		uint8_t __cdecl ApiEmitFootstep(uint32_t soundKind)
		{
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player) {
				return 0u;
			}
			return Audio::FootstepAudioBridge::GetSingleton().EmitBusSoundKind(player, soundKind) ? 1u : 0u;
		}

		uint8_t __cdecl ApiNotifyPlayerAnimGraph(const char* eventTag)
		{
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player || !eventTag || eventTag[0] == '\0') {
				return 0u;
			}
			return Audio::FootstepAudioBridge::GetSingleton().NotifyPlayerAnimGraph(player, eventTag) ? 1u : 0u;
		}

		uint32_t __cdecl ApiSweepWorldSpheres(
			const OSFWorldSphereSweepRequestV1* requests,
			OSFWorldSphereSweepHitV1*           outHits,
			uint32_t                            count)
		{
			if (!requests || !outHits || count == 0u) {
				return 0u;
			}
			const std::uint32_t clampedCount = std::min(count, kMaxWorldRaysPerCall);
			std::memset(outHits, 0, static_cast<std::size_t>(clampedCount) * sizeof(OSFWorldSphereSweepHitV1));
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
				const auto& req = requests[i];
				const RigMath::Vec3 start{ req.startWorld[0], req.startWorld[1], req.startWorld[2] };
				const RigMath::Vec3 end{ req.endWorld[0], req.endWorld[1], req.endWorld[2] };
				const float rad = (std::isfinite(req.radiusM) && req.radiusM > 0.0f) ? req.radiusM : defaultRadius;
				const bool staticOnly = (req.flags & kOSFSweep_StaticOrKeyframedOnly) != 0u;
				const auto res = Animation::StarfieldTerrainProbe::SweepWorldSphere(
					physicsWorld, start, end, rad, req.minNormalZ, staticOnly);
				if (res.valid) {
					auto& out = outHits[i];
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

		void __cdecl ApiReleaseSurfaceModifier(OSFSurfaceHandle handle) noexcept
		{
			try {
				if (CharacterBus::GetSingleton().Core().ReleaseSurfaceModifier(handle)) {
					REX::DEBUG("[Bus] SurfaceModifier #{} released", handle);
				}
			} catch (...) {}
		}

		OSFLookTargetHandle __cdecl ApiSubmitLookTarget(const char* owner, const OSFLookTargetV1* target) noexcept
		{
			try {
				const auto handle = CharacterBus::GetSingleton().Core().SubmitLookTarget(target, CharacterBus::NowSteadyNs());
				if (handle) REX::DEBUG("[Bus] LookTarget #{} submitted by '{}'", handle, owner ? owner : "anonymous");
				return handle;
			} catch (...) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
		}

		uint8_t __cdecl ApiUpdateLookTarget(OSFLookTargetHandle handle, const OSFLookTargetV1* target) noexcept
		{
			try {
				return CharacterBus::GetSingleton().Core().UpdateLookTarget(handle, target, CharacterBus::NowSteadyNs()) ? 1u : 0u;
			} catch (...) {
				return 0u;
			}
		}

		void __cdecl ApiReleaseLookTarget(OSFLookTargetHandle handle) noexcept
		{
			try {
				if (CharacterBus::GetSingleton().Core().ReleaseLookTarget(handle)) {
					REX::DEBUG("[Bus] LookTarget #{} released", handle);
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

	void CharacterBus::SetRawLayoutSupport(bool supported) noexcept
	{
		g_rawLayoutSupported.store(supported, std::memory_order_relaxed);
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
		return m_core.ActiveLeaseMask(NowSteadyNs());
	}

	TeleportCarrySnapshot CharacterBus::QueryTeleportCarry(bool consumeVelocity) noexcept
	{
		return m_core.QueryTeleportCarry(NowSteadyNs(), consumeVelocity);
	}

	ActiveMovementDriveSnapshot CharacterBus::QueryActiveMovementDrive() noexcept
	{
		return m_core.QueryActiveMovementDrive(NowSteadyNs());
	}

	SurfaceModifierSnapshot CharacterBus::QuerySurfaceModifier() noexcept
	{
		return m_core.QuerySurfaceModifier(NowSteadyNs());
	}

	LookTargetSnapshot CharacterBus::QueryLookTarget() noexcept
	{
		return m_core.QueryLookTarget(NowSteadyNs());
	}

	ExitVelocitySnapshot CharacterBus::ConsumePendingExitVelocity() noexcept
	{
		return m_core.ConsumePendingExitVelocity();
	}

	bool CharacterBus::ConsumeEntryBlendSec(float& outSec) noexcept
	{
		return m_core.ConsumeEntryBlendSec(NowSteadyNs(), outSec);
	}

	bool CharacterBus::ConsumeExitBlendSec(float& outSec) noexcept
	{
		return m_core.ConsumeExitBlendSec(NowSteadyNs(), outSec);
	}

	void CharacterBus::PublishBlackboard(const OSFLocomotionBlackboardV1& bb) noexcept
	{
		m_core.PublishBlackboard(bb);
	}

	void CharacterBus::DispatchPoseStage(
		std::uint32_t                    stage,
		RE::PlayerCharacter*             player,
		RE::BGSModelNode*                modelNode,
		const OSFLocomotionBlackboardV1& blackboard,
		const float*                     actorRootWorld16) noexcept
	{
		if (!m_core.HasStageLayers(stage) || !modelNode || !modelNode->rig ||
		    !modelNode->rig->local || !modelNode->rig->local->data ||
		    modelNode->rigBoneCount == 0u) {
			return;
		}

		std::array<PoseLayerDispatchEntry, CharacterBusCore::kMaxPoseLayers> entries{};
		const std::size_t count = m_core.SnapshotStageLayers(stage, entries);
		if (count == 0u) {
			return;
		}

		OSFPoseLayerContextV1 ctx{};
		ctx.structSize = static_cast<uint32_t>(sizeof(OSFPoseLayerContextV1));
		ctx.stage = stage;
		ctx.playerActor = static_cast<void*>(player);
		ctx.bgsModelNode = static_cast<void*>(modelNode);
		ctx.rigLocalTransforms = reinterpret_cast<float*>(modelNode->rig->local->data);
		ctx.rigBoneCount = modelNode->rigBoneCount;
		ctx.blackboard = &blackboard;
		if (actorRootWorld16) {
			ctx.hasActorRootWorld = 1u;
			std::memcpy(ctx.actorRootWorld, actorRootWorld16, 16u * sizeof(float));
		}

		for (std::size_t i = 0u; i < count; ++i) {
			const auto& entry = entries[i];
			try {
				m_core.InvokePoseLayer(entry.handle, &ctx);
			} catch (...) {
				const auto errCount = g_callbackErrorLogs.fetch_add(1u, std::memory_order_relaxed);
				if (errCount < 8u) {
					REX::WARN("[Bus] PoseLayer #{} threw an exception in stage {} (suppressed)",
						entry.handle, stage);
				}
			}
		}
	}

	void CharacterBus::DispatchGraphEvent(
		std::uint32_t sourceBit,
		const char*   tag,
		const char*   payload) noexcept
	{
		if ((m_core.GraphEventSourceMask() & sourceBit) == 0u || !tag) {
			return;
		}
		std::array<GraphEventDispatchEntry, CharacterBusCore::kMaxGraphEventListeners> entries{};
		const std::size_t count = m_core.SnapshotGraphEventListeners(sourceBit, entries);
		if (count == 0u) {
			return;
		}

		OSFGraphEventV1 evt{};
		evt.structSize = static_cast<uint32_t>(sizeof(OSFGraphEventV1));
		evt.source = sourceBit;
		evt.tag = tag;
		evt.payload = payload ? payload : "";

		for (std::size_t i = 0u; i < count; ++i) {
			const auto& entry = entries[i];
			try {
				m_core.InvokeGraphEventListener(entry.handle, &evt);
			} catch (...) {
				const auto errCount = g_graphEventErrorLogs.fetch_add(1u, std::memory_order_relaxed);
				if (errCount < 8u) {
					REX::WARN("[Bus] GraphEventListener #{} threw an exception on '{}' (suppressed)",
						entry.handle, tag);
				}
			}
		}
	}

	void CharacterBus::OnWorldReset() noexcept
	{
		m_core.OnWorldReset();
		g_callbackErrorLogs.store(0u, std::memory_order_relaxed);
		g_graphEventErrorLogs.store(0u, std::memory_order_relaxed);
	}
}

extern "C" __declspec(dllexport) const OSFLocomotionAPIv1* __cdecl OSF_RequestLocomotionAPI(uint32_t requestedVersion) noexcept
{
	if ((requestedVersion >> 16) != OSF_LOCOMOTION_API_MAJOR) {
		return nullptr;
	}
	return &OSF::Locomotion::API::kApiTableV1;
}
