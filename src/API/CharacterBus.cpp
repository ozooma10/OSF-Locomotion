#include "API/CharacterBus.h"

#include "RE/B/BGSModelNode.h"
#include "RE/N/NiAVObject.h"
#include "RE/P/PlayerCharacter.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cstring>

namespace OSF::Locomotion::API
{
	namespace
	{
		std::atomic<std::uint32_t> g_callbackErrorLogs{ 0u };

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
				REX::INFO("[Bus] Lease #{} acquired by '{}' (flags={:#x}, ttl={}ms, opts={:#x})",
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
				REX::INFO("[Bus] Lease #{} released", a_handle);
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

		constexpr OSFLocomotionAPIv1 kApiTableV1{
			.structSize = static_cast<uint32_t>(sizeof(OSFLocomotionAPIv1)),
			.apiVersion = OSF_LOCOMOTION_API_VERSION_1,
			.GetPlayerBlackboard = &ApiGetPlayerBlackboard,
			.AcquireLease = &ApiAcquireLease,
			.RefreshLease = &ApiRefreshLease,
			.ReleaseLease = &ApiReleaseLease,
			.GetActiveLeaseMask = &ApiGetActiveLeaseMask,
			.NotifyTeleportCarry = &ApiNotifyTeleportCarry,
			.RegisterPoseLayer = &ApiRegisterPoseLayer,
			.UnregisterPoseLayer = &ApiUnregisterPoseLayer,
			.FindBoneRigIndex = &ApiFindBoneRigIndex,
			.MirrorBoneLocalToNode = &ApiMirrorBoneLocalToNode,
		};
	}

	CharacterBus& CharacterBus::GetSingleton() noexcept
	{
		static CharacterBus instance;
		return instance;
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

	void CharacterBus::PublishBlackboard(const OSFLocomotionBlackboardV1& a_bb) noexcept
	{
		_core.PublishBlackboard(a_bb);
	}

	void CharacterBus::DispatchPoseStage(
		std::uint32_t                    a_stage,
		RE::PlayerCharacter*             a_player,
		RE::BGSModelNode*                a_modelNode,
		const OSFLocomotionBlackboardV1& a_blackboard) noexcept
	{
		if (!_core.HasPoseLayers() || !a_modelNode || !a_modelNode->rig ||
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

		for (std::size_t i = 0u; i < count; ++i) {
			const auto& entry = entries[i];
			if (!entry.callback) {
				continue;
			}
			try {
				entry.callback(&ctx, entry.userData);
			} catch (...) {
				const auto errCount = g_callbackErrorLogs.fetch_add(1u, std::memory_order_relaxed);
				if (errCount < 8u) {
					REX::WARN("[Bus] PoseLayer #{} threw an exception in stage {} (suppressed)",
						entry.handle, a_stage);
				}
			}
		}
	}

	void CharacterBus::OnWorldReset() noexcept
	{
		_core.OnWorldReset();
		g_callbackErrorLogs.store(0u, std::memory_order_relaxed);
	}
}

extern "C" __declspec(dllexport) const OSFLocomotionAPIv1* __cdecl OSF_RequestLocomotionAPI(uint32_t a_requestedVersion) noexcept
{
	if ((a_requestedVersion >> 16) != OSF_LOCOMOTION_API_MAJOR) {
		return nullptr;
	}
	return &OSF::Locomotion::API::kApiTableV1;
}
