#include "Movement/DirectionalState.h"

#include "API/CharacterBus.h"
#include "Animation/CombatTurnGate.h"
#include "Audio/FootstepAudioBridge.h"
#include "RE/P/ThirdPersonState.h"
#include "State/ActorState.h"
#include "State/EngineBindings.h"

#include <cmath>
#include <ranges>
#include <utility>

namespace OSF::Locomotion::Movement::DirectionalDetail
{
	namespace
	{
		struct LoweredPostureVars
		{
			RE::BSFixedString isSighted{ "iIsSighted" };
			RE::BSFixedString sightedRequested{ "iSightedRequested" };
			RE::BSFixedString isGunDown{ "iIsGunDown" };
			RE::BSFixedString syncGunDown{ "iSyncGunDown" };
			RE::BSFixedString syncRelaxedReadyAlert{ "iSyncRelaxedReadyAlert" };
			RE::BSFixedString isReloading{ "bIsReloading" };
			RE::BSFixedString isEquipping{ "bIsEquipping" };
			RE::BSFixedString attackState{ "iAttackState" };
			RE::BSFixedString isBlindFiring{ "iIsBlindFiring" };
		};

		const LoweredPostureVars& PostureVarNames()
		{
			// Intentionally leaked so process teardown never frees BSFixedString into a destroyed pool.
			static const auto* const instance = new LoweredPostureVars();
			return *instance;
		}
	}

	static_assert(offsetof(RE::Actor, currentProcess) == 0x228);
	static_assert(offsetof(RE::AIProcess, middleHigh) == 0x08);

	DirectionalRuntime& Runtime() noexcept
	{
		static DirectionalRuntime instance;
		return instance;
	}

	void PublishMotion(
		std::int64_t                           qpc,
		float                                  deltaTime,
		Directional::AuthoritativeMotionSample sample) noexcept
	{
		auto& rt = Runtime();
		if (std::isfinite(deltaTime) && deltaTime > 0.001f && deltaTime < 0.08f) {
			sample.hasSimDt = true;
			sample.simDt = deltaTime;
		}
		std::scoped_lock lock{ rt.motionLock };
		sample.settings = rt.settings.Active();
		rt.motion = std::move(sample);
		rt.lastFilterQpc = qpc;
		rt.hasStopHeading.store(rt.motion.stopHeading.Active(), std::memory_order_release);
	}

	RE::Setting& ScreenSpaceSetting() noexcept
	{
		static const REL::Relocation<RE::Setting*> setting{ kScreenSpaceSettingId };
		return *setting.get();
	}

	ThirdPersonFreeRotState ReadThirdPersonFreeRot(const RE::ThirdPersonState& camera) noexcept
	{
		const auto* bytes = reinterpret_cast<const std::byte*>(&camera);
		return {
			.freeRotX = *reinterpret_cast<const float*>(bytes + kTpFreeRotXOffset),
			.prevFreeRotX = *reinterpret_cast<const float*>(bytes + kTpPrevFreeRotXOffset),
			.targetYaw = camera.targetYaw,
			.currentYaw = camera.currentYaw,
			.freeRotEnabled = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpFreeRotEnabledOffset) != 0u),
			.prevFreeRotEnabled = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpPrevFreeRotEnabledOffset) != 0u),
			.isScreenSpaceFreeRot = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpScreenSpaceFreeRotOffset) != 0u),
		};
	}

	void WriteThirdPersonFreeRot(RE::ThirdPersonState& camera, const ThirdPersonFreeRotState& state) noexcept
	{
		auto* bytes = reinterpret_cast<std::byte*>(&camera);
		*reinterpret_cast<float*>(bytes + kTpFreeRotXOffset) = state.freeRotX;
		*reinterpret_cast<float*>(bytes + kTpPrevFreeRotXOffset) = state.prevFreeRotX;
		camera.targetYaw = state.targetYaw;
		camera.currentYaw = state.currentYaw;
		*reinterpret_cast<std::uint8_t*>(bytes + kTpFreeRotEnabledOffset) = state.freeRotEnabled ? 1u : 0u;
		*reinterpret_cast<std::uint8_t*>(bytes + kTpPrevFreeRotEnabledOffset) = state.prevFreeRotEnabled ? 1u : 0u;
		*reinterpret_cast<std::uint8_t*>(bytes + kTpScreenSpaceFreeRotOffset) = state.isScreenSpaceFreeRot ? 1u : 0u;
	}

	const RE::MiddleHighProcessData* MiddleHigh(const RE::PlayerCharacter* player) noexcept
	{
		if (!player) return nullptr;
		const auto* process = player->currentProcess;
		return process ? process->middleHigh : nullptr;
	}

	bool ProbePlayerNativeAiming(const RE::PlayerCharacter* player) noexcept
	{
		const auto* data = MiddleHigh(player);
		// Native iron-sights word is distinct from the exposed aimingTarget flag.
		return data && *reinterpret_cast<const std::int32_t*>(
			reinterpret_cast<const std::byte*>(data) + kMiddleHighIronSightsOffset) != 0;
	}

	void* ReadPlayerCharController(const RE::PlayerCharacter* player) noexcept
	{
		const auto* data = MiddleHigh(player);
		return data ? data->charController.get() : nullptr;
	}

	WeaponPostureProbe ProbePlayerWeaponPosture(
		const RE::PlayerCharacter* player,
		std::uint8_t               weaponState,
		bool                       nativeAiming) noexcept
	{
		WeaponPostureProbe out{};
		if (!player || weaponState == 0u) {
			return out;
		}
		const auto* holder = static_cast<const RE::IAnimationGraphManagerHolder*>(player);
		if (!holder) {
			return out;
		}
		const auto& vars = PostureVarNames();
		Animation::WeaponLoweredInput posture{};
		posture.weaponState = weaponState;
		std::int32_t iv = 0;
		bool bv = false;
		if (nativeAiming ||
		    (holder->GetGraphVariableImplInt(vars.isSighted, iv) && iv != 0) ||
		    (holder->GetGraphVariableImplInt(vars.sightedRequested, iv) && iv != 0)) {
			posture.isSighted = true;
			out.combatGraphBusy = true;
		}
		if ((holder->GetGraphVariableImplBool(vars.isReloading, bv) && bv) ||
		    (holder->GetGraphVariableImplBool(vars.isEquipping, bv) && bv) ||
		    (holder->GetGraphVariableImplInt(vars.attackState, iv) && iv != 0) ||
		    (holder->GetGraphVariableImplInt(vars.isBlindFiring, iv) && iv != 0)) {
			out.combatGraphBusy = true;
		}
		if (!out.combatGraphBusy) {
			if ((holder->GetGraphVariableImplInt(vars.isGunDown, iv) && iv > 0) ||
			    (holder->GetGraphVariableImplInt(vars.syncGunDown, iv) && iv > 0)) {
				posture.isGunDown = true;
			}
			if (holder->GetGraphVariableImplInt(vars.syncRelaxedReadyAlert, iv)) {
				posture.hasRelaxedReadyAlert = true;
				posture.relaxedReadyAlert = iv;
			}
			out.isWeaponLowered = Animation::IsWeaponLoweredPosture(posture);
		}
		return out;
	}

	bool IsInThirdPersonCameraNow() noexcept
	{
		const auto* cam = RE::PlayerCamera::GetSingleton();
		return cam && cam->QCameraEquals(RE::CameraState::kThirdPerson);
	}

	bool IsPlayerHolstered(const RE::PlayerCharacter* player, const Input::Snapshot& input) noexcept
	{
		if (!player) return false;
		const std::uint8_t weaponState = State::WeaponState(*player);
		return weaponState == 0 && !input.IsHeld(Input::Action::kDraw);
	}

	bool ProbeHandScannerOpenMainThread() noexcept
	{
		if (auto* ui = RE::UI::GetSingleton()) {
			static const auto* const monocleMenu = new RE::BSFixedString("MonocleMenu");
			if (ui->IsMenuOpen(*monocleMenu)) {
				return true;
			}
		}
		const auto* controls = RE::ControlMap::GetSingleton();
		if (!controls) return false;
		const auto active = controls->GetActiveInputContexts();
		return active.size() <= 64u && std::ranges::contains(active, RE::UserEvents::INPUT_CONTEXT_ID::kMonocle,
			&RE::ControlMap::ActiveInputContext::inputContextID);
	}

	float ReadPlayerSpeedMultScale(RE::PlayerCharacter* player) noexcept
	{
		if (!player) {
			return 1.0f;
		}
		const auto* avs = RE::ActorValue::GetSingleton();
		if (!avs || !avs->speedMult) {
			return 1.0f;
		}
		auto& avOwner = static_cast<RE::ActorValueOwner&>(static_cast<RE::TESObjectREFR&>(*player));
		const float cur = avOwner.GetActorValue(*avs->speedMult);
		const float base = avOwner.GetBaseActorValue(*avs->speedMult);
		return NormalizeSpeedMult(cur, base);
	}

	bool ShouldYieldFacing(bool seated, bool scanner, const OsfPlaybackDecision& scene) noexcept
	{
		return FacingHandoff{
			.seated = seated,
			.scanner = scanner,
			.blocksLocomotion = scene.blocksLocomotion,
			.interaction = Runtime().interactionFacingBlocked.load(std::memory_order_relaxed),
			.movementLease = (API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_YieldMovement) != 0u,
		}.Blocked();
	}

	bool IsExternalMovementYielded() noexcept
	{
		if ((API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_YieldMovement) != 0u) {
			return true;
		}
		return Audio::Footsteps::IsGravDashActive() || Audio::Footsteps::IsExternalGlideActive();
	}

	bool IsExternal3DTraversalActive() noexcept
	{
		if (Runtime().osfMovementLocked.load(std::memory_order_relaxed)) {
			return false;
		}
		const auto extDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
		return extDrive.active &&
		       ((extDrive.flags & (kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ)) != 0u);
	}

	bool IsExternalTraversalOwned() noexcept
	{
		if (Runtime().osfMovementLocked.load(std::memory_order_relaxed)) {
			return false;
		}
		auto& bus = API::CharacterBus::GetSingleton();
		if (bus.QueryActiveMovementDrive().active) {
			return true;
		}
		return (bus.ActiveLeaseMask() & kOSFLease_YieldFullBodyPose) != 0u;
	}

	void SelectSettingsLocked(bool paused)
	{
		auto& rt = Runtime();
		const auto& config = Config::RuntimeConfig::GetSingleton();
		if (paused || config.Current(rt.settings.Active())) return;
		const auto latest = config.Latest();
		std::scoped_lock lock{ rt.motionLock };
		const bool braking = rt.inReversalBrake.load() || rt.inReversalPivot.load() ||
			(rt.motion.braking && rt.smoothValid.load());
		if (!rt.settings.Select(latest, paused, braking)) return;
		// Keep the last valid command and its prediction parameters paired until the next filter tick.
		if (!rt.motion.hasVelocity || !latest->profile.enabled || !latest->profile.enableMotionMatching ||
			!rt.smoothValid.load() || latest->profile.enableDirectional != rt.motion.settings->profile.enableDirectional) {
			rt.motion = { .settings = latest };
			rt.lastFilterQpc = 0;
			rt.hasStopHeading.store(false);
		}
	}

	void ClearPlayerCharCtrl3DVelFlag(RE::PlayerCharacter* player) noexcept
	{
		if (auto* ctrl = static_cast<std::byte*>(ReadPlayerCharController(player))) {
			ctrl[kCharCtrlUseFull3DVelOffset] = std::byte{};
		}
	}

	void DisarmThirdPersonOwnership(void* tpState) noexcept
	{
		auto& rt = Runtime();
		if (rt.extDrive3DActive.load(std::memory_order_acquire) &&
		    !API::CharacterBus::GetSingleton().QueryActiveMovementDrive().active) {
			if (rt.extDrive3DActive.exchange(false, std::memory_order_acq_rel)) {
				rt.extDriveLeftGround.store(false, std::memory_order_relaxed);
				ClearPlayerCharCtrl3DVelFlag(RE::PlayerCharacter::GetSingleton());
			}
		}
		rt.active.store(false, std::memory_order_relaxed);
		rt.loweredWeapon360Active.store(false, std::memory_order_relaxed);
		rt.combatSmoothActive.store(false, std::memory_order_relaxed);
		rt.combatAimCatchUpActive.store(false, std::memory_order_relaxed);
		rt.combatSnapAlignActive.store(false, std::memory_order_relaxed);
		rt.powerTargetAimActive.store(false, std::memory_order_relaxed);
		rt.slideHeadingLock.store(false, std::memory_order_relaxed);
		rt.inReversalBrake.store(false, std::memory_order_relaxed);
		rt.inReversalPivot.store(false, std::memory_order_relaxed);
		rt.committedTurnSign.store(0.0f, std::memory_order_relaxed);
		rt.activeTurnSign.store(0.0f, std::memory_order_relaxed);
		rt.smoothValid.store(false, std::memory_order_relaxed);
		rt.walkMode.store(false, std::memory_order_relaxed);
		rt.sprinting.store(false, std::memory_order_relaxed);
		rt.desiredTargetSpeed.store(-1.0f, std::memory_order_relaxed);
		rt.hasCamWorldYaw.store(false, std::memory_order_relaxed);
		rt.hasCamWorldPitch.store(false, std::memory_order_relaxed);
		rt.cameraFreeOrbiting.store(false, std::memory_order_relaxed);

		{
			std::scoped_lock rml{ rt.rmLock };
			rt.rmSlot.drive = {};
			rt.rmSlot.qpc = 0;
		}

		std::scoped_lock l{ rt.stateLock };
		rt.math.Reset();
		rt.gaitResolver.Reset();
		rt.lowered360Ctrl.Reset();

		const bool hadOurOwnership = rt.wasScreenSpaceApplied || rt.was360ActiveIn3P;
		if (rt.wasScreenSpaceApplied) {
			ScreenSpaceSetting().SetBool(false);
			rt.wasScreenSpaceApplied = false;
		}
		if (hadOurOwnership && State::IsThirdPersonState(tpState)) {
			auto& third = *static_cast<RE::ThirdPersonState*>(tpState);
			auto tpFreeRot = ReadThirdPersonFreeRot(third);
			DisarmScreenSpaceFreeRotation(tpFreeRot);
			WriteThirdPersonFreeRot(third, tpFreeRot);
		}
		rt.was360ActiveIn3P = false;
		rt.wasSmoothDriving = false;
		rt.thirdPersonStateDirty.store(false, std::memory_order_release);
	}
}
