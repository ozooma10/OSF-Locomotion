#include "Movement/DirectionalController.h"

#include "Audio/FootstepAudioBridge.h"
#include "Input/InputObserver.h"
#include "Math/LocomotionMath.h"
#include "Movement/DirectionalState.h"
#include "RE/P/ThirdPersonState.h"
#include "State/ActorState.h"
#include "State/EngineBindings.h"
#include "State/HookInstall.h"
#include "State/InterOp.h"

#include <Windows.h>
#ifdef ERROR
#undef ERROR
#endif

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Movement
{
	using namespace DirectionalDetail;

	bool Directional::InstallHooks()
	{
		auto& rt = Runtime();
		rt.applyMoveShouldTurnRetAddr = kApplyMovementId.address() + kApplyMoveShouldTurnReturn;
		rt.actorSyncReturn = kActorSyncId.address() + kActorSyncReturn;

		std::vector<REL::IHook*> hooks;
		hooks.reserve(25);
		CollectHavokTraversalHooks(hooks);
		CollectCameraSteeringHooks(hooks);
		CollectMovementFilterHooks(hooks);

		bool enableByDefault = false;
		{
			std::scoped_lock l{ rt.stateLock };
			SelectSettingsLocked(false);
			const auto& feel = rt.settings.Active()->profile;
			enableByDefault = feel.enabled && feel.enableDirectional;
			// Never enable bUseScreenSpaceMovement:Controls at boot before entering kThirdPerson.
			rt.wasScreenSpaceApplied = false;
		}

		if (!State::InstallMovementHooks(hooks)) return false;
		InstallScreenSpaceEntryHook();

		rt.effectiveDirectionalEnabled.store(enableByDefault, std::memory_order_relaxed);
		if (!enableByDefault) {
			REX::INFO("[Directional] Hooks INSTALLED — 360 directional mode DISABLED by config (master or 360 off; 3D Havok Drive + MantleGuard ACTIVE)");
		} else {
			REX::INFO("[Directional] Hooks INSTALLED — native bUseScreenSpaceMovement:Controls 360 mode + SmoothMover + 3D Havok Drive + MantleGuard ACTIVE");
		}
		return true;
	}

	void Directional::SetRigCompatible(bool compatible) noexcept
	{
		Runtime().rigCompatible.store(compatible, std::memory_order_relaxed);
	}

	bool Directional::IsEnabled() noexcept
	{
		return Runtime().effectiveDirectionalEnabled.load(std::memory_order_relaxed);
	}

	bool Directional::IsLoweredWeapon360Active() noexcept
	{
		return Runtime().loweredWeapon360Active.load(std::memory_order_relaxed);
	}

	bool Directional::IsCombatSnapAlignActive() noexcept
	{
		return Runtime().combatSnapAlignActive.load(std::memory_order_relaxed);
	}

	bool Directional::InReversalBrake() noexcept
	{
		return Runtime().inReversalBrake.load(std::memory_order_relaxed);
	}

	bool Directional::InReversalPivot() noexcept
	{
		return Runtime().inReversalPivot.load(std::memory_order_relaxed);
	}

	float Directional::CommittedTurnSign() noexcept
	{
		return Runtime().committedTurnSign.load(std::memory_order_relaxed);
	}

	float Directional::ActiveTurnSign() noexcept
	{
		return Runtime().activeTurnSign.load(std::memory_order_relaxed);
	}

	bool Directional::IsWalkMode() noexcept
	{
		return Runtime().walkMode.load(std::memory_order_relaxed);
	}

	bool Directional::IsSprinting() noexcept
	{
		return Runtime().sprinting.load(std::memory_order_relaxed);
	}

	float Directional::LiveSpeedScale() noexcept
	{
		return Runtime().liveSpeedScale.load(std::memory_order_relaxed);
	}

	float Directional::DesiredTargetSpeedMps() noexcept
	{
		return Runtime().desiredTargetSpeed.load(std::memory_order_relaxed);
	}

	bool Directional::IsScannerOpen() noexcept
	{
		return Runtime().scannerOpen.load(std::memory_order_relaxed);
	}

	void Directional::SetSmoothMoverAllowed(bool allowed) noexcept
	{
		auto& rt = Runtime();
		rt.smoothMoverAllowed.store(allowed, std::memory_order_relaxed);
		if (!allowed && !rt.combatSmoothAllowed.load(std::memory_order_relaxed)) {
			rt.smoothValid.store(false, std::memory_order_relaxed);
			ClearRootMotionDrive();
		}
	}

	void Directional::SetCombatSmoothMoverAllowed(bool allowed) noexcept
	{
		auto& rt = Runtime();
		rt.combatSmoothAllowed.store(allowed, std::memory_order_relaxed);
		if (!allowed && !rt.smoothMoverAllowed.load(std::memory_order_relaxed)) {
			rt.smoothValid.store(false, std::memory_order_relaxed);
			ClearRootMotionDrive();
		}
	}

	void Directional::SetNativeMovementOverride(bool overrideNative) noexcept
	{
		auto& rt = Runtime();
		rt.nativeMovementOverride.store(overrideNative, std::memory_order_relaxed);
		if (overrideNative) {
			rt.smoothValid.store(false, std::memory_order_relaxed);
			ClearRootMotionDrive();
		}
	}

	void Directional::SetSneaking(bool sneaking) noexcept
	{
		Runtime().sneaking.store(sneaking, std::memory_order_relaxed);
	}

	void Directional::SetPowerTargetAimActive(bool active) noexcept
	{
		Runtime().powerTargetAimActive.store(active, std::memory_order_relaxed);
	}

	void Directional::SetSlideHeadingLock(bool active) noexcept
	{
		Runtime().slideHeadingLock.store(active, std::memory_order_relaxed);
	}

	void Directional::SetInteractionFacingBlocked(bool blocked) noexcept
	{
		auto& rt = Runtime();
		rt.interactionFacingBlocked.store(blocked, std::memory_order_relaxed);
		if (blocked) {
			rt.active.store(false, std::memory_order_relaxed);
			rt.combatAimCatchUpActive.store(false, std::memory_order_relaxed);
			rt.combatSnapAlignActive.store(false, std::memory_order_relaxed);
		}
	}

	void Directional::SetLoweredWeapon360Blocked(bool blocked) noexcept
	{
		Runtime().lowered360Blocked.store(blocked, std::memory_order_relaxed);
	}

	void Directional::UpdateCapsuleVelocity(float velX, float velY) noexcept
	{
		auto& rt = Runtime();
		rt.velX.store(velX, std::memory_order_relaxed);
		rt.velY.store(velY, std::memory_order_relaxed);
	}

	void Directional::EndSettingsCompose(const Config::SettingsSnapshot& settings, bool busy) noexcept
	{
		auto& rt = Runtime();
		std::scoped_lock lock{ rt.motionLock };
		rt.settings.EndCompose(settings, busy);
	}

	void Directional::ResetSettingsPose() noexcept
	{
		auto& rt = Runtime();
		std::scoped_lock lock{ rt.motionLock };
		rt.settings.Reset();
	}

	Directional::AuthoritativeMotionSample Directional::ReadAuthoritativeMotion() noexcept
	{
		auto& rt = Runtime();
		AuthoritativeMotionSample out{};
		double invFreq = rt.qpcInvFreqAtomic.load(std::memory_order_relaxed);
		if (invFreq <= 0.0) {
			LARGE_INTEGER freq{};
			QueryPerformanceFrequency(&freq);
			invFreq = (freq.QuadPart > 0) ? (1.0 / static_cast<double>(freq.QuadPart)) : 0.0;
			if (invFreq > 0.0) {
				rt.qpcInvFreqAtomic.store(invFreq, std::memory_order_relaxed);
			}
		}
		std::int64_t lastQpc;
		Config::SettingsSnapshot active;
		{
			std::scoped_lock lock{ rt.motionLock };
			active = rt.settings.Active();
			lastQpc = rt.lastFilterQpc;
			out = rt.motion;
		}
		if (lastQpc == 0 || invFreq <= 0.0) {
			return { .settings = active };
		}
		LARGE_INTEGER nowQpc{};
		QueryPerformanceCounter(&nowQpc);
		const double ageSec = static_cast<double>(nowQpc.QuadPart - lastQpc) * invFreq;
		if (ageSec < -0.005 || ageSec > 0.065) {
			return { .settings = active };
		}
		if (!rt.smoothValid.load(std::memory_order_relaxed) || rt.nativeMovementOverride.load(std::memory_order_relaxed)) {
			out.hasVelocity = false;
			out.hasMoverState = false;
		}
		return out;
	}

	void Directional::UpdateRootMotionDrive(
		RootMotionMode mode,
		float          speedMps,
		bool           postApex,
		float          yawRateCw,
		bool           hasYawRate,
		float          stopHeadingRad) noexcept
	{
		if (mode == RootMotionMode::kNone || !std::isfinite(speedMps) || !std::isfinite(stopHeadingRad)) {
			ClearRootMotionDrive();
			return;
		}
		LARGE_INTEGER nowQpc{};
		QueryPerformanceCounter(&nowQpc);
		RootMotionSlot next{};
		next.drive.mode = mode;
		next.drive.speedMps = std::clamp(speedMps, 0.0f, 10.0f);
		next.drive.postApex = postApex;
		next.drive.yawRateCw = std::isfinite(yawRateCw) ? std::clamp(yawRateCw, -12.0f, 12.0f) : 0.0f;
		next.drive.hasYawRate = hasYawRate && std::isfinite(yawRateCw);
		next.drive.stopHeadingRad = stopHeadingRad;
		next.qpc = nowQpc.QuadPart;
		auto& rt = Runtime();
		std::scoped_lock rml{ rt.rmLock };
		rt.rmSlot = next;
	}

	void Directional::ClearRootMotionDrive() noexcept
	{
		auto& rt = Runtime();
		std::scoped_lock rml{ rt.rmLock };
		rt.hasStopHeading.store(false, std::memory_order_release);
		rt.rmSlot.drive = {};
		rt.rmSlot.qpc = 0;
	}

	bool Directional::TryGetCameraWorldYaw(float& outYawRad) noexcept
	{
		auto& rt = Runtime();
		if (!rt.hasCamWorldYaw.load(std::memory_order_acquire)) {
			return false;
		}
		outYawRad = rt.camWorldYaw.load(std::memory_order_relaxed);
		return true;
	}

	bool Directional::TryGetCameraWorldPitch(float& outPitchRad) noexcept
	{
		auto& rt = Runtime();
		if (!rt.hasCamWorldPitch.load(std::memory_order_relaxed)) {
			return false;
		}
		outPitchRad = rt.camWorldPitch.load(std::memory_order_relaxed);
		return true;
	}

	bool Directional::IsCameraFreeOrbiting() noexcept
	{
		return Runtime().cameraFreeOrbiting.load(std::memory_order_relaxed);
	}

	void Directional::SyncMenuAndCameraState() noexcept
	{
		auto& rt = Runtime();
		const bool scannerOpen = ProbeHandScannerOpenMainThread();
		rt.scannerOpen.store(scannerOpen, std::memory_order_relaxed);

		auto* cam = RE::PlayerCamera::GetSingleton();
		const bool inThirdPerson = cam && cam->QCameraEquals(RE::CameraState::kThirdPerson);
		if (!inThirdPerson) {
			const bool needsDisarm =
				rt.thirdPersonStateDirty.load(std::memory_order_acquire) ||
				rt.active.load(std::memory_order_relaxed) ||
				rt.loweredWeapon360Active.load(std::memory_order_relaxed) ||
				rt.combatSmoothActive.load(std::memory_order_relaxed) ||
				rt.combatAimCatchUpActive.load(std::memory_order_relaxed);
			if (needsDisarm) {
				void* tpState = cam ? cam->cameraStates[RE::CameraState::kThirdPerson] : nullptr;
				DisarmThirdPersonOwnership(tpState);
			}
			return;
		}

		// UI::PerformInputProcessing runs before PlayerCamera::Update; release free orbit
		// on combat input here so SetFreeRotationMode sees the updated state in the same tick.
		if (!rt.loweredWeapon360Active.load(std::memory_order_relaxed)) {
			return;
		}

		auto* player = RE::PlayerCharacter::GetSingleton();
		if (!player) {
			return;
		}
		const bool isSittingOrSleeping = State::IsSittingOrSleeping(*player);
		const std::uint8_t weaponState = State::WeaponState(*player);
		if (weaponState == 0u) {
			return;
		}

		const auto input = Input::ReadSnapshot();
		const bool paused = (RE::Main::GetSingleton() && RE::Main::GetSingleton()->isGameMenuPaused);
		const auto osfQuery = State::InterOp::QueryOSFPlaybackOn(player);
		const auto osfDecision = EvaluateOsfPlayback(
			osfQuery.flags, osfQuery.hasDetailedFlags, osfQuery.legacyPlaying);
		const auto nowNs = Math::NowSteadyNs();
		const double nowSec = static_cast<double>(nowNs) * 1e-9;
		const bool recentCombatInput =
			input.lastCombatInputNs != 0ull &&
			nowNs >= input.lastCombatInputNs &&
			(nowNs - input.lastCombatInputNs) <= 150'000'000ull;
		void* tpState = cam ? cam->cameraStates[RE::CameraState::kThirdPerson] : nullptr;
		const bool tpValid = State::IsThirdPersonState(tpState);
		const bool preIsAiming =
			(tpValid && (*reinterpret_cast<const std::uint8_t*>(reinterpret_cast<const std::byte*>(tpState) + kTpIsAimingOffset) != 0u)) ||
			ProbePlayerNativeAiming(player);
		const auto weaponPosture = ProbePlayerWeaponPosture(player, weaponState, preIsAiming);

		LoweredWeapon360Controller::Output out{};
		bool snappedOut = false;
		bool masterEnabled = false;
		bool enabledNow = false;
		const bool facingBlocked = ShouldYieldFacing(isSittingOrSleeping, scannerOpen, osfDecision);
		bool motionMatchingEnabled = false;
		bool combatLocomotionEnabled = false;
		float snappedCamWorldYaw = 0.0f;
		bool hasSnappedCamYaw = false;
		bool vanityBlending = false;
		{
			std::scoped_lock l{ rt.stateLock };
			const auto& feel = rt.settings.Active()->profile;
			masterEnabled = rt.settings.CanDrive(State::InterOp::GameplayReady(), rt.rigCompatible.load());
			enabledNow = masterEnabled && feel.enableDirectional;
			motionMatchingEnabled = feel.enableMotionMatching;
			combatLocomotionEnabled = feel.enableCombatLocomotion;
			const bool loweredFeatureEnabled =
				enabledNow &&
				feel.enableLoweredWeapon360 &&
				rt.screenSpaceHookInstalled.load();
			out = rt.lowered360Ctrl.Update({
				.nowSec = nowSec,
				.featureEnabled = loweredFeatureEnabled,
				.inThirdPerson = true,
				.paused = paused,
				.weaponState = weaponState,
				.isWeaponLowered = weaponPosture.isWeaponLowered,
				.isAimingNative = preIsAiming,
				.aimHeld = input.IsHeld(Input::Action::kSecondaryAttack),
				.attackHeld = input.IsHeld(Input::Action::kPrimaryAttack),
				.meleeHeld = input.IsHeld(Input::Action::kMelee),
				.altAttackHeld = input.IsHeld(Input::Action::kAltAttack),
				.recentCombatInput = recentCombatInput,
				.combatEventActive = Audio::Footsteps::IsCombatRaiseEventActive() || weaponPosture.combatGraphBusy,
				.blockedBySpecialState = rt.lowered360Blocked.load(std::memory_order_relaxed),
				.powerTargetAim = Audio::Footsteps::IsPowerTargetAimActive(),
				.isSittingOrSleeping = isSittingOrSleeping,
				.osfBlocksLocomotion = facingBlocked,
			});
			if (!out.active) {
				snappedOut = true;
				if (tpValid) {
					auto* tpBytes = reinterpret_cast<std::byte*>(tpState);
					vanityBlending = (*reinterpret_cast<const float*>(tpBytes + kTpVanityBlendOffset) >= 0.01f);
					if (rt.was360ActiveIn3P) {
						auto& third = *static_cast<RE::ThirdPersonState*>(tpState);
						auto tpFreeRot = ReadThirdPersonFreeRot(third);
						DisarmScreenSpaceFreeRotation(tpFreeRot);
						WriteThirdPersonFreeRot(third, tpFreeRot);
						snappedCamWorldYaw = tpFreeRot.ResolveWorldYaw();
						hasSnappedCamYaw = true;
						rt.math.Reset();
					}
				}
				rt.was360ActiveIn3P = false;
			}
		}
		if (snappedOut) {
			const bool combatSmoothNow =
				masterEnabled && motionMatchingEnabled && combatLocomotionEnabled && !paused &&
				!facingBlocked && rt.combatSmoothAllowed.load(std::memory_order_relaxed);
			const bool aimCatchUpNow =
				masterEnabled && !paused && !facingBlocked && !vanityBlending &&
				(preIsAiming || weaponState == 2u || out.combatRaiseHeld || out.combatSnapAlignActive) &&
				CanCorrectCombatAim(enabledNow, motionMatchingEnabled, combatLocomotionEnabled);
			if (hasSnappedCamYaw) {
				rt.camWorldYaw.store(snappedCamWorldYaw, std::memory_order_relaxed);
				rt.hasCamWorldYaw.store(true, std::memory_order_release);
			}
			rt.loweredWeapon360Active.store(false, std::memory_order_relaxed);
			rt.active.store(false, std::memory_order_relaxed);
			rt.cameraFreeOrbiting.store(vanityBlending, std::memory_order_relaxed);
			rt.combatSmoothActive.store(combatSmoothNow, std::memory_order_relaxed);
			rt.combatAimCatchUpActive.store(aimCatchUpNow, std::memory_order_relaxed);
			rt.combatSnapAlignActive.store(aimCatchUpNow && out.combatSnapAlignActive, std::memory_order_relaxed);
			rt.inReversalBrake.store(false, std::memory_order_relaxed);
			rt.inReversalPivot.store(false, std::memory_order_relaxed);
			rt.committedTurnSign.store(0.0f, std::memory_order_relaxed);
			rt.activeTurnSign.store(0.0f, std::memory_order_relaxed);
		}
	}

	Directional::HavokContactSnapshot Directional::ReadPlayerHavokContact() noexcept
	{
		HavokContactSnapshot out{};
		const auto* player = RE::PlayerCharacter::GetSingleton();
		const auto* ctrl = ReadPlayerCharController(player);
		if (!ctrl) {
			return out;
		}
		const auto* ctrlBytes = reinterpret_cast<const std::byte*>(ctrl);
		out.valid = true;
		out.wallContact = (*reinterpret_cast<const std::uint8_t*>(ctrlBytes + kCharCtrlWallContactOffset) != 0u);
		const float rad = *reinterpret_cast<const float*>(ctrlBytes + kCharCtrlRadiusOffset);
		out.capsuleRadiusM = (std::isfinite(rad) && rad >= 0.12f && rad <= 0.75f) ? rad : 0.35f;
		const auto* wn = reinterpret_cast<const float*>(ctrlBytes + kCharCtrlWallNormalOffset);
		if (std::isfinite(wn[0]) && std::isfinite(wn[1]) && std::isfinite(wn[2])) {
			const float lenSq = wn[0] * wn[0] + wn[1] * wn[1] + wn[2] * wn[2];
			if (lenSq > 1e-4f && lenSq < 4.0f) {
				const float invLen = 1.0f / std::sqrt(lenSq);
				out.wallNormal[0] = wn[0] * invLen;
				out.wallNormal[1] = wn[1] * invLen;
				out.wallNormal[2] = wn[2] * invLen;
			}
		}
		return out;
	}

	void Directional::OnWorldReset()
	{
		auto& rt = Runtime();
		{
			std::scoped_lock rml{ rt.rmLock };
			rt.rmSlot = {};
		}
		std::scoped_lock l{ rt.stateLock };
		if (rt.wasScreenSpaceApplied) {
			ScreenSpaceSetting().SetBool(false);
			rt.wasScreenSpaceApplied = false;
		}
		rt.math.Reset();
		rt.gaitResolver.Reset();
		rt.smoothMover.Reset();
		rt.pendingGroundSync.store(0, std::memory_order_release);
		rt.groundController = 0;
		rt.groundPosition.Reset();
		rt.lowered360Ctrl.Reset();
		rt.was360ActiveIn3P = false;
		rt.wasSmoothDriving = false;
		rt.thirdPersonStateDirty.store(false, std::memory_order_release);
		rt.rigCompatible.store(false, std::memory_order_relaxed);
		rt.active.store(false, std::memory_order_relaxed);
		rt.loweredWeapon360Active.store(false, std::memory_order_relaxed);
		rt.lowered360Blocked.store(false, std::memory_order_relaxed);
		rt.interactionFacingBlocked.store(false, std::memory_order_relaxed);
		rt.combatSmoothActive.store(false, std::memory_order_relaxed);
		rt.combatAimCatchUpActive.store(false, std::memory_order_relaxed);
		rt.combatSnapAlignActive.store(false, std::memory_order_relaxed);
		rt.scannerOpen.store(false, std::memory_order_relaxed);
		rt.osfMovementLocked.store(false, std::memory_order_relaxed);
		rt.nativeMovementOverride.store(false, std::memory_order_relaxed);
		rt.smoothMoverAllowed.store(false, std::memory_order_relaxed);
		rt.combatSmoothAllowed.store(false, std::memory_order_relaxed);
		rt.smoothValid.store(false, std::memory_order_relaxed);
		rt.walkMode.store(false, std::memory_order_relaxed);
		rt.sprinting.store(false, std::memory_order_relaxed);
		rt.sneaking.store(false, std::memory_order_relaxed);
		rt.powerTargetAimActive.store(false, std::memory_order_relaxed);
		rt.slideHeadingLock.store(false, std::memory_order_relaxed);
		rt.inReversalBrake.store(false, std::memory_order_relaxed);
		rt.inReversalPivot.store(false, std::memory_order_relaxed);
		rt.committedTurnSign.store(0.0f, std::memory_order_relaxed);
		rt.activeTurnSign.store(0.0f, std::memory_order_relaxed);
		rt.liveSpeedScale.store(1.0f, std::memory_order_relaxed);
		rt.groundMovementLocked.store(false, std::memory_order_relaxed);
		rt.desiredTargetSpeed.store(-1.0f, std::memory_order_relaxed);
		rt.velX.store(0.0f, std::memory_order_relaxed);
		rt.velY.store(0.0f, std::memory_order_relaxed);
		rt.cmdVelX.store(0.0f, std::memory_order_relaxed);
		rt.cmdVelY.store(0.0f, std::memory_order_relaxed);
		ResetSettingsPose();
		PublishMotion(0, 0.0f);
		rt.hasCamWorldYaw.store(false, std::memory_order_relaxed);
		rt.hasCamWorldPitch.store(false, std::memory_order_relaxed);
		rt.cameraFreeOrbiting.store(false, std::memory_order_relaxed);
		rt.extDrive3DActive.store(false, std::memory_order_relaxed);
		rt.extDriveLeftGround.store(false, std::memory_order_relaxed);
		rt.lastExtDriveActiveNs.store(0, std::memory_order_relaxed);
	}
}
