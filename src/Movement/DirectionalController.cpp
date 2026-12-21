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
#include <optional>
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
			const auto settings = rt.movement.Settings();
			const auto& feel = settings->profile;
			enableByDefault = feel.enabled && feel.enableDirectional;
			// Never enable bUseScreenSpaceMovement:Controls at boot before entering kThirdPerson.
			rt.wasScreenSpaceApplied = false;
		}

		if (!State::InstallMovementHooks(hooks)) return false;
		InstallScreenSpaceEntryHook();

		rt.movement.Update([&](SteeringState&, CameraState& camera) { camera.directionalEnabled = enableByDefault; });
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

	void Directional::PublishControlState(const MovementControlState& state) noexcept
	{
		auto& rt = Runtime();
		rt.rigCompatible.store(state.rigCompatible, std::memory_order_relaxed);
		rt.sneaking.store(state.sneaking, std::memory_order_relaxed);
		rt.smoothMoverAllowed.store(state.smoothMoverAllowed, std::memory_order_relaxed);
		rt.combatSmoothAllowed.store(state.combatSmoothAllowed, std::memory_order_relaxed);
		rt.nativeMovementOverride.store(state.nativeMovementOverride, std::memory_order_relaxed);
		rt.powerTargetAimActive.store(state.powerTargetAimActive, std::memory_order_relaxed);
		rt.lowered360Blocked.store(state.loweredWeapon360Blocked, std::memory_order_relaxed);
		rt.interactionFacingBlocked.store(state.interactionFacingBlocked, std::memory_order_relaxed);
		rt.slideHeadingLock.store(state.slideHeadingLock, std::memory_order_relaxed);
		if (state.interactionFacingBlocked) {
			rt.active.store(false, std::memory_order_relaxed);
			rt.combatAimCatchUpActive.store(false, std::memory_order_relaxed);
			rt.movement.Update([](SteeringState&, CameraState& camera) { camera.combatSnapAlign = false; });
		}
		if (state.nativeMovementOverride || (!state.smoothMoverAllowed && !state.combatSmoothAllowed)) {
			rt.movement.StopSmoothing();
			ClearRootMotionDrive();
		}
	}

	void Directional::SetSneaking(bool sneaking) noexcept
	{
		Runtime().sneaking.store(sneaking, std::memory_order_relaxed);
	}

	void Directional::UpdateCapsuleVelocity(float velX, float velY) noexcept
	{
		auto& rt = Runtime();
		rt.velX.store(velX, std::memory_order_relaxed);
		rt.velY.store(velY, std::memory_order_relaxed);
	}

	void Directional::EndSettingsCompose(const Config::SettingsSnapshot& settings, bool busy) noexcept
	{
		Runtime().movement.EndCompose(settings, busy);
	}

	void Directional::ResetSettingsPose() noexcept
	{
		Runtime().movement.ResetPose();
	}

	MovementFrame Directional::ReadMovement() noexcept
	{
		auto& rt = Runtime();
		return rt.movement.Read(rt.nativeMovementOverride.load(std::memory_order_relaxed));
	}

	void Directional::UpdateRootMotionDrive(const RootMotionDrive& drive) noexcept
	{
		if (drive.mode == RootMotionMode::kNone || !std::isfinite(drive.speedMps) || !std::isfinite(drive.stopHeadingRad)) {
			ClearRootMotionDrive();
			return;
		}
		LARGE_INTEGER nowQpc{};
		QueryPerformanceCounter(&nowQpc);
		RootMotionSlot next{};
		next.drive = drive;
		next.drive.speedMps = std::clamp(drive.speedMps, 0.0f, 10.0f);
		next.drive.yawRateCw = std::isfinite(drive.yawRateCw) ? std::clamp(drive.yawRateCw, -12.0f, 12.0f) : 0.0f;
		next.drive.hasYawRate = drive.hasYawRate && std::isfinite(drive.yawRateCw);
		next.qpc = nowQpc.QuadPart;
		auto& rt = Runtime();
		std::scoped_lock rml{ rt.rmLock };
		rt.rmSlot = next;
	}

	void Directional::ClearRootMotionDrive() noexcept
	{
		auto& rt = Runtime();
		std::scoped_lock rml{ rt.rmLock };
		rt.movement.ClearStopHeading();
		rt.rmSlot.drive = {};
		rt.rmSlot.qpc = 0;
	}

	void Directional::SyncMenuAndCameraState() noexcept
	{
		auto& rt = Runtime();
		const bool scannerOpen = ProbeHandScannerOpenMainThread();

		auto* cam = RE::PlayerCamera::GetSingleton();
		const bool inThirdPerson = cam && cam->QCameraEquals(RE::CameraState::kThirdPerson);
		bool lowered360 = false;
		rt.movement.Update([&](SteeringState&, CameraState& camera) {
			camera.scannerOpen = scannerOpen;
			lowered360 = camera.loweredWeapon360;
		});
		if (!inThirdPerson) {
			const bool needsDisarm =
				rt.thirdPersonStateDirty.load(std::memory_order_acquire) ||
				rt.active.load(std::memory_order_relaxed) ||
				lowered360 ||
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
		if (!lowered360) {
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
		std::optional<float> snappedCamWorldYaw;
		bool vanityBlending = false;
		{
			std::scoped_lock l{ rt.stateLock };
			const auto settings = rt.movement.Settings();
			const auto& feel = settings->profile;
			masterEnabled = rt.movement.CanDrive(State::InterOp::GameplayReady(), rt.rigCompatible.load());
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
			rt.active.store(false, std::memory_order_relaxed);
			rt.combatSmoothActive.store(combatSmoothNow, std::memory_order_relaxed);
			rt.combatAimCatchUpActive.store(aimCatchUpNow, std::memory_order_relaxed);
			rt.movement.Update([&](SteeringState& steering, CameraState& camera) {
				steering.EndTurn();
				camera.loweredWeapon360 = false;
				camera.freeOrbiting = vanityBlending;
				camera.combatSnapAlign = aimCatchUpNow && out.combatSnapAlignActive;
				if (snappedCamWorldYaw) {
					camera.worldYaw = snappedCamWorldYaw;
				}
			});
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
		rt.lowered360Blocked.store(false, std::memory_order_relaxed);
		rt.interactionFacingBlocked.store(false, std::memory_order_relaxed);
		rt.combatSmoothActive.store(false, std::memory_order_relaxed);
		rt.combatAimCatchUpActive.store(false, std::memory_order_relaxed);
		rt.osfMovementLocked.store(false, std::memory_order_relaxed);
		rt.nativeMovementOverride.store(false, std::memory_order_relaxed);
		rt.smoothMoverAllowed.store(false, std::memory_order_relaxed);
		rt.combatSmoothAllowed.store(false, std::memory_order_relaxed);
		rt.sneaking.store(false, std::memory_order_relaxed);
		rt.powerTargetAimActive.store(false, std::memory_order_relaxed);
		rt.slideHeadingLock.store(false, std::memory_order_relaxed);
		rt.groundMovementLocked.store(false, std::memory_order_relaxed);
		rt.velX.store(0.0f, std::memory_order_relaxed);
		rt.velY.store(0.0f, std::memory_order_relaxed);
		rt.cmdVelX.store(0.0f, std::memory_order_relaxed);
		rt.cmdVelY.store(0.0f, std::memory_order_relaxed);
		rt.movement.OnWorldReset();
		rt.extDrive3DActive.store(false, std::memory_order_relaxed);
		rt.extDriveLeftGround.store(false, std::memory_order_relaxed);
		rt.lastExtDriveActiveNs.store(0, std::memory_order_relaxed);
	}
}
