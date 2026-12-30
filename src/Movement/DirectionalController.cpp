#include "Movement/DirectionalController.h"

#include "API/CharacterBus.h"
#include "Audio/FootstepAudioBridge.h"
#include "Input/InputObserver.h"
#include "Math/LocomotionMath.h"
#include "Movement/DirectionalState.h"
#include "RE/P/ThirdPersonState.h"
#include "State/ActorState.h"
#include "State/EngineBindings.h"
#include "State/HookInstall.h"
#include "State/InterOp.h"
#include "Telemetry/PlayerStateProbe.h"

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

		if (!State::InstallMovementHooks(hooks, InstallCameraEntries)) return false;
		REX::INFO("[Directional] Hooks INSTALLED");
		return true;
	}

	void Directional::InstallLateHooks()
	{
		if (!InstallCommitMovementHook()) {
			REX::WARN("[Directional] Landings and hard stops keep Starfield's movement");
		}
	}

	void Directional::Start()
	{
		auto& rt = Runtime();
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

		rt.movement.Update([&](SteeringState&, CameraState& camera) { camera.directionalEnabled = enableByDefault; });
		if (!enableByDefault) {
			REX::INFO("[Directional] 360 directional mode DISABLED by config (master or 360 off; 3D Havok Drive + MantleGuard ACTIVE)");
		} else {
			REX::INFO("[Directional] Native bUseScreenSpaceMovement:Controls 360 mode + SmoothMover + 3D Havok Drive + MantleGuard ACTIVE");
		}
	}

	void Directional::PublishAnimation(const AnimationFeedback& feedback) noexcept
	{
		auto& rt = Runtime();
		const bool hasRootMotion = rt.animation.Publish(feedback);
		if (feedback.facingBlockers != 0u) {
			rt.active.store(false, std::memory_order_relaxed);
			rt.combatAimCatchUpActive.store(false, std::memory_order_relaxed);
			rt.movement.Update([](SteeringState&, CameraState& camera) { camera.combatSnapAlign = false; });
		}
		if (!feedback.AllowsSmoothing()) {
			rt.movement.StopSmoothing();
		} else if (!hasRootMotion) {
			rt.movement.ClearStopHeading();
		}
	}

	void Directional::SetSneaking(bool sneaking) noexcept
	{
		Runtime().sneaking.store(sneaking, std::memory_order_relaxed);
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
		return rt.movement.Read(rt.animation.Read().nativeMovementOverride);
	}

	void Directional::SyncMenuAndCameraState() noexcept
	{
		auto& rt = Runtime();
		const auto nowNs = Math::NowSteadyNs();
		const bool scannerOpen = ProbeHandScannerOpenMainThread(nowNs);

		auto* cam = RE::PlayerCamera::GetSingleton();
		const bool inThirdPerson = cam && cam->QCameraEquals(RE::CameraState::kThirdPerson);
		const bool inFirstPerson = cam && cam->IsInFirstPerson();
		const bool inPCTransition = cam && cam->QCameraEquals(RE::CameraState::kPCTransition);
		const bool paused = (RE::Main::GetSingleton() && RE::Main::GetSingleton()->isGameMenuPaused);
		auto* const player = RE::PlayerCharacter::GetSingleton();
		const bool starfieldShowsBody = inFirstPerson && player && ProbeSeatedBodyShownMainThread(*player);
		bool lowered360 = false;
		rt.movement.Update([&](SteeringState&, CameraState& camera) {
			camera.scannerOpen = scannerOpen;
			camera.starfieldShowsBody = starfieldShowsBody;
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

			bool canDriveFP = false;
			bool loweredFeatureEnabled = false;
			{
				std::scoped_lock l{ rt.stateLock };
				SelectSettingsLocked(paused);
				const auto settings = rt.movement.Settings();
				canDriveFP = rt.movement.CanDriveFirstPerson(State::InterOp::GameplayReady());
				loweredFeatureEnabled = canDriveFP && settings && settings->profile.enableLoweredWeapon360;
			}

			auto& bus = API::CharacterBus::GetSingleton();
			if (player && !paused && rt.extDrive3DActive.load(std::memory_order_acquire)) {
				const auto liveDrive = bus.QueryActiveMovementDrive();
				const bool wants3DNow = liveDrive.active &&
					((liveDrive.flags & (kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ)) != 0u);
				if (!wants3DNow && rt.extDrive3DActive.exchange(false, std::memory_order_acq_rel)) {
					rt.extDriveLeftGround.store(false, std::memory_order_relaxed);
					ClearPlayerCharCtrl3DVelFlag(player);
				}
			}
			const auto leaseMask = bus.ActiveLeaseMask();
			const bool extSuppressSteps =
				((leaseMask & kOSFLease_SuppressVanillaFootsteps) != 0u) ||
				(((leaseMask & kOSFLease_YieldFullBodyPose) != 0u) && bus.QueryActiveMovementDrive().active);
			Audio::Footsteps::SetExternalStepSuppression(extSuppressSteps);

			const auto needsFpDisarm = [&]() noexcept {
				return rt.firstPersonDirty.load(std::memory_order_acquire) ||
				       rt.firstPersonActive.load(std::memory_order_relaxed) ||
				       rt.fpAdaptiveReady.load(std::memory_order_relaxed);
			};

			// The filter may not tick in furniture, so end the command here. Resetting the
			// velocity history also stops the snap to the seat from reading as speed on exit.
			const bool seated = player && State::IsSittingOrSleeping(*player);
			if (paused || !inFirstPerson || !canDriveFP || seated) {
				const bool preserveCarry = !paused && !seated && inPCTransition && canDriveFP;
				if (paused) {
					Audio::Footsteps::PauseSlideAndCover();
				}
				if (needsFpDisarm()) {
					DisarmFirstPersonOwnership(preserveCarry);
				} else if (!preserveCarry) {
					std::scoped_lock l{ rt.stateLock };
					rt.viewCarry.Clear();
					rt.capsuleVel.Reset();
				}
				return;
			}

			const auto input = Input::ReadSnapshot();
			const bool specialBlocked = !player || Telemetry::ProbeFirstPersonSpecialStateBlocked(
				*player, input, rt.sneaking.load(std::memory_order_relaxed), nowNs);
			bool loweredAllowed = false;
			bool engaged = false;
			bool busy = false;
			const std::uint8_t weaponState = player ? State::WeaponState(*player) : std::uint8_t{ 0 };
			if (weaponState != 0u) {
				const bool recentCombatInput =
					input.lastCombatInputNs != 0ull &&
					nowNs >= input.lastCombatInputNs &&
					(nowNs - input.lastCombatInputNs) <= 150'000'000ull;
				engaged = WantsToFight(input, ProbePlayerNativeAiming(player), recentCombatInput);
			}
			if (weaponState != 0u && loweredFeatureEnabled && !specialBlocked) {
				const auto posture = ProbePlayerWeaponPosture(player, weaponState, false, nowNs);
				busy = posture.combatGraphBusy || Audio::Footsteps::IsCombatRaiseEventActive();
				loweredAllowed = !engaged && !busy && posture.isWeaponLowered;
			}
			if (player) {
				std::scoped_lock l{ rt.stateLock };
				const double nowSec = static_cast<double>(nowNs) * 1e-9;
				loweredAllowed |= rt.paceCarry.Update({
					.nowSec = nowSec,
					.weaponState = weaponState,
					.busy = busy,
					.lowered = loweredAllowed,
					.engaged = engaged,
				}) && loweredFeatureEnabled && !specialBlocked;
			}
			rt.fpSpecialStateBlocked.store(specialBlocked, std::memory_order_relaxed);
			rt.fpWeaponLoweredAllowed.store(loweredAllowed, std::memory_order_relaxed);
			rt.fpAdaptiveReady.store(true, std::memory_order_release);
			return;
		}

		if (rt.firstPersonDirty.load(std::memory_order_acquire) ||
		    rt.firstPersonActive.load(std::memory_order_relaxed) ||
		    rt.fpAdaptiveReady.load(std::memory_order_relaxed)) {
			DisarmFirstPersonOwnership(/*preserveCarry=*/!paused);
		}

		// UI::PerformInputProcessing runs before PlayerCamera::Update; release free orbit
		// on combat input here so SetFreeRotationMode sees the updated state in the same tick.
		if (!lowered360) {
			return;
		}

		if (!player) {
			return;
		}
		const bool isSittingOrSleeping = State::IsSittingOrSleeping(*player);
		const std::uint8_t weaponState = State::WeaponState(*player);
		if (weaponState == 0u) {
			return;
		}

		const auto input = Input::ReadSnapshot();
		const auto osfQuery = State::InterOp::QueryOSFPlaybackOn(player);
		const auto osfDecision = EvaluateOsfPlayback(
			osfQuery.flags, osfQuery.hasDetailedFlags, osfQuery.legacyPlaying);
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
		const auto weaponPosture = ProbePlayerWeaponPosture(player, weaponState, preIsAiming, nowNs);
		const bool combatEventNow = Audio::Footsteps::IsCombatRaiseEventActive() || weaponPosture.combatGraphBusy;

		LoweredWeapon360Controller::Output out{};
		bool paceCarryNow = false;
		bool snappedOut = false;
		bool masterEnabled = false;
		bool enabledNow = false;
		const auto animation = rt.animation.Read();
		const auto facing = ReadFacingHandoff(isSittingOrSleeping, animation, osfDecision);
		const bool facingBlocked = facing.Blocked();
		bool motionMatchingEnabled = false;
		bool combatLocomotionEnabled = false;
		std::optional<float> snappedCamWorldYaw;
		bool vanityBlending = false;
		{
			std::scoped_lock l{ rt.stateLock };
			const auto settings = rt.movement.Settings();
			const auto& feel = settings->profile;
			masterEnabled = rt.movement.CanDrive(State::InterOp::GameplayReady(), animation.rigCompatible);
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
				.combatEventActive = combatEventNow,
				.blockedBySpecialState = animation.loweredWeapon360Blocked,
				.powerTargetAim = Audio::Footsteps::IsPowerTargetAimActive(),
				.isSittingOrSleeping = isSittingOrSleeping,
				.osfBlocksLocomotion = facingBlocked,
			});
			paceCarryNow = rt.paceCarry.Update({
				.nowSec = nowSec,
				.weaponState = weaponState,
				.busy = combatEventNow,
				.lowered = out.active,
				.engaged = WantsToFight(input, preIsAiming, recentCombatInput),
			}) && loweredFeatureEnabled;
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
				!facing.BlocksStrafe() && animation.combatSmoothAllowed;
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
				camera.paceCarry = paceCarryNow;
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

	Directional::DriveStatus Directional::ReadDriveStatus() noexcept
	{
		const auto& rt = Runtime();
		return {
			.thirdPerson360 = rt.active.load(std::memory_order_relaxed),
			.firstPerson = rt.firstPersonActive.load(std::memory_order_relaxed),
			.screenSpaceSetting = ScreenSpaceSetting().GetBool(),
		};
	}

	void Directional::OnWorldReset()
	{
		auto& rt = Runtime();
		rt.animation.Reset();
		std::scoped_lock l{ rt.stateLock };
		if (rt.wasScreenSpaceApplied) {
			ScreenSpaceSetting().SetBool(false);
			rt.wasScreenSpaceApplied = false;
		}
		rt.math.Reset();
		rt.gaitResolver.Reset();
		rt.smoothMover.Reset();
		rt.fpGaitResolver.Reset();
		rt.fpReleaseGuard = {};
		rt.fpMover.Reset();
		rt.capsuleVel.Reset();
		rt.viewCarry.Clear();
		rt.blockedRun.Reset();
		ResetFirstPersonProbeCache();
		rt.pendingGroundSync.store(0, std::memory_order_release);
		rt.groundController = 0;
		rt.groundPosition.Reset();
		rt.lowered360Ctrl.Reset();
		rt.paceCarry.Reset();
		rt.raisedGun.Reset();
		rt.was360ActiveIn3P = false;
		rt.wasSmoothDriving = false;
		rt.fpControl.Reset();
		rt.thirdPersonStateDirty.store(false, std::memory_order_release);
		rt.firstPersonActive.store(false, std::memory_order_relaxed);
		rt.firstPersonDirty.store(false, std::memory_order_release);
		rt.fpAdaptiveReady.store(false, std::memory_order_release);
		rt.fpSpecialStateBlocked.store(false, std::memory_order_relaxed);
		rt.fpWeaponLoweredAllowed.store(false, std::memory_order_relaxed);
		rt.active.store(false, std::memory_order_relaxed);
		rt.combatSmoothActive.store(false, std::memory_order_relaxed);
		rt.combatAimCatchUpActive.store(false, std::memory_order_relaxed);
		rt.osfMovementLocked.store(false, std::memory_order_relaxed);
		rt.sneaking.store(false, std::memory_order_relaxed);
		rt.groundMovementLocked.store(false, std::memory_order_relaxed);
		rt.cmdVelX.store(0.0f, std::memory_order_relaxed);
		rt.cmdVelY.store(0.0f, std::memory_order_relaxed);
		rt.movement.OnWorldReset();
		rt.extDrive3DActive.store(false, std::memory_order_relaxed);
		rt.extDriveLeftGround.store(false, std::memory_order_relaxed);
		rt.lastExtDriveActiveNs.store(0, std::memory_order_relaxed);
	}
}
