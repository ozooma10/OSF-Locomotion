#include "Movement/DirectionalState.h"

#include "API/CharacterBus.h"
#include "Audio/FootstepAudioBridge.h"
#include "Math/LocomotionMath.h"
#include "RE/P/ThirdPersonState.h"
#include "State/ActorState.h"
#include "State/EngineBindings.h"
#include "State/EntryPoints.h"
#include "State/InterOp.h"
#include "Telemetry/DiagLog.h"
#include "Telemetry/RuntimeProfiler.h"

#include <cmath>
#include <intrin.h>

namespace OSF::Locomotion::Movement::DirectionalDetail
{
	namespace
	{
		struct ScreenSpaceMovement
		{
			static bool Modified(RE::Actor* actor)
			{
				auto& rt = Runtime();
				if (actor && rt.active.load(std::memory_order_relaxed) &&
					actor == RE::PlayerCharacter::GetSingleton() && IsInThirdPersonCameraNow()) {
					const auto camera = rt.movement.Camera();
					if (camera.loweredWeapon360 || camera.meleeOrbit) return true;
				}
				return Original(actor);
			}

			inline static REL::TEntryHook Original{ Entry::kIsUsingScreenSpaceMovement, Modified };

			static void Install()
			{
				auto& rt = Runtime();
				if (rt.screenSpaceHookInstalled.load()) return;
				if (!State::OptionalBinding::Code(Entry::kIsUsingScreenSpaceMovement.id)) {
					REX::WARN("[Directional] Lowered-weapon free rotation unavailable");
					return;
				}
				const auto result = REL::InstallEntryHooks(Original);
				if (!result) {
					REX::WARN("[Directional] Lowered-weapon free rotation unavailable ({})", result.error().reason);
					return;
				}
				rt.screenSpaceHookInstalled.store(true);
			}
		};

		bool ShouldSuppressPlayerTurnWithCamera(const void* actor) noexcept
		{
			if (!Runtime().active.load(std::memory_order_relaxed) || !IsInThirdPersonCameraNow()) {
				return false;
			}
			const auto* player = RE::PlayerCharacter::GetSingleton();
			return player && actor == static_cast<const void*>(player);
		}

		// ApplyMovement needs yaw velocity on the first stride; other callers must allow free orbit.
		struct TurnWithCamera
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] PlayerCharacter::ShouldTurnWithCamera (VFT)",
					kPlayerCharacterVtbl, 382, Modified };
				return hook;
			}

			static bool Modified(void* actor)
			{
				if (!State::InterOp::GameplayReady()) return Original()(actor);
				if (reinterpret_cast<std::uintptr_t>(_ReturnAddress()) == Runtime().applyMoveShouldTurnRetAddr) {
					if (ShouldSuppressPlayerTurnWithCamera(actor)) {
						return true;
					}
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && actor == static_cast<const void*>(player)) {
						const auto extDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
						if (extDrive.active &&
						    ((extDrive.flags & (kOSFMoveDrive_TargetHeading | kOSFMoveDrive_YawRate)) != 0u)) {
							return true;
						}
					}
					return Original()(actor);
				}
				if (ShouldSuppressPlayerTurnWithCamera(actor)) {
					return false;
				}
				return Original()(actor);
			}
		};

		struct TurnWithCameraCalls
		{
			using Hook = REL::THook<bool(void*)>;

			static Hook& OriginalFilter()
			{
				static Hook hook{ "[Directional] ShouldTurnWithCamera (FilterMovementData CALL5)",
					kFilterMovementDataId, 0x334, Modified<OriginalFilter> };
				return hook;
			}

			static Hook& OriginalSmooth()
			{
				static Hook hook{ "[Directional] ShouldTurnWithCamera (SmoothScreenSpaceTurn CALL5)",
					kSmoothScreenSpaceTurnId, 0x25, Modified<OriginalSmooth> };
				return hook;
			}

			static Hook& OriginalYawRate()
			{
				static Hook hook{ "[Directional] ShouldTurnWithCamera (YawRateHelper CALL5)",
					kYawRateHelperId, 0x20, Modified<OriginalYawRate> };
				return hook;
			}

			static Hook& OriginalCameraNode()
			{
				static Hook hook{ "[Directional] ShouldTurnWithCamera (TpCamNode CALL5)",
					kTpCameraNodeUpdateId, 0x86f, Modified<OriginalCameraNode> };
				return hook;
			}

			static Hook& OriginalGraphVars()
			{
				static Hook hook{ "[Directional] ShouldTurnWithCamera (GraphVarsUpdate CALL5)",
					kGraphVarsUpdateId, 0x253, Modified<OriginalGraphVars> };
				return hook;
			}

			template <auto Original>
			static bool Modified(void* actor)
			{
				if (ShouldSuppressPlayerTurnWithCamera(actor)) {
					return false;
				}
				return Original()(actor);
			}
		};

		// Keep extracted root motion aligned with character heading while the camera orbits.
		struct SetLookHeadingOffset
		{
			static auto& Original()
			{
				static REL::THook hook{ "[Directional] SetGraphVarFloat (LookHeadingOffset CALL5)",
					kGraphVarsUpdateId, 0x837, Modified };
				return hook;
			}

			static bool Modified(void* graphHolder, const void* varName, float value, bool flag)
			{
				if (graphHolder && Runtime().active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow()) {
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && graphHolder == static_cast<const RE::IAnimationGraphManagerHolder*>(player)) {
						return Original()(graphHolder, varName, 0.0f, flag);
					}
				}
				return Original()(graphHolder, varName, value, flag);
			}
		};

		struct SetLookHeading
		{
			static auto& Original()
			{
				static REL::THook hook{ "[Directional] SetGraphVarFloat (LookHeading CALL5)",
					kGraphVarsUpdateId, 0x85B, Modified };
				return hook;
			}

			static bool Modified(void* graphHolder, const void* varName, float value, bool flag)
			{
				if (graphHolder && Runtime().active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow()) {
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && graphHolder == static_cast<const RE::IAnimationGraphManagerHolder*>(player)) {
						return Original()(graphHolder, varName, WrapPi(player->data.angle.z), flag);
					}
				}
				return Original()(graphHolder, varName, value, flag);
			}
		};

		struct ThirdPersonEnd
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] ThirdPersonState::End",
					kThirdPersonStateVtbl, 11, Modified };
				return hook;
			}

			static void Modified(void* self)
			{
				if (State::InterOp::GameplayReady() && State::IsThirdPersonState(self)) {
					DisarmThirdPersonOwnership(self);
				}
				Original()(self);
			}
		};

		struct ThirdPersonPreResult
		{
			bool                              inThirdPersonNow = false;
			bool                              paused = false;
			bool                              facingBlocked = false;
			bool                              masterEnabled = false;
			bool                              enabledNow = false;
			bool                              motionMatchingEnabled = false;
			bool                              combatLocomotionEnabled = false;
			bool                              weaponDrawn = false;
			std::uint8_t                      weaponState = 0u;
			bool                              activeNow = false;
			LoweredWeapon360Controller::Output lowered360Out{};
		};

		ThirdPersonPreResult PrepareThirdPersonUpdate(
			RE::ThirdPersonState& third,
			std::byte*            bytes,
			RE::PlayerCharacter*  player,
			RE::PlayerCamera*     cam) noexcept
		{
			auto& rt = Runtime();
			ThirdPersonPreResult out{};
			out.inThirdPersonNow = cam && cam->QCameraEquals(RE::CameraState::kThirdPerson);
			const auto input = Input::ReadSnapshot();
			out.paused = (RE::Main::GetSingleton() && RE::Main::GetSingleton()->isGameMenuPaused);
			const auto osfQuery = player ? State::InterOp::QueryOSFPlaybackOn(player) : State::OSFPlaybackQuery{};
			const auto osfDecision = EvaluateOsfPlayback(
				osfQuery.flags, osfQuery.hasDetailedFlags, osfQuery.legacyPlaying);
			const bool osfScene = osfDecision.playing;
			const auto nowNs = Math::NowSteadyNs();
			const bool scannerOpen = ProbeHandScannerOpenMainThread(nowNs);

			if (player && !out.paused && rt.extDrive3DActive.load(std::memory_order_acquire)) {
				const auto liveDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
				const bool wants3DNow = liveDrive.active &&
					((liveDrive.flags & (kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ)) != 0u);
				if (!wants3DNow && rt.extDrive3DActive.exchange(false, std::memory_order_acq_rel)) {
					rt.extDriveLeftGround.store(false, std::memory_order_relaxed);
					ClearPlayerCharCtrl3DVelFlag(player);
				}
			}

			bool isSittingOrSleeping = false;
			if (player) {
				isSittingOrSleeping = State::IsSittingOrSleeping(*player);
				out.weaponState = State::WeaponState(*player);
				out.weaponDrawn = (out.weaponState != 0u);
			}
			const bool holstered = player && !out.weaponDrawn;

			const double nowSec = static_cast<double>(nowNs) * 1e-9;
			const bool preIsAiming = out.weaponDrawn &&
			                         ((*reinterpret_cast<const std::uint8_t*>(bytes + kTpIsAimingOffset) != 0u) ||
			                          ProbePlayerNativeAiming(player));
			const auto weaponPosture = out.weaponDrawn
				? ProbePlayerWeaponPosture(player, out.weaponState, preIsAiming, nowNs)
				: WeaponPostureProbe{};
			const bool recentCombatInput =
				input.lastCombatInputNs != 0ull &&
				nowNs >= input.lastCombatInputNs &&
				(nowNs - input.lastCombatInputNs) <= 150'000'000ull;
			const bool combatEventNow = Audio::Footsteps::IsCombatRaiseEventActive() || weaponPosture.combatGraphBusy;
			const bool powerTargetAimNow = Audio::Footsteps::IsPowerTargetAimActive();

			const auto animation = rt.animation.Read();
			const auto facing = ReadFacingHandoff(isSittingOrSleeping, animation, osfDecision);
			out.facingBlocked = facing.Blocked();
			std::uint32_t reportBlockers = 0u;
			const auto saberSwing = weaponPosture.saberCut
				? Audio::Footsteps::UpdateSaberSwing(nowNs, *weaponPosture.saberCut)
				: std::nullopt;
			bool saberAssistNow = false;
			std::size_t saberEnemies = 0;
			bool lowered360ActiveNow = false;
			bool meleeOrbit = false;
			bool drawCarryNow = false;
			bool combatSmoothGateNow = false;
			float preCamWorldYaw = 0.0f;
			{
				std::scoped_lock l{ rt.stateLock };
				SelectSettingsLocked(out.paused);
				const auto settings = rt.movement.Settings();
				const auto& feel = settings->profile;
				out.masterEnabled = rt.movement.CanDrive(State::InterOp::GameplayReady(), animation.rigCompatible);
				out.enabledNow = out.masterEnabled && feel.enableDirectional;
				out.motionMatchingEnabled = feel.enableMotionMatching;
				out.combatLocomotionEnabled = feel.enableCombatLocomotion;
				const bool loweredFeatureEnabled =
					out.enabledNow &&
					feel.enableLoweredWeapon360 &&
					rt.screenSpaceHookInstalled.load();
				const bool steersSaber = SteersSaber(feel, animation, weaponPosture, rt.sneaking.load(std::memory_order_relaxed));
				out.lowered360Out = rt.lowered360Ctrl.Update({
					.nowSec = nowSec,
					.featureEnabled = loweredFeatureEnabled,
					.inThirdPerson = out.inThirdPersonNow,
					.paused = out.paused,
					.weaponState = out.weaponState,
					.isWeaponLowered = weaponPosture.isWeaponLowered,
					.freeWhileRaised = steersSaber,
					.isAimingNative = preIsAiming,
					.aimHeld = input.IsHeld(Input::Action::kSecondaryAttack),
					.attackHeld = input.IsHeld(Input::Action::kPrimaryAttack),
					.meleeHeld = input.IsHeld(Input::Action::kMelee),
					.altAttackHeld = input.IsHeld(Input::Action::kAltAttack),
					.recentCombatInput = recentCombatInput,
					.combatEventActive = combatEventNow,
					.blockedBySpecialState = animation.loweredWeapon360Blocked,
					.powerTargetAim = powerTargetAimNow,
					.isSittingOrSleeping = isSittingOrSleeping,
					.osfBlocksLocomotion = out.facingBlocked,
				});

				drawCarryNow = rt.drawCarry.Update(nowSec, out.weaponState, out.lowered360Out.active,
					WantsToFight(input, preIsAiming, recentCombatInput)) && loweredFeatureEnabled;

				// A free-facing pack keeps the combat bank and its own steps.
				// Guard changes the turn target without dropping camera orbit.
				const bool freeMelee = animation.meleeFacing.active && out.weaponState == 3u &&
					feel.enableMotionMatching && feel.enableCombatLocomotion && rt.screenSpaceHookInstalled.load() &&
					!scannerOpen && !powerTargetAimNow && !osfDecision.locksMovement;
				const auto gate = EvaluateDirectionalGate({
					.enabled = out.enabledNow,
					.inThirdPersonState = out.inThirdPersonNow,
					.holstered = holstered,
					.loweredWeapon360 = out.lowered360Out.active || freeMelee,
					.paused = out.paused,
					.facingBlocked = out.facingBlocked,
				});
				const bool wantsSettingOn = gate.wantsScreenSpaceSetting;
				out.activeNow = gate.active;
				meleeOrbit = out.activeNow && freeMelee;
				if (player) {
					const auto blockers = facing.Blockers() |
						BlockIf(out.weaponDrawn && !out.lowered360Out.active && !meleeOrbit, kBlockWeaponDrawn) |
						BlockIf(!animation.rigCompatible, kBlockSkeleton);
					Telemetry::DiagLog::Record(Telemetry::DiagLog::kFacingBlockers, blockers);

					// Facing the camera with a drawn weapon is normal, so only holstered running is reported.
					const bool wants360 = feel.enabled && feel.enableDirectional && out.inThirdPersonNow &&
					                      !out.paused && !out.weaponDrawn;
					const bool running = wants360 && HasActiveMoveInput(std::hypot(input.moveX, input.moveY));
					const auto known = blockers != 0u ? blockers : kBlockUnknown;
					if (rt.blockedRun.Update(nowNs, out.activeNow, running, known)) reportBlockers = known;
				}
				lowered360ActiveNow = out.activeNow && !holstered && out.lowered360Out.active;
				saberAssistNow = lowered360ActiveNow && steersSaber;
				if (saberSwing && saberAssistNow) rt.saberSwing = saberSwing;
				saberEnemies = rt.saberEnemies.At(nowNs).size();

				if (!osfDecision.locksMovement && !osfScene) {
					rt.osfMovementLocked.store(false, std::memory_order_relaxed);
				}

				// BlocksStrafe below leaves only a carried object.
				const bool holsteredCameraStrafeEligible = !out.weaponDrawn && (!out.enabledNow || out.facingBlocked);
				const bool strafeMovementEligible =
					(out.weaponDrawn && out.combatLocomotionEnabled) || holsteredCameraStrafeEligible;
				combatSmoothGateNow =
					!out.activeNow && out.masterEnabled && out.motionMatchingEnabled && strafeMovementEligible &&
					out.inThirdPersonNow && !out.paused && !facing.BlocksStrafe() &&
					animation.combatSmoothAllowed;

				auto tpFreeRot = ReadThirdPersonFreeRot(third);
				bool tpFreeRotModified = false;

				if (wantsSettingOn != rt.wasScreenSpaceApplied) {
					ScreenSpaceSetting().SetBool(wantsSettingOn);
					if (!wantsSettingOn) {
						DisarmScreenSpaceFreeRotation(tpFreeRot);
						tpFreeRotModified = true;
						rt.math.Reset();
					}
					rt.wasScreenSpaceApplied = wantsSettingOn;
				} else if (!out.activeNow && rt.was360ActiveIn3P) {
					DisarmScreenSpaceFreeRotation(tpFreeRot);
					tpFreeRotModified = true;
					rt.math.Reset();
				}

				// Seed freeRotX with world yaw when entering 360 movement; set freeRotEnabled,
				// prevFreeRotEnabled, and isScreenSpaceFreeRot (+0x28F) together so Update skips
				// heading subtraction and SetFreeRotationMode never double-adds heading.
				if (out.activeNow && (!rt.was360ActiveIn3P || !tpFreeRot.freeRotEnabled || !tpFreeRot.isScreenSpaceFreeRot)) {
					ArmScreenSpaceFreeRotation(tpFreeRot);
					tpFreeRotModified = true;
					if (!rt.was360ActiveIn3P) {
						rt.math.Reset();
					}
				}
				if (tpFreeRotModified) {
					WriteThirdPersonFreeRot(third, tpFreeRot);
				}
				preCamWorldYaw = tpFreeRot.ResolveWorldYaw();
				if (!out.activeNow && !combatSmoothGateNow) {
					rt.wasSmoothDriving = false;
				}
				rt.was360ActiveIn3P = out.activeNow;
			}

			const bool steersPlayer = out.activeNow || combatSmoothGateNow;
			if (reportBlockers != 0u) {
				REX::INFO("[Directional] 360 movement has been off for {} s of running: {}. Animation state: {}",
					BlockedRunWatch::kLimitNs / 1'000'000'000u, FacingBlockerNames(reportBlockers),
					Telemetry::DiagLog::DescribeGraph(*player));
			}
			Telemetry::DiagLog::Count(Telemetry::DiagLog::k360Active, out.activeNow);
			Telemetry::DiagLog::Count(Telemetry::DiagLog::kCombatSteering, combatSmoothGateNow);
			if (Telemetry::DiagLog::Detailed()) {
				const std::uint32_t flags =
					(out.inThirdPersonNow ? 0x001u : 0u) |
					(out.paused ? 0x002u : 0u) |
					(out.masterEnabled ? 0x004u : 0u) |
					(out.enabledNow ? 0x008u : 0u) |
					(out.facingBlocked ? 0x010u : 0u) |
					(holstered ? 0x020u : 0u) |
					(lowered360ActiveNow ? 0x040u : 0u) |
					(animation.rigCompatible ? 0x080u : 0u) |
					((*reinterpret_cast<const std::uint8_t*>(bytes + kTpFreeRotEnabledOffset) != 0u) ? 0x100u : 0u) |
					((*reinterpret_cast<const std::uint8_t*>(bytes + kTpScreenSpaceFreeRotOffset) != 0u) ? 0x200u : 0u) |
					(animation.combatSmoothAllowed ? 0x400u : 0u);
				Telemetry::DiagLog::Record(Telemetry::DiagLog::kCameraFlags, flags);
			}
			rt.active.store(out.activeNow, std::memory_order_relaxed);
			// Free melee uses the orbit hooks and the combat travel filter together.
			rt.combatSmoothActive.store(combatSmoothGateNow || meleeOrbit, std::memory_order_relaxed);
			rt.movement.Update([&](SteeringState& steering, CameraState& camera) {
				camera.directionalEnabled = out.enabledNow;
				camera.loweredWeapon360 = lowered360ActiveNow;
				camera.meleeOrbit = meleeOrbit;
				camera.saberAssist = saberAssistNow;
				camera.drawCarry = drawCarryNow;
				camera.scannerOpen = scannerOpen;
				if (out.inThirdPersonNow && !camera.worldYaw) {
					camera.worldYaw = preCamWorldYaw;
				}
				if (!out.activeNow) {
					steering.EndTurn();
				}
				if (!steersPlayer) {
					rt.movement.StopSmoothing();
					steering.walkMode = steering.sprinting = false;
				}
			});
			if (saberAssistNow) WatchSaberEnemies();
			if (saberSwing) Telemetry::DiagLog::SaberCutStarts(saberSwing->cut->code, saberAssistNow, saberEnemies);
			rt.thirdPersonStateDirty.store(out.inThirdPersonNow, std::memory_order_release);
			if (!steersPlayer) {
				rt.animation.ClearRootMotion();
			}
			return out;
		}

		void FinalizeThirdPersonUpdate(
			void*                       self,
			const RE::ThirdPersonState& third,
			const std::byte*            bytes,
			RE::PlayerCharacter*        player,
			RE::PlayerCamera*           cam,
			const ThirdPersonPreResult& pre) noexcept
		{
			auto& rt = Runtime();
			const auto freeRotEnabled = *reinterpret_cast<const std::uint8_t*>(bytes + kTpFreeRotEnabledOffset);
			const float postCamWorldYaw = Wrap2Pi(third.currentYaw);
			bool postFreeOrbit = false;
			bool aimCatchUpNow = false;
			if (pre.inThirdPersonNow) {
				using IsFreeRotFn = bool (*)(const void*);
				const auto* tpVtbl = *reinterpret_cast<const std::uintptr_t* const*>(self);
				const bool nativeFreeRot = tpVtbl && reinterpret_cast<IsFreeRotFn>(tpVtbl[kThirdPersonIsFreeRotSlot])(self);
				const float postVanityBlend = *reinterpret_cast<const float*>(bytes + kTpVanityBlendOffset);
				postFreeOrbit = nativeFreeRot || (freeRotEnabled != 0u) || (postVanityBlend >= 0.01f);
				if (!pre.activeNow && pre.masterEnabled && pre.weaponDrawn && !pre.paused && !pre.facingBlocked && !postFreeOrbit &&
				    CanCorrectCombatAim(pre.enabledNow, pre.motionMatchingEnabled, pre.combatLocomotionEnabled)) {
					const bool postIsAiming = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpIsAimingOffset) != 0u) ||
					                          ProbePlayerNativeAiming(player);
					aimCatchUpNow = postIsAiming || pre.weaponState == 2u ||
					                pre.lowered360Out.combatRaiseHeld || pre.lowered360Out.combatSnapAlignActive;
				}
			}
			rt.combatAimCatchUpActive.store(aimCatchUpNow, std::memory_order_relaxed);

			std::optional<float> worldPitch;
			if (auto* camRoot = cam ? cam->cameraRoot.get() : nullptr) {
				// Row 1 of Starfield's row-vector NiMatrix3 is world forward (+Y).
				const auto& fwd = camRoot->local.rotate.entry[1];
				if (std::isfinite(fwd.x) && std::isfinite(fwd.y) && std::isfinite(fwd.z)) {
					const float horiz = std::hypot(fwd.x, fwd.y);
					if (horiz > 1e-4f || std::abs(fwd.z) > 1e-4f) {
						worldPitch = std::atan2(fwd.z, horiz);
					}
				}
			}

			rt.movement.Update([&](SteeringState&, CameraState& camera) {
				camera.combatSnapAlign = aimCatchUpNow && pre.lowered360Out.combatSnapAlignActive;
				if (pre.inThirdPersonNow) {
					camera.worldYaw = postCamWorldYaw;
					camera.freeOrbiting = postFreeOrbit;
				}
				if (worldPitch) {
					camera.worldPitch = worldPitch;
				}
			});
		}

		// Tactical Cover disables shoulder swaps if we replace slot 12.
		// Intercept the implementation it calls through that slot.
		struct ThirdPersonUpdate
		{
			static void Modified(void* self, void* cameraNode)
			{
				if (!State::InterOp::GameplayReady()) return Original(self, cameraNode);
				Telemetry::DiagLog::Count(Telemetry::DiagLog::kCameraUpdate);
				// HorseCameraState shares the implementation.
				if (!State::IsThirdPersonState(self)) {
					Telemetry::DiagLog::Count(Telemetry::DiagLog::kCameraRejected);
					return Original(self, cameraNode);
				}
#if OSF_LOCOMOTION_PROFILING
				Telemetry::RuntimeProfiler::ScopedTimer tpPreScope(Telemetry::PerfStage::kHookDirThirdPersonUpdate);
#endif
				auto* player = RE::PlayerCharacter::GetSingleton();
				auto* cam = RE::PlayerCamera::GetSingleton();
				auto* bytes = reinterpret_cast<std::byte*>(self);
				auto& third = *static_cast<RE::ThirdPersonState*>(self);

				const ThirdPersonPreResult pre = PrepareThirdPersonUpdate(third, bytes, player, cam);
#if OSF_LOCOMOTION_PROFILING
				tpPreScope.FinishNow();
#endif
				Original(self, cameraNode);

				OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirThirdPersonUpdate);
				FinalizeThirdPersonUpdate(self, third, bytes, player, cam, pre);
			}

			inline static REL::TEntryHook Original{ Entry::kThirdPersonUpdate, Modified };
		};
	}

	void CollectCameraSteeringHooks(std::vector<REL::IHook*>& out)
	{
		out.push_back(&ThirdPersonEnd::Original());
		out.push_back(&TurnWithCamera::Original());
		out.push_back(&TurnWithCameraCalls::OriginalFilter());
		out.push_back(&TurnWithCameraCalls::OriginalSmooth());
		out.push_back(&TurnWithCameraCalls::OriginalYawRate());
		out.push_back(&TurnWithCameraCalls::OriginalCameraNode());
		out.push_back(&TurnWithCameraCalls::OriginalGraphVars());
		out.push_back(&SetLookHeadingOffset::Original());
		out.push_back(&SetLookHeading::Original());
	}

	bool InstallCameraEntries()
	{
		const auto result = REL::InstallEntryHooks(ThirdPersonUpdate::Original);
		if (!result) {
			REX::ERROR("[Directional] ThirdPersonState::Update installation failed ({})", result.error().reason);
			return false;
		}
		ScreenSpaceMovement::Install();
		return true;
	}
}
