#include "Movement/DirectionalState.h"

#include "API/CharacterBus.h"
#include "Audio/FootstepAudioBridge.h"
#include "State/ActorState.h"
#include "State/InterOp.h"
#include "Telemetry/DiagLog.h"
#include "Telemetry/RuntimeProfiler.h"
#include "Telemetry/TelemetryObserver.h"

#include <Windows.h>
#ifdef ERROR
#undef ERROR
#endif

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace OSF::Locomotion::Movement::DirectionalDetail
{
	namespace
	{
		struct PlayerApplyMovement
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] PlayerCharacter::ApplyMovement",
					kPlayerApplyMoveVtbl, 1, Modified };
				return hook;
			}

			static std::uint64_t Modified(void* sink, void* motionData)
			{
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (!player || sink != static_cast<const RE::BSTEventSink<RE::BSTransformDeltaEvent>*>(player)) {
					return Original()(sink, motionData);
				}

				auto& move = CurrentPlayerMove();
#if OSF_LOCOMOTION_DIAGNOSTIC
				Telemetry::DiagLog::Get().applyCalls.fetch_add(1u, std::memory_order_relaxed);
#endif
				const auto previous = move;
				{
					OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirApplyMovement);
					move = { .active = true };
				}
				const REX::TScopeExit restore{ [&move, previous]() noexcept { move = previous; } };
				return Original()(sink, motionData);
			}
		};

		[[nodiscard]] bool TryApplyFirstPersonDelta(
			const RE::PlayerCharacter* player,
			float                      dt,
			float*                     dPos,
			const float*               dRot) noexcept
		{
			auto& rt = Runtime();
			if (!player || !rt.firstPersonActive.load(std::memory_order_relaxed) || !IsInFirstPersonCameraNow()) {
				return false;
			}
			const auto input = Input::ReadSnapshot();
			if (input.IsHeld(Input::Action::kJump) ||
			    rt.osfMovementLocked.load(std::memory_order_relaxed) ||
			    IsExternalMovementYielded()) {
				return false;
			}
			const float actorHeading = Wrap2Pi(player->data.angle.z + dRot[2]);
			const float cmdVx = rt.cmdVelX.load(std::memory_order_relaxed);
			const float cmdVy = rt.cmdVelY.load(std::memory_order_relaxed);
			SmoothMover::WorldDeltaToActorLocal(cmdVx * dt, cmdVy * dt, actorHeading, dPos[0], dPos[1]);
			return true;
		}

		struct ArbiterSetDelta
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] MovementPostUpdateArbiter::SetDelta",
					kArbiterSetDeltaVtbl, 1, Modified };
				return hook;
			}

			static void Modified(void* arbiter, float* dPos, const float* dRot)
			{
				auto& rt = Runtime();
				auto& move = CurrentPlayerMove();
				if (move.active && dPos && dRot) {
					auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && !rt.osfMovementLocked.load(std::memory_order_relaxed)) {
						const auto extDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
						if (extDrive.active &&
						    ((extDrive.flags & (kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ)) != 0u)) {
							move.appliedDelta = true;
							const float dt = std::clamp(rt.lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
							const float actorHeading = Wrap2Pi(player->data.angle.z + dRot[2]);
							if ((extDrive.flags & kOSFMoveDrive_OverrideXY) != 0u) {
								SmoothMover::WorldDeltaToActorLocal(
									extDrive.velWorld[0] * dt, extDrive.velWorld[1] * dt, actorHeading, dPos[0], dPos[1]);
							}
							if ((extDrive.flags & kOSFMoveDrive_OverrideZ) != 0u) {
								dPos[2] = extDrive.velWorld[2] * dt;
							} else if ((extDrive.flags & kOSFMoveDrive_AdditiveZ) != 0u) {
								dPos[2] += extDrive.velWorld[2] * dt;
							}
							Original()(arbiter, dPos, dRot);
							return;
						}
					}
				}

				const bool holsteredActive = rt.active.load(std::memory_order_relaxed);
				const bool combatSmoothActive = !holsteredActive && rt.combatSmoothActive.load(std::memory_order_relaxed);
				if (move.active && dPos && dRot && (holsteredActive || combatSmoothActive) &&
				    IsInThirdPersonCameraNow()) {
					move.appliedDelta = true;
					const float dt = std::clamp(rt.lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
					const auto input = Input::ReadSnapshot();
					const auto animation = rt.animation.Read();
					auto* player = RE::PlayerCharacter::GetSingleton();
					const bool specialInput = input.IsHeld(Input::Action::kJump) ||
					                          animation.nativeMovementOverride ||
					                          IsExternalMovementYielded();

					if (player && !specialInput) {
						const float actorHeading = Wrap2Pi(player->data.angle.z + dRot[2]);
						const bool useSmooth =
							(holsteredActive ? animation.smoothMoverAllowed : animation.combatSmoothAllowed) &&
							rt.movement.Smoothing();

						if (useSmooth) {
							move.smoothGround = holsteredActive;
							const float cmdVx = rt.cmdVelX.load(std::memory_order_relaxed);
							const float cmdVy = rt.cmdVelY.load(std::memory_order_relaxed);
							SmoothMover::WorldDeltaToActorLocal(
								cmdVx * dt, cmdVy * dt, actorHeading, dPos[0], dPos[1]);
#if OSF_LOCOMOTION_DIAGNOSTIC
							Telemetry::DiagLog::Get().arbiterSmooth.fetch_add(1u, std::memory_order_relaxed);
#endif
						} else if (holsteredActive && !rt.osfMovementLocked.load(std::memory_order_relaxed)) {
							const float stepDist = std::hypot(dPos[0], dPos[1]);
							const float inputMag = std::hypot(input.moveX, input.moveY);
							if (inputMag > 0.08f && stepDist > 1e-6f) {
								const float camWorldYaw = rt.movement.Camera().worldYaw.value_or(actorHeading);
								const float desiredWorldYaw = Wrap2Pi(camWorldYaw + std::atan2(input.moveX, input.moveY));
								const float headingErr = WrapPi(desiredWorldYaw - actorHeading);
								if (std::abs(headingErr) > 0.005f) {
									dPos[0] = std::sin(headingErr) * stepDist;
									dPos[1] = std::cos(headingErr) * stepDist;
								}
							}
						}
					}
				} else if (move.active && dPos && dRot) {
					const float dt = std::clamp(rt.lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
					if (TryApplyFirstPersonDelta(RE::PlayerCharacter::GetSingleton(), dt, dPos, dRot)) {
						move.appliedDelta = true;
						move.smoothGround = false;
#if OSF_LOCOMOTION_DIAGNOSTIC
						Telemetry::DiagLog::Get().arbiterFp.fetch_add(1u, std::memory_order_relaxed);
#endif
					}
				}
				Original()(arbiter, dPos, dRot);
			}
		};

		float ResolveCommitDt(float deltaTime) noexcept
		{
			return (std::isfinite(deltaTime) && deltaTime > 0.001f && deltaTime < 0.1f)
				? deltaTime
				: std::clamp(Runtime().lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
		}

		// Touchdown can commit motion directly without passing through the delta arbiter.
		struct CommitMovementDelta
		{
			static void Modified(
				void* actor, void* moveCtrl, float deltaTime, float* dPos, float* dRot, void* unk6)
			{
				auto& move = CurrentPlayerMove();
				if (!move.active || !dPos || !dRot) {
					Original()(actor, moveCtrl, deltaTime, dPos, dRot, unk6);
					return;
				}
				auto& rt = Runtime();
				{
					OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirCommitMoveDelta);
					const auto animation = rt.animation.Read();
					bool handledExternalDrive = false;
					if (!rt.osfMovementLocked.load(std::memory_order_relaxed)) {
						const auto* player = RE::PlayerCharacter::GetSingleton();
						if (player && actor == static_cast<const void*>(player)) {
							const auto extDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
							if (extDrive.active &&
							    ((extDrive.flags & (kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ |
							                        kOSFMoveDrive_AdditiveZ | kOSFMoveDrive_TargetHeading |
							                        kOSFMoveDrive_YawRate)) != 0u)) {
								const float dt = ResolveCommitDt(deltaTime);
								float driveAngVelZ = 0.0f;
								if (ComputeExternalDriveAngVelZ(
										extDrive.flags,
										extDrive.targetHeadingRad,
										extDrive.maxYawRateRadS,
										extDrive.yawRateRadS,
										Wrap2Pi(player->data.angle.z),
										dt,
										driveAngVelZ)) {
									dRot[2] = driveAngVelZ * dt;
								}
								const float actorHeading = Wrap2Pi(player->data.angle.z + dRot[2]);
								if ((extDrive.flags & kOSFMoveDrive_OverrideXY) != 0u) {
									SmoothMover::WorldDeltaToActorLocal(
										extDrive.velWorld[0] * dt, extDrive.velWorld[1] * dt, actorHeading, dPos[0], dPos[1]);
								}
								if ((extDrive.flags & kOSFMoveDrive_OverrideZ) != 0u) {
									dPos[2] = extDrive.velWorld[2] * dt;
								} else if ((extDrive.flags & kOSFMoveDrive_AdditiveZ) != 0u) {
									dPos[2] += extDrive.velWorld[2] * dt;
								}
								move.smoothGround = false;
								handledExternalDrive = true;
							} else if (!extDrive.active &&
							           Audio::Footsteps::IsGravDashActive() &&
							           rt.active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow() &&
							           !animation.interactionFacingBlocked &&
							           !(API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_YieldMovement)) {
								// Hold the launch heading during a dash while keeping native displacement.
								dRot[2] = 0.0f;
							}
						}
					}

					const bool aiming = animation.powerTargetAimActive;
					const bool canTurn = !rt.osfMovementLocked.load(std::memory_order_relaxed) &&
						!rt.groundMovementLocked.load(std::memory_order_relaxed);
					const auto aimYaw = aiming && canTurn && Audio::Footsteps::IsPowerTargetAimActive()
						? rt.movement.Camera().worldYaw
						: std::nullopt;
					const bool checkStop = !aiming && canTurn && rt.movement.HasStopHeading();
					bool appliedSmoothThisCall = false;
					if (!handledExternalDrive && (!move.appliedDelta || checkStop || aimYaw)) {
						const bool holsteredActive = rt.active.load(std::memory_order_relaxed);
						const bool combatSmoothActive = !holsteredActive && rt.combatSmoothActive.load(std::memory_order_relaxed);
						if ((holsteredActive || combatSmoothActive) && IsInThirdPersonCameraNow()) {
							const auto* player = RE::PlayerCharacter::GetSingleton();
							if (player && actor == static_cast<const void*>(player)) {
								const auto input = Input::ReadSnapshot();
								const bool specialInput = input.IsHeld(Input::Action::kJump) ||
								                          animation.nativeMovementOverride ||
								                          IsExternalMovementYielded();
								const bool useSmooth =
									(holsteredActive ? animation.smoothMoverAllowed : animation.combatSmoothAllowed) &&
									rt.movement.Smoothing();
								if (!specialInput && useSmooth) {
									const float dt = ResolveCommitDt(deltaTime);
									if (aimYaw && holsteredActive && State::WeaponState(*player) == 0u) {
										const auto turn = ComputeTargetCastAimYawVel(*aimYaw, player->data.angle.z, dt) * dt;
										CommitHeadingDelta(turn, dRot[2], move.appliedDelta, dPos[0], dPos[1]);
									} else if (checkStop && holsteredActive) {
										const auto motion = Directional::ReadMovement().motion;
										if (motion.hasVelocity && motion.stopHeading.crouching == rt.sneaking.load(std::memory_order_relaxed)) {
											motion.stopHeading.Commit(player->data.angle.z, dt,
												std::hypot(input.moveX, input.moveY), dRot[2],
												move.appliedDelta, dPos[0], dPos[1]);
										}
									}
									if (!move.appliedDelta) {
										move.smoothGround = holsteredActive;
										appliedSmoothThisCall = true;
										const float actorHeading = Wrap2Pi(player->data.angle.z + dRot[2]);
										const float cmdVx = rt.cmdVelX.load(std::memory_order_relaxed);
										const float cmdVy = rt.cmdVelY.load(std::memory_order_relaxed);
										SmoothMover::WorldDeltaToActorLocal(
											cmdVx * dt, cmdVy * dt, actorHeading, dPos[0], dPos[1]);
#if OSF_LOCOMOTION_DIAGNOSTIC
										Telemetry::DiagLog::Get().commitSmooth.fetch_add(1u, std::memory_order_relaxed);
#endif
									}
								}
							}
						} else if (!move.appliedDelta) {
							const auto* player = RE::PlayerCharacter::GetSingleton();
							if (player && actor == static_cast<const void*>(player) &&
							    TryApplyFirstPersonDelta(player, ResolveCommitDt(deltaTime), dPos, dRot)) {
								move.smoothGround = false;
								appliedSmoothThisCall = true;
#if OSF_LOCOMOTION_DIAGNOSTIC
								Telemetry::DiagLog::Get().commitFp.fetch_add(1u, std::memory_order_relaxed);
#endif
							}
						}
					}

					// Scale native movement (including first person) by active surface modifiers when bypassing SmoothMover.
					if (!handledExternalDrive && !move.appliedDelta && !appliedSmoothThisCall &&
					    !rt.osfMovementLocked.load(std::memory_order_relaxed) && !IsExternalMovementYielded()) {
						const auto surface = API::CharacterBus::GetSingleton().QuerySurfaceModifier();
						if (surface.active) {
							const auto* player = RE::PlayerCharacter::GetSingleton();
							if (player && actor == static_cast<const void*>(player)) {
								const auto input = Input::ReadSnapshot();
								if (!input.IsHeld(Input::Action::kJump)) {
									const float dt = ResolveCommitDt(deltaTime);
									const float stepXY = std::hypot(dPos[0], dPos[1]);
									if (stepXY > 1e-6f && dt > 1e-4f) {
										const float mult = NativeSurfaceScale(surface.motion, stepXY / dt);
										dPos[0] *= mult;
										dPos[1] *= mult;
									}
								}
							}
						}
					}
				}
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (Telemetry::Observer::IsCapturing()) {
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && actor == static_cast<const void*>(player)) {
						LARGE_INTEGER now{};
						QueryPerformanceCounter(&now);
						const float heading = Wrap2Pi(player->data.angle.z + dRot[2]);
						rt.movement.UpdateTrace([&](Telemetry::MovementTrace& trace) {
							if (trace.filterQpc && now.QuadPart >= trace.filterQpc) {
								trace.commitQpc = now.QuadPart;
								trace.commitLocalX = dPos[0];
								trace.commitLocalY = dPos[1];
								trace.commitHeading = heading;
							}
						});
					}
				}
#endif
				Original()(actor, moveCtrl, deltaTime, dPos, dRot, unk6);
			}

			static auto& Original()
			{
				static REL::THook hook{ "[Directional] ApplyMovement::CommitMovementDelta (CALL5)",
					kApplyMovementId, 0x899, Modified };
				return hook;
			}
		};

		struct FilterCanPickIdle
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] PlayerCharacter::CanPickStartOrTurnIdle",
					kPlayerFilterVtbl, 2, Modified };
				return hook;
			}

			static bool Modified(void* thisPlus6A0)
			{
				if (thisPlus6A0 && Runtime().active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow()) {
					const auto* player = RE::PlayerCharacter::GetSingleton();
					const auto* owner = reinterpret_cast<const std::byte*>(thisPlus6A0) - kPlayerFilterSubobjectOffset;
					if (player && owner == reinterpret_cast<const std::byte*>(player)) {
						return false;
					}
				}
				return Original()(thisPlus6A0);
			}
		};

		// Only resolve an ambiguous zero-speed sample; never start movement from async input.
		[[nodiscard]] bool ConfirmKeyboardRelease(Input::MovementButtons buttons) noexcept
		{
			DWORD pid = 0;
			if (!::GetWindowThreadProcessId(::GetForegroundWindow(), &pid) || pid != ::GetCurrentProcessId()) {
				return false;
			}
			if (!buttons.ReleasedOrCancelled([](int vk) { return (::GetAsyncKeyState(vk) & 0x8000) != 0; })) {
				return false;
			}
			auto* manager = RE::BSInputEnableManager::GetSingleton();
			if (!manager) return false;
			RE::BSAutoLock lock{ manager->m_cacheLock };
			return (manager->m_cachedUserEventFlags & RE::USER_EVENT_FLAG::Walking) == RE::USER_EVENT_FLAG::Walking;
		}

		void ApplyCombatAimCatchUp(
			std::byte*         outBytes,
			const CameraState& camera,
			float              camWorldYaw,
			float              actorHeading,
			float              deltaTime,
			float              inputMag,
			float              measuredVx,
			float              measuredVy) noexcept
		{
			auto& rt = Runtime();
			bool snapAlignNow = camera.combatSnapAlign;
			if (snapAlignNow && std::abs(WrapPi(camWorldYaw - actorHeading)) <= 0.05f) {
				std::scoped_lock l{ rt.stateLock };
				rt.lowered360Ctrl.NotifySnapAligned();
				rt.movement.Update([](SteeringState&, CameraState& live) { live.combatSnapAlign = false; });
				snapAlignNow = false;
			}
			auto* angVelZPtr = reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset);
			*angVelZPtr = ComputeCombatStationaryAimAngVel(
				camWorldYaw,
				actorHeading,
				*angVelZPtr,
				deltaTime,
				/*isAimingOrDrawing=*/true,
				camera.freeOrbiting,
				inputMag,
				std::hypot(measuredVx, measuredVy),
				/*allowMovingSnap=*/snapAlignNow,
				/*maxCatchUpRateRadS=*/snapAlignNow ? 12.0f : 8.0f);
		}

		struct FilterMovementData
		{
			static void Modified(void* thisPlus6A0, const void* inData, void* outData, float deltaTime)
			{
				Original()(thisPlus6A0, inData, outData, deltaTime);

				OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirFilterMovement);
				if (!thisPlus6A0 || !outData || deltaTime <= 1e-4f || deltaTime >= 0.25f) {
					return;
				}
				auto* player = RE::PlayerCharacter::GetSingleton();
				if (!player) {
					return;
				}
				const auto* owner = reinterpret_cast<const std::byte*>(thisPlus6A0) - kPlayerFilterSubobjectOffset;
				if (owner != reinterpret_cast<const std::byte*>(player)) {
					return;
				}
#if OSF_LOCOMOTION_DIAGNOSTIC
				Telemetry::DiagLog::Get().filterCalls.fetch_add(1u, std::memory_order_relaxed);
				Telemetry::DiagLog::Get().lastVanillaSpeed.store(
					*reinterpret_cast<const float*>(reinterpret_cast<const std::byte*>(outData) + kMovementOutputSpeedOffset),
					std::memory_order_relaxed);
#endif

				auto& rt = Runtime();
				auto& bus = API::CharacterBus::GetSingleton();
				const auto extDrive = bus.QueryActiveMovementDrive();
				const bool holsteredActive = rt.active.load(std::memory_order_relaxed);
				const bool combatSmoothActive = !holsteredActive && rt.combatSmoothActive.load(std::memory_order_relaxed);
				const bool aimCatchUpActive = !holsteredActive && rt.combatAimCatchUpActive.load(std::memory_order_relaxed);
				const bool inThirdPerson = IsInThirdPersonCameraNow();
				const bool inFirstPerson = !inThirdPerson && IsInFirstPersonCameraNow();
				const bool fpAdaptiveReady = inFirstPerson && rt.fpAdaptiveReady.load(std::memory_order_acquire);

				if (!extDrive.active && !fpAdaptiveReady &&
				    ((!holsteredActive && !combatSmoothActive && !aimCatchUpActive) || !inThirdPerson)) {
#if OSF_LOCOMOTION_DIAGNOSTIC
					Telemetry::DiagLog::Get().filterEarlyRet.fetch_add(1u, std::memory_order_relaxed);
#endif
					rt.firstPersonActive.store(false, std::memory_order_relaxed);
					rt.lastFilterDt.store(deltaTime, std::memory_order_relaxed);
					return;
				}

				auto input = Input::ReadSnapshot();
				const float actorHeading = Wrap2Pi(player->data.angle.z);
				const auto camera = rt.movement.Camera();
				const float camWorldYaw = camera.worldYaw.value_or(actorHeading);
				const auto animation = rt.animation.Read();
				const float measuredVx = animation.capsuleVelX;
				const float measuredVy = animation.capsuleVelY;
				const float inputMag = std::hypot(input.moveX, input.moveY);
				rt.lastFilterDt.store(deltaTime, std::memory_order_relaxed);

				auto* outBytes = reinterpret_cast<std::byte*>(outData);
				const float vanillaOutSpeed = *reinterpret_cast<const float*>(outBytes + kMovementOutputSpeedOffset);
				const auto osfQuery = State::InterOp::QueryOSFPlaybackOn(player);
				const auto osfDecision = EvaluateOsfPlayback(
					osfQuery.flags, osfQuery.hasDetailedFlags, osfQuery.legacyPlaying, vanillaOutSpeed);
				const bool osfMoveLocked = osfDecision.locksMovement;
				rt.osfMovementLocked.store(osfMoveLocked, std::memory_order_relaxed);

				if (extDrive.active && !osfDecision.blocksLocomotion && !osfMoveLocked) {
					float driveAngVelZ = 0.0f;
					if (ComputeExternalDriveAngVelZ(
							extDrive.flags,
							extDrive.targetHeadingRad,
							extDrive.maxYawRateRadS,
							extDrive.yawRateRadS,
							actorHeading,
							deltaTime,
							driveAngVelZ)) {
						*reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset) = driveAngVelZ;
					}
					const float seedVx = ((extDrive.flags & kOSFMoveDrive_OverrideXY) != 0u) ? extDrive.velWorld[0] : measuredVx;
					const float seedVy = ((extDrive.flags & kOSFMoveDrive_OverrideXY) != 0u) ? extDrive.velWorld[1] : measuredVy;
					{
						std::scoped_lock l{ rt.stateLock };
						rt.smoothMover.SyncFromActual(player->data.location.x, player->data.location.y, seedVx, seedVy);
						rt.fpMover.SyncFromActual(player->data.location.x, player->data.location.y, seedVx, seedVy);
						rt.viewCarry.Clear();
						rt.wasSmoothDriving = false;
						rt.wasFirstPersonDriving = false;
						rt.fpUninputNativeTicks = 0u;
					}
					rt.firstPersonActive.store(false, std::memory_order_relaxed);
					rt.cmdVelX.store(seedVx, std::memory_order_relaxed);
					rt.cmdVelY.store(seedVy, std::memory_order_relaxed);
					rt.movement.PublishExternalDriveTick(deltaTime);
					return;
				}

				if (fpAdaptiveReady) {
					const float capX = player->data.location.x;
					const float capY = player->data.location.y;
					const bool paused = (RE::Main::GetSingleton() && RE::Main::GetSingleton()->isGameMenuPaused);
					const std::uint8_t weaponState = State::WeaponState(*player);
					const bool weaponDrawnNow = weaponState != 0u;
					const bool sneaking = rt.sneaking.load(std::memory_order_relaxed);
					const bool nativeSprinting = State::IsSprinting(*player);
					const auto surface = bus.QuerySurfaceModifier().motion;
					const auto nowNs = Math::NowSteadyNs();
					const float rawSpeedMultScale = ReadPlayerSpeedMultScale(player, nowNs);
					const auto settings = rt.movement.Settings();
					const bool canDriveFP = rt.movement.CanDriveFirstPerson(State::InterOp::GameplayReady());
					const bool enableLowered = settings && settings->profile.enableLoweredWeapon360;
					const bool isAiming = weaponDrawnNow &&
					                      (ProbePlayerNativeAiming(player) || input.IsHeld(Input::Action::kSecondaryAttack));
					const bool combatBusy = weaponDrawnNow &&
					                        (input.IsHeld(Input::Action::kPrimaryAttack) ||
					                         input.IsHeld(Input::Action::kMelee) ||
					                         input.IsHeld(Input::Action::kAltAttack));

					const bool fpGateAllowed = EvaluateFirstPersonGate({
						.canDriveAdaptive = canDriveFP,
						.inFirstPerson = true,
						.paused = paused,
						.externalDriveActive = false,
						.externalMovementYielded = IsExternalMovementYielded(),
						.osfBlocksLocomotion = osfDecision.blocksLocomotion,
						.osfMovementLocked = osfMoveLocked,
						.jumpHeld = input.IsHeld(Input::Action::kJump),
						.onGround = IsPlayerOnGround(player),
						.seated = State::IsSittingOrSleeping(*player),
						.paralyzed = player->IsParalyzed(),
						.scannerOpen = camera.scannerOpen,
						.specialStateBlocked = rt.fpSpecialStateBlocked.load(std::memory_order_relaxed),
						.weaponState = weaponState,
						.drawHeld = input.IsHeld(Input::Action::kDraw),
						.enableLoweredWeapon360 = enableLowered,
						.isWeaponLowered = rt.fpWeaponLoweredAllowed.load(std::memory_order_relaxed),
						.isAiming = isAiming,
						.combatBusy = combatBusy,
					}) && (rawSpeedMultScale > 0.01f);
#if OSF_LOCOMOTION_DIAGNOSTIC
					{
						auto& diag = Telemetry::DiagLog::Get();
						diag.lastSpeedMult.store(rawSpeedMultScale, std::memory_order_relaxed);
						if (!fpGateAllowed) {
							diag.filterFpBlocked.fetch_add(1u, std::memory_order_relaxed);
							const std::uint32_t failBits =
								(!canDriveFP ? (1u << 0) : 0u) |
								(paused ? (1u << 1) : 0u) |
								(IsExternalMovementYielded() ? (1u << 2) : 0u) |
								(osfDecision.blocksLocomotion ? (1u << 3) : 0u) |
								(osfMoveLocked ? (1u << 4) : 0u) |
								(input.IsHeld(Input::Action::kJump) ? (1u << 5) : 0u) |
								(!IsPlayerOnGround(player) ? (1u << 6) : 0u) |
								(State::IsSittingOrSleeping(*player) ? (1u << 7) : 0u) |
								(player->IsParalyzed() ? (1u << 8) : 0u) |
								(camera.scannerOpen ? (1u << 9) : 0u) |
								(rt.fpSpecialStateBlocked.load(std::memory_order_relaxed) ? (1u << 10) : 0u) |
								((weaponState != 0u) ? (1u << 11) : 0u) |
								(input.IsHeld(Input::Action::kDraw) ? (1u << 12) : 0u) |
								(!enableLowered ? (1u << 13) : 0u) |
								(!rt.fpWeaponLoweredAllowed.load(std::memory_order_relaxed) ? (1u << 14) : 0u) |
								(isAiming ? (1u << 15) : 0u) |
								(combatBusy ? (1u << 16) : 0u) |
								((rawSpeedMultScale <= 0.01f) ? (1u << 17) : 0u);
							diag.lastFpFailBits.store(failBits, std::memory_order_relaxed);
						} else {
							diag.lastFpFailBits.store(0u, std::memory_order_relaxed);
						}
					}
#endif

					const auto teleportCarry = bus.QueryTeleportCarry(fpGateAllowed);
					const auto pendingExitVel = fpGateAllowed
						? bus.ConsumePendingExitVelocity()
						: API::ExitVelocitySnapshot{};
					const auto key = fpGateAllowed ? input.held.buttons.ReleaseId() : std::uint16_t{ 0 };
					const bool confirmedNeutral = fpGateAllowed && key && vanillaOutSpeed == 0.0f &&
					                              ConfirmKeyboardRelease(input.held.buttons);

					std::scoped_lock l{ rt.stateLock };
					rt.capsuleVel.Observe(capX, capY, deltaTime, teleportCarry.active);
					const auto activeSettings = rt.movement.Settings();
					if (!fpGateAllowed || !activeSettings) {
						rt.fpMover.SyncFromActual(capX, capY, rt.capsuleVel.VelX(), rt.capsuleVel.VelY());
						rt.wasFirstPersonDriving = false;
						rt.fpUninputNativeTicks = 0u;
						rt.firstPersonActive.store(false, std::memory_order_relaxed);
						rt.movement.PublishYieldedTick(deltaTime);
						return;
					}

					const auto& feel = activeSettings->profile;
					const bool earlyRelease = rt.fpReleaseGuard.Update(key, vanillaOutSpeed,
						rt.wasFirstPersonDriving && rt.fpMover.Speed() > 0.0f, confirmedNeutral);
					if (earlyRelease) {
						input.moveX = input.moveY = 0.0f;
					}
					const float effectiveInputMag = earlyRelease ? 0.0f : inputMag;

					// Yield cleanly to Starfield auto-move or scripted player walks when no live
					// movement key/stick is held while the engine is still requesting speed.
					if (!HasActiveMoveInput(effectiveInputMag) && vanillaOutSpeed > 0.05f) {
						if (!rt.wasFirstPersonDriving || ++rt.fpUninputNativeTicks >= 3u) {
#if OSF_LOCOMOTION_DIAGNOSTIC
							Telemetry::DiagLog::Get().filterFpUninput.fetch_add(1u, std::memory_order_relaxed);
#endif
							rt.fpMover.SyncFromActual(capX, capY, rt.capsuleVel.VelX(), rt.capsuleVel.VelY());
							rt.wasFirstPersonDriving = false;
							rt.firstPersonActive.store(false, std::memory_order_relaxed);
							rt.movement.PublishYieldedTick(deltaTime);
							return;
						}
					} else {
						rt.fpUninputNativeTicks = 0u;
					}

					if (!rt.wasFirstPersonDriving) {
						if (const auto carry = rt.viewCarry.Consume(nowNs, Perspective::kFirstPerson, capX, capY)) {
							rt.fpMover.SyncFromActual(capX, capY, carry->velX, carry->velY);
							rt.fpGaitResolver.SeedAnalogJogLatched(carry->analogJogLatched);
						} else {
							rt.fpMover.SyncFromActual(capX, capY, rt.capsuleVel.VelX(), rt.capsuleVel.VelY());
						}
					} else {
						rt.fpMover.ObserveCapsulePosition(capX, capY, deltaTime, teleportCarry.active);
					}
					if (pendingExitVel.hasVelocity) {
						rt.fpMover.SeedVelocity(pendingExitVel.velX, pendingExitVel.velY);
					}
					if (teleportCarry.hasVelocity) {
						rt.fpMover.SeedVelocity(teleportCarry.velX, teleportCarry.velY);
					}

					// First person faces the view direction, so sprinting is strictly forward-gated
					// by Starfield's live sprint state rather than raw Shift+S input.
					const auto gaitOut = rt.fpGaitResolver.Resolve({
						.inputMag = effectiveInputMag,
						.usingGamepadStick = input.usingGamepadStick,
						.sprinting = nativeSprinting && (input.moveY > 0.10f),
						.sneaking = sneaking,
						.holstered = !weaponDrawnNow,
						.vanillaOutSpeed = vanillaOutSpeed,
						.speedScale = rawSpeedMultScale,
						.surface = surface,
						.walkSpeedMps = feel.mover.walkSpeedMps,
						.crouchSpeedMps = feel.mover.crouchSpeedMps,
						.crouchWalkSpeedMps = feel.mover.crouchWalkSpeedMps,
						.jogSpeedMps = feel.mover.jogSpeedMps,
						.sprintSpeedMps = feel.mover.sprintSpeedMps,
					});

					const auto fpCfg = FirstPersonMover::Config::FromFeel(
						FirstPersonStyleScale(feel.preset),
						feel.mover.response,
						feel.mover.jogSpeedMps,
						surface);
					const auto fpOut = rt.fpMover.Step(
						input.moveX, input.moveY,
						actorHeading,
						gaitOut.targetSpeedMps,
						gaitOut.movementLocked,
						gaitOut.effectiveSpeedScale,
						deltaTime,
						fpCfg);

					const bool activeCmd = !gaitOut.movementLocked &&
					                       (HasActiveMoveInput(effectiveInputMag) || fpOut.speed > 0.0f) &&
					                       std::isfinite(fpOut.velX) && std::isfinite(fpOut.velY);
					rt.wasFirstPersonDriving = activeCmd;
					rt.firstPersonDirty.store(true, std::memory_order_release);
					rt.cmdVelX.store(fpOut.velX, std::memory_order_relaxed);
					rt.cmdVelY.store(fpOut.velY, std::memory_order_relaxed);
					rt.firstPersonActive.store(activeCmd, std::memory_order_relaxed);
#if OSF_LOCOMOTION_DIAGNOSTIC
					if (activeCmd) Telemetry::DiagLog::Get().filterFpActive.fetch_add(1u, std::memory_order_relaxed);
					Telemetry::DiagLog::Get().lastCmdSpeed.store(fpOut.speed, std::memory_order_relaxed);
#endif
					if (activeCmd) {
						rt.viewCarry.Record(nowNs, Perspective::kFirstPerson,
							fpOut.velX, fpOut.velY, capX, capY, rt.fpGaitResolver.IsAnalogJogLatched());
					}
					rt.movement.PublishYieldedTick(deltaTime);
					return;
				}
				if ((!holsteredActive && !combatSmoothActive && !aimCatchUpActive) || !inThirdPerson) {
					rt.firstPersonActive.store(false, std::memory_order_relaxed);
					rt.movement.PublishYieldedTick(deltaTime);
					return;
				}

				const bool weaponDrawnNow = State::WeaponState(*player) != 0u;
				const bool sneaking = rt.sneaking.load(std::memory_order_relaxed);
				const bool nativeSprinting = State::IsSprinting(*player);
				const bool nativeOverride = animation.nativeMovementOverride ||
				                            IsExternalMovementYielded();
				const bool powerTargetAim = holsteredActive && !weaponDrawnNow && animation.powerTargetAimActive;

				if (!holsteredActive && !combatSmoothActive) {
					rt.movement.PublishYieldedTick(deltaTime);
					if (aimCatchUpActive && !nativeOverride && !osfMoveLocked && !osfDecision.blocksLocomotion) {
						ApplyCombatAimCatchUp(outBytes, camera, camWorldYaw, actorHeading, deltaTime, inputMag, measuredVx, measuredVy);
					}
					return;
				}

				const bool smoothAllowed =
					!osfDecision.blocksLocomotion &&
					!nativeOverride &&
					(holsteredActive ? animation.smoothMoverAllowed : animation.combatSmoothAllowed) &&
					!input.IsHeld(Input::Action::kJump);

				const auto nowNs = Math::NowSteadyNs();
				const auto surface = bus.QuerySurfaceModifier().motion;
				const float rawSpeedMultScale = ReadPlayerSpeedMultScale(player, nowNs);
#if OSF_LOCOMOTION_DIAGNOSTIC
				Telemetry::DiagLog::Get().lastSpeedMult.store(rawSpeedMultScale, std::memory_order_relaxed);
#endif
				const bool driving = smoothAllowed && !osfMoveLocked && !extDrive.active && rawSpeedMultScale > 0.01f;
				const auto key = driving ? input.held.buttons.ReleaseId() : std::uint16_t{ 0 };
				const bool continuing = driving && rt.movement.Smoothing();
				const bool confirmedNeutral = continuing && key && vanillaOutSpeed == 0.0f &&
				                              ConfirmKeyboardRelease(input.held.buttons);

				SmoothMover::StepOutput smoothOut{};
				GaitSpeedResolver::Output gaitOut{};
				MotionSample sample{};
#if OSF_LOCOMOTION_DEV_TELEMETRY
				LARGE_INTEGER nowFilterQpc{};
				QueryPerformanceCounter(&nowFilterQpc);
				sample.trace.inputX = input.moveX;
				sample.trace.inputY = input.moveY;
#endif
				{
					std::scoped_lock l{ rt.stateLock };
					const auto settings = rt.movement.Settings();
					const auto& feel = settings->profile;
					auto moverCfg = feel.mover;
					surface.ApplyTo(moverCfg);
					const bool earlyRelease = rt.releaseGuard.Update(key, vanillaOutSpeed,
						continuing && rt.wasSmoothDriving && rt.smoothMover.Speed() > 0.0f, confirmedNeutral);
					if (earlyRelease) {
						input.moveX = input.moveY = 0.0f;
					}
					const float capX = player->data.location.x;
					const float capY = player->data.location.y;
					std::optional<ViewVelocityCarry::Sample> viewCarrySample;
					if (smoothAllowed && !rt.wasSmoothDriving) {
						viewCarrySample = rt.viewCarry.Consume(nowNs, Perspective::kThirdPerson, capX, capY);
						if (viewCarrySample) {
							rt.gaitResolver.SeedAnalogJogLatched(viewCarrySample->analogJogLatched);
						}
					}

					gaitOut = rt.gaitResolver.Resolve({
						.inputMag = earlyRelease ? 0.0f : inputMag,
						.usingGamepadStick = input.usingGamepadStick,
						.sprinting = nativeSprinting || input.IsHeld(Input::Action::kSprint),
						.sneaking = sneaking,
						.holstered = !weaponDrawnNow,
						.vanillaOutSpeed = vanillaOutSpeed,
						.speedScale = rawSpeedMultScale,
						.surface = surface,
						.walkSpeedMps = feel.mover.walkSpeedMps,
						.crouchSpeedMps = feel.mover.crouchSpeedMps,
						.crouchWalkSpeedMps = feel.mover.crouchWalkSpeedMps,
						.jogSpeedMps = feel.mover.jogSpeedMps,
						.sprintSpeedMps = feel.mover.sprintSpeedMps,
					});

					if (smoothAllowed) {
						const auto teleportCarry = bus.QueryTeleportCarry(true);
						const auto pendingExitVel = bus.ConsumePendingExitVelocity();
						if (!rt.wasSmoothDriving) {
							if (viewCarrySample) {
								rt.smoothMover.SyncFromActual(capX, capY, viewCarrySample->velX, viewCarrySample->velY);
							} else {
								rt.smoothMover.SyncFromActual(capX, capY, measuredVx, measuredVy);
							}
						} else {
							rt.smoothMover.ObserveCapsulePosition(capX, capY, deltaTime, teleportCarry.active);
						}
						if (pendingExitVel.hasVelocity) {
							rt.smoothMover.SeedVelocity(pendingExitVel.velX, pendingExitVel.velY);
						}
						if (teleportCarry.hasVelocity) {
							rt.smoothMover.SeedVelocity(teleportCarry.velX, teleportCarry.velY);
						}
						RootMotionDrive rmDrive = animation.rootMotion;
						const bool crouchStop = rmDrive.mode == RootMotionMode::kCrouchStopFacing;
						if ((rmDrive.mode == RootMotionMode::kStopFacing || crouchStop) &&
						    (!driving || !continuing || powerTargetAim || !holsteredActive || sneaking != crouchStop ||
						     gaitOut.movementLocked || teleportCarry.active || pendingExitVel.hasVelocity)) {
							rmDrive = {};
						}
						if (holsteredActive && powerTargetAim) {
							smoothOut = rt.smoothMover.StepStrafe(
								input.moveX, input.moveY,
								gaitOut.movementLocked ? 0.0f : gaitOut.targetSpeedMps,
								camWorldYaw, deltaTime, moverCfg, sneaking, rmDrive);
							smoothOut.yawVelRadS = ComputeTargetCastAimYawVel(camWorldYaw, actorHeading, deltaTime);
						} else if (holsteredActive) {
							smoothOut = rt.smoothMover.Step(
								input.moveX, input.moveY,
								gaitOut.sprinting, gaitOut.walkMode,
								camWorldYaw, actorHeading, deltaTime, moverCfg, sneaking, rmDrive,
								gaitOut.effectiveSpeedScale, gaitOut.SpeedOverride());
						} else {
							const float strafeSurf = NativeSurfaceScale(surface, vanillaOutSpeed);
							smoothOut = rt.smoothMover.StepStrafe(
								input.moveX, input.moveY,
								gaitOut.movementLocked ? 0.0f : (vanillaOutSpeed * strafeSurf),
								camWorldYaw, deltaTime, moverCfg, sneaking, rmDrive);
						}
						rt.wasSmoothDriving = true;
					} else {
						rt.smoothMover.SyncFromActual(capX, capY, measuredVx, measuredVy);
						rt.wasSmoothDriving = false;

						if (!holsteredActive || osfMoveLocked || nativeOverride) {
							rt.math.Reset();
							smoothOut.velX = measuredVx;
							smoothOut.velY = measuredVy;
							smoothOut.speed = std::hypot(measuredVx, measuredVy);
							smoothOut.yawVelRadS = (powerTargetAim && !osfMoveLocked && !osfDecision.blocksLocomotion && !IsExternalMovementYielded())
								? ComputeTargetCastAimYawVel(camWorldYaw, actorHeading, deltaTime)
								: 0.0f;
							smoothOut.inReversalBrake = false;
							smoothOut.inReversalPivot = false;
						} else if (powerTargetAim) {
							rt.math.Reset();
							smoothOut.velX = measuredVx;
							smoothOut.velY = measuredVy;
							smoothOut.speed = std::hypot(measuredVx, measuredVy);
							smoothOut.yawVelRadS = ComputeTargetCastAimYawVel(camWorldYaw, actorHeading, deltaTime);
							smoothOut.inReversalBrake = false;
							smoothOut.inReversalPivot = false;
						} else {
							const auto step = rt.math.Step(
								input.moveX, input.moveY, gaitOut.sprinting,
								camWorldYaw, actorHeading, measuredVx, measuredVy, deltaTime);
							smoothOut.velX = measuredVx;
							smoothOut.velY = measuredVy;
							smoothOut.speed = std::hypot(measuredVx, measuredVy);
							smoothOut.yawVelRadS = (inputMag <= 0.08f) ? 0.0f : (step.deltaHeadingRad / deltaTime);
							smoothOut.inReversalBrake = step.inReversalBrake;
							smoothOut.inReversalPivot = step.inReversalBrake;
						}
					}

					if (smoothAllowed && std::isfinite(smoothOut.velX) && std::isfinite(smoothOut.velY)) {
						rt.viewCarry.Record(nowNs, Perspective::kThirdPerson,
							smoothOut.velX, smoothOut.velY, capX, capY, rt.gaitResolver.IsAnalogJogLatched());
						sample.hasVelocity = true;
						sample.braking = earlyRelease || (inputMag <= 0.08f && smoothOut.speed > 0.08f);
						sample.velX = smoothOut.velX;
						sample.velY = smoothOut.velY;
						sample.stopHeading = smoothOut.stopHeading;
						sample.releasedKey = earlyRelease ? key : 0;
						if (holsteredActive && !powerTargetAim) {
							sample.moverState = rt.smoothMover.CapturePredictionState();
							sample.hasMoverState = sample.moverState.valid;
						}
#if OSF_LOCOMOTION_DEV_TELEMETRY
						sample.trace.filterQpc = nowFilterQpc.QuadPart;
						sample.trace.nativeSpeed = vanillaOutSpeed;
						sample.trace.movementLocked = gaitOut.movementLocked;
						sample.trace.earlyRelease = earlyRelease;
						sample.trace.cmdVelX = smoothOut.velX;
						sample.trace.cmdVelY = smoothOut.velY;
						sample.trace.stopHeading = smoothOut.stopHeading.target;
#endif
					}

					SteeringState steering{
						.walkMode = gaitOut.walkMode,
						.sprinting = gaitOut.sprinting,
						.speedScale = gaitOut.effectiveSpeedScale,
					};
					if (holsteredActive) {
						steering.reversalBrake = smoothOut.inReversalBrake;
						steering.reversalPivot = smoothOut.inReversalPivot;
						steering.committedTurnSign = smoothOut.committedTurnSign;
						steering.activeTurnSign = smoothOut.activeTurnSign;
						steering.targetSpeedMps = gaitOut.SpeedOverride();
					}
					// Smoothing goes live with this publication, so its command must already be in place.
					rt.cmdVelX.store(smoothOut.velX, std::memory_order_relaxed);
					rt.cmdVelY.store(smoothOut.velY, std::memory_order_relaxed);
					rt.groundMovementLocked.store(gaitOut.movementLocked, std::memory_order_relaxed);
					rt.movement.PublishTick(deltaTime, sample, steering, smoothAllowed);
#if OSF_LOCOMOTION_DIAGNOSTIC
					if (smoothAllowed) Telemetry::DiagLog::Get().filterSmooth.fetch_add(1u, std::memory_order_relaxed);
					Telemetry::DiagLog::Get().lastCmdSpeed.store(smoothOut.speed, std::memory_order_relaxed);
#endif
				}

				if (holsteredActive && (!nativeOverride || (powerTargetAim && !osfMoveLocked && !osfDecision.blocksLocomotion && !IsExternalMovementYielded()))) {
					*reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset) = smoothOut.yawVelRadS;
				} else if (aimCatchUpActive && !nativeOverride && !osfMoveLocked && !osfDecision.blocksLocomotion) {
					ApplyCombatAimCatchUp(outBytes, camera, camWorldYaw, actorHeading, deltaTime, inputMag, measuredVx, measuredVy);
				}
			}

			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] PlayerCharacter::FilterMovementData",
					kPlayerFilterVtbl, 1, Modified };
				return hook;
			}
		};
	}

	void CollectMovementFilterHooks(std::vector<REL::IHook*>& out)
	{
		out.push_back(&FilterMovementData::Original());
		out.push_back(&FilterCanPickIdle::Original());
		out.push_back(&PlayerApplyMovement::Original());
		out.push_back(&ArbiterSetDelta::Original());
		out.push_back(&CommitMovementDelta::Original());
	}
}
