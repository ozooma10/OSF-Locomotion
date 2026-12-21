#include "Movement/DirectionalState.h"

#include "API/CharacterBus.h"
#include "Audio/FootstepAudioBridge.h"
#include "State/ActorState.h"
#include "State/InterOp.h"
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
				const auto previous = move;
				{
					OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirApplyMovement);
					move = { .active = true };
				}
				const REX::TScopeExit restore{ [&move, previous]() noexcept { move = previous; } };
				return Original()(sink, motionData);
			}
		};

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
					auto* player = RE::PlayerCharacter::GetSingleton();
					const bool specialInput = input.IsHeld(Input::Action::kJump) ||
					                          rt.nativeMovementOverride.load(std::memory_order_relaxed) ||
					                          IsExternalMovementYielded();

					if (player && !specialInput) {
						const float actorHeading = Wrap2Pi(player->data.angle.z + dRot[2]);
						const bool useSmooth =
							(holsteredActive
								? rt.smoothMoverAllowed.load(std::memory_order_relaxed)
								: rt.combatSmoothAllowed.load(std::memory_order_relaxed)) &&
							rt.smoothValid.load(std::memory_order_relaxed);

						if (useSmooth) {
							move.smoothGround = holsteredActive;
							const float cmdVx = rt.cmdVelX.load(std::memory_order_relaxed);
							const float cmdVy = rt.cmdVelY.load(std::memory_order_relaxed);
							SmoothMover::WorldDeltaToActorLocal(
								cmdVx * dt, cmdVy * dt, actorHeading, dPos[0], dPos[1]);
						} else if (holsteredActive && !rt.osfMovementLocked.load(std::memory_order_relaxed)) {
							const float stepDist = std::hypot(dPos[0], dPos[1]);
							const float inputMag = std::hypot(input.moveX, input.moveY);
							if (inputMag > 0.08f && stepDist > 1e-6f) {
								const float camWorldYaw = rt.hasCamWorldYaw.load(std::memory_order_acquire)
									? rt.camWorldYaw.load(std::memory_order_relaxed)
									: actorHeading;
								const float desiredWorldYaw = Wrap2Pi(camWorldYaw + std::atan2(input.moveX, input.moveY));
								const float headingErr = WrapPi(desiredWorldYaw - actorHeading);
								if (std::abs(headingErr) > 0.005f) {
									dPos[0] = std::sin(headingErr) * stepDist;
									dPos[1] = std::cos(headingErr) * stepDist;
								}
							}
						}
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
							           (Audio::Footsteps::IsGravDashActive() || rt.slideHeadingLock.load(std::memory_order_relaxed)) &&
							           rt.active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow() &&
							           !rt.interactionFacingBlocked.load(std::memory_order_relaxed) &&
							           !(API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_YieldMovement)) {
								// Hold the launch heading during a dash or combat slide while keeping native displacement.
								dRot[2] = 0.0f;
							}
						}
					}

					const bool aiming = rt.powerTargetAimActive.load(std::memory_order_relaxed);
					const bool canTurn = !rt.osfMovementLocked.load(std::memory_order_relaxed) &&
						!rt.groundMovementLocked.load(std::memory_order_relaxed);
					const bool checkAim = aiming && canTurn && Audio::Footsteps::IsPowerTargetAimActive() &&
						rt.hasCamWorldYaw.load(std::memory_order_acquire);
					const bool checkStop = !aiming && canTurn && rt.hasStopHeading.load(std::memory_order_acquire);
					bool appliedSmoothThisCall = false;
					if (!handledExternalDrive && (!move.appliedDelta || checkStop || checkAim)) {
						const bool holsteredActive = rt.active.load(std::memory_order_relaxed);
						const bool combatSmoothActive = !holsteredActive && rt.combatSmoothActive.load(std::memory_order_relaxed);
						if ((holsteredActive || combatSmoothActive) && IsInThirdPersonCameraNow()) {
							const auto* player = RE::PlayerCharacter::GetSingleton();
							if (player && actor == static_cast<const void*>(player)) {
								const auto input = Input::ReadSnapshot();
								const bool specialInput = input.IsHeld(Input::Action::kJump) ||
								                          rt.nativeMovementOverride.load(std::memory_order_relaxed) ||
								                          IsExternalMovementYielded();
								const bool useSmooth =
									(holsteredActive
										? rt.smoothMoverAllowed.load(std::memory_order_relaxed)
										: rt.combatSmoothAllowed.load(std::memory_order_relaxed)) &&
									rt.smoothValid.load(std::memory_order_relaxed);
								if (!specialInput && useSmooth) {
									const float dt = ResolveCommitDt(deltaTime);
									if (checkAim && holsteredActive && State::WeaponState(*player) == 0u) {
										const auto camera = rt.camWorldYaw.load(std::memory_order_relaxed);
										const auto turn = ComputeTargetCastAimYawVel(camera, player->data.angle.z, dt) * dt;
										CommitHeadingDelta(turn, dRot[2], move.appliedDelta, dPos[0], dPos[1]);
									} else if (checkStop && holsteredActive) {
										const auto motion = Directional::ReadAuthoritativeMotion();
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
									}
								}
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
						std::scoped_lock lock{ rt.motionLock };
						auto& trace = rt.motion.trace;
						if (trace.filterQpc && now.QuadPart >= trace.filterQpc) {
							trace.commitQpc = now.QuadPart;
							trace.commitLocalX = dPos[0];
							trace.commitLocalY = dPos[1];
							trace.commitHeading = heading;
						}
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
			std::byte* outBytes,
			float      camWorldYaw,
			float      actorHeading,
			float      deltaTime,
			float      inputMag,
			float      measuredVx,
			float      measuredVy) noexcept
		{
			auto& rt = Runtime();
			bool snapAlignNow = rt.combatSnapAlignActive.load(std::memory_order_relaxed);
			if (snapAlignNow && std::abs(WrapPi(camWorldYaw - actorHeading)) <= 0.05f) {
				std::scoped_lock l{ rt.stateLock };
				rt.lowered360Ctrl.NotifySnapAligned();
				rt.combatSnapAlignActive.store(false, std::memory_order_relaxed);
				snapAlignNow = false;
			}
			auto* angVelZPtr = reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset);
			*angVelZPtr = ComputeCombatStationaryAimAngVel(
				camWorldYaw,
				actorHeading,
				*angVelZPtr,
				deltaTime,
				/*isAimingOrDrawing=*/true,
				rt.cameraFreeOrbiting.load(std::memory_order_relaxed),
				inputMag,
				std::hypot(measuredVx, measuredVy),
				/*allowMovingSnap=*/snapAlignNow,
				/*maxCatchUpRateRadS=*/snapAlignNow ? 12.0f : 8.0f);
		}

		RootMotionDrive ResolveFreshRootMotionLocked(const RootMotionSlot& rmSnap) noexcept
		{
			if (rmSnap.drive.mode == RootMotionMode::kNone) {
				return {};
			}
			auto& rt = Runtime();
			if (rt.qpcInvFreq <= 0.0) {
				LARGE_INTEGER freq{};
				QueryPerformanceFrequency(&freq);
				rt.qpcInvFreq = (freq.QuadPart > 0) ? (1.0 / static_cast<double>(freq.QuadPart)) : 0.0;
			}
			LARGE_INTEGER nowQpc{};
			QueryPerformanceCounter(&nowQpc);
			const double ageSec = (rmSnap.qpc != 0 && rt.qpcInvFreq > 0.0)
				? static_cast<double>(nowQpc.QuadPart - rmSnap.qpc) * rt.qpcInvFreq
				: 1.0;
			return (ageSec >= -0.01 && ageSec <= 0.12) ? rmSnap.drive : RootMotionDrive{};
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

				auto& rt = Runtime();
				auto& bus = API::CharacterBus::GetSingleton();
				const auto extDrive = bus.QueryActiveMovementDrive();
				const bool holsteredActive = rt.active.load(std::memory_order_relaxed);
				const bool combatSmoothActive = !holsteredActive && rt.combatSmoothActive.load(std::memory_order_relaxed);
				const bool aimCatchUpActive = !holsteredActive && rt.combatAimCatchUpActive.load(std::memory_order_relaxed);
				const bool inThirdPerson = IsInThirdPersonCameraNow();

				if (!extDrive.active && ((!holsteredActive && !combatSmoothActive && !aimCatchUpActive) || !inThirdPerson)) {
					rt.lastFilterDt.store(deltaTime, std::memory_order_relaxed);
					return;
				}

				auto input = Input::ReadSnapshot();
				const float actorHeading = Wrap2Pi(player->data.angle.z);
				const float camWorldYaw = rt.hasCamWorldYaw.load(std::memory_order_acquire)
					? rt.camWorldYaw.load(std::memory_order_relaxed)
					: actorHeading;
				const float measuredVx = rt.velX.load(std::memory_order_relaxed);
				const float measuredVy = rt.velY.load(std::memory_order_relaxed);
				const float inputMag = std::hypot(input.moveX, input.moveY);
				rt.lastFilterDt.store(deltaTime, std::memory_order_relaxed);
				LARGE_INTEGER nowFilterQpc{};
				QueryPerformanceCounter(&nowFilterQpc);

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
						rt.wasSmoothDriving = false;
					}
					rt.cmdVelX.store(seedVx, std::memory_order_relaxed);
					rt.cmdVelY.store(seedVy, std::memory_order_relaxed);
					rt.smoothValid.store(false, std::memory_order_relaxed);
					PublishMotion(nowFilterQpc.QuadPart, deltaTime);
					rt.inReversalBrake.store(false, std::memory_order_relaxed);
					rt.inReversalPivot.store(false, std::memory_order_relaxed);
					return;
				}
				if ((!holsteredActive && !combatSmoothActive && !aimCatchUpActive) || !inThirdPerson) {
					PublishMotion(nowFilterQpc.QuadPart, deltaTime);
					return;
				}

				const bool weaponDrawnNow = State::WeaponState(*player) != 0u;
				const bool sneaking = rt.sneaking.load(std::memory_order_relaxed);
				const bool nativeSprinting = State::IsSprinting(*player);
				const bool nativeOverride = rt.nativeMovementOverride.load(std::memory_order_relaxed) ||
				                            IsExternalMovementYielded();
				const bool powerTargetAim = holsteredActive && !weaponDrawnNow && rt.powerTargetAimActive.load(std::memory_order_relaxed);

				if (!holsteredActive && !combatSmoothActive) {
					PublishMotion(nowFilterQpc.QuadPart, deltaTime);
					if (aimCatchUpActive && !nativeOverride && !osfMoveLocked && !osfDecision.blocksLocomotion) {
						ApplyCombatAimCatchUp(outBytes, camWorldYaw, actorHeading, deltaTime, inputMag, measuredVx, measuredVy);
					}
					return;
				}

				const bool smoothAllowed =
					!osfDecision.blocksLocomotion &&
					!nativeOverride &&
					(holsteredActive
						? rt.smoothMoverAllowed.load(std::memory_order_relaxed)
						: rt.combatSmoothAllowed.load(std::memory_order_relaxed)) &&
					!input.IsHeld(Input::Action::kJump);

				RootMotionSlot rmSnap{};
				if (smoothAllowed) {
					std::scoped_lock rml{ rt.rmLock };
					rmSnap = rt.rmSlot;
				}

				const auto surface = bus.QuerySurfaceModifier().motion;
				const float rawSpeedMultScale = ReadPlayerSpeedMultScale(player);
				const bool driving = smoothAllowed && !osfMoveLocked && !extDrive.active && rawSpeedMultScale > 0.01f;
				const auto key = driving ? input.held.buttons.ReleaseId() : std::uint16_t{ 0 };
				const bool continuing = driving && rt.smoothValid.load(std::memory_order_relaxed);
				const bool confirmedNeutral = continuing && key && vanillaOutSpeed == 0.0f &&
				                              ConfirmKeyboardRelease(input.held.buttons);

				SmoothMover::StepOutput smoothOut{};
				GaitSpeedResolver::Output gaitOut{};
				Directional::AuthoritativeMotionSample sample{};
#if OSF_LOCOMOTION_DEV_TELEMETRY
				sample.trace.inputX = input.moveX;
				sample.trace.inputY = input.moveY;
#endif
				{
					std::scoped_lock l{ rt.stateLock };
					const auto& feel = rt.settings.Active()->profile;
					auto moverCfg = feel.mover;
					surface.ApplyTo(moverCfg);
					const bool earlyRelease = rt.releaseGuard.Update(key, vanillaOutSpeed,
						continuing && rt.wasSmoothDriving && rt.smoothMover.Speed() > 0.0f, confirmedNeutral);
					if (earlyRelease) {
						input.moveX = input.moveY = 0.0f;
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

					const float capX = player->data.location.x;
					const float capY = player->data.location.y;

					if (smoothAllowed) {
						const auto teleportCarry = bus.QueryTeleportCarry(true);
						const auto pendingExitVel = bus.ConsumePendingExitVelocity();
						if (!rt.wasSmoothDriving) {
							rt.smoothMover.SyncFromActual(capX, capY, measuredVx, measuredVy);
						} else {
							rt.smoothMover.ObserveCapsulePosition(capX, capY, deltaTime, teleportCarry.active);
						}
						if (pendingExitVel.hasVelocity) {
							rt.smoothMover.SeedVelocity(pendingExitVel.velX, pendingExitVel.velY);
						}
						if (teleportCarry.hasVelocity) {
							rt.smoothMover.SeedVelocity(teleportCarry.velX, teleportCarry.velY);
						}
						RootMotionDrive rmDrive = ResolveFreshRootMotionLocked(rmSnap);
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
					PublishMotion(nowFilterQpc.QuadPart, deltaTime, sample);
				}

				rt.sprinting.store(gaitOut.sprinting, std::memory_order_relaxed);
				rt.walkMode.store(gaitOut.walkMode, std::memory_order_relaxed);
				rt.liveSpeedScale.store(gaitOut.effectiveSpeedScale, std::memory_order_relaxed);
				rt.groundMovementLocked.store(gaitOut.movementLocked, std::memory_order_relaxed);
				rt.desiredTargetSpeed.store(
					holsteredActive ? gaitOut.SpeedOverride() : -1.0f,
					std::memory_order_relaxed);

				const bool slideHeadingLock = holsteredActive &&
					rt.slideHeadingLock.load(std::memory_order_relaxed) &&
					!osfMoveLocked && !osfDecision.blocksLocomotion && !IsExternalMovementYielded();
				if (holsteredActive && (!nativeOverride || slideHeadingLock || (powerTargetAim && !osfMoveLocked && !osfDecision.blocksLocomotion && !IsExternalMovementYielded()))) {
					*reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset) = smoothOut.yawVelRadS;
				} else if (aimCatchUpActive && !nativeOverride && !osfMoveLocked && !osfDecision.blocksLocomotion) {
					ApplyCombatAimCatchUp(outBytes, camWorldYaw, actorHeading, deltaTime, inputMag, measuredVx, measuredVy);
				}

				rt.cmdVelX.store(smoothOut.velX, std::memory_order_relaxed);
				rt.cmdVelY.store(smoothOut.velY, std::memory_order_relaxed);
				rt.smoothValid.store(smoothAllowed, std::memory_order_relaxed);
				if (holsteredActive) {
					rt.inReversalBrake.store(smoothOut.inReversalBrake, std::memory_order_relaxed);
					rt.inReversalPivot.store(smoothOut.inReversalPivot, std::memory_order_relaxed);
					rt.committedTurnSign.store(smoothOut.committedTurnSign, std::memory_order_relaxed);
					rt.activeTurnSign.store(smoothOut.activeTurnSign, std::memory_order_relaxed);
				} else {
					rt.inReversalBrake.store(false, std::memory_order_relaxed);
					rt.inReversalPivot.store(false, std::memory_order_relaxed);
					rt.committedTurnSign.store(0.0f, std::memory_order_relaxed);
					rt.activeTurnSign.store(0.0f, std::memory_order_relaxed);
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
