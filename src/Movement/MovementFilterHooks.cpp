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
		// Input can beat the next pose by a tick. Drop both the step and
		// its facing before either the strafe mover or ApplyMovement sees it.
		[[nodiscard]] bool InterruptsPivot(const Input::Snapshot& input) noexcept
		{
			return !HasActiveMoveInput(std::hypot(input.moveX, input.moveY)) ||
				input.IsHeld(Input::Action::kJump) || input.IsHeld(Input::Action::kPrimaryAttack) ||
				input.IsHeld(Input::Action::kSecondaryAttack) || input.IsHeld(Input::Action::kMelee) ||
				input.IsHeld(Input::Action::kAltAttack);
		}

		void ReadMeleeMotion(RE::PlayerCharacter& player, PlayerMove& move) noexcept
		{
			auto& rt = Runtime();
			const auto animation = rt.animation.Read();
			// The native attack itself holds facing as kBlockInteractionEnd.
			if ((!animation.meleeStep.active && !animation.meleeFacing.active) || !animation.rigCompatible ||
			    (animation.facingBlockers & ~kBlockInteractionEnd) != 0u ||
			    State::WeaponState(player) != 3u || State::IsInPairedAnimation(player) ||
			    !IsInThirdPersonCameraNow() || !IsPlayerOnGround(&player)) {
				return;
			}
			const auto input = Input::ReadSnapshot();
			if (input.IsHeld(Input::Action::kJump)) return;
			if (animation.meleeFacing.pivot && InterruptsPivot(input)) return;
			const auto* main = RE::Main::GetSingleton();
			const auto leases = API::CharacterBus::GetSingleton().ActiveLeaseMask();
			if (!main || main->isGameMenuPaused || (leases & (kOSFLease_YieldMovement | kOSFLease_YieldFullBodyPose)) ||
			    Audio::Footsteps::IsGravDashActive() || Audio::Footsteps::IsExternalGlideActive()) {
				return;
			}

			// The filter may have yielded before querying the scene while steering was off.
			const auto query = State::InterOp::QueryOSFPlaybackOn(&player);
			const auto scene = EvaluateOsfPlayback(query.flags, query.hasDetailedFlags, query.legacyPlaying);
			if (scene.blocksLocomotion || scene.locksMovement) return;
			if (animation.meleeFacing.active && rt.active.load(std::memory_order_relaxed) && rt.movement.Camera().meleeOrbit) {
				move.meleeFacing = animation.meleeFacing;
			}
			if (animation.meleeStep.travelYaw && (!animation.combatSmoothAllowed || animation.nativeMovementOverride ||
				rt.groundMovementLocked.load(std::memory_order_relaxed))) return;
			move.meleeStep = animation.meleeStep;
			if (animation.lightPace != 1.f && move.meleeStep.travelYaw) {
				move.meleeStep = animation.DrivenStep(HasActiveMoveInput(std::hypot(input.moveX, input.moveY)),
					input.IsHeld(Input::Action::kSecondaryAttack) || State::IsSprinting(player));
			}
		}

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
				auto* player = RE::PlayerCharacter::GetSingleton();
				if (!player || !motionData || sink != static_cast<const RE::BSTEventSink<RE::BSTransformDeltaEvent>*>(player) || !State::InterOp::GameplayReady()) {
					return Original()(sink, motionData);
				}

				auto& move = CurrentPlayerMove();
				const auto previous = move;
				{
					OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirApplyMovement);
					const auto step = ResolveMoveStep(*reinterpret_cast<const float*>(
						static_cast<const std::byte*>(motionData) + kMotionDataDeltaTimeOffset));
					move = {
						.active = step.has_value(),
						.seated = State::IsSittingOrSleeping(*player),
						.dt = step.value_or(0.0f),
					};
					if (move.active && !move.seated) ReadMeleeMotion(*player, move);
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
						const auto& drive = move.ResolveDrive(API::CharacterBus::GetSingleton().Core(), Math::NowSteadyNs());
						if ((drive.active && move.ApplyTranslation(Wrap2Pi(player->data.angle.z + dRot[2]), dPos)) ||
						    move.ApplyMeleeStep(dPos, player->data.angle.z + dRot[2])) {
							Original()(arbiter, dPos, dRot);
							return;
						}
					}
				}

				const bool combatSmoothActive = rt.combatSmoothActive.load(std::memory_order_relaxed);
				const bool holsteredActive = !combatSmoothActive && rt.active.load(std::memory_order_relaxed);
				if (move.active && !move.seated && dPos && dRot && (holsteredActive || combatSmoothActive) &&
				    IsInThirdPersonCameraNow()) {
					move.appliedDelta = true;
					const float dt = move.dt;
					const auto input = Input::ReadSnapshot();
					const auto animation = rt.animation.Read();
					auto* player = RE::PlayerCharacter::GetSingleton();
					const bool specialInput = input.IsHeld(Input::Action::kJump) ||
					                          animation.BlocksSteering() ||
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
							Telemetry::DiagLog::Count(Telemetry::DiagLog::kMoveApplied);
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
				} else if (move.active && !move.seated && dPos && dRot) {
					if (TryApplyFirstPersonDelta(RE::PlayerCharacter::GetSingleton(), move.dt, dPos, dRot)) {
						move.appliedDelta = true;
						move.smoothGround = false;
						Telemetry::DiagLog::Count(Telemetry::DiagLog::kMoveApplied);
					}
				}
				Original()(arbiter, dPos, dRot);
			}
		};

		// Touchdown can commit motion directly without passing through the delta arbiter.
		struct CommitMovementDelta
		{
			static auto& Original()
			{
				static REL::THook hook{ "[Directional] ApplyMovement::CommitMovementDelta (CALL5)",
					kApplyMovementId, 0x899, Modified };
				return hook;
			}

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
					bool handledDrive = false;
					if (!rt.osfMovementLocked.load(std::memory_order_relaxed)) {
						const auto* player = RE::PlayerCharacter::GetSingleton();
						if (player && actor == static_cast<const void*>(player)) {
							const auto& extDrive = move.ResolveDrive(API::CharacterBus::GetSingleton().Core(), Math::NowSteadyNs());
							move.FaceMelee(player->data.angle.z, dRot[2], dPos);
							if (extDrive.active) {
								const float dt = move.dt;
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
								move.ApplyTranslation(Wrap2Pi(player->data.angle.z + dRot[2]), dPos);
								move.smoothGround = false;
								handledDrive = true;
							} else if (move.ApplyMeleeStep(dPos, player->data.angle.z + dRot[2])) {
								handledDrive = true;
							} else if (Audio::Footsteps::IsGravDashActive() &&
							           rt.active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow() &&
							           animation.facingBlockers == 0u &&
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
					const bool checkCut = !aiming && canTurn && rt.movement.HasCutHeading();
					bool appliedSmoothThisCall = false;
					const bool ownsTravel = !handledDrive && !move.seated;
					if (ownsTravel && (!move.appliedDelta || checkStop || checkCut || aimYaw)) {
						const bool combatSmoothActive = rt.combatSmoothActive.load(std::memory_order_relaxed);
						const bool holsteredActive = !combatSmoothActive && rt.active.load(std::memory_order_relaxed);
						if ((holsteredActive || combatSmoothActive) && IsInThirdPersonCameraNow()) {
							const auto* player = RE::PlayerCharacter::GetSingleton();
							if (player && actor == static_cast<const void*>(player)) {
								const auto input = Input::ReadSnapshot();
								const bool specialInput = input.IsHeld(Input::Action::kJump) ||
								                          animation.BlocksSteering() ||
								                          IsExternalMovementYielded();
								const bool useSmooth =
									(holsteredActive ? animation.smoothMoverAllowed : animation.combatSmoothAllowed) &&
									rt.movement.Smoothing();
								if (!specialInput && useSmooth) {
									const float dt = move.dt;
									if (aimYaw && holsteredActive && State::WeaponState(*player) == 0u) {
										const auto turn = ComputeTargetCastAimYawVel(*aimYaw, player->data.angle.z, dt) * dt;
										CommitHeadingDelta(turn, dRot[2], move.appliedDelta, dPos[0], dPos[1]);
									} else if (checkCut && holsteredActive) {
										// Without a stick the game drops the turn of the filter, and on the run it can slow it.
										const auto motion = Directional::ReadMovement().motion;
										if (motion.hasVelocity && motion.cutHeading) {
											CommitHeadingDelta(WrapPi(*motion.cutHeading - player->data.angle.z), dRot[2],
												move.appliedDelta, dPos[0], dPos[1]);
										}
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
										Telemetry::DiagLog::Count(Telemetry::DiagLog::kMoveApplied);
									}
								}
							}
						} else if (!move.appliedDelta) {
							const auto* player = RE::PlayerCharacter::GetSingleton();
							if (player && actor == static_cast<const void*>(player) &&
							    TryApplyFirstPersonDelta(player, move.dt, dPos, dRot)) {
								move.smoothGround = false;
								appliedSmoothThisCall = true;
								Telemetry::DiagLog::Count(Telemetry::DiagLog::kMoveApplied);
							}
						}
					}

					// Scale native movement (including first person) by active surface modifiers when bypassing SmoothMover.
					if (ownsTravel && !move.appliedDelta && !appliedSmoothThisCall &&
					    !rt.osfMovementLocked.load(std::memory_order_relaxed) && !IsExternalMovementYielded()) {
						const auto surface = API::CharacterBus::GetSingleton().QuerySurfaceModifier();
						if (surface.active) {
							const auto* player = RE::PlayerCharacter::GetSingleton();
							if (player && actor == static_cast<const void*>(player)) {
								const auto input = Input::ReadSnapshot();
								if (!input.IsHeld(Input::Action::kJump)) {
									const float dt = move.dt;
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

		// Stack-only inputs for one filter call. Both perspectives resolve the same
		// surface and gait settings before generating their own movement commands.
		struct GroundFilter
		{
			DirectionalRuntime& rt;
			API::CharacterBus& bus;
			RE::PlayerCharacter& player;
			float deltaTime;
			float vanillaOutSpeed;
			OsfPlaybackDecision osfDecision;
			float actorHeading;
			Input::Snapshot input = Input::ReadSnapshot();
			CameraState camera = rt.movement.Camera();
			float inputMag = std::hypot(input.moveX, input.moveY);
			std::uint8_t weaponState = State::WeaponState(player);
			bool weaponDrawnNow = weaponState != 0u;
			bool sneaking = rt.sneaking.load(std::memory_order_relaxed);
			bool nativeSprinting = State::IsSprinting(player);
			std::uint64_t nowNs = Math::NowSteadyNs();
			SurfaceMotion surface = bus.QuerySurfaceModifier().motion;
			float rawSpeedMultScale = ReadPlayerSpeedMultScale(&player, nowNs);

			GaitSpeedResolver::Input Gait(const Config::FeelProfile& feel, float magnitude, bool sprinting) const
			{
				return {
					.inputMag = magnitude,
					.usingGamepadStick = input.usingGamepadStick,
					.sprinting = sprinting,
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
				};
			}

			void FirstPerson()
			{
				const float capX = player.data.location.x;
				const float capY = player.data.location.y;
				const bool paused = (RE::Main::GetSingleton() && RE::Main::GetSingleton()->isGameMenuPaused);
				const auto settings = rt.movement.Settings();
				const bool canDriveFP = rt.movement.CanDriveFirstPerson(State::InterOp::GameplayReady());
				const bool enableLowered = settings && settings->profile.enableLoweredWeapon360;
				const bool isAiming = weaponDrawnNow &&
				                      (ProbePlayerNativeAiming(&player) || input.IsHeld(Input::Action::kSecondaryAttack));
				const bool combatBusy = weaponDrawnNow &&
				                        (input.IsHeld(Input::Action::kPrimaryAttack) ||
				                         input.IsHeld(Input::Action::kMelee) ||
				                         input.IsHeld(Input::Action::kAltAttack));

				const auto blockers = FirstPersonBlockers({
					.canDriveAdaptive = canDriveFP,
					.inFirstPerson = true,
					.paused = paused,
					.externalDriveActive = false,
					.externalMovementYielded = IsExternalMovementYielded(),
					.osfBlocksLocomotion = osfDecision.blocksLocomotion,
					.osfMovementLocked = osfDecision.locksMovement,
					.jumpHeld = input.IsHeld(Input::Action::kJump),
					.onGround = IsPlayerOnGround(&player),
					.seated = State::IsSittingOrSleeping(player),
					.paralyzed = player.IsParalyzed(),
					.specialStateBlocked = rt.fpSpecialStateBlocked.load(std::memory_order_relaxed),
					.weaponState = weaponState,
					.enableLoweredWeapon360 = enableLowered,
					.isWeaponLowered = rt.fpWeaponLoweredAllowed.load(std::memory_order_relaxed),
					.isAiming = isAiming,
					.combatBusy = combatBusy,
					.speedScale = rawSpeedMultScale,
				});
				const bool fpGateAllowed = blockers == 0;
				if (Telemetry::DiagLog::Detailed()) {
					Telemetry::DiagLog::Record(Telemetry::DiagLog::kFirstPersonBlockers, blockers);
				}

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
					rt.fpControl.Reset();
					rt.firstPersonActive.store(false, std::memory_order_relaxed);
					rt.movement.PublishYieldedTick(deltaTime);
					return;
				}

				const auto& feel = activeSettings->profile;
				const bool earlyRelease = rt.fpReleaseGuard.Update(key, vanillaOutSpeed,
					rt.fpControl.Driving() && rt.fpMover.Speed() > 0.0f, confirmedNeutral);
				if (earlyRelease) {
					input.moveX = input.moveY = 0.0f;
				}
				const float effectiveInputMag = earlyRelease ? 0.0f : inputMag;

				const bool hasInput = HasActiveMoveInput(effectiveInputMag);
				const auto start = rt.fpControl.Begin(hasInput, vanillaOutSpeed);
				if (start == FirstPersonControl::Start::kYield) {
					rt.firstPersonActive.store(false, std::memory_order_relaxed);
					rt.movement.PublishYieldedTick(deltaTime);
					return;
				}

				if (start == FirstPersonControl::Start::kSeed) {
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
				const auto gaitOut = rt.fpGaitResolver.Resolve(Gait(feel, effectiveInputMag,
					nativeSprinting && input.moveY > 0.10f));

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

				const bool activeCmd = rt.fpControl.Finish(hasInput, gaitOut.movementLocked, fpOut);
				rt.firstPersonDirty.store(true, std::memory_order_release);
				rt.cmdVelX.store(fpOut.velX, std::memory_order_relaxed);
				rt.cmdVelY.store(fpOut.velY, std::memory_order_relaxed);
				rt.firstPersonActive.store(activeCmd, std::memory_order_relaxed);
				Telemetry::DiagLog::Count(Telemetry::DiagLog::kFilterFirstPerson, activeCmd);
				Telemetry::DiagLog::Record(Telemetry::DiagLog::kCommandSpeed, fpOut.speed);
				if (activeCmd) {
					rt.viewCarry.Record(nowNs, Perspective::kFirstPerson,
						fpOut.velX, fpOut.velY, capX, capY, rt.fpGaitResolver.IsAnalogJogLatched());
				}
				rt.movement.PublishYieldedTick(deltaTime);
			}

			// Called with stateLock held on every tick that can steer, so that the assist knows the stick before a cut begins.
			[[nodiscard]] std::optional<SaberAssist::Drive> SteerSaberCut(
				const SmoothMover::Config& mover, float runMps, float camWorldYaw)
			{
				constexpr std::uint64_t kLatestNs = 200'000'000;
				if (const auto swing = std::exchange(rt.saberSwing, std::nullopt); swing && nowNs < swing->beganNs + kLatestNs) {
					rt.saberAssist.Start(*swing->cut, static_cast<float>(nowNs - swing->beganNs) * 1e-9f);
				}
				return rt.saberAssist.Step({
					.dt = deltaTime,
					.at = { player.data.location.x, player.data.location.y },
					.velocity = { rt.smoothMover.VelX(), rt.smoothMover.VelY() },
					.heading = actorHeading,
					.stick = Math::Turned({ input.moveX, input.moveY }, camWorldYaw),
					.cameraYaw = camWorldYaw,
					.runMps = runMps,
					.enemies = rt.saberEnemies.At(nowNs),
				}, mover);
			}

			void EndSaberCut() noexcept
			{
				rt.saberSwing.reset();
				if (rt.saberAssist.Active()) rt.saberAssist.Stop();
			}

			// Called with stateLock held so movement readers get the command and its matching settings together.
			void PublishThirdPerson(const SmoothMover::StepOutput& smoothOut, const GaitSpeedResolver::Output& gaitOut,
				const MotionSample& sample, bool holsteredActive, bool smoothAllowed)
			{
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
				Telemetry::DiagLog::Count(Telemetry::DiagLog::kFilterSmooth, smoothAllowed);
				Telemetry::DiagLog::Record(Telemetry::DiagLog::kCommandSpeed, smoothOut.speed);
			}

			void ThirdPerson(std::byte* outBytes, bool holsteredActive, bool aimCatchUpActive)
			{
				const auto animation = rt.animation.Read();
				const bool stalePivot = animation.meleeFacing.pivot && InterruptsPivot(input);
				const float measuredVx = animation.capsuleVelX;
				const float measuredVy = animation.capsuleVelY;
				const float camWorldYaw = camera.worldYaw.value_or(actorHeading);
				const bool yielded = IsExternalMovementYielded();
				const bool nativeOverride = animation.BlocksSteering() || yielded;
				const bool powerTargetAim = holsteredActive && !weaponDrawnNow && animation.powerTargetAimActive;
				const bool canAim = powerTargetAim && !osfDecision.locksMovement && !osfDecision.blocksLocomotion && !yielded;

				const bool smoothAllowed =
					!osfDecision.blocksLocomotion && !osfDecision.locksMovement &&
					!nativeOverride &&
					(holsteredActive ? animation.smoothMoverAllowed : animation.combatSmoothAllowed) &&
					!input.IsHeld(Input::Action::kJump);

				const bool driving = smoothAllowed && rawSpeedMultScale > 0.01f;
				const auto key = driving ? input.held.buttons.ReleaseId() : std::uint16_t{ 0 };
				const bool continuing = driving && rt.movement.Smoothing();
				const bool confirmedNeutral = continuing && key && vanillaOutSpeed == 0.0f &&
				                              ConfirmKeyboardRelease(input.held.buttons);

				// Expiry can deliver a foreign action callback. Keep bus calls outside stateLock.
				const auto teleportCarry = smoothAllowed ? bus.QueryTeleportCarry(true) : API::TeleportCarrySnapshot{};
				const auto pendingExitVel = smoothAllowed ? bus.ConsumePendingExitVelocity() : API::ExitVelocitySnapshot{};
				const bool followLight = animation.lightPace != 1.f && driving && !holsteredActive &&
					weaponState == 3u && !sneaking && !nativeSprinting && !input.IsHeld(Input::Action::kSecondaryAttack) &&
					!teleportCarry.active && !teleportCarry.hasVelocity && !pendingExitVel.hasVelocity && IsPlayerOnGround(&player);
				SmoothMover::StepOutput smoothOut{};
				GaitSpeedResolver::Output gaitOut{};
				MotionSample sample{};
				std::optional<SaberAssist::Hit> saberHit;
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
					const float capX = player.data.location.x;
					const float capY = player.data.location.y;
					std::optional<ViewVelocityCarry::Sample> viewCarrySample;
					if (smoothAllowed && !rt.wasSmoothDriving) {
						viewCarrySample = rt.viewCarry.Consume(nowNs, Perspective::kThirdPerson, capX, capY);
						if (viewCarrySample) {
							rt.gaitResolver.SeedAnalogJogLatched(viewCarrySample->analogJogLatched);
						}
					}

					gaitOut = rt.gaitResolver.Resolve(Gait(feel, earlyRelease ? 0.0f : inputMag,
						nativeSprinting || input.IsHeld(Input::Action::kSprint)));

					if (smoothAllowed) {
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
						// The stick can be a tick or two ahead of the native speed. A scripted freeze lasts.
						constexpr float kStickLeadsSec = 0.05f;
						rt.saberLockedSec = gaitOut.movementLocked ? rt.saberLockedSec + deltaTime : 0.0f;
						const bool steersSaber = holsteredActive && driving && camera.saberAssist && !powerTargetAim && !sneaking &&
							!teleportCarry.active && rt.saberLockedSec <= kStickLeadsSec;
						const auto cut = steersSaber ? SteerSaberCut(moverCfg, gaitOut.targetSpeedMps, camWorldYaw) : std::nullopt;
						if (steersSaber) sample.cutSteps = rt.saberAssist.Steps();
						else EndSaberCut();
						saberHit = rt.saberAssist.TakeHit();
						if (cut) {
							smoothOut.velX = cut->velocity.x;
							smoothOut.velY = cut->velocity.y;
							smoothOut.speed = cut->velocity.Length();
							smoothOut.yawVelRadS = WrapPi(cut->heading - actorHeading) / deltaTime;
							rt.smoothMover.SyncFromActual(capX, capY, smoothOut.velX, smoothOut.velY);
							gaitOut.movementLocked = false;
							sample.cutHeading = cut->heading;
							sample.cutWalks = cut->walks;
						} else if (holsteredActive && powerTargetAim) {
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
							if (const auto exit = animation.meleeStep.ExitVelocity();
								exit && !stalePivot && !pendingExitVel.hasVelocity && !teleportCarry.active && !teleportCarry.hasVelocity &&
								!gaitOut.movementLocked && !earlyRelease && HasActiveMoveInput(inputMag)) {
								rt.smoothMover.SeedVelocity(exit->x, exit->y);
							}
							const float strafeSurf = NativeSurfaceScale(surface, vanillaOutSpeed);
							const float strafeSpeed = animation.CombatPace(vanillaOutSpeed * strafeSurf,
								weaponDrawnNow && !sneaking && !gaitOut.walkMode && !gaitOut.sprinting);
							smoothOut = rt.smoothMover.StepStrafe(
								input.moveX, input.moveY,
								gaitOut.movementLocked ? 0.0f :
									DrawnStrafeSpeed(strafeSpeed, gaitOut.targetSpeedMps, weaponDrawnNow && camera.drawCarry),
								camWorldYaw, deltaTime, moverCfg, sneaking, rmDrive,
								followLight && !gaitOut.sprinting ? animation.lightPace : 1.f);
						}
						rt.wasSmoothDriving = true;
					} else {
						EndSaberCut();
						rt.smoothMover.SyncFromActual(capX, capY, measuredVx, measuredVy);
						rt.wasSmoothDriving = false;

						smoothOut.velX = measuredVx;
						smoothOut.velY = measuredVy;
						smoothOut.speed = std::hypot(measuredVx, measuredVy);
						if (!holsteredActive || osfDecision.locksMovement || nativeOverride || powerTargetAim || osfDecision.blocksLocomotion) {
							rt.math.Reset();
							if (canAim) smoothOut.yawVelRadS = ComputeTargetCastAimYawVel(camWorldYaw, actorHeading, deltaTime);
						} else {
							const auto step = rt.math.Step(
								input.moveX, input.moveY, gaitOut.sprinting,
								camWorldYaw, actorHeading, measuredVx, measuredVy, deltaTime);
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
						sample.strideScale = smoothOut.strideScale;
						sample.stopHeading = smoothOut.stopHeading;
						sample.releasedKey = earlyRelease ? key : 0;
						if (holsteredActive && !powerTargetAim && !sample.cutHeading) {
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

					PublishThirdPerson(smoothOut, gaitOut, sample, holsteredActive, smoothAllowed);
				}
				if (saberHit) Telemetry::DiagLog::SaberCutHits(*saberHit);

				// Starfield picks the swing of the arms it poses by this speed, and it runs where we jog.
				const bool matchArmSwing = weaponDrawnNow ? !animation.loweredArmsRun : camera.scannerOpen;
				if (holsteredActive && matchArmSwing && smoothAllowed && gaitOut.targetSpeedMps > 0.0f) {
					*reinterpret_cast<float*>(outBytes + kMovementOutputSpeedOffset) =
						std::min(vanillaOutSpeed, gaitOut.targetSpeedMps);
				}

				if (camera.meleeOrbit && animation.meleeFacing.active && !stalePivot && !yielded &&
					!osfDecision.locksMovement && !osfDecision.blocksLocomotion) {
					*reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset) =
						animation.meleeFacing.Turn(actorHeading, deltaTime) / deltaTime;
				} else if (holsteredActive && (!nativeOverride || canAim)) {
					*reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset) = smoothOut.yawVelRadS;
				} else if (aimCatchUpActive && !nativeOverride && !osfDecision.locksMovement && !osfDecision.blocksLocomotion) {
					ApplyCombatAimCatchUp(outBytes, camera, camWorldYaw, actorHeading, deltaTime, inputMag, measuredVx, measuredVy);
				}
			}
		};

		void ApplyExternalDrive(DirectionalRuntime& rt, const RE::PlayerCharacter& player, std::byte* outBytes,
			const API::ActiveMovementDriveSnapshot& extDrive, float actorHeading, float deltaTime)
		{
			const auto animation = rt.animation.Read();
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
			const float seedVx = ((extDrive.flags & kOSFMoveDrive_OverrideXY) != 0u) ? extDrive.velWorld[0] : animation.capsuleVelX;
			const float seedVy = ((extDrive.flags & kOSFMoveDrive_OverrideXY) != 0u) ? extDrive.velWorld[1] : animation.capsuleVelY;
			{
				std::scoped_lock l{ rt.stateLock };
				rt.smoothMover.SyncFromActual(player.data.location.x, player.data.location.y, seedVx, seedVy);
				rt.fpControl.Reset();
				rt.viewCarry.Clear();
				rt.wasSmoothDriving = false;
			}
			rt.firstPersonActive.store(false, std::memory_order_relaxed);
			rt.cmdVelX.store(seedVx, std::memory_order_relaxed);
			rt.cmdVelY.store(seedVy, std::memory_order_relaxed);
			rt.movement.PublishExternalDriveTick(deltaTime);
		}

		struct FilterMovementData
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] PlayerCharacter::FilterMovementData",
					kPlayerFilterVtbl, 1, Modified };
				return hook;
			}

			static void Modified(void* thisPlus6A0, const void* inData, void* outData, float deltaTime)
			{
				Original()(thisPlus6A0, inData, outData, deltaTime);

				OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirFilterMovement);
				if (!State::InterOp::GameplayReady() || !thisPlus6A0 || !outData || !(deltaTime > 1e-4f && deltaTime < 0.25f)) {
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
				Telemetry::DiagLog::Count(Telemetry::DiagLog::kFilter);
				auto* outBytes = static_cast<std::byte*>(outData);
				const float vanillaOutSpeed = *reinterpret_cast<const float*>(outBytes + kMovementOutputSpeedOffset);
				Telemetry::DiagLog::Record(Telemetry::DiagLog::kGameSpeed, vanillaOutSpeed);

				auto& rt = Runtime();
				auto& bus = API::CharacterBus::GetSingleton();
				const auto extDrive = bus.QueryActiveMovementDrive();
				const bool combatSmoothActive = rt.combatSmoothActive.load(std::memory_order_relaxed);
				const bool holsteredActive = !combatSmoothActive && rt.active.load(std::memory_order_relaxed);
				const bool aimCatchUpActive = !holsteredActive && rt.combatAimCatchUpActive.load(std::memory_order_relaxed);
				const bool inThirdPerson = IsInThirdPersonCameraNow();
				const bool inFirstPerson = !inThirdPerson && IsInFirstPersonCameraNow();
				const bool fpAdaptiveReady = inFirstPerson && rt.fpAdaptiveReady.load(std::memory_order_acquire);

				rt.lastFilterDt.store(deltaTime, std::memory_order_relaxed);
				const bool thirdPersonReady = inThirdPerson && (holsteredActive || combatSmoothActive || aimCatchUpActive);
				if (!extDrive.active && !fpAdaptiveReady && !thirdPersonReady) {
					rt.firstPersonActive.store(false, std::memory_order_relaxed);
					rt.movement.PublishYieldedTick(deltaTime);
					return;
				}

				const float actorHeading = Wrap2Pi(player->data.angle.z);
				const auto osfQuery = State::InterOp::QueryOSFPlaybackOn(player);
				const auto scene = EvaluateOsfPlayback(
					osfQuery.flags, osfQuery.hasDetailedFlags, osfQuery.legacyPlaying, vanillaOutSpeed);
				rt.osfMovementLocked.store(scene.locksMovement, std::memory_order_relaxed);
				if (extDrive.active && !scene.blocksLocomotion && !scene.locksMovement) {
					ApplyExternalDrive(rt, *player, outBytes, extDrive, actorHeading, deltaTime);
					return;
				}
				if (!fpAdaptiveReady && !thirdPersonReady) {
					rt.firstPersonActive.store(false, std::memory_order_relaxed);
					rt.movement.PublishYieldedTick(deltaTime);
					return;
				}

				if (thirdPersonReady && !holsteredActive && !combatSmoothActive) {
					rt.movement.PublishYieldedTick(deltaTime);
					const auto animation = rt.animation.Read();
					if (!scene.locksMovement && !scene.blocksLocomotion && !animation.BlocksSteering() && !IsExternalMovementYielded()) {
						const auto camera = rt.movement.Camera();
						const auto input = Input::ReadSnapshot();
						ApplyCombatAimCatchUp(outBytes, camera, camera.worldYaw.value_or(actorHeading), actorHeading, deltaTime,
							std::hypot(input.moveX, input.moveY), animation.capsuleVelX, animation.capsuleVelY);
					}
					return;
				}

				GroundFilter filter{ rt, bus, *player, deltaTime, vanillaOutSpeed, scene, actorHeading };
				Telemetry::DiagLog::Record(Telemetry::DiagLog::kSpeedMultiplier, filter.rawSpeedMultScale);
				if (fpAdaptiveReady) filter.FirstPerson();
				else filter.ThirdPerson(outBytes, holsteredActive, aimCatchUpActive);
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
