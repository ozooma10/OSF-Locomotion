#include "Movement/DirectionalState.h"

#include "API/CharacterBus.h"
#include "Math/LocomotionMath.h"
#include "State/InterOp.h"
#include "Telemetry/RuntimeProfiler.h"
#include "Telemetry/TelemetryObserver.h"
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
#	include "Telemetry/ControllerTrace.h"
#endif

#include <Windows.h>
#ifdef ERROR
#undef ERROR
#endif

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <intrin.h>

namespace OSF::Locomotion::Movement::DirectionalDetail
{
	namespace
	{
		using ControllerPosition = void(void*, float*, bool);

		void ApplyExternal3DMoveState(void* ctrl, void* moveInput) noexcept
		{
			if (!CurrentPlayerMove().active || !ctrl || !moveInput) {
				return;
			}
			auto& rt = Runtime();
			auto& bus = API::CharacterBus::GetSingleton();
			const auto extDrive = bus.QueryActiveMovementDrive();
			const bool wants3D =
				!rt.osfMovementLocked.load(std::memory_order_relaxed) &&
				extDrive.active &&
				((extDrive.flags & (kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ)) != 0u);
			auto* ctrlBytes = reinterpret_cast<std::byte*>(ctrl);
			auto* inputBytes = reinterpret_cast<std::byte*>(moveInput);
			if (wants3D) {
				*reinterpret_cast<std::uint8_t*>(inputBytes + kMoveInputAllowVerticalOffset) = 1u;
				*reinterpret_cast<std::uint8_t*>(ctrlBytes + kCharCtrlUseFull3DVelOffset) = 1u;
				*reinterpret_cast<float*>(ctrlBytes + kCharCtrlFallTimeOffset) = 0.0f;

				const bool rising = !rt.extDrive3DActive.exchange(true, std::memory_order_acq_rel);
				if (rising) {
					rt.extDriveLeftGround.store(false, std::memory_order_relaxed);
				}

				// Stay airborne until OverrideZ ends so OnGround never snaps at ledge edges.
				const auto curState = *reinterpret_cast<const std::uint32_t*>(ctrlBytes + kCharCtrlStateOffset);
				bool leftGround = rt.extDriveLeftGround.load(std::memory_order_relaxed);
				if (!leftGround && ((curState == kCharStateInAir) || (std::abs(extDrive.velWorld[2]) > 0.05f))) {
					leftGround = true;
					rt.extDriveLeftGround.store(true, std::memory_order_relaxed);
				}
				if (leftGround) {
					*reinterpret_cast<std::uint32_t*>(ctrlBytes + kCharCtrlFlagsOffset) &= ~kCharFlagSupported;
					if (curState != kCharStateInAir) {
						*reinterpret_cast<std::uint32_t*>(ctrlBytes + kCharCtrlDesiredStateOffset) = kCharStateInAir;
					} else {
						auto* desiredState = reinterpret_cast<std::uint32_t*>(ctrlBytes + kCharCtrlDesiredStateOffset);
						if (*desiredState == kCharStateOnGround) {
							*desiredState = kCharStateNone;
						}
					}
				}

				rt.lastExtDriveActiveNs.store(Math::NowSteadyNs(), std::memory_order_relaxed);
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (rising && rt.ext3DDriveLogCount.fetch_add(1u, std::memory_order_relaxed) < 12u) {
					const auto* dPos = reinterpret_cast<const float*>(inputBytes + 0x10);
					const float moveDt = *reinterpret_cast<const float*>(inputBytes + 0x20);
					const auto useFixed = *reinterpret_cast<const std::uint8_t*>(inputBytes + 0x29);
					REX::INFO("[Directional] 3D Havok drive ENGAGED: vel=({:+.2f},{:+.2f},{:+.2f}) dPos=({:+.3f},{:+.3f},{:+.3f}) dt={:.4f} fixed={} st={}",
						extDrive.velWorld[0], extDrive.velWorld[1], extDrive.velWorld[2],
						dPos[0], dPos[1], dPos[2], moveDt, useFixed, curState);
				}
#else
				(void)rising;
#endif
			} else {
				if (extDrive.active) {
					rt.lastExtDriveActiveNs.store(Math::NowSteadyNs(), std::memory_order_relaxed);
				}
				if (rt.extDrive3DActive.exchange(false, std::memory_order_acq_rel)) {
					rt.extDriveLeftGround.store(false, std::memory_order_relaxed);
					*reinterpret_cast<std::uint8_t*>(ctrlBytes + kCharCtrlUseFull3DVelOffset) = 0u;
				}
			}
		}

		// Match Move (0x1423ADDB9) and Actor (0x141913589) clock & offset-adjusted position.
		struct ControllerClock
		{
			std::uint32_t steps;
			float stepDt;
			float remainder;
		};

		bool ReadControllerClock(void* ctrl, ControllerClock& clock)
		{
			using World = const std::byte* (*)(void*);
			auto** vt = *static_cast<void***>(ctrl);
			const auto* world = reinterpret_cast<World>(vt[0x2A8 / sizeof(void*)])(ctrl);
			if (!world) {
				return false;
			}
			clock.steps = *reinterpret_cast<const std::uint32_t*>(world + 0x7E8);
			clock.stepDt = *reinterpret_cast<const float*>(world + 0x7D4);
			clock.remainder = *reinterpret_cast<const float*>(world + 0x7DC);
			return true;
		}

		void ReadControllerPosition(void* ctrl, float* out)
		{
			auto** vt = *static_cast<void***>(ctrl);
			reinterpret_cast<ControllerPosition*>(vt[0x238 / sizeof(void*)])(ctrl, out, true);
		}

		void PrepareGroundSync(void* ctrl, bool hasInput)
		{
			auto& rt = Runtime();
			const auto& move = CurrentPlayerMove();
			const auto tag = hasInput ? reinterpret_cast<std::uintptr_t>(ctrl) : 0;
			rt.pendingSmoothMove.store(move.smoothGround, std::memory_order_relaxed);
			const bool missed = rt.pendingGroundSync.exchange(tag, std::memory_order_acq_rel) != 0;
			if (missed || !tag || !move.smoothGround) {
				std::scoped_lock lock{ rt.stateLock };
				if (missed || !tag || tag != rt.groundController) rt.groundPosition.Reset();
				if (!move.smoothGround && !rt.groundPosition.HasDelay()) {
					rt.pendingGroundSync.store(0, std::memory_order_release);
					rt.groundPosition.Reset();
				}
			}
		}

		// Only the post-step sync reads corrected XY; leave all other proxy callers untouched.
		struct ProxyPosition
		{
			static auto& Original()
			{
				static REL::THookVFT<ControllerPosition> hook{ "[Directional] bhkCharProxyController::GetInterpolatedPosition",
					kProxyControllerVtbl, 73, Modified };
				return hook;
			}

			static void Modified(void* ctrl, float* out, bool offset) noexcept
			{
				auto& rt = Runtime();
				try {
					Original()(ctrl, out, offset);
					if (!ctrl || !out || !offset ||
						reinterpret_cast<std::uintptr_t>(_ReturnAddress()) != rt.actorSyncReturn ||
						rt.pendingGroundSync.load(std::memory_order_acquire) != reinterpret_cast<std::uintptr_t>(ctrl)) {
						return;
					}

					ControllerClock clock{};
					alignas(16) float end[4]{};
					const bool unlocked = !rt.osfMovementLocked.load(std::memory_order_relaxed);
					const bool eligible = rt.pendingSmoothMove.load(std::memory_order_relaxed) &&
						rt.active.load(std::memory_order_relaxed) &&
						rt.movement.Smoothing() &&
						unlocked &&
						!rt.animation.Read().nativeMovementOverride &&
						*reinterpret_cast<const std::uint32_t*>(static_cast<const std::byte*>(ctrl) + kCharCtrlStateOffset) == 0 &&
						ReadControllerClock(ctrl, clock);
					if (eligible) {
						ReadControllerPosition(ctrl, end);
					}

					// Never call into CharacterBus under stateLock.
					const bool traversal = !eligible && unlocked &&
						(API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_TakeOverVanillaMantle);
					std::scoped_lock lock{ rt.stateLock };
					auto tag = reinterpret_cast<std::uintptr_t>(ctrl);
					if (!rt.pendingGroundSync.compare_exchange_strong(tag, 0)) {
						return;
					}
					if (tag != rt.groundController) {
						rt.groundController = tag;
						rt.groundPosition.Reset();
					}
					if (!eligible && !traversal) {
						rt.groundPosition.Reset();
						return;
					}
					const GroundPosition::XY native{ out[0], out[1] };
					const auto xy = traversal ?
						rt.groundPosition.ReleaseToTraversal(native, rt.lastFilterDt.load(std::memory_order_relaxed)) :
						rt.groundPosition.Sample({ end[0], end[1] }, native, clock.steps, clock.stepDt,
							clock.remainder, rt.groundMovementLocked.load(std::memory_order_relaxed));
					if (xy) {
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
						std::scoped_lock traceLock{ Telemetry::controllerTraceLock };
						auto& trace = Telemetry::lastControllerTrace;
						trace.interpolated = true;
						trace.projectedX = out[0];
						trace.projectedY = out[1];
#endif
						out[0] = xy->x;
						out[1] = xy->y;
					}
				} catch (...) {
					rt.pendingGroundSync.store(0, std::memory_order_release);
					static std::atomic_flag reported{};
					if (!reported.test_and_set()) {
						REX::WARN("[Directional] Ground synchronization interrupted in the proxy position hook");
					}
				}
			}
		};

#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
		std::uint32_t TraceControllerMove(REL::THook<std::uint32_t(void*, void*)>& original, void* controller, void* moveInput, const RE::PlayerCharacter* player)
		{
			ControllerClock clock{};
			if (!ReadControllerClock(controller, clock)) {
				return original(controller, moveInput);
			}

			Telemetry::ControllerTrace sample{};
			LARGE_INTEGER now{};
			QueryPerformanceCounter(&now);
			sample.qpc = now.QuadPart;
			const auto* input = static_cast<const std::byte*>(moveInput);
			const auto* ctrl = static_cast<const std::byte*>(controller);
			sample.steps = clock.steps;
			sample.stepDt = clock.stepDt;
			sample.remainder = clock.remainder;
			sample.inputDt = *reinterpret_cast<const float*>(input + 0x20);
			sample.inputX = *reinterpret_cast<const float*>(input + 0x10);
			sample.inputY = *reinterpret_cast<const float*>(input + 0x14);
			sample.actorX = player->data.location.x;
			sample.actorY = player->data.location.y;
			ReadControllerPosition(controller, sample.before);
			const auto result = original(controller, moveInput);
			ReadControllerPosition(controller, sample.after);
			sample.controllerDt = *reinterpret_cast<const float*>(ctrl + 0xC8);
			sample.desiredX = *reinterpret_cast<const float*>(ctrl + 0x100);
			sample.desiredY = *reinterpret_cast<const float*>(ctrl + 0x104);
			std::scoped_lock lock{ Telemetry::controllerTraceLock };
			Telemetry::lastControllerTrace = sample;
			return result;
		}
#endif

		struct ControllerMove
		{
			using Hook = REL::THook<std::uint32_t(void*, void*)>;

			static Hook& OriginalPrimary()
			{
				static Hook hook{ "[Directional] ActorCharMove::BhkCharCtrlMove primary (CALL5)",
					kActorCharMoveId, 0x79D, Modified<OriginalPrimary> };
				return hook;
			}

			static Hook& OriginalSecondary()
			{
				static Hook hook{ "[Directional] ActorCharMove::BhkCharCtrlMove secondary (CALL5)",
					kActorCharMoveId, 0xB2E, Modified<OriginalSecondary> };
				return hook;
			}

			static Hook& OriginalEcs()
			{
				static Hook hook{ "[Directional] CommitMovementDelta::BhkCharCtrlMove ECS (CALL5)",
					kCommitMoveHelperId, 0x9DA, Modified<OriginalEcs> };
				return hook;
			}

			template <auto Original>
			static std::uint32_t Modified(void* ctrl, void* moveInput)
			{
				if (CurrentPlayerMove().active) {
					{
						OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirCharCtrlMove);
						ApplyExternal3DMoveState(ctrl, moveInput);
						PrepareGroundSync(ctrl, moveInput != nullptr);
					}
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (ctrl && moveInput && Telemetry::Observer::IsCapturing() &&
					    ctrl == ReadPlayerCharController(player)) {
						return TraceControllerMove(Original(), ctrl, moveInput, player);
					}
#endif
				}
				return Original()(ctrl, moveInput);
			}
		};

		// Only the native mantle sync writes the full-3D flag; jump and boost yield for the entire lease.
		struct ExternalMantle
		{
			using Hook = REL::THook<bool(void*, std::uint64_t)>;

			static Hook& OriginalSync()
			{
				static Hook hook{ "[Directional] UpdateMantleState::HasGraphFlag(IsMantling) (CALL5)",
					kTryStartMantleCallerId, 0x1C5, Modified<OriginalSync, true> };
				return hook;
			}

			static Hook& OriginalJump()
			{
				static Hook hook{ "[Directional] JumpHandler::HasGraphFlag(IsMantling) (CALL5)",
					kJumpHandlerId, 0x81, Modified<OriginalJump, false> };
				return hook;
			}

			static Hook& OriginalJetpackActive()
			{
				static Hook hook{ "[Directional] JetpackSM::Active::HasGraphFlag(IsMantling) (CALL5)",
					kJetpackStateActiveId, 0x113, Modified<OriginalJetpackActive, false> };
				return hook;
			}

			static Hook& OriginalJetpackEffect()
			{
				static Hook hook{ "[Directional] JetpackEffect::HasGraphFlag(IsMantling) (CALL5)",
					kJetpackEffectId, 0x14C, Modified<OriginalJetpackEffect, false> };
				return hook;
			}

			template <auto Original, bool Require3DVel>
			static bool Modified(void* graphHolder, std::uint64_t flagMask)
			{
				const bool active = Require3DVel ? IsExternal3DTraversalActive() : IsExternalTraversalOwned();
				if (flagMask == kGraphFlagIsMantling && graphHolder && active) {
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && graphHolder == static_cast<const RE::IAnimationGraphManagerHolder*>(player)) {
						return true;
					}
				}
				return Original()(graphHolder, flagMask);
			}
		};

		// Each boost pulse turns the raw stick by the actor's heading, which is the camera only while
		// the body faces it. In 360 the body faces its travel, so a held back key would boost forward.
		struct JetpackThrustHeading
		{
			static auto& Original()
			{
				static REL::THook<void(float*, float*, float)> hook{ "[Directional] JetpackEffect::StartThrust::SinCos (CALL5)",
					kJetpackStartThrustId, 0x22E, Modified };
				return hook;
			}

			static void Modified(float* sine, float* cosine, float negatedHeading)
			{
				const auto& rt = Runtime();
				if (rt.active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow()) {
					if (const auto cameraYaw = rt.movement.Camera().worldYaw) {
						negatedHeading = -*cameraYaw;
					}
				}
				Original()(sine, cosine, negatedHeading);
			}
		};

		struct InAirState
		{
			static auto& Original()
			{
				static REL::THook hook{ "[Directional] InAir::update::GetCharState(Guard3D) (CALL5)",
					kInAirUpdateId, 0x14B, Modified };
				return hook;
			}

			static std::uint32_t Modified(void* charContext)
			{
				if (charContext && IsExternal3DTraversalActive()) {
					auto* ctrlBytes = reinterpret_cast<std::byte*>(charContext) - kCharCtrlContextOffset;
					const auto* playerCtrl = ReadPlayerCharController(RE::PlayerCharacter::GetSingleton());
					if (playerCtrl && static_cast<void*>(ctrlBytes) == playerCtrl) {
						// Counteract InAir::update @ 0x1423f17c7 clearing +0x4B4 before OnGround::update runs.
						*reinterpret_cast<std::uint8_t*>(ctrlBytes + kCharCtrlUseFull3DVelOffset) = 1u;
					}
				}
				return Original()(charContext);
			}
		};

		struct TryStartMantle
		{
			static auto& Original()
			{
				static REL::THook hook{ "[Directional] PlayerCharacter::TryStartMantle (CALL5)",
					kTryStartMantleCallerId, 0x49D, Modified };
				return hook;
			}

			static void Modified(void* playerObject)
			{
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (player && playerObject == static_cast<const void*>(player) && State::InterOp::GameplayReady()) {
					auto& bus = API::CharacterBus::GetSingleton();
					const std::uint32_t leaseMask = bus.ActiveLeaseMask();
					if ((leaseMask & kOSFLease_TakeOverVanillaMantle) != 0u) {
						return;
					}
					const bool hasExternalTraversal =
						bus.QueryActiveMovementDrive().active ||
						((leaseMask & kOSFLease_YieldFullBodyPose) != 0u);
					auto& rt = Runtime();
					if (hasExternalTraversal) {
						rt.lastExtDriveActiveNs.store(Math::NowSteadyNs(), std::memory_order_relaxed);
						return;
					}
					const std::uint64_t lastNs = rt.lastExtDriveActiveNs.load(std::memory_order_relaxed);
					if (lastNs != 0ull) {
						const std::uint64_t nowNs = Math::NowSteadyNs();
						if (nowNs >= lastNs && (nowNs - lastNs) <= 250'000'000ull) {
							return;
						}
					}
				}
				Original()(playerObject);
			}
		};
	}

	void CollectHavokTraversalHooks(std::vector<REL::IHook*>& out)
	{
		out.push_back(&ProxyPosition::Original());
		out.push_back(&ControllerMove::OriginalPrimary());
		out.push_back(&ControllerMove::OriginalSecondary());
		out.push_back(&ControllerMove::OriginalEcs());
		out.push_back(&TryStartMantle::Original());
		out.push_back(&ExternalMantle::OriginalSync());
		out.push_back(&InAirState::Original());
		out.push_back(&ExternalMantle::OriginalJump());
		out.push_back(&ExternalMantle::OriginalJetpackActive());
		out.push_back(&ExternalMantle::OriginalJetpackEffect());
		out.push_back(&JetpackThrustHeading::Original());
	}
}
