#include "Telemetry/PlayerStateProbe.h"

#include "Animation/CombatTurnGate.h"
#include "Audio/FootstepAudioBridge.h"
#include "Movement/DirectionalMath.h"
#include "Movement/DirectionalState.h"
#include "OSF/LocomotionAPI.h"
#include "RE/P/ThirdPersonState.h"
#include "State/ActorState.h"
#include "State/EngineBindings.h"
#include "State/InterOp.h"
#include "Telemetry/GraphVarCache.h"
#include "Telemetry/RigMath.h"
#include "Telemetry/RuntimeProfiler.h"
#include "Telemetry/SpacesuitProbe.h"

#include <atomic>
#include <cmath>
#include <cstddef>

namespace OSF::Locomotion::Telemetry
{
	namespace
	{
		struct GraphVarNames
		{
			RE::BSFixedString speed{ "Speed" };
#if OSF_LOCOMOTION_DEV_TELEMETRY
			RE::BSFixedString currentSpeed{ "CurrentSpeed" };
			RE::BSFixedString direction{ "Direction" };
			RE::BSFixedString directionSmoothed{ "DirectionSmoothed" };
			RE::BSFixedString sprintState{ "iSyncSprintState" };
			RE::BSFixedString idleLocomotion{ "iSyncIdleLocomotion" };
#endif
			RE::BSFixedString isFirstPerson{ "bIsFirstPerson" };
			RE::BSFixedString inJumpState{ "bInJumpState" };
			RE::BSFixedString syncJumpState{ "iSyncJumpState" };
			RE::BSFixedString isTouchingGround{ "bIsTouchingGround" };
			RE::BSFixedString isInAir{ "bIsInAir" };
			RE::BSFixedString isLanding{ "bIsLanding" };
			RE::BSFixedString gravityScale{ "fGravityScale" };
			RE::BSFixedString isMantling{ "bIsMantling" };
			RE::BSFixedString syncGravity{ "iSyncGravity" };
			RE::BSFixedString state{ "iState" };
			RE::BSFixedString syncSwimState{ "iSyncSwimState" };
			RE::BSFixedString isInCover{ "bIsInCover" };
			RE::BSFixedString isEnteringCover{ "bIsEnteringCover" };
			RE::BSFixedString isExitingCover{ "bIsExitingCover" };
			RE::BSFixedString isSliding{ "bIsSliding" };
			RE::BSFixedString isBleedingOut{ "bIsBleedingOut" };
			RE::BSFixedString isStaggered{ "bIsStaggered" };
			RE::BSFixedString isFurnitureExit{ "bIsFurnitureExit" };
			RE::BSFixedString pairedLead{ "bPairedLead" };
			RE::BSFixedString animObjActive{ "AnimObjActive" };
			RE::BSFixedString hasAnimObjVisible{ "bHasAnimObjectVisible" };
			RE::BSFixedString leftHandCasting{ "bLeftHandCasting" };
			RE::BSFixedString rightHandCasting{ "bRightHandCasting" };
			RE::BSFixedString syncRelaxReadySneak{ "iSyncRelaxReadySneak" };
			RE::BSFixedString syncActorStance{ "iSyncActorStance" };
			RE::BSFixedString isGunDown{ "iIsGunDown" };
			RE::BSFixedString syncGunDown{ "iSyncGunDown" };
			RE::BSFixedString syncRelaxedReadyAlert{ "iSyncRelaxedReadyAlert" };
			RE::BSFixedString isSighted{ "iIsSighted" };
			RE::BSFixedString attackState{ "iAttackState0" };  // Punches, swings and shots
			RE::BSFixedString throwState{ "iAttackState2" };   // Grenades and mines
			RE::BSFixedString isBlocking{ "bIsBlocking" };
		};

		enum GraphSlot : std::size_t
		{
			// Absent variable probes are staggered by slot. Preserve their phases
			// when a variable that never backs off is read directly.
			kSlotInJumpState = 1,
			kSlotSyncJumpState,
			kSlotIsInAir = 4,
			kSlotSpeed = 7,
			kSlotIsMantling,
			kSlotIsInCover = 13,
			kSlotIsEnteringCover,
			kSlotIsExitingCover,
			kSlotIsSliding,
			kSlotIsBleedingOut,
			kSlotIsStaggered,
			kSlotIsFurnitureExit,
			kSlotPairedLead,
			kSlotAnimObjActive,
			kSlotHasAnimObjVisible,
			kSlotLeftHandCasting,
			kSlotRightHandCasting,
			kSlotIsSighted,
			kSlotIsGunDown,
			kSlotSyncGunDown,
			kSlotSyncRelaxedReadyAlert,
			kSlotAttackState,
			kSlotThrowState,
			kSlotIsBlocking,
			kSlotCount
		};

		GraphVarCache<kSlotCount> g_graphVarCache{};
		std::atomic_bool          g_prevSliding{ false };

		const GraphVarNames& VarNames()
		{
			// Intentionally leaked so process teardown never frees BSFixedString into a destroyed pool.
			static const auto* const instance = new GraphVarNames();
			return *instance;
		}

		void ReadCameraInfo(
			const Movement::CameraState& view,
			std::uint32_t&               outState,
			float&                       outYaw,
			float&                       outPitch) noexcept
		{
			outState = 999u;
			outYaw = 0.0f;
			outPitch = 0.0f;
			auto* cam = RE::PlayerCamera::GetSingleton();
			if (!cam) {
				return;
			}
			for (std::uint32_t i = 0; i < RE::CameraState::kTotal; ++i) {
				if (cam->currentState == cam->cameraStates[i]) {
					outState = i;
					break;
				}
			}
			if (view.worldPitch) {
				outPitch = *view.worldPitch;
			} else if (const auto* camRoot = cam->cameraRoot.get()) {
				const auto& fwd = camRoot->world.rotate.entry[1];
				if (std::isfinite(fwd.x) && std::isfinite(fwd.y) && std::isfinite(fwd.z)) {
					const float horiz = std::hypot(fwd.x, fwd.y);
					if (horiz > 1e-4f || std::abs(fwd.z) > 1e-4f) {
						outPitch = std::atan2(fwd.z, horiz);
					}
				}
			}
			if (view.worldYaw) {
				outYaw = *view.worldYaw;
				return;
			}
			if (outState != RE::CameraState::kThirdPerson) {
				if (const auto* camRoot = cam->cameraRoot.get()) {
					const auto& fwd = camRoot->world.rotate.entry[1];
					if (std::isfinite(fwd.x) && std::isfinite(fwd.y) && std::hypot(fwd.x, fwd.y) > 1e-4f) {
						outYaw = Movement::Wrap2Pi(std::atan2(fwd.x, fwd.y));
						return;
					}
				}
			}
			const auto* tp = cam->cameraStates[RE::CameraState::kThirdPerson];
			if (State::IsThirdPersonState(tp)) {
				outYaw = Movement::Wrap2Pi(static_cast<const RE::ThirdPersonState*>(tp)->currentYaw);
			}
		}
	}

	bool QueryGraphSneakingFallback(const RE::IAnimationGraphManagerHolder* holder) noexcept
	{
		if (!holder) {
			return false;
		}
		const auto& vars = VarNames();
		std::int32_t iv = 0;
		// ActorStateController.agx combiner output: 0=relaxed, 1=ready, 2=sneak, 3=alert.
		if (holder->GetGraphVariableImplInt(vars.syncRelaxReadySneak, iv)) {
			return iv == 2;
		}
		if (holder->GetGraphVariableImplInt(vars.syncActorStance, iv)) {
			return iv == 1;
		}
		return false;
	}

	PlayerFrameSample ProbePlayerFrame(
		RE::PlayerCharacter*    player,
		const RE::BSFadeNode*   rootNode,
		const RE::BGSModelNode* modelNode,
		std::uint64_t           nowNs,
		bool                    hasCachedSneaking,
		bool                    cachedSneaking) noexcept
	{
		PlayerFrameSample s{};
		s.input = Input::ReadSnapshot();
		s.movement = Movement::Directional::ReadMovement();
		ReadCameraInfo(s.movement.camera, s.camState, s.camYaw, s.camPitch);

		s.isSprinting = State::IsSprinting(*player);
		s.isSittingOrSleeping = State::IsSittingOrSleeping(*player);
		s.isSettledInFurniture = State::IsSettledInFurniture(*player);
		s.weaponState = State::WeaponState(*player);
		const auto osfQuery = State::InterOp::QueryOSFPlaybackOn(player);
		const auto osfDecision = Movement::EvaluateOsfPlayback(
			osfQuery.flags, osfQuery.hasDetailedFlags, osfQuery.legacyPlaying);
		s.osfSceneActive = osfDecision.playing;
		s.osfBlocksLocomotion = osfDecision.blocksLocomotion;

		Animation::WeaponLoweredInput gunPosture{};
		gunPosture.weaponState = s.weaponState;
		s.isSneaking = hasCachedSneaking ? cachedSneaking : false;
		using CastState = Movement::PowerCast::State;
		const auto cast = Audio::Footsteps::AdvancePowerCast(nowNs, s.movement.motion.hasSimDt ? s.movement.motion.simDt : 0.0f);

		bool gvIsSliding = false;
		bool gvIsCasting = false;
		constexpr std::uint32_t kAbsentSlowReprobePeriod = 64u;
		Movement::DirectionalDetail::FirstPersonGraphSnapshot fpSnap{};
		const bool reusedFpGraph =
			(s.camState == RE::CameraState::kFirstPerson) &&
			Movement::DirectionalDetail::TryReadFreshFirstPersonGraph(player, nowNs, fpSnap);
		if (reusedFpGraph) {
			s.gvIsFirstPerson = 1;
			s.inJumpState = fpSnap.inJumpState;
			s.hasSyncJumpState = fpSnap.hasSyncJumpState;
			s.syncJumpState = fpSnap.syncJumpState;
			s.hasIsTouchingGround = fpSnap.hasIsTouchingGround;
			s.isTouchingGround = fpSnap.isTouchingGround;
			s.isInAir = fpSnap.isInAir;
			s.isLandingGraph = fpSnap.isLanding;
			s.hasGravityScale = fpSnap.hasGravityScale;
			s.nativeGravityScale = fpSnap.nativeGravityScale;
			s.isMantling = fpSnap.isMantling;
			s.isZeroG = fpSnap.isZeroG;
			s.isSwimming = fpSnap.isSwimming;
			s.isClimbingLadder = fpSnap.isClimbingLadder;
			s.isInCover = fpSnap.isInCover;
			gvIsSliding = fpSnap.gvIsSliding;
			s.isBleedingOut = fpSnap.isBleedingOut;
			s.isStaggered = fpSnap.isStaggered;
			s.isFurnitureExit = fpSnap.isFurnitureExit;
			s.isPairedAnim = fpSnap.isPairedAnim;
			s.animObjActive = fpSnap.animObjActive;
			gvIsCasting = fpSnap.gvIsCasting;
			if (const auto* holder = static_cast<const RE::IAnimationGraphManagerHolder*>(player)) {
				if (s.weaponState != 0u || !hasCachedSneaking) {
					OSF_PERF_SCOPE(PerfStage::kComposeGraphVarReads);
					const auto& vars = VarNames();
					const std::uint32_t gvFrame = g_graphVarCache.NextFrame();
					const bool weaponChanged = g_graphVarCache.WeaponChanged(s.weaponState);
					std::int32_t iv = 0;
					float fv = 0.0f;
					if (s.weaponState != 0u) {
						if (g_graphVarCache.ReadFloat(kSlotSpeed, *holder, vars.speed, fv, gvFrame, weaponChanged, kAbsentSlowReprobePeriod) && std::isfinite(fv)) {
							s.hasNativeSpeed = true;
							s.nativeSpeed = fv;
						}
						if (g_graphVarCache.ReadInt(kSlotIsSighted, *holder, vars.isSighted, iv, gvFrame, weaponChanged, kAbsentSlowReprobePeriod) && iv != 0) {
							gunPosture.isSighted = true;
						}
						if ((g_graphVarCache.ReadInt(kSlotIsGunDown, *holder, vars.isGunDown, iv, gvFrame, weaponChanged, kAbsentSlowReprobePeriod) && iv > 0) ||
						    (g_graphVarCache.ReadInt(kSlotSyncGunDown, *holder, vars.syncGunDown, iv, gvFrame, weaponChanged, kAbsentSlowReprobePeriod) && iv > 0)) {
							gunPosture.isGunDown = true;
						}
						if (g_graphVarCache.ReadInt(kSlotSyncRelaxedReadyAlert, *holder, vars.syncRelaxedReadyAlert, iv, gvFrame, weaponChanged, kAbsentSlowReprobePeriod)) {
							gunPosture.hasRelaxedReadyAlert = true;
							gunPosture.relaxedReadyAlert = iv;
						}
					}
					if (!hasCachedSneaking) {
						s.isSneaking = QueryGraphSneakingFallback(holder);
					}
				}
			}
		} else if (const auto* holder = static_cast<const RE::IAnimationGraphManagerHolder*>(player)) {
			OSF_PERF_SCOPE(PerfStage::kComposeGraphVarReads);
			const auto& vars = VarNames();
			const std::uint32_t gvFrame = g_graphVarCache.NextFrame();
			const bool weaponChanged = g_graphVarCache.WeaponChanged(s.weaponState);
			s.isClimbingLadder = Movement::DirectionalDetail::ProbeLadderClimb(*player);
			const bool actionTrigger = s.input.IsHeld(Input::Action::kActivate) || s.isSittingOrSleeping || s.isClimbingLadder || weaponChanged;
			const bool wasAirborne = g_graphVarCache.PrevAirborneOrLanding();
			const bool airTrigger = s.input.IsHeld(Input::Action::kJump) || wasAirborne;

			bool bv = false;
			std::int32_t iv = 0;
			float fv = 0.0f;

			// Fixed-type probes always run even after a failed read.
			if (holder->GetGraphVariableImplBool(vars.isFirstPerson, bv)) {
				s.gvIsFirstPerson = bv ? 1 : 0;
			}
			if (g_graphVarCache.ReadBool(kSlotInJumpState, *holder, vars.inJumpState, bv, gvFrame, airTrigger)) {
				s.inJumpState = bv;
			}
			if (g_graphVarCache.ReadInt(kSlotSyncJumpState, *holder, vars.syncJumpState, iv, gvFrame, airTrigger)) {
				s.hasSyncJumpState = true;
				s.syncJumpState = iv;
			}
			if (holder->GetGraphVariableImplBool(vars.isTouchingGround, bv)) {
				s.hasIsTouchingGround = true;
				s.isTouchingGround = bv;
			}
			if (g_graphVarCache.ReadBool(kSlotIsInAir, *holder, vars.isInAir, bv, gvFrame, airTrigger)) {
				s.isInAir = bv;
			}
			const bool airborneOrTouchdownCheck =
				s.inJumpState || s.isInAir || (s.hasSyncJumpState && s.syncJumpState != 0) ||
				(s.hasIsTouchingGround && !s.isTouchingGround) || wasAirborne;
			if (airborneOrTouchdownCheck && holder->GetGraphVariableImplBool(vars.isLanding, bv)) {
				s.isLandingGraph = bv;
			}
			g_graphVarCache.SetPrevAirborneOrLanding(
				s.inJumpState || s.isInAir || s.isLandingGraph ||
				(s.hasSyncJumpState && s.syncJumpState != 0) ||
				(s.hasIsTouchingGround && !s.isTouchingGround));

			std::int32_t curStateVal = -1;
			if (holder->GetGraphVariableImplInt(vars.state, iv)) {
				curStateVal = iv;
				if (iv == 6) s.isBleedingOut = true;
				if (iv == 7) s.isZeroG = true;
				if (iv == 8) s.isSwimming = true;
			}
			const bool stateChanged = g_graphVarCache.StateChanged(curStateVal);
			const bool forceAll = stateChanged || actionTrigger;

			const bool pollGravity = !g_graphVarCache.HasCachedGravity() || stateChanged || s.isZeroG || ((gvFrame & 15u) == 0u);
			if (pollGravity && holder->GetGraphVariableImplFloat(vars.gravityScale, fv) && std::isfinite(fv)) {
				g_graphVarCache.SetCachedGravityScale(fv);
			}
			if (g_graphVarCache.HasCachedGravity()) {
				s.hasGravityScale = true;
				s.nativeGravityScale = g_graphVarCache.CachedGravityScale();
			}

			if (s.weaponState != 0u) {
				if (g_graphVarCache.ReadFloat(kSlotSpeed, *holder, vars.speed, fv, gvFrame, weaponChanged) && std::isfinite(fv)) {
					s.hasNativeSpeed = true;
					s.nativeSpeed = fv;
				}
			}

			if (g_graphVarCache.ReadBool(kSlotIsMantling, *holder, vars.isMantling, bv, gvFrame, airTrigger || forceAll, kAbsentSlowReprobePeriod)) {
				s.isMantling = bv;
			}

			if (s.isZeroG || stateChanged || g_graphVarCache.CachedSyncGravity() == 1 || ((gvFrame & 7u) == 0u)) {
				if (holder->GetGraphVariableImplInt(vars.syncGravity, iv)) {
					g_graphVarCache.SetCachedSyncGravity(iv);
				}
			}
			if (g_graphVarCache.CachedSyncGravity() == 1 || (s.hasGravityScale && s.nativeGravityScale <= 0.02f)) {
				s.isZeroG = true;
				s.nativeGravityScale = 0.0f;
				s.hasGravityScale = true;
			}

			if (s.isSwimming || stateChanged || g_graphVarCache.CachedSyncSwim() != 0 || ((gvFrame & 7u) == 1u)) {
				if (holder->GetGraphVariableImplInt(vars.syncSwimState, iv)) {
					g_graphVarCache.SetCachedSyncSwim(iv);
				}
			}
			if (g_graphVarCache.CachedSyncSwim() != 0) {
				s.isSwimming = true;
			}

			if (g_graphVarCache.ReadFlag(kSlotIsInCover, *holder, vars.isInCover, gvFrame, forceAll, kAbsentSlowReprobePeriod) ||
			    g_graphVarCache.ReadFlag(kSlotIsEnteringCover, *holder, vars.isEnteringCover, gvFrame, forceAll, kAbsentSlowReprobePeriod) ||
			    g_graphVarCache.ReadFlag(kSlotIsExitingCover, *holder, vars.isExitingCover, gvFrame, forceAll, kAbsentSlowReprobePeriod)) {
				s.isInCover = true;
			}
			const bool slidePollNeeded =
				s.isSprinting || s.isSneaking || s.input.IsHeld(Input::Action::kSneak) ||
				stateChanged || g_prevSliding.load(std::memory_order_relaxed);
			if (slidePollNeeded &&
			    g_graphVarCache.ReadFlag(kSlotIsSliding, *holder, vars.isSliding, gvFrame, true, kAbsentSlowReprobePeriod)) {
				gvIsSliding = true;
			}
			if (!s.isBleedingOut &&
			    g_graphVarCache.ReadFlag(kSlotIsBleedingOut, *holder, vars.isBleedingOut, gvFrame, stateChanged, kAbsentSlowReprobePeriod)) {
				s.isBleedingOut = true;
			}
			if (g_graphVarCache.ReadFlag(kSlotIsStaggered, *holder, vars.isStaggered, gvFrame, stateChanged, kAbsentSlowReprobePeriod)) {
				s.isStaggered = true;
			}
			if (g_graphVarCache.ReadFlag(kSlotIsFurnitureExit, *holder, vars.isFurnitureExit, gvFrame, forceAll, kAbsentSlowReprobePeriod)) {
				s.isFurnitureExit = true;
			}
			if (g_graphVarCache.ReadFlag(kSlotPairedLead, *holder, vars.pairedLead, gvFrame, forceAll, kAbsentSlowReprobePeriod)) {
				s.isPairedAnim = true;
			}
			if (g_graphVarCache.ReadFlag(kSlotAnimObjActive, *holder, vars.animObjActive, gvFrame, forceAll, kAbsentSlowReprobePeriod) ||
			    g_graphVarCache.ReadFlag(kSlotHasAnimObjVisible, *holder, vars.hasAnimObjVisible, gvFrame, forceAll, kAbsentSlowReprobePeriod)) {
				s.animObjActive = true;
			}
			if (cast == CastState::kIdle &&
			    (g_graphVarCache.ReadFlag(kSlotLeftHandCasting, *holder, vars.leftHandCasting, gvFrame, stateChanged, kAbsentSlowReprobePeriod) ||
			     g_graphVarCache.ReadFlag(kSlotRightHandCasting, *holder, vars.rightHandCasting, gvFrame, stateChanged, kAbsentSlowReprobePeriod))) {
				gvIsCasting = true;
			}
			if (s.weaponState != 0u) {
				if (g_graphVarCache.ReadInt(kSlotIsSighted, *holder, vars.isSighted, iv, gvFrame, weaponChanged, kAbsentSlowReprobePeriod) && iv != 0) {
					gunPosture.isSighted = true;
				}
				if ((g_graphVarCache.ReadInt(kSlotIsGunDown, *holder, vars.isGunDown, iv, gvFrame, weaponChanged, kAbsentSlowReprobePeriod) && iv > 0) ||
				    (g_graphVarCache.ReadInt(kSlotSyncGunDown, *holder, vars.syncGunDown, iv, gvFrame, weaponChanged, kAbsentSlowReprobePeriod) && iv > 0)) {
					gunPosture.isGunDown = true;
				}
				if (g_graphVarCache.ReadInt(kSlotSyncRelaxedReadyAlert, *holder, vars.syncRelaxedReadyAlert, iv, gvFrame, weaponChanged, kAbsentSlowReprobePeriod)) {
					gunPosture.hasRelaxedReadyAlert = true;
					gunPosture.relaxedReadyAlert = iv;
				}
				const auto isSet = [&](GraphSlot slot, const RE::BSFixedString& name) {
					std::int32_t state = 0;
					return g_graphVarCache.ReadInt(slot, *holder, name, state, gvFrame, weaponChanged, kAbsentSlowReprobePeriod) && state != 0;
				};
				s.isAttackingOrBlocking =
					isSet(kSlotAttackState, vars.attackState) || isSet(kSlotThrowState, vars.throwState) ||
					g_graphVarCache.ReadFlag(kSlotIsBlocking, *holder, vars.isBlocking, gvFrame, weaponChanged, kAbsentSlowReprobePeriod);
			}
			if (!hasCachedSneaking) {
				s.isSneaking = QueryGraphSneakingFallback(holder);
			}
		}

		s.isWeaponLowered = Animation::IsWeaponLoweredPosture(gunPosture);
		const auto guarded = Audio::Footsteps::UpdateSlideAndCover(nowNs, gvIsSliding, s.isInCover,
			s.hasSyncJumpState && s.syncJumpState == 1);
		s.isSliding = guarded.sliding;
		g_prevSliding.store(s.isSliding);
		s.isInCover = guarded.inCover;
		s.isGravDashing = cast == CastState::kDash;
		s.isPowerCasting = gvIsCasting || cast == CastState::kCasting || cast == CastState::kAiming;
		s.isPowerTargetAim = cast == CastState::kAiming;
		if (s.hasSyncJumpState && s.syncJumpState == 0 && !s.isInAir && Audio::Footsteps::IsExternalGlideActive()) {
			Audio::Footsteps::ClearExternalGlide();
		}
		s.isExternalGlide = Audio::Footsteps::IsExternalGlideActive();
		{
			OSF_PERF_SCOPE(PerfStage::kComposeSpacesuitProbe);
			s.wearingSpacesuit = ProbeVisibleSpacesuit(rootNode, modelNode, nowNs);
		}

		std::uint32_t flags = kOSFInput_None;
		if (s.input.usingGamepadStick)                flags |= kOSFInput_UsingGamepad;
		if (s.input.IsHeld(Input::Action::kSprint))   flags |= kOSFInput_SprintHeld;
		if (s.input.IsHeld(Input::Action::kJump))     flags |= kOSFInput_JumpHeld;
		if (s.input.IsHeld(Input::Action::kSneak))    flags |= kOSFInput_CrouchHeld;
		if (s.input.IsHeld(Input::Action::kActivate)) flags |= kOSFInput_ActivateHeld;
		if (s.input.IsHeld(Input::Action::kDraw))     flags |= kOSFInput_DrawHeld;
		s.inputFlags = flags;
		return s;
	}

	void ResetPlayerStateProbeCache() noexcept
	{
		g_graphVarCache.Reset();
		g_prevSliding.store(false);
		Movement::DirectionalDetail::InvalidateFirstPersonGraphSnapshot();
	}

#if OSF_LOCOMOTION_DEV_TELEMETRY
	void ReadDevLocomotionGraphVars(
		const RE::IAnimationGraphManagerHolder* holder,
		RigMath::TelemetryRow&                  row) noexcept
	{
		if (!holder) {
			return;
		}
		const auto& vars = VarNames();
		float fv = 0.0f;
		std::int32_t iv = 0;
		if (holder->GetGraphVariableImplFloat(vars.speed, fv))             row.gvSpeed = fv;
		if (holder->GetGraphVariableImplFloat(vars.currentSpeed, fv))      row.gvCurrentSpeed = fv;
		if (holder->GetGraphVariableImplFloat(vars.direction, fv))         row.gvDirection = fv;
		if (holder->GetGraphVariableImplFloat(vars.directionSmoothed, fv)) row.gvDirectionSmoothed = fv;
		if (holder->GetGraphVariableImplInt(vars.sprintState, iv))         row.gvSprintState = iv;
		if (holder->GetGraphVariableImplInt(vars.idleLocomotion, iv))      row.gvIdleLocomotion = iv;
	}
#endif
}
