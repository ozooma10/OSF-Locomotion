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
			RE::BSFixedString isEquipping{ "bIsEquipping" };
			RE::BSFixedString isReloading{ "bIsReloading" };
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
			kSlotAnimObjActive = 21,
			kSlotHasAnimObjVisible,
			kSlotLeftHandCasting,
			kSlotRightHandCasting,
			kSlotIsSighted,
			kSlotIsGunDown,
			kSlotSyncGunDown,
			kSlotSyncRelaxedReadyAlert,
			kSlotSyncRelaxReadySneak,
			kSlotAttackState,
			kSlotThrowState,
			kSlotIsBlocking,
			kSlotCount
		};

		constexpr std::uint32_t kAbsentSlowReprobePeriod = 64u;
		// Each callback keeps its own polling cadence and absence history.
		GraphVarCache<kSlotCount> g_graphVarCache{};
		GraphVarCache<kSlotCount> g_inputGraphCache{};
		InputGraphSample g_inputGraph;
		std::atomic_bool          g_prevSliding{ false };

		const GraphVarNames& VarNames()
		{
			// Intentionally leaked so process teardown never frees BSFixedString into a destroyed pool.
			static const auto* const instance = new GraphVarNames();
			return *instance;
		}

		struct GraphTriggers
		{
			bool seated;
			bool sprinting;
			bool sneaking;
			bool casting;
		};

		MovementGraph ReadMovementGraph(const RE::PlayerCharacter& player, const Input::Snapshot& input,
			const GraphTriggers& triggers, GraphVarCache<kSlotCount>& cache, std::uint32_t gvFrame,
			bool weaponChanged, std::uint64_t nowNs) noexcept
		{
			MovementGraph s{};
			const auto& holder = static_cast<const RE::IAnimationGraphManagerHolder&>(player);
			const auto& vars = VarNames();
			s.isClimbingLadder = Movement::DirectionalDetail::ProbeLadderClimb(player);
			const bool actionTrigger = input.IsHeld(Input::Action::kActivate) || triggers.seated || s.isClimbingLadder || weaponChanged;
			const bool wasAirborne = cache.PrevAirborneOrLanding();
			const bool airTrigger = input.IsHeld(Input::Action::kJump) || wasAirborne;

			bool bv = false;
			std::int32_t iv = 0;
			if (cache.ReadBool(kSlotInJumpState, holder, vars.inJumpState, bv, gvFrame, airTrigger)) {
				s.inJumpState = bv;
			}
			if (cache.ReadInt(kSlotSyncJumpState, holder, vars.syncJumpState, iv, gvFrame, airTrigger)) {
				s.hasSyncJumpState = true;
				s.syncJumpState = iv;
			}
			s.ReadGroundContact(holder, vars.isTouchingGround, OSF_LOCOMOTION_DEV_TELEMETRY != 0);
			if (cache.ReadBool(kSlotIsInAir, holder, vars.isInAir, bv, gvFrame, airTrigger)) {
				s.isInAir = bv;
			}
			const bool airborne = s.Airborne();
			if ((airborne || wasAirborne) && holder.GetGraphVariableImplBool(vars.isLanding, bv)) {
				s.isLandingGraph = bv;
			}
			cache.SetPrevAirborneOrLanding(airborne || s.isLandingGraph);

			const auto environment = cache.ReadEnvironment(holder, vars, gvFrame);
			const bool stateChanged = environment.stateChanged;
			const bool forceAll = stateChanged || actionTrigger;
			s.isBleedingOut = environment.isBleedingOut;
			s.isZeroG = environment.isZeroG;
			s.isSwimming = environment.isSwimming;
			s.hasGravityScale = environment.hasGravityScale;
			s.nativeGravityScale = environment.nativeGravityScale;

			if (cache.ReadBool(kSlotIsMantling, holder, vars.isMantling, bv, gvFrame, airTrigger || forceAll, kAbsentSlowReprobePeriod)) {
				s.isMantling = bv;
			}

			if (cache.ReadFlag(kSlotIsInCover, holder, vars.isInCover, gvFrame, forceAll, kAbsentSlowReprobePeriod) ||
			    cache.ReadFlag(kSlotIsEnteringCover, holder, vars.isEnteringCover, gvFrame, forceAll, kAbsentSlowReprobePeriod) ||
			    cache.ReadFlag(kSlotIsExitingCover, holder, vars.isExitingCover, gvFrame, forceAll, kAbsentSlowReprobePeriod)) {
				s.isInCover = true;
			}
			const bool slidePollNeeded =
				triggers.sprinting || triggers.sneaking || input.IsHeld(Input::Action::kSneak) ||
				stateChanged || g_prevSliding.load(std::memory_order_relaxed);
			if (slidePollNeeded &&
			    cache.ReadFlag(kSlotIsSliding, holder, vars.isSliding, gvFrame, true, kAbsentSlowReprobePeriod)) {
				s.isSliding = true;
			}
			if (!s.isBleedingOut &&
			    cache.ReadFlag(kSlotIsBleedingOut, holder, vars.isBleedingOut, gvFrame, stateChanged, kAbsentSlowReprobePeriod)) {
				s.isBleedingOut = true;
			}
			if (cache.ReadFlag(kSlotIsStaggered, holder, vars.isStaggered, gvFrame, stateChanged, kAbsentSlowReprobePeriod)) {
				s.isStaggered = true;
			}
			if (cache.ReadFlag(kSlotIsFurnitureExit, holder, vars.isFurnitureExit, gvFrame, forceAll, kAbsentSlowReprobePeriod)) {
				s.isFurnitureExit = true;
			}
			if (cache.ReadFlag(kSlotAnimObjActive, holder, vars.animObjActive, gvFrame, forceAll, kAbsentSlowReprobePeriod) ||
			    cache.ReadFlag(kSlotHasAnimObjVisible, holder, vars.hasAnimObjVisible, gvFrame, forceAll, kAbsentSlowReprobePeriod)) {
				s.animObjActive = true;
			}
			if (!triggers.casting &&
			    (cache.ReadFlag(kSlotLeftHandCasting, holder, vars.leftHandCasting, gvFrame, stateChanged, kAbsentSlowReprobePeriod) ||
			     cache.ReadFlag(kSlotRightHandCasting, holder, vars.rightHandCasting, gvFrame, stateChanged, kAbsentSlowReprobePeriod))) {
				s.gvIsCasting = true;
			}

			const auto guarded = Audio::Footsteps::UpdateSlideAndCover(nowNs, s.isSliding, s.isInCover,
				s.hasSyncJumpState && s.syncJumpState == 1);
			s.isSliding = guarded.sliding;
			s.isInCover = guarded.inCover;
			s.isEvading = guarded.evading;
			g_prevSliding.store(s.isSliding);
			if (s.hasSyncJumpState && s.syncJumpState == 0 && !s.isInAir && Audio::Footsteps::IsExternalGlideActive()) {
				Audio::Footsteps::ClearExternalGlide();
			}
			return s;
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

	bool ProbeFirstPersonSpecialStateBlocked(const RE::PlayerCharacter& player,
		const Input::Snapshot& input, bool sneaking, std::uint64_t nowNs) noexcept
	{
		const bool casting = Audio::Footsteps::SamplePowerCast(nowNs) != Movement::PowerCast::State::kIdle;
		const auto graph = ReadMovementGraph(player, input,
			{ State::IsSittingOrSleeping(player), State::IsSprinting(player), sneaking, casting },
			g_inputGraphCache, g_inputGraphCache.NextFrame(), g_inputGraphCache.WeaponChanged(State::WeaponState(player)), nowNs);
		g_inputGraph.Publish(reinterpret_cast<std::uintptr_t>(&player), nowNs, graph);
		return casting || graph.BlocksFirstPerson() || State::IsInPairedAnimation(player);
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
		s.furnitureStage = State::GetFurnitureStage(*player);
		s.isPairedAnim = State::IsInPairedAnimation(*player);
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
		const auto cast = Audio::Footsteps::SamplePowerCast(nowNs, s.movement.motion.hasSimDt ? s.movement.motion.simDt : 0.0f);

		const bool reused = s.camState == RE::CameraState::kFirstPerson &&
			g_inputGraph.Read(reinterpret_cast<std::uintptr_t>(player), nowNs, s);
		if (reused) s.gvIsFirstPerson = 1;
		if (!reused || s.weaponState != 0u || !hasCachedSneaking) {
			OSF_PERF_SCOPE(PerfStage::kComposeGraphVarReads);
			const auto* holder = static_cast<const RE::IAnimationGraphManagerHolder*>(player);
			const auto& vars = VarNames();
			const auto gvFrame = g_graphVarCache.NextFrame();
			const bool weaponChanged = g_graphVarCache.WeaponChanged(s.weaponState);
			if (!reused) {
				bool firstPerson = false;
				if (holder->GetGraphVariableImplBool(vars.isFirstPerson, firstPerson)) s.gvIsFirstPerson = firstPerson ? 1 : 0;
				static_cast<MovementGraph&>(s) = ReadMovementGraph(*player, s.input,
					{ s.isSittingOrSleeping, s.isSprinting, s.isSneaking, cast != CastState::kIdle },
					g_graphVarCache, gvFrame, weaponChanged, nowNs);
			}
			if (s.weaponState != 0u) {
				std::int32_t iv = 0;
				float fv = 0.0f;
				if (g_graphVarCache.ReadFloat(kSlotSpeed, *holder, vars.speed, fv, gvFrame, weaponChanged,
						reused ? kAbsentSlowReprobePeriod : GraphVarCache<kSlotCount>::kDefaultAbsentReprobePeriod) && std::isfinite(fv)) {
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
				s.isGunPoseRaised =
					g_graphVarCache.ReadInt(kSlotSyncRelaxReadySneak, *holder, vars.syncRelaxReadySneak, iv, gvFrame, weaponChanged, kAbsentSlowReprobePeriod) &&
					Animation::IsGunPoseRaised(iv);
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
		s.isSighted = gunPosture.isSighted;
		s.isGravDashing = cast == CastState::kDash;
		s.isPowerCasting = s.gvIsCasting || cast == CastState::kCasting || cast == CastState::kAiming;
		s.isPowerTargetAim = cast == CastState::kAiming;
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
		g_inputGraphCache.Reset();
		g_inputGraph.Reset(Math::NowSteadyNs());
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
		if (holder->GetGraphVariableImplInt(vars.syncRelaxedReadyAlert, iv)) row.gvGunReady = iv;
		if (holder->GetGraphVariableImplInt(vars.syncRelaxReadySneak, iv)) row.gvGunPose = iv;
		if (holder->GetGraphVariableImplInt(vars.isGunDown, iv))           row.gvGunDown = iv;
		if (holder->GetGraphVariableImplInt(vars.isSighted, iv))           row.gvSighted = iv;
		bool bv = false;
		if (holder->GetGraphVariableImplBool(vars.isEquipping, bv))        row.gvEquipping = bv;
		if (holder->GetGraphVariableImplBool(vars.isReloading, bv))        row.gvReloading = bv;
	}
#endif
}
