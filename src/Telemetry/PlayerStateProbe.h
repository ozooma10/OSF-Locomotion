#pragma once

#include "BuildConfig.h"
#include "Input/InputObserver.h"
#include "Movement/DirectionalController.h"
#include "State/FurnitureStage.h"

#include <cstdint>

namespace RE
{
	class BGSModelNode;
	class BSFadeNode;
	class IAnimationGraphManagerHolder;
	class PlayerCharacter;
}

namespace OSF::Locomotion::RigMath
{
	struct TelemetryRow;
}

namespace OSF::Locomotion::Telemetry
{
	// Snapshot of per-frame player camera, input, graph-variable, and actor states
	// collected once per compose frame before running LocomotionDriver.
	struct PlayerFrameSample
	{
		Input::Snapshot                                    input{};
		Movement::MovementFrame                            movement{};
		std::uint32_t                                      inputFlags = 0u;
		std::uint32_t                                      camState = 999u;
		float                                              camYaw = 0.0f;
		float                                              camPitch = 0.0f;
		std::uint8_t                                       weaponState = 0u;
		bool                                               isSprinting = false;
		bool                                               isSittingOrSleeping = false;
		State::FurnitureStage                              furnitureStage{};
		bool                                               osfSceneActive = false;
		bool                                               osfBlocksLocomotion = false;
		std::int32_t                                       gvIsFirstPerson = -1;
		bool                                               inJumpState = false;
		bool                                               hasSyncJumpState = false;
		std::int32_t                                       syncJumpState = 0;
		bool                                               hasIsTouchingGround = false;
		bool                                               isTouchingGround = true;
		bool                                               isInAir = false;
		bool                                               isLandingGraph = false;
		bool                                               hasGravityScale = false;
		float                                              nativeGravityScale = 1.0f;
		bool                                               hasNativeSpeed = false;
		float                                              nativeSpeed = 0.0f;
		bool                                               isMantling = false;
		bool                                               isZeroG = false;
		bool                                               isSwimming = false;
		bool                                               isClimbingLadder = false;
		bool                                               isInCover = false;
		bool                                               isSliding = false;
		bool                                               isBleedingOut = false;
		bool                                               isStaggered = false;
		bool                                               isFurnitureExit = false;
		bool                                               isPairedAnim = false;
		bool                                               animObjActive = false;
		bool                                               isGravDashing = false;
		bool                                               isPowerCasting = false;
		bool                                               isPowerTargetAim = false;
		bool                                               isExternalGlide = false;
		bool                                               isWeaponLowered = false;
		bool                                               isAttackingOrBlocking = false;
		bool                                               isSneaking = false;
		bool                                               wearingSpacesuit = false;
	};

	[[nodiscard]] bool QueryGraphSneakingFallback(const RE::IAnimationGraphManagerHolder* holder) noexcept;


	[[nodiscard]] PlayerFrameSample ProbePlayerFrame(
		RE::PlayerCharacter*    player,
		const RE::BSFadeNode*   rootNode,
		const RE::BGSModelNode* modelNode,
		std::uint64_t           nowNs,
		bool                    hasCachedSneaking,
		bool                    cachedSneaking) noexcept;

	void ResetPlayerStateProbeCache() noexcept;

#if OSF_LOCOMOTION_DEV_TELEMETRY
	void ReadDevLocomotionGraphVars(
		const RE::IAnimationGraphManagerHolder* holder,
		RigMath::TelemetryRow&                  row) noexcept;
#endif
}
