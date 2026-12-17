#pragma once

// Runtime Starfield bridge for the OSF Locomotion Character Bus v1 C-ABI.
// Wraps the engine-free CharacterBusCore with steady clock timestamps, BGSModelNode
// bone lookup/parent/name/mirroring helpers, pre-compose stage dispatch (ActionOverride /
// PostLocomotion / PreComposeFinal), Havok world raycast batches, AnimGraph event
// dispatch, footstep/graph emission, and the exported OSF_RequestLocomotionAPI symbol.

#include "API/CharacterBusCore.h"

#include <cstdint>

namespace RE
{
	class BGSModelNode;
	class PlayerCharacter;
}

namespace OSF::Locomotion::API
{
	class CharacterBus
	{
	public:
		static CharacterBus& GetSingleton() noexcept;

		void SetRawLayoutSupport(bool a_supported) noexcept;

		// Returns the current aggregate external lease bitmask (OSFLocomotionLeaseFlags).
		[[nodiscard]] std::uint32_t ActiveLeaseMask() noexcept;

		// Queries active Blink / teleport-carry state.
		[[nodiscard]] TeleportCarrySnapshot QueryTeleportCarry(bool a_consumeVelocity = false) noexcept;

		// Queries the highest-priority active external movement drive (Parkour / Dodge / Traversal).
		[[nodiscard]] ActiveMovementDriveSnapshot QueryActiveMovementDrive() noexcept;

		// Queries aggregate surface motion and the winning animation context.
		[[nodiscard]] SurfaceModifierSnapshot QuerySurfaceModifier() noexcept;

		// Queries the highest-priority active external cooperative look target.
		[[nodiscard]] LookTargetSnapshot QueryLookTarget() noexcept;

		// Consumes one-shot exit XY velocity seeded when a movement drive with
		// kOSFMoveDrive_SeedExitVelocity releases or expires.
		[[nodiscard]] ExitVelocitySnapshot ConsumePendingExitVelocity() noexcept;

		// Consumes optional Dead-Blending duration hints for external full-body handoffs.
		bool ConsumeEntryBlendSec(float& a_outSec) noexcept;
		bool ConsumeExitBlendSec(float& a_outSec) noexcept;

		// Publishes the current frame's player blackboard snapshot.
		void PublishBlackboard(const OSFLocomotionBlackboardV1& a_bb) noexcept;

		// Invokes registered pre-compose pose layers for the given stage on the player's
		// BGSModelNode right BEFORE Starfield composes rig->world.
		// a_actorRootWorld16 is an optional 16-float NiTransform (preRoot) copied into the context.
		void DispatchPoseStage(
			std::uint32_t                    a_stage,
			RE::PlayerCharacter*             a_player,
			RE::BGSModelNode*                a_modelNode,
			const OSFLocomotionBlackboardV1& a_blackboard,
			const float*                     a_actorRootWorld16 = nullptr) noexcept;

		// Invokes registered player AnimGraph event listeners (with bus mutex unlocked).
		void DispatchGraphEvent(
			std::uint32_t a_sourceBit,
			const char*   a_tag,
			const char*   a_payload) noexcept;

		// Clears transient leases, movement drives, handoff hints, teleport carry, and stale
		// blackboard on SaveLoad / LoadGame.
		void OnWorldReset() noexcept;

		// Exposes underlying core for internal diagnostics/testing.
		[[nodiscard]] CharacterBusCore& Core() noexcept { return _core; }
		[[nodiscard]] static std::uint64_t NowSteadyNs() noexcept;

	private:
		CharacterBus() = default;
		CharacterBusCore _core;
	};
}
