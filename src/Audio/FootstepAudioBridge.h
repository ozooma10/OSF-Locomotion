#pragma once

// Starfield 1.16.244.0 PlayerCharacter BSTEventSink<BSAnimationGraphEvent>
// (vtable ID 452451, slot 1, ID 100684). Suppress hidden graph steps while
// Locomotion controls the pose. Dispatch material-aware steps at foot contact.

#include "Audio/FootstepController.h"
#include "Movement/SlideCoverGuard.h"
#if defined(OSF_PRIVATE_WALL)
#	include "Telemetry/MovementTrace.h"
#endif

namespace RE
{
	class PlayerCharacter;
}

namespace OSF::Locomotion::Audio
{
	class FootstepAudioBridge
	{
	public:
		static FootstepAudioBridge& GetSingleton();

		void SetRawLayoutSupport(bool supported) noexcept;
		bool InstallHook();

		void SetEnabled(bool enabled) noexcept;
		[[nodiscard]] bool IsEnabled() const noexcept;
		[[nodiscard]] bool IsInstalled() const noexcept;
#if defined(OSF_PRIVATE_WALL)
		[[nodiscard]] Telemetry::FootstepTrace ReadStepCounts() const noexcept;
#endif

		// Marks whether OSF Locomotion currently owns the player's grounded locomotion pose.
		void SetLocomotionActive(bool active) noexcept;

		// Suppresses vanilla locomotion footstep tags while an external ActionOverride plugin
		// (e.g. OSF Parkour) owns full-body pose/movement and emits its own cues via EmitFootstep.
		void SetExternalStepSuppression(bool suppress) noexcept;

		// Dispatches a native Starfield BGSFootstepManager event on the player for the given GASP strike.
		void EmitFootstep(RE::PlayerCharacter* player, FootstepKind kind) noexcept;

		// Dispatches a Character Bus OSFFootstepSoundKind (FootLeft..FootSneakRight, JumpUp, JumpLand)
		// safely through Starfield's player graph sink without triggering suppression or event recursion.
		bool EmitBusSoundKind(RE::PlayerCharacter* player, std::uint32_t soundKind) noexcept;

		// Sends an arbitrary native NotifyAnimationGraph event tag to the player's animation graph.
		bool NotifyPlayerAnimGraph(RE::PlayerCharacter* player, const char* eventTag) noexcept;

		// Combine player graph events and flags once per simulated frame.
		void PauseSlideAndCover() noexcept;
		[[nodiscard]] Movement::SlideCoverGuard::State UpdateSlideAndCover(
			std::uint64_t nowNs, bool sliding, bool cover, bool jumpStart) noexcept;

		// True while Starfield's Grav Dash power burst (GravDashStart_Short/Medium/Long) is active.
		[[nodiscard]] bool IsGravDashActive() const noexcept;

		// True while a Starborn Power cast (CastSelfStart / CastTargetStart / BeginCastLeft -> CastEnd)
		// is active on the player's animation graph.
		[[nodiscard]] bool IsPowerCastingActive() const noexcept;

		// True during the aimed windup + fire follow-through window of a targeted Starborn Power
		// (CastTargetStart -> SpellFireLeftHand + follow-through / CastEnd) so 360-deg holstered
		// locomotion can steer the player smoothly toward the camera crosshair before firing.
		[[nodiscard]] bool IsPowerTargetAimActive() const noexcept;

		// Safety clear for Starborn Power cast event state (e.g. on 1st-person cut or world reset).
		void ClearPowerCastState() noexcept;

		// True while Aerial Movement Framework's Glide pose (ORLFlightGlideOn -> ORLFlightGlideOff)
		// is active on the player.
		[[nodiscard]] bool IsExternalGlideActive() const noexcept;

		// Safety clear for passive Glide state on confirmed grounded touchdown.
		void ClearExternalGlide() noexcept;

		// True for a brief window (~450ms) after an observed weapon-raise / fire / ADS / reload /
		// bash / throw graph event so Weapon-Lowered Free-360 snaps straight into 8-way combat strafe.
		[[nodiscard]] bool IsCombatRaiseEventActive() const noexcept;

		void OnWorldReset() noexcept;

	private:
		FootstepAudioBridge() = default;
	};
}
