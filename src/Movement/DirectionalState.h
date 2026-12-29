#pragma once

// Internal shared runtime state, verified Starfield 1.16.244.0 offsets, and helper
// declarations shared across DirectionalController and its hook translation units.

#include "BuildConfig.h"
#include "Config/LocomotionConfig.h"
#include "Input/InputObserver.h"
#include "Movement/AnimationHandoff.h"
#include "Movement/DirectionalController.h"
#include "Movement/DirectionalMath.h"
#include "Movement/FirstPersonMover.h"
#include "Movement/GroundPosition.h"
#include "Movement/MovementHandoff.h"
#include "Movement/PlayerMove.h"
#include "Movement/SaberAssist.h"
#include "Movement/SaberSwing.h"
#include "Movement/SmoothMover.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <vector>

namespace RE
{
	struct MiddleHighProcessData;
	class PlayerCharacter;
	class Setting;
	class ThirdPersonState;
}

namespace REL
{
	struct IHook;
}

namespace OSF::Locomotion::Movement::DirectionalDetail
{
	// Verified Starfield 1.16.244.0 bindings and layout offsets.
	inline constexpr REL::ID        kScreenSpaceSettingId{ 923352 };

	inline constexpr auto           kThirdPersonStateVtbl = RE::VTABLE::ThirdPersonState[0];
	inline constexpr std::size_t    kThirdPersonIsFreeRotSlot = 22;      // +0xB0 = 0x141e95320
	inline constexpr std::ptrdiff_t kTpFreeRotXOffset = 0x1E4;
	inline constexpr std::ptrdiff_t kTpPrevFreeRotXOffset = 0x248;
	inline constexpr std::ptrdiff_t kTpVanityBlendOffset = 0x264;        // 0x141e959b0
	inline constexpr std::ptrdiff_t kTpFreeRotEnabledOffset = 0x288;
	inline constexpr std::ptrdiff_t kTpPrevFreeRotEnabledOffset = 0x289;
	inline constexpr std::ptrdiff_t kTpScreenSpaceFreeRotOffset = 0x28F; // 0x141e94ccc / 0x141e9a40c
	inline constexpr std::ptrdiff_t kTpIsAimingOffset = 0x290;           // 0x141e95dce

	inline constexpr auto           kPlayerCharacterVtbl = RE::VTABLE::PlayerCharacter[41];
	inline constexpr REL::ID        kFilterMovementDataId{ 102905 };
	inline constexpr REL::ID        kSmoothScreenSpaceTurnId{ 102908 };
	inline constexpr REL::ID        kYawRateHelperId{ 102708 };
	inline constexpr REL::ID        kTpCameraNodeUpdateId{ 113343 };
	inline constexpr REL::ID        kGraphVarsUpdateId{ 102724 };
	inline constexpr REL::ID        kApplyMovementId{ 82091 };
	inline constexpr std::ptrdiff_t kApplyMoveShouldTurnReturn = 0x4AA;
	inline constexpr std::ptrdiff_t kMotionDataDeltaTimeOffset = 0x80;   // 0x1412b03a1

	inline constexpr REL::ID        kActorCharMoveId{ 1016717 };
	inline constexpr REL::ID        kCommitMoveHelperId{ 57401 };
	inline constexpr std::ptrdiff_t kMoveInputAllowVerticalOffset = 0x2A;
	inline constexpr std::ptrdiff_t kCharCtrlWallNormalOffset = 0x120;
	inline constexpr std::ptrdiff_t kCharCtrlContextOffset = 0x2C0;
	inline constexpr std::ptrdiff_t kCharCtrlStateOffset = 0x2E8;
	inline constexpr std::ptrdiff_t kCharCtrlFlagsOffset = 0x320;
	inline constexpr std::ptrdiff_t kCharCtrlDesiredStateOffset = 0x328;
	inline constexpr std::ptrdiff_t kCharCtrlFallTimeOffset = 0x34C;
	inline constexpr std::ptrdiff_t kCharCtrlRadiusOffset = 0x3B0;
	inline constexpr std::ptrdiff_t kCharCtrlWallContactOffset = 0x4B3;
	inline constexpr std::ptrdiff_t kCharCtrlUseFull3DVelOffset = 0x4B4;
	inline constexpr std::uint32_t  kCharStateOnGround = 0u;
	inline constexpr std::uint32_t  kCharStateInAir = 2u;
	inline constexpr std::uint32_t  kCharStateNone = 0xBu;
	inline constexpr std::uint32_t  kCharFlagSupported = 0x100u;
	inline constexpr std::uint64_t  kGraphFlagIsMantling = 0x400000000ull;

	inline constexpr REL::ID        kTryStartMantleCallerId{ 101218 };
	inline constexpr REL::ID        kInAirUpdateId{ 126402 };
	inline constexpr REL::ID        kJumpHandlerId{ 82233 };
	inline constexpr REL::ID        kJetpackStateActiveId{ 96532 };
	inline constexpr REL::ID        kJetpackEffectId{ 96558 };
	inline constexpr REL::ID        kJetpackStartThrustId{ 96563 };

	inline constexpr auto           kPlayerApplyMoveVtbl = RE::VTABLE::PlayerCharacter[39];
	inline constexpr auto           kArbiterSetDeltaVtbl = RE::VTABLE::MovementPostUpdateArbiter[2];
	inline constexpr auto           kPlayerFilterVtbl = RE::VTABLE::PlayerCharacter[0];
	inline constexpr std::ptrdiff_t kPlayerFilterSubobjectOffset = 0x6A0;
	inline constexpr std::ptrdiff_t kMovementOutputAngVelZOffset = 0x18;
	inline constexpr std::ptrdiff_t kMovementOutputSpeedOffset = 0x30;
	inline constexpr std::ptrdiff_t kMiddleHighIronSightsOffset = 0x518;

	inline constexpr auto           kProxyControllerVtbl = RE::VTABLE::bhkCharProxyController[0];
	inline constexpr REL::ID        kActorSyncId{ 125886 };
	inline constexpr std::ptrdiff_t kActorSyncReturn = 0xCF;

	[[nodiscard]] inline PlayerMove& CurrentPlayerMove() noexcept
	{
		thread_local PlayerMove state{};
		return state;
	}

	struct WeaponPostureProbe
	{
		bool isWeaponLowered = false;
		bool combatGraphBusy = false;
		std::optional<std::int32_t> saberCut;  // See SaberSwing.h. Empty without Star Wars Genesis.
	};

	// The game's main thread fills this for the movement tick while SaberAssist is on.
	struct SaberEnemies
	{
		std::array<SaberAssist::Enemy, SaberAssist::kMostEnemies> all{};
		std::size_t                                               count = 0;
		std::uint64_t                                             sampledNs = 0;

		[[nodiscard]] std::span<const SaberAssist::Enemy> At(std::uint64_t nowNs) const noexcept
		{
			constexpr std::uint64_t kLifetimeNs = 100'000'000;
			return { all.data(), sampledNs + kLifetimeNs > nowNs ? count : 0 };
		}
	};

	// Shared directional movement runtime state.
	// Lock hierarchy: stateLock -> movement or animation (never reverse, never nest CharacterBus under stateLock).
	// Settings change only while both are held, so a tick keeps one revision under stateLock.
	struct DirectionalRuntime
	{
		std::uintptr_t               applyMoveShouldTurnRetAddr = 0;
		std::uintptr_t               actorSyncReturn = 0;
		std::atomic_bool             screenSpaceHookInstalled{ false };

		std::atomic_bool             extDrive3DActive{ false };
		std::atomic_bool             extDriveLeftGround{ false };
		std::atomic<std::uint64_t>   lastExtDriveActiveNs{ 0 };
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::atomic<std::uint32_t>   ext3DDriveLogCount{ 0u };
#endif

		std::atomic<std::uintptr_t>  pendingGroundSync{ 0 };
		std::atomic_bool             pendingSmoothMove{ false };
		std::uintptr_t               groundController = 0;  // stateLock, identity only
		GroundPosition               groundPosition{};      // stateLock

		std::atomic_bool             active{ false };
		std::atomic_bool             combatSmoothActive{ false };
		std::atomic_bool             combatAimCatchUpActive{ false };
		std::atomic_bool             thirdPersonStateDirty{ false };
		std::atomic_bool             firstPersonActive{ false };
		std::atomic_bool             firstPersonDirty{ false };
		std::atomic_bool             fpAdaptiveReady{ false };
		std::atomic_bool             fpSpecialStateBlocked{ false };
		std::atomic_bool             fpWeaponLoweredAllowed{ false };
		std::atomic_bool             osfMovementLocked{ false };
		std::atomic_bool             sneaking{ false };
		std::atomic_bool             groundMovementLocked{ false };
		std::atomic<float>           cmdVelX{ 0.0f };
		std::atomic<float>           cmdVelY{ 0.0f };
		std::atomic<float>           lastFilterDt{ 1.0f / 60.0f };

		MovementHandoff              movement{};   // To animation
		AnimationHandoff             animation{};  // From animation

		std::mutex                   stateLock;
		DirectionalMath              math{};
		GaitSpeedResolver            gaitResolver{};
		KeyboardReleaseGuard         releaseGuard{};
		SmoothMover                  smoothMover{};
		GaitSpeedResolver            fpGaitResolver{};
		KeyboardReleaseGuard         fpReleaseGuard{};
		FirstPersonMover             fpMover{};
		FirstPersonControl           fpControl{};
		CapsuleVelocityTracker       capsuleVel{};
		ViewVelocityCarry            viewCarry{};
		LoweredWeapon360Controller   lowered360Ctrl{};
		DrawCarry                    drawCarry{};
		SaberAssist                  saberAssist{};
		std::optional<SaberSwingWatch::Swing> saberSwing;  // Waits for the next movement tick.
		SaberEnemies                 saberEnemies{};
		float                        saberLockedSec = 0.0f;  // How long the game has held the player still.
		BlockedRunWatch              blockedRun{};
		bool                         wasScreenSpaceApplied = false;
		bool                         was360ActiveIn3P = false;
		bool                         wasSmoothDriving = false;
	};

	[[nodiscard]] DirectionalRuntime& Runtime() noexcept;

	[[nodiscard]] RE::Setting& ScreenSpaceSetting() noexcept;
	[[nodiscard]] ThirdPersonFreeRotState ReadThirdPersonFreeRot(const RE::ThirdPersonState& camera) noexcept;
	void WriteThirdPersonFreeRot(RE::ThirdPersonState& camera, const ThirdPersonFreeRotState& state) noexcept;

	[[nodiscard]] const RE::MiddleHighProcessData* MiddleHigh(const RE::PlayerCharacter* player) noexcept;
	[[nodiscard]] bool ProbePlayerNativeAiming(const RE::PlayerCharacter* player) noexcept;
	[[nodiscard]] void* ReadPlayerCharController(const RE::PlayerCharacter* player) noexcept;
	[[nodiscard]] WeaponPostureProbe ProbePlayerWeaponPosture(
		const RE::PlayerCharacter* player,
		std::uint8_t               weaponState,
		bool                       nativeAiming,
		std::uint64_t              nowNs = 0) noexcept;

	[[nodiscard]] bool IsInThirdPersonCameraNow() noexcept;
	[[nodiscard]] bool IsInFirstPersonCameraNow() noexcept;
	[[nodiscard]] bool IsPlayerOnGround(const RE::PlayerCharacter* player) noexcept;
	// The player holds a lightsaber whose light cuts SaberAssist steers.
	[[nodiscard]] bool SteersSaber(
		const Config::FeelProfile& feel,
		const AnimationFeedback&   animation,
		const WeaponPostureProbe&  posture,
		bool                       sneaking) noexcept;
	// Looks for enemies within reach on the thread that owns the game's task queue.
	void WatchSaberEnemies() noexcept;
	// The player aims, attacks, bashes or throws, or did a moment ago.
	[[nodiscard]] bool WantsToFight(const Input::Snapshot& input, bool nativeAiming, bool recentCombatInput) noexcept;
	[[nodiscard]] bool ProbeHandScannerOpenMainThread(std::uint64_t nowNs = 0) noexcept;
	// Whether Starfield shows and animates the third-person model itself. Only means anything in first person.
	[[nodiscard]] bool ProbeSeatedBodyShownMainThread(RE::PlayerCharacter& player) noexcept;
	[[nodiscard]] bool ProbeLadderClimb(const RE::PlayerCharacter& player) noexcept;
	void ResetFirstPersonProbeCache() noexcept;
	[[nodiscard]] float FirstPersonStyleScale(Config::FeelPreset preset) noexcept;
	[[nodiscard]] float ReadPlayerSpeedMultScale(RE::PlayerCharacter* player, std::uint64_t nowNs = 0) noexcept;
	[[nodiscard]] FacingHandoff ReadFacingHandoff(
		bool                       seated,
		const AnimationFeedback&   animation,
		const OsfPlaybackDecision& scene) noexcept;
	[[nodiscard]] bool IsExternalMovementYielded() noexcept;
	[[nodiscard]] bool IsExternal3DTraversalActive() noexcept;
	[[nodiscard]] bool IsExternalTraversalOwned() noexcept;

	// Caller must hold Runtime().stateLock.
	void SelectSettingsLocked(bool paused);

	void ClearPlayerCharCtrl3DVelFlag(RE::PlayerCharacter* player) noexcept;
	void DisarmThirdPersonOwnership(void* tpState) noexcept;
	void DisarmFirstPersonOwnership(bool preserveCarry) noexcept;

	// Hook collection & installation entrypoints implemented by the three hook units.
	void CollectCameraSteeringHooks(std::vector<REL::IHook*>& out);
	[[nodiscard]] bool InstallCameraEntries();
	void CollectMovementFilterHooks(std::vector<REL::IHook*>& out);
	void CollectHavokTraversalHooks(std::vector<REL::IHook*>& out);
}
