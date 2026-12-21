#pragma once

// Internal shared runtime state, verified Starfield 1.16.244.0 offsets, and helper
// declarations shared across DirectionalController and its hook translation units.

#include "BuildConfig.h"
#include "Config/LocomotionConfig.h"
#include "Input/InputObserver.h"
#include "Movement/DirectionalController.h"
#include "Movement/DirectionalMath.h"
#include "Movement/GroundPosition.h"
#include "Movement/SmoothMover.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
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

	struct PlayerMove
	{
		bool active = false;
		bool appliedDelta = false;
		bool smoothGround = false;
	};

	[[nodiscard]] inline PlayerMove& CurrentPlayerMove() noexcept
	{
		thread_local PlayerMove state{};
		return state;
	}

	struct RootMotionSlot
	{
		RootMotionDrive drive{};
		std::int64_t    qpc = 0;
	};

	struct WeaponPostureProbe
	{
		bool isWeaponLowered = false;
		bool combatGraphBusy = false;
	};

	// Shared directional movement runtime state.
	// Lock hierarchy: stateLock -> motionLock (never reverse, never nest rmLock or CharacterBus under stateLock).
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

		std::atomic_bool             rigCompatible{ false };
		std::atomic_bool             effectiveDirectionalEnabled{ false };
		std::atomic_bool             active{ false };
		std::atomic_bool             loweredWeapon360Active{ false };
		std::atomic_bool             lowered360Blocked{ false };
		std::atomic_bool             interactionFacingBlocked{ false };
		std::atomic_bool             combatSmoothActive{ false };
		std::atomic_bool             combatAimCatchUpActive{ false };
		std::atomic_bool             combatSnapAlignActive{ false };
		std::atomic_bool             thirdPersonStateDirty{ false };
		std::atomic_bool             scannerOpen{ false };
		std::atomic_bool             osfMovementLocked{ false };
		std::atomic_bool             nativeMovementOverride{ false };
		std::atomic_bool             smoothMoverAllowed{ false };
		std::atomic_bool             combatSmoothAllowed{ false };
		std::atomic_bool             smoothValid{ false };
		std::atomic_bool             walkMode{ false };
		std::atomic_bool             sprinting{ false };
		std::atomic_bool             sneaking{ false };
		std::atomic_bool             powerTargetAimActive{ false };
		std::atomic_bool             slideHeadingLock{ false };
		std::atomic_bool             inReversalBrake{ false };
		std::atomic_bool             inReversalPivot{ false };
		std::atomic<float>           committedTurnSign{ 0.0f };
		std::atomic<float>           activeTurnSign{ 0.0f };
		std::atomic<float>           liveSpeedScale{ 1.0f };
		std::atomic_bool             groundMovementLocked{ false };
		std::atomic<float>           desiredTargetSpeed{ -1.0f };
		std::atomic<float>           velX{ 0.0f };
		std::atomic<float>           velY{ 0.0f };
		std::atomic<float>           cmdVelX{ 0.0f };
		std::atomic<float>           cmdVelY{ 0.0f };
		std::atomic<float>           camWorldYaw{ 0.0f };
		std::atomic_bool             hasCamWorldYaw{ false };
		std::atomic<float>           camWorldPitch{ 0.0f };
		std::atomic_bool             hasCamWorldPitch{ false };
		std::atomic_bool             cameraFreeOrbiting{ false };
		std::atomic<float>           lastFilterDt{ 1.0f / 60.0f };
		std::atomic<double>          qpcInvFreqAtomic{ 0.0 };

		std::mutex                               motionLock;
		std::int64_t                             lastFilterQpc = 0;
		Directional::AuthoritativeMotionSample   motion{};
		Config::MovementSettings                 settings{};
		std::atomic_bool                         hasStopHeading{ false };

		std::mutex                   rmLock;
		RootMotionSlot               rmSlot{};

		std::mutex                   stateLock;
		DirectionalMath              math{};
		GaitSpeedResolver            gaitResolver{};
		KeyboardReleaseGuard         releaseGuard{};
		SmoothMover                  smoothMover{};
		LoweredWeapon360Controller   lowered360Ctrl{};
		double                       qpcInvFreq = 0.0;
		bool                         wasScreenSpaceApplied = false;
		bool                         was360ActiveIn3P = false;
		bool                         wasSmoothDriving = false;
	};

	[[nodiscard]] DirectionalRuntime& Runtime() noexcept;

	void PublishMotion(
		std::int64_t                           qpc,
		float                                  deltaTime,
		Directional::AuthoritativeMotionSample sample = {}) noexcept;

	[[nodiscard]] RE::Setting& ScreenSpaceSetting() noexcept;
	[[nodiscard]] ThirdPersonFreeRotState ReadThirdPersonFreeRot(const RE::ThirdPersonState& camera) noexcept;
	void WriteThirdPersonFreeRot(RE::ThirdPersonState& camera, const ThirdPersonFreeRotState& state) noexcept;

	[[nodiscard]] const RE::MiddleHighProcessData* MiddleHigh(const RE::PlayerCharacter* player) noexcept;
	[[nodiscard]] bool ProbePlayerNativeAiming(const RE::PlayerCharacter* player) noexcept;
	[[nodiscard]] void* ReadPlayerCharController(const RE::PlayerCharacter* player) noexcept;
	[[nodiscard]] WeaponPostureProbe ProbePlayerWeaponPosture(
		const RE::PlayerCharacter* player,
		std::uint8_t               weaponState,
		bool                       nativeAiming) noexcept;

	[[nodiscard]] bool IsInThirdPersonCameraNow() noexcept;
	[[nodiscard]] bool IsPlayerHolstered(const RE::PlayerCharacter* player, const Input::Snapshot& input) noexcept;
	[[nodiscard]] bool ProbeHandScannerOpenMainThread() noexcept;
	[[nodiscard]] float ReadPlayerSpeedMultScale(RE::PlayerCharacter* player) noexcept;
	[[nodiscard]] bool ShouldYieldFacing(bool seated, bool scanner, const OsfPlaybackDecision& scene) noexcept;
	[[nodiscard]] bool IsExternalMovementYielded() noexcept;
	[[nodiscard]] bool IsExternal3DTraversalActive() noexcept;
	[[nodiscard]] bool IsExternalTraversalOwned() noexcept;

	// Caller must hold Runtime().stateLock.
	void SelectSettingsLocked(bool paused);

	void ClearPlayerCharCtrl3DVelFlag(RE::PlayerCharacter* player) noexcept;
	void DisarmThirdPersonOwnership(void* tpState) noexcept;

	// Hook collection & installation entrypoints implemented by the three hook units.
	void CollectCameraSteeringHooks(std::vector<REL::IHook*>& out);
	void InstallScreenSpaceEntryHook();
	void CollectMovementFilterHooks(std::vector<REL::IHook*>& out);
	void CollectHavokTraversalHooks(std::vector<REL::IHook*>& out);
}
