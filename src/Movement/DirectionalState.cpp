#include "Movement/DirectionalState.h"

#include "API/CharacterBus.h"
#include "Animation/CombatTurnGate.h"
#include "Audio/FootstepAudioBridge.h"
#include "Movement/LadderClimb.h"
#include "Movement/PowerCast.h"
#include "RE/P/ThirdPersonState.h"
#include "State/ActorState.h"
#include "State/EngineBindings.h"
#include "Telemetry/DiagLog.h"
#include "Telemetry/GraphVarCache.h"

#include <cmath>
#include <ranges>
#include <utility>

namespace OSF::Locomotion::Movement::DirectionalDetail
{
	namespace
	{
		struct LoweredPostureVars
		{
			RE::BSFixedString isSighted{ "iIsSighted" };
			RE::BSFixedString sightedRequested{ "iSightedRequested" };
			RE::BSFixedString isGunDown{ "iIsGunDown" };
			RE::BSFixedString syncGunDown{ "iSyncGunDown" };
			RE::BSFixedString syncRelaxedReadyAlert{ "iSyncRelaxedReadyAlert" };
			RE::BSFixedString isReloading{ "bIsReloading" };
			RE::BSFixedString isEquipping{ "bIsEquipping" };
			RE::BSFixedString attackState{ "iAttackState" };
			RE::BSFixedString isBlindFiring{ "iIsBlindFiring" };
		};

		const LoweredPostureVars& PostureVarNames()
		{
			// Intentionally leaked so process teardown never frees BSFixedString into a destroyed pool.
			static const auto* const instance = new LoweredPostureVars();
			return *instance;
		}

		struct FirstPersonStateVars
		{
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
		};

		enum FirstPersonVarSlot : std::size_t
		{
			kFpInJumpState = 0,
			kFpSyncJumpState,
			kFpIsInAir,
			kFpIsMantling,
			kFpIsInCover,
			kFpIsEnteringCover,
			kFpIsExitingCover,
			kFpIsSliding,
			kFpIsBleedingOut,
			kFpIsStaggered,
			kFpIsFurnitureExit,
			kFpPairedLead,
			kFpAnimObjActive,
			kFpHasAnimObjVisible,
			kFpLeftHandCasting,
			kFpRightHandCasting,
			kFpSlotCount
		};

		enum PostureVarSlot : std::size_t
		{
			kPostureIsSighted = 0,
			kPostureSightedRequested,
			kPostureIsReloading,
			kPostureIsEquipping,
			kPostureAttackState,
			kPostureIsBlindFiring,
			kPostureIsGunDown,
			kPostureSyncGunDown,
			kPostureSyncRelaxedReadyAlert,
			kPostureSlotCount
		};

		Telemetry::GraphVarCache<kPostureSlotCount> g_postureVarCache{};

		struct PostureResultCache
		{
			std::mutex                 lock;
			const RE::PlayerCharacter* player = nullptr;
			std::uint64_t              nowNs = 0;
			std::uint8_t               weaponState = 0u;
			bool                       nativeAiming = false;
			WeaponPostureProbe         result{};
		};
		PostureResultCache g_postureCache{};

		struct FirstPersonGraphShared
		{
			std::mutex                 lock;
			const RE::PlayerCharacter* player = nullptr;
			FirstPersonGraphSnapshot   snap{};
			bool                       valid = false;
		};
		FirstPersonGraphShared g_fpGraphShared{};

		struct HandScannerCache
		{
			std::atomic<std::uint64_t> lastProbeNs{ 0 };
			std::atomic_bool           open{ false };
		};
		HandScannerCache g_scannerCache{};

		// Shared by both views, so switching view mid-climb keeps the starting point.
		struct LadderClimbShared
		{
			std::mutex  lock;
			LadderClimb climb{};
		};
		LadderClimbShared g_ladderClimb{};

		struct SpeedMultCache
		{
			std::mutex                         lock;
			std::atomic<const RE::PlayerCharacter*> fastPlayer{ nullptr };
			std::atomic<std::uint64_t>         fastNextProbeNs{ 0 };
			std::atomic<float>                 fastScale{ 1.0f };
			std::atomic_bool                   fastValid{ false };
		};
		SpeedMultCache g_speedMultCache{};

		constexpr std::uint32_t kAbsentSlowReprobePeriod = 64u;
		constexpr std::uint64_t kTickMemoNs = 4'000'000ull;        // 4 ms: share across hooks in same frame
		constexpr std::uint64_t kFpShareMaxAgeNs = 12'000'000ull;  // 12 ms: share 1P probe with BGSModelNode::Update
		constexpr std::uint64_t kSpeedMultCacheNs = 50'000'000ull; // 50 ms: ~3 frames at 60 FPS

		Telemetry::GraphVarCache<kFpSlotCount> g_fpVarCache{};
		std::atomic_bool                       g_fpPrevSliding{ false };

		const FirstPersonStateVars& FirstPersonVarNames()
		{
			// Intentionally leaked so process teardown never frees BSFixedString into a destroyed pool.
			static const auto* const instance = new FirstPersonStateVars();
			return *instance;
		}
	}

	static_assert(offsetof(RE::Actor, currentProcess) == 0x228);
	static_assert(offsetof(RE::AIProcess, middleHigh) == 0x08);

	DirectionalRuntime& Runtime() noexcept
	{
		static DirectionalRuntime instance;
		return instance;
	}

	RE::Setting& ScreenSpaceSetting() noexcept
	{
		static const REL::Relocation<RE::Setting*> setting{ kScreenSpaceSettingId };
		return *setting.get();
	}

	ThirdPersonFreeRotState ReadThirdPersonFreeRot(const RE::ThirdPersonState& camera) noexcept
	{
		const auto* bytes = reinterpret_cast<const std::byte*>(&camera);
		return {
			.freeRotX = *reinterpret_cast<const float*>(bytes + kTpFreeRotXOffset),
			.prevFreeRotX = *reinterpret_cast<const float*>(bytes + kTpPrevFreeRotXOffset),
			.targetYaw = camera.targetYaw,
			.currentYaw = camera.currentYaw,
			.freeRotEnabled = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpFreeRotEnabledOffset) != 0u),
			.prevFreeRotEnabled = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpPrevFreeRotEnabledOffset) != 0u),
			.isScreenSpaceFreeRot = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpScreenSpaceFreeRotOffset) != 0u),
		};
	}

	void WriteThirdPersonFreeRot(RE::ThirdPersonState& camera, const ThirdPersonFreeRotState& state) noexcept
	{
		auto* bytes = reinterpret_cast<std::byte*>(&camera);
		*reinterpret_cast<float*>(bytes + kTpFreeRotXOffset) = state.freeRotX;
		*reinterpret_cast<float*>(bytes + kTpPrevFreeRotXOffset) = state.prevFreeRotX;
		camera.targetYaw = state.targetYaw;
		camera.currentYaw = state.currentYaw;
		*reinterpret_cast<std::uint8_t*>(bytes + kTpFreeRotEnabledOffset) = state.freeRotEnabled ? 1u : 0u;
		*reinterpret_cast<std::uint8_t*>(bytes + kTpPrevFreeRotEnabledOffset) = state.prevFreeRotEnabled ? 1u : 0u;
		*reinterpret_cast<std::uint8_t*>(bytes + kTpScreenSpaceFreeRotOffset) = state.isScreenSpaceFreeRot ? 1u : 0u;
	}

	const RE::MiddleHighProcessData* MiddleHigh(const RE::PlayerCharacter* player) noexcept
	{
		if (!player) return nullptr;
		const auto* process = player->currentProcess;
		return process ? process->middleHigh : nullptr;
	}

	bool ProbePlayerNativeAiming(const RE::PlayerCharacter* player) noexcept
	{
		const auto* data = MiddleHigh(player);
		// Native iron-sights word is distinct from the exposed aimingTarget flag.
		return data && *reinterpret_cast<const std::int32_t*>(
			reinterpret_cast<const std::byte*>(data) + kMiddleHighIronSightsOffset) != 0;
	}

	void* ReadPlayerCharController(const RE::PlayerCharacter* player) noexcept
	{
		const auto* data = MiddleHigh(player);
		return data ? data->charController.get() : nullptr;
	}

	WeaponPostureProbe ProbePlayerWeaponPosture(
		const RE::PlayerCharacter* player,
		std::uint8_t               weaponState,
		bool                       nativeAiming,
		std::uint64_t              nowNs) noexcept
	{
		WeaponPostureProbe out{};
		if (!player || weaponState == 0u) {
			return out;
		}
		const std::uint64_t sampleNs = (nowNs != 0ull) ? nowNs : Math::NowSteadyNs();
		{
			std::scoped_lock l{ g_postureCache.lock };
			if (g_postureCache.player == player &&
			    g_postureCache.weaponState == weaponState &&
			    g_postureCache.nativeAiming == nativeAiming &&
			    sampleNs >= g_postureCache.nowNs &&
			    (sampleNs - g_postureCache.nowNs) < kTickMemoNs) {
				return g_postureCache.result;
			}
		}
		const auto* holder = static_cast<const RE::IAnimationGraphManagerHolder*>(player);
		if (!holder) {
			return out;
		}
		const auto& vars = PostureVarNames();
		const std::uint32_t frame = g_postureVarCache.NextFrame();
		const bool weaponChanged = g_postureVarCache.WeaponChanged(weaponState);
		Animation::WeaponLoweredInput posture{};
		posture.weaponState = weaponState;
		std::int32_t iv = 0;
		bool bv = false;
		if (nativeAiming ||
		    (g_postureVarCache.ReadInt(kPostureIsSighted, *holder, vars.isSighted, iv, frame, weaponChanged, kAbsentSlowReprobePeriod) && iv != 0) ||
		    (g_postureVarCache.ReadInt(kPostureSightedRequested, *holder, vars.sightedRequested, iv, frame, weaponChanged, kAbsentSlowReprobePeriod) && iv != 0)) {
			posture.isSighted = true;
			out.combatGraphBusy = true;
		}
		if ((g_postureVarCache.ReadBool(kPostureIsReloading, *holder, vars.isReloading, bv, frame, weaponChanged, kAbsentSlowReprobePeriod) && bv) ||
		    (g_postureVarCache.ReadBool(kPostureIsEquipping, *holder, vars.isEquipping, bv, frame, weaponChanged, kAbsentSlowReprobePeriod) && bv) ||
		    (g_postureVarCache.ReadInt(kPostureAttackState, *holder, vars.attackState, iv, frame, weaponChanged, kAbsentSlowReprobePeriod) && iv != 0) ||
		    (g_postureVarCache.ReadInt(kPostureIsBlindFiring, *holder, vars.isBlindFiring, iv, frame, weaponChanged, kAbsentSlowReprobePeriod) && iv != 0)) {
			out.combatGraphBusy = true;
		}
		if (!out.combatGraphBusy) {
			if ((g_postureVarCache.ReadInt(kPostureIsGunDown, *holder, vars.isGunDown, iv, frame, weaponChanged, kAbsentSlowReprobePeriod) && iv > 0) ||
			    (g_postureVarCache.ReadInt(kPostureSyncGunDown, *holder, vars.syncGunDown, iv, frame, weaponChanged, kAbsentSlowReprobePeriod) && iv > 0)) {
				posture.isGunDown = true;
			}
			if (g_postureVarCache.ReadInt(kPostureSyncRelaxedReadyAlert, *holder, vars.syncRelaxedReadyAlert, iv, frame, weaponChanged, kAbsentSlowReprobePeriod)) {
				posture.hasRelaxedReadyAlert = true;
				posture.relaxedReadyAlert = iv;
			}
			out.isWeaponLowered = Animation::IsWeaponLoweredPosture(posture);
		}
		{
			std::scoped_lock l{ g_postureCache.lock };
			g_postureCache.player = player;
			g_postureCache.nowNs = sampleNs;
			g_postureCache.weaponState = weaponState;
			g_postureCache.nativeAiming = nativeAiming;
			g_postureCache.result = out;
		}
		return out;
	}

	bool IsInThirdPersonCameraNow() noexcept
	{
		const auto* cam = RE::PlayerCamera::GetSingleton();
		return cam && cam->QCameraEquals(RE::CameraState::kThirdPerson);
	}

	bool IsInFirstPersonCameraNow() noexcept
	{
		const auto* cam = RE::PlayerCamera::GetSingleton();
		return cam && cam->IsInFirstPerson();
	}

	bool IsPlayerOnGround(const RE::PlayerCharacter* player) noexcept
	{
		const auto* ctrl = static_cast<const std::byte*>(ReadPlayerCharController(player));
		return ctrl && *reinterpret_cast<const std::uint32_t*>(ctrl + kCharCtrlStateOffset) == kCharStateOnGround;
	}

	float FirstPersonStyleScale(Config::FeelPreset preset) noexcept
	{
		switch (preset) {
		case Config::FeelPreset::kSnappy:
			return 1.10f;
		case Config::FeelPreset::kWeighted:
			return 0.88f;
		case Config::FeelPreset::kNatural:
		default:
			return 1.00f;
		}
	}

	void InvalidateFirstPersonGraphSnapshot() noexcept
	{
		std::scoped_lock l{ g_fpGraphShared.lock };
		g_fpGraphShared.valid = false;
		g_fpGraphShared.player = nullptr;
	}

	void ResetFirstPersonProbeCache() noexcept
	{
		g_fpVarCache.Reset();
		g_postureVarCache.Reset();
		g_fpPrevSliding.store(false, std::memory_order_relaxed);
		g_scannerCache.lastProbeNs.store(0ull, std::memory_order_relaxed);
		g_speedMultCache.fastValid.store(false, std::memory_order_release);
		{
			std::scoped_lock l{ g_postureCache.lock };
			g_postureCache.player = nullptr;
			g_postureCache.nowNs = 0;
		}
		{
			std::scoped_lock l{ g_ladderClimb.lock };
			g_ladderClimb.climb.Reset();
		}
		InvalidateFirstPersonGraphSnapshot();
	}

	bool TryReadFreshFirstPersonGraph(
		const RE::PlayerCharacter* player,
		std::uint64_t              nowNs,
		FirstPersonGraphSnapshot&  out) noexcept
	{
		if (!player) {
			return false;
		}
		std::scoped_lock l{ g_fpGraphShared.lock };
		if (!g_fpGraphShared.valid || g_fpGraphShared.player != player ||
		    nowNs < g_fpGraphShared.snap.nowNs ||
		    (nowNs - g_fpGraphShared.snap.nowNs) > kFpShareMaxAgeNs) {
			return false;
		}
		out = g_fpGraphShared.snap;
		return true;
	}

	bool ProbeFirstPersonSpecialStateBlocked(
		const RE::PlayerCharacter* player,
		const Input::Snapshot&     input,
		std::uint64_t              nowNs,
		float                      lastDt) noexcept
	{
		if (!player) {
			return true;
		}
		const auto cast = Audio::Footsteps::AdvancePowerCast(nowNs, lastDt);
		const bool castBlocks =
			(cast == PowerCast::State::kDash) ||
			(cast == PowerCast::State::kCasting) ||
			(cast == PowerCast::State::kAiming);

		bool inJumpState = false;
		bool hasSyncJumpState = false;
		std::int32_t syncJumpState = 0;
		bool hasIsTouchingGround = false;
		bool isTouchingGround = true;
		bool isInAir = false;
		bool isLanding = false;
		bool hasGravityScale = false;
		float nativeGravityScale = 1.0f;
		bool isMantling = false;
		bool isZeroG = false;
		bool isSwimming = false;
		bool isClimbingLadder = false;
		bool isInCover = false;
		bool gvIsSliding = false;
		bool isBleedingOut = false;
		bool isStaggered = false;
		bool isFurnitureExit = false;
		bool isPairedAnim = false;
		bool animObjActive = false;
		bool gvIsCasting = false;

		if (const auto* holder = static_cast<const RE::IAnimationGraphManagerHolder*>(player)) {
			const auto& vars = FirstPersonVarNames();
			const std::uint32_t gvFrame = g_fpVarCache.NextFrame();
			const bool seated = State::IsSittingOrSleeping(*player);
			const bool weaponChanged = g_fpVarCache.WeaponChanged(State::WeaponState(*player));
			isClimbingLadder = ProbeLadderClimb(*player);
			const bool actionTrigger = input.IsHeld(Input::Action::kActivate) || seated || isClimbingLadder || weaponChanged;
			const bool wasAirborne = g_fpVarCache.PrevAirborneOrLanding();
			const bool airTrigger = input.IsHeld(Input::Action::kJump) || wasAirborne;

			bool bv = false;
			std::int32_t iv = 0;
			float fv = 0.0f;

			if (g_fpVarCache.ReadBool(kFpInJumpState, *holder, vars.inJumpState, bv, gvFrame, airTrigger)) {
				inJumpState = bv;
			}
			if (g_fpVarCache.ReadInt(kFpSyncJumpState, *holder, vars.syncJumpState, iv, gvFrame, airTrigger)) {
				hasSyncJumpState = true;
				syncJumpState = iv;
			}
			if (holder->GetGraphVariableImplBool(vars.isTouchingGround, bv)) {
				hasIsTouchingGround = true;
				isTouchingGround = bv;
			}
			if (g_fpVarCache.ReadBool(kFpIsInAir, *holder, vars.isInAir, bv, gvFrame, airTrigger)) {
				isInAir = bv;
			}
			const bool airborneOrTouchdownCheck =
				inJumpState || isInAir || (hasSyncJumpState && syncJumpState != 0) ||
				(hasIsTouchingGround && !isTouchingGround) || wasAirborne;
			if (airborneOrTouchdownCheck && holder->GetGraphVariableImplBool(vars.isLanding, bv)) {
				isLanding = bv;
			}
			g_fpVarCache.SetPrevAirborneOrLanding(
				inJumpState || isInAir || isLanding ||
				(hasSyncJumpState && syncJumpState != 0) ||
				(hasIsTouchingGround && !isTouchingGround));

			std::int32_t curStateVal = -1;
			if (holder->GetGraphVariableImplInt(vars.state, iv)) {
				curStateVal = iv;
				if (iv == 6) isBleedingOut = true;
				if (iv == 7) isZeroG = true;
				if (iv == 8) isSwimming = true;
			}
			const bool stateChanged = g_fpVarCache.StateChanged(curStateVal);
			const bool forceAll = stateChanged || actionTrigger;

			const bool pollGravity = !g_fpVarCache.HasCachedGravity() || stateChanged || isZeroG || ((gvFrame & 15u) == 0u);
			if (pollGravity && holder->GetGraphVariableImplFloat(vars.gravityScale, fv) && std::isfinite(fv)) {
				g_fpVarCache.SetCachedGravityScale(fv);
			}
			if (isZeroG || stateChanged || g_fpVarCache.CachedSyncGravity() == 1 || ((gvFrame & 7u) == 0u)) {
				if (holder->GetGraphVariableImplInt(vars.syncGravity, iv)) {
					g_fpVarCache.SetCachedSyncGravity(iv);
				}
			}
			if (g_fpVarCache.HasCachedGravity()) {
				hasGravityScale = true;
				nativeGravityScale = g_fpVarCache.CachedGravityScale();
			}
			if (g_fpVarCache.CachedSyncGravity() == 1 ||
			    (hasGravityScale && nativeGravityScale <= 0.02f)) {
				isZeroG = true;
				nativeGravityScale = 0.0f;
				hasGravityScale = true;
			}

			if (isSwimming || stateChanged || g_fpVarCache.CachedSyncSwim() != 0 || ((gvFrame & 7u) == 1u)) {
				if (holder->GetGraphVariableImplInt(vars.syncSwimState, iv)) {
					g_fpVarCache.SetCachedSyncSwim(iv);
				}
			}
			if (g_fpVarCache.CachedSyncSwim() != 0) {
				isSwimming = true;
			}

			if (g_fpVarCache.ReadBool(kFpIsMantling, *holder, vars.isMantling, bv, gvFrame, airTrigger || forceAll, kAbsentSlowReprobePeriod)) {
				isMantling = bv;
			}
			if (g_fpVarCache.ReadFlag(kFpIsInCover, *holder, vars.isInCover, gvFrame, forceAll, kAbsentSlowReprobePeriod) ||
			    g_fpVarCache.ReadFlag(kFpIsEnteringCover, *holder, vars.isEnteringCover, gvFrame, forceAll, kAbsentSlowReprobePeriod) ||
			    g_fpVarCache.ReadFlag(kFpIsExitingCover, *holder, vars.isExitingCover, gvFrame, forceAll, kAbsentSlowReprobePeriod)) {
				isInCover = true;
			}
			const bool slidePollNeeded =
				State::IsSprinting(*player) ||
				Runtime().sneaking.load(std::memory_order_relaxed) ||
				input.IsHeld(Input::Action::kSneak) ||
				stateChanged ||
				g_fpPrevSliding.load(std::memory_order_relaxed);
			if (slidePollNeeded &&
			    g_fpVarCache.ReadFlag(kFpIsSliding, *holder, vars.isSliding, gvFrame, true, kAbsentSlowReprobePeriod)) {
				gvIsSliding = true;
			}
			if (!isBleedingOut &&
			    g_fpVarCache.ReadFlag(kFpIsBleedingOut, *holder, vars.isBleedingOut, gvFrame, stateChanged, kAbsentSlowReprobePeriod)) {
				isBleedingOut = true;
			}
			if (g_fpVarCache.ReadFlag(kFpIsStaggered, *holder, vars.isStaggered, gvFrame, stateChanged, kAbsentSlowReprobePeriod)) {
				isStaggered = true;
			}
			if (g_fpVarCache.ReadFlag(kFpIsFurnitureExit, *holder, vars.isFurnitureExit, gvFrame, forceAll, kAbsentSlowReprobePeriod)) {
				isFurnitureExit = true;
			}
			if (g_fpVarCache.ReadFlag(kFpPairedLead, *holder, vars.pairedLead, gvFrame, forceAll, kAbsentSlowReprobePeriod)) {
				isPairedAnim = true;
			}
			if (g_fpVarCache.ReadFlag(kFpAnimObjActive, *holder, vars.animObjActive, gvFrame, forceAll, kAbsentSlowReprobePeriod) ||
			    g_fpVarCache.ReadFlag(kFpHasAnimObjVisible, *holder, vars.hasAnimObjVisible, gvFrame, forceAll, kAbsentSlowReprobePeriod)) {
				animObjActive = true;
			}
			if (cast == PowerCast::State::kIdle &&
			    (g_fpVarCache.ReadFlag(kFpLeftHandCasting, *holder, vars.leftHandCasting, gvFrame, stateChanged, kAbsentSlowReprobePeriod) ||
			     g_fpVarCache.ReadFlag(kFpRightHandCasting, *holder, vars.rightHandCasting, gvFrame, stateChanged, kAbsentSlowReprobePeriod))) {
				gvIsCasting = true;
			}
		}

		{
			std::scoped_lock l{ g_fpGraphShared.lock };
			g_fpGraphShared.player = player;
			g_fpGraphShared.snap = {
				.nowNs = nowNs,
				.inJumpState = inJumpState,
				.hasSyncJumpState = hasSyncJumpState,
				.syncJumpState = syncJumpState,
				.hasIsTouchingGround = hasIsTouchingGround,
				.isTouchingGround = isTouchingGround,
				.isInAir = isInAir,
				.isLanding = isLanding,
				.hasGravityScale = hasGravityScale,
				.nativeGravityScale = nativeGravityScale,
				.isMantling = isMantling,
				.isZeroG = isZeroG,
				.isSwimming = isSwimming,
				.isClimbingLadder = isClimbingLadder,
				.isInCover = isInCover,
				.gvIsSliding = gvIsSliding,
				.isBleedingOut = isBleedingOut,
				.isStaggered = isStaggered,
				.isFurnitureExit = isFurnitureExit,
				.isPairedAnim = isPairedAnim,
				.animObjActive = animObjActive,
				.gvIsCasting = gvIsCasting,
			};
			g_fpGraphShared.valid = true;
		}

		const auto guarded = Audio::Footsteps::UpdateSlideAndCover(nowNs, gvIsSliding, isInCover,
			hasSyncJumpState && syncJumpState == 1);
		g_fpPrevSliding.store(guarded.sliding, std::memory_order_relaxed);
		if (hasSyncJumpState && syncJumpState == 0 && !isInAir && Audio::Footsteps::IsExternalGlideActive()) {
			Audio::Footsteps::ClearExternalGlide();
		}

		return inJumpState ||
		       (hasSyncJumpState && syncJumpState != 0) ||
		       (hasIsTouchingGround && !isTouchingGround) ||
		       isInAir || isLanding || isMantling || isZeroG || isSwimming ||
		       isClimbingLadder || guarded.inCover || guarded.sliding ||
		       isBleedingOut || isStaggered || isFurnitureExit || isPairedAnim ||
		       animObjActive || castBlocks || gvIsCasting;
	}

	bool IsPlayerHolstered(const RE::PlayerCharacter* player, const Input::Snapshot& input) noexcept
	{
		if (!player) return false;
		const std::uint8_t weaponState = State::WeaponState(*player);
		return weaponState == 0 && !input.IsHeld(Input::Action::kDraw);
	}

	bool ProbeHandScannerOpenMainThread(std::uint64_t nowNs) noexcept
	{
		const std::uint64_t sampleNs = (nowNs != 0ull) ? nowNs : Math::NowSteadyNs();
		const std::uint64_t lastNs = g_scannerCache.lastProbeNs.load(std::memory_order_acquire);
		if (lastNs != 0ull && sampleNs >= lastNs && (sampleNs - lastNs) < kTickMemoNs) {
			return g_scannerCache.open.load(std::memory_order_relaxed);
		}
		bool menuOpen = false;
		if (auto* ui = RE::UI::GetSingleton()) {
			static const auto* const monocleMenu = new RE::BSFixedString("MonocleMenu");
			if (ui->IsMenuOpen(*monocleMenu)) {
				menuOpen = true;
			}
		}
		bool ctxOpen = false;
		if (!menuOpen) {
			if (const auto* controls = RE::ControlMap::GetSingleton()) {
				const auto active = controls->GetActiveInputContexts();
				ctxOpen = active.size() <= 64u && std::ranges::contains(active, RE::UserEvents::INPUT_CONTEXT_ID::kMonocle,
					&RE::ControlMap::ActiveInputContext::inputContextID);
			}
		}
		const bool open = menuOpen || ctxOpen;
		Telemetry::DiagLog::Record(Telemetry::DiagLog::kScannerSources, (menuOpen ? 1u : 0u) | (ctxOpen ? 2u : 0u));
		g_scannerCache.open.store(open, std::memory_order_relaxed);
		g_scannerCache.lastProbeNs.store(sampleNs, std::memory_order_release);
		return open;
	}

	bool ProbeSeatedBodyShownMainThread(RE::PlayerCharacter& player) noexcept
	{
		// A pilot seat hides the first-person model instead. See OSF RE gameplay.first_person_seat.
		constexpr std::uint64_t kAppCulled = 1u;
		if (!State::IsSittingOrSleeping(player)) return false;
		const auto firstPersonModel = player.Get3D(true);
		return firstPersonModel && (firstPersonModel->flags & kAppCulled) != 0u;
	}

	bool ProbeLadderClimb(const RE::PlayerCharacter& player) noexcept
	{
		const auto& position = player.data.location;
		bool climbing = false;
		bool justLeftBehind = false;
		{
			std::scoped_lock l{ g_ladderClimb.lock };
			auto& climb = g_ladderClimb.climb;
			const bool wasLeftBehind = climb.LeftBehind();
			climbing = climb.Update(State::LadderTraversal(player), position.x, position.y);
			justLeftBehind = climb.LeftBehind() && !wasLeftBehind;
		}
		if (justLeftBehind) {
			REX::WARN("[Directional] Starfield still reports a ladder climb the player has walked away from. Ignoring it");
		}
		return climbing;
	}

	float ReadPlayerSpeedMultScale(RE::PlayerCharacter* player, std::uint64_t nowNs) noexcept
	{
		if (!player) {
			return 1.0f;
		}
		const std::uint64_t sampleNs = (nowNs != 0ull) ? nowNs : Math::NowSteadyNs();
		if (g_speedMultCache.fastValid.load(std::memory_order_acquire) &&
		    g_speedMultCache.fastPlayer.load(std::memory_order_relaxed) == player &&
		    sampleNs < g_speedMultCache.fastNextProbeNs.load(std::memory_order_relaxed)) {
			return g_speedMultCache.fastScale.load(std::memory_order_relaxed);
		}
		const auto* avs = RE::ActorValue::GetSingleton();
		if (!avs || !avs->speedMult) {
			return 1.0f;
		}
		auto& avOwner = static_cast<RE::ActorValueOwner&>(static_cast<RE::TESObjectREFR&>(*player));
		const float cur = avOwner.GetActorValue(*avs->speedMult);
		const float base = avOwner.GetBaseActorValue(*avs->speedMult);
		const float scale = NormalizeSpeedMult(cur, base);
		{
			std::scoped_lock l{ g_speedMultCache.lock };
			g_speedMultCache.fastPlayer.store(player, std::memory_order_relaxed);
			g_speedMultCache.fastScale.store(scale, std::memory_order_relaxed);
			g_speedMultCache.fastNextProbeNs.store(sampleNs + kSpeedMultCacheNs, std::memory_order_relaxed);
			g_speedMultCache.fastValid.store(true, std::memory_order_release);
		}
		return scale;
	}

	FacingHandoff ReadFacingHandoff(
		bool                       seated,
		bool                       scanner,
		const AnimationFeedback&   animation,
		const OsfPlaybackDecision& scene) noexcept
	{
		return {
			.seated = seated,
			.scanner = scanner,
			.blocksLocomotion = scene.blocksLocomotion,
			.animation = animation.facingBlockers,
			.movementLease = (API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_YieldMovement) != 0u,
		};
	}

	bool IsExternalMovementYielded() noexcept
	{
		if ((API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_YieldMovement) != 0u) {
			return true;
		}
		return Audio::Footsteps::IsGravDashActive() || Audio::Footsteps::IsExternalGlideActive();
	}

	bool IsExternal3DTraversalActive() noexcept
	{
		if (Runtime().osfMovementLocked.load(std::memory_order_relaxed)) {
			return false;
		}
		const auto extDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
		return extDrive.active &&
		       ((extDrive.flags & (kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ)) != 0u);
	}

	bool IsExternalTraversalOwned() noexcept
	{
		if (Runtime().osfMovementLocked.load(std::memory_order_relaxed)) {
			return false;
		}
		auto& bus = API::CharacterBus::GetSingleton();
		if (bus.QueryActiveMovementDrive().active) {
			return true;
		}
		return (bus.ActiveLeaseMask() & kOSFLease_YieldFullBodyPose) != 0u;
	}

	void SelectSettingsLocked(bool paused)
	{
		auto& rt = Runtime();
		const auto& config = Config::RuntimeConfig::GetSingleton();
		if (paused || config.Current(rt.movement.Settings())) return;
		rt.movement.SelectSettings(config.Latest());
	}

	void ClearPlayerCharCtrl3DVelFlag(RE::PlayerCharacter* player) noexcept
	{
		if (auto* ctrl = static_cast<std::byte*>(ReadPlayerCharController(player))) {
			ctrl[kCharCtrlUseFull3DVelOffset] = std::byte{};
		}
	}

	void DisarmThirdPersonOwnership(void* tpState) noexcept
	{
		auto& rt = Runtime();
		if (rt.extDrive3DActive.load(std::memory_order_acquire) &&
		    !API::CharacterBus::GetSingleton().QueryActiveMovementDrive().active) {
			if (rt.extDrive3DActive.exchange(false, std::memory_order_acq_rel)) {
				rt.extDriveLeftGround.store(false, std::memory_order_relaxed);
				ClearPlayerCharCtrl3DVelFlag(RE::PlayerCharacter::GetSingleton());
			}
		}
		rt.active.store(false, std::memory_order_relaxed);
		rt.combatSmoothActive.store(false, std::memory_order_relaxed);
		rt.combatAimCatchUpActive.store(false, std::memory_order_relaxed);
		// Re-enable vanilla footsteps immediately when leaving third person so first person
		// never loses steps if the third-person model stops composing.
		Audio::Footsteps::SetLocomotionActive(false);
		rt.movement.ResetPose();
		rt.movement.Update([&](SteeringState& steering, CameraState& camera) {
			rt.movement.StopSmoothing();
			steering = { .speedScale = steering.speedScale };
			camera = { .directionalEnabled = camera.directionalEnabled, .scannerOpen = camera.scannerOpen,
				.starfieldShowsBody = camera.starfieldShowsBody };
		});

		rt.animation.EndSteering();

		std::scoped_lock l{ rt.stateLock };
		rt.math.Reset();
		rt.gaitResolver.Reset();
		rt.lowered360Ctrl.Reset();

		const bool hadOurOwnership = rt.wasScreenSpaceApplied || rt.was360ActiveIn3P;
		if (rt.wasScreenSpaceApplied) {
			ScreenSpaceSetting().SetBool(false);
			rt.wasScreenSpaceApplied = false;
		}
		if (hadOurOwnership && State::IsThirdPersonState(tpState)) {
			auto& third = *static_cast<RE::ThirdPersonState*>(tpState);
			auto tpFreeRot = ReadThirdPersonFreeRot(third);
			DisarmScreenSpaceFreeRotation(tpFreeRot);
			WriteThirdPersonFreeRot(third, tpFreeRot);
		}
		rt.was360ActiveIn3P = false;
		rt.wasSmoothDriving = false;
		rt.thirdPersonStateDirty.store(false, std::memory_order_release);
	}

	void DisarmFirstPersonOwnership(bool preserveCarry) noexcept
	{
		auto& rt = Runtime();
		rt.firstPersonActive.store(false, std::memory_order_relaxed);
		rt.fpAdaptiveReady.store(false, std::memory_order_relaxed);
		rt.fpSpecialStateBlocked.store(false, std::memory_order_relaxed);
		rt.fpWeaponLoweredAllowed.store(false, std::memory_order_relaxed);

		std::scoped_lock l{ rt.stateLock };
		rt.fpMover.Reset();
		rt.fpGaitResolver.Reset();
		rt.fpReleaseGuard = {};
		rt.wasFirstPersonDriving = false;
		rt.fpUninputNativeTicks = 0u;
		if (!preserveCarry) {
			rt.viewCarry.Clear();
			rt.capsuleVel.Reset();
		}
		rt.firstPersonDirty.store(false, std::memory_order_release);
	}
}
