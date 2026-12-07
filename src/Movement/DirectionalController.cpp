#include "Movement/DirectionalController.h"

#include "Input/InputObserver.h"
#include "Movement/DirectionalMath.h"
#include "State/InterOp.h"

#include "RE/M/Main.h"
#include "RE/P/PlayerCamera.h"
#include "RE/P/PlayerCharacter.h"
#include "REL/THook.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>

namespace OSF::Locomotion::Movement
{
	namespace
	{
		// Verified 1.16.244.0 IDs & offsets (static-proven via versionlib-1-16-244-0.bin + exe_query).
		constexpr REL::ID        kThirdPersonStateVtbl{ 459751 };
		constexpr std::size_t    kThirdPersonUpdateSlot = 12;
		constexpr std::size_t    kThirdPersonIsFreeRotSlot = 22;
		constexpr std::ptrdiff_t kTpStateIdOffset = 0x50;
		constexpr std::ptrdiff_t kTpFreeRotXOffset = 0x1E4;
		constexpr std::ptrdiff_t kTpTargetYawOffset = 0x22C;
		constexpr std::ptrdiff_t kTpCurrentYawOffset = 0x230;
		constexpr std::ptrdiff_t kTpPrevFreeRotXOffset = 0x248;
		constexpr std::ptrdiff_t kTpFreeRotEnabledOffset = 0x288;
		constexpr std::ptrdiff_t kTpPrevFreeRotEnabledOffset = 0x289;

		constexpr REL::ID        kMovementHandlerVtbl{ 433596 };
		constexpr std::size_t    kMovementHandlerUpdateSlot = 10;
		constexpr std::ptrdiff_t kMovementHandlerDataOffset = 0x40;

		// Primary PlayerCharacter vtable (RVA 0x4cbc448, COL subobject offset 0).
		// Slot 382 (+0xBF0, 0x141a338b0, ID 102676): ShouldTurnWithCamera().
		// Virtual callers: ThirdPersonState::HandleLookInput (zeroes freeRotationX),
		// IMovementPlayerControlsFilter, ApplyMovementDelta, and +0xF0 IMovementState thunk.
		// Direct CALL5 callers:
		//   - PlayerCharacter::FilterMovementData (ID 102905, 0x141a64700) + 0x334 (0x141a64a34)
		//   - PlayerCharacter yaw-rate helper (ID 102708, 0x141a3bda0) + 0x20 (0x141a3bdc0)
		//
		// PlayerCharacter + 0x6A0 IMovementPlayerControlsFilter vtable (RVA 0x4cbbcd0, ID 452435,
		// COL subobject offset 0x6A0), slot 1 = FilterMovementData (0x141a64700, ID 102905):
		//   void FilterMovementData(void* thisPlus6A0, const void* inData, void* outData, float dt)
		//   [outData + 0x18] is float yawAngularVelocity (rad/s) fed directly into ApplyMovement ->
		//   Havok character controller. Overwriting [outData + 0x18] post-call both suppresses
		//   mouse-orbit yaw leak AND drives Havok's capsule rotation natively without snap-back!
		constexpr REL::ID        kPlayerCharacterPrimaryVtbl{ 452447 };
		constexpr std::size_t    kPlayerShouldTurnWithCamSlot = 0xBF0 / 8;  // 382
		constexpr REL::ID        kPlayerShouldTurnWithCamFnId{ 102676 };
		constexpr REL::ID        kPlayerFilterMovementDataId{ 102905 };
		constexpr std::ptrdiff_t kFilterMovementDataTurnCallOff = 0x334;
		constexpr REL::ID        kPlayerYawRateHelperId{ 102708 };
		constexpr std::ptrdiff_t kYawRateHelperTurnCallOff = 0x20;
		constexpr REL::ID        kPlayerFilterVtbl{ 452435 };
		constexpr std::size_t    kPlayerFilterMovementDataSlot = 1;
		constexpr std::ptrdiff_t kPlayerFilterSubobjectOffset = 0x6A0;
		constexpr std::ptrdiff_t kMovementOutputYawVelOffset = 0x18;

		constexpr std::ptrdiff_t kActorWeaponStateOffset = 0xFC;
		constexpr REL::ID        kSetAngleFieldInternalId{ 63405 };

		using TpUpdate_t = void(void*, void*);
		using TpIsFreeRot_t = bool(void*);
		using MoveHandlerUpdate_t = void(void*);
		using PlayerShouldTurnWithCam_t = bool(RE::Actor*);
		using FilterMovementData_t = void(void*, const void*, void*, float);
		using SetAngleInternal_t = void(RE::TESObjectREFR*, const RE::NiPoint3&);

		std::optional<REL::THookVFT<TpUpdate_t>>                g_tpUpdateHook;
		std::optional<REL::THookVFT<TpIsFreeRot_t>>             g_tpIsFreeRotHook;
		std::optional<REL::THookVFT<MoveHandlerUpdate_t>>       g_moveUpdateHook;
		std::optional<REL::THookVFT<PlayerShouldTurnWithCam_t>> g_playerTurnWithCamVftHook;
		std::optional<REL::THook<PlayerShouldTurnWithCam_t>>    g_filterMoveTurnCallHook;
		std::optional<REL::THook<PlayerShouldTurnWithCam_t>>    g_yawRateTurnCallHook;
		std::optional<REL::THookVFT<FilterMovementData_t>>      g_filterMoveVftHook;
		std::atomic_bool                                        g_loggedFilterActive{ false };

		std::atomic_bool  g_rawLayoutSupported{ false };
		std::atomic_bool  g_enabled{ false };
		std::atomic_bool  g_active{ false };
		std::atomic_bool  g_inReversalBrake{ false };
		std::atomic<float> g_velX{ 0.0f };
		std::atomic<float> g_velY{ 0.0f };
		std::atomic<float> g_camWorldYaw{ 0.0f };
		std::atomic_bool   g_hasCamWorldYaw{ false };
		std::atomic<float> g_lastBrakeScale{ 1.0f };
		std::atomic<float> g_lastHeading{ 0.0f };

		std::mutex      g_stateLock;
		DirectionalMath g_math;
		bool            g_wasActive = false;

		bool HasVtableSubobjectOffset(REL::ID a_id, std::uint32_t a_expectedOffset) noexcept
		{
			const auto  vtbl = REL::Relocation<std::uintptr_t>{ a_id }.address();
			const auto* locator = *reinterpret_cast<const std::uint32_t* const*>(vtbl - sizeof(void*));
			return locator && locator[1] == a_expectedOffset;
		}

		bool IsPrimaryVtable(REL::ID a_id) noexcept
		{
			return HasVtableSubobjectOffset(a_id, 0);
		}

		bool IsValidThirdPersonState(const void* a_tp) noexcept
		{
			if (!a_tp) return false;
			const auto liveVptr = *reinterpret_cast<const std::uintptr_t*>(a_tp);
			const auto expected = REL::Relocation<std::uintptr_t>{ kThirdPersonStateVtbl }.address();
			if (liveVptr != expected) return false;
			const auto stateId = *reinterpret_cast<const std::uint32_t*>(
				reinterpret_cast<const std::byte*>(a_tp) + kTpStateIdOffset);
			return stateId == RE::CameraState::kThirdPerson;
		}

		void SetPlayerHeading(RE::PlayerCharacter* a_player, float a_newHeadingRad) noexcept
		{
			if (!a_player) return;
			static REL::Relocation<SetAngleInternal_t*> setAngle{ kSetAngleFieldInternalId };
			const RE::NiPoint3 angles{ a_player->data.angle.x, a_player->data.angle.y, Wrap2Pi(a_newHeadingRad) };
			setAngle(a_player, angles);
		}

		bool ShouldBeActive(RE::PlayerCharacter* a_player, const Input::Snapshot& a_input, bool& a_outWeaponYield) noexcept
		{
			a_outWeaponYield = false;
			if (!g_enabled.load(std::memory_order_relaxed) || !g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				return false;
			}
			if (!a_player) return false;
			if (auto* main = RE::Main::GetSingleton(); main && main->isGameMenuPaused) {
				return false;
			}
			auto* cam = RE::PlayerCamera::GetSingleton();
			if (!cam || !cam->IsInThirdPerson()) {
				return false;
			}
			const auto rawWeapon = *reinterpret_cast<const std::uint32_t*>(
				reinterpret_cast<const std::byte*>(a_player) + kActorWeaponStateOffset);
			const std::uint8_t weaponState = static_cast<std::uint8_t>(rawWeapon & 0x7u);
			if (weaponState != 0 || a_input.drawHeld) {
				a_outWeaponYield = true;
				return false;
			}
			if (State::InterOp::IsOSFScenePlayingOn(a_player)) {
				return false;
			}
			return true;
		}

		bool Hook_ThirdPersonIsFreeRotation(void* a_this)
		{
			if (g_active.load(std::memory_order_relaxed) && IsValidThirdPersonState(a_this)) {
				return true;
			}
			return (*g_tpIsFreeRotHook)(a_this);
		}

		bool VerifyCall5Target(REL::ID a_fnId, std::ptrdiff_t a_callOffset, REL::ID a_expectedTargetId) noexcept
		{
			const auto callAddr = REL::Relocation<std::uintptr_t>{ a_fnId }.address() + a_callOffset;
			const auto expected = REL::Relocation<std::uintptr_t>{ a_expectedTargetId }.address();
			const auto* op = reinterpret_cast<const std::uint8_t*>(callAddr);
			if (!op || *op != 0xE8) {
				return false;
			}
			const auto rel = *reinterpret_cast<const std::int32_t*>(callAddr + 1);
			const auto target = static_cast<std::uintptr_t>(static_cast<std::intptr_t>(callAddr + 5) + rel);
			return target == expected;
		}

		bool Hook_PlayerShouldTurnWithCameraVft(RE::Actor* a_this)
		{
			if (g_active.load(std::memory_order_relaxed) && a_this == RE::PlayerCharacter::GetSingleton()) {
				return false;
			}
			return (*g_playerTurnWithCamVftHook)(a_this);
		}

		bool Hook_FilterMoveShouldTurnWithCamera(RE::Actor* a_this)
		{
			if (g_active.load(std::memory_order_relaxed) && a_this == RE::PlayerCharacter::GetSingleton()) {
				return false;
			}
			return (*g_filterMoveTurnCallHook)(a_this);
		}

		bool Hook_YawRateShouldTurnWithCamera(RE::Actor* a_this)
		{
			if (g_active.load(std::memory_order_relaxed) && a_this == RE::PlayerCharacter::GetSingleton()) {
				return false;
			}
			return (*g_yawRateTurnCallHook)(a_this);
		}

		void Hook_FilterMovementData(void* a_thisPlus6A0, const void* a_inData, void* a_outData, float a_dt)
		{
			(*g_filterMoveVftHook)(a_thisPlus6A0, a_inData, a_outData, a_dt);

			if (!a_thisPlus6A0 || !a_outData || !g_active.load(std::memory_order_relaxed)) {
				return;
			}
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player) {
				return;
			}
			const auto* owner = reinterpret_cast<const std::byte*>(a_thisPlus6A0) - kPlayerFilterSubobjectOffset;
			if (owner != reinterpret_cast<const std::byte*>(player)) {
				return;
			}

			auto& outYawVel = *reinterpret_cast<float*>(
				reinterpret_cast<std::byte*>(a_outData) + kMovementOutputYawVelOffset);
			const float origYawVel = outYawVel;

			float newYawVel = 0.0f;
			if (a_dt > 1e-4f && a_dt < 0.25f) {
				const auto input = Input::InputObserver::GetSingleton().ReadSnapshot();
				const float camWorldYaw = g_camWorldYaw.load(std::memory_order_relaxed);
				const float actorHeading = Wrap2Pi(player->data.angle.z);
				const float vx = g_velX.load(std::memory_order_relaxed);
				const float vy = g_velY.load(std::memory_order_relaxed);

				std::scoped_lock l{ g_stateLock };
				const auto step = g_math.Step(
					input.moveX,
					input.moveY,
					input.sprintHeld,
					camWorldYaw,
					actorHeading,
					vx,
					vy,
					a_dt);
				newYawVel = step.deltaHeadingRad / a_dt;
				g_lastBrakeScale.store(step.brakeScale, std::memory_order_relaxed);
				g_lastHeading.store(step.newHeadingRad, std::memory_order_relaxed);
				g_inReversalBrake.store(step.inReversalBrake, std::memory_order_relaxed);
			}
			outYawVel = newYawVel;

			if (!g_loggedFilterActive.exchange(true, std::memory_order_relaxed)) {
				REX::INFO("[Directional] FilterMovementData hook active (dt={:.4f}, origYawVel={:.3f} -> newYawVel={:.3f})",
					a_dt, origYawVel, newYawVel);
			}
		}

		void Hook_ThirdPersonUpdate(void* a_this, void* a_cameraNode)
		{
			if (!g_rawLayoutSupported.load(std::memory_order_relaxed) || !IsValidThirdPersonState(a_this)) {
				(*g_tpUpdateHook)(a_this, a_cameraNode);
				return;
			}

			auto* player = RE::PlayerCharacter::GetSingleton();
			auto* bytes = reinterpret_cast<std::byte*>(a_this);
			auto& freeRotX = *reinterpret_cast<float*>(bytes + kTpFreeRotXOffset);
			auto& targetYaw = *reinterpret_cast<float*>(bytes + kTpTargetYawOffset);
			auto& currentYaw = *reinterpret_cast<float*>(bytes + kTpCurrentYawOffset);
			auto& prevFreeRotX = *reinterpret_cast<float*>(bytes + kTpPrevFreeRotXOffset);
			auto& freeRotEnabled = *reinterpret_cast<std::uint8_t*>(bytes + kTpFreeRotEnabledOffset);
			auto& prevFreeRotEnabled = *reinterpret_cast<std::uint8_t*>(bytes + kTpPrevFreeRotEnabledOffset);

			const auto input = Input::InputObserver::GetSingleton().ReadSnapshot();
			bool weaponYield = false;
			const bool wantsActive = ShouldBeActive(player, input, weaponYield);

			{
				std::scoped_lock l{ g_stateLock };

				if (wantsActive && player) {
					const float actorHeading = Wrap2Pi(player->data.angle.z);
					// ThirdPersonState::UpdateRotation (0x141e99a4a) ends every frame with
					// currentYaw (+0x230) = Wrap2Pi(actorHeading + freeRotX) when IsFreeRotationEnabled()
					// is true, and currentYaw = cameraYaw when false. So currentYaw ALREADY holds the
					// exact previous-frame camera world yaw — NEVER add freeRotX a second time!
					const float camWorldYaw = Wrap2Pi(currentYaw);

					if (!g_wasActive) {
						g_math.Reset();
						g_wasActive = true;
					}

					// Player heading is driven natively through Havok via FilterMovementData's yawVel
					// ([outData + 0x18]). Here we keep camera world yaw (actorHeading + freeRotX) strictly
					// invariant as Havok turns the character; HandleLookInput inside original Update()
					// adds this frame's mouse delta to freeRotX, and UpdateRotation() sets
					// currentYaw = Wrap2Pi(actorHeading + freeRotX) = camWorldYaw + dMouse.
					freeRotEnabled = 1;
					prevFreeRotEnabled = 1;
					targetYaw = actorHeading;
					currentYaw = actorHeading;
					freeRotX = WrapPi(camWorldYaw - actorHeading);
					prevFreeRotX = freeRotX;

					g_active.store(true, std::memory_order_relaxed);
				} else {
					if (g_wasActive && player) {
						// Pop-free handback to vanilla Starfield camera & facing.
						const float camWorldYaw = Wrap2Pi(currentYaw);
						if (weaponYield) {
							// Drawing weapon: snap player heading straight to crosshair camera yaw.
							SetPlayerHeading(player, camWorldYaw);
						}
						targetYaw = camWorldYaw;
						currentYaw = camWorldYaw;
						freeRotX = 0.0f;
						prevFreeRotX = 0.0f;
						freeRotEnabled = 0;
						prevFreeRotEnabled = 0;
						g_wasActive = false;
						g_math.Reset();
					}
					g_active.store(false, std::memory_order_relaxed);
					g_inReversalBrake.store(false, std::memory_order_relaxed);
					g_lastBrakeScale.store(1.0f, std::memory_order_relaxed);
				}
			}

			(*g_tpUpdateHook)(a_this, a_cameraNode);

			// After UpdateRotation() finishes, currentYaw (+0x230) holds the exact live camera
			// world yaw (including this frame's mouse/stick look delta) in both active and standby modes.
			g_camWorldYaw.store(Wrap2Pi(currentYaw), std::memory_order_relaxed);
			g_hasCamWorldYaw.store(true, std::memory_order_relaxed);
		}

		void Hook_MovementHandlerUpdate(void* a_this)
		{
			(*g_moveUpdateHook)(a_this);

			if (!a_this || !g_active.load(std::memory_order_relaxed)) {
				return;
			}
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player) return;

			const auto input = Input::InputObserver::GetSingleton().ReadSnapshot();
			const float rawMag = std::hypot(input.moveX, input.moveY);
			if (rawMag <= 0.08f) {
				return;
			}

			auto* dataPtr = *reinterpret_cast<std::byte**>(
				reinterpret_cast<std::byte*>(a_this) + kMovementHandlerDataOffset);
			if (!dataPtr) return;

			const float camYaw = g_camWorldYaw.load(std::memory_order_relaxed);
			const float actorHeading = Wrap2Pi(player->data.angle.z);
			const float brakeScale = g_lastBrakeScale.load(std::memory_order_relaxed);

			float locX = 0.0f;
			float locY = 0.0f;
			RemapCameraInputToActorLocal(input.moveX, input.moveY, actorHeading, camYaw, locX, locY);

			*reinterpret_cast<float*>(dataPtr + 0x00) = locX * brakeScale;
			*reinterpret_cast<float*>(dataPtr + 0x04) = locY * brakeScale;
		}
	}

	DirectionalController& DirectionalController::GetSingleton()
	{
		static DirectionalController instance;
		return instance;
	}

	void DirectionalController::SetRawLayoutSupport(bool a_supported) noexcept
	{
		g_rawLayoutSupported.store(a_supported, std::memory_order_relaxed);
	}

	bool DirectionalController::InstallHooks()
	{
		if (!g_rawLayoutSupported.load(std::memory_order_relaxed)) {
			REX::WARN("[Directional] Game version != 1.16.244.0 — skipping Phase 3 360-degree hooks");
			return false;
		}

		if (!IsPrimaryVtable(kThirdPersonStateVtbl)) {
			REX::ERROR("[Directional] AddressLib ID {} is not ThirdPersonState primary vtable — refusing hooks",
				kThirdPersonStateVtbl.id());
			return false;
		}
		if (!IsPrimaryVtable(kMovementHandlerVtbl)) {
			REX::ERROR("[Directional] AddressLib ID {} is not PlayerControls::MovementHandler primary vtable — refusing hooks",
				kMovementHandlerVtbl.id());
			return false;
		}
		if (!IsPrimaryVtable(kPlayerCharacterPrimaryVtbl)) {
			REX::ERROR("[Directional] AddressLib ID {} is not PlayerCharacter primary vtable — refusing hooks",
				kPlayerCharacterPrimaryVtbl.id());
			return false;
		}

		if (!HasVtableSubobjectOffset(kPlayerFilterVtbl, static_cast<std::uint32_t>(kPlayerFilterSubobjectOffset))) {
			REX::ERROR("[Directional] AddressLib ID {} is not PlayerCharacter+0x6A0 IMovementPlayerControlsFilter vtable — refusing hooks",
				kPlayerFilterVtbl.id());
			return false;
		}
		if (!VerifyCall5Target(kPlayerFilterMovementDataId, kFilterMovementDataTurnCallOff, kPlayerShouldTurnWithCamFnId)) {
			REX::ERROR("[Directional] CALL5 guard failed at FilterMovementData+0x{:X} — refusing hooks",
				kFilterMovementDataTurnCallOff);
			return false;
		}
		if (!VerifyCall5Target(kPlayerYawRateHelperId, kYawRateHelperTurnCallOff, kPlayerShouldTurnWithCamFnId)) {
			REX::ERROR("[Directional] CALL5 guard failed at YawRateHelper+0x{:X} — refusing hooks",
				kYawRateHelperTurnCallOff);
			return false;
		}

		g_tpUpdateHook.emplace("[Directional] ThirdPersonState::Update",
			kThirdPersonStateVtbl, kThirdPersonUpdateSlot, &Hook_ThirdPersonUpdate);
		g_tpIsFreeRotHook.emplace("[Directional] ThirdPersonState::IsFreeRotationEnabled",
			kThirdPersonStateVtbl, kThirdPersonIsFreeRotSlot, &Hook_ThirdPersonIsFreeRotation);
		g_moveUpdateHook.emplace("[Directional] PlayerControls::MovementHandler::Update",
			kMovementHandlerVtbl, kMovementHandlerUpdateSlot, &Hook_MovementHandlerUpdate);
		g_playerTurnWithCamVftHook.emplace("[Directional] PlayerCharacter::ShouldTurnWithCamera (VFT)",
			kPlayerCharacterPrimaryVtbl, kPlayerShouldTurnWithCamSlot, &Hook_PlayerShouldTurnWithCameraVft);
		g_filterMoveTurnCallHook.emplace("[Directional] FilterMovementData -> ShouldTurnWithCamera",
			kPlayerFilterMovementDataId, kFilterMovementDataTurnCallOff, &Hook_FilterMoveShouldTurnWithCamera);
		g_yawRateTurnCallHook.emplace("[Directional] YawRateHelper -> ShouldTurnWithCamera",
			kPlayerYawRateHelperId, kYawRateHelperTurnCallOff, &Hook_YawRateShouldTurnWithCamera);
		g_filterMoveVftHook.emplace("[Directional] PlayerCharacter::FilterMovementData",
			kPlayerFilterVtbl, kPlayerFilterMovementDataSlot, &Hook_FilterMovementData);

		if (!g_filterMoveTurnCallHook->Init() || !g_yawRateTurnCallHook->Init()) {
			REX::ERROR("[Directional] Failed to initialize CALL5 hooks (trampoline unavailable)");
			return false;
		}
		if (!g_tpUpdateHook->Enable() || !g_tpIsFreeRotHook->Enable() ||
			!g_moveUpdateHook->Enable() || !g_playerTurnWithCamVftHook->Enable() ||
			!g_filterMoveTurnCallHook->Enable() || !g_yawRateTurnCallHook->Enable() ||
			!g_filterMoveVftHook->Enable()) {
			REX::ERROR("[Directional] Failed to enable one or more Phase 3 hooks");
			return false;
		}

		const bool stridePresent = State::InterOp::IsStridePresent();
		g_enabled.store(!stridePresent, std::memory_order_relaxed);
		if (stridePresent) {
			REX::INFO("[Directional] Hooks INSTALLED — Stride (DyMC.dll) detected, built-in 360 mode in STANDBY (disable Stride in MO2 or press F5 to toggle)");
		} else {
			REX::INFO("[Directional] Hooks INSTALLED — built-in 360-degree directional movement + reversal braking ACTIVE (F5 to toggle)");
		}
		return true;
	}

	bool DirectionalController::ToggleEnabled()
	{
		const bool next = !g_enabled.load(std::memory_order_relaxed);
		g_enabled.store(next, std::memory_order_relaxed);
		REX::INFO("[Directional] Built-in 360-degree mode {}", next ? "ENABLED" : "DISABLED");
		State::InterOp::ShowHudNotice(next ? "OSF Locomotion: Built-in 360 ON (F5)" : "OSF Locomotion: Built-in 360 OFF (F5)");
		return next;
	}

	void DirectionalController::SetEnabled(bool a_enabled) noexcept
	{
		g_enabled.store(a_enabled, std::memory_order_relaxed);
	}

	bool DirectionalController::IsEnabled() const noexcept
	{
		return g_enabled.load(std::memory_order_relaxed);
	}

	bool DirectionalController::IsActive() const noexcept
	{
		return g_active.load(std::memory_order_relaxed);
	}

	bool DirectionalController::InReversalBrake() const noexcept
	{
		return g_inReversalBrake.load(std::memory_order_relaxed);
	}

	void DirectionalController::UpdateCapsuleVelocity(float a_velX, float a_velY) noexcept
	{
		g_velX.store(a_velX, std::memory_order_relaxed);
		g_velY.store(a_velY, std::memory_order_relaxed);
	}

	bool DirectionalController::TryGetCameraWorldYaw(float& a_outYawRad) const noexcept
	{
		if (!g_hasCamWorldYaw.load(std::memory_order_relaxed)) {
			return false;
		}
		a_outYawRad = g_camWorldYaw.load(std::memory_order_relaxed);
		return true;
	}

	void DirectionalController::OnWorldReset()
	{
		std::scoped_lock l{ g_stateLock };
		g_math.Reset();
		g_wasActive = false;
		g_active.store(false, std::memory_order_relaxed);
		g_inReversalBrake.store(false, std::memory_order_relaxed);
		g_velX.store(0.0f, std::memory_order_relaxed);
		g_velY.store(0.0f, std::memory_order_relaxed);
		g_hasCamWorldYaw.store(false, std::memory_order_relaxed);
		g_lastBrakeScale.store(1.0f, std::memory_order_relaxed);
		g_loggedFilterActive.store(false, std::memory_order_relaxed);
	}
}
