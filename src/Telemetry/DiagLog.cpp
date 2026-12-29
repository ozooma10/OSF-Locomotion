#include "Telemetry/DiagLog.h"

#include "Config/LocomotionConfig.h"
#include "Input/InputObserver.h"
#include "Math/LocomotionMath.h"
#include "Movement/DirectionalController.h"
#include "Movement/FacingBlockers.h"
#include "State/ActorState.h"
#include "Telemetry/TelemetryObserver.h"

#include <array>
#include <cmath>
#include <format>
#include <mutex>
#include <optional>
#include <string_view>

namespace OSF::Locomotion::Telemetry::DiagLog
{
	namespace
	{
		constexpr std::uint32_t kNoCamera = 999u;
		constexpr std::uint32_t kMaxEntriesPerLoad = 240u;
		constexpr std::uint32_t kMaxSettingsEntries = 40u;
		constexpr std::uint32_t kMaxSaberEntriesPerLoad = 600u;

		// A change in any of these writes an entry early.
		struct Situation
		{
			std::uint32_t    camera = kNoCamera;
			bool             paused = false;
			bool             active360 = false;
			bool             firstPerson = false;
			std::uint8_t     mode = 0u;
			std::uint8_t     bankMode = 0u;
			std::uint32_t    facingBlockers = 0u;
			std::string_view yieldReason;
			std::string_view airYieldReason;

			bool operator==(const Situation&) const = default;
		};

		struct Position
		{
			float         x = 0.0f;
			float         y = 0.0f;
			std::uint64_t ns = 0u;
		};

		struct Entries
		{
			std::uint32_t                 count = 0u;
			std::uint64_t                 lastNs = 0u;
			std::optional<Situation>      situation;
			std::optional<Position>       position;
			std::optional<DriverSnapshot> driver;
		};

		std::mutex    g_lock;
		Entries       g_entries{};
		std::uint32_t g_settingsEntries = 0u;
		std::atomic<std::uint32_t> g_saberEntries{ 0u };

		[[nodiscard]] bool TakeSaberEntry() noexcept
		{
			return Detailed() && g_saberEntries.fetch_add(1u, std::memory_order_relaxed) < kMaxSaberEntriesPerLoad;
		}

		void ClearCounts() noexcept
		{
			for (auto& event : g_events) event.store(0u, std::memory_order_relaxed);
		}

		[[nodiscard]] std::uint32_t CameraStateIndex() noexcept
		{
			const auto* camera = RE::PlayerCamera::GetSingleton();
			for (std::uint32_t i = 0u; camera && i < RE::CameraState::kTotal; ++i) {
				if (camera->currentState == camera->cameraStates[i]) return i;
			}
			return kNoCamera;
		}

		// Frequent at first, then sparse. A change is always written soon after it happens.
		[[nodiscard]] std::uint64_t EntryGapNs(std::uint32_t count, bool changed, bool paused) noexcept
		{
			if (changed) return 250'000'000u;
			if (count >= 60u) return 30'000'000'000u;
			if (count >= 40u) return 10'000'000'000u;
			return paused ? 2'500'000'000u : 1'000'000'000u;
		}

		[[nodiscard]] float SpeedSince(const std::optional<Position>& previous, const Position& now) noexcept
		{
			if (!previous || now.ns <= previous->ns) return 0.0f;
			const float seconds = static_cast<float>(now.ns - previous->ns) * 1e-9f;
			return seconds > 0.05f && seconds < 5.0f ? std::hypot(now.x - previous->x, now.y - previous->y) / seconds : 0.0f;
		}
	}

	void SaberCutStarts(std::int32_t code, bool steered, std::size_t enemies) noexcept
	{
		if (TakeSaberEntry()) REX::INFO("[Diag] Saber cut {} starts: steered={} enemies={}", code, steered, enemies);
	}

	void SaberCutHits(const Movement::SaberAssist::Hit& hit) noexcept
	{
		if (!TakeSaberEntry()) return;
		if (hit.target) {
			REX::INFO("[Diag] Saber cut {} hits: target={:08X} at {:.2f} m (wants {:.2f} m), {:+.0f} degrees off, turned {:+.0f} since {:.2f} s, held back for {:.2f} s",
				hit.code, hit.target, hit.meters, hit.stopM, hit.offRad * Math::kRadToDeg, hit.turnedRad * Math::kRadToDeg, hit.takenSec, hit.heldSec);
		} else {
			REX::INFO("[Diag] Saber cut {} hits: no target", hit.code);
		}
	}

	void SaberStepsBegin(Animation::SaberFootwork::Begin begins, const Movement::CutSteps& steps) noexcept
	{
		if (!TakeSaberEntry()) return;
		if (begins == Animation::SaberFootwork::Begin::kCut) {
			REX::INFO("[Diag] Saber steps: {:.2f} m in {:.2f} s until the hit", (steps.way.to - steps.way.from.at).Length(), steps.hitSec);
		} else {
			REX::INFO("[Diag] Saber steps: into a run at {:.1f} m/s", steps.onward.velocity.Length());
		}
	}

	void SaberStepsEnd(Animation::SaberFootwork::End end) noexcept
	{
		static constexpr std::array kWhy{ "", "done", "a foot could not follow the body", "nobody steers or not on the ground" };
		if (TakeSaberEntry()) REX::INFO("[Diag] Saber steps end: {}", kWhy[static_cast<std::size_t>(end)]);
	}

	void RecordDriver(const DriverSnapshot& snapshot) noexcept
	{
		std::scoped_lock lock{ g_lock };
		g_entries.driver = snapshot;
	}

	void ApplySettings(const Config::FeelProfile& feel) noexcept
	{
		const bool wasDetailed = g_detailed.exchange(feel.detailedLogging, std::memory_order_relaxed);
		if (feel.detailedLogging != wasDetailed) {
			REX::INFO("[Diag] Detailed logging {}", feel.detailedLogging ? "ON" : "OFF");
		}
		if (!feel.detailedLogging) return;

		std::scoped_lock lock{ g_lock };
		if (!wasDetailed) {
			g_entries = {};
			g_settingsEntries = 0u;
			ClearCounts();
		}
		if (g_settingsEntries >= kMaxSettingsEntries) return;
		++g_settingsEntries;
		REX::INFO("[Diag] Settings: enabled={} matching={} 360={} lowered360={} saber={} combat={} style={} speed={} ({:.2f}/{:.2f}/{:.2f}) firstPerson={}",
			feel.enabled, feel.enableMotionMatching, feel.enableDirectional, feel.enableLoweredWeapon360, feel.enableSaberAssist, feel.enableCombatLocomotion,
			Config::FeelProfile::PresetName(feel.preset), Config::FeelProfile::SpeedProfileName(feel.speedProfile),
			feel.mover.walkSpeedMps, feel.mover.jogSpeedMps, feel.mover.sprintSpeedMps,
			Config::FeelProfile::FirstPersonModeName(feel.firstPersonMode));
	}

	void OnWorldReset(const char* reason) noexcept
	{
		if (!Detailed()) return;
		{
			std::scoped_lock lock{ g_lock };
			g_entries = {};
		}
		g_saberEntries.store(0u, std::memory_order_relaxed);
		ClearCounts();
		REX::INFO("[Diag] World reset ({})", reason ? reason : "unknown");
	}

	std::string DescribeGraph(const RE::PlayerCharacter& player)
	{
		static constexpr const char* kFlags[]{
			"bIsInCover", "bIsEnteringCover", "bIsExitingCover", "bIsSliding", "bIsMantling", "bIsBleedingOut",
			"bIsStaggered", "bIsFurnitureExit", "bPairedLead", "AnimObjActive", "bHasAnimObjectVisible",
			"bLeftHandCasting", "bRightHandCasting", "bInJumpState", "bIsInAir", "bIsLanding",
		};
		static constexpr const char* kStates[]{
			"iState", "iSyncGravity", "iSyncSwimState", "iSyncJumpState", "iLadderClimbState",
		};
		const auto& graph = static_cast<const RE::IAnimationGraphManagerHolder&>(player);
		std::string text;
		for (const auto* name : kFlags) {
			// Some graphs store a flag as an integer.
			const RE::BSFixedString variable{ name };
			bool         flag = false;
			std::int32_t value = 0;
			if ((graph.GetGraphVariableImplBool(variable, flag) && flag) ||
			    (graph.GetGraphVariableImplInt(variable, value) && value != 0)) {
				text += std::format("{} ", name);
			}
		}
		for (const auto* name : kStates) {
			std::int32_t value = 0;
			if (graph.GetGraphVariableImplInt(RE::BSFixedString{ name }, value)) text += std::format("{}={} ", name, value);
		}
		float scale = 0.0f;
		if (graph.GetGraphVariableImplFloat(RE::BSFixedString{ "fGravityScale" }, scale)) {
			text += std::format("fGravityScale={:.3f} ", scale);
		}
		text += std::format("ladderTraversal={} paralyzed={} killMove={} pairedActive={}",
			State::LadderTraversal(player) != 0u, player.IsParalyzed(),
			player.boolFlags.all(RE::Actor::BOOL_FLAGS::kIsInKillMove), State::IsInPairedAnimation(player));
		return text;
	}

	void Update() noexcept
	{
		if (!Detailed()) return;
		const auto* player = RE::PlayerCharacter::GetSingleton();
		if (!player) return;

		const auto  nowNs = Math::NowSteadyNs();
		const auto* main = RE::Main::GetSingleton();
		const auto  drive = Movement::Directional::ReadDriveStatus();
		Situation situation{
			.camera = CameraStateIndex(),
			.paused = main && main->isGameMenuPaused,
			.active360 = drive.thirdPerson360,
			.firstPerson = drive.firstPerson,
			.facingBlockers = g_bits[kFacingBlockers].load(std::memory_order_relaxed),
		};
		const Position position{ player->data.location.x, player->data.location.y, nowNs };

		std::optional<DriverSnapshot> driver;
		std::uint32_t entry = 0u;
		float worldSpeed = 0.0f;
		{
			std::scoped_lock lock{ g_lock };
			driver = g_entries.driver;
			if (driver) {
				situation.mode = driver->mode;
				situation.bankMode = driver->bankMode;
				situation.yieldReason = driver->yieldReason;
				situation.airYieldReason = driver->airYieldReason;
			}
			const bool changed = g_entries.situation && *g_entries.situation != situation;
			if (g_entries.count >= kMaxEntriesPerLoad ||
			    (g_entries.count != 0u && nowNs - g_entries.lastNs < EntryGapNs(g_entries.count, changed, situation.paused))) {
				return;
			}
			worldSpeed = SpeedSince(g_entries.position, position);
			g_entries.position = position;
			g_entries.situation = situation;
			g_entries.lastNs = nowNs;
			entry = ++g_entries.count;
		}

		const auto take = [](Event event) { return g_events[event].exchange(0u, std::memory_order_relaxed); };
		const auto value = [](Value id) { return g_values[id].load(std::memory_order_relaxed); };
		const auto bits = [](Bits id) { return g_bits[id].load(std::memory_order_relaxed); };
		const auto input = Input::ReadSnapshot();

		REX::INFO("[Diag] #{} player: camera={} (3P=20, 1P=0) paused={} weapon={} seated={} sprinting={} scanner={} stick=({:+.2f},{:+.2f}) pad={} model={} speed(world={:.2f}, game={:.2f}, ours={:.2f}, multiplier={:.2f})",
			entry, situation.camera, situation.paused, State::WeaponState(*player), State::IsSittingOrSleeping(*player),
			State::IsSprinting(*player), bits(kScannerSources), input.moveX, input.moveY, input.usingGamepadStick,
			Observer::HasCachedPlayerModel(), worldSpeed, value(kGameSpeed), value(kCommandSpeed), value(kSpeedMultiplier));
		REX::INFO("[Diag] #{} stages: camera(updates={}, 360={}, blocked by [{}], combat={}, rejected={}, flags={:#05x}, screenSpace={}) movement(filter={}, smooth={}, firstPerson={}, firstPersonBlockers={:#07x}, applied={}) pose(frames={}, driven={}, noClip={}, noRig={})",
			entry, take(kCameraUpdate), take(k360Active), Movement::FacingBlockerNames(situation.facingBlockers),
			take(kCombatSteering), take(kCameraRejected), bits(kCameraFlags),
			drive.screenSpaceSetting,
			take(kFilter), take(kFilterSmooth), take(kFilterFirstPerson), bits(kFirstPersonBlockers), take(kMoveApplied),
			take(kPoseFrame), take(kPoseDriven), take(kPoseWithoutClip), take(kPoseWithoutRig));
		REX::INFO("[Diag] #{} graph: {}", entry, DescribeGraph(*player));
		if (!driver) return;
		REX::INFO("[Diag] #{} animation: active={} mode={} bank={} clip={} yield='{}' air='{}' | camera={} firstPersonGraph={} weapon={} lowered={} allow(360={}, combat={}, native={}, velocity={}) gravity={:.2f} speed(actual={:.2f}, desired={:.2f}) lease={:#x}",
			entry, driver->active, driver->mode, driver->bankMode, driver->clipIndex, driver->yieldReason, driver->airYieldReason,
			driver->cameraState, driver->firstPersonGraph,
			driver->weaponState, driver->weaponLowered, driver->allow360Smooth, driver->allowCombatSmooth,
			driver->nativeOverride, driver->hasVelocity, driver->gravityG, driver->actualSpeed, driver->desiredSpeed, driver->leaseMask);
	}
}
