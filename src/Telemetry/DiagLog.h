#pragma once

#include "BuildConfig.h"

#if OSF_LOCOMOTION_DIAGNOSTIC

#include "Config/LocomotionConfig.h"
#include "Math/LocomotionMath.h"
#include "State/ActorState.h"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <format>
#include <mutex>
#include <string>

namespace OSF::Locomotion::Telemetry::DiagLog
{
	struct DriverSnapshot
	{
		bool          valid = false;
		bool          wantsActive = false;
		bool          active = false;
		std::uint8_t  mode = 0u;      // 0=Inactive, 1=Active, 2=Releasing
		std::uint8_t  bankMode = 0u;  // BankMode
		std::int32_t  clipIndex = -1;
		std::uint32_t camState = 999u;
		std::int32_t  gvFirstPerson = -1;
		std::uint8_t  weaponState = 0u;
		bool          weaponLowered = false;
		bool          allow360Smooth = false;
		bool          allowCombatSmooth = false;
		bool          nativeOverride = false;
		bool          facingBlocked = false;
		bool          hasAuthVel = false;
		bool          driverEnabled = false;
		bool          mmEnabled = false;
		bool          dirEnabled = false;
		bool          combatEnabled = false;
		float         gravityG = 1.0f;
		float         actualSpeed = 0.0f;
		float         desiredSpeed = 0.0f;
		std::uint32_t leaseMask = 0u;
		std::uint32_t blockerBits = 0u;
		const char*   yieldReason = "none";
		const char*   airYieldReason = "none";
	};

	enum BlockerBit : std::uint32_t
	{
		kBlkSit       = 1u << 0,
		kBlkScan      = 1u << 1,
		kBlkZeroG     = 1u << 2,
		kBlkSwim      = 1u << 3,
		kBlkLadder    = 1u << 4,
		kBlkMantle    = 1u << 5,
		kBlkCover     = 1u << 6,
		kBlkSlide     = 1u << 7,
		kBlkAir       = 1u << 8,
		kBlkLand      = 1u << 9,
		kBlkAnimObj   = 1u << 10,
		kBlkPowerCast = 1u << 11,
		kBlkFurnExit  = 1u << 12,
		kBlkPaired    = 1u << 13,
		kBlkStagger   = 1u << 14,
		kBlkBleed     = 1u << 15,
		kBlkParalyze  = 1u << 16,
		kBlkOsfScene  = 1u << 17,
		kBlkDrawKey   = 1u << 18,
		kBlkExtDrive  = 1u << 19,
		kBlkFullHold  = 1u << 20,
		kBlkBoost     = 1u << 21,
	};

	struct Counters
	{
		// Input hook
		std::atomic<std::uint32_t> inputTicks{ 0u };
		std::atomic<std::uint32_t> inputMenuPaused{ 0u };
		std::atomic<std::uint32_t> inputConsoleOpen{ 0u };
		std::atomic<std::uint32_t> inputFavOpen{ 0u };
		std::atomic<std::uint32_t> inputMoveEvents{ 0u };
		std::atomic<std::uint32_t> refreshModelOk{ 0u };
		std::atomic<std::uint32_t> refreshModelNull{ 0u };
		std::atomic<float>         lastInputX{ 0.0f };
		std::atomic<float>         lastInputY{ 0.0f };
		std::atomic_bool           lastUsingPad{ false };
		std::atomic_bool           lastScannerMenu{ false };
		std::atomic_bool           lastScannerCtx{ false };

		// ThirdPersonState::Update
		std::atomic<std::uint32_t> tpCalls{ 0u };
		std::atomic<std::uint32_t> tpRejected{ 0u };
		std::atomic<std::uint32_t> tpRejectedStateId{ 0u };
		std::atomic<std::uint64_t> tpRejectedVtblRva{ 0u };
		std::atomic<std::uint32_t> tpActiveCount{ 0u };
		std::atomic<std::uint32_t> tpCombatSmoothCount{ 0u };
		std::atomic<std::uint32_t> tpLastFlags{ 0u };

		// Movement filter / apply
		std::atomic<std::uint32_t> filterCalls{ 0u };
		std::atomic<std::uint32_t> filterEarlyRet{ 0u };
		std::atomic<std::uint32_t> filterSmooth{ 0u };
		std::atomic<std::uint32_t> filterFpActive{ 0u };
		std::atomic<std::uint32_t> filterFpBlocked{ 0u };
		std::atomic<std::uint32_t> filterFpUninput{ 0u };
		std::atomic<std::uint32_t> lastFpFailBits{ 0u };
		std::atomic<float>         lastVanillaSpeed{ 0.0f };
		std::atomic<float>         lastCmdSpeed{ 0.0f };
		std::atomic<float>         lastSpeedMult{ 1.0f };
		std::atomic<std::uint32_t> applyCalls{ 0u };
		std::atomic<std::uint32_t> arbiterSmooth{ 0u };
		std::atomic<std::uint32_t> arbiterFp{ 0u };
		std::atomic<std::uint32_t> commitSmooth{ 0u };
		std::atomic<std::uint32_t> commitFp{ 0u };

		// Compose & driver
		std::atomic<std::uint32_t> composeCalls{ 0u };
		std::atomic<std::uint32_t> composeAccept{ 0u };
		std::atomic<std::uint32_t> composeReplay{ 0u };
		std::atomic<std::uint32_t> composeReplayPaused{ 0u };
		std::atomic<std::uint32_t> composeNonPlayerOrMiss{ 0u };
		std::atomic<std::uint32_t> driverCalls{ 0u };
		std::atomic<std::uint32_t> driverEnsureFail{ 0u };
		std::atomic<std::uint32_t> driverActive{ 0u };
		std::atomic<std::uint32_t> driverYield{ 0u };
		std::atomic<std::uint32_t> driverSampleNull{ 0u };

		std::mutex                 snapLock;
		DriverSnapshot             lastDriver{};
		std::uint64_t              lastEmitNs = 0u;
		std::uint32_t              linesThisWorld = 0u;
		std::uint32_t              settingsLogs = 0u;
		std::uint64_t              lastStateKey = UINT64_MAX;
		bool                       hasPrevPos = false;
		float                      prevPosX = 0.0f;
		float                      prevPosY = 0.0f;
		std::uint64_t              prevPosNs = 0u;
	};

	[[nodiscard]] inline Counters& Get() noexcept
	{
		static Counters instance{};
		return instance;
	}

	inline void OnWorldReset(const char* reason) noexcept
	{
		auto& c = Get();
		{
			std::scoped_lock lock{ c.snapLock };
			c.lastDriver = {};
			c.lastEmitNs = 0u;
			c.linesThisWorld = 0u;
			c.lastStateKey = UINT64_MAX;
			c.hasPrevPos = false;
		}
		REX::INFO("[Diag] WorldReset (reason={})", reason ? reason : "unknown");
	}

	inline void OnSettingsApplied(const Config::FeelProfile& feel, bool applied) noexcept
	{
		auto& c = Get();
		std::scoped_lock lock{ c.snapLock };
		if (c.settingsLogs >= 40u) return;
		++c.settingsLogs;
		REX::INFO("[Diag] SettingsRefresh #{} (applied={}) -> Enabled={} MM={} 360={} Low360={} Combat={} Preset={} Speed={} ({:.2f}/{:.2f}/{:.2f}) FP={} StandingIdle={}",
			c.settingsLogs,
			applied ? 1 : 0,
			feel.enabled ? "ON" : "OFF",
			feel.enableMotionMatching ? "ON" : "OFF",
			feel.enableDirectional ? "ON" : "OFF",
			feel.enableLoweredWeapon360 ? "ON" : "OFF",
			feel.enableCombatLocomotion ? "ON" : "OFF",
			Config::FeelProfile::PresetName(feel.preset),
			Config::FeelProfile::SpeedProfileName(feel.speedProfile),
			feel.mover.walkSpeedMps, feel.mover.jogSpeedMps, feel.mover.sprintSpeedMps,
			Config::FeelProfile::FirstPersonModeName(feel.firstPersonMode),
			feel.standingIdle == Config::StandingIdle::kVanilla ? "Vanilla" : "OSF");
	}

	inline void RecordDriverSnapshot(const DriverSnapshot& snap) noexcept
	{
		auto& c = Get();
		std::scoped_lock lock{ c.snapLock };
		c.lastDriver = snap;
	}

	inline std::string FormatBlockerBits(std::uint32_t bits)
	{
		if (bits == 0u) return "none";
		struct Entry { std::uint32_t bit; const char* name; };
		static constexpr Entry kEntries[] = {
			{ kBlkSit, "sit" }, { kBlkScan, "scan" }, { kBlkZeroG, "zeroG" }, { kBlkSwim, "swim" },
			{ kBlkLadder, "ladder" }, { kBlkMantle, "mantle" }, { kBlkCover, "cover" }, { kBlkSlide, "slide" },
			{ kBlkAir, "air" }, { kBlkLand, "land" }, { kBlkAnimObj, "animObj" }, { kBlkPowerCast, "pCast" },
			{ kBlkFurnExit, "furnExit" }, { kBlkPaired, "paired" }, { kBlkStagger, "stag" }, { kBlkBleed, "bleed" },
			{ kBlkParalyze, "para" }, { kBlkOsfScene, "osf" }, { kBlkDrawKey, "drawKey" }, { kBlkExtDrive, "extDrive" },
			{ kBlkFullHold, "fullHold" }, { kBlkBoost, "boost" },
		};
		std::string out;
		for (const auto& e : kEntries) {
			if ((bits & e.bit) != 0u) {
				if (!out.empty()) out += ',';
				out += e.name;
			}
		}
		return out.empty() ? "none" : out;
	}

	// Raw values behind the blockers above. Shows which one is stuck, and any the probes have stopped reading.
	inline std::string FormatGraphValues(const RE::PlayerCharacter& player)
	{
		static constexpr const char* kFlags[] = {
			"bIsInCover", "bIsEnteringCover", "bIsExitingCover", "bIsSliding", "bIsMantling", "bIsBleedingOut",
			"bIsStaggered", "bIsFurnitureExit", "bPairedLead", "AnimObjActive", "bHasAnimObjectVisible",
			"bLeftHandCasting", "bRightHandCasting", "bInJumpState", "bIsInAir", "bIsLanding",
		};
		static constexpr const char* kStates[] = {
			"iState", "iSyncGravity", "iSyncSwimState", "iSyncJumpState", "iLadderClimbState",
		};
		const auto& holder = static_cast<const RE::IAnimationGraphManagerHolder&>(player);
		std::string out;
		for (const auto* name : kFlags) {
			const RE::BSFixedString variable{ name };
			bool         flag = false;
			std::int32_t value = 0;
			if ((holder.GetGraphVariableImplBool(variable, flag) && flag) ||
			    (holder.GetGraphVariableImplInt(variable, value) && value != 0)) {
				out += std::format("{} ", name);
			}
		}
		for (const auto* name : kStates) {
			std::int32_t value = 0;
			if (holder.GetGraphVariableImplInt(RE::BSFixedString{ name }, value)) {
				out += std::format("{}={} ", name, value);
			}
		}
		bool grounded = false;
		if (holder.GetGraphVariableImplBool(RE::BSFixedString{ "bIsTouchingGround" }, grounded)) {
			out += std::format("bIsTouchingGround={} ", grounded ? 1 : 0);
		}
		out += std::format("ladderTraversal={}", player.unk10A8 != 0u ? 1 : 0);
		return out;
	}

	inline void EmitMainThreadHeartbeat(bool screenSpaceIniVal, bool hasCachedModel) noexcept
	{
		auto& c = Get();
		const auto nowNs = Math::NowSteadyNs();

		auto* player = RE::PlayerCharacter::GetSingleton();
		auto* cam = RE::PlayerCamera::GetSingleton();
		const bool paused = RE::Main::GetSingleton() && RE::Main::GetSingleton()->isGameMenuPaused;
		std::uint32_t liveCam = 999u;
		if (cam) {
			for (std::uint32_t i = 0u; i < RE::CameraState::kTotal; ++i) {
				if (cam->currentState == cam->cameraStates[i]) {
					liveCam = i;
					break;
				}
			}
		}

		DriverSnapshot drv{};
		std::uint32_t lineNo = 0u;
		float worldSpeedMps = 0.0f;
		{
			std::scoped_lock lock{ c.snapLock };
			drv = c.lastDriver;
			const std::uint64_t stateKey =
				(static_cast<std::uint64_t>(liveCam & 0x3FFu)) |
				(static_cast<std::uint64_t>(drv.mode & 0x3u) << 10) |
				(static_cast<std::uint64_t>(drv.bankMode & 0x7u) << 12) |
				(static_cast<std::uint64_t>(paused ? 1u : 0u) << 15) |
				(static_cast<std::uint64_t>(drv.blockerBits & 0x3FFFFFu) << 16) |
				(static_cast<std::uint64_t>(drv.valid ? 1u : 0u) << 38) |
				(static_cast<std::uint64_t>(c.tpActiveCount.load(std::memory_order_relaxed) > 0u ? 1u : 0u) << 39) |
				(static_cast<std::uint64_t>(c.filterFpActive.load(std::memory_order_relaxed) > 0u ? 1u : 0u) << 40) |
				(static_cast<std::uint64_t>(c.tpRejected.load(std::memory_order_relaxed) > 0u ? 1u : 0u) << 41);

			const bool changed = (c.lastStateKey != UINT64_MAX && stateKey != c.lastStateKey);
			const std::uint64_t elapsed = (c.lastEmitNs != 0u && nowNs >= c.lastEmitNs) ? (nowNs - c.lastEmitNs) : UINT64_MAX;
			const std::uint64_t minGapNs = changed
				? 250'000'000ull
				: (c.linesThisWorld >= 60u ? 30'000'000'000ull :
				   c.linesThisWorld >= 40u ? 10'000'000'000ull :
				   paused                  ? 2'500'000'000ull : 1'000'000'000ull);
			if (c.linesThisWorld >= 240u || (c.lastEmitNs != 0u && elapsed < minGapNs)) {
				return;
			}
			// Wait until a player exists before spending the per-world budget on the main menu.
			if (!player && c.linesThisWorld >= 2u) {
				return;
			}
			if (player) {
				const float px = player->data.location.x;
				const float py = player->data.location.y;
				if (c.hasPrevPos && nowNs > c.prevPosNs) {
					const float dt = static_cast<float>(nowNs - c.prevPosNs) * 1e-9f;
					if (dt > 0.05f && dt < 5.0f) {
						worldSpeedMps = std::hypot(px - c.prevPosX, py - c.prevPosY) / dt;
					}
				}
				c.prevPosX = px;
				c.prevPosY = py;
				c.prevPosNs = nowNs;
				c.hasPrevPos = true;
			}
			c.lastEmitNs = nowNs;
			c.lastStateKey = stateKey;
			lineNo = ++c.linesThisWorld;
		}

		const auto inTicks = c.inputTicks.exchange(0u, std::memory_order_relaxed);
		const auto inPaused = c.inputMenuPaused.exchange(0u, std::memory_order_relaxed);
		const auto inCon = c.inputConsoleOpen.exchange(0u, std::memory_order_relaxed);
		const auto inFav = c.inputFavOpen.exchange(0u, std::memory_order_relaxed);
		const auto inEvts = c.inputMoveEvents.exchange(0u, std::memory_order_relaxed);
		const auto modOk = c.refreshModelOk.exchange(0u, std::memory_order_relaxed);
		const auto modNull = c.refreshModelNull.exchange(0u, std::memory_order_relaxed);

		const auto tpCalls = c.tpCalls.exchange(0u, std::memory_order_relaxed);
		const auto tpRej = c.tpRejected.exchange(0u, std::memory_order_relaxed);
		const auto tpAct = c.tpActiveCount.exchange(0u, std::memory_order_relaxed);
		const auto tpCb = c.tpCombatSmoothCount.exchange(0u, std::memory_order_relaxed);
		const auto tpFlags = c.tpLastFlags.load(std::memory_order_relaxed);

		const auto fltCalls = c.filterCalls.exchange(0u, std::memory_order_relaxed);
		const auto fltEarly = c.filterEarlyRet.exchange(0u, std::memory_order_relaxed);
		const auto fltSmooth = c.filterSmooth.exchange(0u, std::memory_order_relaxed);
		const auto fltFpAct = c.filterFpActive.exchange(0u, std::memory_order_relaxed);
		const auto fltFpBlk = c.filterFpBlocked.exchange(0u, std::memory_order_relaxed);
		const auto fltFpUnin = c.filterFpUninput.exchange(0u, std::memory_order_relaxed);
		const auto fpFailBits = c.lastFpFailBits.load(std::memory_order_relaxed);

		const auto appCalls = c.applyCalls.exchange(0u, std::memory_order_relaxed);
		const auto arbSmooth = c.arbiterSmooth.exchange(0u, std::memory_order_relaxed);
		const auto arbFp = c.arbiterFp.exchange(0u, std::memory_order_relaxed);
		const auto comSmooth = c.commitSmooth.exchange(0u, std::memory_order_relaxed);
		const auto comFp = c.commitFp.exchange(0u, std::memory_order_relaxed);

		const auto cmpCalls = c.composeCalls.exchange(0u, std::memory_order_relaxed);
		const auto cmpAcc = c.composeAccept.exchange(0u, std::memory_order_relaxed);
		const auto cmpRep = c.composeReplay.exchange(0u, std::memory_order_relaxed);
		const auto cmpRepP = c.composeReplayPaused.exchange(0u, std::memory_order_relaxed);
		const auto cmpMiss = c.composeNonPlayerOrMiss.exchange(0u, std::memory_order_relaxed);

		const auto drvCalls = c.driverCalls.exchange(0u, std::memory_order_relaxed);
		const auto drvBindFail = c.driverEnsureFail.exchange(0u, std::memory_order_relaxed);
		const auto drvAct = c.driverActive.exchange(0u, std::memory_order_relaxed);
		const auto drvYld = c.driverYield.exchange(0u, std::memory_order_relaxed);
		const auto drvNull = c.driverSampleNull.exchange(0u, std::memory_order_relaxed);

		const std::uint8_t liveWs = player ? State::WeaponState(*player) : 0u;
		const bool liveSit = player && State::IsSittingOrSleeping(*player);
		const bool liveSprint = player && State::IsSprinting(*player);

		REX::INFO("[Diag] #{} cam={} (3P=20,1P=0) paused={} player={} cachedModel={} ws={} sit={} spr={} ssIni={} scan(menu={},ctx={}) | in(ticks={},mvEvt={},blkP/C/F={}/{}/{},xy=({:+.2f},{:+.2f}),pad={},modOk/Null={}/{}) | spd(world={:.2f},van={:.2f},cmd={:.2f},mult={:.2f})",
			lineNo, liveCam, paused ? 1 : 0, player ? 1 : 0, hasCachedModel ? 1 : 0,
			liveWs, liveSit ? 1 : 0, liveSprint ? 1 : 0, screenSpaceIniVal ? 1 : 0,
			c.lastScannerMenu.load(std::memory_order_relaxed) ? 1 : 0,
			c.lastScannerCtx.load(std::memory_order_relaxed) ? 1 : 0,
			inTicks, inEvts, inPaused, inCon, inFav,
			c.lastInputX.load(std::memory_order_relaxed), c.lastInputY.load(std::memory_order_relaxed),
			c.lastUsingPad.load(std::memory_order_relaxed) ? 1 : 0,
			modOk, modNull,
			worldSpeedMps,
			c.lastVanillaSpeed.load(std::memory_order_relaxed),
			c.lastCmdSpeed.load(std::memory_order_relaxed),
			c.lastSpeedMult.load(std::memory_order_relaxed));

		REX::INFO("[Diag] #{} hooks: tp(calls={},rej={},act={},cbSm={},flags=0x{:03x}) flt(calls={},early={},sm={},fpAct={},fpBlk={},fpUnin={},fpBits=0x{:05x}) app(calls={},arbSm/Fp={}/{},comSm/Fp={}/{}) cmp(calls={},acc={},rep={}[p={}],miss={}) drv(calls={},bindF={},act={},yld={},null={})",
			lineNo,
			tpCalls, tpRej, tpAct, tpCb, tpFlags,
			fltCalls, fltEarly, fltSmooth, fltFpAct, fltFpBlk, fltFpUnin, fpFailBits,
			appCalls, arbSmooth, arbFp, comSmooth, comFp,
			cmpCalls, cmpAcc, cmpRep, cmpRepP, cmpMiss,
			drvCalls, drvBindFail, drvAct, drvYld, drvNull);

		if (tpRej > 0u) {
			REX::WARN("[Diag] #{} ThirdPersonState rejected by IsThirdPersonState (stateId={}, vtblRva=0x{:x})",
				lineNo,
				c.tpRejectedStateId.load(std::memory_order_relaxed),
				c.tpRejectedVtblRva.load(std::memory_order_relaxed));
		}

		if (player) {
			REX::INFO("[Diag] #{} graph: {}", lineNo, FormatGraphValues(*player));
		}

		if (drv.valid) {
			const auto blockers = FormatBlockerBits(drv.blockerBits);
			REX::INFO("[Diag] #{} driver: mode={} bank={} clip={} yield='{}' airYield='{}' | cam={} gv1P={} ws={} low={} | en(drv={},mm={},360={},cb={}) allow(360Sm={},cbSm={},natOvr={},facBlk={},authV={}) g={:.2f} spd(act={:.2f},des={:.2f}) lease=0x{:x} blockers=[{}]",
				lineNo,
				drv.mode, drv.bankMode, drv.clipIndex,
				drv.yieldReason ? drv.yieldReason : "?",
				drv.airYieldReason ? drv.airYieldReason : "?",
				drv.camState, drv.gvFirstPerson, drv.weaponState, drv.weaponLowered ? 1 : 0,
				drv.driverEnabled ? 1 : 0, drv.mmEnabled ? 1 : 0, drv.dirEnabled ? 1 : 0, drv.combatEnabled ? 1 : 0,
				drv.allow360Smooth ? 1 : 0, drv.allowCombatSmooth ? 1 : 0,
				drv.nativeOverride ? 1 : 0, drv.facingBlocked ? 1 : 0, drv.hasAuthVel ? 1 : 0,
				drv.gravityG, drv.actualSpeed, drv.desiredSpeed,
				drv.leaseMask, blockers);
		}
	}
}

#endif
