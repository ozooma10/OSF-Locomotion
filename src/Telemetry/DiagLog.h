#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>

#include "Animation/SaberFootwork.h"
#include "Movement/SaberAssist.h"

namespace OSF::Locomotion::Config
{
	struct FeelProfile;
}

// The optional "Detailed logging" setting. While it is off, every call site costs one relaxed load.
namespace OSF::Locomotion::Telemetry::DiagLog
{
	// How often each stage ran since the last entry.
	enum Event : std::size_t
	{
		kCameraUpdate,
		kCameraRejected,   // The third-person hook ran on a camera state it does not recognize.
		k360Active,
		kCombatSteering,
		kFilter,
		kFilterSmooth,
		kFilterFirstPerson,
		kMoveApplied,
		kPoseFrame,
		kPoseDriven,
		kPoseWithoutClip,  // Locomotion wanted the pose but had nothing to play.
		kPoseWithoutRig,
		kEventCount
	};

	enum Value : std::size_t
	{
		kGameSpeed,
		kCommandSpeed,
		kSpeedMultiplier,
		kValueCount
	};

	enum Bits : std::size_t
	{
		kCameraFlags,         // Set in PrepareThirdPersonUpdate.
		kFacingBlockers,      // Movement::FacingBlocker
		kFirstPersonBlockers, // Set in FilterMovementData.
		kScannerSources,      // 1 = MonocleMenu, 2 = input context.
		kBitsCount
	};

	struct DriverSnapshot
	{
		bool          active = false;
		std::uint8_t  mode = 0u;      // 0=Inactive, 1=Active, 2=Releasing
		std::uint8_t  bankMode = 0u;  // BankMode
		std::int32_t  clipIndex = -1;
		std::uint32_t cameraState = 0u;
		bool          firstPersonGraph = false;
		std::uint8_t  weaponState = 0u;
		bool          weaponLowered = false;
		bool          allow360Smooth = false;
		bool          allowCombatSmooth = false;
		bool          nativeOverride = false;
		bool          hasVelocity = false;
		float         gravityG = 1.0f;
		float         actualSpeed = 0.0f;
		float         desiredSpeed = 0.0f;
		std::uint32_t leaseMask = 0u;
		const char*   yieldReason = "none";
		const char*   airYieldReason = "none";
	};

	inline std::atomic_bool g_detailed{ false };
	inline std::array<std::atomic<std::uint32_t>, kEventCount> g_events{};
	inline std::array<std::atomic<float>, kValueCount>         g_values{};
	inline std::array<std::atomic<std::uint32_t>, kBitsCount>  g_bits{};

	[[nodiscard]] inline bool Detailed() noexcept { return g_detailed.load(std::memory_order_relaxed); }

	inline void Count(Event event, bool happened = true) noexcept
	{
		if (happened && Detailed()) g_events[event].fetch_add(1u, std::memory_order_relaxed);
	}

	inline void Record(Value value, float latest) noexcept
	{
		if (Detailed()) g_values[value].store(latest, std::memory_order_relaxed);
	}

	inline void Record(Bits bits, std::uint32_t latest) noexcept
	{
		if (Detailed()) g_bits[bits].store(latest, std::memory_order_relaxed);
	}

	// A light lightsaber cut that SaberAssist noticed, and how it met its target.
	void SaberCutStarts(std::int32_t code, bool steered, std::size_t enemies) noexcept;
	void SaberCutHits(const Movement::SaberAssist::Hit& hit) noexcept;
	// The planned steps under it.
	void SaberStepsBegin(Animation::SaberFootwork::Begin begins, const Movement::CutSteps& steps) noexcept;
	void SaberStepsEnd(Animation::SaberFootwork::End end) noexcept;

	void RecordDriver(const DriverSnapshot& snapshot) noexcept;
	void ApplySettings(const Config::FeelProfile& feel) noexcept;
	void OnWorldReset(const char* reason) noexcept;

	// Main thread, once per frame.
	void Update() noexcept;

	// The player's animation values that can stop 360 movement. Main thread.
	[[nodiscard]] std::string DescribeGraph(const RE::PlayerCharacter& player);
}
