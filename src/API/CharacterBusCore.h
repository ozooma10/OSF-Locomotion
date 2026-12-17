#pragma once

// Engine-free core state machine for the OSF Locomotion Character Bus (v1).
// Manages:
//   - Exclusive full-body actions with atomic movement and interruption delivery
//   - Control leases (TTL expiry & world-reset scoping)
//   - Momentum-preserving teleport carry windows (Blink)
//   - Prioritized, TTL-guarded external movement drives + exit-velocity carry (Parkour / Dodge)
//   - Two-way pose handoff blend duration hints
//   - Double-buffered player blackboard snapshots
//   - Deterministic ordered pre-compose pose layers (ActionOverride / PostLocomotion / PreComposeFinal)
//   - Lock-free-gated AnimGraph event listener registry
//
// Zero Starfield/Windows headers so `xmake test` covers every concurrency, ordering,
// expiry, priority, and reset invariant directly offline.

#include "Math/LocomotionMath.h"
#include "OSF/LocomotionAPI.h"
#include "Surface.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

namespace OSF::Locomotion::API
{
	struct TeleportCarrySnapshot
	{
		bool  active = false;
		bool  hasVelocity = false;
		float velX = 0.0f;
		float velY = 0.0f;
	};

	struct ActiveMovementDriveSnapshot
	{
		bool          active = false;
		std::uint32_t flags = 0u;
		std::int32_t  priority = 0;
		float         velWorld[3]{ 0.0f, 0.0f, 0.0f };
		float         targetHeadingRad = 0.0f;
		float         maxYawRateRadS = 12.0f;
		float         yawRateRadS = 0.0f;
	};

	struct ExitVelocitySnapshot
	{
		bool  hasVelocity = false;
		float velX = 0.0f;
		float velY = 0.0f;
	};

	struct SurfaceModifierSnapshot
	{
		bool active = false;
		SurfaceMotion motion;
		SurfaceKey context;
	};

	struct LookTargetSnapshot
	{
		bool          active = false;
		std::uint32_t mode = kOSFLookTarget_None;
		std::int32_t  priority = 0;
		float         weight = 0.0f;
		float         yawRad = 0.0f;
		float         pitchRad = 0.0f;
		float         targetWorld[3]{ 0.0f, 0.0f, 0.0f };
	};

	struct ResolvedLookTarget
	{
		bool  active = false;
		float yawDeg = 0.0f;
		float pitchDeg = 0.0f;
		float weight = 0.0f;
	};

	// Resolves an active cooperative look target into body-relative AimOffset angles
	// (degrees, CW+ yaw from visual forward, +up pitch) with smooth rear-hemisphere
	// and close-range attenuation so walking past a world target never snaps.
	[[nodiscard]] inline ResolvedLookTarget ResolveLookTarget(
		const LookTargetSnapshot& a_target,
		const float               a_capsuleWorld[3],
		bool                      a_isCrouching,
		float                     a_visualWorldHeadingRad) noexcept
	{
		if (!a_target.active || !std::isfinite(a_target.weight) || a_target.weight <= 1e-4f ||
		    !std::isfinite(a_visualWorldHeadingRad)) {
			return {};
		}

		const float baseWeight = std::clamp(a_target.weight, 0.0f, 1.0f);
		auto rearFade = [](float a_absYawDeg) noexcept {
			return 1.0f - Math::Smoothstep(95.0f, 130.0f, a_absYawDeg);
		};

		float rawYawDeg = 0.0f;
		float rawPitchDeg = 0.0f;
		float effWeight = baseWeight;

		switch (a_target.mode) {
		case kOSFLookTarget_WorldPosition: {
			if (!a_capsuleWorld ||
			    !std::isfinite(a_capsuleWorld[0]) || !std::isfinite(a_capsuleWorld[1]) || !std::isfinite(a_capsuleWorld[2]) ||
			    !std::isfinite(a_target.targetWorld[0]) || !std::isfinite(a_target.targetWorld[1]) || !std::isfinite(a_target.targetWorld[2])) {
				return {};
			}
			const float eyeX = a_capsuleWorld[0];
			const float eyeY = a_capsuleWorld[1];
			const float eyeZ = a_capsuleWorld[2] + (a_isCrouching ? 1.05f : 1.56f);
			const float dx = a_target.targetWorld[0] - eyeX;
			const float dy = a_target.targetWorld[1] - eyeY;
			const float dz = a_target.targetWorld[2] - eyeZ;
			const float distXY = Math::FastHypot(dx, dy);
			const float dist3D = std::sqrt(dx * dx + dy * dy + dz * dz);
			const float distFade = Math::Smoothstep(0.25f, 0.45f, dist3D);
			if (distFade <= 1e-4f) {
				return {};
			}
			rawYawDeg = Math::WrapPi(std::atan2(dx, dy) - a_visualWorldHeadingRad) * Math::kRadToDeg;
			rawYawDeg *= Math::Smoothstep(0.10f, 0.35f, distXY);
			rawPitchDeg = std::atan2(dz, std::max(distXY, 0.35f)) * Math::kRadToDeg;
			effWeight = baseWeight * distFade * rearFade(std::abs(rawYawDeg));
			break;
		}
		case kOSFLookTarget_WorldAngles: {
			if (!std::isfinite(a_target.yawRad) || !std::isfinite(a_target.pitchRad)) {
				return {};
			}
			rawYawDeg = Math::WrapPi(a_target.yawRad - a_visualWorldHeadingRad) * Math::kRadToDeg;
			rawPitchDeg = a_target.pitchRad * Math::kRadToDeg;
			effWeight = baseWeight * rearFade(std::abs(rawYawDeg));
			break;
		}
		case kOSFLookTarget_RelativeAngles: {
			if (!std::isfinite(a_target.yawRad) || !std::isfinite(a_target.pitchRad)) {
				return {};
			}
			rawYawDeg = Math::WrapPi(a_target.yawRad) * Math::kRadToDeg;
			rawPitchDeg = a_target.pitchRad * Math::kRadToDeg;
			break;
		}
		default:
			return {};
		}

		if (effWeight <= 1e-4f) {
			return {};
		}
		return ResolvedLookTarget{
			true,
			std::clamp(rawYawDeg, -90.0f, 90.0f),
			std::clamp(rawPitchDeg, -55.0f, 50.0f),
			effWeight
		};
	}

	struct PoseLayerDispatchEntry
	{
		OSFPoseLayerHandle handle = OSF_LOCOMOTION_INVALID_HANDLE;
	};

	struct RegisteredPoseLayer
	{
		OSFPoseLayerHandle     handle = OSF_LOCOMOTION_INVALID_HANDLE;
		std::uint32_t          stage = kOSFPoseStage_PostLocomotion;
		std::int32_t           priority = 0;
		OSFPoseLayerCallbackV1 callback = nullptr;
		void*                  userData = nullptr;
		std::string            ownerTag;
		std::size_t            inFlight = 0;
	};

	struct GraphEventDispatchEntry
	{
		OSFGraphEventHandle handle = OSF_LOCOMOTION_INVALID_HANDLE;
	};

	struct RegisteredGraphEventListener
	{
		OSFGraphEventHandle     handle = OSF_LOCOMOTION_INVALID_HANDLE;
		std::uint32_t           sourceMask = 0u;
		OSFGraphEventCallbackV1 callback = nullptr;
		void*                   userData = nullptr;
		std::string             ownerTag;
		std::size_t             inFlight = 0;
	};

	class CharacterBusCore
	{
	public:
		static constexpr std::size_t   kMaxLeases = 64u;
		static constexpr std::size_t   kMaxPoseLayers = 32u;
		static constexpr std::size_t   kMaxMovementDrives = 16u;
		static constexpr std::size_t   kMaxGraphEventListeners = 32u;
		static constexpr std::size_t   kMaxSurfaceModifiers = 16u;
		static constexpr std::uint32_t kMinSurfaceTtlMs = 50u;
		static constexpr std::uint32_t kMaxSurfaceTtlMs = 2000u;
		static constexpr float         kMinSurfaceMultiplier = 0.30f;
		static constexpr std::size_t   kMaxLookTargets = 16u;
		static constexpr std::uint32_t kMinLookTargetTtlMs = 50u;
		static constexpr std::uint32_t kMaxLookTargetTtlMs = 2000u;
		static constexpr std::uint32_t kMinTeleportCarryMs = 16u;
		static constexpr std::uint32_t kMaxTeleportCarryMs = 1000u;
		static constexpr std::uint32_t kMinMoveDriveTtlMs = 16u;
		static constexpr std::uint32_t kMaxMoveDriveTtlMs = 2000u;
		static constexpr std::uint32_t kMinHandoffBlendTtlMs = 50u;
		static constexpr std::uint32_t kMaxHandoffBlendTtlMs = 10000u;
		static constexpr float         kMaxMoveDriveVelXY = 35.0f;
		static constexpr float         kMaxMoveDriveVelZ = 25.0f;
		static constexpr float         kDefaultMaxYawRateRadS = 12.0f;
		static constexpr float         kMaxYawRateRadS = 24.0f;

		// --- 1. Control Leases ----------------------------------------------
		OSFLocomotionLeaseHandle AcquireLease(
			const char*   a_ownerTag,
			std::uint32_t a_flags,
			std::uint32_t a_ttlMs,
			std::uint32_t a_options,
			std::uint64_t a_nowNs) noexcept
		{
			ActionLock lock{ *this, a_nowNs };
			if ((_action.handle && (a_flags & kConflictingLeases)) || _leases.size() >= kMaxLeases) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			const OSFLocomotionLeaseHandle handle = NextHandleLocked();
			LeaseEntry entry{};
			entry.handle = handle;
			entry.flags = a_flags;
			entry.options = a_options;
			entry.expiresAtNs = ComputeExpiryNs(a_nowNs, a_ttlMs);
			entry.ownerTag = SanitizeTag(a_ownerTag);
			_leases.push_back(std::move(entry));
			RecomputeMaskLocked();
			return handle;
		}

		bool RefreshLease(
			OSFLocomotionLeaseHandle a_handle,
			std::uint32_t            a_flags,
			std::uint32_t            a_ttlMs,
			std::uint64_t            a_nowNs) noexcept
		{
			if (a_handle == OSF_LOCOMOTION_INVALID_HANDLE) {
				return false;
			}
			ActionLock lock{ *this, a_nowNs };
			if (_action.handle && (a_flags & kConflictingLeases)) return false;
			for (auto& lease : _leases) {
				if (lease.handle == a_handle) {
					lease.flags = a_flags;
					lease.expiresAtNs = ComputeExpiryNs(a_nowNs, a_ttlMs);
					RecomputeMaskLocked();
					return true;
				}
			}
			return false;
		}

		bool ReleaseLease(OSFLocomotionLeaseHandle a_handle) noexcept
		{
			if (a_handle == OSF_LOCOMOTION_INVALID_HANDLE) {
				return false;
			}
			std::scoped_lock lock{ _mutex };
			const auto it = std::find_if(_leases.begin(), _leases.end(),
				[a_handle](const LeaseEntry& e) { return e.handle == a_handle; });
			if (it == _leases.end()) {
				return false;
			}
			_leases.erase(it);
			RecomputeMaskLocked();
			return true;
		}

		[[nodiscard]] std::uint32_t ActiveLeaseMask(std::uint64_t a_nowNs) noexcept
		{
			if (!_hasLeases.load(std::memory_order_acquire)) {
				return 0u;
			}
			ActionLock lock{ *this, a_nowNs };
			return _cachedLeaseMask;
		}

		[[nodiscard]] std::size_t ActiveLeaseCount(std::uint64_t a_nowNs) noexcept
		{
			ActionLock lock{ *this, a_nowNs };
			return _leases.size();
		}

		// --- 2. Teleport Carry (Blink) --------------------------------------
		void NotifyTeleportCarry(
			float         a_velX,
			float         a_velY,
			bool          a_hasVelocity,
			std::uint32_t a_durationMs,
			std::uint64_t a_nowNs) noexcept
		{
			const std::uint32_t clampedMs = std::clamp(a_durationMs, kMinTeleportCarryMs, kMaxTeleportCarryMs);
			std::scoped_lock lock{ _mutex };
			_teleportCarryUntilNs = a_nowNs + static_cast<std::uint64_t>(clampedMs) * 1'000'000ull;
			_hasTeleportCarry.store(true, std::memory_order_release);
			if (a_hasVelocity && std::isfinite(a_velX) && std::isfinite(a_velY)) {
				_teleportCarryHasVel = true;
				_teleportCarryVelX = std::clamp(a_velX, -40.0f, 40.0f);
				_teleportCarryVelY = std::clamp(a_velY, -40.0f, 40.0f);
				_teleportCarryVelConsumed = false;
			} else {
				_teleportCarryHasVel = false;
				_teleportCarryVelX = 0.0f;
				_teleportCarryVelY = 0.0f;
				_teleportCarryVelConsumed = true;
			}
		}

		[[nodiscard]] TeleportCarrySnapshot QueryTeleportCarry(
			std::uint64_t a_nowNs,
			bool          a_consumeVelocity = false) noexcept
		{
			if (!_hasLeases.load(std::memory_order_acquire) &&
			    !_hasTeleportCarry.load(std::memory_order_acquire)) {
				return {};
			}
			ActionLock lock{ *this, a_nowNs };
			const bool leasePreserve = (_cachedLeaseMask & kOSFLease_PreserveTeleportVel) != 0u;
			const bool windowActive = (_teleportCarryUntilNs != 0ull && a_nowNs < _teleportCarryUntilNs);
			TeleportCarrySnapshot out{};
			out.active = leasePreserve || windowActive;
			if (windowActive && _teleportCarryHasVel && !_teleportCarryVelConsumed) {
				out.hasVelocity = true;
				out.velX = _teleportCarryVelX;
				out.velY = _teleportCarryVelY;
				if (a_consumeVelocity) {
					_teleportCarryVelConsumed = true;
				}
			}
			return out;
		}

		// --- 3. External Movement Drives (Parkour / Traversal / Dodge) ------
		OSFMovementDriveHandle SubmitMovementDrive(
			const char*               a_ownerTag,
			const OSFMovementDriveV1* a_drive,
			std::uint64_t             a_nowNs) noexcept
		{
			if (!ValidateMovementDriveInput(a_drive)) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			ActionLock lock{ *this, a_nowNs };
			if (_action.handle || _moveDrives.size() >= kMaxMovementDrives) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			const OSFMovementDriveHandle handle = NextHandleLocked();
			MovementDriveEntry entry{};
			entry.handle = handle;
			entry.ownerTag = SanitizeTag(a_ownerTag);
			ApplyDriveFields(entry, *a_drive, a_nowNs, ++_driveUpdateSeq);
			// Track whether another active drive outranks this entry (or vice versa) so a losing
			// drive that never actually drove the character can never seed exit velocity.
			bool outranked = false;
			for (auto& existing : _moveDrives) {
				if (DriveOutranks(existing, entry)) {
					outranked = true;
				} else {
					existing.superseded = true;
				}
			}
			entry.superseded = outranked;
			_moveDrives.push_back(std::move(entry));
			_hasMovementDrives.store(true, std::memory_order_release);
			_pendingExitVelHas = false;
			_hasPendingExitVel.store(false, std::memory_order_release);
			return handle;
		}

		bool UpdateMovementDrive(
			OSFMovementDriveHandle    a_handle,
			const OSFMovementDriveV1* a_drive,
			std::uint64_t             a_nowNs) noexcept
		{
			if (a_handle == OSF_LOCOMOTION_INVALID_HANDLE || !ValidateMovementDriveInput(a_drive)) {
				return false;
			}
			ActionLock lock{ *this, a_nowNs };
			MovementDriveEntry* updated = nullptr;
			for (auto& d : _moveDrives) {
				if (d.handle == a_handle) {
					ApplyDriveFields(d, *a_drive, a_nowNs, ++_driveUpdateSeq);
					updated = &d;
					break;
				}
			}
			if (!updated) {
				return false;
			}
			bool outranked = false;
			for (auto& other : _moveDrives) {
				if (other.handle == updated->handle) {
					continue;
				}
				if (DriveOutranks(other, *updated)) {
					outranked = true;
				} else {
					other.superseded = true;
				}
			}
			if (outranked) {
				updated->superseded = true;
			}
			return true;
		}

		bool ReleaseMovementDrive(OSFMovementDriveHandle a_handle, std::uint64_t a_nowNs) noexcept
		{
			if (a_handle == OSF_LOCOMOTION_INVALID_HANDLE) {
				return false;
			}
			ActionLock lock{ *this, a_nowNs };
			const auto it = std::find_if(_moveDrives.begin(), _moveDrives.end(),
				[a_handle](const MovementDriveEntry& d) { return d.handle == a_handle; });
			if (it == _moveDrives.end()) {
				return false;
			}
			const MovementDriveEntry released = *it;
			_moveDrives.erase(it);
			_hasMovementDrives.store(!_moveDrives.empty(), std::memory_order_release);
			if (_moveDrives.empty()) {
				QueueExitVelocityLocked(released, a_nowNs);
			}
			return true;
		}

		[[nodiscard]] ActiveMovementDriveSnapshot QueryActiveMovementDrive(std::uint64_t a_nowNs) noexcept
		{
			if (!_hasMovementDrives.load(std::memory_order_acquire)) {
				return {};
			}
			ActionLock lock{ *this, a_nowNs };
			const MovementDriveEntry* best = nullptr;
			if (_action.handle) {
				if (!_action.drive.flags) return {};
				best = &_action.drive;
			} else {
				if (_moveDrives.empty()) return {};
				best = &_moveDrives[0];
				for (const auto& drive : _moveDrives) {
					if (DriveOutranks(drive, *best)) best = &drive;
				}
				for (auto& drive : _moveDrives) {
					drive.superseded = (drive.handle != best->handle);
				}
			}
			ActiveMovementDriveSnapshot out{};
			out.active = true;
			out.flags = best->flags;
			out.priority = best->priority;
			out.velWorld[0] = best->velWorld[0];
			out.velWorld[1] = best->velWorld[1];
			out.velWorld[2] = best->velWorld[2];
			out.targetHeadingRad = best->targetHeadingRad;
			out.maxYawRateRadS = best->maxYawRateRadS;
			out.yawRateRadS = best->yawRateRadS;
			return out;
		}

		[[nodiscard]] ExitVelocitySnapshot ConsumePendingExitVelocity(
			std::uint64_t a_nowNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
				std::chrono::steady_clock::now().time_since_epoch()).count()) noexcept
		{
			if (!_hasPendingExitVel.load(std::memory_order_acquire)) {
				return {};
			}
			std::scoped_lock lock{ _mutex };
			if (!_pendingExitVelHas) {
				_hasPendingExitVel.store(false, std::memory_order_release);
				return {};
			}
			ExitVelocitySnapshot out{};
			if (a_nowNs < _pendingExitUntilNs) {
				out = { true, _pendingExitVelX, _pendingExitVelY };
			}
			_pendingExitVelHas = false;
			_pendingExitVelX = 0.0f;
			_pendingExitVelY = 0.0f;
			_hasPendingExitVel.store(false, std::memory_order_release);
			return out;
		}

		// --- 4. Pose Handoff Blend Hints ------------------------------------
		void SetPoseHandoffBlend(
			float         a_entryBlendSec,
			float         a_exitBlendSec,
			std::uint32_t a_ttlMs,
			std::uint64_t a_nowNs) noexcept
		{
			ActionLock lock{ *this, a_nowNs };
			if (!_action.handle) SetBlendLocked(a_entryBlendSec, a_exitBlendSec, a_ttlMs, a_nowNs);
		}

		bool ConsumeEntryBlendSec(std::uint64_t a_nowNs, float& a_outSec) noexcept
		{
			if (!_hasHandoffHint.load(std::memory_order_acquire)) {
				return false;
			}
			ActionLock lock{ *this, a_nowNs };
			if (!_hasEntryBlendHint) {
				return false;
			}
			a_outSec = _entryBlendHintSec;
			_hasEntryBlendHint = false;
			_hasHandoffHint.store(_hasEntryBlendHint || _hasExitBlendHint, std::memory_order_release);
			return true;
		}

		bool ConsumeExitBlendSec(std::uint64_t a_nowNs, float& a_outSec) noexcept
		{
			if (!_hasHandoffHint.load(std::memory_order_acquire)) {
				return false;
			}
			ActionLock lock{ *this, a_nowNs };
			if (!_hasExitBlendHint) {
				return false;
			}
			a_outSec = _exitBlendHintSec;
			_hasExitBlendHint = false;
			_hasHandoffHint.store(_hasEntryBlendHint || _hasExitBlendHint, std::memory_order_release);
			return true;
		}

		// --- 5. Blackboard --------------------------------------------------
		// Claim the tick before any graph probes or callbacks. Replays use a private
		// snapshot so polling clients still see the original touchdown pulse.
		[[nodiscard]] bool BeginCompose(std::uint64_t a_nowNs, bool a_paused, bool a_hasStamp,
			std::uint32_t a_stamp, OSFLocomotionBlackboardV1& a_replay) noexcept
		{
			std::scoped_lock lock{ _mutex };
			const bool repeated = a_hasStamp && _hasStartedStamp && a_stamp == _startedStamp;
			const bool tooSoon = _lastStartNs != 0 && a_nowNs < _lastStartNs + 2'000'000ull;
			if (!a_paused && !repeated && !tooSoon) {
				_lastStartNs = a_nowNs;
				_hasStartedStamp = a_hasStamp;
				_startedStamp = a_stamp;
				return true;
			}
			a_replay = _hasBlackboard ? _blackboard : OSFLocomotionBlackboardV1{};
			a_replay.structSize = sizeof(a_replay);
			a_replay.simDtSec = 0.0f;
			a_replay.extFlags2 &= ~kOSFBBExt2_JustTouchedDown;
			if (a_paused) {
				_lastStartNs = 0;
				_hasStartedStamp = false;
				a_replay.engineFrameStamp = a_stamp;
				a_replay.extFlags |= kOSFBBExt_Paused;
			}
			return false;
		}

		void PublishBlackboard(const OSFLocomotionBlackboardV1& a_bb) noexcept
		{
			std::scoped_lock lock{ _mutex };
			_blackboard = a_bb;
			_blackboard.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			_hasBlackboard = true;
			if ((a_bb.extFlags & kOSFBBExt_Paused) != 0u) {
				_hasPublishedFrameStamp = false;
			}
		}

		// Publishes a simulated frame's blackboard while rejecting same-frame duplicate compose passes
		// so shadow/reflection passes never overwrite velocity, gravity, or one-shot landing flags.
		bool PublishBlackboardForFrame(
			const OSFLocomotionBlackboardV1& a_bb,
			bool                             a_hasFrameStamp,
			bool                             a_isDuplicatePass) noexcept
		{
			std::scoped_lock lock{ _mutex };
			if (a_isDuplicatePass) {
				return false;
			}
			if (a_hasFrameStamp && _hasBlackboard && _hasPublishedFrameStamp &&
			    a_bb.engineFrameStamp == _lastPublishedFrameStamp) {
				return false;
			}
			_blackboard = a_bb;
			_blackboard.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			_hasBlackboard = true;
			_lastPublishedFrameStamp = a_bb.engineFrameStamp;
			_hasPublishedFrameStamp = a_hasFrameStamp;
			return true;
		}

		[[nodiscard]] bool CopyBlackboard(OSFLocomotionBlackboardV1* a_out) const noexcept
		{
			if (!a_out) {
				return false;
			}
			constexpr std::size_t kMinV10Size = offsetof(OSFLocomotionBlackboardV1, havokWallNormal);
			const std::uint32_t callerSize = a_out->structSize;
			if (callerSize != 0u && callerSize < kMinV10Size) {
				return false;
			}
			std::scoped_lock lock{ _mutex };
			if (!_hasBlackboard) {
				return false;
			}
			const std::size_t copyBytes = (callerSize == 0u)
				? sizeof(OSFLocomotionBlackboardV1)
				: std::min<std::size_t>(callerSize, sizeof(OSFLocomotionBlackboardV1));
			std::memcpy(a_out, &_blackboard, copyBytes);
			a_out->structSize = static_cast<std::uint32_t>(copyBytes);
			return true;
		}

		// --- 6. Ordered Pre-Compose Pose Layers -----------------------------
		OSFPoseLayerHandle RegisterPoseLayer(
			const char*            a_ownerTag,
			std::uint32_t          a_stage,
			std::int32_t           a_priority,
			OSFPoseLayerCallbackV1 a_callback,
			void*                  a_userData) noexcept
		{
			if (!a_callback || StageBitFor(a_stage) == 0u) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			std::scoped_lock lock{ _mutex };
			if (_poseLayers.size() >= kMaxPoseLayers) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			const OSFPoseLayerHandle handle = NextHandleLocked();
			RegisteredPoseLayer layer{};
			layer.handle = handle;
			layer.stage = a_stage;
			layer.priority = a_priority;
			layer.callback = a_callback;
			layer.userData = a_userData;
			layer.ownerTag = SanitizeTag(a_ownerTag);
			_poseLayers.push_back(std::move(layer));
			std::stable_sort(_poseLayers.begin(), _poseLayers.end(),
				[](const RegisteredPoseLayer& a, const RegisteredPoseLayer& b) {
					if (a.stage != b.stage) return a.stage < b.stage;
					if (a.priority != b.priority) return a.priority < b.priority;
					return a.handle < b.handle;
				});
			RecomputePoseStageMaskLocked();
			return handle;
		}

		bool UnregisterPoseLayer(OSFPoseLayerHandle a_handle) noexcept
		{
			return Retire(_poseLayers, a_handle, &CharacterBusCore::RecomputePoseStageMaskLocked);
		}

		bool InvokePoseLayer(OSFPoseLayerHandle a_handle, const OSFPoseLayerContextV1* a_context)
		{
			return Deliver(_poseLayers, a_handle, a_context);
		}

		[[nodiscard]] bool HasPoseLayers() const noexcept
		{
			return _poseStageMask.load(std::memory_order_acquire) != 0u;
		}

		[[nodiscard]] bool HasStageLayers(std::uint32_t a_stage) const noexcept
		{
			const std::uint32_t bit = StageBitFor(a_stage);
			return bit != 0u && (_poseStageMask.load(std::memory_order_acquire) & bit) != 0u;
		}

		// Snapshot the order only. An earlier callback may remove a later one.
		std::size_t SnapshotStageLayers(
			std::uint32_t                                       a_stage,
			std::array<PoseLayerDispatchEntry, kMaxPoseLayers>& a_out) const noexcept
		{
			if (!HasStageLayers(a_stage)) {
				return 0u;
			}
			std::scoped_lock lock{ _mutex };
			std::size_t count = 0u;
			for (const auto& layer : _poseLayers) {
				if (layer.callback && layer.stage == a_stage && count < a_out.size()) {
					a_out[count++] = { layer.handle };
				}
			}
			return count;
		}

		[[nodiscard]] std::size_t PoseLayerCount() const noexcept
		{
			std::scoped_lock lock{ _mutex };
			return std::count_if(_poseLayers.begin(), _poseLayers.end(), [](const auto& layer) { return layer.callback != nullptr; });
		}

		// --- 7. AnimGraph Event Listeners -----------------------------------
		OSFGraphEventHandle RegisterGraphEventListener(
			const char*             a_ownerTag,
			std::uint32_t           a_sourceMask,
			OSFGraphEventCallbackV1 a_callback,
			void*                   a_userData) noexcept
		{
			const std::uint32_t masked = a_sourceMask & kOSFGraphEvent_All;
			if (!a_callback || masked == 0u) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			std::scoped_lock lock{ _mutex };
			if (_graphListeners.size() >= kMaxGraphEventListeners) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			const OSFGraphEventHandle handle = NextHandleLocked();
			RegisteredGraphEventListener entry{};
			entry.handle = handle;
			entry.sourceMask = masked;
			entry.callback = a_callback;
			entry.userData = a_userData;
			entry.ownerTag = SanitizeTag(a_ownerTag);
			_graphListeners.push_back(std::move(entry));
			RecomputeGraphListenerMaskLocked();
			return handle;
		}

		bool UnregisterGraphEventListener(OSFGraphEventHandle a_handle) noexcept
		{
			return Retire(_graphListeners, a_handle, &CharacterBusCore::RecomputeGraphListenerMaskLocked);
		}

		bool InvokeGraphEventListener(OSFGraphEventHandle a_handle, const OSFGraphEventV1* a_context)
		{
			return Deliver(_graphListeners, a_handle, a_context);
		}

		[[nodiscard]] std::uint32_t GraphEventSourceMask() const noexcept
		{
			return _graphListenerMask.load(std::memory_order_acquire);
		}

		std::size_t SnapshotGraphEventListeners(
			std::uint32_t                                                 a_sourceBit,
			std::array<GraphEventDispatchEntry, kMaxGraphEventListeners>& a_out) const noexcept
		{
			if ((_graphListenerMask.load(std::memory_order_acquire) & a_sourceBit) == 0u) {
				return 0u;
			}
			std::scoped_lock lock{ _mutex };
			std::size_t count = 0u;
			for (const auto& listener : _graphListeners) {
				if (listener.callback && (listener.sourceMask & a_sourceBit) != 0u && count < a_out.size()) {
					a_out[count++] = { listener.handle };
				}
			}
			return count;
		}

		// The action token covers both pose and drive. No intermediate lease or
		// movement handle is visible to legacy release/update calls.
		OSFActionOwnerHandle RegisterActionOwner(const char* tag, OSFActionInterruptedCallbackV1 callback,
			void* userData)
		{
			if (!callback) return 0;
			std::scoped_lock lock{ _mutex };
			if (_actionOwners.size() >= kMaxPoseLayers) return 0;
			const auto handle = NextHandleLocked();
			_actionOwners.push_back({ handle, callback, userData, SanitizeTag(tag) });
			return handle;
		}

		bool UnregisterActionOwner(OSFActionOwnerHandle owner) noexcept
		{
			return Retire(_actionOwners, owner, &CharacterBusCore::CheckOwnerLocked);
		}

		OSFActionHandle AcquireAction(OSFActionOwnerHandle owner, const OSFActionRequestV1* request,
			const OSFMovementDriveV1* drive, std::uint64_t now) noexcept
		{
			constexpr std::uint32_t allowed = kOSFLease_YieldFullBodyPose |
				kOSFLease_SuppressVanillaFootsteps | kOSFLease_TakeOverVanillaMantle;
			if (!owner || !request || request->structSize < sizeof(*request) ||
			    !ValidActionPriority(request->priority) || (request->leaseFlags & ~allowed) ||
			    !ValidActionUpdate(request->ttlMs, drive)) return 0;

			ActionLock lock{ *this, now };
			const auto it = FindListener(_actionOwners, owner);
			if (it == _actionOwners.end() || !it->callback || _actionsBlocked.load(std::memory_order_relaxed)) return 0;
			if (_action.handle) {
				if (_action.owner == owner || request->priority <= _action.priority) return 0;
				InterruptLocked(lock, kOSFActionInterrupt_Preempted, request->priority);
			} else if ((_cachedLeaseMask & kConflictingLeases) || !_moveDrives.empty()) {
				// A legacy client has no interruption contract. Never steal its controls.
				return 0;
			}
			_action.handle = NextHandleLocked();
			_action.owner = owner;
			_action.priority = request->priority;
			_action.leaseFlags = kOSFLease_YieldFullBodyPose | request->leaseFlags;
			_action.exitBlendSec = request->exitBlendSec;
			_pendingExitVelHas = false;
			_hasPendingExitVel.store(false, std::memory_order_release);
			SetBlendLocked(request->entryBlendSec, -1.0f, request->ttlMs, now);
			RefreshActionLocked(request->ttlMs, drive, now);
			RecomputeMaskLocked();
			return _action.handle;
		}

		bool UpdateAction(OSFActionHandle action, std::uint32_t ttlMs, const OSFMovementDriveV1* drive,
			std::uint64_t now) noexcept
		{
			if (!action || !ValidActionUpdate(ttlMs, drive)) return false;
			ActionLock lock{ *this, now };
			if (_action.handle != action) return false;
			RefreshActionLocked(ttlMs, drive, now);
			return true;
		}

		bool ReleaseAction(OSFActionHandle action, bool completed, std::uint64_t now) noexcept
		{
			if (!action) return false;
			ActionLock lock{ *this, now };
			if (_action.handle != action) return false;
			const float exitBlend = _action.exitBlendSec;
			if (completed) QueueExitVelocityLocked(_action.drive, now);
			ClearActionLocked();
			if (completed) SetBlendLocked(-1.0f, exitBlend, 150u, now);
			return true;
		}

		[[nodiscard]] std::uint32_t GetActionPriority(OSFActionHandle action, std::uint64_t now) noexcept
		{
			if (!_hasLeases.load(std::memory_order_acquire)) return 0;
			ActionLock lock{ *this, now };
			return !action || action == _action.handle ? _action.priority : 0u;
		}

		// Blocking scenes and world changes outrank every external action.
		void SetActionsBlocked(bool blocked) noexcept
		{
			if (_actionsBlocked.load(std::memory_order_acquire) == blocked) return;
			ActionLock lock{ *this };
			_actionsBlocked.store(blocked, std::memory_order_release);
			if (blocked) InterruptLocked(lock, kOSFActionInterrupt_Scene);
		}

		// --- 8. Lifecycle & Reset -------------------------------------------
		// Clears transient (non-persistent) leases, active movement drives, teleport carry,
		// pending exit velocity, pose handoff hints, and stale blackboard on SaveLoad / LoadGame
		// while preserving persistent leases, pose layers, and graph event listeners.
		void OnWorldReset() noexcept
		{
			ActionLock lock{ *this };
			_actionsBlocked.store(true, std::memory_order_release);
			InterruptLocked(lock, kOSFActionInterrupt_WorldReset);
			_leases.erase(
				std::remove_if(_leases.begin(), _leases.end(),
					[](const LeaseEntry& e) {
						return (e.options & kOSFLeaseOpt_PersistAcrossLoads) == 0u;
					}),
				_leases.end());
			RecomputeMaskLocked();
			_moveDrives.clear();
			_hasMovementDrives.store(false, std::memory_order_release);
			_surfaceModifiers = {};
			_hasSurfaceModifiers.store(false, std::memory_order_release);
			_lookTargets = {};
			_hasLookTargets.store(false, std::memory_order_release);
			_pendingExitVelHas = false;
			_pendingExitVelX = 0.0f;
			_pendingExitVelY = 0.0f;
			_hasPendingExitVel.store(false, std::memory_order_release);
			_handoffExpiresAtNs = 0ull;
			_hasEntryBlendHint = false;
			_hasExitBlendHint = false;
			_hasHandoffHint.store(false, std::memory_order_release);
			_teleportCarryUntilNs = 0ull;
			_teleportCarryHasVel = false;
			_teleportCarryVelX = 0.0f;
			_teleportCarryVelY = 0.0f;
			_teleportCarryVelConsumed = true;
			_hasTeleportCarry.store(false, std::memory_order_release);
			_lastStartNs = 0;
			_hasStartedStamp = false;
			_hasBlackboard = false;
			_hasPublishedFrameStamp = false;
			_lastPublishedFrameStamp = 0u;
			std::memset(&_blackboard, 0, sizeof(_blackboard));
		}

		// Keep v1.3's uniform drag limits and defaults. Read only the 24-byte
		// legacy prefix. Retired metadata cannot select a named pack.
		static OSFSurfaceModifierV2 UniformSurface(const OSFSurfaceModifierV1* old) noexcept
		{
			OSFSurfaceModifierV2 mod{};
			if (!old || (old->structSize && old->structSize < sizeof(*old)) || (old->flags & ~1u)) return mod;
			const auto scale = [](float v) {
				return std::isfinite(v) && v > 0 ? std::clamp(v, 0.35f, 1.0f) : 1.0f;
			};
			mod.structSize = sizeof(mod);
			mod.ttlMs = old->ttlMs;
			mod.speedMultiplier = scale(old->speedMultiplier);
			mod.accelMultiplier = scale(old->accelMultiplier);
			return mod;
		}

		// Surface heartbeats may arrive from a renderer. Expire only surfaces
		// here so a render lock can never surround a foreign action callback.
		OSFSurfaceHandle SubmitSurfaceModifier(const OSFSurfaceModifierV2* mod,
			std::uint64_t now) noexcept
		{
			SurfaceModifierEntry next{};
			if (!DecodeSurface(mod, now, next)) return OSF_LOCOMOTION_INVALID_HANDLE;
			std::scoped_lock lock{ _mutex };
			for (auto& slot : _surfaceModifiers) {
				if (slot.handle && now < slot.expiresAtNs) continue;
				next.handle = NextHandleLocked();
				slot = next;
				_hasSurfaceModifiers.store(true, std::memory_order_release);
				return next.handle;
			}
			return OSF_LOCOMOTION_INVALID_HANDLE;
		}

		bool UpdateSurfaceModifier(OSFSurfaceHandle handle, const OSFSurfaceModifierV2* mod,
			std::uint64_t now) noexcept
		{
			SurfaceModifierEntry next{};
			if (!handle || !DecodeSurface(mod, now, next)) return false;
			std::scoped_lock lock{ _mutex };
			for (auto& slot : _surfaceModifiers) {
				if (slot.handle != handle || now >= slot.expiresAtNs) continue;
				next.handle = handle;
				slot = next;
				return true;
			}
			return false;
		}

		bool ReleaseSurfaceModifier(OSFSurfaceHandle handle) noexcept
		{
			if (!handle) return false;
			std::scoped_lock lock{ _mutex };
			for (auto& slot : _surfaceModifiers) {
				if (slot.handle != handle) continue;
				slot = {};
				return true;
			}
			return false;
		}

		[[nodiscard]] SurfaceModifierSnapshot QuerySurfaceModifier(std::uint64_t now) noexcept
		{
			if (!_hasSurfaceModifiers.load(std::memory_order_acquire)) return {};
			std::scoped_lock lock{ _mutex };
			SurfaceModifierSnapshot out{};
			const SurfaceModifierEntry* winner = nullptr;
			for (auto& slot : _surfaceModifiers) {
				if (!slot.handle) continue;
				if (now >= slot.expiresAtNs) {
					slot = {};
					continue;
				}
				out.active = true;
				out.motion.Merge(slot.motion);
				if (!slot.context.View().empty() && (!winner || slot.priority > winner->priority ||
					(slot.priority == winner->priority && slot.handle < winner->handle))) winner = &slot;
			}
			if (winner) out.context = winner->context;
			if (!out.active) _hasSurfaceModifiers.store(false, std::memory_order_release);
			return out;
		}

		// --- 9. Cooperative Look Targets (v1.5) -----------------------------
		OSFLookTargetHandle SubmitLookTarget(const OSFLookTargetV1* a_target, std::uint64_t a_nowNs) noexcept
		{
			LookTargetEntry next{};
			if (!DecodeLookTarget(a_target, a_nowNs, next)) return OSF_LOCOMOTION_INVALID_HANDLE;
			std::scoped_lock lock{ _mutex };
			for (auto& slot : _lookTargets) {
				if (slot.handle && a_nowNs < slot.expiresAtNs) continue;
				next.handle = NextHandleLocked();
				slot = next;
				_hasLookTargets.store(true, std::memory_order_release);
				return next.handle;
			}
			return OSF_LOCOMOTION_INVALID_HANDLE;
		}

		bool UpdateLookTarget(OSFLookTargetHandle a_handle, const OSFLookTargetV1* a_target,
			std::uint64_t a_nowNs) noexcept
		{
			LookTargetEntry next{};
			if (!a_handle || !DecodeLookTarget(a_target, a_nowNs, next)) return false;
			std::scoped_lock lock{ _mutex };
			for (auto& slot : _lookTargets) {
				if (slot.handle != a_handle || a_nowNs >= slot.expiresAtNs) continue;
				next.handle = a_handle;
				slot = next;
				_hasLookTargets.store(true, std::memory_order_release);
				return true;
			}
			return false;
		}

		bool ReleaseLookTarget(OSFLookTargetHandle a_handle) noexcept
		{
			if (!a_handle) return false;
			std::scoped_lock lock{ _mutex };
			for (auto& slot : _lookTargets) {
				if (slot.handle != a_handle) continue;
				slot = {};
				return true;
			}
			return false;
		}

		[[nodiscard]] LookTargetSnapshot QueryLookTarget(std::uint64_t a_nowNs) noexcept
		{
			if (!_hasLookTargets.load(std::memory_order_acquire)) return {};
			std::scoped_lock lock{ _mutex };
			bool anyLive = false;
			const LookTargetEntry* winner = nullptr;
			for (auto& slot : _lookTargets) {
				if (!slot.handle) continue;
				if (a_nowNs >= slot.expiresAtNs) {
					slot = {};
					continue;
				}
				anyLive = true;
				if (slot.weight <= 0.0f) continue;
				if (!winner || slot.priority > winner->priority ||
				    (slot.priority == winner->priority && slot.handle < winner->handle)) {
					winner = &slot;
				}
			}
			if (!anyLive) _hasLookTargets.store(false, std::memory_order_release);
			if (!winner) return {};
			LookTargetSnapshot out{};
			out.active = true;
			out.mode = winner->mode;
			out.priority = winner->priority;
			out.weight = winner->weight;
			out.yawRad = winner->yawRad;
			out.pitchRad = winner->pitchRad;
			out.targetWorld[0] = winner->targetWorld[0];
			out.targetWorld[1] = winner->targetWorld[1];
			out.targetWorld[2] = winner->targetWorld[2];
			return out;
		}

	private:
		// A callback can retire itself or another listener, including during nested
		// dispatch. Never wait from a callback, since two workers could wait on
		// each other. An outside unregister also drains a previously retired handle.
		inline static thread_local unsigned _callbackDepth = 0;
		std::condition_variable _drained;

		template <class Entry>
		static typename std::vector<Entry>::iterator FindListener(std::vector<Entry>& entries, std::uint64_t handle)
		{
			return std::find_if(entries.begin(), entries.end(),
				[handle](const Entry& entry) { return entry.handle == handle; });
		}

		template <class Entry>
		bool Retire(std::vector<Entry>& entries, std::uint64_t handle,
			void (CharacterBusCore::*refreshMask)() noexcept) noexcept
		{
			std::unique_lock lock{ _mutex };
			const auto it = FindListener(entries, handle);
			if (it == entries.end()) return false;
			const bool wasActive = it->callback != nullptr;
			it->callback = nullptr;
			it->userData = nullptr;
			(this->*refreshMask)();
			if (it->inFlight == 0) {
				entries.erase(it);
			} else if (_callbackDepth == 0) {
				_drained.wait(lock, [&] { return FindListener(entries, handle) == entries.end(); });
			}
			return wasActive;
		}

		template <class Entry>
		struct Delivery
		{
			CharacterBusCore& bus;
			std::vector<Entry>& entries;
			std::uint64_t handle;

			~Delivery()
			{
				--_callbackDepth;
				// Re-find by handle. A reentrant registration may have moved the vector.
				std::scoped_lock lock{ bus._mutex };
				const auto it = FindListener(entries, handle);
				if (--it->inFlight == 0 && !it->callback) {
					entries.erase(it);
					bus._drained.notify_all();
				}
			}
		};

		template <class Entry, class Context>
		bool Deliver(std::vector<Entry>& entries, std::uint64_t handle, const Context* context)
		{
			std::unique_lock lock{ _mutex };
			const auto it = FindListener(entries, handle);
			if (it == entries.end() || !it->callback) return false;
			const auto callback = it->callback;
			void* data = it->userData;
			++it->inFlight;
			++_callbackDepth;
			Delivery<Entry> delivery{ *this, entries, handle };
			lock.unlock();
			callback(context, data);
			return true;
		}

		struct LeaseEntry
		{
			OSFLocomotionLeaseHandle handle = OSF_LOCOMOTION_INVALID_HANDLE;
			std::uint32_t            flags = 0u;
			std::uint32_t            options = 0u;
			std::uint64_t            expiresAtNs = 0ull;  // 0 = never expires
			std::string              ownerTag;
		};

		struct SurfaceModifierEntry
		{
			OSFSurfaceHandle handle{};
			std::uint64_t expiresAtNs{};
			std::int32_t priority{};
			SurfaceMotion motion;
			SurfaceKey context;
		};

		struct LookTargetEntry
		{
			OSFLookTargetHandle handle{};
			std::uint64_t       expiresAtNs{};
			std::uint32_t       mode = kOSFLookTarget_None;
			std::int32_t        priority = 0;
			float               weight = 0.0f;
			float               yawRad = 0.0f;
			float               pitchRad = 0.0f;
			float               targetWorld[3]{ 0.0f, 0.0f, 0.0f };
		};

		struct MovementDriveEntry
		{
			OSFMovementDriveHandle handle = OSF_LOCOMOTION_INVALID_HANDLE;
			std::uint32_t          flags = 0u;
			std::int32_t           priority = 0;
			std::uint64_t          expiresAtNs = 0ull;
			std::uint64_t          updateSeq = 0ull;
			float                  velWorld[3]{ 0.0f, 0.0f, 0.0f };
			float                  targetHeadingRad = 0.0f;
			float                  maxYawRateRadS = kDefaultMaxYawRateRadS;
			float                  yawRateRadS = 0.0f;
			bool                   superseded = false;
			std::string            ownerTag;
		};

		static constexpr std::uint32_t kConflictingLeases = OSF_ACTION_CONFLICTING_LEASES;

		struct ActionOwner
		{
			OSFActionOwnerHandle handle;
			OSFActionInterruptedCallbackV1 callback;
			void* userData;
			std::string ownerTag;
			std::size_t inFlight = 0;
		};

		struct Action
		{
			OSFActionHandle handle = 0;
			OSFActionOwnerHandle owner = 0;
			std::uint32_t priority = 0;
			std::uint32_t leaseFlags = 0;
			std::uint64_t expiresAtNs = 0;
			float exitBlendSec = -1.0f;
			MovementDriveEntry drive;
		};

		// Each transaction can retire at most one incumbent. Publish its replacement
		// first, then recheck registration and deliver outside the lock, even when
		// expiry was discovered on a legacy query or an early return.
		struct ActionLock
		{
			CharacterBusCore& bus;
			std::unique_lock<std::mutex> lock;
			OSFActionOwnerHandle owner = 0;
			OSFActionInterruptedV1 event{};

			explicit ActionLock(CharacterBusCore& core) : bus(core), lock(core._mutex) {}
			ActionLock(CharacterBusCore& core, std::uint64_t now) : ActionLock(core)
			{
				bus.PurgeExpiredLocked(now, *this);
			}
			~ActionLock()
			{
				if (!owner) return;
				lock.unlock();
				try {
					bus.Deliver(bus._actionOwners, owner, &event);
				} catch (...) {
					// A foreign callback cannot unwind through the bus or undo retirement.
				}
			}
		};

		static bool ValidActionPriority(std::uint32_t priority) noexcept
		{
			switch (priority) {
			case kOSFActionPriority_Ambient:
			case kOSFActionPriority_Traversal:
			case kOSFActionPriority_Evasion:
			case kOSFActionPriority_Reaction:
			case kOSFActionPriority_Scripted:
				return true;
			default:
				return false;
			}
		}

		static bool ValidActionUpdate(std::uint32_t ttlMs, const OSFMovementDriveV1* drive) noexcept
		{
			if (ttlMs < kMinMoveDriveTtlMs || ttlMs > kMaxMoveDriveTtlMs) return false;
			if (!drive) return true;
			constexpr auto known = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ |
				kOSFMoveDrive_TargetHeading | kOSFMoveDrive_YawRate | kOSFMoveDrive_SeedExitVelocity;
			return drive->structSize >= sizeof(*drive) && !(drive->flags & ~known) && ValidateMovementDriveInput(drive);
		}

		void RefreshActionLocked(std::uint32_t ttlMs, const OSFMovementDriveV1* drive, std::uint64_t now) noexcept
		{
			_action.expiresAtNs = ComputeExpiryNs(now, ttlMs);
			if (drive) {
				ApplyDriveFields(_action.drive, *drive, now, 0);
				_action.drive.priority = static_cast<std::int32_t>(_action.priority);
				_action.drive.expiresAtNs = _action.expiresAtNs;
			} else {
				_action.drive = {};
			}
			_hasMovementDrives.store(drive != nullptr, std::memory_order_release);
		}

		void ClearActionLocked() noexcept
		{
			_action = {};
			_hasMovementDrives.store(false, std::memory_order_release);
			_hasEntryBlendHint = _hasExitBlendHint = false;
			_handoffExpiresAtNs = 0;
			_hasHandoffHint.store(false, std::memory_order_release);
			RecomputeMaskLocked();
		}

		void InterruptLocked(ActionLock& pending, std::uint32_t reason, std::uint32_t replacement = 0) noexcept
		{
			if (!_action.handle) return;
			pending.owner = _action.owner;
			pending.event = { sizeof(pending.event), reason, _action.handle, _action.priority, replacement };
			// During replacement keep fast-path readers behind the mutex until
			// the new combined mask and drive have both been published.
			if (!replacement) ClearActionLocked();
		}

		void CheckOwnerLocked() noexcept
		{
			if (!_action.handle) return;
			const auto it = FindListener(_actionOwners, _action.owner);
			if (it == _actionOwners.end() || !it->callback) ClearActionLocked();
		}

		void SetBlendLocked(float a_entryBlendSec, float a_exitBlendSec, std::uint32_t a_ttlMs, std::uint64_t a_nowNs) noexcept
		{
			const std::uint32_t clampedMs = std::clamp(a_ttlMs, kMinHandoffBlendTtlMs, kMaxHandoffBlendTtlMs);
			// Each request replaces both sides. A default must never renew an old hint.
			_hasEntryBlendHint = false;
			_hasExitBlendHint = false;
			_handoffExpiresAtNs = a_nowNs + static_cast<std::uint64_t>(clampedMs) * 1'000'000ull;
			if (std::isfinite(a_entryBlendSec) && a_entryBlendSec >= 0.0f) {
				_hasEntryBlendHint = true;
				_entryBlendHintSec = std::clamp(a_entryBlendSec, 0.0f, 0.50f);
			}
			if (std::isfinite(a_exitBlendSec) && a_exitBlendSec >= 0.0f) {
				_hasExitBlendHint = true;
				_exitBlendHintSec = std::clamp(a_exitBlendSec, 0.0f, 0.60f);
			}
			_hasHandoffHint.store(_hasEntryBlendHint || _hasExitBlendHint, std::memory_order_release);
		}

		void QueueExitVelocityLocked(const MovementDriveEntry& a_drive, std::uint64_t a_endNs) noexcept
		{
			constexpr auto required = kOSFMoveDrive_SeedExitVelocity | kOSFMoveDrive_OverrideXY;
			if (a_drive.superseded || (a_drive.flags & required) != required) {
				return;
			}
			// Match the pose handback window. Late TTL cleanup must not renew momentum.
			_pendingExitUntilNs = a_endNs + 150'000'000ull;
			_pendingExitVelHas = true;
			_pendingExitVelX = a_drive.velWorld[0];
			_pendingExitVelY = a_drive.velWorld[1];
			_hasPendingExitVel.store(true, std::memory_order_release);
		}

		[[nodiscard]] static bool DriveOutranks(
			const MovementDriveEntry& a_lhs,
			const MovementDriveEntry& a_rhs) noexcept
		{
			return a_lhs.priority > a_rhs.priority ||
			       (a_lhs.priority == a_rhs.priority && a_lhs.updateSeq > a_rhs.updateSeq);
		}

		static constexpr std::uint32_t StageBitFor(std::uint32_t a_stage) noexcept
		{
			switch (a_stage) {
			case kOSFPoseStage_ActionOverride:  return 1u << 0;
			case kOSFPoseStage_PostLocomotion:  return 1u << 1;
			case kOSFPoseStage_PreComposeFinal: return 1u << 2;
			default:                            return 0u;
			}
		}

		static bool DecodeSurface(const OSFSurfaceModifierV2* mod, std::uint64_t now,
			SurfaceModifierEntry& out) noexcept
		{
			if (!mod || mod->structSize < sizeof(*mod) || !std::memchr(mod->context, 0, sizeof(mod->context))) return false;
			if (mod->context[0] && !out.context.Assign(mod->context)) return false;
			for (float value : { mod->speedMultiplier, mod->walkMultiplier, mod->jogMultiplier,
				mod->sprintMultiplier, mod->accelMultiplier, mod->turnMultiplier, mod->brakeMultiplier }) {
				if (!std::isfinite(value) || value < 0) return false;
			}
			auto scale = [](float value, float fallback = 1.0f) {
				return value == 0 ? fallback : std::clamp(value, kMinSurfaceMultiplier, 1.0f);
			};
			const float speed = scale(mod->speedMultiplier);
			out.motion = { scale(mod->walkMultiplier, speed), scale(mod->jogMultiplier, speed),
				scale(mod->sprintMultiplier, speed), scale(mod->accelMultiplier), scale(mod->turnMultiplier),
				std::clamp(mod->brakeMultiplier, 1.0f, 3.0f) };
			out.priority = mod->priority;
			const auto ttl = std::clamp(mod->ttlMs ? mod->ttlMs : 300u, kMinSurfaceTtlMs, kMaxSurfaceTtlMs);
			out.expiresAtNs = ComputeExpiryNs(now, ttl);
			return true;
		}

		static bool DecodeLookTarget(const OSFLookTargetV1* a_target, std::uint64_t a_nowNs,
			LookTargetEntry& a_out) noexcept
		{
			if (!a_target || a_target->structSize < sizeof(*a_target)) return false;
			if (!std::isfinite(a_target->weight) || a_target->weight < 0.0f) return false;
			a_out = {};
			a_out.mode = a_target->mode;
			a_out.priority = a_target->priority;
			a_out.weight = std::min(a_target->weight, 1.0f);
			switch (a_target->mode) {
			case kOSFLookTarget_WorldPosition:
				if (!std::isfinite(a_target->targetWorld[0]) ||
				    !std::isfinite(a_target->targetWorld[1]) ||
				    !std::isfinite(a_target->targetWorld[2])) {
					return false;
				}
				a_out.targetWorld[0] = a_target->targetWorld[0];
				a_out.targetWorld[1] = a_target->targetWorld[1];
				a_out.targetWorld[2] = a_target->targetWorld[2];
				break;
			case kOSFLookTarget_RelativeAngles:
			case kOSFLookTarget_WorldAngles:
				if (!std::isfinite(a_target->yawRad) || !std::isfinite(a_target->pitchRad)) {
					return false;
				}
				a_out.yawRad = a_target->yawRad;
				a_out.pitchRad = a_target->pitchRad;
				break;
			default:
				return false;
			}
			const auto ttl = std::clamp(a_target->ttlMs ? a_target->ttlMs : 300u, kMinLookTargetTtlMs, kMaxLookTargetTtlMs);
			a_out.expiresAtNs = ComputeExpiryNs(a_nowNs, ttl);
			return true;
		}

		static bool ValidateMovementDriveInput(const OSFMovementDriveV1* a_drive) noexcept
		{
			if (!a_drive) {
				return false;
			}
			if (a_drive->structSize != 0u && a_drive->structSize < sizeof(OSFMovementDriveV1)) {
				return false;
			}
			if ((a_drive->flags & (kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ |
			                       kOSFMoveDrive_AdditiveZ | kOSFMoveDrive_TargetHeading |
			                       kOSFMoveDrive_YawRate)) == 0u) {
				return false;
			}
			return true;
		}

		static void ApplyDriveFields(
			MovementDriveEntry&       a_dst,
			const OSFMovementDriveV1& a_src,
			std::uint64_t             a_nowNs,
			std::uint64_t             a_seq) noexcept
		{
			const std::uint32_t ttlMs = std::clamp(
				(a_src.ttlMs == 0u) ? 100u : a_src.ttlMs,
				kMinMoveDriveTtlMs,
				kMaxMoveDriveTtlMs);
			a_dst.flags = a_src.flags;
			a_dst.priority = a_src.priority;
			a_dst.expiresAtNs = a_nowNs + static_cast<std::uint64_t>(ttlMs) * 1'000'000ull;
			a_dst.updateSeq = a_seq;
			a_dst.velWorld[0] = std::isfinite(a_src.velWorld[0])
				? std::clamp(a_src.velWorld[0], -kMaxMoveDriveVelXY, kMaxMoveDriveVelXY) : 0.0f;
			a_dst.velWorld[1] = std::isfinite(a_src.velWorld[1])
				? std::clamp(a_src.velWorld[1], -kMaxMoveDriveVelXY, kMaxMoveDriveVelXY) : 0.0f;
			a_dst.velWorld[2] = std::isfinite(a_src.velWorld[2])
				? std::clamp(a_src.velWorld[2], -kMaxMoveDriveVelZ, kMaxMoveDriveVelZ) : 0.0f;
			a_dst.targetHeadingRad = std::isfinite(a_src.targetHeadingRad) ? a_src.targetHeadingRad : 0.0f;
			a_dst.maxYawRateRadS = (std::isfinite(a_src.maxYawRateRadS) && a_src.maxYawRateRadS > 0.0f)
				? std::clamp(a_src.maxYawRateRadS, 0.1f, kMaxYawRateRadS)
				: kDefaultMaxYawRateRadS;
			a_dst.yawRateRadS = std::isfinite(a_src.yawRateRadS)
				? std::clamp(a_src.yawRateRadS, -kMaxYawRateRadS, kMaxYawRateRadS) : 0.0f;
		}

		static std::uint64_t ComputeExpiryNs(std::uint64_t a_nowNs, std::uint32_t a_ttlMs) noexcept
		{
			if (a_ttlMs == 0u) {
				return 0ull;
			}
			return a_nowNs + static_cast<std::uint64_t>(a_ttlMs) * 1'000'000ull;
		}

		static std::string SanitizeTag(const char* a_tag)
		{
			if (!a_tag || a_tag[0] == '\0') {
				return "anonymous";
			}
			return std::string(a_tag, strnlen(a_tag, 63u));
		}

		std::uint64_t NextHandleLocked() noexcept
		{
			if (_nextHandle == 0ull) {
				_nextHandle = 1ull;
			}
			return _nextHandle++;
		}

		void PurgeExpiredLocked(std::uint64_t a_nowNs, ActionLock& a_lock) noexcept
		{
			if (_action.handle && a_nowNs >= _action.expiresAtNs) {
				InterruptLocked(a_lock, kOSFActionInterrupt_Expired);
			}
			if (!_leases.empty()) {
				const std::size_t before = _leases.size();
				_leases.erase(
					std::remove_if(_leases.begin(), _leases.end(),
						[a_nowNs](const LeaseEntry& e) {
							return e.expiresAtNs != 0ull && a_nowNs >= e.expiresAtNs;
						}),
					_leases.end());
				if (_leases.size() != before) {
					RecomputeMaskLocked();
				}
			}
			if (!_moveDrives.empty()) {
				bool hadExpired = false;
				MovementDriveEntry winningExpired{};
				const std::size_t before = _moveDrives.size();
				_moveDrives.erase(
					std::remove_if(_moveDrives.begin(), _moveDrives.end(),
						[&](const MovementDriveEntry& d) {
							if (d.expiresAtNs != 0ull && a_nowNs >= d.expiresAtNs) {
								// Always select the highest-priority expired drive overall (ignoring
								// SeedExitVelocity) so a losing request can never inherit exit momentum
								// when a higher-priority non-seeding drive expires alongside it.
								if (!hadExpired || DriveOutranks(d, winningExpired)) {
									hadExpired = true;
									winningExpired = d;
								}
								return true;
							}
							return false;
						}),
					_moveDrives.end());
				if (_moveDrives.size() != before) {
					_hasMovementDrives.store(!_moveDrives.empty(), std::memory_order_release);
					if (_moveDrives.empty() && hadExpired) {
						QueueExitVelocityLocked(winningExpired, winningExpired.expiresAtNs);
					}
				}
			}
			if (_handoffExpiresAtNs != 0ull && a_nowNs >= _handoffExpiresAtNs) {
				_handoffExpiresAtNs = 0ull;
				_hasEntryBlendHint = false;
				_hasExitBlendHint = false;
				_hasHandoffHint.store(false, std::memory_order_release);
			}
			if (_teleportCarryUntilNs != 0ull && a_nowNs >= _teleportCarryUntilNs) {
				_teleportCarryUntilNs = 0ull;
				_teleportCarryHasVel = false;
				_teleportCarryVelConsumed = true;
				_hasTeleportCarry.store(false, std::memory_order_release);
			}
		}

		void RecomputeMaskLocked() noexcept
		{
			std::uint32_t mask = _action.leaseFlags;
			for (const auto& lease : _leases) {
				mask |= lease.flags;
			}
			_cachedLeaseMask = mask;
			_hasLeases.store(_action.handle || !_leases.empty(), std::memory_order_release);
		}

		void RecomputePoseStageMaskLocked() noexcept
		{
			std::uint32_t mask = 0u;
			for (const auto& layer : _poseLayers) {
				if (layer.callback) mask |= StageBitFor(layer.stage);
			}
			_poseStageMask.store(mask, std::memory_order_release);
		}

		void RecomputeGraphListenerMaskLocked() noexcept
		{
			std::uint32_t mask = 0u;
			for (const auto& listener : _graphListeners) {
				if (listener.callback) mask |= listener.sourceMask;
			}
			_graphListenerMask.store(mask, std::memory_order_release);
		}

		mutable std::mutex                        _mutex;
		std::vector<ActionOwner>                  _actionOwners;
		Action                                    _action;
		std::atomic_bool                          _actionsBlocked{ false };
		std::vector<LeaseEntry>                   _leases;
		std::vector<RegisteredPoseLayer>          _poseLayers;
		std::vector<MovementDriveEntry>           _moveDrives;
		std::vector<RegisteredGraphEventListener> _graphListeners;
		std::array<SurfaceModifierEntry, kMaxSurfaceModifiers> _surfaceModifiers{};
		std::array<LookTargetEntry, kMaxLookTargets>           _lookTargets{};

		std::atomic_bool                          _hasLeases{ false };
		std::atomic<std::uint32_t>                _poseStageMask{ 0u };
		std::atomic_bool                          _hasMovementDrives{ false };
		std::atomic_bool                          _hasPendingExitVel{ false };
		std::atomic_bool                          _hasHandoffHint{ false };
		std::atomic<std::uint32_t>                _graphListenerMask{ 0u };
		std::atomic_bool                          _hasTeleportCarry{ false };
		std::atomic_bool                          _hasSurfaceModifiers{ false };
		std::atomic_bool                          _hasLookTargets{ false };

		std::uint32_t                             _cachedLeaseMask = 0u;
		std::uint64_t                             _nextHandle = 1ull;
		std::uint64_t                             _driveUpdateSeq = 0ull;

		std::uint64_t                             _pendingExitUntilNs = 0;
		bool                                      _pendingExitVelHas = false;
		float                                     _pendingExitVelX = 0.0f;
		float                                     _pendingExitVelY = 0.0f;

		std::uint64_t                             _handoffExpiresAtNs = 0ull;
		bool                                      _hasEntryBlendHint = false;
		bool                                      _hasExitBlendHint = false;
		float                                     _entryBlendHintSec = 0.0f;
		float                                     _exitBlendHintSec = 0.0f;

		std::uint64_t                             _teleportCarryUntilNs = 0ull;
		bool                                      _teleportCarryHasVel = false;
		bool                                      _teleportCarryVelConsumed = true;
		float                                     _teleportCarryVelX = 0.0f;
		float                                     _teleportCarryVelY = 0.0f;

		std::uint64_t                             _lastStartNs = 0;
		bool                                      _hasStartedStamp = false;
		std::uint32_t                             _startedStamp = 0;
		OSFLocomotionBlackboardV1                 _blackboard{};
		bool                                      _hasBlackboard = false;
		bool                                      _hasPublishedFrameStamp = false;
		std::uint32_t                             _lastPublishedFrameStamp = 0u;
	};
}
