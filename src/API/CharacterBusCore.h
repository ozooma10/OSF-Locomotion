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
		const LookTargetSnapshot& target,
		const float               capsuleWorld[3],
		bool                      isCrouching,
		float                     visualWorldHeadingRad) noexcept
	{
		if (!target.active || !std::isfinite(target.weight) || target.weight <= 1e-4f ||
		    !std::isfinite(visualWorldHeadingRad)) {
			return {};
		}

		const float baseWeight = std::clamp(target.weight, 0.0f, 1.0f);
		auto rearFade = [](float absYawDeg) noexcept {
			return 1.0f - Math::Smoothstep(95.0f, 130.0f, absYawDeg);
		};

		float rawYawDeg = 0.0f;
		float rawPitchDeg = 0.0f;
		float effWeight = baseWeight;

		switch (target.mode) {
		case kOSFLookTarget_WorldPosition: {
			if (!capsuleWorld ||
			    !std::isfinite(capsuleWorld[0]) || !std::isfinite(capsuleWorld[1]) || !std::isfinite(capsuleWorld[2]) ||
			    !std::isfinite(target.targetWorld[0]) || !std::isfinite(target.targetWorld[1]) || !std::isfinite(target.targetWorld[2])) {
				return {};
			}
			const float eyeX = capsuleWorld[0];
			const float eyeY = capsuleWorld[1];
			const float eyeZ = capsuleWorld[2] + (isCrouching ? 1.05f : 1.56f);
			const float dx = target.targetWorld[0] - eyeX;
			const float dy = target.targetWorld[1] - eyeY;
			const float dz = target.targetWorld[2] - eyeZ;
			const float distXY = Math::FastHypot(dx, dy);
			const float dist3D = std::sqrt(dx * dx + dy * dy + dz * dz);
			const float distFade = Math::Smoothstep(0.25f, 0.45f, dist3D);
			if (distFade <= 1e-4f) {
				return {};
			}
			rawYawDeg = Math::WrapPi(std::atan2(dx, dy) - visualWorldHeadingRad) * Math::kRadToDeg;
			rawYawDeg *= Math::Smoothstep(0.10f, 0.35f, distXY);
			rawPitchDeg = std::atan2(dz, std::max(distXY, 0.35f)) * Math::kRadToDeg;
			effWeight = baseWeight * distFade * rearFade(std::abs(rawYawDeg));
			break;
		}
		case kOSFLookTarget_WorldAngles: {
			if (!std::isfinite(target.yawRad) || !std::isfinite(target.pitchRad)) {
				return {};
			}
			rawYawDeg = Math::WrapPi(target.yawRad - visualWorldHeadingRad) * Math::kRadToDeg;
			rawPitchDeg = target.pitchRad * Math::kRadToDeg;
			effWeight = baseWeight * rearFade(std::abs(rawYawDeg));
			break;
		}
		case kOSFLookTarget_RelativeAngles: {
			if (!std::isfinite(target.yawRad) || !std::isfinite(target.pitchRad)) {
				return {};
			}
			rawYawDeg = Math::WrapPi(target.yawRad) * Math::kRadToDeg;
			rawPitchDeg = target.pitchRad * Math::kRadToDeg;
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
			const char*   ownerTag,
			std::uint32_t flags,
			std::uint32_t ttlMs,
			std::uint32_t options,
			std::uint64_t nowNs) noexcept
		{
			ActionLock lock{ *this, nowNs };
			if ((m_action.handle && (flags & kConflictingLeases)) || m_leases.size() >= kMaxLeases) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			const OSFLocomotionLeaseHandle handle = NextHandleLocked();
			LeaseEntry entry{};
			entry.handle = handle;
			entry.flags = flags;
			entry.options = options;
			entry.expiresAtNs = ComputeExpiryNs(nowNs, ttlMs);
			entry.ownerTag = SanitizeTag(ownerTag);
			m_leases.push_back(std::move(entry));
			RecomputeMaskLocked();
			return handle;
		}

		bool RefreshLease(
			OSFLocomotionLeaseHandle handle,
			std::uint32_t            flags,
			std::uint32_t            ttlMs,
			std::uint64_t            nowNs) noexcept
		{
			if (handle == OSF_LOCOMOTION_INVALID_HANDLE) {
				return false;
			}
			ActionLock lock{ *this, nowNs };
			if (m_action.handle && (flags & kConflictingLeases)) return false;
			for (auto& lease : m_leases) {
				if (lease.handle == handle) {
					lease.flags = flags;
					lease.expiresAtNs = ComputeExpiryNs(nowNs, ttlMs);
					RecomputeMaskLocked();
					return true;
				}
			}
			return false;
		}

		bool ReleaseLease(OSFLocomotionLeaseHandle handle) noexcept
		{
			if (handle == OSF_LOCOMOTION_INVALID_HANDLE) {
				return false;
			}
			std::scoped_lock lock{ m_mutex };
			const auto it = std::find_if(m_leases.begin(), m_leases.end(),
				[handle](const LeaseEntry& e) { return e.handle == handle; });
			if (it == m_leases.end()) {
				return false;
			}
			m_leases.erase(it);
			RecomputeMaskLocked();
			return true;
		}

		[[nodiscard]] std::uint32_t ActiveLeaseMask(std::uint64_t nowNs) noexcept
		{
			if (!m_hasLeases.load(std::memory_order_acquire)) {
				return 0u;
			}
			ActionLock lock{ *this, nowNs };
			return m_cachedLeaseMask;
		}

		[[nodiscard]] std::size_t ActiveLeaseCount(std::uint64_t nowNs) noexcept
		{
			ActionLock lock{ *this, nowNs };
			return m_leases.size();
		}

		// --- 2. Teleport Carry (Blink) --------------------------------------
		void NotifyTeleportCarry(
			float         velX,
			float         velY,
			bool          hasVelocity,
			std::uint32_t durationMs,
			std::uint64_t nowNs) noexcept
		{
			const std::uint32_t clampedMs = std::clamp(durationMs, kMinTeleportCarryMs, kMaxTeleportCarryMs);
			std::scoped_lock lock{ m_mutex };
			m_teleportCarryUntilNs = nowNs + static_cast<std::uint64_t>(clampedMs) * 1'000'000ull;
			m_hasTeleportCarry.store(true, std::memory_order_release);
			if (hasVelocity && std::isfinite(velX) && std::isfinite(velY)) {
				m_teleportCarryHasVel = true;
				m_teleportCarryVelX = std::clamp(velX, -40.0f, 40.0f);
				m_teleportCarryVelY = std::clamp(velY, -40.0f, 40.0f);
				m_teleportCarryVelConsumed = false;
			} else {
				m_teleportCarryHasVel = false;
				m_teleportCarryVelX = 0.0f;
				m_teleportCarryVelY = 0.0f;
				m_teleportCarryVelConsumed = true;
			}
		}

		[[nodiscard]] TeleportCarrySnapshot QueryTeleportCarry(
			std::uint64_t nowNs,
			bool          consumeVelocity = false) noexcept
		{
			if (!m_hasLeases.load(std::memory_order_acquire) &&
			    !m_hasTeleportCarry.load(std::memory_order_acquire)) {
				return {};
			}
			ActionLock lock{ *this, nowNs };
			const bool leasePreserve = (m_cachedLeaseMask & kOSFLease_PreserveTeleportVel) != 0u;
			const bool windowActive = (m_teleportCarryUntilNs != 0ull && nowNs < m_teleportCarryUntilNs);
			TeleportCarrySnapshot out{};
			out.active = leasePreserve || windowActive;
			if (windowActive && m_teleportCarryHasVel && !m_teleportCarryVelConsumed) {
				out.hasVelocity = true;
				out.velX = m_teleportCarryVelX;
				out.velY = m_teleportCarryVelY;
				if (consumeVelocity) {
					m_teleportCarryVelConsumed = true;
				}
			}
			return out;
		}

		// --- 3. External Movement Drives (Parkour / Traversal / Dodge) ------
		OSFMovementDriveHandle SubmitMovementDrive(
			const char*               ownerTag,
			const OSFMovementDriveV1* drive,
			std::uint64_t             nowNs) noexcept
		{
			if (!ValidateMovementDriveInput(drive)) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			ActionLock lock{ *this, nowNs };
			if (m_action.handle || m_moveDrives.size() >= kMaxMovementDrives) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			const OSFMovementDriveHandle handle = NextHandleLocked();
			MovementDriveEntry entry{};
			entry.handle = handle;
			entry.ownerTag = SanitizeTag(ownerTag);
			ApplyDriveFields(entry, *drive, nowNs, ++m_driveUpdateSeq);
			// Track whether another active drive outranks this entry (or vice versa) so a losing
			// drive that never actually drove the character can never seed exit velocity.
			bool outranked = false;
			for (auto& existing : m_moveDrives) {
				if (DriveOutranks(existing, entry)) {
					outranked = true;
				} else {
					existing.superseded = true;
				}
			}
			entry.superseded = outranked;
			m_moveDrives.push_back(std::move(entry));
			m_hasMovementDrives.store(true, std::memory_order_release);
			m_pendingExitVelHas = false;
			m_hasPendingExitVel.store(false, std::memory_order_release);
			return handle;
		}

		bool UpdateMovementDrive(
			OSFMovementDriveHandle    handle,
			const OSFMovementDriveV1* drive,
			std::uint64_t             nowNs) noexcept
		{
			if (handle == OSF_LOCOMOTION_INVALID_HANDLE || !ValidateMovementDriveInput(drive)) {
				return false;
			}
			ActionLock lock{ *this, nowNs };
			MovementDriveEntry* updated = nullptr;
			for (auto& d : m_moveDrives) {
				if (d.handle == handle) {
					ApplyDriveFields(d, *drive, nowNs, ++m_driveUpdateSeq);
					updated = &d;
					break;
				}
			}
			if (!updated) {
				return false;
			}
			bool outranked = false;
			for (auto& other : m_moveDrives) {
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

		bool ReleaseMovementDrive(OSFMovementDriveHandle handle, std::uint64_t nowNs) noexcept
		{
			if (handle == OSF_LOCOMOTION_INVALID_HANDLE) {
				return false;
			}
			ActionLock lock{ *this, nowNs };
			const auto it = std::find_if(m_moveDrives.begin(), m_moveDrives.end(),
				[handle](const MovementDriveEntry& d) { return d.handle == handle; });
			if (it == m_moveDrives.end()) {
				return false;
			}
			const MovementDriveEntry released = *it;
			m_moveDrives.erase(it);
			m_hasMovementDrives.store(!m_moveDrives.empty(), std::memory_order_release);
			if (m_moveDrives.empty()) {
				QueueExitVelocityLocked(released, nowNs);
			}
			return true;
		}

		[[nodiscard]] ActiveMovementDriveSnapshot QueryActiveMovementDrive(std::uint64_t nowNs) noexcept
		{
			if (!m_hasMovementDrives.load(std::memory_order_acquire)) {
				return {};
			}
			ActionLock lock{ *this, nowNs };
			const MovementDriveEntry* best = nullptr;
			if (m_action.handle) {
				if (!m_action.drive.flags) return {};
				best = &m_action.drive;
			} else {
				if (m_moveDrives.empty()) return {};
				best = &m_moveDrives[0];
				for (const auto& drive : m_moveDrives) {
					if (DriveOutranks(drive, *best)) best = &drive;
				}
				for (auto& drive : m_moveDrives) {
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
			std::uint64_t nowNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
				std::chrono::steady_clock::now().time_since_epoch()).count()) noexcept
		{
			if (!m_hasPendingExitVel.load(std::memory_order_acquire)) {
				return {};
			}
			std::scoped_lock lock{ m_mutex };
			if (!m_pendingExitVelHas) {
				m_hasPendingExitVel.store(false, std::memory_order_release);
				return {};
			}
			ExitVelocitySnapshot out{};
			if (nowNs < m_pendingExitUntilNs) {
				out = { true, m_pendingExitVelX, m_pendingExitVelY };
			}
			m_pendingExitVelHas = false;
			m_pendingExitVelX = 0.0f;
			m_pendingExitVelY = 0.0f;
			m_hasPendingExitVel.store(false, std::memory_order_release);
			return out;
		}

		// --- 4. Pose Handoff Blend Hints ------------------------------------
		void SetPoseHandoffBlend(
			float         entryBlendSec,
			float         exitBlendSec,
			std::uint32_t ttlMs,
			std::uint64_t nowNs) noexcept
		{
			ActionLock lock{ *this, nowNs };
			if (!m_action.handle) SetBlendLocked(entryBlendSec, exitBlendSec, ttlMs, nowNs);
		}

		bool ConsumeEntryBlendSec(std::uint64_t nowNs, float& outSec) noexcept
		{
			if (!m_hasHandoffHint.load(std::memory_order_acquire)) {
				return false;
			}
			ActionLock lock{ *this, nowNs };
			if (!m_hasEntryBlendHint) {
				return false;
			}
			outSec = m_entryBlendHintSec;
			m_hasEntryBlendHint = false;
			m_hasHandoffHint.store(m_hasEntryBlendHint || m_hasExitBlendHint, std::memory_order_release);
			return true;
		}

		bool ConsumeExitBlendSec(std::uint64_t nowNs, float& outSec) noexcept
		{
			if (!m_hasHandoffHint.load(std::memory_order_acquire)) {
				return false;
			}
			ActionLock lock{ *this, nowNs };
			if (!m_hasExitBlendHint) {
				return false;
			}
			outSec = m_exitBlendHintSec;
			m_hasExitBlendHint = false;
			m_hasHandoffHint.store(m_hasEntryBlendHint || m_hasExitBlendHint, std::memory_order_release);
			return true;
		}

		// --- 5. Blackboard --------------------------------------------------
		// Claim the tick before any graph probes or callbacks. Replays use a private
		// snapshot so polling clients still see the original touchdown pulse.
		[[nodiscard]] bool BeginCompose(std::uint64_t nowNs, bool paused, bool hasStamp,
			std::uint32_t stamp, OSFLocomotionBlackboardV1& replay) noexcept
		{
			std::scoped_lock lock{ m_mutex };
			const bool repeated = hasStamp && m_hasStartedStamp && stamp == m_startedStamp;
			const bool tooSoon = m_lastStartNs != 0 && nowNs < m_lastStartNs + 2'000'000ull;
			if (!paused && !repeated && !tooSoon) {
				m_lastStartNs = nowNs;
				m_hasStartedStamp = hasStamp;
				m_startedStamp = stamp;
				return true;
			}
			replay = m_hasBlackboard ? m_blackboard : OSFLocomotionBlackboardV1{};
			replay.structSize = sizeof(replay);
			replay.simDtSec = 0.0f;
			replay.extFlags2 &= ~kOSFBBExt2_JustTouchedDown;
			if (paused) {
				m_lastStartNs = 0;
				m_hasStartedStamp = false;
				replay.engineFrameStamp = stamp;
				replay.extFlags |= kOSFBBExt_Paused;
			}
			return false;
		}

		void PublishBlackboard(const OSFLocomotionBlackboardV1& bb) noexcept
		{
			std::scoped_lock lock{ m_mutex };
			m_blackboard = bb;
			m_blackboard.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			m_hasBlackboard = true;
			if ((bb.extFlags & kOSFBBExt_Paused) != 0u) {
				m_hasPublishedFrameStamp = false;
			}
		}

		// Publishes a simulated frame's blackboard while rejecting same-frame duplicate compose passes
		// so shadow/reflection passes never overwrite velocity, gravity, or one-shot landing flags.
		bool PublishBlackboardForFrame(
			const OSFLocomotionBlackboardV1& bb,
			bool                             hasFrameStamp,
			bool                             isDuplicatePass) noexcept
		{
			std::scoped_lock lock{ m_mutex };
			if (isDuplicatePass) {
				return false;
			}
			if (hasFrameStamp && m_hasBlackboard && m_hasPublishedFrameStamp &&
			    bb.engineFrameStamp == m_lastPublishedFrameStamp) {
				return false;
			}
			m_blackboard = bb;
			m_blackboard.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			m_hasBlackboard = true;
			m_lastPublishedFrameStamp = bb.engineFrameStamp;
			m_hasPublishedFrameStamp = hasFrameStamp;
			return true;
		}

		[[nodiscard]] bool CopyBlackboard(OSFLocomotionBlackboardV1* out) const noexcept
		{
			if (!out) {
				return false;
			}
			constexpr std::size_t kMinV10Size = offsetof(OSFLocomotionBlackboardV1, havokWallNormal);
			const std::uint32_t callerSize = out->structSize;
			if (callerSize != 0u && callerSize < kMinV10Size) {
				return false;
			}
			std::scoped_lock lock{ m_mutex };
			if (!m_hasBlackboard) {
				return false;
			}
			const std::size_t copyBytes = (callerSize == 0u)
				? sizeof(OSFLocomotionBlackboardV1)
				: std::min<std::size_t>(callerSize, sizeof(OSFLocomotionBlackboardV1));
			std::memcpy(out, &m_blackboard, copyBytes);
			out->structSize = static_cast<std::uint32_t>(copyBytes);
			return true;
		}

		// --- 6. Ordered Pre-Compose Pose Layers -----------------------------
		OSFPoseLayerHandle RegisterPoseLayer(
			const char*            ownerTag,
			std::uint32_t          stage,
			std::int32_t           priority,
			OSFPoseLayerCallbackV1 callback,
			void*                  userData) noexcept
		{
			if (!callback || StageBitFor(stage) == 0u) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			std::scoped_lock lock{ m_mutex };
			if (m_poseLayers.size() >= kMaxPoseLayers) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			const OSFPoseLayerHandle handle = NextHandleLocked();
			RegisteredPoseLayer layer{};
			layer.handle = handle;
			layer.stage = stage;
			layer.priority = priority;
			layer.callback = callback;
			layer.userData = userData;
			layer.ownerTag = SanitizeTag(ownerTag);
			m_poseLayers.push_back(std::move(layer));
			std::stable_sort(m_poseLayers.begin(), m_poseLayers.end(),
				[](const RegisteredPoseLayer& a, const RegisteredPoseLayer& b) {
					if (a.stage != b.stage) return a.stage < b.stage;
					if (a.priority != b.priority) return a.priority < b.priority;
					return a.handle < b.handle;
				});
			RecomputePoseStageMaskLocked();
			return handle;
		}

		bool UnregisterPoseLayer(OSFPoseLayerHandle handle) noexcept
		{
			return Retire(m_poseLayers, handle, &CharacterBusCore::RecomputePoseStageMaskLocked);
		}

		bool InvokePoseLayer(OSFPoseLayerHandle handle, const OSFPoseLayerContextV1* context)
		{
			return Deliver(m_poseLayers, handle, context);
		}

		[[nodiscard]] bool HasPoseLayers() const noexcept
		{
			return m_poseStageMask.load(std::memory_order_acquire) != 0u;
		}

		[[nodiscard]] bool HasStageLayers(std::uint32_t stage) const noexcept
		{
			const std::uint32_t bit = StageBitFor(stage);
			return bit != 0u && (m_poseStageMask.load(std::memory_order_acquire) & bit) != 0u;
		}

		// Snapshot the order only. An earlier callback may remove a later one.
		std::size_t SnapshotStageLayers(
			std::uint32_t                                       stage,
			std::array<PoseLayerDispatchEntry, kMaxPoseLayers>& out) const noexcept
		{
			if (!HasStageLayers(stage)) {
				return 0u;
			}
			std::scoped_lock lock{ m_mutex };
			std::size_t count = 0u;
			for (const auto& layer : m_poseLayers) {
				if (layer.callback && layer.stage == stage && count < out.size()) {
					out[count++] = { layer.handle };
				}
			}
			return count;
		}

		[[nodiscard]] std::size_t PoseLayerCount() const noexcept
		{
			std::scoped_lock lock{ m_mutex };
			return std::count_if(m_poseLayers.begin(), m_poseLayers.end(), [](const auto& layer) { return layer.callback != nullptr; });
		}

		// --- 7. AnimGraph Event Listeners -----------------------------------
		OSFGraphEventHandle RegisterGraphEventListener(
			const char*             ownerTag,
			std::uint32_t           sourceMask,
			OSFGraphEventCallbackV1 callback,
			void*                   userData) noexcept
		{
			const std::uint32_t masked = sourceMask & kOSFGraphEvent_All;
			if (!callback || masked == 0u) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			std::scoped_lock lock{ m_mutex };
			if (m_graphListeners.size() >= kMaxGraphEventListeners) {
				return OSF_LOCOMOTION_INVALID_HANDLE;
			}
			const OSFGraphEventHandle handle = NextHandleLocked();
			RegisteredGraphEventListener entry{};
			entry.handle = handle;
			entry.sourceMask = masked;
			entry.callback = callback;
			entry.userData = userData;
			entry.ownerTag = SanitizeTag(ownerTag);
			m_graphListeners.push_back(std::move(entry));
			RecomputeGraphListenerMaskLocked();
			return handle;
		}

		bool UnregisterGraphEventListener(OSFGraphEventHandle handle) noexcept
		{
			return Retire(m_graphListeners, handle, &CharacterBusCore::RecomputeGraphListenerMaskLocked);
		}

		bool InvokeGraphEventListener(OSFGraphEventHandle handle, const OSFGraphEventV1* context)
		{
			return Deliver(m_graphListeners, handle, context);
		}

		[[nodiscard]] std::uint32_t GraphEventSourceMask() const noexcept
		{
			return m_graphListenerMask.load(std::memory_order_acquire);
		}

		std::size_t SnapshotGraphEventListeners(
			std::uint32_t                                                 sourceBit,
			std::array<GraphEventDispatchEntry, kMaxGraphEventListeners>& out) const noexcept
		{
			if ((m_graphListenerMask.load(std::memory_order_acquire) & sourceBit) == 0u) {
				return 0u;
			}
			std::scoped_lock lock{ m_mutex };
			std::size_t count = 0u;
			for (const auto& listener : m_graphListeners) {
				if (listener.callback && (listener.sourceMask & sourceBit) != 0u && count < out.size()) {
					out[count++] = { listener.handle };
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
			std::scoped_lock lock{ m_mutex };
			if (m_actionOwners.size() >= kMaxPoseLayers) return 0;
			const auto handle = NextHandleLocked();
			m_actionOwners.push_back({ handle, callback, userData, SanitizeTag(tag) });
			return handle;
		}

		bool UnregisterActionOwner(OSFActionOwnerHandle owner) noexcept
		{
			return Retire(m_actionOwners, owner, &CharacterBusCore::CheckOwnerLocked);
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
			const auto it = FindListener(m_actionOwners, owner);
			if (it == m_actionOwners.end() || !it->callback || m_actionsBlocked.load(std::memory_order_relaxed)) return 0;
			if (m_action.handle) {
				if (m_action.owner == owner || request->priority <= m_action.priority) return 0;
				InterruptLocked(lock, kOSFActionInterrupt_Preempted, request->priority);
			} else if ((m_cachedLeaseMask & kConflictingLeases) || !m_moveDrives.empty()) {
				// A legacy client has no interruption contract. Never steal its controls.
				return 0;
			}
			m_action.handle = NextHandleLocked();
			m_action.owner = owner;
			m_action.priority = request->priority;
			m_action.leaseFlags = kOSFLease_YieldFullBodyPose | request->leaseFlags;
			m_action.exitBlendSec = request->exitBlendSec;
			m_pendingExitVelHas = false;
			m_hasPendingExitVel.store(false, std::memory_order_release);
			SetBlendLocked(request->entryBlendSec, -1.0f, request->ttlMs, now);
			RefreshActionLocked(request->ttlMs, drive, now);
			RecomputeMaskLocked();
			return m_action.handle;
		}

		bool UpdateAction(OSFActionHandle action, std::uint32_t ttlMs, const OSFMovementDriveV1* drive,
			std::uint64_t now) noexcept
		{
			if (!action || !ValidActionUpdate(ttlMs, drive)) return false;
			ActionLock lock{ *this, now };
			if (m_action.handle != action) return false;
			RefreshActionLocked(ttlMs, drive, now);
			return true;
		}

		bool ReleaseAction(OSFActionHandle action, bool completed, std::uint64_t now) noexcept
		{
			if (!action) return false;
			ActionLock lock{ *this, now };
			if (m_action.handle != action) return false;
			const float exitBlend = m_action.exitBlendSec;
			if (completed) QueueExitVelocityLocked(m_action.drive, now);
			ClearActionLocked();
			if (completed) SetBlendLocked(-1.0f, exitBlend, 150u, now);
			return true;
		}

		[[nodiscard]] std::uint32_t GetActionPriority(OSFActionHandle action, std::uint64_t now) noexcept
		{
			if (!m_hasLeases.load(std::memory_order_acquire)) return 0;
			ActionLock lock{ *this, now };
			return !action || action == m_action.handle ? m_action.priority : 0u;
		}

		// Blocking scenes and world changes outrank every external action.
		void SetActionsBlocked(bool blocked) noexcept
		{
			if (m_actionsBlocked.load(std::memory_order_acquire) == blocked) return;
			ActionLock lock{ *this };
			m_actionsBlocked.store(blocked, std::memory_order_release);
			if (blocked) InterruptLocked(lock, kOSFActionInterrupt_Scene);
		}

		// --- 8. Lifecycle & Reset -------------------------------------------
		// Clears transient (non-persistent) leases, active movement drives, teleport carry,
		// pending exit velocity, pose handoff hints, and stale blackboard on SaveLoad / LoadGame
		// while preserving persistent leases, pose layers, and graph event listeners.
		void OnWorldReset() noexcept
		{
			ActionLock lock{ *this };
			m_actionsBlocked.store(true, std::memory_order_release);
			InterruptLocked(lock, kOSFActionInterrupt_WorldReset);
			m_leases.erase(
				std::remove_if(m_leases.begin(), m_leases.end(),
					[](const LeaseEntry& e) {
						return (e.options & kOSFLeaseOpt_PersistAcrossLoads) == 0u;
					}),
				m_leases.end());
			RecomputeMaskLocked();
			m_moveDrives.clear();
			m_hasMovementDrives.store(false, std::memory_order_release);
			m_surfaceModifiers = {};
			m_hasSurfaceModifiers.store(false, std::memory_order_release);
			m_lookTargets = {};
			m_hasLookTargets.store(false, std::memory_order_release);
			m_pendingExitVelHas = false;
			m_pendingExitVelX = 0.0f;
			m_pendingExitVelY = 0.0f;
			m_hasPendingExitVel.store(false, std::memory_order_release);
			m_handoffExpiresAtNs = 0ull;
			m_hasEntryBlendHint = false;
			m_hasExitBlendHint = false;
			m_hasHandoffHint.store(false, std::memory_order_release);
			m_teleportCarryUntilNs = 0ull;
			m_teleportCarryHasVel = false;
			m_teleportCarryVelX = 0.0f;
			m_teleportCarryVelY = 0.0f;
			m_teleportCarryVelConsumed = true;
			m_hasTeleportCarry.store(false, std::memory_order_release);
			m_lastStartNs = 0;
			m_hasStartedStamp = false;
			m_hasBlackboard = false;
			m_hasPublishedFrameStamp = false;
			m_lastPublishedFrameStamp = 0u;
			std::memset(&m_blackboard, 0, sizeof(m_blackboard));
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
			std::scoped_lock lock{ m_mutex };
			for (auto& slot : m_surfaceModifiers) {
				if (slot.handle && now < slot.expiresAtNs) continue;
				next.handle = NextHandleLocked();
				slot = next;
				m_hasSurfaceModifiers.store(true, std::memory_order_release);
				return next.handle;
			}
			return OSF_LOCOMOTION_INVALID_HANDLE;
		}

		bool UpdateSurfaceModifier(OSFSurfaceHandle handle, const OSFSurfaceModifierV2* mod,
			std::uint64_t now) noexcept
		{
			SurfaceModifierEntry next{};
			if (!handle || !DecodeSurface(mod, now, next)) return false;
			std::scoped_lock lock{ m_mutex };
			for (auto& slot : m_surfaceModifiers) {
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
			std::scoped_lock lock{ m_mutex };
			for (auto& slot : m_surfaceModifiers) {
				if (slot.handle != handle) continue;
				slot = {};
				return true;
			}
			return false;
		}

		[[nodiscard]] SurfaceModifierSnapshot QuerySurfaceModifier(std::uint64_t now) noexcept
		{
			if (!m_hasSurfaceModifiers.load(std::memory_order_acquire)) return {};
			std::scoped_lock lock{ m_mutex };
			SurfaceModifierSnapshot out{};
			const SurfaceModifierEntry* winner = nullptr;
			for (auto& slot : m_surfaceModifiers) {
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
			if (!out.active) m_hasSurfaceModifiers.store(false, std::memory_order_release);
			return out;
		}

		// --- 9. Cooperative Look Targets (v1.5) -----------------------------
		OSFLookTargetHandle SubmitLookTarget(const OSFLookTargetV1* target, std::uint64_t nowNs) noexcept
		{
			LookTargetEntry next{};
			if (!DecodeLookTarget(target, nowNs, next)) return OSF_LOCOMOTION_INVALID_HANDLE;
			std::scoped_lock lock{ m_mutex };
			for (auto& slot : m_lookTargets) {
				if (slot.handle && nowNs < slot.expiresAtNs) continue;
				next.handle = NextHandleLocked();
				slot = next;
				m_hasLookTargets.store(true, std::memory_order_release);
				return next.handle;
			}
			return OSF_LOCOMOTION_INVALID_HANDLE;
		}

		bool UpdateLookTarget(OSFLookTargetHandle handle, const OSFLookTargetV1* target,
			std::uint64_t nowNs) noexcept
		{
			LookTargetEntry next{};
			if (!handle || !DecodeLookTarget(target, nowNs, next)) return false;
			std::scoped_lock lock{ m_mutex };
			for (auto& slot : m_lookTargets) {
				if (slot.handle != handle || nowNs >= slot.expiresAtNs) continue;
				next.handle = handle;
				slot = next;
				m_hasLookTargets.store(true, std::memory_order_release);
				return true;
			}
			return false;
		}

		bool ReleaseLookTarget(OSFLookTargetHandle handle) noexcept
		{
			if (!handle) return false;
			std::scoped_lock lock{ m_mutex };
			for (auto& slot : m_lookTargets) {
				if (slot.handle != handle) continue;
				slot = {};
				return true;
			}
			return false;
		}

		[[nodiscard]] LookTargetSnapshot QueryLookTarget(std::uint64_t nowNs) noexcept
		{
			if (!m_hasLookTargets.load(std::memory_order_acquire)) return {};
			std::scoped_lock lock{ m_mutex };
			bool anyLive = false;
			const LookTargetEntry* winner = nullptr;
			for (auto& slot : m_lookTargets) {
				if (!slot.handle) continue;
				if (nowNs >= slot.expiresAtNs) {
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
			if (!anyLive) m_hasLookTargets.store(false, std::memory_order_release);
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
		inline static thread_local unsigned m_callbackDepth = 0;
		std::condition_variable m_drained;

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
			std::unique_lock lock{ m_mutex };
			const auto it = FindListener(entries, handle);
			if (it == entries.end()) return false;
			const bool wasActive = it->callback != nullptr;
			it->callback = nullptr;
			it->userData = nullptr;
			(this->*refreshMask)();
			if (it->inFlight == 0) {
				entries.erase(it);
			} else if (m_callbackDepth == 0) {
				m_drained.wait(lock, [&] { return FindListener(entries, handle) == entries.end(); });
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
				--m_callbackDepth;
				// Re-find by handle. A reentrant registration may have moved the vector.
				std::scoped_lock lock{ bus.m_mutex };
				const auto it = FindListener(entries, handle);
				if (--it->inFlight == 0 && !it->callback) {
					entries.erase(it);
					bus.m_drained.notify_all();
				}
			}
		};

		template <class Entry, class Context>
		bool Deliver(std::vector<Entry>& entries, std::uint64_t handle, const Context* context)
		{
			std::unique_lock lock{ m_mutex };
			const auto it = FindListener(entries, handle);
			if (it == entries.end() || !it->callback) return false;
			const auto callback = it->callback;
			void* data = it->userData;
			++it->inFlight;
			++m_callbackDepth;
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

			explicit ActionLock(CharacterBusCore& core) : bus(core), lock(core.m_mutex) {}
			ActionLock(CharacterBusCore& core, std::uint64_t now) : ActionLock(core)
			{
				bus.PurgeExpiredLocked(now, *this);
			}
			~ActionLock()
			{
				if (!owner) return;
				lock.unlock();
				try {
					bus.Deliver(bus.m_actionOwners, owner, &event);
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
			m_action.expiresAtNs = ComputeExpiryNs(now, ttlMs);
			if (drive) {
				ApplyDriveFields(m_action.drive, *drive, now, 0);
				m_action.drive.priority = static_cast<std::int32_t>(m_action.priority);
				m_action.drive.expiresAtNs = m_action.expiresAtNs;
			} else {
				m_action.drive = {};
			}
			m_hasMovementDrives.store(drive != nullptr, std::memory_order_release);
		}

		void ClearActionLocked() noexcept
		{
			m_action = {};
			m_hasMovementDrives.store(false, std::memory_order_release);
			m_hasEntryBlendHint = m_hasExitBlendHint = false;
			m_handoffExpiresAtNs = 0;
			m_hasHandoffHint.store(false, std::memory_order_release);
			RecomputeMaskLocked();
		}

		void InterruptLocked(ActionLock& pending, std::uint32_t reason, std::uint32_t replacement = 0) noexcept
		{
			if (!m_action.handle) return;
			pending.owner = m_action.owner;
			pending.event = { sizeof(pending.event), reason, m_action.handle, m_action.priority, replacement };
			// During replacement keep fast-path readers behind the mutex until
			// the new combined mask and drive have both been published.
			if (!replacement) ClearActionLocked();
		}

		void CheckOwnerLocked() noexcept
		{
			if (!m_action.handle) return;
			const auto it = FindListener(m_actionOwners, m_action.owner);
			if (it == m_actionOwners.end() || !it->callback) ClearActionLocked();
		}

		void SetBlendLocked(float entryBlendSec, float exitBlendSec, std::uint32_t ttlMs, std::uint64_t nowNs) noexcept
		{
			const std::uint32_t clampedMs = std::clamp(ttlMs, kMinHandoffBlendTtlMs, kMaxHandoffBlendTtlMs);
			// Each request replaces both sides. A default must never renew an old hint.
			m_hasEntryBlendHint = false;
			m_hasExitBlendHint = false;
			m_handoffExpiresAtNs = nowNs + static_cast<std::uint64_t>(clampedMs) * 1'000'000ull;
			if (std::isfinite(entryBlendSec) && entryBlendSec >= 0.0f) {
				m_hasEntryBlendHint = true;
				m_entryBlendHintSec = std::clamp(entryBlendSec, 0.0f, 0.50f);
			}
			if (std::isfinite(exitBlendSec) && exitBlendSec >= 0.0f) {
				m_hasExitBlendHint = true;
				m_exitBlendHintSec = std::clamp(exitBlendSec, 0.0f, 0.60f);
			}
			m_hasHandoffHint.store(m_hasEntryBlendHint || m_hasExitBlendHint, std::memory_order_release);
		}

		void QueueExitVelocityLocked(const MovementDriveEntry& drive, std::uint64_t endNs) noexcept
		{
			constexpr auto required = kOSFMoveDrive_SeedExitVelocity | kOSFMoveDrive_OverrideXY;
			if (drive.superseded || (drive.flags & required) != required) {
				return;
			}
			// Match the pose handback window. Late TTL cleanup must not renew momentum.
			m_pendingExitUntilNs = endNs + 150'000'000ull;
			m_pendingExitVelHas = true;
			m_pendingExitVelX = drive.velWorld[0];
			m_pendingExitVelY = drive.velWorld[1];
			m_hasPendingExitVel.store(true, std::memory_order_release);
		}

		[[nodiscard]] static bool DriveOutranks(
			const MovementDriveEntry& lhs,
			const MovementDriveEntry& rhs) noexcept
		{
			return lhs.priority > rhs.priority ||
			       (lhs.priority == rhs.priority && lhs.updateSeq > rhs.updateSeq);
		}

		static constexpr std::uint32_t StageBitFor(std::uint32_t stage) noexcept
		{
			switch (stage) {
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

		static bool DecodeLookTarget(const OSFLookTargetV1* target, std::uint64_t nowNs,
			LookTargetEntry& out) noexcept
		{
			if (!target || target->structSize < sizeof(*target)) return false;
			if (!std::isfinite(target->weight) || target->weight < 0.0f) return false;
			out = {};
			out.mode = target->mode;
			out.priority = target->priority;
			out.weight = std::min(target->weight, 1.0f);
			switch (target->mode) {
			case kOSFLookTarget_WorldPosition:
				if (!std::isfinite(target->targetWorld[0]) ||
				    !std::isfinite(target->targetWorld[1]) ||
				    !std::isfinite(target->targetWorld[2])) {
					return false;
				}
				out.targetWorld[0] = target->targetWorld[0];
				out.targetWorld[1] = target->targetWorld[1];
				out.targetWorld[2] = target->targetWorld[2];
				break;
			case kOSFLookTarget_RelativeAngles:
			case kOSFLookTarget_WorldAngles:
				if (!std::isfinite(target->yawRad) || !std::isfinite(target->pitchRad)) {
					return false;
				}
				out.yawRad = target->yawRad;
				out.pitchRad = target->pitchRad;
				break;
			default:
				return false;
			}
			const auto ttl = std::clamp(target->ttlMs ? target->ttlMs : 300u, kMinLookTargetTtlMs, kMaxLookTargetTtlMs);
			out.expiresAtNs = ComputeExpiryNs(nowNs, ttl);
			return true;
		}

		static bool ValidateMovementDriveInput(const OSFMovementDriveV1* drive) noexcept
		{
			if (!drive) {
				return false;
			}
			if (drive->structSize != 0u && drive->structSize < sizeof(OSFMovementDriveV1)) {
				return false;
			}
			if ((drive->flags & (kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ |
			                       kOSFMoveDrive_AdditiveZ | kOSFMoveDrive_TargetHeading |
			                       kOSFMoveDrive_YawRate)) == 0u) {
				return false;
			}
			return true;
		}

		static void ApplyDriveFields(
			MovementDriveEntry&       dst,
			const OSFMovementDriveV1& src,
			std::uint64_t             nowNs,
			std::uint64_t             seq) noexcept
		{
			const std::uint32_t ttlMs = std::clamp(
				(src.ttlMs == 0u) ? 100u : src.ttlMs,
				kMinMoveDriveTtlMs,
				kMaxMoveDriveTtlMs);
			dst.flags = src.flags;
			dst.priority = src.priority;
			dst.expiresAtNs = nowNs + static_cast<std::uint64_t>(ttlMs) * 1'000'000ull;
			dst.updateSeq = seq;
			dst.velWorld[0] = std::isfinite(src.velWorld[0])
				? std::clamp(src.velWorld[0], -kMaxMoveDriveVelXY, kMaxMoveDriveVelXY) : 0.0f;
			dst.velWorld[1] = std::isfinite(src.velWorld[1])
				? std::clamp(src.velWorld[1], -kMaxMoveDriveVelXY, kMaxMoveDriveVelXY) : 0.0f;
			dst.velWorld[2] = std::isfinite(src.velWorld[2])
				? std::clamp(src.velWorld[2], -kMaxMoveDriveVelZ, kMaxMoveDriveVelZ) : 0.0f;
			dst.targetHeadingRad = std::isfinite(src.targetHeadingRad) ? src.targetHeadingRad : 0.0f;
			dst.maxYawRateRadS = (std::isfinite(src.maxYawRateRadS) && src.maxYawRateRadS > 0.0f)
				? std::clamp(src.maxYawRateRadS, 0.1f, kMaxYawRateRadS)
				: kDefaultMaxYawRateRadS;
			dst.yawRateRadS = std::isfinite(src.yawRateRadS)
				? std::clamp(src.yawRateRadS, -kMaxYawRateRadS, kMaxYawRateRadS) : 0.0f;
		}

		static std::uint64_t ComputeExpiryNs(std::uint64_t nowNs, std::uint32_t ttlMs) noexcept
		{
			if (ttlMs == 0u) {
				return 0ull;
			}
			return nowNs + static_cast<std::uint64_t>(ttlMs) * 1'000'000ull;
		}

		static std::string SanitizeTag(const char* tag)
		{
			if (!tag || tag[0] == '\0') {
				return "anonymous";
			}
			return std::string(tag, strnlen(tag, 63u));
		}

		std::uint64_t NextHandleLocked() noexcept
		{
			if (m_nextHandle == 0ull) {
				m_nextHandle = 1ull;
			}
			return m_nextHandle++;
		}

		void PurgeExpiredLocked(std::uint64_t nowNs, ActionLock& lock) noexcept
		{
			if (m_action.handle && nowNs >= m_action.expiresAtNs) {
				InterruptLocked(lock, kOSFActionInterrupt_Expired);
			}
			if (!m_leases.empty()) {
				const std::size_t before = m_leases.size();
				m_leases.erase(
					std::remove_if(m_leases.begin(), m_leases.end(),
						[nowNs](const LeaseEntry& e) {
							return e.expiresAtNs != 0ull && nowNs >= e.expiresAtNs;
						}),
					m_leases.end());
				if (m_leases.size() != before) {
					RecomputeMaskLocked();
				}
			}
			if (!m_moveDrives.empty()) {
				bool hadExpired = false;
				MovementDriveEntry winningExpired{};
				const std::size_t before = m_moveDrives.size();
				m_moveDrives.erase(
					std::remove_if(m_moveDrives.begin(), m_moveDrives.end(),
						[&](const MovementDriveEntry& d) {
							if (d.expiresAtNs != 0ull && nowNs >= d.expiresAtNs) {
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
					m_moveDrives.end());
				if (m_moveDrives.size() != before) {
					m_hasMovementDrives.store(!m_moveDrives.empty(), std::memory_order_release);
					if (m_moveDrives.empty() && hadExpired) {
						QueueExitVelocityLocked(winningExpired, winningExpired.expiresAtNs);
					}
				}
			}
			if (m_handoffExpiresAtNs != 0ull && nowNs >= m_handoffExpiresAtNs) {
				m_handoffExpiresAtNs = 0ull;
				m_hasEntryBlendHint = false;
				m_hasExitBlendHint = false;
				m_hasHandoffHint.store(false, std::memory_order_release);
			}
			if (m_teleportCarryUntilNs != 0ull && nowNs >= m_teleportCarryUntilNs) {
				m_teleportCarryUntilNs = 0ull;
				m_teleportCarryHasVel = false;
				m_teleportCarryVelConsumed = true;
				m_hasTeleportCarry.store(false, std::memory_order_release);
			}
		}

		void RecomputeMaskLocked() noexcept
		{
			std::uint32_t mask = m_action.leaseFlags;
			for (const auto& lease : m_leases) {
				mask |= lease.flags;
			}
			m_cachedLeaseMask = mask;
			m_hasLeases.store(m_action.handle || !m_leases.empty(), std::memory_order_release);
		}

		void RecomputePoseStageMaskLocked() noexcept
		{
			std::uint32_t mask = 0u;
			for (const auto& layer : m_poseLayers) {
				if (layer.callback) mask |= StageBitFor(layer.stage);
			}
			m_poseStageMask.store(mask, std::memory_order_release);
		}

		void RecomputeGraphListenerMaskLocked() noexcept
		{
			std::uint32_t mask = 0u;
			for (const auto& listener : m_graphListeners) {
				if (listener.callback) mask |= listener.sourceMask;
			}
			m_graphListenerMask.store(mask, std::memory_order_release);
		}

		mutable std::mutex                        m_mutex;
		std::vector<ActionOwner>                  m_actionOwners;
		Action                                    m_action;
		std::atomic_bool                          m_actionsBlocked{ false };
		std::vector<LeaseEntry>                   m_leases;
		std::vector<RegisteredPoseLayer>          m_poseLayers;
		std::vector<MovementDriveEntry>           m_moveDrives;
		std::vector<RegisteredGraphEventListener> m_graphListeners;
		std::array<SurfaceModifierEntry, kMaxSurfaceModifiers> m_surfaceModifiers{};
		std::array<LookTargetEntry, kMaxLookTargets>           m_lookTargets{};

		std::atomic_bool                          m_hasLeases{ false };
		std::atomic<std::uint32_t>                m_poseStageMask{ 0u };
		std::atomic_bool                          m_hasMovementDrives{ false };
		std::atomic_bool                          m_hasPendingExitVel{ false };
		std::atomic_bool                          m_hasHandoffHint{ false };
		std::atomic<std::uint32_t>                m_graphListenerMask{ 0u };
		std::atomic_bool                          m_hasTeleportCarry{ false };
		std::atomic_bool                          m_hasSurfaceModifiers{ false };
		std::atomic_bool                          m_hasLookTargets{ false };

		std::uint32_t                             m_cachedLeaseMask = 0u;
		std::uint64_t                             m_nextHandle = 1ull;
		std::uint64_t                             m_driveUpdateSeq = 0ull;

		std::uint64_t                             m_pendingExitUntilNs = 0;
		bool                                      m_pendingExitVelHas = false;
		float                                     m_pendingExitVelX = 0.0f;
		float                                     m_pendingExitVelY = 0.0f;

		std::uint64_t                             m_handoffExpiresAtNs = 0ull;
		bool                                      m_hasEntryBlendHint = false;
		bool                                      m_hasExitBlendHint = false;
		float                                     m_entryBlendHintSec = 0.0f;
		float                                     m_exitBlendHintSec = 0.0f;

		std::uint64_t                             m_teleportCarryUntilNs = 0ull;
		bool                                      m_teleportCarryHasVel = false;
		bool                                      m_teleportCarryVelConsumed = true;
		float                                     m_teleportCarryVelX = 0.0f;
		float                                     m_teleportCarryVelY = 0.0f;

		std::uint64_t                             m_lastStartNs = 0;
		bool                                      m_hasStartedStamp = false;
		std::uint32_t                             m_startedStamp = 0;
		OSFLocomotionBlackboardV1                 m_blackboard{};
		bool                                      m_hasBlackboard = false;
		bool                                      m_hasPublishedFrameStamp = false;
		std::uint32_t                             m_lastPublishedFrameStamp = 0u;
	};
}
