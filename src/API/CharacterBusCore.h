#pragma once

// Engine-free core state machine for the OSF Locomotion Character Bus (v1).
// Manages control leases (with TTL expiry & world-reset scoping), momentum-preserving
// teleport carry windows, double-buffered player blackboard snapshots, and deterministic
// ordered pre-compose pose layer registration.
//
// Zero Starfield/Windows headers so `xmake test` covers every concurrency, ordering,
// expiry, and reset invariant directly offline.

#include "OSF/LocomotionAPI.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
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

	struct PoseLayerDispatchEntry
	{
		OSFPoseLayerHandle     handle = OSF_LOCOMOTION_INVALID_HANDLE;
		uint32_t               stage = kOSFPoseStage_PostLocomotion;
		int32_t                priority = 0;
		OSFPoseLayerCallbackV1 callback = nullptr;
		void*                  userData = nullptr;
	};

	struct RegisteredPoseLayer
	{
		OSFPoseLayerHandle     handle = OSF_LOCOMOTION_INVALID_HANDLE;
		uint32_t               stage = kOSFPoseStage_PostLocomotion;
		int32_t                priority = 0;
		OSFPoseLayerCallbackV1 callback = nullptr;
		void*                  userData = nullptr;
		std::string            ownerTag;
	};

	class CharacterBusCore
	{
	public:
		static constexpr std::size_t kMaxLeases = 64u;
		static constexpr std::size_t kMaxPoseLayers = 32u;
		static constexpr std::uint32_t kMinTeleportCarryMs = 16u;
		static constexpr std::uint32_t kMaxTeleportCarryMs = 1000u;

		OSFLocomotionLeaseHandle AcquireLease(
			const char*   a_ownerTag,
			std::uint32_t a_flags,
			std::uint32_t a_ttlMs,
			std::uint32_t a_options,
			std::uint64_t a_nowNs) noexcept
		{
			std::scoped_lock lock{ _mutex };
			PurgeExpiredLocked(a_nowNs);
			if (_leases.size() >= kMaxLeases) {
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
			std::scoped_lock lock{ _mutex };
			PurgeExpiredLocked(a_nowNs);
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
			std::scoped_lock lock{ _mutex };
			PurgeExpiredLocked(a_nowNs);
			return _cachedLeaseMask;
		}

		[[nodiscard]] std::size_t ActiveLeaseCount(std::uint64_t a_nowNs) noexcept
		{
			std::scoped_lock lock{ _mutex };
			PurgeExpiredLocked(a_nowNs);
			return _leases.size();
		}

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

		// Returns active teleport carry state. When a_consumeVelocity is true, the seeded
		// velocity is returned at most once so subsequent frames within the window preserve
		// teleport displacement without repeatedly re-overwriting SmoothMover's velocity.
		[[nodiscard]] TeleportCarrySnapshot QueryTeleportCarry(
			std::uint64_t a_nowNs,
			bool          a_consumeVelocity = false) noexcept
		{
			if (!_hasLeases.load(std::memory_order_acquire) &&
			    !_hasTeleportCarry.load(std::memory_order_acquire)) {
				return {};
			}
			std::scoped_lock lock{ _mutex };
			PurgeExpiredLocked(a_nowNs);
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

		void PublishBlackboard(const OSFLocomotionBlackboardV1& a_bb) noexcept
		{
			std::scoped_lock lock{ _mutex };
			_blackboard = a_bb;
			_blackboard.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			_hasBlackboard = true;
		}

		[[nodiscard]] bool CopyBlackboard(OSFLocomotionBlackboardV1* a_out) const noexcept
		{
			if (!a_out) {
				return false;
			}
			const std::uint32_t callerSize = a_out->structSize;
			if (callerSize != 0u && callerSize < sizeof(OSFLocomotionBlackboardV1)) {
				return false;
			}
			std::scoped_lock lock{ _mutex };
			if (!_hasBlackboard) {
				return false;
			}
			*a_out = _blackboard;
			return true;
		}

		OSFPoseLayerHandle RegisterPoseLayer(
			const char*            a_ownerTag,
			std::uint32_t          a_stage,
			std::int32_t           a_priority,
			OSFPoseLayerCallbackV1 a_callback,
			void*                  a_userData) noexcept
		{
			if (!a_callback ||
			    (a_stage != kOSFPoseStage_PostLocomotion && a_stage != kOSFPoseStage_PreComposeFinal)) {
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
			_hasPoseLayers.store(!_poseLayers.empty(), std::memory_order_release);
			return handle;
		}

		bool UnregisterPoseLayer(OSFPoseLayerHandle a_handle) noexcept
		{
			if (a_handle == OSF_LOCOMOTION_INVALID_HANDLE) {
				return false;
			}
			std::scoped_lock lock{ _mutex };
			const auto it = std::find_if(_poseLayers.begin(), _poseLayers.end(),
				[a_handle](const RegisteredPoseLayer& l) { return l.handle == a_handle; });
			if (it == _poseLayers.end()) {
				return false;
			}
			_poseLayers.erase(it);
			_hasPoseLayers.store(!_poseLayers.empty(), std::memory_order_release);
			return true;
		}

		[[nodiscard]] bool HasPoseLayers() const noexcept
		{
			return _hasPoseLayers.load(std::memory_order_acquire);
		}

		// Copies POD dispatch entries for a stage into a caller-provided stack buffer so
		// callbacks execute with _mutex UNLOCKED and zero heap allocations per frame.
		std::size_t SnapshotStageLayers(
			std::uint32_t                                        a_stage,
			std::array<PoseLayerDispatchEntry, kMaxPoseLayers>&  a_out) const noexcept
		{
			if (!_hasPoseLayers.load(std::memory_order_acquire)) {
				return 0u;
			}
			std::scoped_lock lock{ _mutex };
			std::size_t count = 0u;
			for (const auto& layer : _poseLayers) {
				if (layer.stage == a_stage && count < a_out.size()) {
					a_out[count++] = {
						.handle = layer.handle,
						.stage = layer.stage,
						.priority = layer.priority,
						.callback = layer.callback,
						.userData = layer.userData,
					};
				}
			}
			return count;
		}

		[[nodiscard]] std::size_t PoseLayerCount() const noexcept
		{
			std::scoped_lock lock{ _mutex };
			return _poseLayers.size();
		}

		// Clears transient (non-persistent) leases, teleport carry state, and stale blackboard
		// on SaveLoadEvent / TESLoadGameEvent while preserving persistent leases and pose layers.
		void OnWorldReset() noexcept
		{
			std::scoped_lock lock{ _mutex };
			_leases.erase(
				std::remove_if(_leases.begin(), _leases.end(),
					[](const LeaseEntry& e) {
						return (e.options & kOSFLeaseOpt_PersistAcrossLoads) == 0u;
					}),
				_leases.end());
			RecomputeMaskLocked();
			_teleportCarryUntilNs = 0ull;
			_teleportCarryHasVel = false;
			_teleportCarryVelX = 0.0f;
			_teleportCarryVelY = 0.0f;
			_teleportCarryVelConsumed = true;
			_hasTeleportCarry.store(false, std::memory_order_release);
			_hasBlackboard = false;
			std::memset(&_blackboard, 0, sizeof(_blackboard));
		}

		void ResetAllForTests() noexcept
		{
			std::scoped_lock lock{ _mutex };
			_leases.clear();
			_poseLayers.clear();
			_cachedLeaseMask = 0u;
			_hasLeases.store(false, std::memory_order_release);
			_hasPoseLayers.store(false, std::memory_order_release);
			_hasTeleportCarry.store(false, std::memory_order_release);
			_nextHandle = 1ull;
			_teleportCarryUntilNs = 0ull;
			_teleportCarryHasVel = false;
			_teleportCarryVelX = 0.0f;
			_teleportCarryVelY = 0.0f;
			_teleportCarryVelConsumed = true;
			_hasBlackboard = false;
			std::memset(&_blackboard, 0, sizeof(_blackboard));
		}

	private:
		struct LeaseEntry
		{
			OSFLocomotionLeaseHandle handle = OSF_LOCOMOTION_INVALID_HANDLE;
			std::uint32_t            flags = 0u;
			std::uint32_t            options = 0u;
			std::uint64_t            expiresAtNs = 0ull;  // 0 = never expires
			std::string              ownerTag;
		};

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
			std::string s(a_tag, strnlen(a_tag, 63u));
			return s;
		}

		std::uint64_t NextHandleLocked() noexcept
		{
			if (_nextHandle == 0ull) {
				_nextHandle = 1ull;
			}
			return _nextHandle++;
		}

		void PurgeExpiredLocked(std::uint64_t a_nowNs) noexcept
		{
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
			if (_teleportCarryUntilNs != 0ull && a_nowNs >= _teleportCarryUntilNs) {
				_teleportCarryUntilNs = 0ull;
				_teleportCarryHasVel = false;
				_teleportCarryVelConsumed = true;
				_hasTeleportCarry.store(false, std::memory_order_release);
			}
		}

		void RecomputeMaskLocked() noexcept
		{
			std::uint32_t mask = 0u;
			for (const auto& lease : _leases) {
				mask |= lease.flags;
			}
			_cachedLeaseMask = mask;
			_hasLeases.store(!_leases.empty(), std::memory_order_release);
		}

		mutable std::mutex               _mutex;
		std::vector<LeaseEntry>          _leases;
		std::vector<RegisteredPoseLayer> _poseLayers;
		std::atomic_bool                 _hasLeases{ false };
		std::atomic_bool                 _hasPoseLayers{ false };
		std::atomic_bool                 _hasTeleportCarry{ false };
		std::uint32_t                    _cachedLeaseMask = 0u;
		std::uint64_t                    _nextHandle = 1ull;
		std::uint64_t                    _teleportCarryUntilNs = 0ull;
		bool                             _teleportCarryHasVel = false;
		bool                             _teleportCarryVelConsumed = true;
		float                            _teleportCarryVelX = 0.0f;
		float                            _teleportCarryVelY = 0.0f;
		OSFLocomotionBlackboardV1        _blackboard{};
		bool                             _hasBlackboard = false;
	};
}
