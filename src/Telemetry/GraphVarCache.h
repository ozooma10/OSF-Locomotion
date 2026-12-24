#pragma once

// Engine-free typed & cadence-aware cache for Starfield IAnimationGraphManagerHolder variable reads.
// Eliminates redundant double-lookups (Bool -> Int fallback) on Int/absent graph variables and
// backs off polling on variables absent from the active behavior graph (with instant frame-0 wake
// on world reset, model swap, state changes, or relevant input triggers like Activate/Jump).

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>

namespace OSF::Locomotion::Telemetry
{
	enum class GraphVarKind : std::uint8_t
	{
		kUnknown = 0,
		kBool = 1,
		kInt = 2,
		kFloat = 3,
		kAbsent = 4
	};

	// A single sample of the movement graph, shared by adaptive input and pose composition.
	struct MovementGraph
	{
		bool inJumpState = false;
		bool hasSyncJumpState = false;
		std::int32_t syncJumpState = 0;
		bool hasIsTouchingGround = false;
		bool isTouchingGround = true;
		bool isInAir = false;
		bool isLandingGraph = false;
		bool hasGravityScale = false;
		float nativeGravityScale = 1.0f;
		bool isMantling = false;
		bool isZeroG = false;
		bool isSwimming = false;
		bool isClimbingLadder = false;
		bool isInCover = false;
		bool isSliding = false;
		bool isBleedingOut = false;
		bool isStaggered = false;
		bool isFurnitureExit = false;
		bool animObjActive = false;
		bool gvIsCasting = false;

		[[nodiscard]] bool Airborne() const noexcept
		{
			return inJumpState || isInAir || (hasSyncJumpState && syncJumpState != 0) ||
				(hasIsTouchingGround && !isTouchingGround);
		}

		[[nodiscard]] bool BlocksFirstPerson() const noexcept
		{
			return Airborne() || isLandingGraph || isMantling || isZeroG || isSwimming ||
				isClimbingLadder || isInCover || isSliding || isBleedingOut || isStaggered ||
				isFurnitureExit || animObjActive || gvIsCasting;
		}
	};

	// Only the player identity is compared. Reset excludes samples that began on the retired model.
	class InputGraphSample
	{
	public:
		void Publish(std::uintptr_t player, std::uint64_t now, const MovementGraph& graph)
		{
			std::scoped_lock guard{ m_lock };
			if (now <= m_time) return;
			m_time = now;
			m_player = player;
			m_graph = graph;
		}

		[[nodiscard]] bool Read(std::uintptr_t player, std::uint64_t now, MovementGraph& out) const
		{
			constexpr std::uint64_t kMaxAgeNs = 12'000'000ull;
			std::scoped_lock guard{ m_lock };
			if (!player || player != m_player || now < m_time || now - m_time > kMaxAgeNs) return false;
			out = m_graph;
			return true;
		}

		void Reset(std::uint64_t now)
		{
			std::scoped_lock guard{ m_lock };
			m_player = 0;
			m_time = now;
		}

	private:
		mutable std::mutex m_lock;
		std::uintptr_t m_player = 0;
		std::uint64_t m_time = 0;
		MovementGraph m_graph{};
	};

	struct GraphEnvironment
	{
		bool  stateChanged = false;
		bool  isBleedingOut = false;
		bool  isZeroG = false;
		bool  isSwimming = false;
		bool  hasGravityScale = false;
		float nativeGravityScale = 1.0f;
	};

	template <std::size_t kSlotCount>
	class GraphVarCache
	{
	public:
		static constexpr std::uint32_t kDefaultAbsentReprobePeriod = 16u;

		void Reset() noexcept
		{
			for (auto& k : m_kinds) {
				k.store(static_cast<std::uint8_t>(GraphVarKind::kUnknown), std::memory_order_relaxed);
			}
			for (auto& nf : m_nextAbsentProbeFrame) {
				nf.store(0u, std::memory_order_relaxed);
			}
			m_frameCounter.store(0u, std::memory_order_relaxed);
			m_cachedGravityScale.store(kUnknownGravity, std::memory_order_relaxed);
			m_wasSwimming.store(false, std::memory_order_relaxed);
			m_prevAirborneOrLanding.store(false, std::memory_order_relaxed);
			m_prevState.store(-1, std::memory_order_relaxed);
			m_prevWeaponState.store(0xFFu, std::memory_order_relaxed);
		}

		[[nodiscard]] std::uint32_t NextFrame() noexcept
		{
			return m_frameCounter.fetch_add(1u, std::memory_order_relaxed);
		}

		// Reads a boolean-or-int flag without paying two Havok graph lock+hash lookups every frame.
		template <typename HolderT, typename NameT>
		[[nodiscard]] bool ReadFlag(
			std::size_t    slot,
			const HolderT& holder,
			const NameT&   name,
			std::uint32_t  frame,
			bool           forceProbe = false,
			std::uint32_t  absentPeriod = kDefaultAbsentReprobePeriod) noexcept
		{
			const auto kind = LoadKind(slot);
			if (kind == GraphVarKind::kBool) {
				bool bv = false;
				if (holder.GetGraphVariableImplBool(name, bv)) {
					return bv;
				}
				// Sub-graph detached or type changed: fall back once and refresh cache.
				std::int32_t iv = 0;
				if (holder.GetGraphVariableImplInt(name, iv)) {
					StoreKind(slot, GraphVarKind::kInt);
					return iv != 0;
				}
				StoreKind(slot, GraphVarKind::kAbsent);
				ScheduleNextAbsentProbe(slot, frame, absentPeriod, /*firstTransition=*/true);
				return false;
			}
			if (kind == GraphVarKind::kInt) {
				std::int32_t iv = 0;
				if (holder.GetGraphVariableImplInt(name, iv)) {
					return iv != 0;
				}
				bool bv = false;
				if (holder.GetGraphVariableImplBool(name, bv)) {
					StoreKind(slot, GraphVarKind::kBool);
					return bv;
				}
				StoreKind(slot, GraphVarKind::kAbsent);
				ScheduleNextAbsentProbe(slot, frame, absentPeriod, /*firstTransition=*/true);
				return false;
			}
			if (kind == GraphVarKind::kAbsent && ShouldSkipAbsentProbe(slot, frame, forceProbe, absentPeriod)) {
				return false;
			}

			// Probe unknown or scheduled re-probe slot.
			bool bv = false;
			if (holder.GetGraphVariableImplBool(name, bv)) {
				StoreKind(slot, GraphVarKind::kBool);
				return bv;
			}
			std::int32_t iv = 0;
			if (holder.GetGraphVariableImplInt(name, iv)) {
				StoreKind(slot, GraphVarKind::kInt);
				return iv != 0;
			}
			StoreKind(slot, GraphVarKind::kAbsent);
			ScheduleNextAbsentProbe(slot, frame, absentPeriod, kind != GraphVarKind::kAbsent);
			return false;
		}

		template <typename HolderT, typename NameT>
		[[nodiscard]] bool ReadBool(
			std::size_t    slot,
			const HolderT& holder,
			const NameT&   name,
			bool&          out,
			std::uint32_t  frame,
			bool           forceProbe = false,
			std::uint32_t  absentPeriod = kDefaultAbsentReprobePeriod) noexcept
		{
			const auto kind = LoadKind(slot);
			if (kind == GraphVarKind::kAbsent && ShouldSkipAbsentProbe(slot, frame, forceProbe, absentPeriod)) {
				return false;
			}
			if (holder.GetGraphVariableImplBool(name, out)) {
				if (kind != GraphVarKind::kBool) StoreKind(slot, GraphVarKind::kBool);
				return true;
			}
			if (kind != GraphVarKind::kAbsent) StoreKind(slot, GraphVarKind::kAbsent);
			ScheduleNextAbsentProbe(slot, frame, absentPeriod, kind != GraphVarKind::kAbsent);
			return false;
		}

		template <typename HolderT, typename NameT>
		[[nodiscard]] bool ReadInt(
			std::size_t    slot,
			const HolderT& holder,
			const NameT&   name,
			std::int32_t&  out,
			std::uint32_t  frame,
			bool           forceProbe = false,
			std::uint32_t  absentPeriod = kDefaultAbsentReprobePeriod) noexcept
		{
			const auto kind = LoadKind(slot);
			if (kind == GraphVarKind::kAbsent && ShouldSkipAbsentProbe(slot, frame, forceProbe, absentPeriod)) {
				return false;
			}
			if (holder.GetGraphVariableImplInt(name, out)) {
				if (kind != GraphVarKind::kInt) StoreKind(slot, GraphVarKind::kInt);
				return true;
			}
			if (kind != GraphVarKind::kAbsent) StoreKind(slot, GraphVarKind::kAbsent);
			ScheduleNextAbsentProbe(slot, frame, absentPeriod, kind != GraphVarKind::kAbsent);
			return false;
		}

		template <typename HolderT, typename NameT>
		[[nodiscard]] bool ReadFloat(
			std::size_t    slot,
			const HolderT& holder,
			const NameT&   name,
			float&         out,
			std::uint32_t  frame,
			bool           forceProbe = false,
			std::uint32_t  absentPeriod = kDefaultAbsentReprobePeriod) noexcept
		{
			const auto kind = LoadKind(slot);
			if (kind == GraphVarKind::kAbsent && ShouldSkipAbsentProbe(slot, frame, forceProbe, absentPeriod)) {
				return false;
			}
			if (holder.GetGraphVariableImplFloat(name, out)) {
				if (kind != GraphVarKind::kFloat) StoreKind(slot, GraphVarKind::kFloat);
				return true;
			}
			if (kind != GraphVarKind::kAbsent) StoreKind(slot, GraphVarKind::kAbsent);
			ScheduleNextAbsentProbe(slot, frame, absentPeriod, kind != GraphVarKind::kAbsent);
			return false;
		}

		[[nodiscard]] GraphVarKind SlotKind(std::size_t slot) const noexcept
		{
			return LoadKind(slot);
		}

		// Recheck active blockers on every sample. A previous positive only wakes
		// the probe, so detaching a graph cannot keep the player swimming or floating.
		template <typename HolderT, typename NamesT>
		[[nodiscard]] GraphEnvironment ReadEnvironment(
			const HolderT& holder, const NamesT& vars, std::uint32_t frame) noexcept
		{
			GraphEnvironment out{};
			std::int32_t state = -1;
			if (!holder.GetGraphVariableImplInt(vars.state, state)) state = -1;
			out.stateChanged = StateChanged(state);
			out.isBleedingOut = state == 6;
			out.isZeroG = state == 7;
			out.isSwimming = state == 8;

			const bool refresh = out.stateChanged || frame == 0u;
			float scale = m_cachedGravityScale.load(std::memory_order_relaxed);
			// A cached zero always forces a fresh read of both gravity sources.
			const bool checkGravity = refresh || out.isZeroG || scale == 0.0f;
			const bool readScale = checkGravity || !std::isfinite(scale) || (frame & 15u) == 0u;
			if (readScale) {
				if (!holder.GetGraphVariableImplFloat(vars.gravityScale, scale) || !std::isfinite(scale)) {
					scale = kUnknownGravity;
				}
			}
			std::int32_t sync = 0;
			const bool syncZeroG = (checkGravity || (frame & 7u) == 0u) &&
				holder.GetGraphVariableImplInt(vars.syncGravity, sync) && sync == 1;
			if (syncZeroG || (std::isfinite(scale) && scale <= 0.02f)) {
				out.isZeroG = true;
				scale = 0.0f;
			}
			if (readScale || syncZeroG) m_cachedGravityScale.store(scale, std::memory_order_relaxed);
			out.hasGravityScale = std::isfinite(scale);
			if (out.hasGravityScale) out.nativeGravityScale = scale;

			if (refresh || out.isSwimming || m_wasSwimming.load(std::memory_order_relaxed) || (frame & 7u) == 1u) {
				out.isSwimming = out.isSwimming || (holder.GetGraphVariableImplInt(vars.syncSwimState, sync) && sync != 0);
				m_wasSwimming.store(out.isSwimming, std::memory_order_relaxed);
			}
			return out;
		}

		bool PrevAirborneOrLanding() const noexcept { return m_prevAirborneOrLanding.load(std::memory_order_relaxed); }
		void SetPrevAirborneOrLanding(bool val) noexcept { m_prevAirborneOrLanding.store(val, std::memory_order_relaxed); }

		bool StateChanged(std::int32_t val) noexcept { return Changed(m_prevState, val); }
		bool WeaponChanged(std::uint8_t val) noexcept { return Changed(m_prevWeaponState, val); }

	private:
		static constexpr float kUnknownGravity = std::numeric_limits<float>::quiet_NaN();

		// The ordinary frame only needs a load. On an edge use the actual
		// previous value of the exchange so concurrent resets are still seen.
		template <class T>
		static bool Changed(std::atomic<T>& previous, T value) noexcept
		{
			return previous.load(std::memory_order_relaxed) != value &&
			       previous.exchange(value, std::memory_order_relaxed) != value;
		}

		[[nodiscard]] GraphVarKind LoadKind(std::size_t slot) const noexcept
		{
			if (slot >= kSlotCount) return GraphVarKind::kUnknown;
			return static_cast<GraphVarKind>(m_kinds[slot].load(std::memory_order_relaxed));
		}

		void StoreKind(std::size_t slot, GraphVarKind kind) noexcept
		{
			if (slot < kSlotCount) {
				m_kinds[slot].store(static_cast<std::uint8_t>(kind), std::memory_order_relaxed);
			}
		}

		[[nodiscard]] bool ShouldSkipAbsentProbe(
			std::size_t   slot,
			std::uint32_t frame,
			bool          forceProbe,
			std::uint32_t absentPeriod) const noexcept
		{
			if (forceProbe || absentPeriod <= 1u || slot >= kSlotCount) {
				return false;
			}
			const std::uint32_t nextFrame = m_nextAbsentProbeFrame[slot].load(std::memory_order_relaxed);
			// Wrap-safe signed comparison: once frame reaches or passes nextFrame, the very next call
			// ALWAYS re-probes regardless of any outer sparse/periodic poll modulo.
			return static_cast<std::int32_t>(frame - nextFrame) < 0;
		}

		void ScheduleNextAbsentProbe(
			std::size_t   slot,
			std::uint32_t frame,
			std::uint32_t absentPeriod,
			bool          firstTransition) noexcept
		{
			if (slot >= kSlotCount) {
				return;
			}
			const std::uint32_t period = (absentPeriod > 1u) ? absentPeriod : 1u;
			const std::uint32_t stagger = (firstTransition && period > 1u)
				? (static_cast<std::uint32_t>(slot) % (period < 4u ? period : 4u))
				: 0u;
			m_nextAbsentProbeFrame[slot].store(frame + period + stagger, std::memory_order_relaxed);
		}

		std::array<std::atomic<std::uint8_t>, kSlotCount>  m_kinds{};
		std::array<std::atomic<std::uint32_t>, kSlotCount> m_nextAbsentProbeFrame{};
		std::atomic<std::uint32_t>                         m_frameCounter{ 0u };
		std::atomic<float>                                m_cachedGravityScale{ kUnknownGravity };
		std::atomic_bool                                  m_wasSwimming{ false };
		std::atomic_bool                                  m_prevAirborneOrLanding{ false };
		std::atomic<std::int32_t>                         m_prevState{ -1 };
		std::atomic<std::uint8_t>                         m_prevWeaponState{ 0xFFu };
	};
}
