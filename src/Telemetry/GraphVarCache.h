#pragma once

// Engine-free typed & cadence-aware cache for Starfield IAnimationGraphManagerHolder variable reads.
// Eliminates redundant double-lookups (Bool -> Int fallback) on Int/absent graph variables and
// backs off polling on variables absent from the active behavior graph (with instant frame-0 wake
// on world reset, model swap, state changes, or relevant input triggers like Activate/Jump).

#include <array>
#include <atomic>
#include <cstdint>

namespace OSF::Locomotion::Telemetry
{
	// Ladder.agx's NT_STATE_VARIABLE_CONTROL writes iLadderClimbState as:
	//   1 on enter / LadderClimb, 2 while stopping a rung, 0 on LadderClimbIdle
	//   (hanging motionless), and -1 on exit (End Value = -1, persists until reload).
	// Pairing PlayerCharacter's active traversal pointer with (state > 0) keeps
	// mid-ladder idle yielded without sticking on the persistent -1 exit sentinel.
	[[nodiscard]] constexpr bool IsLadderTraversalActive(
		bool         hasActiveLadderTraversal,
		bool         hasLadderClimbState,
		std::int32_t ladderClimbState) noexcept
	{
		return hasActiveLadderTraversal || (hasLadderClimbState && ladderClimbState > 0);
	}

	enum class GraphVarKind : std::uint8_t
	{
		kUnknown = 0,
		kBool = 1,
		kInt = 2,
		kFloat = 3,
		kAbsent = 4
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
			m_hasCachedGravity.store(false, std::memory_order_relaxed);
			m_cachedGravityScale.store(1.0f, std::memory_order_relaxed);
			m_cachedSyncGravity.store(0, std::memory_order_relaxed);
			m_cachedSyncSwim.store(0, std::memory_order_relaxed);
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

		// Low-frequency cached environmental & hysteresis helpers (reset on world reset / model swap).
		bool HasCachedGravity() const noexcept { return m_hasCachedGravity.load(std::memory_order_relaxed); }
		float CachedGravityScale() const noexcept { return m_cachedGravityScale.load(std::memory_order_relaxed); }
		void SetCachedGravityScale(float val) noexcept
		{
			m_cachedGravityScale.store(val, std::memory_order_relaxed);
			m_hasCachedGravity.store(true, std::memory_order_relaxed);
		}

		std::int32_t CachedSyncGravity() const noexcept { return m_cachedSyncGravity.load(std::memory_order_relaxed); }
		void SetCachedSyncGravity(std::int32_t val) noexcept { m_cachedSyncGravity.store(val, std::memory_order_relaxed); }

		std::int32_t CachedSyncSwim() const noexcept { return m_cachedSyncSwim.load(std::memory_order_relaxed); }
		void SetCachedSyncSwim(std::int32_t val) noexcept { m_cachedSyncSwim.store(val, std::memory_order_relaxed); }

		bool PrevAirborneOrLanding() const noexcept { return m_prevAirborneOrLanding.load(std::memory_order_relaxed); }
		void SetPrevAirborneOrLanding(bool val) noexcept { m_prevAirborneOrLanding.store(val, std::memory_order_relaxed); }

		bool StateChanged(std::int32_t val) noexcept { return Changed(m_prevState, val); }
		bool WeaponChanged(std::uint8_t val) noexcept { return Changed(m_prevWeaponState, val); }

	private:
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
		std::atomic_bool                                  m_hasCachedGravity{ false };
		std::atomic<float>                                m_cachedGravityScale{ 1.0f };
		std::atomic<std::int32_t>                         m_cachedSyncGravity{ 0 };
		std::atomic<std::int32_t>                         m_cachedSyncSwim{ 0 };
		std::atomic_bool                                  m_prevAirborneOrLanding{ false };
		std::atomic<std::int32_t>                         m_prevState{ -1 };
		std::atomic<std::uint8_t>                         m_prevWeaponState{ 0xFFu };
	};
}
