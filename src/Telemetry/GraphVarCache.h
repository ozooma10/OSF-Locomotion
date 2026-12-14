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
			for (auto& k : _kinds) {
				k.store(static_cast<std::uint8_t>(GraphVarKind::kUnknown), std::memory_order_relaxed);
			}
			for (auto& nf : _nextAbsentProbeFrame) {
				nf.store(0u, std::memory_order_relaxed);
			}
			_frameCounter.store(0u, std::memory_order_relaxed);
			_hasCachedGravity.store(false, std::memory_order_relaxed);
			_cachedGravityScale.store(1.0f, std::memory_order_relaxed);
			_cachedSyncGravity.store(0, std::memory_order_relaxed);
			_cachedSyncSwim.store(0, std::memory_order_relaxed);
			_prevAirborneOrLanding.store(false, std::memory_order_relaxed);
			_prevState.store(-1, std::memory_order_relaxed);
			_prevWeaponState.store(0xFFu, std::memory_order_relaxed);
		}

		[[nodiscard]] std::uint32_t NextFrame() noexcept
		{
			return _frameCounter.fetch_add(1u, std::memory_order_relaxed);
		}

		// Reads a boolean-or-int flag without paying two Havok graph lock+hash lookups every frame.
		template <typename HolderT, typename NameT>
		[[nodiscard]] bool ReadFlag(
			std::size_t    a_slot,
			const HolderT& a_holder,
			const NameT&   a_name,
			std::uint32_t  a_frame,
			bool           a_forceProbe = false,
			std::uint32_t  a_absentPeriod = kDefaultAbsentReprobePeriod) noexcept
		{
			const auto kind = LoadKind(a_slot);
			if (kind == GraphVarKind::kBool) {
				bool bv = false;
				if (a_holder.GetGraphVariableImplBool(a_name, bv)) {
					return bv;
				}
				// Sub-graph detached or type changed: fall back once and refresh cache.
				std::int32_t iv = 0;
				if (a_holder.GetGraphVariableImplInt(a_name, iv)) {
					StoreKind(a_slot, GraphVarKind::kInt);
					return iv != 0;
				}
				StoreKind(a_slot, GraphVarKind::kAbsent);
				ScheduleNextAbsentProbe(a_slot, a_frame, a_absentPeriod, /*a_firstTransition=*/true);
				return false;
			}
			if (kind == GraphVarKind::kInt) {
				std::int32_t iv = 0;
				if (a_holder.GetGraphVariableImplInt(a_name, iv)) {
					return iv != 0;
				}
				bool bv = false;
				if (a_holder.GetGraphVariableImplBool(a_name, bv)) {
					StoreKind(a_slot, GraphVarKind::kBool);
					return bv;
				}
				StoreKind(a_slot, GraphVarKind::kAbsent);
				ScheduleNextAbsentProbe(a_slot, a_frame, a_absentPeriod, /*a_firstTransition=*/true);
				return false;
			}
			if (kind == GraphVarKind::kAbsent && ShouldSkipAbsentProbe(a_slot, a_frame, a_forceProbe, a_absentPeriod)) {
				return false;
			}

			// Probe unknown or scheduled re-probe slot.
			bool bv = false;
			if (a_holder.GetGraphVariableImplBool(a_name, bv)) {
				StoreKind(a_slot, GraphVarKind::kBool);
				return bv;
			}
			std::int32_t iv = 0;
			if (a_holder.GetGraphVariableImplInt(a_name, iv)) {
				StoreKind(a_slot, GraphVarKind::kInt);
				return iv != 0;
			}
			StoreKind(a_slot, GraphVarKind::kAbsent);
			ScheduleNextAbsentProbe(a_slot, a_frame, a_absentPeriod, kind != GraphVarKind::kAbsent);
			return false;
		}

		template <typename HolderT, typename NameT>
		[[nodiscard]] bool ReadBool(
			std::size_t    a_slot,
			const HolderT& a_holder,
			const NameT&   a_name,
			bool&          a_out,
			std::uint32_t  a_frame,
			bool           a_forceProbe = false,
			std::uint32_t  a_absentPeriod = kDefaultAbsentReprobePeriod) noexcept
		{
			const auto kind = LoadKind(a_slot);
			if (kind == GraphVarKind::kAbsent && ShouldSkipAbsentProbe(a_slot, a_frame, a_forceProbe, a_absentPeriod)) {
				return false;
			}
			if (a_holder.GetGraphVariableImplBool(a_name, a_out)) {
				if (kind != GraphVarKind::kBool) StoreKind(a_slot, GraphVarKind::kBool);
				return true;
			}
			if (kind != GraphVarKind::kAbsent) StoreKind(a_slot, GraphVarKind::kAbsent);
			ScheduleNextAbsentProbe(a_slot, a_frame, a_absentPeriod, kind != GraphVarKind::kAbsent);
			return false;
		}

		template <typename HolderT, typename NameT>
		[[nodiscard]] bool ReadInt(
			std::size_t    a_slot,
			const HolderT& a_holder,
			const NameT&   a_name,
			std::int32_t&  a_out,
			std::uint32_t  a_frame,
			bool           a_forceProbe = false,
			std::uint32_t  a_absentPeriod = kDefaultAbsentReprobePeriod) noexcept
		{
			const auto kind = LoadKind(a_slot);
			if (kind == GraphVarKind::kAbsent && ShouldSkipAbsentProbe(a_slot, a_frame, a_forceProbe, a_absentPeriod)) {
				return false;
			}
			if (a_holder.GetGraphVariableImplInt(a_name, a_out)) {
				if (kind != GraphVarKind::kInt) StoreKind(a_slot, GraphVarKind::kInt);
				return true;
			}
			if (kind != GraphVarKind::kAbsent) StoreKind(a_slot, GraphVarKind::kAbsent);
			ScheduleNextAbsentProbe(a_slot, a_frame, a_absentPeriod, kind != GraphVarKind::kAbsent);
			return false;
		}

		template <typename HolderT, typename NameT>
		[[nodiscard]] bool ReadFloat(
			std::size_t    a_slot,
			const HolderT& a_holder,
			const NameT&   a_name,
			float&         a_out,
			std::uint32_t  a_frame,
			bool           a_forceProbe = false,
			std::uint32_t  a_absentPeriod = kDefaultAbsentReprobePeriod) noexcept
		{
			const auto kind = LoadKind(a_slot);
			if (kind == GraphVarKind::kAbsent && ShouldSkipAbsentProbe(a_slot, a_frame, a_forceProbe, a_absentPeriod)) {
				return false;
			}
			if (a_holder.GetGraphVariableImplFloat(a_name, a_out)) {
				if (kind != GraphVarKind::kFloat) StoreKind(a_slot, GraphVarKind::kFloat);
				return true;
			}
			if (kind != GraphVarKind::kAbsent) StoreKind(a_slot, GraphVarKind::kAbsent);
			ScheduleNextAbsentProbe(a_slot, a_frame, a_absentPeriod, kind != GraphVarKind::kAbsent);
			return false;
		}

		[[nodiscard]] GraphVarKind SlotKind(std::size_t a_slot) const noexcept
		{
			return LoadKind(a_slot);
		}

		// Low-frequency cached environmental & hysteresis helpers (reset on world reset / model swap).
		bool HasCachedGravity() const noexcept { return _hasCachedGravity.load(std::memory_order_relaxed); }
		float CachedGravityScale() const noexcept { return _cachedGravityScale.load(std::memory_order_relaxed); }
		void SetCachedGravityScale(float a_val) noexcept
		{
			_cachedGravityScale.store(a_val, std::memory_order_relaxed);
			_hasCachedGravity.store(true, std::memory_order_relaxed);
		}

		std::int32_t CachedSyncGravity() const noexcept { return _cachedSyncGravity.load(std::memory_order_relaxed); }
		void SetCachedSyncGravity(std::int32_t a_val) noexcept { _cachedSyncGravity.store(a_val, std::memory_order_relaxed); }

		std::int32_t CachedSyncSwim() const noexcept { return _cachedSyncSwim.load(std::memory_order_relaxed); }
		void SetCachedSyncSwim(std::int32_t a_val) noexcept { _cachedSyncSwim.store(a_val, std::memory_order_relaxed); }

		bool PrevAirborneOrLanding() const noexcept { return _prevAirborneOrLanding.load(std::memory_order_relaxed); }
		void SetPrevAirborneOrLanding(bool a_val) noexcept { _prevAirborneOrLanding.store(a_val, std::memory_order_relaxed); }

		std::int32_t ExchangePrevState(std::int32_t a_val) noexcept { return _prevState.exchange(a_val, std::memory_order_relaxed); }
		std::uint8_t ExchangePrevWeaponState(std::uint8_t a_val) noexcept { return _prevWeaponState.exchange(a_val, std::memory_order_relaxed); }

	private:
		[[nodiscard]] GraphVarKind LoadKind(std::size_t a_slot) const noexcept
		{
			if (a_slot >= kSlotCount) return GraphVarKind::kUnknown;
			return static_cast<GraphVarKind>(_kinds[a_slot].load(std::memory_order_relaxed));
		}

		void StoreKind(std::size_t a_slot, GraphVarKind a_kind) noexcept
		{
			if (a_slot < kSlotCount) {
				_kinds[a_slot].store(static_cast<std::uint8_t>(a_kind), std::memory_order_relaxed);
			}
		}

		[[nodiscard]] bool ShouldSkipAbsentProbe(
			std::size_t   a_slot,
			std::uint32_t a_frame,
			bool          a_forceProbe,
			std::uint32_t a_absentPeriod) const noexcept
		{
			if (a_forceProbe || a_absentPeriod <= 1u || a_slot >= kSlotCount) {
				return false;
			}
			const std::uint32_t nextFrame = _nextAbsentProbeFrame[a_slot].load(std::memory_order_relaxed);
			// Wrap-safe signed comparison: once a_frame reaches or passes nextFrame, the very next call
			// ALWAYS re-probes regardless of any outer sparse/periodic poll modulo.
			return static_cast<std::int32_t>(a_frame - nextFrame) < 0;
		}

		void ScheduleNextAbsentProbe(
			std::size_t   a_slot,
			std::uint32_t a_frame,
			std::uint32_t a_absentPeriod,
			bool          a_firstTransition) noexcept
		{
			if (a_slot >= kSlotCount) {
				return;
			}
			const std::uint32_t period = (a_absentPeriod > 1u) ? a_absentPeriod : 1u;
			const std::uint32_t stagger = (a_firstTransition && period > 1u)
				? (static_cast<std::uint32_t>(a_slot) % (period < 4u ? period : 4u))
				: 0u;
			_nextAbsentProbeFrame[a_slot].store(a_frame + period + stagger, std::memory_order_relaxed);
		}

		std::array<std::atomic<std::uint8_t>, kSlotCount>  _kinds{};
		std::array<std::atomic<std::uint32_t>, kSlotCount> _nextAbsentProbeFrame{};
		std::atomic<std::uint32_t>                         _frameCounter{ 0u };
		std::atomic_bool                                  _hasCachedGravity{ false };
		std::atomic<float>                                _cachedGravityScale{ 1.0f };
		std::atomic<std::int32_t>                         _cachedSyncGravity{ 0 };
		std::atomic<std::int32_t>                         _cachedSyncSwim{ 0 };
		std::atomic_bool                                  _prevAirborneOrLanding{ false };
		std::atomic<std::int32_t>                         _prevState{ -1 };
		std::atomic<std::uint8_t>                         _prevWeaponState{ 0xFFu };
	};
}
