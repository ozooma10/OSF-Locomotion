#include "Movement/DirectionalState.h"

#include "Math/LocomotionMath.h"
#include "Movement/SaberAssist.h"
#include "State/EngineBindings.h"
#include "State/InterOp.h"

#include <Windows.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>
#include <new>
#include <span>

namespace OSF::Locomotion::Movement::DirectionalDetail
{
	namespace
	{
		using Queue = RE::BSService::TaskQueue;

		[[nodiscard]] SaberEnemies FindEnemies(RE::PlayerCharacter& player)
		{
			constexpr float kHigherM = 1.2f;  // On another floor, or flying out of reach.
			SaberEnemies found{ .sampledNs = Math::NowSteadyNs() };
			const auto* lists = RE::ProcessLists::GetSingleton();
			if (!lists || !player.parentCell) return found;
			for (const auto& handle : lists->highActorHandles) {
				const auto actor = handle.get();
				if (!actor || actor.get() == &player || actor->IsDead()) continue;
				const auto off = actor->GetPosition() - player.GetPosition();
				if (std::abs(off.z) > kHigherM || Math::FastHypot(off.x, off.y) > SaberAssist::kSeesM) continue;
				if (!actor->IsHostileToActor(&player) && !player.IsHostileToActor(actor.get())) continue;
				found.all[found.count++] = { .id = actor->GetFormID(), .at = { actor->GetPositionX(), actor->GetPositionY() } };
				if (found.count == found.all.size()) break;
			}
			return found;
		}

		// Positions move with the physics steps, so a single difference is too uneven for a speed.
		void MeasureSpeeds(SaberEnemies& now, const SaberEnemies& before) noexcept
		{
			constexpr float kHalfLifeSec = 0.05f, kFastestMps = 12.0f;
			const float dt = static_cast<float>(now.sampledNs - before.sampledNs) * 1e-9f;
			if (dt <= 1e-4f || dt > 0.1f) return;
			for (auto& enemy : std::span{ now.all }.first(now.count)) {
				const auto known = std::span{ before.all }.first(before.count);
				const auto last = std::ranges::find(known, enemy.id, &SaberAssist::Enemy::id);
				if (last == known.end()) continue;
				const auto speed = ((enemy.at - last->at) * (1.0f / dt)).Limited(kFastestMps);
				enemy.velocity = last->velocity + (speed - last->velocity) * Math::ExpAlpha(dt, kHalfLifeSec);
			}
		}

		void UpdateEnemies() noexcept
		{
			// AddTask runs a task at once when the queue is off, on whichever thread called it.
			if (!Queue::IsQueueEnabled() || Queue::GetDrainOwnerThreadID() != ::GetCurrentThreadId() || !State::InterOp::GameplayReady()) return;
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player) return;
			auto  found = FindEnemies(*player);
			auto& rt = Runtime();
			std::scoped_lock lock{ rt.stateLock };
			MeasureSpeeds(found, rt.saberEnemies);
			rt.saberEnemies = found;
		}
	}

	void WatchSaberEnemies() noexcept
	{
		static std::atomic_bool pending{};
		if (!State::TaskQueueAvailable() || !State::OptionalBinding::Rva(RE::ID::Actor::IsHostileToActor)) return;
		auto* queue = Queue::GetSingleton();
		if (!queue || !Queue::IsQueueEnabled() || pending.exchange(true)) return;
		// Also ends the wait if the queue drops the task.
		struct Done
		{
			void operator()(std::atomic_bool* flag) const noexcept { flag->store(false); }
		};
		std::unique_ptr<std::atomic_bool, Done> wait{ &pending };
		try {
			queue->AddTask([wait = std::move(wait)]() noexcept { UpdateEnemies(); });
		} catch (const std::bad_alloc&) {
			static std::atomic_flag reported{};
			if (!reported.test_and_set()) REX::WARN("[Directional] Could not look for enemies near the lightsaber");
		}
	}
}
