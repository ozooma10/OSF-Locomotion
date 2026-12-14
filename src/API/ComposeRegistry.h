#pragma once

#include "ComposeBridge.h"

#include <array>
#include <condition_variable>
#include <mutex>

namespace OSF::Compose
{
	// Fixed storage keeps the hot path allocation-free. Pin one ordered set for
	// both phases, including nested and concurrent model updates. Retiring a
	// registration excludes new calls before waiting for the last pair to finish.
	class Registry
	{
		struct Entry
		{
			std::uint64_t token{};
			API::PreComposeCallbackV1 pre{};
			API::PostComposeCallbackV1 post{};
			void* context{};
			std::int32_t priority{};
			std::uint32_t inFlight{};
			bool retiring{};
		};
		static constexpr std::size_t kCapacity = 32;
		using List = std::array<Entry*, kCapacity>;
		inline static thread_local unsigned _depth{};
		std::mutex _lock;
		std::condition_variable _drained;
		std::array<Entry, kCapacity> _storage{};
		List _ordered{};
		std::atomic<std::size_t> _count{};
		std::uint64_t _nextToken{};
		std::uint64_t _nextCompose{};

		struct Batch
		{
			Registry& owner;
			List entries;
			std::size_t count;
			std::uint64_t id;

			explicit Batch(Registry& registry) : owner(registry)
			{
				std::lock_guard guard(owner._lock);
				count = owner._count.load(std::memory_order_relaxed);
				id = ++owner._nextCompose;
				for (std::size_t i = 0; i < count; ++i) {
					entries[i] = owner._ordered[i];
					++entries[i]->inFlight;
				}
				++_depth;
			}
			~Batch()
			{
				--_depth;
				std::lock_guard guard(owner._lock);
				for (std::size_t i = 0; i < count; ++i) {
					auto& entry = *entries[i];
					if (--entry.inFlight == 0 && entry.retiring) owner._drained.notify_all();
				}
			}
		};

	public:
		bool Listening() const noexcept { return _count.load(std::memory_order_acquire) != 0; }

		std::uint64_t Register(API::PreComposeCallbackV1 pre, API::PostComposeCallbackV1 post,
			void* context, std::int32_t priority)
		{
			if (_depth || (!pre && !post)) return 0;
			std::lock_guard guard(_lock);
			for (auto& entry : _storage) {
				if (entry.token || entry.inFlight) continue;
				entry = { ++_nextToken, pre, post, context, priority };
				const auto count = _count.load(std::memory_order_relaxed);
				auto i = count;
				while (i && _ordered[i - 1]->priority > priority) {
					_ordered[i] = _ordered[i - 1];
					--i;
				}
				_ordered[i] = &entry;
				_count.store(count + 1, std::memory_order_release);
				return entry.token;
			}
			return 0;
		}

		bool Unregister(std::uint64_t token)
		{
			if (_depth || !token) return false;
			std::unique_lock guard(_lock);
			const auto count = _count.load(std::memory_order_relaxed);
			for (std::size_t i = 0; i < count; ++i) {
				auto& entry = *_ordered[i];
				if (entry.token != token) continue;
				entry.retiring = true;
				for (auto j = i + 1; j < count; ++j) _ordered[j - 1] = _ordered[j];
				_count.store(count - 1, std::memory_order_release);
				_drained.wait(guard, [&] { return !entry.inFlight; });
				entry = {};
				return true;
			}
			return false;
		}

		// Call after releasing both graph locks, even with zero playback graphs.
		template <class Model, class Native>
		std::uint64_t Compose(Model* model, const void* player, const void* root,
			const FinalLayer* layer, Native native)
		{
			if (layer) {
				layer->dispatch(layer->context);
				player = layer->player;
			}
			auto composeNative = [&] {
				if (layer && layer->inspect) layer->inspect(layer->inspector);
				return native();
			};
			if (!player || !Listening() || !model || !model->rig || !model->rig->local ||
				!model->rig->local->data || !model->rigBoneCount) return composeNative();

			Batch batch(*this);
			const auto* rig = model->rig;
			const auto bones = model->rigBoneCount;
			auto* locals = reinterpret_cast<float*>(rig->local->data);
			const API::PreComposeV1 pre{ sizeof(API::PreComposeV1), bones, batch.id, player, model,
				static_cast<const float*>(root), rig->parents, locals };
			for (std::size_t i = 0; i < batch.count; ++i) {
				const auto& e = *batch.entries[i];
				if (e.pre) {
					try { e.pre(&pre, e.context); } catch (...) { /* isolate consumer failures */ }
				}
			}

			const auto result = composeNative();
			// Re-read after the chained update. Never publish another rig under
			// the old identity. A null view still closes each subscriber's pair.
			const bool same = model->rig == rig && model->rigBoneCount == bones && rig->local &&
				reinterpret_cast<float*>(rig->local->data) == locals;
			const auto* world = same && rig->world ? reinterpret_cast<const float*>(rig->world->data) : nullptr;
			const API::PostComposeV1 post{ sizeof(API::PostComposeV1), same ? bones : 0u,
				batch.id, player, model, same ? locals : nullptr, world, result };
			for (std::size_t i = 0; i < batch.count; ++i) {
				const auto& e = *batch.entries[i];
				if (e.post) {
					try { e.post(&post, e.context); } catch (...) { /* keep the remaining observers and cleanup */ }
				}
			}
			return result;
		}
	};

	inline Registry& LocalRegistry()
	{
		static Registry instance;
		return instance;
	}

	inline const API::ComposeAPIv1* LocalAPI(std::uint32_t version)
	{
		static const API::ComposeAPIv1 table{ sizeof(API::ComposeAPIv1), API::kComposeVersion,
			[](API::PreComposeCallbackV1 pre, API::PostComposeCallbackV1 post, void* context, std::int32_t priority) {
				return LocalRegistry().Register(pre, post, context, priority);
			},
			[](std::uint64_t token) { return LocalRegistry().Unregister(token); } };
		return version == table.version ? &table : nullptr;
	}
}
