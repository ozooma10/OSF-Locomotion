#pragma once

#include "OSF/LocomotionAPI.h"

#include <cstdint>

#include <array>
#include <atomic>
#include <mutex>

namespace RE { class BGSModelNode; }

namespace OSF::Compose
{
	// Private handoff. Locomotion keeps the current blackboard and telemetry
	// on its stack while the hook owner stamps the scene and calls the engine.
	struct FinalLayer
	{
		void* player;
		void (*dispatch)(void*);
		void* context;
		void (*inspect)(void*){};
		void* inspector{};
	};
	using ComposeModel = std::uint64_t (*)(RE::BGSModelNode*, void*, void*, void*, const FinalLayer*);
	using Driver = std::uint64_t (*)(RE::BGSModelNode*, void*, void*, void*, ComposeModel);
	using Attach = bool (*)(Driver);
	inline constexpr char kAttach[] = "OSF_AttachLocomotionV1";

	// The shared hook owner accepts the same x64 views and returns a C++ bool.
	// Only the owner exports this symbol. Locomotion exposes registration on the bus.
	using Register = bool (__cdecl *)(OSFPreComposeCallbackV1, OSFPostComposeCallbackV1, void*);
	inline constexpr char kRegister[] = "OSF_RegisterComposeV1";
	static_assert(sizeof(OSFPreComposeV1) == 56 && offsetof(OSFPreComposeV1, locals) == 48);
	static_assert(sizeof(OSFPostComposeV1) == 56 && offsetof(OSFPostComposeV1, world) == 40);

	std::uint8_t __cdecl RegisterCallbacks(OSFPreComposeCallbackV1 pre, OSFPostComposeCallbackV1 post,
		void* userData) noexcept;

	class Callbacks
	{
	public:
		using ErrorHandler = void (*)(std::size_t index, const char* phase) noexcept;
		Callbacks() = default;
		explicit Callbacks(ErrorHandler onError) : m_onError(onError) {}

	private:
		struct Entry
		{
			OSFPreComposeCallbackV1 pre;
			OSFPostComposeCallbackV1 post;
			void* context;
		};
		template <class Callback, class View>
		void Invoke(std::size_t index, const char* phase, Callback callback, const View& view) const noexcept
		{
			if (!callback) return;
			try {
				callback(&view, m_entries[index].context);
			} catch (...) {
				if (m_onError) m_onError(index, phase);
			}
		}

		const ErrorHandler m_onError{};
		std::array<Entry, 32> m_entries{};
		std::mutex m_registration;
		std::atomic<std::size_t> m_count{};
		std::atomic<std::uint64_t> m_nextId{};

	public:
		bool Register(OSFPreComposeCallbackV1 pre, OSFPostComposeCallbackV1 post, void* context)
		{
			if (!pre && !post) return false;
			std::lock_guard lock(m_registration);
			const auto count = m_count.load(std::memory_order_relaxed);
			for (std::size_t i = 0; i < count; ++i) {
				const auto& e = m_entries[i];
				if (e.pre == pre && e.post == post && e.context == context) return true;
			}
			if (count == m_entries.size()) return false;
			m_entries[count] = { pre, post, context };
			m_count.store(count + 1, std::memory_order_release);
			return true;
		}

		bool Listening() const { return m_count.load(std::memory_order_acquire) != 0; }

		// Entries never move or change. Read the published count once so a
		// registration during an update starts with the next complete pair.
		template <class Model, class Native>
		std::uint64_t Compose(Model* model, const void* player, const void* root,
			const FinalLayer* layer, Native native)
		{
			if (layer) {
				layer->dispatch(layer->context);
				player = layer->player;
			}
			const auto count = player ? m_count.load(std::memory_order_acquire) : 0;
			const auto* rig = count && model ? model->rig : nullptr;
			if (!rig || !rig->local || !rig->local->data || !model->rigBoneCount) {
				if (layer && layer->inspect) layer->inspect(layer->inspector);
				return native();
			}

			const auto bones = model->rigBoneCount;
			auto* locals = reinterpret_cast<float*>(rig->local->data);
			const auto id = m_nextId.fetch_add(1, std::memory_order_relaxed) + 1;
			const OSFPreComposeV1 pre{ sizeof(pre), bones, id, player, model,
				static_cast<const float*>(root), rig->parents, locals };
			for (std::size_t i = 0; i < count; ++i) {
				Invoke(i, "pre", m_entries[i].pre, pre);
			}

			if (layer && layer->inspect) layer->inspect(layer->inspector);
			const auto result = native();

			// A replaced rig closes the pair with null views.
			const bool same = model->rig == rig && model->rigBoneCount == bones && rig->local &&
				reinterpret_cast<float*>(rig->local->data) == locals;
			const auto* world = same && rig->world ? reinterpret_cast<const float*>(rig->world->data) : nullptr;
			const OSFPostComposeV1 post{ sizeof(post), same ? bones : 0u, id,
				player, model, same ? locals : nullptr, world, result };
			for (std::size_t i = 0; i < count; ++i) {
				Invoke(i, "post", m_entries[i].post, post);
			}
			return result;
		}
	};
}
