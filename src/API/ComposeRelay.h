#pragma once

#include "API/ComposeCallbacks.h"

#include <optional>
#include <utility>

namespace OSF::Compose
{
	// Carries a pose that is already stamped through another plugin's hook to the
	// compose owner below it. The whole chain runs synchronously on one thread.
	class Relay
	{
		struct Pending
		{
			const RE::BGSModelNode* model{};
			const FinalLayer* layer{};
		};
		inline static thread_local Pending t_pending{};

	public:
		// Restores the outer model afterward in case the chain composes another
		// model or a hook in between never reaches the owner.
		template <class Next>
		static std::uint64_t Forward(const RE::BGSModelNode* model, const FinalLayer* layer, Next next)
		{
			const auto outer = std::exchange(t_pending, { model, layer });
			const auto result = next();
			t_pending = outer;
			return result;
		}

		// Empty when nothing above drove this model, so the caller must.
		// A rejected model is relayed with a null layer.
		[[nodiscard]] static std::optional<const FinalLayer*> Take(const RE::BGSModelNode* model) noexcept
		{
			if (!model || t_pending.model != model) return std::nullopt;
			return std::exchange(t_pending, {}).layer;
		}
	};
}
