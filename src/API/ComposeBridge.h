#pragma once

// Private, process-lifetime handshake between the two plugins. Vendored alongside
// OSFComposeAPI.h so neither project needs a sibling checkout or import library.
#include "OSFComposeAPI.h"

#include <atomic>
#include <utility>

namespace OSF::Compose
{
	// Synchronous stack-borrowed calls. Locomotion supplies the final Character
	// Bus stage for the verified player only. Animation can then stamp the scene
	// before that stage, while Locomotion keeps its outer telemetry scope.
	struct FinalLayer
	{
		void* player;
		void (__cdecl *dispatch)(void*);
		void* context;
		// Optional diagnostic read of the exact locals entering the native call.
		void (__cdecl *inspect)(void*){};
		void* inspector{};
	};

	struct Update
	{
		void* model;
		void* parent;
		void* data;
		void* output;
		void* context;
		std::uint64_t (__cdecl *compose)(void*, const FinalLayer*);
	};
	using Driver = void (__cdecl *)(const Update*);
	using Attach = const API::ComposeAPIv1* (__cdecl *)(Driver);
	inline constexpr char kAttach[] = "OSF_AttachLocomotionV1";
	static_assert(sizeof(FinalLayer) == 40 && sizeof(Update) == 48);

	class DriverSlot
	{
	public:
		bool AttachOnce(Driver driver) noexcept
		{
			Driver empty = nullptr;
			return driver && (_driver.compare_exchange_strong(empty, driver) || empty == driver);
		}
		Driver Get() const noexcept { return _driver.load(std::memory_order_acquire); }

	private:
		std::atomic<Driver> _driver{};
	};

	// The owner retains the original function. Even a skipped continuation or
	// a second call cannot suppress or repeat native composition.
	template <class ComposeModel>
	std::uint64_t Run(Driver driver, void* model, void* parent, void* data, void* output, ComposeModel composeModel)
	{
		if (!driver) return composeModel(nullptr);
		struct Invocation
		{
			ComposeModel& compose;
			bool called{};
			std::uint64_t result{};
		} call{ composeModel };

		const Update update{ model, parent, data, output, &call,
			[](void* context, const FinalLayer* finalLayer) -> std::uint64_t {
				auto& invocation = *static_cast<Invocation*>(context);
				if (!std::exchange(invocation.called, true)) {
					invocation.result = invocation.compose(finalLayer);
				}
				return invocation.result;
			} };
		driver(&update);
		return call.called ? call.result : composeModel(nullptr);
	}
}
