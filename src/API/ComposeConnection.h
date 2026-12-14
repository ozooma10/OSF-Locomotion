#pragma once

#include "API/ComposeRegistry.h"

namespace OSF::Locomotion
{
	// Chosen once during startup. Only the owner patches the vtable. A known
	// owner refusing an attachment must never trigger a second installation.
	enum class ComposeMode { Unavailable, Shared, Standalone, LegacyChain };

	class ComposeConnection
	{
	public:
		template <class Install>
		ComposeMode Connect(bool animationPresent, Compose::Attach attach, Compose::Driver driver, Install install)
		{
			if (attach) {
				const auto* host = attach(driver);
				if (!host || host->version != OSF::API::kComposeVersion ||
					host->size < sizeof(OSF::API::ComposeAPIv1) || !host->Register || !host->Unregister) {
					return ComposeMode::Unavailable;
				}
				_api.store(host, std::memory_order_release);
				return ComposeMode::Shared;
			}
			if (!install()) return ComposeMode::Unavailable;
			// Older Animation can still stamp after us. Preserve the legacy chain
			// without advertising a final-pose guarantee it cannot provide.
			if (animationPresent) return ComposeMode::LegacyChain;
			_api.store(Compose::LocalAPI(OSF::API::kComposeVersion), std::memory_order_release);
			return ComposeMode::Standalone;
		}

		const OSF::API::ComposeAPIv1* Request(std::uint32_t version) const noexcept
		{
			return version == OSF::API::kComposeVersion ? _api.load(std::memory_order_acquire) : nullptr;
		}

	private:
		std::atomic<const OSF::API::ComposeAPIv1*> _api{};
	};
}
