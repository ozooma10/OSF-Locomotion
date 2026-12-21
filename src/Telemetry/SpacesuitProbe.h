#pragma once

#include <cstdint>

namespace RE
{
	class BGSModelNode;
	class BSFadeNode;
}

namespace OSF::Locomotion::Telemetry
{
	// Inspects visible 3D leaf geometry under the player root to detect a visibly
	// rendered spacesuit (respecting Starfield's "Hide Spacesuit in Settlements").
	[[nodiscard]] bool ProbeVisibleSpacesuit(
		const RE::BSFadeNode*   rootNode,
		const RE::BGSModelNode* modelNode,
		std::uint64_t           nowNs) noexcept;

	void InvalidateSpacesuitProbe() noexcept;
}
