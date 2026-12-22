#include "Telemetry/SpacesuitProbe.h"

#include "BuildConfig.h"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <string_view>

namespace OSF::Locomotion::Telemetry
{
	namespace
	{
		struct SpacesuitProbeCache
		{
			std::mutex                           lock;
			std::atomic<const RE::BSFadeNode*>   fastRoot{ nullptr };
			std::atomic<const RE::BGSModelNode*> fastModel{ nullptr };
			std::atomic<std::uint32_t>           fastRigNodes{ 0 };
			std::atomic<std::uint16_t>           fastRootChildren{ 0 };
			std::atomic<std::uint64_t>           fastNextProbeNs{ 0 };
			std::atomic_bool                     fastValid{ false };
			std::atomic_bool                     fastWearing{ false };
			const RE::BSFadeNode*                rootNode = nullptr;
			const RE::BGSModelNode*              modelNode = nullptr;
			std::uint32_t                        rigNodeCount = 0;
			std::uint16_t                        rootChildCount = 0;
			std::uint64_t                        lastProbeNs = 0;
			bool                                 hasResult = false;
			bool                                 wearingSpacesuit = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			std::uint32_t                        logCount = 0;
			std::string                          lastMatchedName;
#endif
		};

		SpacesuitProbeCache g_spacesuitProbe;

		constexpr std::uint64_t kPeriodicRefreshNs = 2'000'000'000ull;

		constexpr std::uint32_t LetterMask(std::string_view text) noexcept
		{
			std::uint32_t mask = 0u;
			for (char c : text) {
				if (c >= 'a' && c <= 'z') {
					mask |= 1u << static_cast<unsigned>(c - 'a');
				}
			}
			return mask;
		}

		struct SpacesuitToken
		{
			std::string_view text;
			std::uint32_t    mask;
		};

		constexpr SpacesuitToken kTokens[] = {
			{ "spacesuit",       LetterMask("spacesuit") },
			{ "space_suit",      LetterMask("space_suit") },
			{ "starborn",        LetterMask("starborn") },
			{ "boostpack",       LetterMask("boostpack") },
			{ "jetpack",         LetterMask("jetpack") },
			{ "backpack",        LetterMask("backpack") },
			{ "exosuit",         LetterMask("exosuit") },
			{ "mechsuit",        LetterMask("mechsuit") },
			{ "pauldron",        LetterMask("pauldron") },
			{ "suit_body",       LetterMask("suit_body") },
			{ "suitbody",        LetterMask("suitbody") },
			{ "mantis_body",     LetterMask("mantis_body") },
			{ "mark1_body",      LetterMask("mark1_body") },
			{ "pirateset",       LetterMask("pirateset") },
			{ "ucmarine",        LetterMask("ucmarine") },
			{ "ssminer",         LetterMask("ssminer") },
			{ "monster_costume", LetterMask("monster_costume") },
		};

		bool NameIndicatesVisibleSpacesuit(std::string_view name) noexcept
		{
			// Shortest spacesuit token is 7 chars ("exosuit", "jetpack", "ssminer").
			if (name.size() < 7u) {
				return false;
			}
			char lower[128];
			const std::size_t n = std::min(name.size(), sizeof(lower) - 1);
			std::uint32_t presentMask = 0u;
			for (std::size_t i = 0; i < n; ++i) {
				char c = name[i];
				if (c >= 'A' && c <= 'Z') {
					c = static_cast<char>(c - 'A' + 'a');
				}
				lower[i] = c;
				if (c >= 'a' && c <= 'z') {
					presentMask |= 1u << static_cast<unsigned>(c - 'a');
				}
			}
			lower[n] = '\0';
			const std::string_view sv(lower, n);

			for (const auto& tok : kTokens) {
				if ((presentMask & tok.mask) == tok.mask && sv.find(tok.text) != std::string_view::npos) {
					return true;
				}
			}
			return false;
		}
	}

	bool ProbeVisibleSpacesuit(
		const RE::BSFadeNode*   rootNode,
		const RE::BGSModelNode* modelNode,
		std::uint64_t           nowNs) noexcept
	{
		if (!rootNode || !modelNode) {
			return false;
		}
		const std::uint32_t rigNodes = modelNode->nodes.size();
		const std::uint16_t rootChildren = rootNode->childrenSize;
		if (g_spacesuitProbe.fastValid.load(std::memory_order_acquire) &&
			g_spacesuitProbe.fastRoot.load(std::memory_order_relaxed) == rootNode &&
			g_spacesuitProbe.fastModel.load(std::memory_order_relaxed) == modelNode &&
			g_spacesuitProbe.fastRootChildren.load(std::memory_order_relaxed) == rootChildren &&
			nowNs < g_spacesuitProbe.fastNextProbeNs.load(std::memory_order_relaxed)) {
			return g_spacesuitProbe.fastWearing.load(std::memory_order_relaxed);
		}

		std::scoped_lock l{ g_spacesuitProbe.lock };
		const bool structuralChange =
			!g_spacesuitProbe.hasResult ||
			g_spacesuitProbe.rootNode != rootNode ||
			g_spacesuitProbe.modelNode != modelNode ||
			g_spacesuitProbe.rootChildCount != rootChildren;
		const bool periodicDue = (nowNs >= g_spacesuitProbe.lastProbeNs + kPeriodicRefreshNs);
		if (!structuralChange && !periodicDue) {
			return g_spacesuitProbe.wearingSpacesuit;
		}

		bool detected = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::string matchedName;
		const char* matchedSrc = "-";
		std::string sampleChildren;
		std::uint32_t sampleCount = 0;
#endif

		const auto inspectNodeChildren = [&](const RE::NiNode* node, int depth, auto& self) -> void {
			if (!node || !node->children) return;
			if (node->childrenSize > node->childrenMaxSize || node->childrenSize > 512u) return;

			const std::uint16_t limit = std::min<std::uint16_t>(node->childrenSize, 128u);
			for (std::uint16_t i = 0; i < limit; ++i) {
				auto* child = node->children[i];
				if (!child) continue;
				// Bit 0 of NiAVObject::flags = kAppCulled (hidden mesh).
				if ((child->flags & 1ull) != 0ull) continue;

				const auto* childNode = child->GetAsNiNode();
				const char* rawName = child->name.c_str();
				if (rawName && rawName[0] != '\0') {
#if OSF_LOCOMOTION_DEV_TELEMETRY
					if (depth == 0 && sampleCount < 14u) {
						if (!sampleChildren.empty()) sampleChildren += ", ";
						sampleChildren += rawName;
						++sampleCount;
					}
#endif
					// Match only visible leaf geometry (BSGeometry), never container NiNodes:
					// unequipping Starborn armor leaves an empty 'Starborn_Cape_Cloth' NiNode.
					if (!detected && !childNode && NameIndicatesVisibleSpacesuit(rawName)) {
						detected = true;
#if OSF_LOCOMOTION_DEV_TELEMETRY
						matchedName = rawName;
						matchedSrc = (depth == 0) ? "root" : "child";
#endif
					}
				}

				if (!detected && depth < 2 && childNode) {
					self(childNode, depth + 1, self);
				}
			}
		};
		inspectNodeChildren(rootNode, 0, inspectNodeChildren);

		// Do not scan BGSModelNode::nodes skeleton bones: the base human skeleton always
		// contains 'C_BackPack' even when unarmored.

#if OSF_LOCOMOTION_DEV_TELEMETRY
		const bool stateChanged =
			!g_spacesuitProbe.hasResult ||
			(detected != g_spacesuitProbe.wearingSpacesuit) ||
			(matchedName != g_spacesuitProbe.lastMatchedName);
#endif
		g_spacesuitProbe.rootNode = rootNode;
		g_spacesuitProbe.modelNode = modelNode;
		g_spacesuitProbe.rigNodeCount = rigNodes;
		g_spacesuitProbe.rootChildCount = rootChildren;
		g_spacesuitProbe.lastProbeNs = nowNs;
		g_spacesuitProbe.hasResult = true;
		g_spacesuitProbe.wearingSpacesuit = detected;
		g_spacesuitProbe.fastRoot.store(rootNode, std::memory_order_relaxed);
		g_spacesuitProbe.fastModel.store(modelNode, std::memory_order_relaxed);
		g_spacesuitProbe.fastRigNodes.store(rigNodes, std::memory_order_relaxed);
		g_spacesuitProbe.fastRootChildren.store(rootChildren, std::memory_order_relaxed);
		g_spacesuitProbe.fastNextProbeNs.store(nowNs + kPeriodicRefreshNs, std::memory_order_relaxed);
		g_spacesuitProbe.fastWearing.store(detected, std::memory_order_relaxed);
		g_spacesuitProbe.fastValid.store(true, std::memory_order_release);

#if OSF_LOCOMOTION_DEV_TELEMETRY
		if (stateChanged && g_spacesuitProbe.logCount < 256u) {
			++g_spacesuitProbe.logCount;
			g_spacesuitProbe.lastMatchedName = matchedName;
			REX::INFO("[Outfit] Visible spacesuit={} (src={}, hit='{}', rootChildren={}, rigNodes={}, sample=[{}])",
				detected ? "YES" : "NO",
				matchedSrc,
				matchedName.empty() ? "-" : matchedName,
				rootChildren,
				rigNodes,
				sampleChildren);
		}
#endif
		return detected;
	}

	void InvalidateSpacesuitProbe() noexcept
	{
		std::scoped_lock l{ g_spacesuitProbe.lock };
		g_spacesuitProbe.fastValid.store(false, std::memory_order_release);
		g_spacesuitProbe.rootNode = nullptr;
		g_spacesuitProbe.modelNode = nullptr;
		g_spacesuitProbe.hasResult = false;
		g_spacesuitProbe.wearingSpacesuit = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		g_spacesuitProbe.logCount = 0;
#endif
	}
}
