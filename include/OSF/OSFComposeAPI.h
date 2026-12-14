#ifndef OSF_COMPOSE_API_V1_H
#define OSF_COMPOSE_API_V1_H

#include <cstdint>

// Resolve OSF_RegisterComposeV1 in either DLL after plugin startup.
namespace OSF::API
{
	inline constexpr char kRegisterComposeV1[] = "OSF_RegisterComposeV1";

	// One invocation per third-person player model update, possibly multiple per
	// frame, including vanilla playback. All pointers are borrowed for this call.
	// Buffers contain boneCount NiTransforms of 16 floats each (padded rows,
	// translation at 12..14, uniform scale at 15). Parent indices and root may
	// be null. Recheck model identity and joint mapping after skeleton changes.
	struct PreComposeV1
	{
		std::uint32_t size;
		std::uint32_t boneCount;
		std::uint64_t composeId;
		const void* player;
		const void* modelNode;
		const float* root;
		const std::uint16_t* parents;
		float* locals;  // Final blended/contact-adjusted pose. Write only joints you own.
	};

	struct PostComposeV1
	{
		std::uint32_t size;
		std::uint32_t boneCount;
		std::uint64_t composeId;
		const void* player;
		const void* modelNode;
		const float* locals;
		const float* world;  // Read before contact restoration. Null if unavailable.
		std::uint64_t result;  // Unmodified return value from the chained update.
	};

	// Synchronous engine jobs, outside OSF graph locks. Do not block, throw,
	// re-enter the engine or retain pose pointers. Keep code and userData alive
	// for the process lifetime. Both phases run in registration order.
	// Supply at least one callback. Identical registrations succeed without duplication.
	using PreComposeCallbackV1 = void (__cdecl *)(const PreComposeV1*, void*);
	using PostComposeCallbackV1 = void (__cdecl *)(const PostComposeV1*, void*);
	using RegisterComposeV1 = bool (__cdecl *)(PreComposeCallbackV1 pre, PostComposeCallbackV1 post, void* userData);

	static_assert(sizeof(PreComposeV1) == 56 && sizeof(PostComposeV1) == 56);
}
#endif
