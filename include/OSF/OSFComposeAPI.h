#ifndef OSF_COMPOSE_API_V1_H
#define OSF_COMPOSE_API_V1_H

#include <cstdint>

// Shared by OSF Animation and OSF Locomotion. Resolve OSF_RequestComposeAPI in
// either DLL after startup. Both return the SAME table when sharing the hook.
// Subscribe only once. Null means unavailable (including unsupported versions).
namespace OSF::API
{
	inline constexpr std::uint32_t kComposeVersion = 0x00010000;
	inline constexpr char kRequestComposeAPI[] = "OSF_RequestComposeAPI";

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

	using PreComposeCallbackV1 = void (__cdecl *)(const PreComposeV1*, void*);
	using PostComposeCallbackV1 = void (__cdecl *)(const PostComposeV1*, void*);

	// Synchronous engine jobs, outside OSF graph and registry locks. Do not block,
	// re-enter the engine, retain pointers, or register/unregister in callbacks.
	// Registrations survive loads. Lower priorities run first, ties use insertion
	// order in both phases. Either callback may be null. A zero token means failure.
	// Unregister outside compose and wait for true before freeing code/context.
	struct ComposeAPIv1
	{
		std::uint32_t size;
		std::uint32_t version;
		std::uint64_t (__cdecl *Register)(PreComposeCallbackV1, PostComposeCallbackV1, void* context, std::int32_t priority);
		bool (__cdecl *Unregister)(std::uint64_t token);
	};
	using RequestComposeAPI = const ComposeAPIv1* (__cdecl *)(std::uint32_t version);

	static_assert(sizeof(PreComposeV1) == 56 && sizeof(PostComposeV1) == 56);
	static_assert(sizeof(ComposeAPIv1) == 24);
}
#endif
