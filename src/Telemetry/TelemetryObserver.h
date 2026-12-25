#pragma once

#include "BuildConfig.h"

namespace OSF::Locomotion::Telemetry::Observer
{
	// At plugin load. Passes through until GameplayReady. Leaves the hook to Animation if that shares its own.
	[[nodiscard]] bool InstallHook();
	// At kPostLoad, when Animation has its hook in whatever the load order.
	void JoinAnimation();
	[[nodiscard]] bool IsHooked() noexcept;

	// Moves the pose write above SFHeels once its model hook is in place. Main thread only.
	void JoinPoseLayers();

	void ToggleRecording();
	void StopAndFlush(const char* reason);
	bool IsRecording() noexcept;
#if OSF_LOCOMOTION_DEV_TELEMETRY
	bool IsCapturing() noexcept;
	void EnableHistory() noexcept;
	void SaveRecent() noexcept;
#endif
	[[nodiscard]] bool HasCachedPlayerModel() noexcept;

	// Updates/clears the lock-free cached player BGSModelNode* once per frame on the main thread
	// so parallel BGSModelNode::Update worker threads never contend on player->loadedData.LockRead().
	void RefreshPlayerModelCache() noexcept;
	void InvalidatePlayerModelCache() noexcept;
}
