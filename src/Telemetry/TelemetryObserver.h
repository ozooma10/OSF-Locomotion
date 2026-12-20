#pragma once

namespace OSF::Locomotion::Telemetry::Observer
{
	void SetRawLayoutSupport(bool supported) noexcept;
	[[nodiscard]] bool InstallHook();

	void ToggleRecording();
	void StopAndFlush(const char* reason);
	bool IsRecording() noexcept;
#if OSF_LOCOMOTION_DEV_TELEMETRY
	bool IsCapturing() noexcept;
	void EnableHistory() noexcept;
	void SaveRecent() noexcept;
#endif

	// Updates/clears the lock-free cached player BGSModelNode* once per frame on the main thread
	// so parallel BGSModelNode::Update worker threads never contend on player->loadedData.LockRead().
	void RefreshPlayerModelCache() noexcept;
	void InvalidatePlayerModelCache() noexcept;
}
