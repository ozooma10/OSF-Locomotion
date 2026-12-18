#pragma once

namespace OSF::Locomotion::Telemetry::Observer
{
	void SetRawLayoutSupport(bool supported) noexcept;
	[[nodiscard]] bool InstallHook();
	bool HookInstalled() noexcept;

	void ToggleRecording();
	void StopAndFlush(const char* reason);
	bool IsRecording() noexcept;

	// Updates/clears the lock-free cached player BGSModelNode* once per frame on the main thread
	// so parallel BGSModelNode::Update worker threads never contend on player->loadedData.LockRead().
	void RefreshPlayerModelCache() noexcept;
	void InvalidatePlayerModelCache() noexcept;
}
