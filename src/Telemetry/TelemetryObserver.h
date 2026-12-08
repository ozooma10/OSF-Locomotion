#pragma once

namespace OSF::Locomotion::Telemetry
{
	class TelemetryObserver
	{
	public:
		static TelemetryObserver& GetSingleton();

		void SetRawLayoutSupport(bool a_supported) noexcept;
		bool InstallHook();
		bool HookInstalled() const noexcept;

		void ToggleRecording();
		void StopAndFlush(const char* a_reason);
		bool IsRecording() const noexcept;

		// Updates/clears the lock-free cached player BGSModelNode* once per frame on the main thread
		// so parallel BGSModelNode::Update worker threads never contend on player->loadedData.LockRead().
		void RefreshPlayerModelCache() noexcept;
		void InvalidatePlayerModelCache() noexcept;

	private:
		TelemetryObserver() = default;
	};
}
