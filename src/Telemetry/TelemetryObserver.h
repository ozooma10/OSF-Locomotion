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

	private:
		TelemetryObserver() = default;
	};
}
