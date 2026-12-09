#pragma once

// Optional runtime integration with OSF Settings (OSFSettings.dll).
// Zero hard dependency: when OSF Settings is not installed, OSF Locomotion uses
// `SFSE/Plugins/OSF Locomotion.ini` and built-in defaults seamlessly.

namespace OSF::Locomotion::Config::SettingsBridge
{
	// Connects to OSFSettings.dll (if loaded), subscribes to `osf.locomotion`,
	// and applies saved settings into RuntimeConfig + FootstepAudioBridge.
	bool Install();
}
