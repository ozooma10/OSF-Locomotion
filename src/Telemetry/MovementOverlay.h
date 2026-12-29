#pragma once

#include "BuildConfig.h"

#if OSF_LOCOMOTION_VISUALS
#include "Animation/LocomotionDriver.h"
#include "Telemetry/MovementView.h"

namespace OSF::Locomotion::Telemetry::MovementView
{
	// Called under the driver lock, once per advancing player compose.
	void Capture(const Animation::LocomotionDriver::Impl& driver, const Animation::FrameContext& raw,
		const Animation::DriverStatus& status, const Matching::QueryFeatures& query,
		const Matching::ClipEntry* clip, const char* yieldReason) noexcept;
	void Reset() noexcept;

	// Owned by UI::PerformInputProcessing, after forwarding the original queue.
	void Cycle();
	void ShowPlaying();  // Unless another view is open. Any thread.
	void Freeze();
	void Update(bool menuBlocked);
	bool DrawHud(Mode mode, const Snapshot* snapshot);
}
#endif
