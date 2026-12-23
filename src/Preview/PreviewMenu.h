#pragma once

// The body preview page: a live character beside the body and posture sliders.

namespace OSF::Locomotion::Preview::Menu
{
	// Settings lists the page as unavailable until this has run.
	void Register();

	// Closes Settings so the page can open in its place. False if there is no character to show.
	[[nodiscard]] bool LeaveSettings();
}
