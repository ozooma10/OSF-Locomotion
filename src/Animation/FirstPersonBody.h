#pragma once

// First-person body prototype. The engine keeps composing the third-person rig in
// first person but leaves it culled and unanimated (OSF RE gameplay.first_person_head_hide),
// so the locomotion driver supplies the pose and this file makes the result presentable.

#include <cstdint>

namespace RE { class BGSModelNode; }

namespace OSF::Locomotion::Animation::FirstPersonBody
{
	// Main thread. Shows the body only while the driver animates it in first person.
	void SyncVisibility() noexcept;

	// Compose thread, once per driver update.
	void ReportDriver(bool active, bool hideArms, bool airborne) noexcept;

	// Hides the head and arms and moves the body behind the camera for one compose call.
	// Compose only reads locals, so they are restored afterwards. Does nothing outside first person.
	class ComposeEdits
	{
	public:
		ComposeEdits(RE::BGSModelNode* model, const float* root) noexcept;
		~ComposeEdits();
		ComposeEdits(const ComposeEdits&) = delete;
		ComposeEdits& operator=(const ComposeEdits&) = delete;

	private:
		RE::BGSModelNode* m_model = nullptr;  // Null when nothing was edited.
		const float*      m_root = nullptr;
		float*            m_locals = nullptr;
		float             m_comTranslation[3]{};
		float             m_headScale = 1.0f;
		float             m_armScales[2]{ 1.0f, 1.0f };
		float             m_shift[3]{};
		bool              m_hidArms = false;
	};
}
