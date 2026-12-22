#pragma once

// First-person body prototype. The engine keeps composing the third-person rig in
// first person but leaves it culled and unanimated (OSF RE gameplay.first_person_head_hide),
// so the locomotion driver supplies the pose and this file makes the result presentable.

#include "Animation/BodyPlacement.h"
#include "BuildConfig.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace RE { class BGSModelNode; }

namespace OSF::Locomotion::Animation::FirstPersonBody
{
	// Main thread. Shows the body only while the driver animates it in first person.
	void SyncVisibility() noexcept;

	// Compose thread, once per driver update.
	void ReportDriver(bool active, bool airborne) noexcept;

	// Hides the head, arms and held weapon and fits the body under the camera for one compose call. Starfield
	// draws its own first-person arms. Compose only reads locals, so they are restored afterwards. Does nothing
	// outside first person.
	class ComposeEdits
	{
	public:
		ComposeEdits(RE::BGSModelNode* model, const float* root) noexcept;
		~ComposeEdits();
		ComposeEdits(const ComposeEdits&) = delete;
		ComposeEdits& operator=(const ComposeEdits&) = delete;

	private:
		struct Edit
		{
			float* slot = nullptr;
			float  original = 0.0f;
		};

		void Set(float& slot, float value) noexcept;
		void Move(std::uint16_t bone, const RigMath::Transform& parent, const RigMath::Vec3& offset) noexcept;
		void Turn(std::uint16_t bone, const RigMath::Transform& parent, const std::array<float, 4>& turn) noexcept;

		RE::BGSModelNode*    m_model = nullptr;  // Null when nothing was edited.
		float*               m_locals = nullptr;
		std::array<Edit, 20> m_edits{};  // Five scales, two bone positions, one rotation.
		std::size_t          m_editCount = 0;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		RigMath::Vec3        m_root{};
		BodyPlacement::Pose  m_pose{};  // Before the edits.
		BodyPlacement::Edit  m_edit{};
#endif
	};
}
