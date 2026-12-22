#pragma once

// First-person body prototype. The engine keeps composing the third-person rig in
// first person but leaves it culled and unanimated (OSF RE gameplay.first_person_head_hide),
// so the locomotion driver supplies the pose and this file makes the result presentable.

#include "Animation/BodyPlacement.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace RE { class BGSModelNode; }

namespace OSF::Locomotion::Animation::FirstPersonBody
{
	// Main thread. Shows the body only while the driver animates it in first person.
	void SyncVisibility() noexcept;

	// Compose thread, once per driver update.
	void ReportDriver(bool active, bool hideArms, bool airborne) noexcept;

	// Hides the head, arms and held weapon and moves the body behind the camera for one compose call.
	// Compose only reads locals, so they are restored afterwards. Does nothing outside first person.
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
		void Move(std::uint16_t bone, const BodyPlacement::Vec3& offset) noexcept;
		void PitchBack(std::uint16_t bone, float yawRad, float angleRad) noexcept;
		[[nodiscard]] const float* ParentWorld(std::uint16_t bone) const noexcept;

		RE::BGSModelNode*     m_model = nullptr;  // Null when nothing was edited.
		const float*          m_root = nullptr;
		float*                m_locals = nullptr;
		std::array<Edit, 20>  m_edits{};  // Head, arm and weapon scales, two bone positions, one rotation.
		std::size_t           m_editCount = 0;
		BodyPlacement::Offset m_offset{};
		float                 m_straightenRad = 0.0f;
		float                 m_deltaTime = 0.0f;
		bool                  m_hidArms = false;
	};
}
