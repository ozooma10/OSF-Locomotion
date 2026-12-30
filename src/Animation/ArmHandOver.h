#pragma once

// Eases everything above the hips from one owner of the arms to the next: Starfield, our clips, or our clips with a
// weapon in hand. It runs after every correction to the arms but the reach for a wall, so it starts from exactly what is on
// screen and keeps the speed it had. The new pose stays live throughout.

#include "Matching/Inertializer.h"

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace OSF::Locomotion::Animation
{
	enum class ArmSource : std::uint8_t
	{
		kStarfield,
		kClip,
		kCarried,    // Our clips swing the weapon.
		kHeldRight,  // Our clips hold the right arm still, as WeaponCarry does.
		kHeldBoth,
	};

	struct ArmPlan
	{
		ArmSource source{};
		float     blendSec = 0.0f;  // To get there from another source.
	};

	struct ArmPlanInput
	{
		bool         lowerBodyOnly = false;
		bool         yielded = false;    // Starfield poses the arms of a full-body bank.
		bool         striking = false;   // Attacking, blocking, throwing, casting or using a prop.
		bool         busy = false;       // Also aiming and drawing.
		bool         holstering = false;
		bool         carriesWeapon = false;
		std::uint8_t heldStill = 0;      // PackEquipment::Category::ArmsHeldStill
	};

	[[nodiscard]] constexpr ArmPlan PlanArms(const ArmPlanInput& in) noexcept
	{
		constexpr float kStrikeSec = 0.12f;
		constexpr float kReadySec = 0.18f;
		constexpr float kEaseSec = 0.25f;  // Starfield takes 0.3 s to lower a weapon.

		if (in.lowerBodyOnly || in.yielded) {
			const bool ready = (in.lowerBodyOnly || in.busy) && !in.holstering;
			return { ArmSource::kStarfield, in.striking ? kStrikeSec : ready ? kReadySec : kEaseSec };
		}
		if (!in.carriesWeapon) return { ArmSource::kClip, kEaseSec };
		return { in.heldStill == 2u ? ArmSource::kHeldBoth : in.heldStill == 1u ? ArmSource::kHeldRight : ArmSource::kCarried, kEaseSec };
	}

	// Whether the arms leave the pose they had, even if they stay with this source. Our clips start anew in a new bank and
	// after a yield. Starfield's arms run on, and only a yield that began with ours on screen hands over to them.
	[[nodiscard]] constexpr bool ArmsJump(ArmSource source, bool newBank, bool released, bool ownArmsShown) noexcept
	{
		return source == ArmSource::kStarfield ? released && ownArmsShown : newBank || released;
	}

	class ArmHandOver
	{
	public:
		// The first hand-over can happen inside compose. Allocate at skeleton load.
		void BindSkeleton(std::size_t jointCount) { m_blend.Resize(jointCount); }

		// Shows the pose as it is from now on.
		void Stop() noexcept { m_blend.Reset(); }

		void Cut(ArmSource source) noexcept
		{
			m_source = source;
			Stop();
		}

		// Call before the pose on screen is overwritten. `restart` blends even to the same source, when its pose jumps. A plan
		// that is quicker than what is left, such as a punch while the guard comes up, hurries the arms along.
		// `history` holds the latest poses and may lack what was added to `shown` last. `joints` must outlive the blend.
		void SetSource(const ArmPlan& plan, bool restart, const std::vector<Math::PoseJoint>& shown,
			const Matching::PoseHistory& history, const Matching::PoseHistoryJoints& joints) noexcept
		{
			const bool changed = std::exchange(m_source, plan.source) != plan.source;
			if (!changed && !restart && plan.blendSec >= m_blend.RemainingSec()) return;
			Stop();
			// A jogging arm turns at up to 13 rad/s.
			m_blend.StartFrom(history, shown, plan.blendSec, { .maxRotVelRadPerSec = 14.0f }, &joints);
		}

		// `pose` comes from the source and leaves as it is shown.
		void Apply(std::vector<Math::PoseJoint>& pose, float deltaTime) noexcept
		{
			if (IsActive()) m_blend.Update(pose, deltaTime, pose, /*recordHistory=*/false);
		}

		[[nodiscard]] ArmSource Source() const noexcept { return m_source; }
		[[nodiscard]] bool Ours() const noexcept { return m_source != ArmSource::kStarfield; }
		[[nodiscard]] bool IsActive() const noexcept { return m_blend.IsActive(); }
		// What we show differs from Starfield's arms.
		[[nodiscard]] bool OnScreen() const noexcept { return Ours() || IsActive(); }

	private:
		Matching::Inertializer m_blend;
		ArmSource              m_source = ArmSource::kClip;
	};
}
