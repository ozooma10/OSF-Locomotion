#pragma once

#include "Animation/AirborneController.h"
#include "Animation/ResolvedBank.h"
#include "Animation/SlideController.h"
#include "Matching/FootChange.h"
#include "Matching/SprintCurve.h"

#include <algorithm>
#include <utility>

namespace OSF::Locomotion::Animation
{
	struct LocomotionBank
	{
		bool                     loaded = false;
		std::int32_t             standIdle = -1;
		std::int32_t             crouchIdle = -1;
		AirborneController       airborne;
		SlideController          slide;
		Matching::FootChange     footChange;
		Matching::SprintCurve    sprintCurve;
		bool                     hasGroundSelectors = false;
		std::int32_t             standToCrouchClip = -1;
		std::int32_t             crouchToStandClip = -1;
		float                    standIdleHipsActorRef[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
		float                    crouchIdleHipsActorRef[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
		bool                     hasIdleHipsRef = false;

		[[nodiscard]] const ResolvedBank& Base() const noexcept { return m_base; }
		[[nodiscard]] const ResolvedBank& Motion() const noexcept { return m_variant ? *m_variant : m_base; }

		void BindBase(BankKind kind, Matching::MotionDatabase&& db, ClipLibrary&& clips)
		{
			m_base.BindBase(kind, std::move(db), std::move(clips));
			m_variant = nullptr;
			airborne.Configure(m_base.Database());
			BindGroundSelectors();
			standToCrouchClip = crouchToStandClip = -1;
			const auto& bound = m_base.Database().clips;
			for (std::size_t i = 0; i < bound.size(); ++i) {
				if (!bound[i].isStanceTransition) continue;
				(bound[i].isCrouch ? standToCrouchClip : crouchToStandClip) = static_cast<std::int32_t>(i);
			}
		}

		// Base slots keep their roles across variants. Entry frames and steering
		// tracks depend on the chosen provider, including the first one at startup.
		bool SelectVariant(const ResolvedBank* next) noexcept
		{
			if (m_variant == next) return false;
			m_variant = next;
			BindGroundSelectors();
			return true;
		}

	private:
		void BindGroundSelectors() noexcept
		{
			const auto& db = Motion().Database();
			hasGroundSelectors = std::ranges::any_of(db.clips, &Matching::ClipEntry::RequiresGroundSelector);
			footChange.Configure(db);
			sprintCurve.Bind(db);
			slide.Configure(db);
		}

		ResolvedBank m_base;
		const ResolvedBank* m_variant = nullptr;  // Owned by the driver's pack collection.
	};
}
