#pragma once

// Duelist light attacks. At the press every slash is tried against where the player and the dummies will be, and the one that
// gets there with the least turn of the body and the least detour of the blade is played.

#include "SaberFight.h"

#include <array>

namespace OSF::Locomotion::Offline
{
	// Where the stick alone brings the player over the next moments.
	struct Forecast
	{
		static constexpr float       kStepSec = 1.0f / 60.0f;
		static constexpr std::size_t kSteps = 40;

		std::array<Vec2, kSteps> at{};
	};

	class SaberAim
	{
	public:
		struct Look
		{
			float    dt = 0.0f;
			Forecast way{};
			Vec2     stick{};  // Into the world.
			Vec2     velocity{};
			float    heading = 0.0f;
			float    cameraYaw = 0.0f;
			Point    hips{};   // On screen without the lean, from where the body stands.
		};

		explicit SaberAim(const SaberFight& fight)
			: m_fight(fight)
		{}

		// Every frame, so that the camera is known when a slash starts.
		void Watch(float cameraYaw, float dt) noexcept;
		// The light attack for a press now, with the blade on screen from the body.
		[[nodiscard]] SaberFight::Cut Pick(const Look& look, const Strike::Blade& shown);
		// Turns the chest toward the encounter as it comes closer, and back once it is over.
		void Follow(const Look& look);
		void Release() noexcept;
		// Straightens up at once, while nobody sees it.
		void Rest() noexcept;

		[[nodiscard]] int Target() const noexcept { return m_target; }
		// Of the chest, clockwise from where the body faces.
		[[nodiscard]] float Yaw() const noexcept { return m_yaw; }
		// Of the hips over the feet, to the right and ahead.
		[[nodiscard]] Vec2 Lean() const noexcept { return m_lean; }
		// This frame's part of a short step to a target that the run nearly reaches.
		[[nodiscard]] Vec2 StepBy() const noexcept { return m_stepBy; }

		// The body turns to where the player looks, and keeps up with a camera that goes around somebody.
		[[nodiscard]] float Turned(const Look& look) const noexcept { return Turned(look.heading, look.cameraYaw, look.dt); }

	private:
		struct Solution
		{
			float yaw = 0.0f;  // Of the chest.
			float missM = 0.0f;
			float cost = 0.0f;
		};
		struct Encounter
		{
			const Strike* strike = nullptr;
			std::size_t   dummy = 0;
			float         toHitSec = 0.0f;
		};
		// Heading by step of the forecast.
		using Headings = std::array<float, Forecast::kSteps>;

		// The way to a dummy as the body will see it.
		[[nodiscard]] Vec2 From(const Look& look, const Headings& headings, std::size_t dummy, float sec) const noexcept;
		[[nodiscard]] Solution Solve(const Look& look, const Headings& headings, const Encounter& encounter) const;
		[[nodiscard]] float Turned(float heading, float cameraYaw, float dt) const noexcept;
		[[nodiscard]] Headings TurnsAhead(const Look& look) const noexcept;
		// `way` leads to the target from the body.
		void StepTo(const Look& look, Vec2 way, float shortM);

		const SaberFight& m_fight;
		std::size_t       m_last = SaberFight::kNone;  // Light attack.
		int               m_target = -1;
		float             m_yaw = 0.0f;
		float             m_cameraYaw = 0.0f;
		float             m_cameraRadS = 0.0f;
		Vec2              m_pressed{};       // The stick at the press, from the camera.
		float             m_stepLeftM = 0.0f;
		Vec2              m_stepBy{};
		Vec2              m_lean{};
	};
}
