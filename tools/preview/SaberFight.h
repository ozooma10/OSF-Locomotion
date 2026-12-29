#pragma once

// All arena styles share combo timing, the dummies and blade contact.

#include "SaberMoves.h"

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

namespace OSF::Locomotion::Offline
{
	struct Dummy
	{
		Vec2  home{};
		Vec2  at{};
		Vec2  speed{};
		Vec2  push{};               // From where it would stand without the blows.
		Vec2  pushTo{};
		float sinceHitSec = 1e3f;
		float blowHeading = 0.0f;   // Which way the latest blow went.
	};

	class SaberFight
	{
	public:
		static constexpr std::size_t kDummies = 5;
		static constexpr float       kBladeM = 0.80f;       // Along +Z of the saber's joint.
		static constexpr float       kBodyRadiusM = 0.25f;  // Of a dummy, for the blade.
		static constexpr float       kApartM = 0.70f;       // How close the middles of two bodies get.
		static constexpr std::size_t kNone = ~std::size_t{ 0 };

		// Contact is possible from three frames before a hit to five after it.
		static constexpr float kReachFromSec = -3.0f / Strike::kFps, kReachToSec = 5.0f / Strike::kFps;

		// A light attack that enters its windup late and lets go early.
		struct Cut
		{
			static constexpr float kHeldSec = 0.45f;  // After the hit.

			std::size_t light = 0;
			float       fromSec = 0.0f;
			float       blendSec = 0.0f;
		};

		struct Input
		{
			double nowSec = 0.0;
			float  dt = 0.0f;
			bool   light = false;        // The buttons, as held.
			bool   heavy = false;
			bool   mayStrike = false;
			Vec2   velocity{};
			float  heading = 0.0f;
			bool   sprinting = false;
			bool   dummiesMove = false;
			bool   dummiesGiveWay = false;
			float  pace = 1.0f;          // Of a light attack until it lands.
			std::function<Cut()> pick{}; // For a light attack that starts now, else they come in their order.
		};

		// The slashes that show, the latest one last.
		struct Layer
		{
			const Strike* strike = nullptr;
			float         sec = 0.0f;
			float         blendSec = 0.0f;
			float         leaveSec = 0.0f;
			float         weight = 0.0f;
			bool          leaving = false;

			[[nodiscard]] float Share() const noexcept { return Math::Smoothstep(0.0f, 1.0f, weight); }
		};

		explicit SaberFight(const SaberMoves& moves);

		// Before the body moves: moves the dummies, takes the presses and goes on with the slash.
		void Update(const Input& in);
		// When the pose is on screen: tests the blade and what the game would count from where the body stands now.
		void Land(const Math::PoseJoint& saberInWorld, Vec2 at, float heading);

		// The slash in progress, until it ends or the next one starts.
		[[nodiscard]] const Strike* Current() const noexcept { return m_strike; }
		[[nodiscard]] float Sec() const noexcept { return m_swing.sec; }
		[[nodiscard]] float SecToHit() const noexcept { return (m_strike->hitSec - m_swing.sec) / m_pace; }
		[[nodiscard]] bool Started() const noexcept { return m_started; }
		[[nodiscard]] const std::vector<Layer>& Layers() const noexcept { return m_layers; }

		[[nodiscard]] const std::array<Dummy, kDummies>& Dummies() const noexcept { return m_dummies; }
		[[nodiscard]] std::span<const Strike> Lights() const noexcept { return m_moves.Strikes().first(m_moves.ComboLength()); }
		// Light attacks so far in the chain that a press would go on with.
		[[nodiscard]] std::size_t ChainLength() const noexcept { return m_nextLight; }
		// The light slash that a press would start now.
		[[nodiscard]] const Strike& Next() const noexcept { return m_moves.Strikes()[m_nextLight]; }
		[[nodiscard]] bool HasTouched(std::size_t dummy) const noexcept { return (m_swing.touched & (1u << dummy)) != 0; }
		// Which dummies a blade reached for the first time in its slash, and which the game would count, a bit for each.
		[[nodiscard]] std::uint32_t Touched() const noexcept { return m_touchedNow; }
		[[nodiscard]] std::uint32_t Counted() const noexcept { return m_countedNow; }

		// Between the part of a blade at the height of a body and that body. Below 0 it passes through.
		[[nodiscard]] static float Gap(const Strike::Blade& blade, Vec2 body) noexcept;

		// Keep the player inside the training ring and clear of the dummies.
		[[nodiscard]] Vec2 KeepApart(Vec2 at) const noexcept;

	private:
		void MoveDummies(const Input& in);
		void Start(const Strike& strike);
		void Start(const Cut& cut);
		void Start(const Strike& strike, float fromSec, float blendSec, float leaveSec);
		// A slash can start before the blade of the one before it is past its last chance to touch.
		struct Swing
		{
			const Strike* strike = nullptr;
			float         sec = 0.0f;
			std::uint32_t touched = 0;
			bool          counted = false;
		};
		void Count(Swing& swing, Vec2 at, float heading);
		void Sweep(Swing& swing, const Math::PoseJoint& before, Vec2 at);
		void Hit(const Strike& strike, std::size_t dummy, Vec2 from);

		const SaberMoves&           m_moves;
		std::array<Dummy, kDummies> m_dummies{};
		std::vector<Layer>          m_layers;
		const Strike*               m_strike = nullptr;
		bool                        m_started = false;
		float                       m_nextSec = 0.0f;   // From here on another slash may follow.
		float                       m_endSec = 0.0f;
		float                       m_pace = 1.0f;
		std::size_t                 m_nextLight = 0;    // Of the combo.
		double                      m_comboUntilSec = 0.0;
		double                      m_lightAtSec = -1.0;
		double                      m_heavyAtSec = -1.0;
		double                      m_sprintedAtSec = -1.0;
		bool                        m_lightHeld = false;
		bool                        m_heavyHeld = false;
		bool                        m_giveWay = false;
		float                       m_round = 0.0f;     // How far out the dummies walk their circles.
		Swing                       m_swing{};
		Swing                       m_swingBefore{};
		std::uint32_t               m_touchedNow = 0;
		std::uint32_t               m_countedNow = 0;
		Math::PoseJoint             m_saber{};
		bool                        m_hasSaber = false;
	};
}
