#pragma once

// The saber arena compares light attacks with different amounts of control over the turn and the last step.
// All styles use the same full-body travel for power attacks.

#include "SaberAim.h"

#include "Movement/SmoothMover.h"

#include <array>
#include <cstdint>
#include <optional>

namespace OSF::Locomotion::Offline
{
	// Mutually exclusive input flags. Zero retains the original camera-facing comparison.
	enum SaberStyle : std::uint32_t
	{
		kSteered = 2048,  // Assisted
		kFreeform = 4096,
		kAdaptive = 8192,
		kDynamic = 16384,
		kDuelist = 32768,
		kInGame = 65536,  // The plugin's own SaberAssist. Unlike the others it has nothing of its own.
	};

	// The smoothest way to a place at a set moment, without acceleration left there.
	struct Path
	{
		struct State
		{
			Vec2 at, velocity, acceleration;
		};

		State from{};
		Vec2  to{};
		Vec2  velocity{};  // At the end, and from then on.
		float sec = 0.0f;

		[[nodiscard]] State After(float passed) const noexcept;
	};

	class SaberStep
	{
	public:
		struct Body
		{
			Vec2  at{};
			Vec2  velocity{};
			float heading = 0.0f;
		};

		struct Hands
		{
			float dt = 0.0f;
			Vec2  stick{};            // Into the world.
			float cameraYaw = 0.0f;
			float runMps = 0.0f;      // Of a stick this far out.
			bool  inAir = false;
			SaberStyle style{};
		};

		struct Drive
		{
			std::optional<Vec2>  velocity; // Full control of travel for Assisted and powers only.
			std::optional<float> heading;  // Else it is up to the stick, or to the camera while blocking.
			Vec2                 offset{}; // A small adjustment without adding momentum to the mover.
		};

		SaberStep(const SaberFight& fight, const Movement::SmoothMover::Config& mover)
			: m_fight(fight)
			, m_mover(mover)
		{}

		[[nodiscard]] Drive Move(const Hands& hands);
		// The stick that Move() went by.
		[[nodiscard]] Vec2 Stick() const noexcept { return m_stick; }
		// After the body moved: whom the slash that starts or the next one is for.
		void Choose(const Body& body, const Hands& hands);

		// The dummy that the slash in progress is steered at, or -1.
		[[nodiscard]] int Target() const noexcept { return m_target; }
		// A slash that began into the air found somebody in this frame.
		[[nodiscard]] bool Finds() const noexcept { return m_finds; }
		// The slash is struck from the ground, at the end of WayAhead. Else the run goes on under it.
		[[nodiscard]] bool Plants() const noexcept { return m_plants; }
		[[nodiscard]] const Path& WayAhead() const noexcept { return m_path; }
		// Where the stick alone would bring the body.
		[[nodiscard]] Path Onward(float sec) const;
		// The same moment by moment and around the dummies. `dt` is how long the frame at hand takes.
		[[nodiscard]] Forecast Foresee(Vec2 stick, float runMps, float dt) const;
		// Where the player faces when the slash lands.
		[[nodiscard]] float FacingAtHit() const noexcept { return m_facing; }
		[[nodiscard]] float TorsoYaw() const noexcept { return m_twist; }

	private:
		enum class Reach
		{
			kNone,
			kRun,   // Too close or too fast for a step, but the run itself brings the blade there.
			kStep,
		};

		// Where the stick alone would bring the body.
		struct Way
		{
			Vec2                 at{};      // At the hit.
			Vec2                 velocity{};
			std::array<Vec2, 15> points{};  // Until a little after it.
			std::size_t          count = 0;
		};
		struct Ghost
		{
			Vec2                  at{};
			Movement::SmoothMover mover;
		};

		static constexpr float kPushed = 0.25f;
		[[nodiscard]] bool Pushed() const noexcept { return m_stick.Length() > kPushed; }
		void TrackStick(const Hands& hands);
		void CarryCut(float left, float turn, float aim, float dt);
		void Adapt(const Strike& strike, const Hands& hands, float turn);
		[[nodiscard]] Drive Guide(const Strike& strike, float dt);
		[[nodiscard]] Vec2 Around(Vec2 stick) const;
		[[nodiscard]] Vec2 Run(Movement::SmoothMover& mover, Vec2 stick, float dt) const;
		[[nodiscard]] Way  WayOfStick(Ghost ghost, float left) const;
		[[nodiscard]] float Past(Vec2 enemy, const Way& way) const;
		[[nodiscard]] Path  PathTo(Vec2 goal, Vec2 velocity, float left) const;
		[[nodiscard]] Path  PathPast(Vec2 enemy, const Way& way, float past, float stopM, float carryMps, float left) const;
		[[nodiscard]] Reach ReachOf(const Strike& strike, std::size_t dummy, const Way& way, float left, float angle, Path& path, float& carryMps) const;
		void  Attempt(const Strike& strike);
		void  TurnTo(const Strike& strike, float facing);
		void  Haunt();
		[[nodiscard]] Path::State Step(const Strike& strike, float left, float dt);
		[[nodiscard]] Path::State Fly(const Strike& strike, float before, float dt);
		[[nodiscard]] Vec2 KeepOff(Vec2 velocity, float dt) const;
		[[nodiscard]] float Turn(const Strike& strike, Vec2 at, float dt);

		const SaberFight&                    m_fight;
		const Movement::SmoothMover::Config& m_mover;

		Vec2                  m_ownStick{};      // As the player holds it.
		Vec2                  m_stick{};
		float                 m_runMps = 0.0f;
		float                 m_stickTurnRadS = 0.0f;
		bool                  m_stickJumped = false;
		float                 m_sinceSlashSec = 1e3f;

		Path::State           m_body{};          // As it left the latest frame.
		bool                  m_drives = false;  // Moved it there.
		float                 m_heading = 0.0f;
		float                 m_twist = 0.0f;  // Clockwise upper-body turn relative to the moving legs.
		float                 m_stepLeftM = 0.0f; // Dynamic's remaining allowance for this cut.
		Movement::SmoothMover m_run;
		std::optional<Ghost>  m_ghost;           // The body as the stick alone would have moved it since the slash began,
		Vec2                  m_began{};         // from here.
		float                 m_nearestM = 1e3f; // How close that came to the target.

		Vec2                  m_points{ 0.0f, 1.0f };  // Toward whom the player means: the stick, or the camera once it turned
		float                 m_lookedYaw = 0.0f;      // away from where it looked then.
		int                   m_choice = -1;     // Of the next slash.
		int                   m_target = -1;     // Of this one.
		bool                  m_finds = false;
		Vec2                  m_enemy{};         // Where the target stands, or stood when the blade met it.
		bool                  m_steps = false;   // The path moves the body until the hit.
		bool                  m_plants = false;
		Path                  m_path{};
		float                 m_carryMps = 0.0f; // Speed left at the hit, if a stop there would come too soon.
		float                 m_facing = 0.0f;
		float                 m_owedRad = 0.0f;  // Of the turn, when it began.
		float                 m_turnFromSec = 0.0f;
		float                 m_turnSec = 0.3f;
		float                 m_topMps = 0.0f;
		float                 m_holdM = 0.0f;    // How near the stick may push into the target after the hit.
		Vec2                  m_takeoffMps{};    // Heavy moves: the speed they began with
		float                 m_flight = 1.0f;   // and the share of the clip's travel.
	};
}
