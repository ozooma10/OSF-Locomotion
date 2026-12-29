#pragma once

// Steers a light lightsaber cut. It picks the enemy that the player means, turns the body to them and takes the last
// step, so that the blade meets them when the clip strikes. The game still chooses the cut and decides what it hits.

#include "Math/Vec2.h"
#include "Movement/SaberSwing.h"
#include "Movement/SmoothMover.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>

namespace OSF::Locomotion::Movement
{
	// The smoothest way to a place at a set moment, without acceleration left there.
	struct StepPath
	{
		struct State
		{
			Math::Vec2 at, velocity, acceleration;
		};

		State      from{};
		Math::Vec2 to{};
		Math::Vec2 velocity{};  // At the end, and from then on.
		float      sec = 0.0f;

		[[nodiscard]] State After(float passed) const noexcept;
	};

	class SaberAssist
	{
	public:
		static constexpr std::size_t kMostEnemies = 8;
		static constexpr float       kSeesM = 4.0f;  // Nobody further away matters.

		struct Enemy
		{
			std::uint32_t id = 0;
			Math::Vec2    at{};
			Math::Vec2    velocity{};
		};

		struct Input
		{
			float                  dt = 0.0f;
			Math::Vec2             at{};        // Of the capsule.
			Math::Vec2             velocity{};  // As last commanded.
			float                  heading = 0.0f;
			Math::Vec2             stick{};     // Into the world.
			float                  cameraYaw = 0.0f;
			float                  runMps = 0.0f;  // Of a stick this far out.
			std::span<const Enemy> enemies{};
		};

		struct Drive
		{
			Math::Vec2 velocity{};
			float      heading = 0.0f;  // At the end of the tick.
			bool       walks = false;   // The feet follow the velocity. Else they come to a stand.
		};

		// The body faces an enemy and steps any way from there. The strafe legs do the same for a body that faces the camera,
		// so they get its heading as the camera and this as the stick.
		struct Legs
		{
			Math::Vec2 stick{};
			bool       walk = false;
		};
		[[nodiscard]] static Legs LegsFor(Math::Vec2 velocity, float heading, bool walks) noexcept;

		// How the game left the player when the blade struck, for the detailed log.
		struct Hit
		{
			std::int32_t  code = 0;
			std::uint32_t target = 0;   // 0 without one. The rest is about them.
			float         meters = 0.0f;
			float         stopM = 0.0f;   // What the cut wants.
			float         offRad = 0.0f;  // The turn that was still missing.
			float         takenSec = 0.0f;   // Into the cut, when it chose them.
			float         turnedRad = 0.0f;  // Since then.
			float         heldSec = 0.0f;    // Of that, how long the game left the body where it was.
		};

		// How much a cut takes over.
		struct Feel
		{
			float pullM = 1.6f;                    // A step leads at most this far from where the stick alone would. 0 leaves the way to the stick.
			float turnRadS = 14.0f;                // How fast the body comes round.
			float aimRad = Math::kPi;              // Enemies further off the stick or the camera are not meant.
			float twistRad = Math::kPi;            // How far off its way a running body may face. Further is a run backward.
			float triesM = 0.6f;                   // The step toward somebody well out of reach.
			float facesM = 0.0f;                   // Who is out of reach but no further away than this is still faced.
			bool  byCamera = false;                // The camera says who is meant, also on the run, and the body faces it without an enemy.
		};
		void Tune(const Feel& feel) noexcept { m_feel = feel; }

		// The cut began `sec` ago.
		void Start(const SaberCut& cut, float sec) noexcept;
		void Stop() noexcept;
		void Reset() noexcept { *this = SaberAssist{ m_feel }; }

		// Each movement tick, also between cuts. Returns nothing when the player moves by themselves.
		[[nodiscard]] std::optional<Drive> Step(const Input& in, const SmoothMover::Config& mover);

		[[nodiscard]] std::optional<Hit> TakeHit() noexcept { return std::exchange(m_hit, std::nullopt); }
		[[nodiscard]] bool          Active() const noexcept { return m_cut != nullptr; }
		[[nodiscard]] std::uint32_t Target() const noexcept { return m_target; }  // 0 without one.
		// The body comes to a stand at the end of WayAhead, where it faces this way.
		[[nodiscard]] bool            Plants() const noexcept { return m_plants; }
		[[nodiscard]] const StepPath& WayAhead() const noexcept { return m_path; }
		[[nodiscard]] float           FacingAtHit() const noexcept { return m_facing; }

		SaberAssist() = default;

	private:
		explicit SaberAssist(const Feel& feel) noexcept : m_feel(feel) {}

		using Vec2 = Math::Vec2;

		enum class Reach
		{
			kNone,
			kRun,   // Too close or too fast for a step, but the run itself brings the blade there.
			kStep,
		};

		// Where the stick alone would bring the body.
		struct Way
		{
			Vec2                 at{};  // At the hit.
			Vec2                 velocity{};
			std::array<Vec2, 15> points{};  // Until a little after it.
			std::size_t          count = 0;
		};
		struct Ghost
		{
			Vec2        at{};
			SmoothMover mover{};
		};
		// The capsule follows the commands a tick or two later, so it is compared with where it should have been lately.
		struct Trail
		{
			struct Point
			{
				Vec2  meant{}, real{};
				float sec = 0.0f;
			};
			std::array<Point, 16> points{};
			std::size_t           count = 0;
			float                 sec = 0.0f;
		};

		[[nodiscard]] static SmoothMover::Config InFight(SmoothMover::Config mover) noexcept;

		[[nodiscard]] bool Pushed() const noexcept;
		void               TrackStick(const Input& in);
		[[nodiscard]] Vec2 Around(Vec2 stick, std::span<const Enemy> enemies) const;
		void               FollowCapsule(const Input& in);
		void               Choose(const Input& in);
		void               Attempt(const Input& in);
		void               TurnTo(float facing);
		void               Haunt();
		[[nodiscard]] Vec2 Run(SmoothMover& mover, Vec2 stick, float dt) const;
		[[nodiscard]] Way  WayOfStick(Ghost ghost, float left) const;
		[[nodiscard]] float    Past(Vec2 enemy, const Way& way) const;
		[[nodiscard]] StepPath PathTo(Vec2 goal, Vec2 velocity, float left) const;
		[[nodiscard]] StepPath PathPast(Vec2 enemy, const Way& way, float past, float stopM, float carryMps, float left) const;
		[[nodiscard]] Reach    ReachOf(Vec2 enemy, const Way& way, float left, float angle, StepPath& path, float& carryMps, float& shortM) const;
		[[nodiscard]] StepPath::State TakeStep(float left, float dt);
		[[nodiscard]] Vec2  KeepOff(Vec2 velocity, const Enemy& enemy, float dt) const;
		[[nodiscard]] float Turn(const StepPath::State& to, float dt);

		Feel                m_feel{};
		SmoothMover::Config m_mover{};
		float               m_cameraYaw = 0.0f;

		Vec2  m_ownStick{};  // As the player holds it.
		Vec2  m_stick{};
		float m_runMps = 0.0f;
		float m_stickTurnRadS = 0.0f;
		bool  m_stickJumped = false;

		const SaberCut* m_cut = nullptr;
		float           m_sec = 0.0f;  // Since it began.
		bool            m_starts = false;
		std::optional<Hit> m_hit{};
		float           m_restSec = 0.0f;  // Since the last one ended.

		StepPath::State      m_body{};
		float                m_heading = 0.0f;
		Trail                m_trail{};
		SmoothMover          m_run{};
		std::optional<Ghost> m_ghost{};         // The body as the stick alone would have moved it since the cut began,
		Vec2                 m_began{};         // from here.
		float                m_nearestM = 1e3f; // How close that came to the target.

		bool                 m_looked = false;
		Vec2                 m_pointsTo{ 0.0f, 1.0f };  // Toward whom the player means: the stick, or the camera once it
		float                m_lookedYaw = 0.0f;        // turned away from where it looked then.
		std::uint32_t        m_choice = 0;              // Whom the player last meant.
		std::uint32_t        m_target = 0;              // Whom this cut is for.
		Vec2                 m_enemy{};                 // Where they stand, or stood when the blade met them.
		bool                 m_steps = false;           // The path moves the body until the hit.
		bool                 m_plants = false;          // It ends there. Else the run goes on under the cut.
		StepPath             m_path{};
		float                m_carryMps = 0.0f;  // Speed left at the hit, if a stop there would come too soon.
		float                m_shortM = 0.0f;    // The step ends this much before the distance of the cut.
		float                m_facing = 0.0f;
		float                m_owedRad = 0.0f;  // Of the turn, when it began.
		float                m_takenSec = 0.0f; // These three are only for the log.
		float                m_turnedRad = 0.0f;
		float                m_heldSec = 0.0f;
		float                m_askedRad = 0.0f; // In the tick before.
		float                m_turnFromSec = 0.0f;
		float                m_turnSec = 0.3f;
		float                m_topMps = 0.0f;
		float                m_holdM = 0.0f;  // How near the stick may push into the target after the hit.
	};
}
