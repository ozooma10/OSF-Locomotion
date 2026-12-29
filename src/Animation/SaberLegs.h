#pragma once

// The legs under a steered cut. When a cut starts, a small plan says which foot lands where and when: at most two
// footfalls before the hit, so that the front foot stands just before the blade lands, and at most two after it, back into
// the stance. From then on every frame follows from the time. No clips are involved, only the stance itself.

#include "Animation/ArmClearance.h"
#include "Animation/TerrainFootFilter.h"
#include "Animation/TwoBoneLegIK.h"
#include "Math/Vec2.h"
#include "Movement/StepPath.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace OSF::Locomotion::Animation
{
	class SaberLegs
	{
	public:
		using Pose = std::vector<Math::PoseJoint>;
		using Quat = std::array<float, 4>;
		using Vec2 = Math::Vec2;
		using Vec3 = RigMath::Vec3;
		using Path = Movement::StepPath;

		// `rest` is the bind pose of the rig, `stance` the pose that the legs come back to.
		SaberLegs(std::span<const Math::PoseJoint> rest, std::span<const std::int16_t> parents, const LegChainIndices& left, const LegChainIndices& right,
			const ArmClearanceChainIndices& arms, const Pose& stance);

		// The ground under each foot. Without it, it is level at the height of the actor.
		void StandOn(const TerrainFootState& left, const TerrainFootState& right) noexcept { m_terrain = { left, right }; }
		// The pose on screen, whoever made it, and where the body stands.
		void Watch(const Pose& shown, Vec2 at, float heading, float dt);
		// The next pose does not follow from the ones before.
		void Forget() noexcept;
		// Two poses in a row show how the feet move.
		[[nodiscard]] bool Ready() const noexcept { return m_watched > 1; }

		// From the latest pose on screen into a cut. All times are from now. If no other cut follows from `nextSec` on, the
		// feet step back into the stance.
		void Start(const Path& path, float facing, float hitSec, float nextSec, float endSec);
		// From the latest pose on screen into a run, with one step that ends when the path does.
		void Leave(const Path& path);
		// The enemy or the stick moved: the steps that are not done yet go along.
		void Follow(Vec2 goal, float facing);
		// Places the hips and the legs. `upper` is the pose of the cut, for the direction of its chest.
		void Apply(Pose& pose, const Pose& upper, Vec2 at, float heading, float dt);
		void Release() noexcept { m_active = false; }
		// Any pose on this ground as it would be on level ground, for those who put it on the ground again. The ground has
		// moved the hips this far.
		void Level(Pose& pose, float sunkM) const;
		[[nodiscard]] float SunkM() const noexcept { return m_sinkM; }
		// For the legs of a clip: raises a foot that a blend pushed into the floor.
		void KeepOnFloor(Pose& pose) const;

		[[nodiscard]] bool Active() const noexcept { return m_active; }
		[[nodiscard]] bool Leaves() const noexcept { return m_active && m_leaves; }
		[[nodiscard]] float LeftSec() const noexcept { return m_end - m_now; }
		// Both feet stand again after the cut, or the step out of it has landed.
		[[nodiscard]] bool Done() const noexcept { return m_active && m_now >= m_end; }
		[[nodiscard]] bool Stands(std::size_t foot) const noexcept { return m_feet[foot].down; }
		// Something held the body back, and a foot stands where the leg cannot reach it.
		[[nodiscard]] bool Strained() const noexcept;
		// In the world. The ball of the foot as it was last placed.
		[[nodiscard]] Vec2 FootAt(std::size_t foot) const noexcept { return { m_feet[foot].ball.x, m_feet[foot].ball.y }; }

	private:
		struct Sample
		{
			float value = 0.0f, speed = 0.0f;
		};
		struct Key
		{
			float t = 0.0f, value = 0.0f, speed = 0.0f;
		};
		// One number over time, from what is shown now through a few keys.
		class Track
		{
		public:
			void Begin(float t, Sample from) { m_keys[0] = { t, from.value, from.speed }; m_count = 1; }
			void Add(float t, float value, float speed = 0.0f)
			{
				if (m_count < m_keys.size() && t > m_keys[m_count - 1].t + 1e-3f) m_keys[m_count++] = { t, value, speed };
			}
			[[nodiscard]] Sample At(float t) const noexcept;

		private:
			std::array<Key, 8> m_keys{};
			std::size_t        m_count = 0;
		};
		struct Hips
		{
			Track x, y, z, yaw, lean;
		};
		struct HipsNow
		{
			Sample x, y, z, yaw, lean;
		};

		enum class Kind
		{
			kLead,    // Ahead of the goal, on the heel.
			kGather,  // Comes along behind it.
			kSettle,  // Back into the stance.
		};
		struct Footfall
		{
			std::size_t foot = 0;
			Kind        kind = Kind::kLead;
			float       lift = 0.0f, land = 0.0f;
			Vec2        to{};
			float       yaw = 0.0f;
		};

		// In the world, above the ground under it. The ball is the joint of the toes.
		struct Foot
		{
			float side = 1.0f;
			Vec3  ball{}, speed{};
			float yaw = 0.0f, pitch = 0.0f;  // A raised heel is positive.
			float yawSpeed = 0.0f, pitchSpeed = 0.0f;
			Quat  extra{ 0, 0, 0, 1 };       // Of the first shown pose. It fades, as does the way the knee pointed.
			float kneeOff = 0.0f;
			bool  down = true;

			// While it stands.
			float stoodAt = 0.0f, stoodHeight = 0.0f, stoodPitch = 0.0f;
			bool  hasStoodPitch = false;
			float heelUp = 0.0f;             // At least this much until the hit.
			float turnedIn = 0.0f;           // As far from the hips as it already was.
			float strainedSec = 0.0f;        // For this long the leg has been too short.

			// In the air.
			bool     flies = false;
			Footfall step{};
			float    begin = 0.0f, fade = 0.2f, passes = 0.0f, rise = 0.0f, turn = 0.0f;
			Vec3     fromBall{};
			float    fromYaw = 0.0f, fromPitch = 0.0f, fromPitchSpeed = 0.0f, fromOut = 0.0f;
			float    out = 0.0f;             // From the hips to the side, before the limits.
			Vec2     fromBody{}, hangs{}, drift{}, detour{}, late{};
			float    toes = 1.0f;            // How flat they stay while the heel is up.
		};

		// Joints of a pose in the actor's space.
		struct Shown
		{
			Vec3                com{};
			Quat                hips{};
			std::array<Vec3, 2> ball{}, joint{}, ankle{};
			std::array<Quat, 2> foot{}, thigh{};
			Vec2                at{};
			float               heading = 0.0f;
		};
		struct Limb
		{
			LegChainIndices at{};
			Quat  footBind{}, toeBind{};
			float footYaw = 0.0f;            // Where the bind pose points it.
			Vec3  hinge{}, hingeOfCalf{};
		};

		[[nodiscard]] Shown Read(const Pose& pose) const;
		[[nodiscard]] Quat  Tilt(std::size_t foot, float height) const;
		[[nodiscard]] float Between() const noexcept;
		[[nodiscard]] float Sink(const Quat& hips, const Vec3& middle, const Pose& pose, Vec2 at, float heading) const;
		void Capture();
		void Begin(const Path& path, float facing);
		void LiftFlying();
		void PlanSteps(float speed, float travel, Vec2 along);
		void PlanHips(float travel, bool runs);
		void Add(const Footfall& step) { m_steps[m_stepCount++] = step; }
		[[nodiscard]] Footfall* Due(std::size_t foot);
		void Remove(const Footfall* step);

		[[nodiscard]] Vec2 BodyAt(float t) const noexcept { return m_path.After(t - m_from).at; }
		[[nodiscard]] Vec2 ByGoal(float across, float along) const noexcept { return m_path.to + Math::RightOf(m_facing) * across + Math::Ahead(m_facing) * along; }
		[[nodiscard]] float Along(Vec2 at) const noexcept { return Dot(at - m_path.to, Math::Ahead(m_facing)); }
		[[nodiscard]] float WhenAlong(float along) const;
		[[nodiscard]] float WhenNear(Vec2 spot) const;
		struct Landing { float sec; Vec2 at; };
		[[nodiscard]] Landing Natural(const Foot& foot, Vec2 along) const;

		void LiftOff(std::size_t foot, const Footfall& step, float yawSpeed);
		void TouchDown(std::size_t foot);
		void Swing(std::size_t foot, float t, Vec2 at, float heading, const Vec3& joint, float hipsYaw);
		[[nodiscard]] bool Stand(Foot& foot, float t, const Vec3& joint, float hipsYaw);  // Whether the leg reaches the ground.
		[[nodiscard]] Vec2  Hanging(const Foot& foot, Vec2 at, float heading) const noexcept;
		[[nodiscard]] float Roll(const Foot& foot, float share, float sec) const;
		struct Heel { float pitch; bool falls; };
		[[nodiscard]] Heel HeelRise(const Vec3& joint, const Foot& foot) const;
		[[nodiscard]] float Within(float distance, float easy) const noexcept;
		[[nodiscard]] Quat FootRotation(std::size_t foot, float yaw, float pitch) const;
		[[nodiscard]] Vec3 AnkleOf(const Vec3& ball, float yaw, float pitch) const;
		struct FootPose { Quat rotation; Vec3 ankle; };
		[[nodiscard]] FootPose Placed(std::size_t foot, float t) const;
		void FootAngles(std::size_t foot, const Quat& rotation, float& yaw, float& pitch) const;
		void Bend(Pose& pose, std::size_t leg, const Quat& hips, const Vec3& joint, const Vec3& ankle, const Quat& foot, const Vec3& knee, float kneeOff) const;
		[[nodiscard]] Vec3 KneeOf(const Shown& shown, std::size_t leg) const;

		// Of the rig.
		std::array<Limb, 2>      m_limbs{};
		std::vector<int>         m_spine;
		Quat                     m_comBind{}, m_chestBind{}, m_hipsBind{};
		float                    m_legM = 0.0f, m_ballBack = 0.0f, m_ballUp = 0.0f, m_floor = 0.0f;
		// Of the stance.
		Vec3                     m_stanceCom{};
		Quat                     m_stanceHips{};
		float                    m_stanceHipsYaw = 0.0f;
		std::array<Vec2, 2>      m_stanceBall{};
		std::array<float, 2>     m_stanceYaw{};

		std::array<TerrainFootState, 2> m_terrain{};
		std::array<float, 2>     m_groundZ{};    // Right under each foot, from the actor.
		float                    m_sinkM = 0.0f, m_sinkMps = 0.0f;  // Of the hips, with the ground.

		Shown                    m_shown{}, m_before{};
		float                    m_shownDt = 0.0f;
		int                      m_watched = 0;
		bool                     m_active = false;
		bool                     m_leaves = false;
		float                    m_now = 0.0f;   // Of the latest frame on screen.
		float                    m_from = 0.0f, m_hit = 0.0f, m_rest = 0.0f, m_end = 0.0f, m_land = 0.0f;
		Path                     m_path{};
		float                    m_facing = 0.0f;
		std::array<Foot, 2>      m_feet{};
		std::array<Footfall, 5>  m_steps{};
		std::size_t              m_stepCount = 0;
		int                      m_lead = -1;
		bool                     m_gathers = false;
		float                    m_gatherLand = 0.0f;
		std::size_t              m_front = 0;
		float                    m_frontAlong = 0.0f, m_rearAlong = 0.0f;
		Hips                     m_tracks{};
		HipsNow                  m_hips{};
		Quat                     m_extraHips{ 0, 0, 0, 1 };
		float                    m_extraSince = 0.0f;
	};
}
