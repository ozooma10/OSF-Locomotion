#pragma once

// Stands in for the pose Starfield gives an armed player. It picks among the game's own clips by stance, speed and
// direction and blends them in step. The clips come from a file that OSF Animation Tools writes from the installed
// game. Stances and actions blend with the times and curves of its animation graphs, and paces with about their time.
// Missing are starting and stopping clips, aiming up and down, firing, reloading and the arms of an unarmed player.

#include "Animation/TwoBoneLegIK.h"
#include "Math/LocomotionMath.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace OSF::Locomotion::Offline
{
	enum class WeaponGrip : std::uint32_t { kRifle, kPistol, kHeavy, kMelee, kFists };

	enum class WeaponStance : std::uint32_t { kRelaxed, kReady, kSighted, kSneak, kSneakSighted };

	struct StarfieldClip
	{
		enum class Kind : std::uint32_t { kIdle, kWalk, kJog, kRun, kSprint, kAir, kEquip, kUnequip, kRaise, kLower };

		WeaponStance  stance{};
		Kind          kind{};
		std::uint32_t frames = 0;
		std::uint32_t strides = 0;       // In one round of a loop that travels.
		float         directionCw = 0.0f;
		float         speedMps = 0.0f;
		float         phase = 0.0f;      // Of the stride on the first frame.
		std::size_t   firstPose = 0;

		[[nodiscard]] bool  Travels() const noexcept { return strides != 0; }
		[[nodiscard]] float DurationSec() const noexcept { return static_cast<float>(frames - 1) / kFps; }

		static constexpr float kFps = 30.0f;
	};

	// Local poses in the joint order of the packs. The weapon follows, and then where it has the right and left wrist.
	class StarfieldClips
	{
	public:
		[[nodiscard]] bool Load(const std::filesystem::path& path, const std::unordered_map<std::string, int>& joints, std::string& error);

		[[nodiscard]] WeaponGrip Grip() const noexcept { return m_grip; }
		[[nodiscard]] std::size_t JointCount() const noexcept { return m_joints; }
		[[nodiscard]] std::size_t WeaponJoint() const noexcept { return m_joints - 1 - m_arms.size(); }
		// The right arm from the chest to the wrist, then the left one.
		[[nodiscard]] const std::array<Animation::LegChainIndices, 2>& Arms() const noexcept { return m_arms; }
		[[nodiscard]] const std::vector<StarfieldClip>& Clips() const noexcept { return m_clips; }
		[[nodiscard]] const StarfieldClip* Find(WeaponStance stance, StarfieldClip::Kind kind) const noexcept;
		[[nodiscard]] const Math::PoseJoint* Pose(const StarfieldClip& clip, std::uint32_t frame) const noexcept
		{
			return m_poses.data() + clip.firstPose + frame * m_joints;
		}

	private:
		WeaponGrip                   m_grip{};
		std::size_t                  m_joints = 0;
		std::vector<StarfieldClip>   m_clips;
		std::vector<Math::PoseJoint> m_poses;
		std::array<Animation::LegChainIndices, 2> m_arms;
	};

	// A switch in the game's animation graphs. The share of a new input grows evenly and the others shrink to make room.
	template <class T, std::size_t kInputs>
	class GraphSwitch
	{
	public:
		void Update(T input, float blendSec, float dt) noexcept
		{
			if (std::exchange(m_input, input) != input) m_blendSec = blendSec;
			auto& share = m_shares[static_cast<std::size_t>(input)];
			const float others = 1.0f - share;
			share = std::min(1.0f, share + dt / m_blendSec);
			for (auto& other : m_shares) {
				if (&other != &share) other = others > 1e-5f ? other * (1.0f - share) / others : 0.0f;
			}
		}

		[[nodiscard]] T     Input() const noexcept { return m_input; }
		[[nodiscard]] float Share(T input) const noexcept { return m_shares[static_cast<std::size_t>(input)]; }
		[[nodiscard]] bool  Shows(T input) const noexcept { return Share(input) >= 1.0f; }

	private:
		std::array<float, kInputs> m_shares{ 1.0f };
		T                          m_input{};
		float                      m_blendSec = 1.0f;
	};

	class StarfieldPose
	{
	public:
		struct Input
		{
			float        dt = 0.0f;
			WeaponStance stance{};
			float        speedMps = 0.0f;     // What Starfield is told to travel at.
			float        directionCw = 0.0f;  // From where the body faces.
			bool         sprinting = false;
			bool         airborne = false;
		};

		// `bodyJoints` are the joints that keep to the legs while a weapon is drawn, put away, raised or lowered.
		StarfieldPose(const StarfieldClips& clips, std::vector<std::uint16_t> bodyJoints);

		// Play a clip once over the arms. Returns its length in seconds, or 0 without one.
		float Play(StarfieldClip::Kind kind, WeaponStance stance);
		// Blend out of such a clip before its end.
		void Cut(StarfieldClip::Kind kind) noexcept;
		void Update(const Input& in);

		// Without the weapon, which follows the chest.
		[[nodiscard]] const std::vector<Math::PoseJoint>& Joints() const noexcept { return m_pose; }
		[[nodiscard]] const Math::PoseJoint& Weapon() const noexcept { return m_weapon; }

	private:
		enum class Motion : std::uint32_t { kIdle, kTravel, kSprint, kAir };

		struct Action
		{
			const StarfieldClip* clip = nullptr;
			StarfieldClip::Kind  kind{};
			float                sec = 0.0f;
			float                share = 0.0f;
			bool                 cut = false;
		};

		void Choose(WeaponStance stance, Motion motion, float share);
		void Add(const StarfieldClip& clip, float frame, float weight);
		void Overlay(const Action& action);
		void HoldWeapon();

		const StarfieldClips&             m_clips;
		const std::vector<std::uint16_t>  m_bodyJoints;
		GraphSwitch<WeaponStance, 5>      m_stances;
		GraphSwitch<Motion, 4>            m_motions;
		std::vector<float>                m_weights;  // Of every clip.
		std::vector<Math::PoseJoint>      m_sum;
		std::vector<Math::PoseJoint>      m_pose;
		Math::PoseJoint                   m_weapon{};
		std::vector<Action>               m_actions;  // The latest one last.
		float                             m_speedMps = 0.0f;
		float                             m_speedRate = 0.0f;
		float                             m_directionCw = 0.0f;
		float                             m_turnRate = 0.0f;
		double                            m_strides = 0.0;
		double                            m_timeSec = 0.0;
	};
}
