#include "StarfieldPose.h"

#include "Math/JointMath.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <numbers>

namespace OSF::Locomotion::Offline
{
	namespace
	{
		using Kind = StarfieldClip::Kind;

		// The blend times in the game's own graphs for an armed player.
		constexpr float kStanceSec = 0.30f;
		constexpr float kSightedSec = 0.25f;  // Depends on the weapon. Most have this.
		constexpr float kSetOffSec = 0.50f;   // Also to stop.
		constexpr float kSprintSec = 0.20f;
		constexpr float kActionInSec = 0.10f;
		constexpr float kUnequipInSec = 0.30f;
		constexpr float kActionOutSec = 0.30f;
		// Paces and directions take 0.3 s there.
		constexpr float kPaceHalfLifeSec = 0.08f;

		constexpr bool IsSighted(WeaponStance stance) noexcept { return stance == WeaponStance::kSighted || stance == WeaponStance::kSneakSighted; }
		constexpr float Eased(float share) noexcept { return share * share * (3.0f - 2.0f * share); }

		constexpr float kFullTurn = 2.0f * std::numbers::pi_v<float>;

		static_assert(sizeof(Math::PoseJoint) == 7 * sizeof(float));

		class Reader
		{
		public:
			explicit Reader(std::vector<char> bytes) : m_bytes(std::move(bytes)) {}

			template <class T>
			[[nodiscard]] bool Read(T* into, std::size_t count)
			{
				const auto size = sizeof(T) * count;
				if (m_bytes.size() - m_at < size) return false;
				std::memcpy(into, m_bytes.data() + m_at, size);
				m_at += size;
				return true;
			}

			[[nodiscard]] bool AtEnd() const noexcept { return m_at == m_bytes.size(); }

		private:
			std::vector<char> m_bytes;
			std::size_t       m_at = 0;
		};
	}

	bool StarfieldClips::Load(const std::filesystem::path& path, const std::unordered_map<std::string, int>& joints, std::string& error)
	{
		error = "unusable weapon poses in " + path.string();
		std::ifstream file(path, std::ios::binary);
		Reader in({ std::istreambuf_iterator<char>(file), {} });
		char magic[4]{};
		std::uint32_t header[4]{};  // Version, grip, joints and clips.
		if (!in.Read(magic, 4) || std::memcmp(magic, "OSFW", 4) != 0 || !in.Read(header, 4) || header[0] != 1 ||
			header[1] > static_cast<std::uint32_t>(WeaponGrip::kFists) || header[2] != joints.size() + 1 || header[3] == 0 || header[3] > 1000) {
			return false;
		}
		m_grip = static_cast<WeaponGrip>(header[1]);
		const std::size_t stored = header[2];
		m_joints = stored + m_arms.size();
		for (std::size_t i = 0; i < stored; ++i) {
			std::uint8_t length = 0;
			if (!in.Read(&length, 1)) return false;
			std::string name(length, '\0');
			if (!in.Read(name.data(), length)) return false;
			const auto found = joints.find(Math::ToLower(name));
			if (i + 1 < stored && (found == joints.end() || found->second != static_cast<int>(i))) return false;
		}
		for (std::size_t i = 0; i < m_arms.size(); ++i) {
			const auto joint = [&](const char* name) {
				const auto found = joints.find((i == 0 ? "r_" : "l_") + std::string(name));
				return found == joints.end() ? -1 : found->second;
			};
			const auto chest = joints.find("c_chest");
			m_arms[i] = { .com = chest == joints.end() ? -1 : chest->second, .hips = joint("clavicle"), .thigh = joint("biceps"),
				.calf = joint("forearm"), .foot = joint("wrist") };
			if (!m_arms[i].Valid()) return false;
		}
		std::size_t poses = 0;
		m_clips.resize(header[3]);
		for (auto& clip : m_clips) {
			std::uint32_t stance = 0, kind = 0;
			if (!in.Read(&stance, 1) || !in.Read(&kind, 1) || !in.Read(&clip.frames, 1) || !in.Read(&clip.strides, 1) ||
				!in.Read(&clip.directionCw, 1) || !in.Read(&clip.speedMps, 1) || !in.Read(&clip.phase, 1) ||
				stance > static_cast<std::uint32_t>(WeaponStance::kSneakSighted) || kind > static_cast<std::uint32_t>(Kind::kLower) ||
				clip.frames < 2 || clip.frames > 10'000 || (clip.Travels() && !(clip.speedMps > 0.0f))) {
				return false;
			}
			clip.stance = static_cast<WeaponStance>(stance);
			clip.kind = static_cast<Kind>(kind);
			clip.firstPose = poses;
			poses += clip.frames * m_joints;
		}
		m_poses.resize(poses);
		for (auto pose = m_poses.begin(); pose != m_poses.end(); pose += static_cast<std::ptrdiff_t>(m_joints)) {
			if (!in.Read(&*pose, stored)) return false;
			for (std::size_t i = 0; i < m_arms.size(); ++i) {
				Math::PoseJoint wrist;
				for (const int joint : { m_arms[i].hips, m_arms[i].thigh, m_arms[i].calf, m_arms[i].foot }) wrist = Compose(wrist, pose[joint]);
				pose[static_cast<std::ptrdiff_t>(stored + i)] = Relative(pose[static_cast<std::ptrdiff_t>(stored - 1)], wrist);
			}
		}
		if (!in.AtEnd() || !Find(WeaponStance::kReady, Kind::kIdle)) return false;
		error.clear();
		return true;
	}

	const StarfieldClip* StarfieldClips::Find(WeaponStance stance, Kind kind) const noexcept
	{
		const auto it = std::ranges::find_if(m_clips, [&](const auto& clip) { return clip.stance == stance && clip.kind == kind; });
		return it == m_clips.end() ? nullptr : &*it;
	}

	StarfieldPose::StarfieldPose(const StarfieldClips& clips, std::vector<std::uint16_t> bodyJoints)
		: m_clips(clips)
		, m_bodyJoints(std::move(bodyJoints))
		, m_weights(clips.Clips().size())
		, m_sum(clips.JointCount())
		, m_pose(clips.WeaponJoint())
	{}

	float StarfieldPose::Play(Kind kind, WeaponStance stance)
	{
		const auto* clip = m_clips.Find(stance, kind);
		if (!clip) return 0.0f;
		m_actions.push_back({ .clip = clip, .kind = kind });
		return clip->DurationSec();
	}

	void StarfieldPose::Cut(Kind kind) noexcept
	{
		for (auto& action : m_actions) {
			if (action.kind == kind) action.cut = true;
		}
	}

	// Adds `share` to the clips that this stance and motion show.
	void StarfieldPose::Choose(WeaponStance stance, Motion motion, float share)
	{
		const auto& clips = m_clips.Clips();
		const auto want = [&](const StarfieldClip* clip, float weight) {
			if (clip) m_weights[static_cast<std::size_t>(clip - clips.data())] += share * weight;
			return clip != nullptr;
		};
		if (motion == Motion::kAir && (want(m_clips.Find(stance, Kind::kAir), 1.0f) || want(m_clips.Find(WeaponStance::kReady, Kind::kAir), 1.0f))) return;
		if (motion == Motion::kSprint && want(m_clips.Find(WeaponStance::kRelaxed, Kind::kSprint), 1.0f)) return;
		const auto* idle = m_clips.Find(stance, Kind::kIdle);
		if (!idle) idle = m_clips.Find(WeaponStance::kReady, Kind::kIdle);
		if (motion == Motion::kIdle) {
			want(idle, 1.0f);
			return;
		}

		// The two clips of one pace on either side of the direction.
		struct Pace
		{
			const StarfieldClip* before = nullptr;
			const StarfieldClip* after = nullptr;
			float                share = 0.0f;  // Of `after`.
			float                speedMps = 0.0f;
		};
		const auto around = [&](Kind kind) {
			Pace pace;
			float ahead = kFullTurn, behind = kFullTurn;
			for (const auto& clip : clips) {
				if (clip.stance != stance || clip.kind != kind) continue;
				const float away = Math::Wrap2Pi(clip.directionCw - m_directionCw);
				const float back = away > 0.0f ? kFullTurn - away : 0.0f;
				if (away < ahead) ahead = away, pace.after = &clip;
				if (back < behind) behind = back, pace.before = &clip;
			}
			if (!pace.before) return pace;
			if (ahead + behind > 0.0f) pace.share = behind / (ahead + behind);
			pace.speedMps = std::lerp(pace.before->speedMps, pace.after->speedMps, pace.share);
			return pace;
		};
		const auto travel = [&](const Pace& pace, float weight) {
			want(pace.before, weight * (1.0f - pace.share));
			want(pace.after, weight * pace.share);
		};
		Pace slower;
		for (const auto kind : { Kind::kWalk, Kind::kJog, Kind::kRun }) {
			const auto pace = around(kind);
			if (!pace.before || pace.speedMps <= slower.speedMps) continue;
			if (m_speedMps < pace.speedMps) {
				const float faster = std::max(0.0f, m_speedMps - slower.speedMps) / (pace.speedMps - slower.speedMps);
				travel(pace, faster);
				if (slower.before) travel(slower, 1.0f - faster);
				else want(idle, 1.0f - faster);
				return;
			}
			slower = pace;
		}
		if (slower.before) travel(slower, 1.0f);
		else want(idle, 1.0f);
	}

	void StarfieldPose::Add(const StarfieldClip& clip, float frame, float weight)
	{
		const auto first = std::min(static_cast<std::uint32_t>(frame), clip.frames - 1);
		const auto* from = m_clips.Pose(clip, first);
		const auto* to = m_clips.Pose(clip, std::min(first + 1, clip.frames - 1));
		const float share = frame - static_cast<float>(first);
		for (std::size_t i = 0; i < m_sum.size(); ++i) {
			auto& sum = m_sum[i];
			for (int axis = 0; axis < 3; ++axis) sum.pos[axis] += weight * std::lerp(from[i].pos[axis], to[i].pos[axis], share);
			float rot[4];
			Math::QuatSlerp(from[i].rot, to[i].rot, share, rot);
			const float dot = rot[0] * sum.rot[0] + rot[1] * sum.rot[1] + rot[2] * sum.rot[2] + rot[3] * sum.rot[3];
			for (int axis = 0; axis < 4; ++axis) sum.rot[axis] += (dot < 0.0f ? -weight : weight) * rot[axis];
		}
	}

	void StarfieldPose::Overlay(const Action& action)
	{
		const float weight = Eased(action.share);
		const auto& clip = *action.clip;
		const float frame = std::min(action.sec * StarfieldClip::kFps, static_cast<float>(clip.frames - 1));
		const auto first = static_cast<std::uint32_t>(frame);
		const float share = frame - static_cast<float>(first);
		const auto* from = m_clips.Pose(clip, first);
		const auto* to = m_clips.Pose(clip, std::min(first + 1, clip.frames - 1));
		for (std::size_t i = 0; i < m_sum.size(); ++i) {
			if (std::ranges::binary_search(m_bodyJoints, static_cast<std::uint16_t>(i))) continue;
			float rot[4];
			Math::QuatSlerp(from[i].rot, to[i].rot, share, rot);
			Math::QuatSlerp(m_sum[i].rot, rot, weight, m_sum[i].rot);
			for (int axis = 0; axis < 3; ++axis) {
				m_sum[i].pos[axis] = std::lerp(m_sum[i].pos[axis], std::lerp(from[i].pos[axis], to[i].pos[axis], share), weight);
			}
		}
	}

	void StarfieldPose::Update(const Input& in)
	{
		const auto& clips = m_clips.Clips();
		m_timeSec += in.dt;
		const auto motion = in.airborne ? Motion::kAir : in.speedMps <= 0.0f ? Motion::kIdle : in.sprinting ? Motion::kSprint : Motion::kTravel;
		if (in.speedMps > 0.0f) {
			// A player who sets off has the new pace and direction at once. One who stops fades out of the last ones.
			if (m_motions.Shows(Motion::kIdle)) {
				m_speedMps = in.speedMps;
				m_directionCw = in.directionCw;
				m_speedRate = m_turnRate = 0.0f;
			}
			Math::ApproachCriticallyDamped(m_speedMps, m_speedRate, in.speedMps, kPaceHalfLifeSec, in.dt);
			float turn = Math::WrapPi(m_directionCw - in.directionCw);
			Math::DecayCriticallyDamped(turn, m_turnRate, kPaceHalfLifeSec, in.dt);
			m_directionCw = Math::WrapPi(in.directionCw + turn);
		}
		m_stances.Update(in.stance, IsSighted(in.stance) || IsSighted(m_stances.Input()) ? kSightedSec : kStanceSec, in.dt);
		m_motions.Update(motion, motion == Motion::kSprint || m_motions.Input() == Motion::kSprint ? kSprintSec :
			motion == Motion::kAir || m_motions.Input() == Motion::kAir ? kStanceSec : kSetOffSec, in.dt);
		std::ranges::fill(m_weights, 0.0f);
		for (const auto stance : { WeaponStance::kRelaxed, WeaponStance::kReady, WeaponStance::kSighted, WeaponStance::kSneak, WeaponStance::kSneakSighted }) {
			for (const auto each : { Motion::kIdle, Motion::kTravel, Motion::kSprint, Motion::kAir }) {
				const float share = Eased(m_stances.Share(stance)) * Eased(m_motions.Share(each));
				if (share > 0.0f) Choose(stance, each, share);
			}
		}

		float moving = 0.0f, strideHz = 0.0f;
		for (std::size_t i = 0; i < clips.size(); ++i) {
			if (!clips[i].Travels()) continue;
			const float rate = std::clamp(m_speedMps / clips[i].speedMps, 0.5f, 1.5f);
			moving += m_weights[i];
			strideHz += m_weights[i] * rate * static_cast<float>(clips[i].strides) / clips[i].DurationSec();
		}
		// Every clip that travels has the same foot forward. The most strides in one are four, so all repeat after twelve.
		if (moving > 0.0f) m_strides = std::fmod(m_strides + in.dt * strideHz / moving, 12.0);

		std::ranges::fill(m_sum, Math::PoseJoint{ { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f, 0.0f } });
		for (std::size_t i = 0; i < clips.size(); ++i) {
			if (m_weights[i] <= 0.0f) continue;
			const auto& clip = clips[i];
			double round = m_timeSec / clip.DurationSec();
			if (clip.Travels()) round = (m_strides + 1.0 - clip.phase) / clip.strides;
			Add(clip, static_cast<float>((round - std::floor(round)) * (clip.frames - 1)), m_weights[i]);
		}
		float total = 0.0f;
		for (const float weight : m_weights) total += weight;
		for (auto& joint : m_sum) {
			for (float& value : joint.pos) value /= total;
			Math::QuatNormalize(joint.rot);
		}

		for (auto& action : m_actions) {
			action.sec += in.dt;
			action.cut |= action.sec >= action.clip->DurationSec();
			const float inSec = action.kind == Kind::kUnequip ? kUnequipInSec : kActionInSec;
			action.share = std::clamp(action.share + (action.cut ? -in.dt / kActionOutSec : in.dt / inSec), 0.0f, 1.0f);
			Overlay(action);
		}
		std::erase_if(m_actions, [](const auto& action) { return action.cut && action.share <= 0.0f; });
		// Only the graphs for guns do this. A blade and the hand blend apart.
		if (m_clips.Grip() <= WeaponGrip::kHeavy) HoldWeapon();
		std::copy_n(m_sum.begin(), m_pose.size(), m_pose.begin());
		m_weapon = m_sum[m_clips.WeaponJoint()];
	}

	// Bends both arms until the wrists are where the weapon has them. A blend of clips would leave it in the air.
	void StarfieldPose::HoldWeapon()
	{
		const auto weapon = m_clips.WeaponJoint();
		for (std::size_t i = 0; i < m_clips.Arms().size(); ++i) {
			const auto& arm = m_clips.Arms()[i];
			const auto wrist = Compose(Compose(m_sum[arm.com], m_sum[weapon]), m_sum[weapon + 1 + i]);
			Animation::SolveTwoBoneLeg(m_sum, arm, { wrist.pos[0], wrist.pos[1], wrist.pos[2] });
			Math::PoseJoint forearm;
			for (const int joint : { arm.com, arm.hips, arm.thigh, arm.calf }) forearm = Compose(forearm, m_sum[joint]);
			std::copy_n(Relative(forearm, wrist).rot, 4, m_sum[arm.foot].rot);
		}
	}
}
