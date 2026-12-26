#include "StarfieldPose.h"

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

		constexpr float kBlendHalfLifeSec = 0.06f;
		constexpr float kActionInSec = 0.10f;
		constexpr float kActionOutSec = 0.20f;
		// As the recorded animation graph takes up a new speed and direction.
		constexpr float kSpeedUpMps2 = 17.0f;
		constexpr float kSpeedDownMps2 = 100.0f;
		constexpr float kTurnRadS = 13.0f;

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
		m_joints = header[2];
		for (std::size_t i = 0; i < m_joints; ++i) {
			std::uint8_t length = 0;
			if (!in.Read(&length, 1)) return false;
			std::string name(length, '\0');
			if (!in.Read(name.data(), length)) return false;
			const auto found = joints.find(Math::ToLower(name));
			if (i + 1 < m_joints && (found == joints.end() || found->second != static_cast<int>(i))) return false;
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
		if (!in.Read(m_poses.data(), poses) || !in.AtEnd() || !Find(WeaponStance::kReady, Kind::kIdle)) return false;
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
		, m_wanted(clips.Clips().size())
		, m_weights(clips.Clips().size())
		, m_sum(clips.JointCount())
		, m_pose(clips.JointCount() - 1)
	{}

	float StarfieldPose::Play(Kind kind, WeaponStance stance)
	{
		const auto* clip = m_clips.Find(stance, kind);
		if (!clip) return 0.0f;
		if (m_actions.size() == 2) m_actions.erase(m_actions.begin());
		m_actions.push_back({ .clip = clip, .kind = kind });
		return clip->DurationSec();
	}

	void StarfieldPose::Cut(Kind kind) noexcept
	{
		for (auto& action : m_actions) {
			if (action.kind == kind) action.cut = true;
		}
	}

	// The share of every clip in the pose that these inputs lead to.
	void StarfieldPose::Choose(const Input& in)
	{
		const auto& clips = m_clips.Clips();
		std::ranges::fill(m_wanted, 0.0f);
		const auto want = [&](const StarfieldClip* clip, float weight) {
			if (clip) m_wanted[static_cast<std::size_t>(clip - clips.data())] += weight;
			return clip != nullptr;
		};
		if (in.airborne && (want(m_clips.Find(in.stance, Kind::kAir), 1.0f) || want(m_clips.Find(WeaponStance::kReady, Kind::kAir), 1.0f))) return;
		if (in.sprinting && m_speedMps > 0.0f && want(m_clips.Find(WeaponStance::kRelaxed, Kind::kSprint), 1.0f)) return;
		const auto* idle = m_clips.Find(in.stance, Kind::kIdle);
		if (!idle) idle = m_clips.Find(WeaponStance::kReady, Kind::kIdle);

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
				if (clip.stance != in.stance || clip.kind != kind) continue;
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
				const float share = std::max(0.0f, m_speedMps - slower.speedMps) / (pace.speedMps - slower.speedMps);
				travel(pace, share);
				if (slower.before) travel(slower, 1.0f - share);
				else want(idle, 1.0f - share);
				return;
			}
			slower = pace;
		}
		if (slower.before && m_speedMps > 0.0f) travel(slower, 1.0f);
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
			Math::QuatSlerp(m_sum[i].rot, rot, action.weight, m_sum[i].rot);
			for (int axis = 0; axis < 3; ++axis) {
				m_sum[i].pos[axis] = std::lerp(m_sum[i].pos[axis], std::lerp(from[i].pos[axis], to[i].pos[axis], share), action.weight);
			}
		}
	}

	void StarfieldPose::Update(const Input& in)
	{
		const auto& clips = m_clips.Clips();
		m_timeSec += in.dt;
		if (in.speedMps > 0.0f) {
			// A player who sets off faces the new direction at once.
			const float turn = Math::WrapPi(in.directionCw - m_directionCw);
			const float most = m_speedMps > 0.0f ? kTurnRadS * in.dt : std::numbers::pi_v<float>;
			m_directionCw = Math::WrapPi(m_directionCw + std::clamp(turn, -most, most));
		}
		m_speedMps += std::clamp(in.speedMps - m_speedMps, -kSpeedDownMps2 * in.dt, kSpeedUpMps2 * in.dt);
		Choose(in);

		const float alpha = m_started ? Math::ExpAlpha(in.dt, kBlendHalfLifeSec) : 1.0f;
		m_started = true;
		float moving = 0.0f, strideHz = 0.0f;
		for (std::size_t i = 0; i < clips.size(); ++i) {
			m_weights[i] += (m_wanted[i] - m_weights[i]) * alpha;
			if (m_weights[i] < 1e-3f && m_wanted[i] == 0.0f) m_weights[i] = 0.0f;
			if (!clips[i].Travels()) continue;
			const float rate = m_speedMps > 0.0f ? std::clamp(m_speedMps / clips[i].speedMps, 0.5f, 1.5f) : 1.0f;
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
			action.weight = std::clamp(action.weight + (action.cut ? -in.dt / kActionOutSec : in.dt / kActionInSec), 0.0f, 1.0f);
			Overlay(action);
		}
		std::erase_if(m_actions, [](const auto& action) { return action.cut && action.weight <= 0.0f; });
		std::copy_n(m_sum.begin(), m_pose.size(), m_pose.begin());
		m_weapon = m_sum.back();
	}
}
