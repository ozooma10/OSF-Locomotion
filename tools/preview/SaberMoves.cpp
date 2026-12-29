#include "SaberMoves.h"

#include "OfflineBody.h"
#include "SaberFight.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>

namespace OSF::Locomotion::Offline
{
	namespace
	{
		constexpr std::size_t kHeavyMoves = 3;

		// The light clips all have the same hips and legs, which know nothing of the slash. So the hips follow from the chest,
		// a little ahead of it, and sink into the blow.
		constexpr float       kHipsShare = 0.55f, kSinkM = 0.05f, kSinkFrames = 4.0f;
		constexpr std::size_t kHipsAheadFrames = 2;

		// The frames around a moment of a clip and the share of the second one.
		struct Moment
		{
			Moment(const Strike& strike, float sec) noexcept
			{
				const float frame = std::clamp(sec * Strike::kFps, 0.0f, static_cast<float>(strike.frames - 1));
				first = std::min(static_cast<std::uint32_t>(frame), strike.frames - 2);
				share = frame - static_cast<float>(first);
			}

			std::uint32_t first;
			float         share;
		};
	}

	Vec2 Strike::TravelAt(float sec) const noexcept
	{
		const Moment at(*this, sec);
		return travel[at.first] + (travel[at.first + 1] - travel[at.first]) * at.share;
	}

	Strike::Blade Strike::BladeAt(float sec) const noexcept
	{
		const Moment at(*this, sec);
		const auto &from = blade[at.first], &to = blade[at.first + 1];
		Blade out;
		for (std::size_t axis = 0; axis < 3; ++axis) {
			out.hilt[axis] = std::lerp(from.hilt[axis], to.hilt[axis], at.share);
			out.tip[axis] = std::lerp(from.tip[axis], to.tip[axis], at.share);
		}
		return out;
	}

	Strike::Hips Strike::HipsAt(float sec) const noexcept
	{
		if (hips.empty()) return {};
		const Moment at(*this, sec);
		const auto &from = hips[at.first], &to = hips[at.first + 1];
		return { std::lerp(from.turnRad, to.turnRad, at.share), std::lerp(from.sinkM, to.sinkM, at.share) };
	}

	void SaberMoves::Trace(Strike& strike, const Animation::ClipLibrary& clips, int com, int chest) const
	{
		constexpr float kBlade[3]{ 0.0f, 0.0f, SaberFight::kBladeM }, kAhead[3]{ 0.0f, 1.0f, 0.0f };
		const auto parents = clips.skeleton->joint_parents();
		std::vector<float> turns(strike.frames);  // Of the chest to the left.
		strike.blade.resize(strike.frames);
		for (std::size_t frame = 0; frame < strike.frames; ++frame) {
			const auto* pose = m_poses.data() + strike.firstPose + frame * m_joints;
			const auto& weapon = pose[m_joints - 1];
			auto& [hilt, tip] = strike.blade[frame];
			std::copy_n(weapon.pos, 3, hilt.begin());
			Math::QuatRotVec(weapon.rot, kBlade, tip.data());
			for (std::size_t axis = 0; axis < 3; ++axis) tip[axis] += hilt[axis];
			float ahead[3];
			std::copy_n(kAhead, 3, ahead);
			for (int joint = chest; joint >= 0; joint = parents[static_cast<std::size_t>(joint)]) {
				auto [pos, rot] = pose[joint];
				// The legs carry the hips of a light slash.
				if (joint == com && !strike.wholeBody) std::ranges::fill(pos, 0.0f);
				for (auto* point : { &hilt, &tip }) {
					Math::QuatRotVec(rot, point->data(), point->data());
					for (std::size_t axis = 0; axis < 3; ++axis) (*point)[axis] += pos[axis];
				}
				Math::QuatRotVec(rot, ahead, ahead);
			}
			const float turn = std::atan2(-ahead[0], ahead[1]);
			turns[frame] = frame == 0 ? turn : turns[frame - 1] + Math::WrapPi(turn - turns[frame - 1]);
		}
		const std::size_t last = strike.frames - 1;
		const auto hit = std::min(static_cast<std::size_t>(std::lround(strike.hitSec * Strike::kFps)), last);
		const auto from = hit - std::min<std::size_t>(hit, 2), to = std::min(hit + 2, last);
		for (auto frame = from; frame <= to; ++frame) strike.reachM = std::max(strike.reachM, Math::FastHypot(strike.blade[frame].tip[0], strike.blade[frame].tip[1]));
		const auto &begins = strike.blade[from].tip, &ends = strike.blade[to].tip;
		strike.downward = std::max(0.0f, begins[2] - ends[2]) / std::max(std::hypot(ends[0] - begins[0], ends[1] - begins[1], ends[2] - begins[2]), 1e-3f);
		if (strike.wholeBody) return;
		for (std::size_t frame = 0; frame <= last; ++frame) {
			const float off = (static_cast<float>(frame) - static_cast<float>(hit)) / kSinkFrames;
			strike.hips.push_back({ kHipsShare * (turns[std::min(frame + kHipsAheadFrames, last)] - turns[last]), kSinkM * std::exp(-off * off) });
		}
	}

	void SaberMoves::Load(const std::filesystem::path& path, const Animation::ClipLibrary& clips)
	{
		const auto joints = JointsByName(clips);
		std::ifstream file(path, std::ios::binary);
		std::uint32_t size = 0;
		file.read(reinterpret_cast<char*>(&size), sizeof(size));
		std::string text(file ? std::min(size, 1u << 20) : 0u, '\0');
		file.read(text.data(), static_cast<std::streamsize>(text.size()));
		if (!file || text.empty()) throw std::runtime_error("no saber moves in " + path.string());

		const auto about = nlohmann::json::parse(text);
		const auto names = about.at("joints").get<std::vector<std::string>>();
		bool fits = names.size() == joints.size() + 1;
		for (std::size_t i = 0; fits && i + 1 < names.size(); ++i) {
			const auto found = joints.find(Math::ToLower(names[i]));
			fits = found != joints.end() && found->second == static_cast<int>(i);
		}
		m_joints = names.size();
		m_combo = about.at("combo");
		std::size_t poses = 0;
		for (const auto& item : about.at("strikes")) {
			auto& strike = m_strikes.emplace_back(Strike{
				.wholeBody = m_strikes.size() >= m_combo,
				.frames = item.at("frames"),
				.blendSec = item.at("blend"),
				.hitSec = item.at("hit").get<float>() / Strike::kFps,
				.nextSec = item.at("next").get<float>() / Strike::kFps,
				.freeSec = item.at("free").get<float>() / Strike::kFps,
				.stopM = item.at("stop"),
				.noseRad = item.at("nose").get<float>() * Math::kDegToRad,
				.takeoffSec = item.at("takeoff").get<float>() / Strike::kFps,
				.stretchM = item.at("stretch"),
				.firstPose = poses,
			});
			for (const auto& step : item.at("travel")) strike.travel.push_back({ step.at(0), step.at(1) });
			fits &= strike.frames >= 2 && strike.frames < 1000 && strike.travel.size() == strike.frames;
			poses += strike.frames * m_joints;
		}
		if (!fits || m_combo == 0 || m_strikes.size() != m_combo + kHeavyMoves) throw std::runtime_error("unusable saber moves in " + path.string());
		m_poses.resize(poses);
		file.read(reinterpret_cast<char*>(m_poses.data()), static_cast<std::streamsize>(poses * sizeof(Math::PoseJoint)));
		if (!file || file.peek() != std::ifstream::traits_type::eof()) throw std::runtime_error("incomplete saber moves in " + path.string());
		for (auto& strike : m_strikes) Trace(strike, clips, joints.at("com"), joints.at("c_chest"));
	}

	void SaberMoves::Sample(const Strike& strike, float sec, std::vector<Math::PoseJoint>& out) const
	{
		const Moment at(strike, sec);
		const auto* from = m_poses.data() + strike.firstPose + at.first * m_joints;
		const auto* to = from + m_joints;
		out.resize(m_joints);
		for (std::size_t i = 0; i < m_joints; ++i) {
			for (int axis = 0; axis < 3; ++axis) out[i].pos[axis] = std::lerp(from[i].pos[axis], to[i].pos[axis], at.share);
			Math::QuatSlerp(from[i].rot, to[i].rot, at.share, out[i].rot);
		}
	}
}
