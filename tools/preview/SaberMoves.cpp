#include "SaberMoves.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace OSF::Locomotion::Offline
{
	namespace
	{
		constexpr std::size_t kHeavyMoves = 3;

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

	void SaberMoves::Load(const std::filesystem::path& path, const std::unordered_map<std::string, int>& joints)
	{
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
				.name = item.at("clip"),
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
