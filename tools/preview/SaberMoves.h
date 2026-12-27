#pragma once

// Genesis's lightsaber slashes, for the saber arena in OSF Animation Tools. That reads them from the installed mod list
// and writes the file that is loaded here.

#include "Math/LocomotionMath.h"
#include "Vec2.h"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

namespace OSF::Locomotion::Offline
{
	struct Strike
	{
		std::string       name;
		bool              wholeBody = false;  // Else the legs go on below it.
		std::uint32_t     frames = 0;
		float             blendSec = 0.0f;
		float             hitSec = 0.0f;
		float             nextSec = 0.0f;     // From here on another slash may follow.
		float             freeSec = 0.0f;     // From here on the travel is up to the player.
		float             stopM = 0.0f;       // Between the middles of two bodies for a sure hit.
		float             noseRad = 0.0f;     // How far to the right of an enemy the player faces for that.
		float             takeoffSec = 0.0f;  // When both feet leave the ground in a heavy move,
		float             stretchM = 0.0f;    // and how much further than in the clip it may fly.
		std::vector<Vec2> travel;             // Of the body in the clip, to its right and ahead, by frame.
		std::size_t       firstPose = 0;

		static constexpr float kFps = 30.0f;

		[[nodiscard]] float DurationSec() const noexcept { return static_cast<float>(frames - 1) / kFps; }
		[[nodiscard]] Vec2  TravelAt(float sec) const noexcept;
	};

	class SaberMoves
	{
	public:
		// `joints` are the packs'. Throws if the file does not fit them.
		void Load(const std::filesystem::path& path, const std::unordered_map<std::string, int>& joints);

		[[nodiscard]] bool Loaded() const noexcept { return !m_strikes.empty(); }
		// The light combo in its order, then the heavy moves from standing, running and sprinting.
		[[nodiscard]] std::span<const Strike> Strikes() const noexcept { return m_strikes; }
		[[nodiscard]] std::size_t ComboLength() const noexcept { return m_combo; }

		// Local transforms in the order of the packs, with the saber as an extra joint at the end.
		void Sample(const Strike& strike, float sec, std::vector<Math::PoseJoint>& out) const;

	private:
		std::vector<Strike>          m_strikes;
		std::size_t                  m_combo = 0;
		std::size_t                  m_joints = 0;
		std::vector<Math::PoseJoint> m_poses;
	};
}
