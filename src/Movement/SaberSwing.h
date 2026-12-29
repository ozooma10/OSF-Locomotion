#pragma once

// Notices when a light lightsaber cut of Star Wars Genesis starts. Its behavior graph picks the cut and keeps the
// number of it in the graph variable bTailAttack: 11 to 15 for the five light cuts until they hit, then 1 to 5.

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <utility>

namespace OSF::Locomotion::Movement
{
	// Measured on the clips of each cut, which play at 30 frames a second.
	struct SaberCut
	{
		static constexpr float kFps = 30.0f;
		static constexpr float kClipSec = 28.0f / kFps;  // The same for all of them.

		std::int32_t code = 0;
		float        hitSec = 0.0f;
		float        nextSec = 0.0f;  // From here on another cut may follow.
		float        stopM = 0.0f;    // How far from the middle of an enemy the blade meets them well.
		float        noseRad = 0.0f;  // How far to the right of the enemy the body faces then.
	};

	inline constexpr std::array kSaberCuts{
		SaberCut{ 11, 14 / SaberCut::kFps, 18 / SaberCut::kFps, 1.237f, 0.1967f },
		SaberCut{ 12, 11 / SaberCut::kFps, 15 / SaberCut::kFps, 1.198f, 0.1730f },
		SaberCut{ 13, 8 / SaberCut::kFps, 12 / SaberCut::kFps, 1.043f, -0.0572f },
		SaberCut{ 14, 12 / SaberCut::kFps, 16 / SaberCut::kFps, 1.091f, -0.4442f },
		SaberCut{ 15, 10 / SaberCut::kFps, 14 / SaberCut::kFps, 1.268f, 0.1203f },
	};

	// From rest, a sprint and a run: 16, 17 and 22 until they hit, then 6. The clip moves the whole body.
	[[nodiscard]] constexpr bool IsHeavySaberAttack(std::int32_t code) noexcept
	{
		return code == 16 || code == 17 || code == 22 || code == 6;
	}

	class SaberSwingWatch
	{
	public:
		struct Swing
		{
			const SaberCut* cut = nullptr;
			std::uint64_t   beganNs = 0;
		};

		// The attack goes to the graph.
		void Press(std::uint64_t nowNs) noexcept { m_pressedNs = nowNs; }

		// The graph leaves the clip it played. This is the first frame of a cut if an attack has just gone in.
		void ClipEnds(std::uint64_t nowNs) noexcept
		{
			if (!m_pressedNs || nowNs - m_pressedNs > kPressNs) return;
			m_pressedNs = 0;
			m_beganNs = nowNs;
			m_before = m_code;
		}

		// Once per frame. The number follows the first frame of a cut by 25 to 35 ms. A cut that was broken off leaves
		// its number behind, so the same cut again shows no change.
		[[nodiscard]] std::optional<Swing> Update(std::uint64_t nowNs, std::int32_t code) noexcept
		{
			m_code = code;
			if (!m_beganNs) return std::nullopt;
			const auto age = nowNs > m_beganNs ? nowNs - m_beganNs : 0;
			const auto cut = std::ranges::find(kSaberCuts, code, &SaberCut::code);
			if (cut != kSaberCuts.end() && (code != m_before || age >= kUnchangedNs)) {
				return Swing{ &*cut, std::exchange(m_beganNs, 0) };
			}
			if (age > kLatestNs) m_beganNs = 0;
			return std::nullopt;
		}

		void Reset() noexcept { *this = {}; }

	private:
		static constexpr std::uint64_t kPressNs = 60'000'000, kUnchangedNs = 45'000'000, kLatestNs = 120'000'000;

		std::uint64_t m_pressedNs = 0;
		std::uint64_t m_beganNs = 0;
		std::int32_t  m_code = 0;
		std::int32_t  m_before = 0;
	};
}
