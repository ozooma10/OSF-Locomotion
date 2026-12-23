#pragma once

#include <cmath>
#include <cstdint>

namespace OSF::Locomotion::Movement
{
	// Starfield clears the player's ladder traversal when the dismount finishes, but it also saves
	// the traversal, so a save can restore one that never ends. A real climb stays close to where it
	// began. Once the player has walked away, ignore that traversal until the engine replaces it.
	class LadderClimb
	{
	public:
		void Reset() noexcept { *this = {}; }

		[[nodiscard]] bool Update(std::uint64_t traversal, float x, float y) noexcept
		{
			if (traversal != m_traversal) {
				m_traversal = traversal;
				m_startX = x;
				m_startY = y;
				m_leftBehind = false;
			}
			if (std::hypot(x - m_startX, y - m_startY) > kMaxTravelM) m_leftBehind = true;
			return m_traversal != 0u && !m_leftBehind;
		}

		[[nodiscard]] bool LeftBehind() const noexcept { return m_traversal != 0u && m_leftBehind; }

	private:
		// Covers walking up to a ladder from activation range and stepping off its far side.
		static constexpr float kMaxTravelM = 5.0f;

		std::uint64_t m_traversal = 0;
		float         m_startX = 0.0f;
		float         m_startY = 0.0f;
		bool          m_leftBehind = false;
	};
}
