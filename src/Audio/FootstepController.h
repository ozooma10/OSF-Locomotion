#pragma once

// Turns boots that come down into FSTDefaultFootstepSet events
// (FootLeft, FootRight, FootSprintLeft and FootSprintRight).

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace OSF::Locomotion::Audio
{
	enum class FootstepKind : std::uint8_t
	{
		kNone = 0,
		kLeft,
		kRight,
		kSprintLeft,
		kSprintRight,
		kSneakLeft,
		kSneakRight,
	};

	// Where a boot is once every correction to the pose is done.
	struct FootMotion
	{
		float x = 0.0f;  // world position of the ankle, in metres
		float y = 0.0f;
		float soleHeight = 0.0f;  // lowest point of the boot over the floor under it
	};

	// Sounds a step when a boot that has left its place comes down. The contact curves in the clips mark a
	// flat foot instead, up to 0.2 s after the heel, and miss feet that a blend puts down.
	class FootstepController
	{
	public:
		void Reset() noexcept { *this = {}; }

		// Suppresses steps for graceSec, e.g. on touchdown so that only Starfield's own JumpLand thud plays.
		void ResetWithGrace(float graceSec) noexcept
		{
			Reset();
			m_graceSec = std::max(0.0f, graceSec);
		}

		// Maps FootstepKind to exact Starfield.esm FSTP (BGSFootstep) ANAM tag strings.
		[[nodiscard]] static const char* StarfieldTag(FootstepKind kind) noexcept
		{
			switch (kind) {
			case FootstepKind::kLeft:        return "FootLeft";
			case FootstepKind::kRight:       return "FootRight";
			case FootstepKind::kSprintLeft:  return "FootSprintLeft";
			case FootstepKind::kSprintRight: return "FootSprintRight";
			case FootstepKind::kSneakLeft:   return "FootSneakLeft";
			case FootstepKind::kSneakRight:  return "FootSneakRight";
			default:                         return nullptr;
			}
		}

		// Returns true ONLY for the 6 Starfield grounded locomotion footstep tags (never suppresses
		// JumpUp, JumpDown, JumpLand, MantleHands, LadderClimb, Slide, or combat/weapon events).
		[[nodiscard]] static bool IsLocomotionFootstepTag(std::string_view tag) noexcept
		{
			auto ieq = [](std::string_view a, std::string_view b) noexcept {
				if (a.size() != b.size()) return false;
				for (std::size_t i = 0; i < a.size(); ++i) {
					if (std::tolower(static_cast<unsigned char>(a[i])) !=
					    std::tolower(static_cast<unsigned char>(b[i]))) {
						return false;
					}
				}
				return true;
			};
			return ieq(tag, "FootLeft") ||
			       ieq(tag, "FootRight") ||
			       ieq(tag, "FootSprintLeft") ||
			       ieq(tag, "FootSprintRight") ||
			       ieq(tag, "FootSneakLeft") ||
			       ieq(tag, "FootSneakRight");
		}

		// Takes the left and the right boot of this frame and returns the step to sound, if any.
		//   isSneaking        : native Actor::IsSneaking (BGSImpactManager bucket 3 -> FootLeft/FootRight)
		//   isNativeSprinting : native ActorState::IsSprinting (actor+0xF8 bit 8; BGSImpactManager bucket 2 -> FootSprint*)
		//   quiet             : follow the boots without a sound, e.g. while the player fidgets
		[[nodiscard]] FootstepKind Update(
			const std::array<FootMotion, 2>& feet,
			float                            deltaTime,
			bool                             isSneaking,
			bool                             isNativeSprinting,
			bool                             quiet = false) noexcept
		{
			if (deltaTime <= 0.0f) {
				return FootstepKind::kNone;
			}
			m_sinceStepSec += deltaTime;
			m_graceSec = std::max(0.0f, m_graceSec - deltaTime);

			std::array<bool, 2> landed{};
			for (std::size_t i = 0; i < feet.size(); ++i) {
				landed[i] = Follow(m_feet[i], feet[i], deltaTime);
			}
			m_hasFeet = true;

			if ((!landed[0] && !landed[1]) || quiet || m_graceSec > 0.0f || m_sinceStepSec < kBetweenFeetSec) {
				return FootstepKind::kNone;
			}
			const std::size_t side = landed[0] && landed[1] ? 1u - m_lastSide : (landed[1] ? 1u : 0u);
			m_feet[side].sinceStepSec = 0.0f;
			m_sinceStepSec = 0.0f;
			m_lastSide = side;
			const bool emitLeft = side == 0u;

			// Mirror Starfield's BGSImpactManager::ProcessEvent (1.16.244.0 @ 0x141873e94..0x141873f90)
			// bucket selection order on FSTDefaultFootstepSet / FSTBarefootFootstepSet:
			//   - Bucket 3 (Sneak) uses "FootLeft" / "FootRight" (NOT "FootSneakLeft/Right", which are
			//     only on NPCBipedA creature sets and match zero entries on human footstep sets).
			//   - Bucket 2 (Sprint, ActorState::IsSprinting bit 8) uses ONLY "FootSprintLeft/Right".
			//   - Buckets 0/1 (Walk/Run) use "FootLeft" / "FootRight".
			if (!isSneaking && isNativeSprinting) {
				return emitLeft ? FootstepKind::kSprintLeft : FootstepKind::kSprintRight;
			}
			return emitLeft ? FootstepKind::kLeft : FootstepKind::kRight;
		}

	private:
		static constexpr float kLiftedM = 0.03f;         // a sole this high has left the floor
		static constexpr float kShuffleM = 0.15f;        // a boot that never lifts has to go this far
		static constexpr float kLandedM = 0.02f;
		static constexpr float kLandedMps = 1.5f;        // a heel still rolls forward as it takes the weight
		static constexpr float kRestingMps = 0.5f;
		static constexpr float kTeleportM = 1.0f;        // in one frame
		static constexpr float kSameFootSec = 0.25f;     // a sprinting foot takes twice as long
		static constexpr float kBetweenFeetSec = 0.09f;  // both feet can settle at once after a stop

		struct Foot
		{
			FootMotion last{};
			FootMotion planted{};
			float      sinceStepSec = 10.0f;
			bool       lifted = false;
		};

		[[nodiscard]] static float Distance(const FootMotion& a, const FootMotion& b) noexcept
		{
			return std::hypot(a.x - b.x, a.y - b.y);
		}

		// Returns whether the boot landed in this frame.
		[[nodiscard]] bool Follow(Foot& foot, const FootMotion& now, float deltaTime) const noexcept
		{
			foot.sinceStepSec += deltaTime;
			const float moved = Distance(now, foot.last);
			foot.last = now;
			if (!m_hasFeet || moved > kTeleportM) {
				foot.planted = now;
				foot.lifted = false;
				return false;
			}
			const bool slow = moved < kLandedMps * deltaTime;
			const bool resting = moved < kRestingMps * deltaTime;
			const bool away = Distance(now, foot.planted) > kShuffleM;
			foot.lifted = foot.lifted || now.soleHeight > kLiftedM || (away && !slow);
			if (now.soleHeight >= kLandedM) {
				return false;
			}
			// A small turn on the spot shuffles the boots around without lifting them.
			const bool landed = (foot.lifted && slow) || (away && resting);
			if (landed || resting) {
				foot.planted = now;
				foot.lifted = false;
			}
			return landed && foot.sinceStepSec >= kSameFootSec;
		}

		std::array<Foot, 2> m_feet{};
		float               m_sinceStepSec = 10.0f;
		float               m_graceSec = 0.0f;
		std::size_t         m_lastSide = 1u;
		bool                m_hasFeet = false;
	};
}
