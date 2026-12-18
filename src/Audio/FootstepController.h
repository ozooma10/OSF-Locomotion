#pragma once

// Convert the baked contact_l and contact_r curves into FSTDefaultFootstepSet
// events (FootLeft, FootRight, FootSprintLeft and FootSprintRight).

#include <algorithm>
#include <cctype>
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

	class FootstepController
	{
	public:
		struct Config
		{
			float liftThreshold = 0.35f;         // contact below this marks foot as airborne/swinging
			float strikeThreshold = 0.65f;       // rising above this after swing emits a footstep
			float sameFootCooldownSec = 0.18f;   // anti-double-step guard on same foot across blends
			float anyFootCooldownSec = 0.09f;    // minimum L<->R spacing (allows Stop double-plants, blocks 1-frame glitches)
			float minLoopSpeedMps = 0.18f;       // minimum speed for steady-loop steps
			float minActionSpeedMps = 0.08f;     // minimum speed for Start/Stop/Turn settle plants
		};

		void Reset() noexcept
		{
			m_initialized = false;
			m_plantedL = true;
			m_plantedR = true;
			m_sinceStrikeL = 10.0f;
			m_sinceStrikeR = 10.0f;
			m_sinceAnyStrike = 10.0f;
			m_graceRemainingSec = 0.0f;
			m_liftedDurationL = 0.0f;
			m_liftedDurationR = 0.0f;
			m_lastFootLeft = false;
		}

		// Resets contact tracking and suppresses synthetic footsteps for graceSec (e.g. on
		// JumpLand touchdown so Starfield's native JumpLand thud plays without a duplicate step).
		void ResetWithGrace(float graceSec) noexcept
		{
			Reset();
			m_graceRemainingSec = std::max(0.0f, graceSec);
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

		// Advances foot-contact edge detection by deltaTime and returns the footstep kind to emit (if any).
		//   isSneaking        : native Actor::IsSneaking (BGSImpactManager bucket 3 -> FootLeft/FootRight)
		//   isNativeSprinting : native ActorState::IsSprinting (actor+0xF8 bit 8; BGSImpactManager bucket 2 -> FootSprint*)
		//   isActionClip      : true for Start / Stop / Turn clips (allows lower-speed brake/pivot plants)
		//   isIdleOrSpecial   : true for Idle / Idle_Break / Stand<->Crouch (blocks stationary drift steps)
		//   allowStationary   : true for Stand_Turn / Crouch_Idle_Turn (emits both stepping foot plants at 0.0 m/s)
		[[nodiscard]] FootstepKind Update(
			float         contactL,
			float         contactR,
			float         actualSpeedXY,
			float         deltaTime,
			bool          isSneaking,
			bool          isNativeSprinting,
			bool          isActionClip = false,
			bool          isIdleOrSpecial = false,
			const Config& cfg = {},
			bool          allowStationary = false) noexcept
		{
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			m_sinceStrikeL = std::min(10.0f, m_sinceStrikeL + dt);
			m_sinceStrikeR = std::min(10.0f, m_sinceStrikeR + dt);
			m_sinceAnyStrike = std::min(10.0f, m_sinceAnyStrike + dt);
			if (m_graceRemainingSec > 0.0f) {
				m_graceRemainingSec = std::max(0.0f, m_graceRemainingSec - dt);
			}

			// Seed initial stance on first frame after Reset()/entry so we never emit a phantom step on frame 0.
			if (!m_initialized) {
				m_plantedL = (contactL >= 0.50f);
				m_plantedR = (contactR >= 0.50f);
				m_liftedDurationL = m_plantedL ? 0.0f : dt;
				m_liftedDurationR = m_plantedR ? 0.0f : dt;
				m_initialized = true;
				return FootstepKind::kNone;
			}

			bool strikeL = false;
			bool strikeR = false;

			if (m_plantedL) {
				if (contactL <= cfg.liftThreshold) {
					m_plantedL = false;
					m_liftedDurationL = dt;
				}
			} else {
				m_liftedDurationL = std::min(5.0f, m_liftedDurationL + dt);
				if (contactL >= cfg.strikeThreshold) {
					m_plantedL = true;
					strikeL = true;
				}
			}

			if (m_plantedR) {
				if (contactR <= cfg.liftThreshold) {
					m_plantedR = false;
					m_liftedDurationR = dt;
				}
			} else {
				m_liftedDurationR = std::min(5.0f, m_liftedDurationR + dt);
				if (contactR >= cfg.strikeThreshold) {
					m_plantedR = true;
					strikeR = true;
				}
			}

			if (!strikeL && !strikeR) {
				return FootstepKind::kNone;
			}

			// Gate out stationary Idle/IdleBreak/StanceTransition breathing shifts & micro-drift,
			// while allowing deliberate 0.0 m/s Stand_Turn / Crouch_Idle_Turn stepping plants.
			const float minSpeed = allowStationary
				? 0.0f
				: (isIdleOrSpecial
					? 0.25f
					: (isActionClip ? cfg.minActionSpeedMps : cfg.minLoopSpeedMps));
			if (actualSpeedXY < minSpeed || m_sinceAnyStrike < cfg.anyFootCooldownSec || m_graceRemainingSec > 0.0f) {
				return FootstepKind::kNone;
			}

			const bool canL = strikeL && (m_sinceStrikeL >= cfg.sameFootCooldownSec);
			const bool canR = strikeR && (m_sinceStrikeR >= cfg.sameFootCooldownSec);
			if (!canL && !canR) {
				return FootstepKind::kNone;
			}

			bool emitLeft = false;
			if (canL && canR) {
				// Both feet struck on the exact same frame (rare crossfade edge): pick whichever
				// foot swung longer (tie-break alternating from previous foot).
				if (std::abs(m_liftedDurationL - m_liftedDurationR) > 0.02f) {
					emitLeft = (m_liftedDurationL > m_liftedDurationR);
				} else {
					emitLeft = !m_lastFootLeft;
				}
			} else {
				emitLeft = canL;
			}

			if (emitLeft) {
				m_sinceStrikeL = 0.0f;
				m_liftedDurationL = 0.0f;
			} else {
				m_sinceStrikeR = 0.0f;
				m_liftedDurationR = 0.0f;
			}
			m_sinceAnyStrike = 0.0f;
			m_lastFootLeft = emitLeft;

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

		[[nodiscard]] bool IsLeftPlanted() const noexcept { return m_plantedL; }
		[[nodiscard]] bool IsRightPlanted() const noexcept { return m_plantedR; }

	private:
		bool  m_initialized = false;
		bool  m_plantedL = true;
		bool  m_plantedR = true;
		float m_sinceStrikeL = 10.0f;
		float m_sinceStrikeR = 10.0f;
		float m_sinceAnyStrike = 10.0f;
		float m_graceRemainingSec = 0.0f;
		float m_liftedDurationL = 0.0f;
		float m_liftedDurationR = 0.0f;
		bool  m_lastFootLeft = false;
	};
}
