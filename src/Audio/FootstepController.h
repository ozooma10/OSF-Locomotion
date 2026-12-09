#pragma once

// Engine-free GASP contact-edge footstep detector & Starfield FSTP tag bridge (Phase 2/B4).
// Converts UE 5.8 baked contact_l / contact_r curves into crisp, double-step-free native
// Starfield footstep graph events ("FootLeft", "FootRight", "FootSprintLeft", "FootSprintRight")
// matching Starfield's FSTDefaultFootstepSet buckets.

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
			_initialized = false;
			_plantedL = true;
			_plantedR = true;
			_sinceStrikeL = 10.0f;
			_sinceStrikeR = 10.0f;
			_sinceAnyStrike = 10.0f;
			_graceRemainingSec = 0.0f;
			_liftedDurationL = 0.0f;
			_liftedDurationR = 0.0f;
			_lastFootLeft = false;
		}

		// Resets contact tracking and suppresses synthetic footsteps for a_graceSec (e.g. on
		// JumpLand touchdown so Starfield's native JumpLand thud plays without a duplicate step).
		void ResetWithGrace(float a_graceSec) noexcept
		{
			Reset();
			_graceRemainingSec = std::max(0.0f, a_graceSec);
		}

		// Maps FootstepKind to exact Starfield.esm FSTP (BGSFootstep) ANAM tag strings.
		[[nodiscard]] static const char* StarfieldTag(FootstepKind a_kind) noexcept
		{
			switch (a_kind) {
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
		[[nodiscard]] static bool IsLocomotionFootstepTag(std::string_view a_tag) noexcept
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
			return ieq(a_tag, "FootLeft") ||
			       ieq(a_tag, "FootRight") ||
			       ieq(a_tag, "FootSprintLeft") ||
			       ieq(a_tag, "FootSprintRight") ||
			       ieq(a_tag, "FootSneakLeft") ||
			       ieq(a_tag, "FootSneakRight");
		}

		// Advances foot-contact edge detection by a_dt and returns the footstep kind to emit (if any).
		//   a_isSneaking        : native Actor::IsSneaking (BGSImpactManager bucket 3 -> FootLeft/FootRight)
		//   a_isNativeSprinting : native ActorState::IsSprinting (actor+0xF8 bit 8; BGSImpactManager bucket 2 -> FootSprint*)
		//   a_isActionClip      : true for Start / Stop / Turn clips (allows lower-speed brake/pivot plants)
		//   a_isIdleOrSpecial   : true for Idle / Idle_Break / Stand<->Crouch (blocks stationary drift steps)
		//   a_allowStationary   : true for Stand_Turn / Crouch_Idle_Turn (emits both stepping foot plants at 0.0 m/s)
		[[nodiscard]] FootstepKind Update(
			float         a_contactL,
			float         a_contactR,
			float         a_actualSpeedXY,
			float         a_dt,
			bool          a_isSneaking,
			bool          a_isNativeSprinting,
			bool          a_isActionClip = false,
			bool          a_isIdleOrSpecial = false,
			const Config& a_cfg = {},
			bool          a_allowStationary = false) noexcept
		{
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			_sinceStrikeL = std::min(10.0f, _sinceStrikeL + dt);
			_sinceStrikeR = std::min(10.0f, _sinceStrikeR + dt);
			_sinceAnyStrike = std::min(10.0f, _sinceAnyStrike + dt);
			if (_graceRemainingSec > 0.0f) {
				_graceRemainingSec = std::max(0.0f, _graceRemainingSec - dt);
			}

			// Seed initial stance on first frame after Reset()/entry so we never emit a phantom step on frame 0.
			if (!_initialized) {
				_plantedL = (a_contactL >= 0.50f);
				_plantedR = (a_contactR >= 0.50f);
				_liftedDurationL = _plantedL ? 0.0f : dt;
				_liftedDurationR = _plantedR ? 0.0f : dt;
				_initialized = true;
				return FootstepKind::kNone;
			}

			bool strikeL = false;
			bool strikeR = false;

			if (_plantedL) {
				if (a_contactL <= a_cfg.liftThreshold) {
					_plantedL = false;
					_liftedDurationL = dt;
				}
			} else {
				_liftedDurationL = std::min(5.0f, _liftedDurationL + dt);
				if (a_contactL >= a_cfg.strikeThreshold) {
					_plantedL = true;
					strikeL = true;
				}
			}

			if (_plantedR) {
				if (a_contactR <= a_cfg.liftThreshold) {
					_plantedR = false;
					_liftedDurationR = dt;
				}
			} else {
				_liftedDurationR = std::min(5.0f, _liftedDurationR + dt);
				if (a_contactR >= a_cfg.strikeThreshold) {
					_plantedR = true;
					strikeR = true;
				}
			}

			if (!strikeL && !strikeR) {
				return FootstepKind::kNone;
			}

			// Gate out stationary Idle/IdleBreak/StanceTransition breathing shifts & micro-drift,
			// while allowing deliberate 0.0 m/s Stand_Turn / Crouch_Idle_Turn stepping plants!
			const float minSpeed = a_allowStationary
				? 0.0f
				: (a_isIdleOrSpecial
					? 0.25f
					: (a_isActionClip ? a_cfg.minActionSpeedMps : a_cfg.minLoopSpeedMps));
			if (a_actualSpeedXY < minSpeed || _sinceAnyStrike < a_cfg.anyFootCooldownSec || _graceRemainingSec > 0.0f) {
				return FootstepKind::kNone;
			}

			const bool canL = strikeL && (_sinceStrikeL >= a_cfg.sameFootCooldownSec);
			const bool canR = strikeR && (_sinceStrikeR >= a_cfg.sameFootCooldownSec);
			if (!canL && !canR) {
				return FootstepKind::kNone;
			}

			bool emitLeft = false;
			if (canL && canR) {
				// Both feet struck on the exact same frame (rare crossfade edge): pick whichever
				// foot swung longer (tie-break alternating from previous foot).
				if (std::abs(_liftedDurationL - _liftedDurationR) > 0.02f) {
					emitLeft = (_liftedDurationL > _liftedDurationR);
				} else {
					emitLeft = !_lastFootLeft;
				}
			} else {
				emitLeft = canL;
			}

			if (emitLeft) {
				_sinceStrikeL = 0.0f;
				_liftedDurationL = 0.0f;
			} else {
				_sinceStrikeR = 0.0f;
				_liftedDurationR = 0.0f;
			}
			_sinceAnyStrike = 0.0f;
			_lastFootLeft = emitLeft;

			// Mirror Starfield's BGSImpactManager::ProcessEvent (1.16.244.0 @ 0x141873e94..0x141873f90)
			// bucket selection order on FSTDefaultFootstepSet / FSTBarefootFootstepSet:
			//   - Bucket 3 (Sneak) uses "FootLeft" / "FootRight" (NOT "FootSneakLeft/Right", which are
			//     only on NPCBipedA creature sets and match zero entries on human footstep sets).
			//   - Bucket 2 (Sprint, ActorState::IsSprinting bit 8) uses ONLY "FootSprintLeft/Right".
			//   - Buckets 0/1 (Walk/Run) use "FootLeft" / "FootRight".
			if (!a_isSneaking && a_isNativeSprinting) {
				return emitLeft ? FootstepKind::kSprintLeft : FootstepKind::kSprintRight;
			}
			return emitLeft ? FootstepKind::kLeft : FootstepKind::kRight;
		}

		[[nodiscard]] bool IsLeftPlanted() const noexcept { return _plantedL; }
		[[nodiscard]] bool IsRightPlanted() const noexcept { return _plantedR; }

	private:
		bool  _initialized = false;
		bool  _plantedL = true;
		bool  _plantedR = true;
		float _sinceStrikeL = 10.0f;
		float _sinceStrikeR = 10.0f;
		float _sinceAnyStrike = 10.0f;
		float _graceRemainingSec = 0.0f;
		float _liftedDurationL = 0.0f;
		float _liftedDurationR = 0.0f;
		bool  _lastFootLeft = false;
	};
}
