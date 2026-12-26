#include "Animation/OffsetRootBone.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace OSF::Locomotion::Animation
{
	void GroundedYawBlend::Add(const Matching::ClipEntry& clip, float weight, float yawRateCcw,
		float timeSec, float remainingCw, bool steerArcs) noexcept
	{
		// The movement controller already follows the camera's changing
		// radius. A fixed-radius arc supplies the stride and bank, without
		// applying a second turn rate as its root weight rises.
		if (steerArcs && clip.isArcLoop) return;
		if (clip.isStart && clip.turnDir == 0) {
			// The tail of a straight start contains several cruising strides.
			// Let steering take over after launch, even before a loop is selected.
			// Absorb a sharp change while the matcher chooses the planted turn.
			const float steering = 1.0f - Math::Smoothstep(0.80f, 1.15f, std::abs(remainingCw));
			weight *= 1.0f - steering * Math::Smoothstep(0.40f, 0.90f, timeSec);
		} else if (clip.isStart) {
			// A fading reface may still have authored yaw after reaching the goal.
			if (std::abs(remainingCw) < Math::kPi * 0.95f)
				weight *= Math::Smoothstep(0.0f, 0.60f, remainingCw * clip.turnDir);
		} else if (!clip.isArcLoop && !clip.isStop && !clip.isStandTurn && clip.gait != Matching::ClipGait::kIdle) {
			return;
		}
		authoredWeight += weight;
		authoredRateCcw += weight * yawRateCcw;
	}

	void GroundedYawBlend::Resolve(const Matching::ClipEntry& primary, bool reversal, bool moving, float speed,
		bool landing, float blendedRateCcw, bool preparingWalkCut, bool steerSprint, bool sprintPlant) noexcept
	{
		// A head-on plant can keep facing forward well into push-off.
		// Give the recorded turn less weight under camera steering.
		if (!landing && steerSprint && primary.isTurn && primary.isTurn180 && primary.gait == Matching::ClipGait::kSprint) {
			const float plantShare = sprintPlant ? (primary.turnsAfterPlant ? 1.0f : 0.58f) : 0.20f;
			*this = { plantShare, plantShare * blendedRateCcw };
		} else if (landing || (steerSprint && (reversal || primary.isTurn))) {
			*this = {};
		} else if (reversal || primary.isTurn || primary.isStanceTransition) {
			*this = { 1.0f, blendedRateCcw };
		} else if (preparingWalkCut && primary.isLoop && primary.gait == Matching::ClipGait::kWalk) {
			// Match the straight start's plant during the cut debounce. Otherwise
			// the loop follows the capsule for 32 ms and abruptly stops rotating.
			*this = { 1.0f, 0.0f };
		} else if (!moving || primary.isStop || primary.isStandTurn || primary.isMicroStep ||
			(primary.isArcLoop && speed < 1.0f)) {
			*this = {};
		}
	}

	void TurnTravel::Add(float rightMps, float forwardMps, float headingRad, float slotWeight) noexcept
	{
		const float c = std::cos(headingRad), s = std::sin(headingRad);
		velX += (rightMps * c + forwardMps * s) * slotWeight;
		velY += (forwardMps * c - rightMps * s) * slotWeight;
		weight += slotWeight;
	}

	void TurnTravel::Normalize(float weightSum) noexcept
	{
		velX /= weightSum;
		velY /= weightSum;
		weight /= weightSum;
	}

	float OffsetRootBoneController::Update(
		float          capsuleHeadingRad,
		float          clipYawRateCcw,
		float          playRate,
		OffsetRootMode mode,
		bool           allowWideLimit,
		float          deltaTime,
		const Config&  cfg,
		bool           isIdleOrStopping,
		float          curveLagFraction) noexcept
	{
		const bool authored = mode == OffsetRootMode::kAccumulate;
		return UpdateBlended(capsuleHeadingRad, authored ? clipYawRateCcw * playRate : 0.0f,
			authored ? 1.0f : 0.0f, allowWideLimit, deltaTime, cfg, isIdleOrStopping, curveLagFraction);
	}

	float OffsetRootBoneController::UpdateBlended(float capsuleHeadingRad, float weightedYawRateCcw, float authoredWeight,
		bool allowWideLimit, float deltaTime, const Config& cfg, bool isIdleOrStopping, float curveLagFraction,
		bool limitYawAcceleration, bool cameraBrake) noexcept
	{
		m_turnedByTravel = false;
		const float curHeading = Math::Wrap2Pi(capsuleHeadingRad);
		const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
		if (!m_hasPrevHeading) {
			m_prevCapsuleHeading = curHeading;
			m_hasPrevHeading = true;
			return m_visualYawOffsetCw;
		}

		const float dCapsuleCw = Math::WrapPi(curHeading - m_prevCapsuleHeading);
		m_prevCapsuleHeading = curHeading;

		// Guard against sudden teleports / cutscene snaps (> 60 deg in one frame).
		if (std::abs(dCapsuleCw) > 1.05f) {
			m_visualYawOffsetCw = 0.0f;
			m_visualYawVelCw = 0.0f;
			m_bodyYawRate = 0.0f;
			m_activeYawLimitRad = 0.0f;
			return 0.0f;
		}

		// Keep one spring and its velocity across the fade. Only the authored
		// share cancels the entire capsule turn. Cruise keeps its normal lag.
		const float previousOffset = m_visualYawOffsetCw;
		const float weight = std::clamp(authoredWeight, 0.0f, 1.0f);
		if (dt > 1e-5f) {
			const float lag = isIdleOrStopping ? 0.0f : std::clamp(curveLagFraction, 0.0f, 0.50f);
			// While planting after a camera sweep, allow the capsule to
			// finish steering under the body before the torso catches up.
			const float absorb = cameraBrake ? 1.0f : std::lerp(lag, 1.0f, weight);
			m_visualYawOffsetCw = Math::WrapPi(m_visualYawOffsetCw - weightedYawRateCcw * dt - dCapsuleCw * absorb);
			const float release = isIdleOrStopping ? cfg.idleHalfLifeSec : cfg.interpolateHalfLifeSec;
			const float hl = cameraBrake ? 0.125f : std::lerp(release, cfg.accumulateHalfLifeSec, weight);
			Math::DecayCriticallyDamped(
				m_visualYawOffsetCw, m_visualYawVelCw, std::max(0.02f, hl), dt);
			if (limitYawAcceleration) {
				// Limit the combined capsule turn and spring catch-up on
				// pivot stops and sprint cuts to about 1 degree/frame² at 60 Hz.
				const float maxChange = 60.0f * dt;
				const float step = Math::WrapPi(dCapsuleCw + m_visualYawOffsetCw - previousOffset);
				const float rate = std::clamp(step / dt, m_bodyYawRate - maxChange, m_bodyYawRate + maxChange);
				m_visualYawOffsetCw = previousOffset + rate * dt - dCapsuleCw;
			}
		}

		// Smooth downward angular limit contraction + C1 SoftClampKnee:
		// prevents a 32-deg single-frame snap when exiting wide-limit kAccumulate (77 deg) into kInterpolate (45 deg).
		const float targetLimit = (weight > 0.0f && allowWideLimit)
			? cfg.maxOffsetTurnRad
			: cfg.maxOffsetNormalRad;
		if (m_activeYawLimitRad <= 1e-4f || targetLimit >= m_activeYawLimitRad) {
			m_activeYawLimitRad = targetLimit;
		} else if (dt > 1e-5f) {
			const float shrinkHl = isIdleOrStopping ? cfg.idleHalfLifeSec : cfg.interpolateHalfLifeSec;
			m_activeYawLimitRad += (targetLimit - m_activeYawLimitRad) * Math::ExpAlpha(dt, std::max(0.04f, shrinkHl));
			if (m_activeYawLimitRad - targetLimit < 1e-4f) {
				m_activeYawLimitRad = targetLimit;
			}
		}
		const float preClampAbs = std::abs(m_visualYawOffsetCw);
		const float knee = m_activeYawLimitRad * 0.75f;
		const float clamped = Math::SoftClampKnee(m_visualYawOffsetCw, knee, m_activeYawLimitRad);
		if (preClampAbs > knee && preClampAbs > 1e-5f) {
			const float span = std::max(1e-4f, m_activeYawLimitRad - knee);
			const float tNorm = std::clamp((std::abs(clamped) - knee) / span, 0.0f, 0.999f);
			const float slope = std::max(0.0f, 1.0f - tNorm * tNorm);  // exact d/dx SoftClampKnee = sech^2
			m_visualYawVelCw *= slope;
		}
		m_visualYawOffsetCw = clamped;
		if (weight == 0.0f &&
		    std::abs(m_visualYawOffsetCw) < 1e-4f && std::abs(m_visualYawVelCw) < 1e-3f) {
			m_visualYawOffsetCw = 0.0f;
			m_visualYawVelCw = 0.0f;
		}
		if (dt > 1e-5f) {
			// Do not carry an external heading correction into the next step.
			const float rate = Math::WrapPi(dCapsuleCw + m_visualYawOffsetCw - previousOffset) / dt;
			m_bodyYawRate = std::clamp(rate, -9.5f, 9.5f);
		}
		return m_visualYawOffsetCw;
	}

	float OffsetRootBoneController::UpdateCombatStationary(
		float capsuleHeadingRad,
		float camYawRad,
		float clipYawRateCcw,
		bool  isStandTurn,
		float camYawRateCw,
		float deltaTime,
		float maxWaistTwistRad,
		bool  freeOrbit,
		bool  useHeadingTwistRef) noexcept
	{
		m_turnedByTravel = false;
		const float curHeading = Math::Wrap2Pi(capsuleHeadingRad);
		const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
		if (!m_hasPrevHeading) {
			m_prevCapsuleHeading = curHeading;
			m_hasPrevHeading = true;
			return m_visualYawOffsetCw;
		}

		const float dCapsuleCw = Math::WrapPi(curHeading - m_prevCapsuleHeading);
		m_prevCapsuleHeading = curHeading;

		// Guard against sudden teleports / cutscene snaps (> 60 deg in one frame).
		if (std::abs(dCapsuleCw) > 1.05f) {
			m_visualYawOffsetCw = 0.0f;
			return 0.0f;
		}

		// In vanity / free-orbit camera mode (or lowered weapon while capsule is stationary),
		// decay feet cleanly square with capsule heading so legs never twist while inspecting.
		if (freeOrbit) {
			if (m_visualYawOffsetCw != 0.0f) {
				const float decay = std::exp(-Math::kLn2 * dt / 0.10f);
				m_visualYawOffsetCw *= decay;
				if (std::abs(m_visualYawOffsetCw) < 1e-4f) {
					m_visualYawOffsetCw = 0.0f;
				}
			}
			return m_visualYawOffsetCw;
		}

		// Absorb capsule heading delta (masks Starfield's -27 deg wind-up & catch-up speed mismatch).
		const float clipDeltaCw = isStandTurn ? (-clipYawRateCcw * dt) : 0.0f;
		m_visualYawOffsetCw = Math::WrapPi(m_visualYawOffsetCw + clipDeltaCw - dCapsuleCw);

		// When completely settled in Idle (camera & capsule aligned and still), gently bleed any
		// tiny residual offset (< 18 deg) back to 0 without ever pulling feet into a capsule wind-up.
		if (!isStandTurn && m_visualYawOffsetCw != 0.0f) {
			const float camToCap = std::abs(Math::WrapPi(camYawRad - curHeading));
			if (camToCap < 0.14f && std::abs(camYawRateCw) < 0.25f && std::abs(m_visualYawOffsetCw) < 0.32f) {
				const float decay = std::exp(-Math::kLn2 * dt / 0.18f);
				m_visualYawOffsetCw *= decay;
				if (std::abs(m_visualYawOffsetCw) < 1e-4f) {
					m_visualYawOffsetCw = 0.0f;
				}
			}
		}

		// Hard safety clamp on COM twist |upperRefYaw - visualWorldHeading| <= maxWaistTwistRad,
		// plus a hard capsule-relative envelope (<= 52 deg) so unholstering from 120-180 deg
		// off-camera can NEVER spin legs backwards or stretch torso skinning.
		// When weapon is lowered (useHeadingTwistRef), Starfield's chest tracks capsule heading
		// rather than cameraYaw, so clamp relative to curHeading instead of pulling toward camYaw.
		const float visHeading = Math::Wrap2Pi(curHeading + m_visualYawOffsetCw);
		const float twistRefYaw = useHeadingTwistRef ? curHeading : camYawRad;
		const float twistErrCw = Math::WrapPi(twistRefYaw - visHeading);
		const float maxTwist = std::clamp(maxWaistTwistRad, 0.70f, 1.55f);
		if (std::abs(twistErrCw) > maxTwist) {
			const float excess = twistErrCw - std::copysign(maxTwist, twistErrCw);
			m_visualYawOffsetCw = Math::WrapPi(m_visualYawOffsetCw + excess);
		}
		m_visualYawOffsetCw = std::clamp(m_visualYawOffsetCw, -kMaxCombatComFromCapRad, kMaxCombatComFromCapRad);
		return m_visualYawOffsetCw;
	}

	float OffsetRootBoneController::UpdateTravel(float capsuleHeadingRad, float targetCw, float deltaTime) noexcept
	{
		constexpr float kHalfLifeSec = 0.10f;  // Turns 90 degrees in about 0.3 s.
		constexpr float kFacingViewRad = 0.02f;
		SyncCapsuleHeading(capsuleHeadingRad);
		// Going from one side to the other leads past the view, never around the back.
		Math::ApproachCriticallyDamped(m_visualYawOffsetCw, m_visualYawVelCw, targetCw, kHalfLifeSec, std::clamp(deltaTime, 0.0f, 0.1f));
		m_turnedByTravel = std::abs(m_visualYawOffsetCw) > kFacingViewRad;
		return m_visualYawOffsetCw;
	}

	float OffsetRootBoneController::ClampCombatPelvisTwist(
		float capsuleHeadingRad,
		float camYawRad,
		float clipHipsYawCw,
		float maxPelvisTwistRad) noexcept
	{
		const float curHeading = Math::Wrap2Pi(capsuleHeadingRad);
		const float maxTwist = std::clamp(maxPelvisTwistRad, 0.60f, 1.35f);
		const float realPelvisWorldYaw = Math::Wrap2Pi(curHeading + m_visualYawOffsetCw + clipHipsYawCw);
		const float realWaistTwistCw = Math::WrapPi(camYawRad - realPelvisWorldYaw);
		if (std::abs(realWaistTwistCw) > maxTwist) {
			const float excess = realWaistTwistCw - std::copysign(maxTwist, realWaistTwistCw);
			m_visualYawOffsetCw = Math::WrapPi(m_visualYawOffsetCw + excess);
		}
		// Hard capsule-relative pelvis guard: never let real pelvis spin > 52 deg (0.91 rad) away
		// from Starfield's capsule/upper-body heading even if camera lags 120-180 deg off-axis.
		const float maxCapTwist = std::max(maxTwist, kMaxCombatComFromCapRad);
		const float capRelPelvisCw = Math::WrapPi(m_visualYawOffsetCw + clipHipsYawCw);
		if (std::abs(capRelPelvisCw) > maxCapTwist) {
			const float capExcess = capRelPelvisCw - std::copysign(maxCapTwist, capRelPelvisCw);
			m_visualYawOffsetCw = Math::WrapPi(m_visualYawOffsetCw - capExcess);
		}
		return m_visualYawOffsetCw;
	}

	float OffsetRootBoneController::UpdateTranslation(
		float          capX,
		float          capY,
		float          clipRootSpeedMps,
		float          playRate,
		OffsetRootMode mode,
		bool           allowWideLimit,
		float          deltaTime,
		const Config&  cfg,
		bool           isIdleOrStopping,
		const TurnTravel& turn) noexcept
	{
		const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
		if (!std::isfinite(capX) || !std::isfinite(capY)) {
			return PosOffsetMagnitude();
		}
		if (!m_hasPrevPos) {
			m_prevCapX = capX;
			m_prevCapY = capY;
			m_hasPrevPos = true;
			return PosOffsetMagnitude();
		}

		const float dCapX = capX - m_prevCapX;
		const float dCapY = capY - m_prevCapY;
		m_prevCapX = capX;
		m_prevCapY = capY;

		const float capDist = Math::FastHypot(dCapX, dCapY);
		// Guard against teleports / cell transitions (> 2.0 m in one frame).
		if (!std::isfinite(capDist) || capDist > 2.0f) {
			m_worldPosOffX = 0.0f;
			m_worldPosOffY = 0.0f;
			m_worldPosVelX = 0.0f;
			m_worldPosVelY = 0.0f;
			m_prevCapDirX = 0.0f;
			m_prevCapDirY = 0.0f;
			m_prevCapSpeed = 0.0f;
			m_hasPrevCapMotion = false;
			m_wallSlideHoldSec = 0.0f;
			m_activePosLimitM = 0.0f;
			m_turnRoom = 0.0f;
			return 0.0f;
		}

		if (m_wallSlideHoldSec > 0.0f) {
			m_wallSlideHoldSec = std::max(0.0f, m_wallSlideHoldSec - dt);
		}
		const float capSpeed = (dt > 1e-5f) ? (capDist / dt) : 0.0f;
		float curDirX = 0.0f;
		float curDirY = 0.0f;
		if (capDist > 1e-4f) {
			const float invCap = 1.0f / capDist;
			curDirX = dCapX * invCap;
			curDirY = dCapY * invCap;
			// Detect abrupt obstacle / wall-slide impacts (sudden >45% speed loss or >45 deg
			// lateral deflection in a single frame) so clipDist > capDist never launches the mesh
			// sideways along the wall slide vector.
			if (m_hasPrevCapMotion && m_prevCapSpeed > 0.80f) {
				const float dirDot = curDirX * m_prevCapDirX + curDirY * m_prevCapDirY;
				if (capSpeed < m_prevCapSpeed * 0.55f || dirDot < 0.70f) {
					m_wallSlideHoldSec = 0.16f;
				}
			}
			m_prevCapDirX = curDirX;
			m_prevCapDirY = curDirY;
			m_prevCapSpeed = capSpeed;
			m_hasPrevCapMotion = true;
		} else {
			m_prevCapSpeed = 0.0f;
			m_hasPrevCapMotion = false;
		}

		// A blocked capsule releases the body instead of letting the clip walk on. After an ordinary
		// turn the allowance closes gradually, or the next stride would snap back to the capsule.
		const bool blocked = m_wallSlideHoldSec > 0.0f || (capDist <= 1e-4f && Math::FastHypot(turn.velX, turn.velY) > 1.0f);
		const float turnShare = blocked || !cfg.followTurnTravel ? 0.0f : std::clamp(turn.weight, 0.0f, 1.0f);
		m_turnRoom = blocked ? 0.0f : std::max(turnShare, m_turnRoom * std::exp(-Math::kLn2 * dt / std::max(0.04f, cfg.posTravelHalfLifeSec)));
		if (turnShare > 0.0f) {
			m_worldPosOffX += turn.velX * dt - dCapX * turnShare;
			m_worldPosOffY += turn.velY * dt - dCapY * turnShare;
		}

		if (mode == OffsetRootMode::kAccumulate && dt > 1e-5f) {
			// Wall-safe accumulation: only absorb clip-vs-capsule speed difference while the
			// capsule is actually translating; bound forward lead (clipDist > capDist) so sliding
			// along walls or decelerating into turns never shoves the mesh ahead of the capsule.
			if (capDist > 1e-4f && std::isfinite(clipRootSpeedMps) && std::isfinite(playRate)) {
				const float clipDist = std::max(0.0f, clipRootSpeedMps * playRate) * dt;
				float deltaDist = clipDist - capDist;
				if (deltaDist > 0.0f) {
					if (m_wallSlideHoldSec > 0.0f) {
						deltaDist = 0.0f;
					} else {
						const float fwdProj = m_worldPosOffX * curDirX + m_worldPosOffY * curDirY;
						const float fwdHeadroom = 1.0f - Math::Smoothstep(0.055f, 0.095f, fwdProj);
						deltaDist = std::min({ deltaDist, 0.80f * dt, capDist * 1.15f }) * fwdHeadroom;
					}
				}
				m_worldPosOffX += curDirX * deltaDist * (1.0f - turnShare);
				m_worldPosOffY += curDirY * deltaDist * (1.0f - turnShare);
			}
			const float hl = std::lerp(isIdleOrStopping ? cfg.posIdleStopHalfLifeSec : cfg.posAccumulateHalfLifeSec, cfg.posTravelHalfLifeSec, m_turnRoom);
			if (m_worldPosOffX != 0.0f || m_worldPosVelX != 0.0f || m_worldPosOffY != 0.0f || m_worldPosVelY != 0.0f) {
				const auto cPos = Math::CritDampCoeffs::Make(hl, dt);
				Math::ApproachCriticallyDamped(m_worldPosOffX, m_worldPosVelX, 0.0f, cPos);
				Math::ApproachCriticallyDamped(m_worldPosOffY, m_worldPosVelY, 0.0f, cPos);
			}
		} else if (dt > 1e-5f) {
			// Steady cruise / idle / settled stop (Interpolate mode): bleed any residual offset cleanly to (0, 0).
			if (m_worldPosOffX != 0.0f || m_worldPosVelX != 0.0f || m_worldPosOffY != 0.0f || m_worldPosVelY != 0.0f) {
				const float hl = std::lerp(isIdleOrStopping ? cfg.posIdleStopHalfLifeSec : cfg.posInterpolateHalfLifeSec, cfg.posTravelHalfLifeSec, m_turnRoom);
				const auto cPos = Math::CritDampCoeffs::Make(hl, dt);
				Math::ApproachCriticallyDamped(m_worldPosOffX, m_worldPosVelX, 0.0f, cPos);
				Math::ApproachCriticallyDamped(m_worldPosOffY, m_worldPosVelY, 0.0f, cPos);
			}
		}

		// Radial C1-continuous soft-knee clamp with smooth downward limit contraction so
		// leaving a wide-limit turn/stop into cruise/idle never causes a 1-frame snap.
		const float restLimit = allowWideLimit
			? cfg.maxPosOffsetTurnM
			: (isIdleOrStopping ? cfg.maxPosOffsetIdleM : cfg.maxPosOffsetNormalM);
		const float targetLimit = std::lerp(restLimit, std::max(restLimit, cfg.maxPosOffsetTravelM), m_turnRoom);
		if (m_activePosLimitM <= 1e-4f || targetLimit >= m_activePosLimitM) {
			m_activePosLimitM = targetLimit;
		} else if (dt > 1e-5f) {
			const float shrinkAlpha = 1.0f - std::exp(-Math::kLn2 * dt / std::max(0.04f, cfg.posIdleStopHalfLifeSec));
			m_activePosLimitM += (targetLimit - m_activePosLimitM) * shrinkAlpha;
			if (m_activePosLimitM - targetLimit < 1e-4f) {
				m_activePosLimitM = targetLimit;
			}
		}
		const float limit = m_activePosLimitM;
		if (m_worldPosOffX == 0.0f && m_worldPosOffY == 0.0f &&
		    m_worldPosVelX == 0.0f && m_worldPosVelY == 0.0f) {
			return 0.0f;
		}
		float mag = Math::FastHypot(m_worldPosOffX, m_worldPosOffY);
		if (mag > limit * 0.75f && mag > 1e-5f) {
			const float clamped = Math::SoftClampKnee(mag, limit * 0.75f, limit);
			const float scale = clamped / mag;
			m_worldPosOffX *= scale;
			m_worldPosOffY *= scale;
			m_worldPosVelX *= scale;
			m_worldPosVelY *= scale;
			mag = clamped;
		} else if (mag < 1e-4f && (m_worldPosVelX * m_worldPosVelX + m_worldPosVelY * m_worldPosVelY) < 1e-6f) {
			m_worldPosOffX = 0.0f;
			m_worldPosOffY = 0.0f;
			m_worldPosVelX = 0.0f;
			m_worldPosVelY = 0.0f;
			mag = 0.0f;
		}
		return mag;
	}

	void OffsetRootBoneController::ApplyToPose(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		int                                       comJoint) const noexcept
	{
		if (comJoint < 0 || static_cast<std::size_t>(comJoint) >= ioPose.size()) {
			return;
		}
		if (std::abs(m_visualYawOffsetCw) >= 1e-5f) {
			auto& com = ioPose[static_cast<std::size_t>(comJoint)];
			const float zAngleCcw = -m_visualYawOffsetCw;
			float qOff[4];
			Math::QuatYawZ(zAngleCcw, qOff);

			Math::RotateXY(zAngleCcw, com.pos);
			float newRot[4];
			Math::QuatMul(qOff, com.rot, newRot);
			for (int k = 0; k < 4; ++k) {
				com.rot[k] = newRot[k];
			}
		}
	}

	void OffsetRootBoneController::ApplyTranslationToPose(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		int                                       comJoint,
		float                                     capsuleHeadingRad) const noexcept
	{
		if (comJoint < 0 || static_cast<std::size_t>(comJoint) >= ioPose.size()) {
			return;
		}
		if (std::abs(m_worldPosOffX) < 1e-5f && std::abs(m_worldPosOffY) < 1e-5f) {
			return;
		}
		const float c = std::cos(capsuleHeadingRad);
		const float s = std::sin(capsuleHeadingRad);
		auto& com = ioPose[static_cast<std::size_t>(comJoint)];
		com.pos[0] += m_worldPosOffX * c - m_worldPosOffY * s;
		com.pos[1] += m_worldPosOffX * s + m_worldPosOffY * c;
	}
}
