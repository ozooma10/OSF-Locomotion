#include "Animation/TerrainFootFilter.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Animation
{
	TerrainProbeHit RestingFootFloor::Choose(const RigMath::Vec3& probeWorld, const TerrainProbeHit& found, double nowSec) noexcept
	{
		const double restedSec = nowSec - m_restSinceSec;
		if (restedSec < 0.0 || RigMath::Length(probeWorld - m_restWorld) > kRestRadiusM) {
			m_restWorld = probeWorld;
			m_restSinceSec = nowSec;
			m_floor = found;
			return m_floor;
		}
		const bool crossedEdge = !found.valid || std::abs(found.groundWorldZ - m_floor.groundWorldZ) > kStepM;
		if (restedSec < kSettleSec || !m_floor.valid || !crossedEdge) {
			m_floor = found;
		}
		return m_floor;
	}

	void TerrainFootState::DecayAirborne(float dt, float footRotDecay) noexcept
	{
		hasTerrain = true;
		Math::DecayCriticallyDamped(terrainZ, terrainZVel, 0.036f, dt);
		rawTerrainZ = terrainZ;
		if (std::abs(terrainZ) < 0.0015f && std::abs(terrainZVel) < 0.01f) {
			terrainZ = 0.0f;
			rawTerrainZ = 0.0f;
			terrainZVel = 0.0f;
		}
		terrainNormal = RigMath::Normalize({
			terrainNormal.x * footRotDecay,
			terrainNormal.y * footRotDecay,
			1.0f + (terrainNormal.z - 1.0f) * footRotDecay,
		}, { 0.0f, 0.0f, 1.0f });
	}

	void UpdateTerrainFootSample(
		TerrainFootState&          st,
		const TerrainFootSample&   sample,
		float                      contact,
		float                      footLockWeight,
		const TerrainFilterParams& params) noexcept
	{
		const float dt = params.deltaTime;
		const float rapidDesc = std::clamp(params.rapidDescentBlend, 0.0f, 1.0f);
		const auto  slope = sample.valid ? SlopeOf(sample.normalLocal) : RigMath::Vec3{};
		float targetZ = 0.0f;
		float cliffSupport = 1.0f;
		if (sample.valid) {
			const float rawZ = sample.groundLocalZ;
			const float ledgeZ = rawZ - std::min(RigMath::Dot(slope, sample.probeLocal), 0.0f);
			if (ledgeZ < -params.maxWalkableDropOffM) {
				// Foot overhanging a cliff/dropoff deeper than a walkable stair/curb (> 28 cm):
				// smoothly fade downward pull & normal tilt toward neutral before the ray misses at -0.65 m
				// so edges never crush the pelvis to 0.60 m, drag feet below the capsule, or snap on ray miss.
				cliffSupport = 1.0f - Math::Smoothstep(params.maxWalkableDropOffM, params.cliffDropOffFadeEndM, -ledgeZ);
				targetZ = std::max(rawZ, -params.maxWalkableDropOffM) * cliffSupport;
			} else {
				targetZ = std::clamp(rawZ, -params.maxTerrainFootOffsetM, params.maxTerrainFootOffsetM);
			}
			// While the capsule itself is actively sliding/dropping down a steep edge (vz < -1.6 m/s),
			// attenuate negative (downward) terrain pull so the leading foot never dives beneath the
			// descending capsule, while keeping positive (uphill ledge-clearance) hits fully active.
			if (targetZ < 0.0f && rapidDesc > 1e-3f) {
				targetZ *= (1.0f - 0.85f * rapidDesc);
			}
		}
		if (st.hasTerrain) {
			// A boot that moves along a slope takes the change in height at once. Only steps need smoothing.
			const float climb = targetZ - st.rawTerrainZ;
			const float ramp = RigMath::Dot(slope, sample.probeLocal - st.probe);
			if (climb * ramp > 0.0f) st.terrainZ += std::copysign(std::min(std::abs(climb), std::abs(ramp)), climb);
		}
		st.probe = sample.probeLocal;
		if (st.hasTerrain && params.validCapZStep) {
			// Only a planted/locked foot stands on a fixed world tread (where actor-local Z
			// drifts by -deltaCapZ each frame). Shift only toward targetZ without overshooting
			// so clamped open-riser troughs (-0.22 m) or rising steps never get dragged away!
			const float worldPinW = std::clamp(std::max(contact, footLockWeight), 0.0f, 1.0f);
			const float feed = -params.deltaCapZ * worldPinW;
			if ((targetZ - st.terrainZ) * feed > 0.0f) {
				const float shiftedZ = st.terrainZ + feed;
				st.terrainZ = (feed > 0.0f) ? std::min(targetZ, shiftedZ) : std::max(targetZ, shiftedZ);
			}
		}
		st.rawTerrainZ = targetZ;
		RigMath::Vec3 targetN{ 0.0f, 0.0f, 1.0f };
		if (sample.valid && sample.normalLocal.IsFinite() && sample.normalLocal.z > 0.45f) {
			if (std::abs(sample.normalLocal.x) > 1e-6f || std::abs(sample.normalLocal.y) > 1e-6f) {
				targetN = RigMath::Normalize(sample.normalLocal, { 0.0f, 0.0f, 1.0f });
				if (cliffSupport < 0.999f) {
					targetN = RigMath::Normalize({
						targetN.x * cliffSupport,
						targetN.y * cliffSupport,
						1.0f + (targetN.z - 1.0f) * cliffSupport,
					}, { 0.0f, 0.0f, 1.0f });
				}
				// Clamp surface normal tilt to maxAnkleTiltRad (~32 deg) so ankles stay anatomical.
				if (targetN.z < 0.9999f) {
					const float cosMax = std::cos(params.maxAnkleTiltRad);
					if (targetN.z < cosMax) {
						const float xyLen = std::sqrt(targetN.x * targetN.x + targetN.y * targetN.y);
						if (xyLen > 1e-5f) {
							const float sinMax = std::sin(params.maxAnkleTiltRad);
							targetN.x = (targetN.x / xyLen) * sinMax;
							targetN.y = (targetN.y / xyLen) * sinMax;
							targetN.z = cosMax;
						}
					}
				}
			}
		}
		if (!st.hasTerrain && sample.valid) {
			st.terrainZ = targetZ;
			st.terrainZVel = 0.0f;
			st.terrainNormal = targetN;
			st.hasTerrain = true;
		} else {
			const float prevTerrZ = st.terrainZ;
			// Rising onto a walkable stair riser while moving needs responsive yet smooth upward
			// tracking (30 ms / 3.2 m/s clears 19 cm risers cleanly with zero single-frame
			// 15-25 cm teleports). Allow planted feet up to 34 cm (steep downhill rear treads)
			// while keeping mid-air swing curb hits (> 24 cm) on the gentle 44 ms / 2.8 m/s glide.
			const bool movingNotLanding = (params.actualSpeedMps > 0.35f) && !params.clampAnkleFloor;
			const bool risingOntoStep = movingNotLanding && (targetZ > prevTerrZ) &&
				((targetZ <= 0.24f) ||
				 (targetZ <= 0.28f && (params.uphillMove > 0.15f || contact > 0.25f)) ||
				 (targetZ <= 0.34f && contact > 0.45f));
			const float terrHl = risingOntoStep ? 0.030f : 0.044f;
			Math::ApproachCriticallyDamped(st.terrainZ, st.terrainZVel, targetZ, terrHl, dt);
			if (dt > 1e-5f) {
				const float maxRate = risingOntoStep ? 3.2f : 2.8f;
				const float maxStep = maxRate * dt;
				const float dz = st.terrainZ - prevTerrZ;
				if (std::abs(dz) > maxStep) {
					const float clampedDz = std::copysign(maxStep, dz);
					st.terrainZ = prevTerrZ + clampedDz;
					st.terrainZVel = clampedDz / dt;
				}
			}
			if (targetZ == 0.0f && std::abs(st.terrainZ) < 1e-5f && std::abs(st.terrainZVel) < 1e-4f) {
				st.terrainZ = 0.0f;
				st.terrainZVel = 0.0f;
			}
			if (std::abs(targetN.x - st.terrainNormal.x) > 1e-6f ||
			    std::abs(targetN.y - st.terrainNormal.y) > 1e-6f ||
			    std::abs(targetN.z - st.terrainNormal.z) > 1e-6f) {
				const float nAlpha = Math::ExpAlpha(dt, 0.045f);
				st.terrainNormal = RigMath::Normalize({
					st.terrainNormal.x + (targetN.x - st.terrainNormal.x) * nAlpha,
					st.terrainNormal.y + (targetN.y - st.terrainNormal.y) * nAlpha,
					st.terrainNormal.z + (targetN.z - st.terrainNormal.z) * nAlpha,
				}, { 0.0f, 0.0f, 1.0f });
			} else {
				st.terrainNormal = targetN;
			}
		}
	}
}
