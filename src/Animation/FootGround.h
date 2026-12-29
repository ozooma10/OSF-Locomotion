#pragma once

// Finds the floor under each foot. The caller casts the rays, so the offline player shares these rules with the game.

#include "Animation/FootLockIK.h"
#include "Math/Vec2.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace OSF::Locomotion::Animation
{
	struct FootRay
	{
		std::size_t   foot = 0u;
		RigMath::Vec3 from{};       // At the height of the actor root.
		float         upM = 0.0f;
		bool          isAhead = false;  // Looks for a step in front of the boot.
	};

	struct FootGroundInput
	{
		const RigMath::Transform& actorWorld;
		const LegFkSnapshot&      left;
		const LegFkSnapshot&      right;
		RigMath::Vec3             strideDirLocal{};
		float                     contactL = 0.0f;
		float                     contactR = 0.0f;
		float                     speedMps = 0.0f;
		float                     travelSlopeRad = 0.0f;
		float                     penetrationM = 0.0f;  // How far a landing has already raised the body.
		bool                      isGrounded = true;
		const std::array<Math::Vec2, 2>* ownFeet = nullptr;  // In the world, if neither the clips nor the pins place them.
	};

	struct FootGround
	{
		TerrainInput  terrain{};
		bool          hasNormal = false;
		RigMath::Vec3 normalWorld{ 0.0f, 0.0f, 1.0f };
	};

	// `cast` takes a FootRay and returns a TerrainProbeHit.
	template <class Cast>
	[[nodiscard]] FootGround FindFootGround(const FootLockController& footLock, const FootGroundInput& in, Cast&& cast)
	{
		const auto& root = in.actorWorld;
		const LegFkSnapshot* const legs[]{ &in.left, &in.right };
		RigMath::Vec3   feet[2], probes[2];
		float           up[2];
		TerrainProbeHit hits[2];
		for (std::size_t i = 0; i < 2u; ++i) {
			feet[i] = RigMath::TransformPoint(root, legs[i]->footPos);
			if (in.ownFeet) {
				feet[i].x = (*in.ownFeet)[i].x;
				feet[i].y = (*in.ownFeet)[i].y;
			}
			probes[i] = { feet[i].x, feet[i].y, root.pos.z };
			float pinX = 0.0f, pinY = 0.0f;
			if (!in.ownFeet && footLock.TryGetLockedFootWorldXY(i, pinX, pinY) && std::hypot(pinX - feet[i].x, pinY - feet[i].y) < 0.45f) {
				probes[i].x = pinX;
				probes[i].y = pinY;
			}
			up[i] = std::clamp(std::max(legs[i]->footPos.z + 0.28f, footLock.FootTerrainZ(i) + 0.45f), 0.50f, 0.92f);
			hits[i] = cast(FootRay{ .foot = i, .from = probes[i], .upM = up[i] });
		}

		// Forefoot stair-nose look-ahead while climbing so swinging boots clear risers ahead of the ankle ray.
		const auto isRaised = [&](const TerrainProbeHit& hit) { return hit.valid && hit.groundWorldZ - root.pos.z > 0.04f; };
		if (in.speedMps > 0.45f && in.isGrounded && !in.ownFeet &&
		    (in.travelSlopeRad > 0.06f || footLock.IsUphillClimbing() || isRaised(hits[0]) || isRaised(hits[1]))) {
			const auto& stride = in.strideDirLocal;
			const auto  strideWorld = RigMath::Normalize({
				root.row0.x * stride.x + root.row1.x * stride.y,
				root.row0.y * stride.x + root.row1.y * stride.y,
				0.0f,
			}, { 0.0f, 1.0f, 0.0f });
			const float contacts[]{ in.contactL, in.contactR };
			for (std::size_t i = 0; i < 2u; ++i) {
				float pinX = 0.0f, pinY = 0.0f;
				if (footLock.TryGetLockedFootWorldXY(i, pinX, pinY)) continue;
				const auto& leg = *legs[i];
				const float ahead = (leg.footPos.x - leg.hipsPos.x) * stride.x + (leg.footPos.y - leg.hipsPos.y) * stride.y;
				const float aheadW = Math::Smoothstep(-0.04f, 0.08f, ahead);
				if (aheadW <= 1e-3f) continue;
				const float swingW = 1.0f - Math::Smoothstep(0.05f, 0.50f, contacts[i]);
				const float lowSwingW = 1.0f - Math::Smoothstep(0.24f, 0.36f, leg.footPos.z);
				const float lookAheadM = 0.065f + 0.060f * (swingW * lowSwingW);
				const TerrainProbeHit toe = cast(FootRay{
					.foot = i,
					.from = { feet[i].x + strideWorld.x * lookAheadM, feet[i].y + strideWorld.y * lookAheadM, root.pos.z },
					.upM = up[i],
					.isAhead = true,
				});
				if (!toe.valid || toe.normalWorld.z <= 0.72f) continue;
				auto&       hit = hits[i];
				const auto  slope = hit.valid ? SlopeOf(hit.normalWorld) : RigMath::Vec3{};
				const float base = (hit.valid ? hit.groundWorldZ : root.pos.z) + RigMath::Dot(slope, strideWorld) * lookAheadM;
				const float rise = toe.groundWorldZ - base;
				if (rise <= 0.02f || rise > 0.27f) continue;
				hit.groundWorldZ = (hit.valid ? hit.groundWorldZ : root.pos.z) + rise * aheadW;
				hit.valid = true;
				if (contacts[i] < 0.50f && aheadW > 0.50f) hit.normalWorld = toe.normalWorld;
			}
		}

		// Bound downward ray depth on open-riser uphill staircases.
		const float lowestZ = std::lerp(-0.42f, -0.22f, Math::Smoothstep(0.12f, 0.22f, in.travelSlopeRad));
		const auto sample = [&](std::size_t i) -> TerrainFootSample {
			const auto& hit = hits[i];
			if (!hit.valid) return {};
			const auto  local = RigMath::InversePoint(root, { probes[i].x, probes[i].y, hit.groundWorldZ });
			const auto  normal = RigMath::Normalize({
				RigMath::Dot(hit.normalWorld, root.row0),
				RigMath::Dot(hit.normalWorld, root.row1),
				RigMath::Dot(hit.normalWorld, root.row2),
			}, { 0.0f, 0.0f, 1.0f });
			const RigMath::Vec3 probe{ local.x, local.y, 0.0f };
			return {
				.valid = true,
				.groundLocalZ = std::max(local.z - in.penetrationM, std::min(lowestZ, RigMath::Dot(SlopeOf(normal), probe))),
				.normalLocal = normal,
				.probeLocal = probe,
			};
		};
		FootGround out{ .terrain = { sample(0u), sample(1u) }, .hasNormal = hits[0].valid || hits[1].valid };
		if (hits[0].valid && hits[1].valid) {
			out.normalWorld = RigMath::Normalize(hits[0].normalWorld + hits[1].normalWorld, { 0.0f, 0.0f, 1.0f });
		} else if (out.hasNormal) {
			out.normalWorld = hits[0].valid ? hits[0].normalWorld : hits[1].normalWorld;
		}
		return out;
	}
}
