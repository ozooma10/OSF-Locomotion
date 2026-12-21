#pragma once

// Per-foot Starfield terrain raycast samples and smoothed ground-height / normal filtering.

#include "Telemetry/RigMath.h"

#include <cmath>

namespace OSF::Locomotion::Animation
{
	// Per-foot terrain ground hit sample expressed in actor-local space (from Starfield CastFootIKRay).
	struct TerrainFootSample
	{
		bool          valid = false;
		float         groundLocalZ = 0.0f;               // ground height relative to actor root Z (0 = flat)
		RigMath::Vec3 normalLocal{ 0.0f, 0.0f, 1.0f };   // unit walkable surface normal in actor-local space
	};

	struct TerrainInput
	{
		TerrainFootSample left{};
		TerrainFootSample right{};
	};

	struct TerrainFootState
	{
		bool          hasTerrain = false;
		float         terrainZ = 0.0f;
		float         rawTerrainZ = 0.0f;
		float         terrainZVel = 0.0f;
		float         slopeContact = 0.0f;   // 16 ms smoothed contact for slopeDesiredZ (eliminates 30 fps contact slams)
		RigMath::Vec3 terrainNormal{ 0.0f, 0.0f, 1.0f };

		void ResetToFlat() noexcept
		{
			hasTerrain = true;
			terrainZ = 0.0f;
			rawTerrainZ = 0.0f;
			terrainZVel = 0.0f;
			slopeContact = 0.0f;
			terrainNormal = { 0.0f, 0.0f, 1.0f };
		}

		[[nodiscard]] bool HasResidual() const noexcept
		{
			return std::abs(terrainZ) > 0.0015f ||
			       std::abs(terrainZVel) > 1e-3f ||
			       terrainNormal.z < 0.9995f;
		}

		void DecayAirborne(float dt, float decay, float footRotDecay) noexcept;
	};

	struct TerrainFilterParams
	{
		float deltaTime = 0.0f;
		float deltaCapZ = 0.0f;
		bool  validCapZStep = false;
		float rapidDescentBlend = 0.0f;
		float maxWalkableDropOffM = 0.28f;
		float cliffDropOffFadeEndM = 0.44f;
		float maxTerrainFootOffsetM = 0.42f;
		float maxAnkleTiltRad = 0.56f;
		float actualSpeedMps = 0.0f;
		float uphillMove = 0.0f;
		bool  clampAnkleFloor = false;
	};

	void UpdateTerrainFootSample(
		TerrainFootState&          st,
		const TerrainFootSample&   sample,
		float                      contact,
		float                      footLockWeight,
		const TerrainFilterParams& params) noexcept;
}
