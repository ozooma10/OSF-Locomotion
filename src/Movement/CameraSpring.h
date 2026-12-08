#pragma once

// Engine-free UE 5.8 GASP-style spring-damped third-person camera follow controller
// (CameraAsset_SandboxCharacter Forward/Lateral/Vertical damping equivalent).
//
// Operates strictly on world-space camera translation (leaving mouse yaw/pitch 100% crisp
// and zero-lag!), with automatic wall-proximity fade, smooth enable/disable transitions,
// and instant snap on teleports or cell loads.

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Movement
{
	struct CameraVec3
	{
		float x = 0.0f;
		float y = 0.0f;
		float z = 0.0f;
	};

	class CameraSpringController
	{
	public:
		struct Config
		{
			float forwardHalfLifeSec = 0.065f;  // crisp elastic pull-back on starts / catch-up on stops & 180s
			float lateralHalfLifeSec = 0.055f;  // silky carve smoothing on lateral cuts
			float verticalHalfLifeSec = 0.080f; // softens vertical step/slope bumps
			float maxForwardLagM = 0.14f;       // tight safety ceiling in camera forward/back axis
			float maxLateralLagM = 0.10f;       // tight safety ceiling in camera left/right axis
			float maxVerticalLagM = 0.045f;     // tight safety ceiling vertically
			float wallFadeNearM = 1.25f;        // zero lag when camera pulled tight against indoor wall
			float wallFadeFarM = 2.25f;         // full lag when open outdoor framing
			float teleportDistM = 2.5f;         // instant reset on fast-travel / cell change
			float disableFadeHalfLifeSec = 0.06f;
		};

		void Reset() noexcept
		{
			_initialized = false;
			_offX = _offY = _offZ = 0.0f;
			_velX = _velY = _velZ = 0.0f;
			_prevPivot = {};
			_blendAlpha = 0.0f;
		}

		// Steps critically-damped camera pivot lag on `a_playerPos` in camera-local (right, forward, up)
		// axes and returns the world-space translational lag offset to add onto `a_rawCamPos`.
		// Because damping tracks `a_playerPos` (NOT `a_rawCamPos`), orbiting the mouse while standing
		// has 0.000 m lag (razor-sharp mouse look!), while running/stopping/180-pivoting gets exact
		// UE 5.8 GASP elastic camera follow!
		[[nodiscard]] CameraVec3 ComputeLagOffset(
			const CameraVec3& a_playerPos,
			const CameraVec3& a_rawCamPos,
			float             a_camWorldYawRad,
			bool              a_active,
			float             a_dt,
			const Config&     a_cfg = {}) noexcept
		{
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			if (!_initialized || dt <= 1e-5f) {
				_prevPivot = a_playerPos;
				_offX = _offY = _offZ = 0.0f;
				_velX = _velY = _velZ = 0.0f;
				_blendAlpha = a_active ? 1.0f : 0.0f;
				_initialized = true;
				return {};
			}

			const float dPivotX = a_playerPos.x - _prevPivot.x;
			const float dPivotY = a_playerPos.y - _prevPivot.y;
			const float dPivotZ = a_playerPos.z - _prevPivot.z;
			const float jumpDist = std::sqrt(dPivotX * dPivotX + dPivotY * dPivotY + dPivotZ * dPivotZ);
			_prevPivot = a_playerPos;

			if (!std::isfinite(jumpDist) || jumpDist > a_cfg.teleportDistM) {
				_offX = _offY = _offZ = 0.0f;
				_velX = _velY = _velZ = 0.0f;
				return {};
			}

			// Smoothly fade lag out when disabled (drawing weapon, 1P, F5/F6 OFF) -> zero pop!
			constexpr float kLn2 = 0.69314718056f;
			const float targetAlpha = a_active ? 1.0f : 0.0f;
			const float alphaRate = 1.0f - std::exp(-kLn2 * dt / std::max(0.02f, a_cfg.disableFadeHalfLifeSec));
			_blendAlpha += (targetAlpha - _blendAlpha) * alphaRate;

			if (_blendAlpha < 1e-3f && !a_active) {
				_offX = _offY = _offZ = 0.0f;
				_velX = _velY = _velZ = 0.0f;
				_blendAlpha = 0.0f;
				return {};
			}

			// Wall-proximity safety attenuation: fade lag down when indoor collision pulls camera close.
			const float camDist = std::hypot(a_rawCamPos.x - a_playerPos.x, a_rawCamPos.y - a_playerPos.y);
			const float wallScale = std::clamp(
				(camDist - a_cfg.wallFadeNearM) / std::max(0.1f, a_cfg.wallFadeFarM - a_cfg.wallFadeNearM),
				0.0f, 1.0f);
			const float effScale = _blendAlpha * wallScale;

			// Maintain lag offset = dampedPivot - rawPivot in world space:
			// When player moves by dPivot, the damped pivot trails by -dPivot and springs back smoothly.
			_offX -= dPivotX;
			_offY -= dPivotY;
			_offZ -= dPivotZ;

			// Rotate offset & velocity into camera-local axes (Right = (cosY, -sinY), Forward = (sinY, cosY)).
			const float c = std::cos(a_camWorldYawRad);
			const float s = std::sin(a_camWorldYawRad);

			float locLat = _offX * c - _offY * s;
			float locFwd = _offX * s + _offY * c;
			float locVelLat = _velX * c - _velY * s;
			float locVelFwd = _velX * s + _velY * c;

			// Exact analytical critically-damped spring toward 0 on each independent GASP camera axis.
			DecayCriticallyDamped(locLat, locVelLat, a_cfg.lateralHalfLifeSec, dt);
			DecayCriticallyDamped(locFwd, locVelFwd, a_cfg.forwardHalfLifeSec, dt);
			DecayCriticallyDamped(_offZ, _velZ, a_cfg.verticalHalfLifeSec, dt);

			// Soft-clamp each axis to strict safety bounds so camera never clips walls or loses framing.
			locLat = SoftClamp(locLat, a_cfg.maxLateralLagM);
			locFwd = SoftClamp(locFwd, a_cfg.maxForwardLagM);
			_offZ = SoftClamp(_offZ, a_cfg.maxVerticalLagM);

			// Transform back to world space.
			_offX = locLat * c + locFwd * s;
			_offY = -locLat * s + locFwd * c;
			_velX = locVelLat * c + locVelFwd * s;
			_velY = -locVelLat * s + locVelFwd * c;

			return {
				_offX * effScale,
				_offY * effScale,
				_offZ * effScale,
			};
		}

		[[nodiscard]] float OffsetMagnitudeM() const noexcept
		{
			return std::sqrt(_offX * _offX + _offY * _offY + _offZ * _offZ);
		}

	private:
		static void DecayCriticallyDamped(float& x, float& v, float a_halfLife, float a_dt) noexcept
		{
			constexpr float kLn2 = 0.69314718056f;
			const float y = (2.0f * kLn2) / std::max(0.01f, a_halfLife);
			const float j1 = v + x * y;
			const float e = std::exp(-y * a_dt);
			x = e * (x + j1 * a_dt);
			v = e * (v - j1 * y * a_dt);
		}

		[[nodiscard]] static float SoftClamp(float a_val, float a_limit) noexcept
		{
			if (a_limit <= 1e-4f) return 0.0f;
			return a_limit * std::tanh(a_val / a_limit);
		}

		bool       _initialized = false;
		float      _offX = 0.0f, _offY = 0.0f, _offZ = 0.0f;
		float      _velX = 0.0f, _velY = 0.0f, _velZ = 0.0f;
		CameraVec3 _prevPivot{};
		float      _blendAlpha = 0.0f;
	};
}
