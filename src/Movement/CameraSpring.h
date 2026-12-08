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
			float forwardHalfLifeSec = 0.026f;  // smooth zero-overshoot elastic pull-back & settle on stops/180s
			float lateralHalfLifeSec = 0.024f;  // silky carve smoothing on lateral cuts
			float verticalHalfLifeSec = 0.032f; // softens vertical step/slope bumps
			float maxForwardLagM = 0.24f;       // output-only soft clamp (never mutates internal damper state!)
			float maxLateralLagM = 0.14f;       // tight safety ceiling in camera left/right axis
			float maxVerticalLagM = 0.050f;     // tight safety ceiling vertically
			float wallFadeNearM = 1.25f;        // zero lag when camera pulled tight against indoor wall
			float wallFadeFarM = 2.25f;         // full lag when open outdoor framing
			float teleportDistM = 2.5f;         // instant reset on fast-travel / cell change
			float disableFadeHalfLifeSec = 0.06f;
		};

		void Reset() noexcept
		{
			_initialized = false;
			_offX = _offY = _offZ = 0.0f;
			_prevPivot = {};
			_blendAlpha = 0.0f;
		}

		// Steps zero-overshoot exponential camera pivot lag on `a_playerPos` in camera-local (right,
		// forward, up) axes and returns the soft-clamped world-space lag offset to add onto `a_rawCamPos`.
		// Because SoftClamp applies strictly to the output (never mutating internal damper state) and there
		// is no 2nd-order velocity term, high-speed 6.35 m/s sprint stops & 180-deg reversals settle C1
		// monotonically with ZERO sawtooth clipping and ZERO spring-lunge overshoot!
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
				return {};
			}

			// Smoothly fade lag out when disabled (drawing weapon, 1P, F6 OFF) -> zero pop!
			constexpr float kLn2 = 0.69314718056f;
			const float targetAlpha = a_active ? 1.0f : 0.0f;
			const float alphaRate = 1.0f - std::exp(-kLn2 * dt / std::max(0.02f, a_cfg.disableFadeHalfLifeSec));
			_blendAlpha += (targetAlpha - _blendAlpha) * alphaRate;

			if (_blendAlpha < 1e-3f && !a_active) {
				_offX = _offY = _offZ = 0.0f;
				_blendAlpha = 0.0f;
				return {};
			}

			// Wall-proximity safety attenuation: fade lag down when indoor collision pulls camera close.
			const float camDx = a_rawCamPos.x - a_playerPos.x;
			const float camDy = a_rawCamPos.y - a_playerPos.y;
			const float camDist = std::sqrt(camDx * camDx + camDy * camDy);
			const float wallScale = std::clamp(
				(camDist - a_cfg.wallFadeNearM) / std::max(0.1f, a_cfg.wallFadeFarM - a_cfg.wallFadeNearM),
				0.0f, 1.0f);
			const float effScale = _blendAlpha * wallScale;

			// Maintain lag offset = dampedPivot - rawPivot in world space:
			// When player moves by dPivot, the damped pivot trails by -dPivot and decays exponentially to 0.
			_offX -= dPivotX;
			_offY -= dPivotY;
			_offZ -= dPivotZ;

			// Rotate offset into camera-local axes (Right = (cosY, -sinY), Forward = (sinY, cosY)).
			const float c = std::cos(a_camWorldYawRad);
			const float s = std::sin(a_camWorldYawRad);

			float locLat = _offX * c - _offY * s;
			float locFwd = _offX * s + _offY * c;

			// Exact zero-overshoot exponential decay on each independent GASP camera axis.
			locLat *= std::exp(-kLn2 * dt / std::max(0.01f, a_cfg.lateralHalfLifeSec));
			locFwd *= std::exp(-kLn2 * dt / std::max(0.01f, a_cfg.forwardHalfLifeSec));
			_offZ *= std::exp(-kLn2 * dt / std::max(0.01f, a_cfg.verticalHalfLifeSec));

			// Guard only against pathological wind-up far beyond steady-state sprint lag.
			locLat = std::clamp(locLat, -a_cfg.maxLateralLagM * 3.0f, a_cfg.maxLateralLagM * 3.0f);
			locFwd = std::clamp(locFwd, -a_cfg.maxForwardLagM * 3.0f, a_cfg.maxForwardLagM * 3.0f);
			_offZ = std::clamp(_offZ, -a_cfg.maxVerticalLagM * 3.0f, a_cfg.maxVerticalLagM * 3.0f);

			// Store un-clamped internal state in world space so steady-state sprint never hits sawtooth clipping.
			_offX = locLat * c + locFwd * s;
			_offY = -locLat * s + locFwd * c;

			// Apply SoftClamp strictly on the returned output offset so camera never clips walls.
			const float outLat = SoftClamp(locLat, a_cfg.maxLateralLagM);
			const float outFwd = SoftClamp(locFwd, a_cfg.maxForwardLagM);
			const float outZ = SoftClamp(_offZ, a_cfg.maxVerticalLagM);
			const float outX = outLat * c + outFwd * s;
			const float outY = -outLat * s + outFwd * c;

			return {
				outX * effScale,
				outY * effScale,
				outZ * effScale,
			};
		}

		[[nodiscard]] float OffsetMagnitudeM() const noexcept
		{
			return std::sqrt(_offX * _offX + _offY * _offY + _offZ * _offZ);
		}

	private:
		[[nodiscard]] static float SoftClamp(float a_val, float a_limit) noexcept
		{
			if (a_limit <= 1e-4f) return 0.0f;
			return a_limit * std::tanh(a_val / a_limit);
		}

		bool       _initialized = false;
		float      _offX = 0.0f, _offY = 0.0f, _offZ = 0.0f;
		CameraVec3 _prevPivot{};
		float      _blendAlpha = 0.0f;
	};
}
