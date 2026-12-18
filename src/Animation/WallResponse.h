#pragma once

#include "Animation/PoseWarping.h"
#include "Math/LocomotionMath.h"

namespace OSF::Locomotion::Animation
{
	// Horizontal obstacle probes. Distances are in metres, normals point
	// away from the obstacle. A ray alone can anticipate but cannot stop a gait.
	struct WallHit
	{
		float distance = 0.0f;
		float nx = 0.0f, ny = 0.0f, nz = 0.0f;
		float radius = 0.35f;
		bool touching = false;
	};

	class WallResponse
	{
	public:
		[[nodiscard]] bool Blocked() const noexcept { return _blocked; }
		[[nodiscard]] bool Planted() const noexcept { return _planted; }
		[[nodiscard]] float Brace() const noexcept { return _brace; }
		void Reset() noexcept { *this = {}; }
#if defined(OSF_PRIVATE_WALL)
		static constexpr float kMinReachSpeed = 1.65f;
		bool CanReach() const { return _valid && !_low && _high && _square && _distance < 1.54f && _distance > .21f; }
		float Plane() const { return _distance; }
		float NormalX() const { return _nx; }
		float NormalY() const { return _ny; }
		// A hard collision can cost most of a stride a pose or two before
		// the capsule is stationary. Only the foot solver sees this signal.
		bool Braking() const noexcept { return _braking; }
		bool CanStep(bool sprint = false) const noexcept {
			// Matching may still command full speed against an immobile capsule.
			// Use measured travel to catch the support foot before it lifts.
			// In a sprint one more tick can carry a planted toe past the
			// contact point. The first stalled tick only captures the anchor.
			const bool stalled = sprint ? _stallSec > 0.f : _stallSec >= .016f;
			return CanReach() && (_planted || (_distance - _radius <= .062f && stalled));
		}
		float Incoming() const { return _closing; }
		void Trace(float* out) const noexcept {
			out[0] = _nx; out[1] = _ny; out[2] = _distance - _radius;
			out[3] = _normalStep; out[4] = _alongStep; out[5] = _retained ? 1.f : 0.f;
			out[6] = _planted ? 1.f : 0.f;
		}
		// Already sliding on the same face. Capsule interpolation can temporarily
		// step a few centimetres inward while still travelling almost parallel.
		static bool KeepSlide(bool blocked, float gap, float into, float inward, float along) noexcept {
			return blocked && gap < .055f && into < .96f && along > .045f &&
				inward >= 0.f && inward < std::min(.050f, along * .38f);
		}

#endif

		// Modify only the matching copy of camera-space input and world velocity.
		// The physical controller keeps its original intent, including escape input.
		template <class Probe>
		void Update(bool allowed, double now, float dt, float x, float y, float z, float yaw,
			float& moveX, float& moveY, float& vx, float& vy, Probe&& probe) noexcept
		{
			if (!allowed || !(dt > 0 && dt <= 0.15f) || !std::isfinite(now) ||
			    !std::isfinite(x + y + z + yaw + moveX + moveY + vx + vy)) {
				Reset();
				return;
			}
			const float dx = x - _x, dy = y - _y, dz = z - _z;
			if (now < _last || now - _last > 0.20 || dx * dx + dy * dy > 2.25f || std::abs(dz) > 0.5f) {
				Reset();
			}
			_x = x;
			_y = y;
			_z = z;
			_last = now;
			const float mag = Math::FastHypot(moveX, moveY);
			if (mag <= 0.08f) {
				_nextProbe = 0.0;
				_stallSec = 0.0f;
				Release(dt);
				return;
			}
			const float c = std::cos(yaw), s = std::sin(yaw);
			const float ux = (c * moveX + s * moveY) / mag;
			const float uy = (c * moveY - s * moveX) / mag;
			const bool redirected = ux * _probeX + uy * _probeY < 0.94f;
			// Avoid reacting to ordinary stairs or doubling the open-ground
			// ray budget. Only check below the waist after sustained lost travel.
			const float threshold = dt * 0.30f;
			if (redirected || mag < 0.35f || dx * dx + dy * dy + dz * dz > threshold * threshold) {
				_stallSec = 0.0f;
				if (_valid && _low) _nextProbe = 0.0;
			} else {
				_stallSec = std::min(1.0f, _stallSec + dt);
			}
			if (now >= _nextProbe || redirected) {
				if (redirected) {
					_tracking = false;
					_stillSec = 0.0f;
				}
				_probeX = ux;
				_probeY = uy;
				_nextProbe = now + 0.04;
				float reach = std::clamp(0.95f + 0.075f * (vx * ux + vy * uy), 0.95f, 1.60f);
				WallHit h = probe(ux, uy, reach, 0.90f);
				const bool low = h.distance == 0.0f && _stallSec >= 0.08f;
				if (low) {
					reach = 0.95f;
					h = probe(ux, uy, reach, 0.50f);
				}
				const float len = Math::FastHypot(h.nx, h.ny);
				if (!(h.distance > 0.05f && h.distance <= reach && len > 0.8f && len <= 1.01f &&
				      std::abs(h.nz) < 0.30f && h.radius >= 0.12f && h.radius <= 0.75f)) {
					Release(dt);
					return;
				}
				const float nx = h.nx / len, ny = h.ny / len;
				if (nx * _nx + ny * _ny < 0.94f) {
					_blocked = false;
					_tracking = false;
					_stillSec = 0.0f;
					_brace = 0.0f;
				}
				_nx = nx;
				_ny = ny;

#if defined(OSF_PRIVATE_WALL)
				_high = false;
				if (!low && -(ux * nx + uy * ny) > .90f) {
					const auto upper = probe(ux, uy, reach, 1.36f);
					_high = upper.distance > .05f && std::abs(upper.distance - h.distance) < .12f &&
					        upper.nx * nx + upper.ny * ny > .92f;
				}
#endif
				_distance = -h.distance * (ux * nx + uy * ny);
				_radius = h.radius;
				_touching = h.touching;
				_low = low;
				_valid = true;
			} else if (_valid) {
				_distance += dx * _nx + dy * _ny;
			}

			const float into = -(ux * _nx + uy * _ny);
			if (!_valid || into < 0.32f || _distance < 0.5f * _radius) {
				Release(dt);
				return;
			}
			const float gap = _distance - _radius;
			const float closing = std::max(0.0f, -(vx * _nx + vy * _ny));

#if defined(OSF_PRIVATE_WALL)
			_closing = closing;
			_retained = false;
			_square = into > .98f && std::abs(vx * _ny - vy * _nx) < 1.15f;
			const float inward = -(dx * _nx + dy * _ny) / dt;
			const bool frontal = CanReach() && dt <= .035f && !redirected &&
				std::abs(dz) < .3f * dt && std::abs(dx * _ny - dy * _nx) < .4f * dt;
			// Interpolation can split a collision across several samples
			// (3.8 → 2.8 → 0 m/s), then ease the capsule out by <1 mm.
			// Bound the history so a slow approach cannot acquire support.
			_fastRemaining = !frontal ? 0.f : inward >= 3.f ? .045f : std::max(0.f, _fastRemaining - dt);
			_braking = frontal && gap <= .062f && _fastRemaining > 0.f &&
				inward >= -.12f && inward <= 2.f;
#endif
			const float lead = std::clamp(0.12f + closing * 0.16f, 0.18f, 1.18f);
			const float proximity = std::clamp(1.0f - std::max(0.0f, gap - 0.04f) / lead, 0.0f, 1.0f);
			const float strength = _low ? 0.45f : 0.72f + 0.28f * std::min(1.0f, closing / 6.0f);
			Blend(proximity * into * strength, dt);
			// Absorb the sprint lean during the first part of the stop blend.
			const float incoming = _low ? 0.0f : std::clamp((closing - 1.0f) / 5.0f, 0.0f, 1.0f);
			_impact = std::max(incoming, _impact * (1.0f - Math::ExpAlpha(dt, 0.085f)));

			// A swept collision may not set the native mantle contact bit. Measure
			// inward travel over a window so repeated interpolated poses cannot
			// turn a single stationary frame into a stop. Keep lateral travel free.
			if (gap > (_blocked ? 0.13f : 0.08f)) {
				_tracking = _blocked = false;
				_stillSec = 0.0f;
			} else {
				if (!_tracking) {
					_tracking = true;
					_originX = x;
					_originY = y;
					_windowSec = 0.0f;
#if defined(OSF_PRIVATE_WALL)
					_stopSpeed = 0.f;
					_windowClosing = 0.f;
#endif
				} else {
					_windowSec += dt;  // Simulated travel time, including Phased Time.
				}
#if defined(OSF_PRIVATE_WALL)
				if (_high && !_low && into > .95f) {
					_windowClosing = std::max(_windowClosing, closing);
				} else {
					_windowClosing = _stopSpeed = 0.f;
				}
#endif
				if (_windowSec >= 0.05f) {
					const float ax = _originX - x, ay = _originY - y;
					const float minimum = 0.18f * _windowSec;
#if defined(OSF_PRIVATE_WALL)
					_normalStep = ax * _nx + ay * _ny;
					_alongStep = std::abs(ay * _nx - ax * _ny);
					_retained = _normalStep >= minimum && !_low &&
						KeepSlide(_blocked, gap, into, _normalStep, _alongStep);
					_blocked = _normalStep < minimum || _retained;
					// A shallow approach can stop almost completely while the mover
					// still predicts a sideways step. Use the same measured window
					// as the obstruction test. Preserve the approach speed only
					// while stopped on this face and still pushing into it.
					_stopSpeed = _blocked && _alongStep < .40f * _windowSec ?
						std::max(_stopSpeed, _windowClosing) : 0.f;
					_windowClosing = 0.f;
#else
					_blocked = ax * _nx + ay * _ny < minimum;
#endif
					_stillSec = Math::FastHypot(ax, ay) < minimum ? std::min(1.0f, _stillSec + _windowSec) : 0.0f;
					_originX = x;
					_originY = y;
					_windowSec = 0.0f;
				}
				_blocked |= _touching;
			}
			_planted = false;
			if (!_blocked) return;

			// A second face at an inside corner can block the slide as well.
			// Let a new direction try immediately, even when previously pinned.
			const float tangent = -ux * _ny + uy * _nx;
			const float lateral = -vx * _ny + vy * _nx;
			_planted = (std::abs(tangent) < 0.16f && std::abs(lateral) < 0.35f) || _stillSec >= 0.10f;
#if defined(OSF_PRIVATE_WALL)
			if (_stopSpeed >= kMinReachSpeed && std::abs(lateral) < .60f) {
				// Only widen the hand angle after confirming an actual stop.
				// Plant on that same sample so a reface cannot emit a stray step.
				_square = true;
				_closing = _stopSpeed;
				_planted = true;
			}
#endif
			const float slide = _planted ? 0.0f : mag * tangent;
			moveX = (-c * _ny - s * _nx) * slide;
			moveY = (-s * _ny + c * _nx) * slide;
			vx += closing * _nx + (_planted ? lateral * _ny : 0.0f);
			vy += closing * _ny - (_planted ? lateral * _nx : 0.0f);
		}

		void ApplyPosture(float visualYaw, float& pitch, float& roll) const noexcept
		{
			if (_brace <= 0.0f) return;
			const float s = std::sin(visualYaw), c = std::cos(visualYaw);
			pitch += (_nx * s + _ny * c) * _brace * ((9.0f + 10.0f * _impact) * Math::kDegToRad);
			roll += (_nx * c - _ny * s) * _brace * (6.0f * Math::kDegToRad);
		}

		// Rotate the upper arm away from the plane only when the animated wrist
		// would run out of room. Preserve elbow flexion, hand pose and bone lengths.
		void ApplyArms(std::vector<Matching::InertialPoseJoint>& pose,
			const ArmClearanceChainIndices& chain, float heading, bool suit) const noexcept
		{
			if (_brace <= 0.0f || _low || !chain.Valid()) return;
			const float s = std::sin(heading), c = std::cos(heading);
			const float nx = c * _nx - s * _ny, ny = s * _nx + c * _ny;
			struct Joint
			{
				float rot[4]{ 0, 0, 0, 1 };
				float x = 0, y = 0, z = 0;
			};
			auto next = [&](Joint& j, int idx) {
				if (static_cast<std::size_t>(idx) >= pose.size()) return false;
				const auto& local = pose[idx];
				float v[3], q[4];
				Math::QuatRotVec(j.rot, local.pos, v);
				j.x += v[0];
				j.y += v[1];
				j.z += v[2];
				Math::QuatMul(j.rot, local.rot, q);
				std::copy_n(q, 4, j.rot);
				return true;
			};
			Joint chest;
			if (!next(chest, chain.com)) return;
			for (int idx : chain.spine) {
				if (idx >= 0 && !next(chest, idx)) return;
			}
			auto clear = [&](int clav, int arm, int elbow, int hand) {
				Joint parent = chest;
				if (!next(parent, clav)) return;
				Joint shoulder = parent;
				if (!next(shoulder, arm)) return;
				Joint wrist = shoulder;
				if (!next(wrist, elbow) || !next(wrist, hand)) return;
				const float depth = (suit ? 0.13f : 0.09f) - (_distance + wrist.x * nx + wrist.y * ny);
				if (!(depth > 0.0f)) return;
				const float dz = wrist.z - shoulder.z;
				const float axis[3]{ -dz * ny, dz * nx, (wrist.x - shoulder.x) * ny - (wrist.y - shoulder.y) * nx };
				const float leverage = std::sqrt(dz * dz + axis[2] * axis[2]);
				if (!(leverage > 0.05f)) return;
				const float inv[4]{ -parent.rot[0], -parent.rot[1], -parent.rot[2], parent.rot[3] };
				float localAxis[3], delta[4], q[4];
				Math::QuatRotVec(inv, axis, localAxis);
				Math::QuatAxisAngle(localAxis, std::min(1.0f, _brace * 1.35f) * std::min(0.55f, depth / leverage), delta);
				Math::QuatMul(delta, pose[arm].rot, q);
				Math::QuatNormalize(q);
				std::copy_n(q, 4, pose[arm].rot);
			};
			clear(chain.lClavicle, chain.lBiceps, chain.lForearm, chain.lWrist);
			clear(chain.rClavicle, chain.rBiceps, chain.rForearm, chain.rWrist);
		}

	private:
		void Blend(float goal, float dt) noexcept
		{
			_brace += (goal - _brace) * Math::ExpAlpha(dt, goal > _brace ? 0.038f : 0.065f);
			if (_brace < 0.001f) _brace = 0.0f;
		}
		void Release(float dt) noexcept
		{
			_valid = _tracking = _blocked = _planted = false;
#if defined(OSF_PRIVATE_WALL)
			_retained = false;
			_braking = false;
			_fastRemaining = 0.f;
#endif
			_stillSec = 0.0f;
			_impact *= 1.0f - Math::ExpAlpha(dt, 0.085f);
			Blend(0.0f, dt);
		}

		double _last = 0, _nextProbe = 0;
		float _stillSec = 0, _windowSec = 0, _stallSec = 0;
		float _x = 0, _y = 0, _z = 0, _originX = 0, _originY = 0;
		float _probeX = 0, _probeY = 0, _nx = 0, _ny = 0;
		float _distance = 0, _radius = 0, _brace = 0, _impact = 0;

#if defined(OSF_PRIVATE_WALL)
		float _closing = 0, _normalStep = 0, _alongStep = 0;
		float _windowClosing = 0.f, _stopSpeed = 0.f;
		bool _retained = false;
		bool _high = false, _square = false;
		bool _braking = false;
		float _fastRemaining = 0.f;
#endif
		bool _valid = false, _low = false, _tracking = false, _touching = false, _blocked = false, _planted = false;
	};
}
