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
		[[nodiscard]] bool Blocked() const noexcept { return m_blocked; }
		[[nodiscard]] bool Planted() const noexcept { return m_planted; }
		[[nodiscard]] float Brace() const noexcept { return m_brace; }
		void Reset() noexcept { *this = {}; }
#if defined(OSF_PRIVATE_WALL)
		static constexpr float kMinReachSpeed = 1.65f;
		bool CanReach() const { return m_valid && !m_low && m_high && m_square && m_distance < 1.54f && m_distance > .21f; }
		float Plane() const { return m_distance; }
		float NormalX() const { return m_nx; }
		float NormalY() const { return m_ny; }
		// A hard collision can cost most of a stride a pose or two before
		// the capsule is stationary. Only the foot solver sees this signal.
		bool Braking() const noexcept { return m_braking; }
		bool CanStep(bool sprint = false) const noexcept {
			// Matching may still command full speed against an immobile capsule.
			// Use measured travel to catch the support foot before it lifts.
			// In a sprint one more tick can carry a planted toe past the
			// contact point. The first stalled tick only captures the anchor.
			const bool stalled = sprint ? m_stallSec > 0.f : m_stallSec >= .016f;
			return CanReach() && (m_planted || (m_distance - m_radius <= .062f && stalled));
		}
		float Incoming() const { return m_closing; }
		void Trace(float* out) const noexcept {
			out[0] = m_nx; out[1] = m_ny; out[2] = m_distance - m_radius;
			out[3] = m_normalStep; out[4] = m_alongStep; out[5] = m_retained ? 1.f : 0.f;
			out[6] = m_planted ? 1.f : 0.f;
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
			float& moveX, float& moveY, float& vx, float& vy, Probe&& probe, bool brace = true) noexcept
		{
			if (!allowed || !(dt > 0 && dt <= 0.15f) || !std::isfinite(now) ||
			    !std::isfinite(x + y + z + yaw + moveX + moveY + vx + vy)) {
				Reset();
				return;
			}
			const float dx = x - m_x, dy = y - m_y, dz = z - m_z;
			if (now < m_last || now - m_last > 0.20 || dx * dx + dy * dy > 2.25f || std::abs(dz) > 0.5f) {
				Reset();
			}
			m_x = x;
			m_y = y;
			m_z = z;
			m_last = now;
			const float mag = Math::FastHypot(moveX, moveY);
			if (mag <= 0.08f) {
				m_nextProbe = 0.0;
				m_stallSec = 0.0f;
				Release(dt);
				return;
			}
			const float c = std::cos(yaw), s = std::sin(yaw);
			const float ux = (c * moveX + s * moveY) / mag;
			const float uy = (c * moveY - s * moveX) / mag;
			const bool redirected = ux * m_probeX + uy * m_probeY < 0.94f;
			// Avoid reacting to ordinary stairs or doubling the open-ground
			// ray budget. Only check below the waist after sustained lost travel.
			const float threshold = dt * 0.30f;
			if (redirected || mag < 0.35f || dx * dx + dy * dy + dz * dz > threshold * threshold) {
				m_stallSec = 0.0f;
				if (m_valid && m_low) m_nextProbe = 0.0;
			} else {
				m_stallSec = std::min(1.0f, m_stallSec + dt);
			}
			if (now >= m_nextProbe || redirected) {
				if (redirected) {
					m_tracking = false;
					m_stillSec = 0.0f;
				}
				m_probeX = ux;
				m_probeY = uy;
				m_nextProbe = now + 0.04;
				float reach = std::clamp(0.95f + 0.075f * (vx * ux + vy * uy), 0.95f, 1.60f);
				WallHit h = probe(ux, uy, reach, 0.90f);
				const bool low = h.distance == 0.0f && m_stallSec >= 0.08f;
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
				if (nx * m_nx + ny * m_ny < 0.94f) {
					m_blocked = false;
					m_tracking = false;
					m_stillSec = 0.0f;
					m_brace = 0.0f;
				}
				m_nx = nx;
				m_ny = ny;

#if defined(OSF_PRIVATE_WALL)
				m_high = false;
				if (!low && -(ux * nx + uy * ny) > .90f) {
					const auto upper = probe(ux, uy, reach, 1.36f);
					m_high = upper.distance > .05f && std::abs(upper.distance - h.distance) < .12f &&
					        upper.nx * nx + upper.ny * ny > .92f;
				}
#endif
				m_distance = -h.distance * (ux * nx + uy * ny);
				m_radius = h.radius;
				m_touching = h.touching;
				m_low = low;
				m_valid = true;
			} else if (m_valid) {
				m_distance += dx * m_nx + dy * m_ny;
			}

			const float into = -(ux * m_nx + uy * m_ny);
			if (!m_valid || into < 0.32f || m_distance < 0.5f * m_radius) {
				Release(dt);
				return;
			}
			const float gap = m_distance - m_radius;
			const float closing = std::max(0.0f, -(vx * m_nx + vy * m_ny));

#if defined(OSF_PRIVATE_WALL)
			m_closing = closing;
			m_retained = false;
			m_square = into > .98f && std::abs(vx * m_ny - vy * m_nx) < 1.15f;
			const float inward = -(dx * m_nx + dy * m_ny) / dt;
			const bool frontal = CanReach() && dt <= .035f && !redirected &&
				std::abs(dz) < .3f * dt && std::abs(dx * m_ny - dy * m_nx) < .4f * dt;
			// Interpolation can split a collision across several samples
			// (3.8 → 2.8 → 0 m/s), then ease the capsule out by <1 mm.
			// Bound the history so a slow approach cannot acquire support.
			m_fastRemaining = !frontal ? 0.f : inward >= 3.f ? .045f : std::max(0.f, m_fastRemaining - dt);
			m_braking = frontal && gap <= .062f && m_fastRemaining > 0.f &&
				inward >= -.12f && inward <= 2.f;
#endif
			const float lead = std::clamp(0.12f + closing * 0.16f, 0.18f, 1.18f);
			const float proximity = std::clamp(1.0f - std::max(0.0f, gap - 0.04f) / lead, 0.0f, 1.0f);
			const float strength = m_low ? 0.45f : 0.72f + 0.28f * std::min(1.0f, closing / 6.0f);
			// Contact, sliding and planted stops remain independent of the visual envelope.
			Blend(brace ? proximity * into * strength : 0.0f, dt);
			// Absorb the sprint lean during the first part of the stop blend.
			const float incoming = m_low ? 0.0f : std::clamp((closing - 1.0f) / 5.0f, 0.0f, 1.0f);
			m_impact = std::max(incoming, m_impact * (1.0f - Math::ExpAlpha(dt, 0.085f)));

			// A swept collision may not set the native mantle contact bit. Measure
			// inward travel over a window so repeated interpolated poses cannot
			// turn a single stationary frame into a stop. Keep lateral travel free.
			if (gap > (m_blocked ? 0.13f : 0.08f)) {
				m_tracking = m_blocked = false;
				m_stillSec = 0.0f;
			} else {
				if (!m_tracking) {
					m_tracking = true;
					m_originX = x;
					m_originY = y;
					m_windowSec = 0.0f;
#if defined(OSF_PRIVATE_WALL)
					m_stopSpeed = 0.f;
					m_windowClosing = 0.f;
#endif
				} else {
					m_windowSec += dt;  // Simulated travel time, including Phased Time.
				}
#if defined(OSF_PRIVATE_WALL)
				if (m_high && !m_low && into > .95f) {
					m_windowClosing = std::max(m_windowClosing, closing);
				} else {
					m_windowClosing = m_stopSpeed = 0.f;
				}
#endif
				if (m_windowSec >= 0.05f) {
					const float ax = m_originX - x, ay = m_originY - y;
					const float minimum = 0.18f * m_windowSec;
#if defined(OSF_PRIVATE_WALL)
					m_normalStep = ax * m_nx + ay * m_ny;
					m_alongStep = std::abs(ay * m_nx - ax * m_ny);
					m_retained = m_normalStep >= minimum && !m_low &&
						KeepSlide(m_blocked, gap, into, m_normalStep, m_alongStep);
					m_blocked = m_normalStep < minimum || m_retained;
					// A shallow approach can stop almost completely while the mover
					// still predicts a sideways step. Use the same measured window
					// as the obstruction test. Preserve the approach speed only
					// while stopped on this face and still pushing into it.
					m_stopSpeed = m_blocked && m_alongStep < .40f * m_windowSec ?
						std::max(m_stopSpeed, m_windowClosing) : 0.f;
					m_windowClosing = 0.f;
#else
					m_blocked = ax * m_nx + ay * m_ny < minimum;
#endif
					m_stillSec = Math::FastHypot(ax, ay) < minimum ? std::min(1.0f, m_stillSec + m_windowSec) : 0.0f;
					m_originX = x;
					m_originY = y;
					m_windowSec = 0.0f;
				}
				m_blocked |= m_touching;
			}
			m_planted = false;
			if (!m_blocked) return;

			// A second face at an inside corner can block the slide as well.
			// Let a new direction try immediately, even when previously pinned.
			const float tangent = -ux * m_ny + uy * m_nx;
			const float lateral = -vx * m_ny + vy * m_nx;
			m_planted = (std::abs(tangent) < 0.16f && std::abs(lateral) < 0.35f) || m_stillSec >= 0.10f;
#if defined(OSF_PRIVATE_WALL)
			if (m_stopSpeed >= kMinReachSpeed && std::abs(lateral) < .60f) {
				// Only widen the hand angle after confirming an actual stop.
				// Plant on that same sample so a reface cannot emit a stray step.
				m_square = true;
				m_closing = m_stopSpeed;
				m_planted = true;
			}
#endif
			const float slide = m_planted ? 0.0f : mag * tangent;
			moveX = (-c * m_ny - s * m_nx) * slide;
			moveY = (-s * m_ny + c * m_nx) * slide;
			vx += closing * m_nx + (m_planted ? lateral * m_ny : 0.0f);
			vy += closing * m_ny - (m_planted ? lateral * m_nx : 0.0f);
		}

		void ApplyPosture(float visualYaw, float& pitch, float& roll) const noexcept
		{
			if (m_brace <= 0.0f) return;
			const float s = std::sin(visualYaw), c = std::cos(visualYaw);
			pitch += (m_nx * s + m_ny * c) * m_brace * ((9.0f + 10.0f * m_impact) * Math::kDegToRad);
			roll += (m_nx * c - m_ny * s) * m_brace * (6.0f * Math::kDegToRad);
		}

		// Rotate the upper arm away from the plane only when the animated wrist
		// would run out of room. Preserve elbow flexion, hand pose and bone lengths.
		void ApplyArms(std::vector<Matching::InertialPoseJoint>& pose,
			const ArmClearanceChainIndices& chain, float heading, bool suit) const noexcept
		{
			if (m_brace <= 0.0f || m_low || !chain.Valid()) return;
			const float s = std::sin(heading), c = std::cos(heading);
			const float nx = c * m_nx - s * m_ny, ny = s * m_nx + c * m_ny;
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
				const float depth = (suit ? 0.13f : 0.09f) - (m_distance + wrist.x * nx + wrist.y * ny);
				if (!(depth > 0.0f)) return;
				const float dz = wrist.z - shoulder.z;
				const float axis[3]{ -dz * ny, dz * nx, (wrist.x - shoulder.x) * ny - (wrist.y - shoulder.y) * nx };
				const float leverage = std::sqrt(dz * dz + axis[2] * axis[2]);
				if (!(leverage > 0.05f)) return;
				const float inv[4]{ -parent.rot[0], -parent.rot[1], -parent.rot[2], parent.rot[3] };
				float localAxis[3], delta[4], q[4];
				Math::QuatRotVec(inv, axis, localAxis);
				Math::QuatAxisAngle(localAxis, std::min(1.0f, m_brace * 1.35f) * std::min(0.55f, depth / leverage), delta);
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
			m_brace += (goal - m_brace) * Math::ExpAlpha(dt, goal > m_brace ? 0.038f : 0.065f);
			if (m_brace < 0.001f) m_brace = 0.0f;
		}
		void Release(float dt) noexcept
		{
			m_valid = m_tracking = m_blocked = m_planted = false;
#if defined(OSF_PRIVATE_WALL)
			m_retained = false;
			m_braking = false;
			m_fastRemaining = 0.f;
#endif
			m_stillSec = 0.0f;
			m_impact *= 1.0f - Math::ExpAlpha(dt, 0.085f);
			Blend(0.0f, dt);
		}

		double m_last = 0, m_nextProbe = 0;
		float m_stillSec = 0, m_windowSec = 0, m_stallSec = 0;
		float m_x = 0, m_y = 0, m_z = 0, m_originX = 0, m_originY = 0;
		float m_probeX = 0, m_probeY = 0, m_nx = 0, m_ny = 0;
		float m_distance = 0, m_radius = 0, m_brace = 0, m_impact = 0;

#if defined(OSF_PRIVATE_WALL)
		float m_closing = 0, m_normalStep = 0, m_alongStep = 0;
		float m_windowClosing = 0.f, m_stopSpeed = 0.f;
		bool m_retained = false;
		bool m_high = false, m_square = false;
		bool m_braking = false;
		float m_fastRemaining = 0.f;
#endif
		bool m_valid = false, m_low = false, m_tracking = false, m_touching = false, m_blocked = false, m_planted = false;
	};
}
