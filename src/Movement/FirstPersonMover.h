#pragma once

// Engine-free Adaptive first-person horizontal velocity controller, capsule
// velocity tracker, gating predicate, and bounded 1P <-> 3P handoff carry.
//
// Preserves Starfield's native first-person view rotation, aiming, vertical
// motion, and collision while sharing walk/jog/sprint/crouch/Custom/SpeedMult
// travel targets with third person through GaitSpeedResolver.

#include "Math/LocomotionMath.h"
#include "Movement/DirectionalMath.h"
#include "Movement/SmoothMover.h"
#include "Surface.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

namespace OSF::Locomotion::Movement
{
	enum class Perspective : std::uint8_t
	{
		kNone = 0,
		kFirstPerson = 1,
		kThirdPerson = 2,
	};

	// Short-lived world-velocity carry across confirmed 1P <-> 3P view switches.
	// Consumed at most once and invalidated on pause, reset, teleport, or non-POV cameras.
	class ViewVelocityCarry
	{
	public:
		static constexpr std::uint64_t kMaxAgeNs = 350'000'000ull;
		static constexpr float         kMaxDisplacementM = 3.0f;

		struct Sample
		{
			float       velX = 0.0f;
			float       velY = 0.0f;
			bool        analogJogLatched = false;
			Perspective source = Perspective::kNone;
		};

		void Clear() noexcept { *this = {}; }

		void Record(
			std::uint64_t nowNs,
			Perspective   source,
			float         velX,
			float         velY,
			float         capX,
			float         capY,
			bool          analogJogLatched) noexcept
		{
			if (source == Perspective::kNone ||
			    !std::isfinite(velX) || !std::isfinite(velY) ||
			    !std::isfinite(capX) || !std::isfinite(capY)) {
				return;
			}
			m_valid = true;
			m_timestampNs = nowNs;
			m_source = source;
			m_velX = std::clamp(velX, -28.0f, 28.0f);
			m_velY = std::clamp(velY, -28.0f, 28.0f);
			m_capX = capX;
			m_capY = capY;
			m_analogJogLatched = analogJogLatched;
		}

		[[nodiscard]] std::optional<Sample> Consume(
			std::uint64_t nowNs,
			Perspective   destination,
			float         capX,
			float         capY,
			std::uint64_t maxAgeNs = kMaxAgeNs) noexcept
		{
			if (!m_valid || destination == Perspective::kNone || m_source == destination) {
				return std::nullopt;
			}
			const auto saved = *this;
			Clear();
			if (nowNs < saved.m_timestampNs || (nowNs - saved.m_timestampNs) > maxAgeNs) {
				return std::nullopt;
			}
			if (!std::isfinite(capX) || !std::isfinite(capY) ||
			    FastHypot2D(capX - saved.m_capX, capY - saved.m_capY) > kMaxDisplacementM) {
				return std::nullopt;
			}
			return Sample{
				.velX = saved.m_velX,
				.velY = saved.m_velY,
				.analogJogLatched = saved.m_analogJogLatched,
				.source = saved.m_source,
			};
		}

		[[nodiscard]] bool HasPendingFor(Perspective destination) const noexcept
		{
			return m_valid && destination != Perspective::kNone && m_source != Perspective::kNone && m_source != destination;
		}

	private:
		bool          m_valid = false;
		std::uint64_t m_timestampNs = 0;
		Perspective   m_source = Perspective::kNone;
		float         m_velX = 0.0f;
		float         m_velY = 0.0f;
		float         m_capX = 0.0f;
		float         m_capY = 0.0f;
		bool          m_analogJogLatched = false;
	};

	// Measures live horizontal capsule velocity independently of third-person model composition
	// so first-person movement can seed seamlessly after landings, aim exits, or yielded states.
	class CapsuleVelocityTracker
	{
	public:
		void Reset() noexcept { *this = {}; }

		void Observe(float capX, float capY, float deltaTime, bool preserveTeleport = false) noexcept
		{
			if (!std::isfinite(capX) || !std::isfinite(capY)) {
				Reset();
				return;
			}
			if (!m_hasPrev) {
				m_prevX = capX;
				m_prevY = capY;
				m_hasPrev = true;
				return;
			}
			const float dx = capX - m_prevX;
			const float dy = capY - m_prevY;
			m_prevX = capX;
			m_prevY = capY;

			const float dist = FastHypot2D(dx, dy);
			if (!std::isfinite(dist) || dist > 2.0f) {
				if (!preserveTeleport) {
					m_vx = 0.0f;
					m_vy = 0.0f;
				}
				return;
			}
			if (!std::isfinite(deltaTime) || deltaTime <= 1e-4f || deltaTime >= 0.25f) {
				return;
			}
			const float instVx = std::clamp(dx / deltaTime, -28.0f, 28.0f);
			const float instVy = std::clamp(dy / deltaTime, -28.0f, 28.0f);
			const float alpha = Math::ExpAlpha(deltaTime, 0.025f);
			m_vx += (instVx - m_vx) * alpha;
			m_vy += (instVy - m_vy) * alpha;
			m_hasVel = true;
		}

		[[nodiscard]] bool  HasSample() const noexcept { return m_hasVel; }
		[[nodiscard]] float VelX() const noexcept { return m_vx; }
		[[nodiscard]] float VelY() const noexcept { return m_vy; }
		[[nodiscard]] float Speed() const noexcept { return FastHypot2D(m_vx, m_vy); }

	private:
		bool  m_hasPrev = false;
		bool  m_hasVel = false;
		float m_prevX = 0.0f;
		float m_prevY = 0.0f;
		float m_vx = 0.0f;
		float m_vy = 0.0f;
	};

	struct FirstPersonGateInput
	{
		bool         canDriveAdaptive = false; // GameplayReady + Enabled + MM + 360 + FirstPersonMode::kAdaptive
		bool         inFirstPerson = false;
		bool         paused = false;
		bool         externalDriveActive = false;
		bool         externalMovementYielded = false;
		bool         osfBlocksLocomotion = false;
		bool         osfMovementLocked = false;
		bool         jumpHeld = false;
		bool         onGround = false;
		bool         seated = false;
		bool         paralyzed = false;
		bool         scannerOpen = false;
		bool         specialStateBlocked = false; // air/landing/mantle/zero-g/swim/ladder/cover/slide/bleedout/stagger/animObj/powerCast
		std::uint8_t weaponState = 0u;
		bool         enableLoweredWeapon360 = false;
		bool         isWeaponLowered = false;    // Or on its way out, see DrawCarry.
		bool         isAiming = false;
		bool         combatBusy = false;
		float        speedScale = 1.0f;
	};

	// Preserve the firstPersonBlockers bits consumed by movement diagnostics.
	[[nodiscard]] inline std::uint32_t FirstPersonBlockers(const FirstPersonGateInput& in) noexcept
	{
		std::uint32_t mask = 0;
		if (!in.canDriveAdaptive) mask |= 1u << 0;
		if (in.paused) mask |= 1u << 1;
		if (in.externalMovementYielded) mask |= 1u << 2;
		if (in.osfBlocksLocomotion) mask |= 1u << 3;
		if (in.osfMovementLocked) mask |= 1u << 4;
		if (in.jumpHeld) mask |= 1u << 5;
		if (!in.onGround) mask |= 1u << 6;
		if (in.seated) mask |= 1u << 7;
		if (in.paralyzed) mask |= 1u << 8;
		if (in.scannerOpen) mask |= 1u << 9;
		if (in.specialStateBlocked) mask |= 1u << 10;
		if (!in.inFirstPerson) mask |= 1u << 12;
		if (in.weaponState != 0u) {
			std::uint32_t weapon = 0;
			if (!in.enableLoweredWeapon360) weapon |= 1u << 13;
			if (!in.isWeaponLowered) weapon |= 1u << 14;
			if (in.isAiming) weapon |= 1u << 15;
			if (in.combatBusy) weapon |= 1u << 16;
			if (weapon) mask |= weapon | (1u << 11);
		}
		if (!(in.speedScale > 0.01f)) mask |= 1u << 17;
		if (in.externalDriveActive) mask |= 1u << 18;
		return mask;
	}

	class FirstPersonMover
	{
	public:
		struct Config
		{
			float         accelMps2 = 32.0f;
			float         sprintAccelMps2 = 22.0f;
			float         gaitDecelMps2 = 24.0f;
			float         gaitDecelDrag = 4.0f;
			float         stopLinearDecelMps2 = 34.0f;
			float         stopDragRate = 4.5f;
			float         stopSnapSpeedMps = 0.08f;
			float         lateralExpRate = 22.0f;
			float         lateralMaxDecelMps2 = 38.0f;
			float         reversalDecelMps2 = 46.0f;
			float         reversalDragRate = 5.0f;
			float         maxStepDtSec = 0.05f;
			float         jogThresholdMps = kJogSpeedMps;
			SurfaceMotion surface{};

			// Bounds style and advanced movement percentages so first person stays crisp
			// across Snappy, Natural, and Weighted without inheriting third-person coast.
			[[nodiscard]] static Config FromFeel(
				float                 styleScale,
				SmoothMover::Response response,
				float                 jogSpeedMps,
				const SurfaceMotion&  surfaceMotion) noexcept
			{
				Config cfg{};
				const float safeStyle = std::isfinite(styleScale) ? std::clamp(styleScale, 0.85f, 1.15f) : 1.0f;
				const float respAccel = std::isfinite(response.acceleration) ? std::clamp(response.acceleration, 0.85f, 1.15f) : 1.0f;
				const float respStop = std::isfinite(response.stopDistance) ? std::clamp(response.stopDistance, 0.95f, 1.20f) : 1.0f;
				const float respTurn = std::isfinite(response.turn) ? std::clamp(response.turn, 0.85f, 1.15f) : 1.0f;

				const float accelMult = std::clamp(safeStyle * respAccel, 0.80f, 1.25f);
				const float brakeMult = std::clamp(safeStyle / respStop, 0.78f, 1.20f);
				const float turnMult = std::clamp(safeStyle * respTurn, 0.80f, 1.25f);

				cfg.accelMps2 *= accelMult;
				cfg.sprintAccelMps2 *= accelMult;
				cfg.gaitDecelMps2 *= brakeMult;
				cfg.stopLinearDecelMps2 *= brakeMult;
				cfg.stopDragRate *= brakeMult;
				cfg.reversalDecelMps2 *= brakeMult;
				cfg.lateralExpRate *= turnMult;
				cfg.lateralMaxDecelMps2 *= turnMult;
				if (std::isfinite(jogSpeedMps) && jogSpeedMps > 0.5f) {
					cfg.jogThresholdMps = jogSpeedMps;
				}
				cfg.surface = surfaceMotion;
				return cfg;
			}
		};

		struct StepOutput
		{
			float velX = 0.0f;
			float velY = 0.0f;
			float speed = 0.0f;
			float targetSpeed = 0.0f;
			bool  braking = false;
			bool  reversing = false;
		};

		void Reset() noexcept { *this = {}; }

		void SyncFromActual(float capX, float capY, float velX, float velY) noexcept
		{
			m_vx = std::isfinite(velX) ? std::clamp(velX, -28.0f, 28.0f) : 0.0f;
			m_vy = std::isfinite(velY) ? std::clamp(velY, -28.0f, 28.0f) : 0.0f;
			m_prevCapX = std::isfinite(capX) ? capX : 0.0f;
			m_prevCapY = std::isfinite(capY) ? capY : 0.0f;
			m_hasPrevCap = std::isfinite(capX) && std::isfinite(capY);
			m_emaProjRatio = 1.0f;
		}

		void SeedVelocity(float velX, float velY) noexcept
		{
			if (std::isfinite(velX) && std::isfinite(velY)) {
				m_vx = std::clamp(velX, -28.0f, 28.0f);
				m_vy = std::clamp(velY, -28.0f, 28.0f);
				m_emaProjRatio = 1.0f;
			}
		}

		// One-way collision rebase so pushing into a wall bleeds stored speed instead of
		// building a burst when stepping away, while open ground/slopes stay unjittered.
		void ObserveCapsulePosition(
			float capX,
			float capY,
			float deltaTime,
			bool  preserveTeleportVelocity = false) noexcept
		{
			const float dt = std::clamp(deltaTime, 0.002f, 0.05f);
			if (!std::isfinite(capX) || !std::isfinite(capY)) {
				return;
			}
			if (!m_hasPrevCap) {
				m_prevCapX = capX;
				m_prevCapY = capY;
				m_hasPrevCap = true;
				return;
			}
			const float dx = capX - m_prevCapX;
			const float dy = capY - m_prevCapY;
			m_prevCapX = capX;
			m_prevCapY = capY;

			const float dist = FastHypot2D(dx, dy);
			if (!std::isfinite(dist) || dist > 2.0f) {
				if (!preserveTeleportVelocity) {
					m_vx = 0.0f;
					m_vy = 0.0f;
				}
				m_emaProjRatio = 1.0f;
				return;
			}

			const float cmdSpd = FastHypot2D(m_vx, m_vy);
			if (cmdSpd > 0.65f) {
				const float actVx = dx / dt;
				const float actVy = dy / dt;
				const float projSpd = (actVx * m_vx + actVy * m_vy) / cmdSpd;
				const float ratio = std::clamp(projSpd / cmdSpd, 0.0f, 1.2f);
				const float alpha = 1.0f - std::exp(-dt / 0.045f);
				m_emaProjRatio += (ratio - m_emaProjRatio) * alpha;

				if (m_emaProjRatio < 0.55f) {
					const float clampAlpha = std::min(1.0f, dt * 18.0f);
					const float actSpd = FastHypot2D(actVx, actVy);
					const float targetVx = (actSpd < cmdSpd) ? actVx : m_vx;
					const float targetVy = (actSpd < cmdSpd) ? actVy : m_vy;
					m_vx += (targetVx - m_vx) * clampAlpha;
					m_vy += (targetVy - m_vy) * clampAlpha;
				}
			} else {
				m_emaProjRatio = 1.0f;
			}
		}

		[[nodiscard]] StepOutput Step(
			float         moveX,
			float         moveY,
			float         viewYawRad,
			float         targetSpeedMps,
			bool          movementLocked,
			float         speedScale,
			float         deltaTime,
			const Config& cfg = {}) noexcept
		{
			StepOutput out{};
			const float dt = std::isfinite(deltaTime)
				? std::clamp(deltaTime, 0.0f, std::max(0.005f, cfg.maxStepDtSec))
				: 0.0f;
			const float safeMoveX = std::isfinite(moveX) ? moveX : 0.0f;
			const float safeMoveY = std::isfinite(moveY) ? moveY : 0.0f;
			const float inputMag = std::min(1.0f, FastHypot2D(safeMoveX, safeMoveY));
			const float effScale = std::isfinite(speedScale) ? std::clamp(speedScale, 0.0f, 2.25f) : 1.0f;

			if (movementLocked || effScale <= 0.01f) {
				m_vx = 0.0f;
				m_vy = 0.0f;
				return out;
			}

			const float speedBefore = FastHypot2D(m_vx, m_vy);
			if (dt <= 1e-5f || !std::isfinite(viewYawRad)) {
				out.velX = m_vx;
				out.velY = m_vy;
				out.speed = speedBefore;
				return out;
			}

			const float rateScale = std::clamp(effScale, 0.55f, 1.50f);
			// SurfaceMotion is normalized once by the bus, just as for SmoothMover.
			const float accelScale = rateScale * cfg.surface.accel;
			const float brakeScale = rateScale * cfg.surface.brake;
			const float turnScale = rateScale * cfg.surface.turn;

			const float clampedTarget = std::isfinite(targetSpeedMps)
				? std::clamp(targetSpeedMps, 0.0f, 25.0f)
				: 0.0f;

			if (!HasActiveMoveInput(inputMag) || clampedTarget <= 0.01f) {
				if (speedBefore > cfg.stopSnapSpeedMps) {
					const float decel = cfg.stopLinearDecelMps2 * brakeScale +
					                    speedBefore * cfg.stopDragRate * cfg.surface.brake;
					float newSpeed = std::max(0.0f, speedBefore - decel * dt);
					if (newSpeed <= cfg.stopSnapSpeedMps) {
						newSpeed = 0.0f;
					}
					const float scale = newSpeed / speedBefore;
					m_vx *= scale;
					m_vy *= scale;
					out.braking = newSpeed > 0.0f;
				} else {
					m_vx = 0.0f;
					m_vy = 0.0f;
				}
				out.velX = m_vx;
				out.velY = m_vy;
				out.speed = FastHypot2D(m_vx, m_vy);
				out.targetSpeed = 0.0f;
				return out;
			}

			const float desiredWorldYaw = Wrap2Pi(viewYawRad + std::atan2(safeMoveX, safeMoveY));
			const float desX = std::sin(desiredWorldYaw);
			const float desY = std::cos(desiredWorldYaw);

			float vFwd = m_vx * desX + m_vy * desY;
			float vLatX = m_vx - desX * vFwd;
			float vLatY = m_vy - desY * vFwd;
			const float vLatMag = FastHypot2D(vLatX, vLatY);

			// Crisp camera-relative strafe traction and zero drift during mouse pans.
			if (vLatMag > 1e-4f) {
				const float expDrop = vLatMag * (1.0f - std::exp(-cfg.lateralExpRate * turnScale * dt));
				const float maxDrop = cfg.lateralMaxDecelMps2 * turnScale * dt;
				const float newLat = std::max(0.0f, vLatMag - std::min(expDrop, maxDrop));
				const float sc = newLat / vLatMag;
				vLatX *= sc;
				vLatY *= sc;
			} else {
				vLatX = 0.0f;
				vLatY = 0.0f;
			}

			float remDt = dt;
			if (vFwd < 0.0f) {
				out.reversing = true;
				const float revDecel = (cfg.reversalDecelMps2 + (-vFwd) * cfg.reversalDragRate) * brakeScale;
				const float timeToZero = (revDecel > 1e-4f) ? (-vFwd / revDecel) : dt;
				if (timeToZero >= remDt) {
					vFwd = std::min(0.0f, vFwd + revDecel * remDt);
					remDt = 0.0f;
				} else {
					vFwd = 0.0f;
					remDt -= timeToZero;
				}
			}

			if (remDt > 1e-6f) {
				if (vFwd < clampedTarget) {
					const float jogKnee = cfg.jogThresholdMps * effScale;
					const bool sprintRamp = (clampedTarget > jogKnee * 1.05f) && (vFwd >= jogKnee);
					const float maxAccel = (sprintRamp ? cfg.sprintAccelMps2 : cfg.accelMps2) * accelScale;
					vFwd = std::min(clampedTarget, vFwd + maxAccel * remDt);
				} else if (vFwd > clampedTarget) {
					const float downDecel = (cfg.gaitDecelMps2 + (vFwd - clampedTarget) * cfg.gaitDecelDrag) * brakeScale;
					vFwd = std::max(clampedTarget, vFwd - downDecel * remDt);
				}
			}

			m_vx = desX * vFwd + vLatX;
			m_vy = desY * vFwd + vLatY;

			// Never let lateral residue push combined speed above max(speedBefore, target).
			const float combined = FastHypot2D(m_vx, m_vy);
			const float limit = std::max(speedBefore, clampedTarget);
			if (combined > limit && combined > 1e-5f) {
				const float scale = limit / combined;
				m_vx *= scale;
				m_vy *= scale;
				out.speed = limit;
			} else {
				out.speed = combined;
			}

			out.velX = m_vx;
			out.velY = m_vy;
			out.targetSpeed = clampedTarget;
			return out;
		}

		[[nodiscard]] float VelX() const noexcept { return m_vx; }
		[[nodiscard]] float VelY() const noexcept { return m_vy; }
		[[nodiscard]] float Speed() const noexcept { return FastHypot2D(m_vx, m_vy); }

	private:
		float m_vx = 0.0f;
		float m_vy = 0.0f;
		bool  m_hasPrevCap = false;
		float m_prevCapX = 0.0f;
		float m_prevCapY = 0.0f;
		float m_emaProjRatio = 1.0f;
	};

	// The filter chooses whether to seed from the capsule before stepping and
	// whether to override the engine's horizontal delta after stepping.
	class FirstPersonControl
	{
	public:
		enum class Start { kSeed, kContinue, kYield };

		void Reset() noexcept { *this = {}; }
		[[nodiscard]] bool Driving() const noexcept { return m_phase == Phase::kDriving; }

		[[nodiscard]] Start Begin(bool hasInput, float nativeSpeed) noexcept
		{
			// Allow two trailing native ticks after release. A sustained request
			// without player input belongs to a scripted walk.
			if (!hasInput && nativeSpeed > 0.05f) {
				if (!Driving() || ++m_nativeTicks >= 3u) {
					Reset();
					return Start::kYield;
				}
			} else {
				m_nativeTicks = 0;
			}
			// At rest the capsule's filtered velocity still includes the stop.
			// Only an actual handoff should seed the mover from it again.
			return m_phase == Phase::kNative ? Start::kSeed : Start::kContinue;
		}

		[[nodiscard]] bool Finish(bool hasInput, bool locked, const FirstPersonMover::StepOutput& out) noexcept
		{
			if (locked || !std::isfinite(out.velX) || !std::isfinite(out.velY)) {
				Reset();
				return false;
			}

			// Commit the final zero before releasing the horizontal override.
			// A short native release tail can outlast a fast stop.
			const bool drive = hasInput || out.speed > 0.0f || m_nativeTicks != 0;
			const bool apply = Driving() || drive;
			m_phase = drive ? Phase::kDriving : Phase::kStopped;
			return apply;
		}

	private:
		enum class Phase : std::uint8_t { kNative, kDriving, kStopped };

		Phase        m_phase = Phase::kNative;
		std::uint8_t m_nativeTicks = 0;
	};
}
