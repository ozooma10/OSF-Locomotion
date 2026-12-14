// Deterministic mixed-input soak of the production gait resolver and mover.
#include "Config/LocomotionConfig.h"
#include "Movement/DirectionalMath.h"
#include "Movement/SmoothMover.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <stdexcept>

namespace
{
	using namespace OSF::Locomotion;
	using namespace Movement;

	void Run(Config::FeelPreset preset, int hz, bool varyScale)
	{
		const auto cfg = Config::FeelProfile::MakePreset(preset).mover;
		const auto* name = Config::FeelProfile::PresetName(preset);
		std::mt19937 rng(0x05F2026u + hz);
		GaitSpeedResolver gait;
		SmoothMover mover;
		float heading = 0, camera = 0, peak = 0;
		int frames = 0, locks = 0, aboveSprint = 0, peakFrame = 0;
		const float sprintCeiling = cfg.sprintSpeedMps * (varyScale ? 2.25f : 1.f);
		auto step = [&](float angle, float mag, bool stick, bool sprint, bool sneak,
		                float scale, float nativeSpeed, float dt) {
			++frames;
			const auto g = gait.Resolve({ .inputMag = mag, .usingGamepadStick = stick,
				.sprinting = sprint, .sneaking = sneak, .vanillaOutSpeed = nativeSpeed,
				.speedScale = scale, .walkSpeedMps = cfg.walkSpeedMps, .crouchSpeedMps = cfg.crouchSpeedMps,
				.crouchWalkSpeedMps = cfg.crouchWalkSpeedMps, .jogSpeedMps = cfg.jogSpeedMps,
				.sprintSpeedMps = cfg.sprintSpeedMps });
			const float prev = mover.Speed();
			const auto s = mover.Step(mag * std::sin(angle), mag * std::cos(angle), g.sprinting, g.walkMode,
				camera, heading, dt, cfg, sneak, {}, g.effectiveSpeedScale, g.SpeedOverride());
			heading = WrapPi(heading + dt * s.yawVelRadS);
			const float speed = std::hypot(s.velX, s.velY);
			if (!std::isfinite(speed) || !std::isfinite(heading) || !std::isfinite(s.speed) ||
			    std::abs(s.speed - speed) > .001f) {
				std::fprintf(stderr, "v=(%.6f,%.6f), speed %.6f, prior %.6f, target %.6f, sprint %.6f, heading %.6f, dt %.6f\n",
					s.velX, s.velY, s.speed, prev, g.targetSpeedMps, cfg.sprintSpeedMps, heading, dt);
				throw std::runtime_error("Invalid heading or velocity");
			}
			if (mag == 0 && speed > prev + .001f)
				throw std::runtime_error("Accelerated with neutral input");
			if (mag > .1f && (scale == 0 || nativeSpeed == 0)) {
				++locks;
				if (!g.movementLocked || speed != 0)
					throw std::runtime_error("Movement leaked during a denied input");
			}
			if (g.sprinting && sneak)
				throw std::runtime_error("Sprint during sneak");
			// A slower gait can inherit speed, but steering must never add to
			// that excess or accelerate through the resolved target.
			if (speed > std::max(prev, g.targetSpeedMps) + .001f) {
				std::fprintf(stderr, "speed %.6f, prior %.6f, target %.6f\n", speed, prev, g.targetSpeedMps);
				throw std::runtime_error("Resultant speed exceeded the gait limit");
			}
			if (speed > sprintCeiling + .001f) ++aboveSprint;
			if (speed > peak) {
				peakFrame = frames;
				peak = speed;
			}
		};

		try {
			for (int cycle = 0; cycle < 64; ++cycle) {
				for (int change = 0; change < 48; ++change) {
					constexpr float levels[] = { 0, .04f, .09f, .35f, .57f, .59f, .65f, .71f, .73f, 1 };
					constexpr float scales[] = { 0, .3f, .75f, 1, 1, 1.4f, 2.25f };
					const bool stick = rng() % 2, sprint = rng() % 3 == 0, sneak = rng() % 5 == 0;
					const float mag = stick ? levels[rng() % 10] : (rng() % 6 ? 1.f : 0.f);
					const float sampled = scales[rng() % 7];
					const float scale = varyScale || sampled == 0 ? sampled : 1.f;
					const float angle = (rng() % 8) * (kPi / 4);
					const float native = rng() % 13 ? (rng() % 4 ? 5.f : 1.4f) * mag * scale : 0;
					const float yawRate = (static_cast<int>(rng() % 25) - 12) * .5f;
					const int hold = 1 + rng() % 24;
					for (int i = 0; i < hold; ++i) {
						const float dt = rng() % 67 ? (.75f + .01f * (rng() % 51)) / hz : .05f;
						camera = WrapPi(camera + yawRate * dt);
						step(angle, mag, stick, sprint, sneak, scale, native, dt);
					}
				}
				// Demand recovery from the randomized state without resetting the mover.
				for (int i = 0; i < 2 * hz; ++i)
					step(0, 1, false, false, false, 1, 5, 1.f / hz);
				if (mover.VelX() * std::sin(camera) + mover.VelY() * std::cos(camera) < .95f * cfg.jogSpeedMps)
					throw std::runtime_error("Failed to recover forward jog");
				for (int i = 0; i < hz; ++i)
					step(0, 0, false, false, false, 1, 0, 1.f / hz);
				if (mover.Speed() > .01f)
					throw std::runtime_error("Failed to settle");
			}
			// Also give every rate identical sustained sprint turns, long
			// enough to reach the target even on the slowest preset.
			const float scale = varyScale ? 2.25f : 1.f;
			const float mixedPeak = peak;
			float curvePeak = 0, peakRate = 0;
			for (float rate : { 1.5f, -1.5f, 3.f, -3.f, 4.5f, -4.5f, 6.f, -6.f }) {
				for (int i = 0; i < 4 * hz; ++i)
					step(0, 1, false, true, false, scale, 7.7f * scale, 1.f / hz);
				if (mover.Speed() < .95f * sprintCeiling)
					throw std::runtime_error("Failed to reach a straight sprint");
				for (int i = 0; i < 4 * hz; ++i) {
					camera = WrapPi(camera + rate / hz);
					step(0, 1, false, true, false, scale, 7.7f * scale, 1.f / hz);
					if (mover.Speed() > curvePeak) {
						curvePeak = mover.Speed();
						peakRate = rate;
					}
				}
				for (int i = 0; i < 2 * hz; ++i)
					step(0, 0, false, false, false, scale, 0, 1.f / hz);
				if (mover.Speed() > .01f)
					throw std::runtime_error("Failed to stop after sustained turn");
			}
			if (aboveSprint)
				throw std::runtime_error("Accumulated speed above the sprint limit");
			std::printf("%s,%d,%s,%d,%d,%.4f,%.4f,%.4f,%.1f,%d,%d,passed\n", name, hz,
				varyScale ? "variable" : "normal", frames, locks, sprintCeiling, mixedPeak,
				curvePeak, peakRate, peakFrame, aboveSprint);
		} catch (const std::exception& e) {
			std::fprintf(stderr, "%s %d Hz variable=%d frame %d: %s\n", name, hz, varyScale, frames, e.what());
			throw;
		}
	}
}

int main()
{
	int failures = 0;
	for (auto preset : { Config::FeelPreset::kSmooth, Config::FeelPreset::kResponsive, Config::FeelPreset::kSnappy })
		for (int hz : { 30, 60, 90, 120, 144, 240 })
			for (bool vary : { false, true }) {
				try { Run(preset, hz, vary); }
				catch (const std::exception&) { ++failures; }
			}
	return failures ? 1 : 0;
}
