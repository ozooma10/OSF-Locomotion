#include "Movement/DirectionalMath.h"

#include <cmath>
#include <cstdio>

namespace
{
	using namespace OSF::Locomotion::Movement;

	int g_failures = 0;

	void Check(bool a_cond, const char* a_msg)
	{
		if (!a_cond) {
			std::fprintf(stderr, "FAIL: %s\n", a_msg);
			++g_failures;
		}
	}

	bool Near(float a, float b, float eps = 1e-3f)
	{
		return std::abs(a - b) <= eps;
	}

	void TestCameraToActorRemapping()
	{
		float lx = 0.0f, ly = 0.0f;

		// Camera North (0), Actor East (+pi/2), press W (0,+1) -> want North -> actor's LEFT (-1, 0).
		RemapCameraInputToActorLocal(0.0f, 1.0f, kPi * 0.5f, 0.0f, lx, ly);
		Check(Near(lx, -1.0f) && Near(ly, 0.0f), "Cam North, Actor East, W -> actor Left (-1, 0)");

		// Camera North (0), Actor South (pi), press S (0,-1) -> want South -> actor's FORWARD (0, +1).
		RemapCameraInputToActorLocal(0.0f, -1.0f, kPi, 0.0f, lx, ly);
		Check(Near(lx, 0.0f) && Near(ly, 1.0f), "Cam North, Actor South, S -> actor Forward (0, +1)");

		// Camera North (0), Actor South (pi), press D (+1,0) -> want East -> actor's LEFT (-1, 0).
		RemapCameraInputToActorLocal(1.0f, 0.0f, kPi, 0.0f, lx, ly);
		Check(Near(lx, -1.0f) && Near(ly, 0.0f), "Cam North, Actor South, D -> actor Left (-1, 0)");

		// Camera East (+pi/2), Actor East (+pi/2), press W (0,+1) -> actor's FORWARD (0, +1).
		RemapCameraInputToActorLocal(0.0f, 1.0f, kPi * 0.5f, kPi * 0.5f, lx, ly);
		Check(Near(lx, 0.0f) && Near(ly, 1.0f), "Aligned Cam/Actor, W -> actor Forward (0, +1)");
	}

	void TestReversalBrakingAndSeamWrap()
	{
		DirectionalMath dm;
		// Running North (heading = 0.05 rad, camYaw = 0.05 rad, vel = (0, +5 m/s)).
		float heading = 0.05f;
		const float camYaw = 0.05f;
		// Reverse input: hold S (0, -1) -> desiredWorldYaw = pi + 0.05 (South).
		bool sawBrake = false;
		float minBrake = 1.0f;

		for (int i = 0; i < 40; ++i) {
			const float dt = 1.0f / 60.0f;
			// Simulate capsule decelerating while braking, then accelerating South.
			const float velY = (i < 10) ? (5.0f - 0.5f * static_cast<float>(i)) : -3.5f;
			const auto out = dm.Step(0.0f, -1.0f, false, camYaw, heading, 0.0f, velY, dt);
			heading = out.newHeadingRad;
			if (out.inReversalBrake) sawBrake = true;
			minBrake = std::min(minBrake, out.brakeScale);
			Check(heading >= 0.0f && heading < kTwoPi, "Heading stays normalized in [0, 2pi)");
		}

		Check(sawBrake, "180-deg reversal at 5 m/s engages velocity-coupled reversal braking");
		Check(minBrake < 0.45f, "Reversal braking modulates input drive below 0.45x");
		Check(!dm.InReversalBrake(), "Reversal braking releases cleanly after pivot completes");
		const float finalErr = std::abs(WrapPi(heading - Wrap2Pi(camYaw + kPi)));
		std::printf("  180-deg reversal minBrake=%.2f finalHeadingErr=%.3f deg\n",
			minBrake, finalErr * 180.0f / kPi);
		Check(finalErr < 0.02f, "Actor heading converges cleanly to 180-deg target across wrap");
	}

	void TestStandingFreeOrbitPreservesHeading()
	{
		DirectionalMath dm;
		const float initialHeading = 1.23f;
		// Rotate camera 360 degrees with zero movement input -> actor heading must not move!
		for (int i = 0; i < 36; ++i) {
			const float camYaw = static_cast<float>(i) * (kTwoPi / 36.0f);
			const auto out = dm.Step(0.0f, 0.0f, false, camYaw, initialHeading, 0.0f, 0.0f, 1.0f / 60.0f);
			Check(Near(out.newHeadingRad, initialHeading, 1e-5f), "Idle camera orbit keeps actor heading unchanged");
			Check(Near(out.deltaHeadingRad, 0.0f, 1e-5f), "Idle deltaHeading is exactly zero");
		}
	}
}

int main()
{
	TestCameraToActorRemapping();
	TestReversalBrakingAndSeamWrap();
	TestStandingFreeOrbitPreservesHeading();
	if (g_failures == 0) {
		std::printf("osf-locomotion-directional-test: PASS\n");
	}
	return g_failures;
}
