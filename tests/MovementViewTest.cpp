#include "Telemetry/MovementView.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace OSF::Locomotion;
using namespace OSF::Locomotion::Telemetry::MovementView;

namespace
{
	void Check(bool pass, const char* message)
	{
		if (pass) return;
		std::fprintf(stderr, "FAIL: %s\n", message);
		std::exit(1);
	}
}

int main()
{
	// A fast sprint at right angles to world north should use the physical
	// speed even when the selected animation travels much less per second.
	Matching::TrajectoryPredictor predictor;
	Matching::TrajectoryPredictor::Config cfg;
	cfg.mover.sprintSpeedMps = 7.75f;
	Matching::QueryFeatures query{};
	for (int frame = 0; frame < 60; ++frame) {
		predictor.UpdateHistory({
			.timeSec = frame / 60.0,
			.capX = frame * 7.75f / 60,
			.headingRad = Math::kPi * 0.5f,
			.camYawRad = Math::kPi * 0.5f,
			.moveY = 1,
			.sprintHeld = true,
			.hasAuthVel = true,
			.authVelX = 7.75f,
			.desiredPhysSpeedMps = 7.75f
		}, query, cfg);
	}
	const auto sprint = Predict(predictor, query);
	Check(std::abs(sprint.back().offset.x - 7.75f) < 0.02f && std::abs(sprint.back().offset.y) < 0.01f &&
		sprint.front().facing.x > 0.99f, "Fast Sprint forecast in world metres");
	Check(query.trajPosXY[1][1] == 0 && predictor.SmoothedVelX() == 7.75f, "drawing preserves the query and mover");

	// Strafe keeps its own pending heading and scale, even with an older
	// holstered rollout still present.
	query = {};
	for (int frame = 60; frame < 120; ++frame) {
		predictor.UpdateHistoryStrafe({
			.timeSec = frame / 60.0,
			.capX = 7.75f - (frame - 60) * 4.0f / 60,
			.moveX = -1,
			.hasNativeSpeed = true,
			.nativeSpeedMps = 4,
			.hasAuthVel = true,
			.authVelX = -4
		}, query, cfg);
	}
	const auto strafe = Predict(predictor, query);
	Check(strafe.back().offset.x < -2 && std::abs(strafe.back().offset.y) < 0.01f &&
		strafe.back().facing.y > 0.99f, "strafe travel and facing are independent");

	for (const int hz : { 30, 60, 120, 144 }) {
		Trail trail;
		for (int i = 0; i <= 3 * hz; ++i) {
			const auto t = static_cast<double>(i) / hz;
			trail.Push({ t, { static_cast<float>(t) }, { static_cast<float>(-2 * t) } });
		}
		Check(trail.Points().size() <= 61 && trail.Points().back().time >= 1.0 &&
			trail.Points().back().time < 1.08, "trail keeps two seconds at variable frame rates");
		Check(std::abs(trail.Acceleration().x + 2) < 0.001f, "braking acceleration points backwards");
		trail.Push({ 3.01, { 99 } });
		Check(trail.Points().size() == 1 && trail.Acceleration().x == 0, "no teleport streak or false acceleration");
		trail.Push({ 4.0, { 99 } });
		Check(trail.Points().size() == 1, "pause gap resets history");
	}
}
