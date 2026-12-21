// Deterministic input timelines through the production movement and air controllers.
// No window, game, controller driver or wall clock required.
#include "Animation/AirborneController.h"
#include "Animation/WallResponse.h"
#include "Config/LocomotionConfig.h"
#include "Matching/MotionMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Movement/DirectionalMath.h"
#include "Movement/SmoothMover.h"
#include "Telemetry/RigMath.h"

#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace
{
	using namespace OSF::Locomotion;
	using namespace Movement;
	const auto cfg = Config::FeelProfile::MakePreset(Config::FeelPreset::kNatural).mover;

	void Require(bool ok, const char* why)
	{
		if (!ok) throw std::runtime_error(why);
	}

	void Wall(int hz, const Matching::MotionDatabase& db)
	{
		const float dt = 1.0f / hz;
		Animation::WallResponse wall;
		Matching::TrajectoryPredictor trajectory;
		const auto profile = Config::FeelProfile::MakePreset(Config::FeelPreset::kNatural);
		Matching::QueryFeatures q{};
		int clip = -1;
		for (int i = 0; i <= hz * 2; ++i) {
			// Simulate a held forward jog whose capsule reaches a wall after 1 s.
			const float y = std::min(i - hz, 0) * dt * cfg.jogSpeedMps;
			float mx = 0, my = 1, vx = 0, vy = cfg.jogSpeedMps;
			wall.Update(true, i / double(hz), dt, 0, y, 0, 0, mx, my, vx, vy,
				[&](float, float, float reach, float) {
					return 0.37f - y <= reach ? Animation::WallHit{ 0.37f - y, 0, -1 } : Animation::WallHit{};
				});
			trajectory.UpdateHistory({ .timeSec = i / double(hz), .capY = y, .moveX = mx, .moveY = my, .hasAuthVel = true,
				.authVelX = vx, .authVelY = vy, .desiredPhysSpeedMps = vy, .simDtSec = dt }, q, profile.trajectory);
			if (wall.Blocked()) q.stopFacing = {};
			trajectory.PredictFuture(q);
			if (i == hz - 1 || i == hz + hz / 5 || i == hz * 2) {
				const auto match = Matching::MotionMatcher::Search(db, q, clip, 0, clip < 0);
				clip = match.clipIndex;
				const auto& chosen = db.clips.at(clip);
				if (i < hz) {
					Require(chosen.gait == Matching::ClipGait::kRunLoop, "Wall approach interrupted open-ground running");
				} else {
					Require(wall.Planted() && !q.isMoving && q.actualSpeedXY < .01f, "Wall did not arrest matching");
					Require(chosen.isStop || chosen.gait == Matching::ClipGait::kIdle, "Stepping into a wall");
				}
			}
		}
		RigMath::TelemetryRow row{};
		row.wallBrace = 0.75f;
		row.wallBlocked = wall.Blocked();
		RigMath::CsvRowBuffer buffer;
		const std::string_view header = RigMath::kCsvHeader;
		const auto csv = RigMath::FormatCsvRow(row, buffer);
		Require(std::count(header.begin(), header.end(), ',') == std::count(csv.begin(), csv.end(), ',') &&
			header.contains(",wall_brace,wall_blocked,ws_dist,") && csv.contains(",0.7500,1,0.00000,"),
			"Missing or misaligned wall telemetry");
	}

	struct Player
	{
		explicit Player(int hz) : dt(1.0f / hz) {}
		float dt;
		float heading = 0;
		GaitSpeedResolver gait;
		KeyboardReleaseGuard guard;
		SmoothMover mover;

		SmoothMover::StepOutput Tick(float y, bool sprint = false, float camera = 0,
			bool zero = false, bool released = false, bool stick = false)
		{
			const float native = zero ? 0.f : std::abs(y) * (sprint ? 7.7f : 5.f);
			const auto key = static_cast<std::uint8_t>(stick || !y ? 0 : y > 0 ? 'W' : 'S');
			if (guard.Update(key, native, mover.Speed() > 0, released)) y = 0;
			const auto g = gait.Resolve({ .inputMag = std::abs(y), .usingGamepadStick = stick,
			    .sprinting = sprint, .vanillaOutSpeed = native });
			const auto s = mover.Step(0, y, g.sprinting, g.walkMode, camera, heading, dt, cfg,
			    false, {}, g.effectiveSpeedScale, g.SpeedOverride());
			heading = WrapPi(heading + dt * s.yawVelRadS);
			Require(std::isfinite(heading) && std::isfinite(s.speed) && s.speed <= cfg.sprintSpeedMps + .1f,
			    "Invalid movement or overspeed");
			return s;
		}
	};

	void Reversal(int hz)
	{
		for (bool sprint : { false, true }) {
			for (bool early : { false, true }) {
				for (int gap = 1; gap <= (hz - 1) / 10; ++gap) {
					Player p(hz);
					for (int n = 0; n < hz; ++n) p.Tick(1, sprint);
					Require(p.Tick(1, sprint, 0, early, early).velY > 2.5f, "Reset before key-up");
					for (int n = 0; n < gap; ++n) Require(p.Tick(0).velY > 0, "Stopped during short gap");
					Require(p.Tick(-1, sprint).velY > 0, "Standing restart on opposite press");
					for (int n = 0; n < hz; ++n) p.Tick(-1, sprint);
					Require(p.mover.VelY() < -2.5f, "Failed to exit in the new direction");
				}
			}
		}
	}

	void Lock(int hz)
	{
		Player p(hz);
		for (int n = 0; n < hz; ++n) p.Tick(1);
		Require(p.mover.Speed() > 0.90f * cfg.jogSpeedMps, "Never reached a jog");
		for (int n = 0; n < hz / 2; ++n) Require(p.Tick(1, false, 0, true).speed == 0, "Locked movement leaked");
		for (int n = 0; n < hz; ++n) p.Tick(1);
		Require(p.mover.VelY() > 0.90f * cfg.jogSpeedMps, "Stuck after unlocking");
	}

	void Jump(int hz, const Matching::MotionDatabase& db)
	{
		using namespace Animation;
		Player p(hz);
		for (int i = 0; i < hz; ++i) p.Tick(1, true);
		const float speed = p.mover.Speed();
		Require(speed > 5, "No sprint before jump");
		AirborneController air;
		air.Configure(db);
		int clip = -1;
		float time = 0;
		bool launch = false, land = false;
		for (int i = 0; i <= 2 * hz; ++i) {
			const float t = i * p.dt;
			const float z = std::max(0.f, 4.6f * t - 4.905f * t * t);
			const auto state = air.Update(db, { .nowSec = t, .dt = p.dt, .capsuleZ = z,
			    .actualSpeedXY = speed, .desiredSpeedXY = speed, .hasMoveIntent = true, .sprintHeld = true,
			    .jumpPressed = i == 1, .inJumpState = z > 0, .hasSyncJumpState = true,
			    .syncJumpState = z > 0 ? (t < .47f ? 1 : 2) : 0, .hasIsTouchingGround = true,
			    .isTouchingGround = z == 0, .isInAir = z > 0, .isLandingGraph = i > 1 && z == 0,
			    .hasGravityScale = true, .hasGroundDistance = true, .groundDistanceM = z }, clip, time);
			if (state.switchedClip) {
				clip = state.clipIndex;
				time = state.entryTimeSec;
			}
			time += p.dt * state.playRate;
			if (state.isAirbornePose) launch = true;
			if (state.justTouchedDown && state.isLandingPose) {
				land = true;
				break;
			}
		}
		Require(launch && land, "Missing jump or landing pose");
		p.mover.SyncFromActual(0, 0, 0, speed);
		Require(p.Tick(-1).velY > 0, "Snapped at touchdown");
		for (int n = 0; n < hz; ++n) p.Tick(-1);
		Require(p.mover.VelY() < -2.5f, "Failed to reverse after landing");
	}

	void Curves(int hz)
	{
		Player p(hz);
		for (int i = 0; i < hz; ++i) p.Tick(1);
		for (int sign : { 1, -1 }) {
			const float start = p.heading;
			float turn = 0;
			for (int i = 1; i <= 2 * hz; ++i) {
				const auto s = p.Tick(1, false, sign * kPi * i / hz);
				Require(s.speed > 1 && !s.inReversalPivot, "Unexpected pivot or stall during continuous camera sweep");
				turn += s.yawVelRadS * p.dt;
			}
			// Mover trails the camera by 73.6 degrees at the end of each
			// 180 deg/s sweep. The return starts with the opposite offset.
			const float lag = -sign * p.heading;
			Require(lag > 1.05f && lag < 1.50f && std::abs(turn + start - sign * 2 * kPi) < 1.50f,
				"Alternating camera loops lost the requested revolution or facing lag");
		}
		for (int i = 0; i < hz; ++i) p.Tick(1);
		Require(std::abs(p.heading) < 0.10f, "Camera steering did not settle after the second loop");
	}

	void Stick(int hz)
	{
		Player p(hz);
		auto move = [&](float y) { return p.Tick(y, false, 0, false, false, true); };
		for (int i = 0; i < hz; ++i) Require(move(.04f).speed == 0, "Stick drift inside deadzone");
		for (int sign : { 1, -1 }) {
			float target = 0;
			for (int i = 1; i <= hz; ++i) {
				const auto s = move(float(sign * i) / hz);
				Require(s.targetSpeed >= target - .001f, "Non-monotonic stick ramp");
				target = s.targetSpeed;
			}
			for (int i = 0; i < hz / 2; ++i) move(float(sign));
			Require(sign * p.mover.VelY() > 0.90f * cfg.jogSpeedMps, "Full stick did not reach jog");
			for (int i = hz; i >= 0; --i) {
				const auto s = move(float(sign * i) / hz);
				Require(s.targetSpeed <= target + .001f, "Stick ramp-down accelerated");
				target = s.targetSpeed;
			}
			for (int i = 0; i < hz; ++i) move(0);
			Require(p.mover.Speed() == 0, "Stick failed to settle");
		}
	}
}

int main()
{
	Matching::MotionDatabase db;
	std::string error;
	if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", error)) {
		std::fprintf(stderr, "%s\n", error.c_str());
		return 2;
	}
	int failures = 0;
	for (int hz : { 30, 60, 120, 144 }) {
		auto run = [&](const char* name, auto scenario) {
			try {
				scenario(hz);
				std::printf("%s,%d,passed\n", name, hz);
			} catch (const std::exception& e) {
				std::printf("%s,%d,failed,%s\n", name, hz, e.what());
				++failures;
			}
		};
		run("reversal", Reversal);
		run("lock", Lock);
		run("jump", [&](int rate) { Jump(rate, db); });
		run("curves", Curves);
		run("stick", Stick);
		run("wall", [&](int rate) { Wall(rate, db); });
	}
	return failures ? 1 : 0;
}
