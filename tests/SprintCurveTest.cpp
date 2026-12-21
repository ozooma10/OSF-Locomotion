#include "Matching/SprintCurve.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

namespace
{
	using namespace OSF::Locomotion::Matching;
	constexpr float kDeg = 0.01745329252f;
	int g_failures = 0;

	void Check(bool ok, const char* message)
	{
		if (!ok) {
			++g_failures;
			std::fprintf(stderr, "FAIL: %s\n", message);
		}
	}

	// No local GASP install required. Also accept the actual bake as an optional argument.
	void Fixture(MotionDatabase& db)
	{
		auto add = [&](const char* name, int count, float angle) {
			ClipEntry clip;
			clip.name = name;
			static_cast<ClipRole&>(clip) = ClipRole::FromLegacyName(name, count == 61);
			clip.startFrameIndex = static_cast<unsigned>(db.frames.size());
			clip.frameCount = count;
			db.clips.push_back(clip);
			float x[99]{}, y[99]{};
			for (int i = 1; i < count; ++i) {
				const float h = (clip.isLoop ? angle : angle * std::clamp((i - 25.5f) / 7.f, -1.f, 1.f)) * kDeg;
				x[i] = x[i - 1] + std::sin(h) * .23f;
				y[i] = y[i - 1] + std::cos(h) * .23f;
			}
			for (int i = 0; i < count; ++i) {
				MmdbFrame f;
				f.rootSpeedXY = clip.isLoop ? 7.159f : 5.2f;
				f.trajPosXY[1][0] = x[6];
				f.trajPosXY[1][1] = y[6];
				if (i >= 6) {
					f.trajPosXY[0][0] = x[i - 6] - x[i];
					f.trajPosXY[0][1] = y[i - 6] - y[i];
				}
				f.lFootLocal[2] = .1f + std::abs(i - 22) * .01f;
				f.rFootLocal[2] = .5f;
				db.frames.push_back(f);
			}
		};
		add("M_Neutral_Sprint_Loop_F_L_20", 61, -20.f);
		add("M_Neutral_Sprint_Loop_F_R_20", 61, 20.f);
		add("M_Neutral_Sprint_Diamond_FL_FR_Lfoot", 99, 45.f);
		add("M_Neutral_Sprint_Diamond_FL_FR_Rfoot", 99, 45.f);
		add("M_Neutral_Sprint_Diamond_FR_FL_Lfoot", 94, -45.f);
		add("M_Neutral_Sprint_Diamond_FR_FL_Rfoot", 97, -45.f);
	}

	int Straight(MotionDatabase& db)
	{
		ClipEntry straight;
		straight.name = "M_Relaxed_Sprint_Loop_F";
		straight.gait = ClipGait::kSprint;
		straight.isLoop = true;
		db.clips.push_back(straight);
		return static_cast<int>(db.clips.size()) - 1;
	}

	void CheckRollingSprint(const MotionDatabase& db, int straight, float gap, int expected)
	{
		// Use the same heading and travel signals as the holstered driver.
		using namespace OSF::Locomotion;
		for (int fps : {30, 60, 120, 144}) {
			const float dt = 1.f / static_cast<float>(fps);
			Movement::SmoothMover mover;
			TrajectoryPredictor trajectory;
			QueryFeatures q;
			SprintCurve curve;
			curve.Bind(db);
			float x = 0.f, y = 0.f, heading = 0.f;
			int changes = 0;
			for (int i = 0; i < 3 * fps; ++i) {
				const bool rolling = i >= fps && (i % fps) * dt < gap;
				const float axis = rolling ? 0.f : (i / fps == 1 ? .7071f : -.7071f);
				const float ahead = rolling ? 1.f : .7071f;
				const auto move = mover.Step(axis, ahead, true, false, 0.f, heading, dt);
				x += move.velX * dt;
				y += move.velY * dt;
				heading += move.yawVelRadS * dt;
				trajectory.UpdateHistory({ .timeSec = i * dt, .capX = x, .capY = y, .headingRad = heading, .moveX = axis,
					.moveY = ahead, .sprintHeld = true, .inReversalHint = move.inReversalPivot,
					.committedTurnSign = move.committedTurnSign, .hasAuthVel = true, .authVelX = move.velX,
					.authVelY = move.velY }, q);
				float right, forward;
				Math::WorldDeltaToActorLocal(trajectory.SmoothedVelX(), trajectory.SmoothedVelY(), heading, right, forward);
				const auto result = curve.Select(db, q,
					{right, forward, axis, ahead, q.headingYawRateCw, dt, true}, straight, 0);
				if (!curve.Diamond(result.clip)) continue;
				++changes;
				Check(axis * curve.HeadingCw(result.clip, 17.f) < 0.f, "crossover follows the new diagonal");
			}
			Check(changes == expected, "only continuous rolls between diagonals trigger crossovers");
		}
	}

	void TestStaleTracks()
	{
		MotionDatabase db;
		Fixture(db);
		SprintCurve curve;
		curve.Bind(db);
		const auto steer = [&](int current, float turnRate = 1.5f) {
			curve.Reset();
			QueryFeatures q;
			q.isMoving = q.sprintHeld = true;
			q.actualSpeedXY = 5.98f;
			q.camYawRateCw = turnRate;
			const SprintCurve::Input in{ .forwardMps = q.actualSpeedXY, .inputY = 1.f,
				.turnRateRadSec = q.camYawRateCw, .dt = 1.f/60.f, .eligible = true };
			SprintCurve::Pick pick;
			for (int tick = 0; tick < 18; ++tick) pick = curve.Select(db, q, in, current, 1);
			return pick.clip;
		};
		Check(steer(1) == 0 && steer(0) == 0, "Fixture exercises entry and continuation of the left track");
		auto& left = db.clips[0];
		const auto original = left;
		left.frameCount = 2;
		Check(steer(1) == -1 && steer(0) == -1, "A shorter clip cannot borrow its neighbor's frames");
		left = original;
		left.startFrameIndex = UINT32_MAX;
		Check(steer(1) == -1 && steer(0) == -1, "A stale frame offset cannot wrap");
		left = original;
		left.sprintTrack = -1;
		Check(steer(1) == -1 && steer(0) == -1, "Same-length unrelated replacements cannot reuse steering history");
		left = original;
		Check(steer(1) == 0, "A valid track remains selectable after rejecting stale data");

		// Keep a straight loop at index zero but remove the higher steering slots.
		db.clips.resize(1);
		db.clips[0].sprintTrack = -1;
		db.clips[0].gait = ClipGait::kSprint;
		Check(steer(0, -1.5f) == -1, "Smaller bank ignores out-of-range cached tracks");
	}

	void Test(const MotionDatabase& db, int straight)
	{
		SprintCurve curve;
		curve.Bind(db);
		Check(!curve.Owns(-1) && !curve.Owns(straight), "ordinary clips remain with the matcher");
		QueryFeatures q;
		q.isMoving = q.sprintHeld = true;
		q.actualSpeedXY = 5.98f;
		SprintCurve::Input in{ .forwardMps = q.actualSpeedXY, .inputY = 1.f, .dt = 1.f/120.f, .eligible = true };
		auto advance = [&](float seconds) {
			SprintCurve::Pick result;
			for (int i = 0; i < std::lround(seconds / in.dt); ++i)
				result = curve.Select(db, q, in, straight, 0);
			return result;
		};
		for (int dir : {-1, 1}) {
			for (float fps : {30.f, 60.f, 120.f, 144.f}) {
				for (float scale : {1.f, 1.5f, 2.25f}) {
					curve.Reset();
					q.speedScale = scale;
					q.actualSpeedXY = in.forwardMps = 5.98f * scale;
					in.dt = 1.f / fps;
					in.turnRateRadSec = dir * 1.50f;
					q.camYawRateCw = in.turnRateRadSec;
					Check(advance(.1f).clip < 0, "short pulse ignores curve");
					auto pick = advance(.17f);
					Check(curve.Owns(pick.clip) && !curve.Diamond(pick.clip), "loop selected");
					Check(std::abs(pick.yawCcw + 20.f * dir * kDeg) < .001f, "curve banks into physical turn");
					Check(std::abs(pick.rate * 7.159f - in.forwardMps) < .01f, "loop tracks speed");
					auto keep = curve.Select(db, q, in, pick.clip, 52);
					Check(keep.clip == pick.clip && keep.frame == 52, "no stride restart");
					in.turnRateRadSec = 0.f;
					Check(advance(.125f).clip < 0, "straight travel releases loop");
				}
			}
			q.speedScale = 1.f;
			q.actualSpeedXY = in.forwardMps = 5.98f;
			in.dt = 1.f / 120.f;
			in.inputX = -dir * .707f;
			in.inputY = .707f;
			in.turnRateRadSec = 0.f;
			curve.Reset();
			Check(advance(.084f).clip < 0, "short settled diagonal arms without switching");
			in.inputX = 0.f;
			(void)advance(.042f);
			in.inputX = dir * .707f;
			in.turnRateRadSec = dir * 2.f;
			Check(advance(.04f).clip < 0, "crossover is debounced");
			auto pick = advance(.0084f);
			Check(curve.Diamond(pick.clip) && pick.frame >= 18 && pick.frame <= 24, "enter near crossover plant");
			Check(curve.HeadingCw(pick.clip, 17.f) * dir < -.7f && curve.HeadingCw(pick.clip, 39.f) * dir > .45f,
				"authored travel changes side");
			Check(curve.Select(db, q, in, pick.clip, 29).clip == pick.clip, "continue push-off");
			Check(curve.Select(db, q, in, pick.clip, 34).clip < 0, "skip long diagonal exit");
			Check(!curve.Diamond(advance(.2f).clip), "one cut per input change");
			in.inputX = -in.inputX;
			Check(curve.Select(db, q, in, pick.clip, 24).clip < 0, "turn back cancels crossover immediately");
			curve.Reset();
			in.turnRateRadSec = 0.f;
			(void)advance(.16f);
			in.inputX = -in.inputX;
			q.turnAngleRad = 1.49f;
			pick = advance(.05f);
			Check(curve.Diamond(pick.clip), "key crossover precedes the filtered body yaw");
			q.turnAngleRad = .5f;
			q.actualSpeedXY = 3.5f;
			Check(curve.Select(db, q, in, pick.clip, 26).clip == pick.clip, "apex slowdown keeps plant");
			q.actualSpeedXY = 5.98f;
			q.turnAngleRad = 0.f;
			in.inputX = 0.f;
			in.inputY = 1.f;
		}
		for (auto field : {&QueryFeatures::inReversal, &QueryFeatures::walkMode, &QueryFeatures::strafeMode,
				&QueryFeatures::isCrouching, &QueryFeatures::brakingFromSprint}) {
			q.*field = true;
			Check(advance(.3f).clip < 0, "other movement states retain ownership");
			q.*field = false;
		}
		q.slopeState = 1;
		Check(advance(.3f).clip < 0, "slope yields");
		q.slopeState = 0;
		in.eligible = false;
		Check(advance(.3f).clip < 0, "external ownership yields");
		in.eligible = true;
		in.turnRateRadSec = 1.5f;
		in.inputY = 0.f;
		in.inputX = -1.f;
		Check(advance(.3f).clip < 0, "A to D never triggers");
		in.inputY = 1.f;
		in.inputX = 0.f;
		q.cameraSteering = q.isCircling = true;
		q.camYawRateCw = q.steerYawRateCw = 0.f;
		Check(advance(.3f).clip < 0, "refacing on a straight launch is not a bend");
		q.steerYawRateCw = -1.5f;
		Check(advance(.3f).clip < 0, "opposing steering releases the bend");
		q.steerYawRateCw = 1.5f;
		Check(advance(.3f).clip >= 0, "recovers on a new sustained curve");
		in.turnRateRadSec = std::numeric_limits<float>::quiet_NaN();
		Check(advance(.1f).clip < 0, "invalid input yields");
		curve.Bind(MotionDatabase{});
		in.turnRateRadSec = 1.5f;
		Check(advance(.3f).clip < 0, "missing steering clips use existing matcher");
	}
}

int main(int argc, char** argv)
{
	TestStaleTracks();
	MotionDatabase db;
	if (argc > 1) {
		std::string error;
		if (!db.LoadFromFile(argv[1], error)) {
			std::fprintf(stderr, "Cannot read sprint fixture: %s\n", error.c_str());
			return 2;
		}
	} else {
		Fixture(db);
	}
	const auto loop = std::ranges::find(db.clips, "M_Relaxed_Sprint_Loop_F", &ClipEntry::name);
	const int straight = argc > 1 ? static_cast<int>(loop - db.clips.begin()) : Straight(db);
	if (straight >= static_cast<int>(db.clips.size())) return 1;
	Test(db, straight);
	CheckRollingSprint(db, straight, 0.f, 2);
	CheckRollingSprint(db, straight, .125f, 2);
	CheckRollingSprint(db, straight, .225f, 0);
	if (!g_failures) std::puts("Sprint curve and directional crossover checks passed.");
	return g_failures ? 1 : 0;
}
