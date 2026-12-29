// Light lightsaber cuts: when one starts, whom it is for, and where the turn and the last step leave the body at the hit.
#include "Movement/SaberAssist.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <functional>
#include <span>
#include <string_view>
#include <vector>

using namespace OSF::Locomotion;
using namespace OSF::Locomotion::Math;
using Movement::kSaberCuts;
using Movement::SaberAssist;
using Movement::SaberCut;
using Movement::SaberSwingWatch;

namespace
{
	int  g_failures = 0;
	bool g_print = false;

	void Check(bool ok, const char* what, double got = 0.0)
	{
		if (ok) return;
		std::printf("FAIL: %s (%.3f)\n", what, got);
		++g_failures;
	}

	constexpr std::uint64_t kMs = 1'000'000;

	void Swings()
	{
		// Frames 8 ms apart. The number comes 26 ms after the first frame of the cut, or did not change.
		const auto starts = [](SaberSwingWatch& watch, std::uint64_t from, std::int32_t before, std::int32_t after, std::uint64_t comesMs) {
			for (std::uint64_t t = 0; t < 200; t += 8) {
				if (const auto swing = watch.Update((from + t) * kMs, t >= comesMs ? after : before)) return std::pair{ swing->cut->code, static_cast<float>(from + t - swing->beganNs / kMs) * 1e-3f };
			}
			return std::pair{ 0, 0.0f };
		};
		SaberSwingWatch watch;
		(void)watch.Update(900 * kMs, 0);
		watch.Press(992 * kMs);
		watch.ClipEnds(1000 * kMs);
		auto got = starts(watch, 1000, 0, 11, 26);
		Check(got.first == 11 && std::abs(got.second - 0.032f) < 1e-4f, "A cut starts with its number and knows how old it is", got.second);
		Check(starts(watch, 1300, 11, 1, 100).first == 0, "The hit starts nothing");

		watch.Press(2000 * kMs);
		watch.ClipEnds(2000 * kMs);
		Check(starts(watch, 2000, 1, 12, 34).first == 12, "The next cut of the chain starts");

		// Broken off before its hit, so the number stays.
		watch.Press(2300 * kMs);
		watch.ClipEnds(2307 * kMs);
		got = starts(watch, 2307, 12, 12, 0);
		Check(got.first == 12 && got.second >= 0.045f && got.second < 0.056f, "The same cut again starts without a change", got.second);

		watch.ClipEnds(3000 * kMs);
		Check(starts(watch, 3000, 12, 12, 0).first == 0, "A clip that ends without an attack is no cut");
		watch.Press(3900 * kMs);
		watch.ClipEnds(4000 * kMs);
		Check(starts(watch, 4000, 0, 11, 20).first == 0, "An attack long before is none either");
		for (const int heavy : { 16, 17, 22 }) {
			watch.Press(5000 * kMs);
			watch.ClipEnds(5005 * kMs);
			Check(starts(watch, 5005, 0, heavy, 26).first == 0, "Heavy attacks stay with the game", heavy);
		}
		watch.Press(6000 * kMs);
		watch.ClipEnds(6005 * kMs);
		watch.Reset();
		Check(starts(watch, 6005, 0, 11, 26).first == 0, "Another world forgets the cut");
	}

	struct Scene
	{
		int                             cut = 0;
		std::vector<SaberAssist::Enemy> enemies;
		Vec2                            stick{};
		Vec2                            velocity{};
		float                           heading = 0.0f;
		float                           cameraYaw = 0.0f;
		float                           fps = 60.0f;
		float                           lateSec = 0.034f;
		int                             lagTicks = 1;      // Until the capsule has done what was commanded.
		float                           wallY = 1e3f;      // Nobody gets past it.
		float                           stiffSec = 0.0f;   // So far into the cut the game does not turn the body.
		std::function<void(Scene&, float)> during;         // With the seconds into the cut.
	};

	struct Result
	{
		Vec2          at{}, enemyAt{};   // At the hit.
		float         heading = 0.0f;
		float         speed = 0.0f;
		std::uint32_t target = 0;
		float         topMps = 0.0f, topMps2 = 0.0f, topTurnRadS = 0.0f;
		Vec2          last{}, lastVelocity{};
		float         endSec = 0.0f;
		std::optional<SaberAssist::Hit> report{};
	};

	Result Play(Scene scene)
	{
		constexpr float kRunMps = 3.83f;
		const float dt = 1.0f / scene.fps;
		const auto& cut = kSaberCuts[static_cast<std::size_t>(scene.cut)];
		SaberAssist assist;
		Vec2  at{}, velocity = scene.velocity;
		float heading = scene.heading, sec = scene.lateSec;
		std::deque<Vec2> late;
		const auto tick = [&] {
			return assist.Step({ .dt = dt, .at = at, .velocity = velocity, .heading = heading, .stick = scene.stick, .cameraYaw = scene.cameraYaw,
				.runMps = kRunMps * std::min(scene.stick.Length(), 1.0f), .enemies = scene.enemies }, {});
		};
		const auto move = [&](Vec2 by) {
			late.push_back(by);
			if (static_cast<int>(late.size()) <= scene.lagTicks) return;
			at = at + late.front();
			at.y = std::min(at.y, scene.wallY);
			late.pop_front();
		};
		for (int i = 0; i < 20; ++i) {
			Check(!tick(), "Nothing is steered between cuts");
			late.push_back(velocity * dt);
			while (static_cast<int>(late.size()) > scene.lagTicks) late.pop_front();
		}
		Result out;
		bool   hit = false;
		int    reports = 0;
		assist.Start(cut, sec);
		while (assist.Active()) {
			if (scene.during) scene.during(scene, sec);
			for (auto& enemy : scene.enemies) enemy.at = enemy.at + enemy.velocity * dt;
			const auto drive = tick();
			if (!drive) break;
			if (const auto report = assist.TakeHit()) {
				++reports;
				out.report = report;
				Check(report->code == cut.code && report->target == (scene.enemies.empty() ? 0u : assist.Target()),
					"The log names the cut and its target, if they are still there", report->code);
				if (report->target && scene.lagTicks <= 1 && scene.wallY > 1e2f && scene.stiffSec == 0.0f) {
					// A run does not turn around to somebody it has passed.
					const auto  met = std::ranges::find(scene.enemies, report->target, &SaberAssist::Enemy::id)->at - at;
					const bool  passed = velocity.Length() > 1.0f && std::abs(WrapPi(met.Heading() - velocity.Heading())) > SaberAssist::Feel{}.twistRad;
					Check(report->meters < 3.0f && (passed || std::abs(report->offRad) < 1.0f), "The log tells how the cut met them", report->offRad);
				}
			}
			if (assist.Target()) out.target = assist.Target();
			out.topMps = std::max(out.topMps, drive->velocity.Length());
			out.topMps2 = std::max(out.topMps2, (drive->velocity - velocity).Length() / dt);
			out.topTurnRadS = std::max(out.topTurnRadS, std::abs(WrapPi(drive->heading - heading)) / dt);
			velocity = drive->velocity;
			if (sec >= scene.stiffSec) heading = drive->heading;
			move(velocity * dt);
			sec += dt;
			if (!hit && sec >= cut.hitSec) {
				hit = true;
				// What the capsule still owes is on its way.
				out.at = at;
				for (const auto& step : late) out.at = out.at + step;
				out.heading = heading;
				out.speed = velocity.Length();
				for (const auto& enemy : scene.enemies) {
					if (enemy.id == out.target) out.enemyAt = enemy.at;
				}
			}
		}
		Check(reports == 1, "Every cut is logged once", reports);
		out.endSec = sec;
		out.last = at;
		out.lastVelocity = velocity;
		return out;
	}

	[[nodiscard]] float Gap(const Result& r) { return (r.enemyAt - r.at).Length(); }
	[[nodiscard]] float Off(const Result& r, int cut)
	{
		return std::abs(WrapPi(r.heading - (r.enemyAt - r.at).Heading() - kSaberCuts[static_cast<std::size_t>(cut)].noseRad)) * kRadToDeg;
	}
	[[nodiscard]] SaberAssist::Enemy At(std::uint32_t id, float degrees, float meters, Vec2 velocity = {})
	{
		return { id, Ahead(degrees * kDegToRad) * meters, velocity };
	}

	void CheckLimits(const Result& r, const Scene& scene, const char* name)
	{
		// 45 m/s^2 within a tick. The mean speeds of two ticks may differ a little more as a step arrives.
		const bool gentle = r.topMps <= 7.1f && r.topMps2 <= 62.0f && r.topTurnRadS <= 18.1f;
		if (!gentle) std::printf("  %s: %.0f fps, cut %d: %.2f m/s, %.1f m/s2, %.1f rad/s\n", name, scene.fps, scene.cut + 11, r.topMps, r.topMps2, r.topTurnRadS);
		Check(gentle, "The body stays within what a step may do");
	}

	// From rest: the blade distance and the turn at every frame rate, delay and side.
	void Stands()
	{
		float worstGap = 0.0f, worstOff = 0.0f;
		for (int cut = 0; cut < 5; ++cut) {
			for (const float fps : { 30.0f, 60.0f, 144.0f }) {
				for (const float late : { 0.026f, 0.051f }) {
					for (const float side : { 0.0f, 40.0f, -65.0f }) {
						for (const float away : { 0.0f, 0.5f }) {
							const auto& c = kSaberCuts[static_cast<std::size_t>(cut)];
							const Scene scene{ .cut = cut, .enemies = { At(7, side, c.stopM + away) }, .fps = fps, .lateSec = late, .lagTicks = fps > 100 ? 2 : 1 };
							const auto  r = Play(scene);
							CheckLimits(r, scene, "stands");
							Check(r.target == 7, "Somebody in reach is found from rest", side);
							worstGap = std::max(worstGap, std::abs(Gap(r) - c.stopM));
							worstOff = std::max(worstOff, Off(r, cut));
							Check(r.lastVelocity.Length() < 0.6f, "The step ends standing", r.lastVelocity.Length());
							Check(r.endSec >= c.nextSec, "It holds until the next cut may start", r.endSec);
						}
					}
				}
			}
		}
		if (g_print) std::printf("from rest: distance within %.3f m, turn within %.1f degrees\n", worstGap, worstOff);
		Check(worstGap < 0.16f, "The blade distance is right at the hit", worstGap);
		Check(worstOff < 8.0f, "The body faces them as the cut needs it", worstOff);
	}

	void Picks()
	{
		const std::vector two{ At(1, -35.0f, 1.9f), At(2, 40.0f, 1.8f) };
		Check(Play({ .enemies = two, .stick = Ahead(-0.6f), .velocity = Ahead(-0.6f) * 3.8f }).target == 1, "The stick picks the left one");
		Check(Play({ .enemies = two, .stick = Ahead(0.7f), .velocity = Ahead(0.7f) * 3.8f }).target == 2, "The stick picks the right one");
		Check(Play({ .enemies = two, .cameraYaw = -0.6f }).target == 1, "At rest the camera picks");
		Check(Play({ .enemies = { At(1, 180.0f, 1.6f) }, .cameraYaw = 0.0f }).target == 0, "Nobody behind the camera is meant at rest");
		Check(Play({ .enemies = { At(1, 180.0f, 1.6f) }, .stick = Ahead(kPi) }).target == 1, "A stick pulled back turns around");
		Check(Play({ .enemies = { At(3, 0.0f, 3.9f) } }).target == 0, "Nobody is dragged across the room");
		Check(Play({ .cut = 2, .enemies = { At(3, 0.0f, 2.8f) }, .stick = Ahead(0.0f), .velocity = Ahead(0.0f) * 3.8f }).target == 0,
			"The quickest cut does not leap at somebody it cannot reach in time");
		Check(Play({}).target == 0, "Without enemies nothing is found");
	}

	void Runs()
	{
		for (int cut = 0; cut < 5; ++cut) {
			// Straight at them: no running through, no backing away.
			const Scene into{ .cut = cut, .enemies = { At(4, 0.0f, 2.1f) }, .stick = { 0.0f, 1.0f }, .velocity = { 0.0f, 3.83f } };
			const auto  r = Play(into);
			CheckLimits(r, into, "into");
			Check(r.target == 4 && Gap(r) > 0.80f && Gap(r) < kSaberCuts[static_cast<std::size_t>(cut)].stopM + 0.16f, "A run ends in blade distance", Gap(r));
			// Past them: the run goes on.
			const Scene past{ .cut = cut, .enemies = { { 5, { 1.0f, 1.4f }, {} } }, .stick = { 0.0f, 1.0f }, .velocity = { 0.0f, 3.83f } };
			const auto  p = Play(past);
			CheckLimits(p, past, "past");
			Check(p.lastVelocity.Length() > 2.5f, "Who runs past keeps running", p.lastVelocity.Length());
		}
		// Letting go of the stick hands back a body that slows down, and pulling back moves away after the hit.
		const auto back = Play({ .enemies = { At(6, 0.0f, 1.7f) }, .during = [](Scene& scene, float sec) {
			if (sec > 0.50f) scene.stick = { 0.0f, -1.0f };
		} });
		Check(back.target == 6, "Found before the retreat");
	}

	// Who runs past somebody is not pulled in further than the blade needs, and still meets them.
	void Reaches()
	{
		for (int cut = 0; cut < 5; ++cut) {
			const Scene scene{ .cut = cut, .enemies = { { 21, { 1.35f, 0.9f }, {} } }, .stick = { 0.0f, 1.0f }, .velocity = { 0.0f, 3.83f } };
			const auto  r = Play(scene);
			CheckLimits(r, scene, "reaches");
			Check(r.target == 21 && Gap(r) < 1.50f, "A run past somebody keeps them in reach", Gap(r));
			Check(r.speed > 0.75f * 3.83f, "It keeps its pace at the hit", r.speed);
			if (g_print) std::printf("past somebody 1.35 m aside, cut %d: %.2f m away at the hit, %.2f m/s\n", cut + 11, Gap(r), r.speed);
		}
	}

	// Nobody ends up inside the enemy: not who runs at them, not who they charge at, and not who already stood there.
	void KeepsDistance()
	{
		constexpr float kChargeMps = 2.8f;  // Spacers in a recorded fight.
		for (int cut = 0; cut < 5; ++cut) {
			const float stopM = kSaberCuts[static_cast<std::size_t>(cut)].stopM;
			const auto  check = [&](const Scene& scene, const char* what) {
				const auto r = Play(scene);
				CheckLimits(r, scene, what);
				if (g_print) std::printf("%s, cut %d: %.2f m away at the hit, wants %.2f m, %.2f m/s\n", what, cut + 11, Gap(r), stopM, r.speed);
				Check(r.target == 22 && Gap(r) > stopM - 0.20f && Gap(r) < 1.50f, what, Gap(r));
				return r;
			};
			check({ .cut = cut, .enemies = { At(22, 0.0f, 0.70f) } }, "Who stands in the enemy steps back");
			// The stick says to stay close, so they only give a little.
			for (const float aside : { 0.0f, 0.1f, -0.1f }) {
				const Scene scene{ .cut = cut, .enemies = { At(22, 0.0f, 0.70f) }, .stick = { aside, 1.0f } };
				const auto  r = Play(scene);
				CheckLimits(r, scene, "Who pushes into the enemy gives a little");
				if (g_print) std::printf("Who pushes into the enemy, cut %d: %.2f m away at the hit\n", cut + 11, Gap(r));
				Check(r.target == 22 && Gap(r) > 0.75f && Gap(r) < 0.85f, "Who pushes into the enemy gives a little", Gap(r));
			}
			// They walk until they touch.
			const auto walks = [](Scene& scene, float) {
				if (scene.enemies[0].at.Length() < 0.90f) scene.enemies[0].velocity = {};
			};
			check({ .cut = cut, .enemies = { At(22, 0.0f, 2.2f, { 0.0f, -kChargeMps }) }, .during = walks }, "Who is charged at keeps the enemy off");
			for (const float aside : { 0.5f, 0.8f }) {
				const auto r = check({ .cut = cut, .enemies = { { 22, { aside, 1.0f }, {} } }, .stick = { 0.0f, 1.0f }, .velocity = { 0.0f, 3.83f } }, "Who runs past close by keeps clear");
				Check(r.speed > 0.70f * 3.83f, "They keep their pace", r.speed);
			}
		}
	}

	// How fast the body moves in a chain of cuts beside an enemy, in shares of the run. The stick stays where it is.
	[[nodiscard]] float PaceInCombo(float stickDeg, float meters)
	{
		constexpr float kRunMps = 4.3f, kDt = 1.0f / 60.0f, kLateSec = 0.034f;
		const std::array enemies{ At(20, 0.0f, meters) };
		const Vec2  stick = Ahead(stickDeg * kDegToRad);
		SaberAssist assist;
		Vec2  at{}, velocity = stick * kRunMps;
		float heading = stickDeg * kDegToRad, way = 0.0f, sec = 0.0f;
		for (const auto& cut : std::span{ kSaberCuts }.first(2)) {
			assist.Start(cut, kLateSec);
			for (float passed = kLateSec; passed < cut.nextSec; passed += kDt) {
				const auto drive = assist.Step({ .dt = kDt, .at = at, .velocity = velocity, .heading = heading, .stick = stick,
					.runMps = kRunMps, .enemies = enemies }, {});
				if (!drive) break;
				velocity = drive->velocity;
				heading = drive->heading;
				at = at + velocity * kDt;
				way += velocity.Length() * kDt;
				sec += kDt;
			}
		}
		return way / sec / kRunMps;
	}

	void KeepsRunning()
	{
		for (const float meters : { 1.2f, 1.6f, 2.2f }) {
			for (const float angle : { 0.0f, 10.0f, 22.5f, 30.0f, 45.0f, 60.0f, 90.0f, 135.0f }) {
				const float pace = PaceInCombo(angle, meters), other = PaceInCombo(-angle, meters);
				if (g_print) std::printf("%.1f m away, stick %.1f degrees off: %.0f%% of the run\n", meters, angle, pace * 100.0f);
				Check(std::abs(pace - other) < 0.05f, "Both sides of an enemy are alike", other);
				// A step that keeps them in reach may cost some of it.
				if (angle >= 22.5f) Check(pace > 0.70f, "A stick that leads past the enemy keeps its pace through the cuts", pace);
				else if (angle == 0.0f) Check(pace < 0.60f, "A stick held into the enemy still ends in blade distance", pace);
			}
		}
	}

	// The stick jumps in the middle of a chain of cuts. In a recorded fight Genesis was back at a run within 0.2 s.
	void Turns()
	{
		constexpr float kRunMps = 4.3f, kDt = 1.0f / 60.0f, kLateSec = 0.034f;
		const std::array far{ At(30, 180.0f, 30.0f) }, beside{ At(30, 90.0f, 1.3f) };
		for (const bool close : { false, true }) {
			for (const float angle : { 90.0f, 135.0f, 180.0f }) {
				float slowSec = 0.0f, slowest = 1e3f, topMps2 = 0.0f;
				for (const float at : { 0.10f, 0.25f, 0.40f, 0.55f }) {
					SaberAssist assist;
					const Vec2  before = Ahead(0.0f), after = Ahead(-angle * kDegToRad);  // Away from whoever is beside.
					Vec2  body{}, velocity = before * kRunMps;
					float heading = 0.0f, sec = 0.0f, slow = 0.0f, backSec = 1.0f;
					for (const auto& cut : std::span{ kSaberCuts }.first(2)) {
						assist.Start(cut, kLateSec);
						for (float passed = kLateSec; passed < cut.nextSec; passed += kDt, sec += kDt) {
							const Vec2 stick = sec < at ? before : after;
							const auto drive = assist.Step({ .dt = kDt, .at = body, .velocity = velocity, .heading = heading, .stick = stick,
								.runMps = kRunMps, .enemies = close ? beside : far }, {});
							if (!drive) break;
							topMps2 = std::max(topMps2, (drive->velocity - velocity).Length() / kDt);
							velocity = drive->velocity;
							heading = drive->heading;
							body = body + velocity * kDt;
							if (sec < at) continue;
							if (velocity.Length() < 2.0f) slow += kDt;
							slowest = std::min(slowest, velocity.Length());
							if (backSec == 1.0f && Dot(velocity, after) > 3.6f) backSec = sec - at;
						}
					}
					slowSec = std::max(slowSec, slow);
					if (g_print) std::printf("%s, %.0f degrees at %.2f s: back at a run after %.2f s, %.2f s below 2 m/s\n", close ? "beside an enemy" : "in the open", angle, at, backSec, slow);
					Check(backSec < (close ? 0.45f : 0.25f), "A turn in a fight is back at a run", backSec);
				}
				Check(slowSec < (close ? 0.25f : 0.12f), "A turn in a fight does not stand", slowSec);
				if (angle == 90.0f && !close) Check(slowest > 2.5f, "A turn to the side keeps its pace", slowest);
				Check(topMps2 < 65.0f, "A turn stays within what a step may do", topMps2);
			}
		}
	}

	void Moves()
	{
		for (const Vec2 speed : { Vec2{ 0.0f, 1.5f }, Vec2{ 1.5f, 0.0f }, Vec2{ -1.2f, -1.2f } }) {
			const Scene scene{ .enemies = { At(8, 0.0f, 1.9f, speed) } };
			const auto  r = Play(scene);
			CheckLimits(r, scene, "walks");
			Check(r.target == 8 && std::abs(Gap(r) - kSaberCuts[0].stopM) < 0.30f && Off(r, 0) < 15.0f, "Somebody who walks is still met", Gap(r));
		}
		// They come into reach after the cut began.
		const auto late = Play({ .enemies = { At(9, 0.0f, 3.6f, { 0.0f, -4.0f }) } });
		Check(late.target == 9, "A cut into the air finds somebody who comes");
		// They are gone from the list in the middle of it.
		const auto gone = Play({ .enemies = { At(10, 0.0f, 1.8f) }, .during = [](Scene& scene, float sec) {
			if (sec > 0.2f) scene.enemies.clear();
		} });
		Check(gone.target == 10 && std::isfinite(gone.last.x) && std::abs((Vec2{ 0.0f, 1.8f } - gone.last).Length() - kSaberCuts[0].stopM) < 0.2f,
			"The step ends where they were last seen", gone.last.y);
	}

	// A run keeps facing about where it goes, however close somebody passes by, and does not whip round behind them.
	void TwistsLittle()
	{
		constexpr float kRunMps = 4.3f, kDt = 1.0f / 60.0f, kLateSec = 0.034f;
		const auto furthest = [&](const SaberAssist::Feel& feel, float aside) {
			const std::array beside{ SaberAssist::Enemy{ .id = 31, .at = { aside, 1.4f } } };
			SaberAssist assist;
			assist.Tune(feel);
			Vec2  at{}, velocity{ 0.0f, kRunMps };
			float heading = 0.0f, most = 0.0f;
			for (const auto& cut : kSaberCuts) {
				assist.Start(cut, kLateSec);
				for (float passed = kLateSec; passed < cut.nextSec; passed += kDt) {
					const auto drive = assist.Step({ .dt = kDt, .at = at, .velocity = velocity, .heading = heading, .stick = { 0.0f, 1.0f }, .runMps = kRunMps, .enemies = beside }, {});
					if (!drive) break;
					velocity = drive->velocity;
					heading = drive->heading;
					at = at + velocity * kDt;
					most = std::max(most, std::abs(WrapPi(heading - velocity.Heading())));
				}
			}
			return most * kRadToDeg;
		};
		for (const float aside : { 0.6f, -0.6f, 1.2f, -1.2f }) {
			const float off = furthest({}, aside);
			if (g_print) std::printf("past somebody %.1f m aside: faces up to %.0f degrees off its way\n", aside, off);
			Check(off > 20.0f && off < 65.0f, "A run turns to somebody beside it, but only so far", off);
		}
		Check(furthest({ .twistRad = kPi }, 0.6f) > 90.0f, "Without the limit it would turn around");
	}

	// What the legs learn about a cut.
	void TellsTheLegs()
	{
		constexpr float kDt = 1.0f / 60.0f, kLateSec = 0.034f;
		const std::array ahead{ At(32, 0.0f, 1.9f) };
		SaberAssist assist;
		Vec2  at{}, velocity{};
		float heading = 0.0f;
		const auto tick = [&](Vec2 stick) {
			const auto drive = assist.Step({ .dt = kDt, .at = at, .velocity = velocity, .heading = heading, .stick = stick, .runMps = 4.3f * stick.Length(), .enemies = ahead }, {});
			velocity = drive ? drive->velocity : Vec2{};
			heading = drive ? drive->heading : heading;
			at = at + velocity * kDt;
		};
		for (int i = 0; i < 90; ++i) tick({});
		Check(!assist.Steps(), "Without a cut the legs stay with the clips");

		const auto& cut = kSaberCuts[0];
		assist.Start(cut, kLateSec);
		Vec2 goal{};
		for (float sec = kLateSec; sec < cut.nextSec; sec += kDt) {
			const Vec2 before = at;
			tick({});
			const auto steps = assist.Steps();
			if (!steps) {
				Check(false, "A cut tells the legs where it goes", sec);
				return;
			}
			Check(std::abs(steps->hitSec - (cut.hitSec - sec)) < 1e-3f && steps->nextSec > steps->hitSec && steps->endSec > steps->nextSec, "They know when it hits", steps->hitSec);
			Check(steps->plants, "A cut from rest ends standing", sec);
			if (steps->hitSec < 0.0f) continue;
			goal = steps->way.to;
			Check((steps->way.from.at - before).Length() < 0.02f && std::abs(steps->way.sec - steps->hitSec) < kDt + 1e-3f, "The way starts at the body and ends at the hit", steps->way.sec);
		}
		Check((goal - at).Length() < 0.06f && std::abs((ahead[0].at - goal).Length() - cut.stopM) < 0.06f, "The body ends up where they were told", (goal - at).Length());

		const auto first = assist.Steps()->cut;
		assist.Start(kSaberCuts[1], kLateSec);
		tick({});
		const auto second = assist.Steps()->cut;
		assist.Reset();
		assist.Start(cut, kLateSec);
		tick({});
		Check(first != second && assist.Steps() && assist.Steps()->cut != second && assist.Steps()->cut != first, "Every cut has its own number, also after a reset", second);

		assist.Stop();
		tick({ 0.0f, -1.0f });
		const auto after = assist.Steps();
		Check(after && after->hitSec < 0.0f, "The legs are still led out of the last cut");
		for (int i = 0; i < 90; ++i) tick({ 0.0f, -1.0f });
		Check(!assist.Steps(), "Then they go back to the clips");
	}

	void Blocked()
	{
		// A wall between them. The body stops at it and is not thrown when the cut ends.
		const Scene scene{ .enemies = { At(11, 0.0f, 2.4f) }, .wallY = 0.30f };
		const auto  r = Play(scene);
		Check(r.last.y <= 0.301f && r.lastVelocity.Length() < 1.0f, "A wall holds the step", r.lastVelocity.Length());

		// The log tells a turn that the game held back from one that was never asked for.
		for (const float stiffSec : { 0.0f, 0.20f, 1.0f }) {
			const auto turn = Play({ .enemies = { At(12, 60.0f, 1.8f) }, .stiffSec = stiffSec });
			if (!turn.report || !turn.report->target) {
				Check(false, "A cut beside the player has a target", stiffSec);
				continue;
			}
			const auto& [code, target, meters, stopM, off, taken, turned, held] = *turn.report;
			Check(taken < 0.06f && std::abs(held - std::clamp(stiffSec - taken, 0.0f, kSaberCuts[0].hitSec - taken)) < 0.07f,
				"The log tells how long the game held the body", held);
			Check(stiffSec > 0.5f ? turned == 0.0f && std::abs(off) > 0.8f : turned > 0.8f && std::abs(off) < 0.1f,
				"The log tells how far the body turned", turned);
		}

		SaberAssist assist;
		assist.Start(kSaberCuts[0], 0.03f);
		assist.Stop();
		Check(!assist.Step({ .dt = 0.016f }, {}) && !assist.Active(), "An ended cut steers nothing");
	}
}

int main(int argc, char** argv)
{
	g_print = argc > 1 && std::string_view(argv[1]) == "--print";
	Swings();
	Stands();
	Picks();
	Runs();
	Reaches();
	KeepsDistance();
	KeepsRunning();
	Turns();
	Moves();
	TwistsLittle();
	TellsTheLegs();
	Blocked();
	if (g_failures) return EXIT_FAILURE;
	std::puts("Saber assist tests passed");
	return EXIT_SUCCESS;
}
