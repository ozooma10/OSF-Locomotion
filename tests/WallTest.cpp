// Standalone wall approaches, hand contact, support transfer and capture fields.
#include "Animation/WallResponse.h"
#include "Animation/WallReach.h"
#include "Animation/WallStep.h"
#include <cstdio>
#include <stdexcept>
using namespace OSF::Locomotion;
using namespace OSF::Locomotion::Animation;
void require(bool good, const char* reason)
{
	if (!good)
		throw std::runtime_error(reason);
}
void run(int hz, int gait, bool suit)
{
	float dt = 1.f / hz;
	WallResponse wall;
	WallReach study;
	int idx = 5;
	study.Bind([&](const char*) { return idx++; });
	ArmClearanceChainIndices chain{0, {1, 2, 3, 4}, 5, 6, 7, 8, 29, 30, 31, 32};
	std::vector<Matching::InertialPoseJoint> bind(53);
	for (auto& j : bind)
		j.rot[3] = 1.f;
	bind[0].pos[2] = 1.27f;
	for (int j : {5, 29})
	{
		bind[j].pos[0] = j == 5 ? -.16f : .16f;
		bind[j + 2].pos[0] = .273f;
		bind[j + 3].pos[0] = .231f;
	}
	auto test = [&](int frame, bool allowed, bool toward, bool high) {
		const float speed = gait ? 5.98f : 3.8f;
		const float y = std::min((frame - hz) * dt * speed, 0.f);
		float x = 0, my = toward ? 1.f : -1.f, vx = 0, vy = (frame < hz) ? speed : 0;
		wall.Update(allowed, frame * double(dt), dt, 0, y, 0, 0, x, my, vx, vy, [&](float, float, float reach, float h) {
			return (toward && .37f - y <= reach && (h < 1.f || high)) ? WallHit{.37f - y, 0, -1} : WallHit{};
		});
		Telemetry::WallReachTrace trace{};
		auto pose = bind;
		auto untracedPose = bind;
		auto untraced = study;
		untraced.Apply(untracedPose, chain, allowed, wall.CanReach(), wall.Incoming(), wall.NormalX(), wall.NormalY(),
			wall.Plane(), 0, dt, suit);
		study.Apply(pose, chain, allowed, wall.CanReach(), wall.Incoming(), wall.NormalX(), wall.NormalY(), wall.Plane(), 0,
					dt, suit, &trace);
		for (std::size_t i = 0; i < pose.size(); ++i)
			require(std::ranges::equal(pose[i].rot, untracedPose[i].rot), "wall pose depends on recording");
		for (auto& j : pose)
		{
			float n = 0;
			for (float v : j.rot)
				n += v * v;
			require(std::abs(n - 1) < .001f, "rotation invalid");
		}
		require(pose[0].pos[2] == bind[0].pos[2] && pose[0].rot[3] == 1.f, "root changed");
		require(toward || (!wall.Blocked() && my == -1), "escape blocked");
		if (trace.weight >= .15f)
			for (float clearance : trace.wristClearance)
				require(clearance > 0, "wrist crossed plane during blend");
		if (!allowed || !high)
			require(trace.weight == 0, "unexpected ownership");
		if (frame > hz * 1.2 && toward && allowed && high)
		{
			require(trace.weight > .999f, "not held");
			require((trace.take >= 3) == bool(gait), "approach gait lost");
			for (float clearance : trace.wristClearance)
				require(std::abs(clearance - (suit ? .055f : .035f)) < .001f, "plane error");
		}
		return trace.weight;
	};
	for (int f = 0; f <= 2 * hz; ++f)
		test(f, true, true, true);
	for (int f = 1; f <= hz / 4; ++f)
	{
		const auto w = test(f + 2 * hz, true, false, true);
		if (f * dt >= .105f)
			require(w == 0, "slow exit");
	}
	test(3 * hz, false, false, false);
	for (int f = 3 * hz + 1; f < 4 * hz; f++)
		test(f, true, true, false);
	// Starting from rest near a wall must not initiate the run or sprint reach.
	for (float slow : {0.f, .5f, 1.6f})
	{
		auto pose = bind;
		Telemetry::WallReachTrace trace{};
		study.Apply(pose, chain, true, true, slow, 0, -1, .37f, 0, dt, suit, &trace);
		require(trace.weight == 0, "spurious reach at rest");
	}
	std::printf("wall,%d,%s,%s,passed\n", hz, gait ? "sprint" : "run", suit ? "suit" : "clothing");
}
void regression(int hz)
{
	using namespace OSF::Locomotion::RigMath;
	// Inward movement on the recorded slide occurred across two short
	// estimation windows. Keep the tangent and reject a head-on restart.
	require(WallResponse::KeepSlide(true, .011f, .707f, .0266f, .152f), "lost slide on contact seam");
	require(WallResponse::KeepSlide(true, .013f, .707f, .0153f, .153f), "lost next slide window");
	require(WallResponse::KeepSlide(true, .01009f, .707f, .03889f, .15438f), "lost full slide window");
	require(!WallResponse::KeepSlide(false, .011f, .707f, .016f, .15f), "invented slide");
	require(!WallResponse::KeepSlide(true, .12f, .707f, .012f, .15f), "distant face");
	require(!WallResponse::KeepSlide(true, .012f, 1.f, .012f, .15f), "frontal overlap");
	require(!WallResponse::KeepSlide(true, .01f, .707f, .11f, .15f), "unobstructed movement");
	const float dt = 1.f / hz;
	// Reproduce live contact. Matching keeps commanding a sprint for the
	// first two distance windows after the capsule stops moving.
	WallResponse support;
	for (int frame = -hz; frame < hz / 2; ++frame) {
		const float y = std::min(frame * dt * 5.98f, 0.f);
		float mx = 0, my = 1, vx = 0, vy = 5.98f;
		support.Update(true, (frame + hz) * double(dt), dt, 0, y, 0, 0, mx, my, vx, vy,
			[&](float, float, float reach, float) {
				return .40f - y <= reach ? WallHit{.40f - y, 0, -1} : WallHit{};
			});
		if (frame <= 0) require(!support.CanStep() && !support.CanStep(true), "anchored on approach");
		if (frame == 1) require(support.CanStep(true), "missed first stalled sprint sample");
		if (frame * dt >= .016f) require(support.CanStep(), "late support foot");
	}
	// The observed final run step measured 23.4 mm, then the capsule
	// eased back by 0.4 mm. A one-sample speed test missed this impact.
	if (hz == 120) {
		WallResponse split;
		float y = -.14f;
		int n = 0;
		for (float mm : {31.f, 31.f, 31.f, 23.4f, -.4f, -.3f}) {
			y += mm * .001f;
			float mx = 0, my = 1, vx = 0, vy = 3.8f;
			split.Update(true, n * double(dt), dt, 0, y, 0, 0, mx, my, vx, vy,
				[&](float, float, float, float) {return WallHit{.36f - y, 0, -1};});
			require(split.Braking() == (n >= 4), "missed multi-sample deceleration");
			++n;
		}
	}
	// Ordinary slowing, lateral movement, a step up, a low ledge and a
	// clock discontinuity must never provisionally plant a foot.
	for (int scenario = 0; scenario < 7; ++scenario) {
		WallResponse surface;
		for (int frame = 0; frame <= 4; ++frame) {
			const bool impact = frame == 4;
			const float speed = scenario == 0 ? 1.3f : 5.f;
			const float y = impact ? dt : (frame - 3) * dt * speed;
			const float x = (scenario == 1 && impact) ? .85f * dt : 0.f;
			const float z = (scenario == 2 && impact) ? .8f * dt : 0.f;
			const float gap = scenario == 3 ? .15f : .05f;
			const float delta = (scenario == 4 && impact) ? .05f : dt;
			float mx = 0, my = (scenario == 5 && impact) ? -1.f : 1.f, vx = 0, vy = speed;
			surface.Update(true, (frame + 1) * double(dt), delta, x, y, z, 0, mx, my, vx, vy,
				[&](float, float, float, float h) {
					return scenario == 6 && h > 1.f ? WallHit{} : WallHit{.35f + gap - y, 0, -1};
				});
			require(!surface.Braking(), "false wall contact on approach");
		}
	}
	const LegChainIndices a{0,1,2,3,4,5}, b{0,1,6,7,8,9};
	std::vector<Matching::InertialPoseJoint> rest(10);
	for (auto& j : rest) j.rot[3] = 1;
	rest[0].pos[2] = .82f;
	for (int i : {3,7}) {
		rest[i].pos[1] = .24f; rest[i].pos[2] = -.36f;
		rest[i+1].pos[1] = -.24f; rest[i+1].pos[2] = -.36f;
		rest[i+2].pos[1] = .15f; rest[i+2].pos[2] = -.09f;
	}
	for (auto side : {0,1}) {
		// Reproduce the two decelerating samples before full stall. The
		// second run deliberately keeps going instead of making contact.
		for (bool sprint : {false, true}) {
			WallResponse impact;
			WallStep supportStep;
			float y = -.005f - 3.f * dt * 4.f;
			for (int i = 0; i < 7; ++i) {
				const bool partial = i == 4 || i == 5;
				if (i) y += dt * (i == 4 ? 1.2f : i == 5 ? 0.f : 4.f);
				float x = 0, my = 1, vx = 0, vy = 4.f;
				impact.Update(true, i * double(dt), dt, 0, y, 0, 0, x, my, vx, vy,
					[&](float, float, float, float) {return WallHit{.405f - y, 0, -1};});
				require(impact.Braking() == (partial && (i - 3) * dt < .045f),
					"missed short brake or held through restart");
				require(!impact.Blocked() && my == 1.f && vy == 4.f, "pose brake changed travel");
				auto p = rest;
				p[side ? 2 : 6].pos[2] = .21f;
				p[side ? 6 : 2].pos[1] = partial ? .026f * (i-3) : 0.f;
				Telemetry::WallStepTrace trace{};
				supportStep.Apply(p,a,b,{},true,impact.CanStep(sprint),dt,&trace,sprint,impact.Braking(),!sprint);
				if (partial) {
					require(std::abs(ComputeLegFk(p,side ? b : a).footPos.y)<.002f, "early toe recoil");
				}
			}
		}
		WallStep step;
		bool lifted=false;
		for (int i=0;i<hz;++i) {
			auto pose=rest;
			const float now=i*dt;
			pose[side ? 2 : 6].pos[2]=now<.105f?.24f:0.f;
			pose[side ? 6 : 2].pos[1]=std::min(.12f,now*1.1f);
			Telemetry::WallStepTrace trace{};
			step.Apply(pose,a,b,{},true,true,dt,&trace);
			const auto fk=ComputeLegFk(pose,side?b:a);
			require(fk.footPos.IsFinite() && pose[0].pos[2]==.82f,"invalid leg or changed root");
			if(now<.1f) require(trace.phase==0,"premature step");
			if(now>.105f && fk.footPos.z>.12f) lifted=true;
			if(now>.38f) require(std::abs(fk.footPos.z-.10f)<.001f,"lingering adjustment");
		}
		require(lifted,"missing toe arc");
		// On impact the pose can still advance by 4-6 cm per tick while the
		// capsule is stopped. Shift the first advancing sample relative to
		// contact and test both feet, including an immediate turn away.
		for (int phase = 0; phase < 6; ++phase) {
			for (bool reverse : {false, true}) {
				WallStep impact;
				for (int n = 0; n * dt < .195f; ++n) {
					auto pose = rest;
					const float now = n * dt;
					const float drift = std::clamp((now - phase * .004f) * 5.4f, 0.f, .32f);
					auto& stance = pose[side ? 6 : 2];
					stance.pos[1] = drift;
					pose[side ? 2 : 6].pos[2] = .27f;
					const bool plant = !reverse || now < .042f;
					Telemetry::WallStepTrace trace{};
					impact.Apply(pose, a, b, {}, true, plant, dt, &trace, true);
					const auto foot = ComputeLegFk(pose, side ? b : a);
					require(foot.footPos.IsFinite() && pose[0].pos[2] == .82f, "invalid sprint support");
					if (plant) {
						require(std::abs(foot.footPos.y) < .002f, "support toe slid at sprint impact");
						require(trace.phase == 0.f, "support transferred early");
					} else if (now > .135f) {
						require(std::abs(foot.footPos.y - drift) < .002f, "support held through exit");
					}
				}
			}
		}
		// Retain only a nearby, grounded toe from the immediately preceding
		// sample. No writes while approaching, or reuse after discontinuity.
		for (int scenario = 0; scenario < 6; ++scenario) {
			WallStep contact;
			auto p = rest;
			p[side ? 2 : 6].pos[2] = .27f;
			p[side ? 6 : 2].pos[2] = scenario == 1 ? .09f : 0.f;
			Telemetry::WallStepTrace trace{};
			contact.Apply(p, a, b, {}, true, false, dt, &trace, true);
			require(trace.side == 0 && std::abs(ComputeLegFk(p, side ? b : a).footPos.y) < .001f,
				"changed approach pose");
			if (scenario == 2) contact.Apply(p, a, b, {}, false, false, dt, &trace, true);
			if (scenario == 3) contact.Apply(p, a, b, {}, true, false, dt, &trace, false);
			const float travel = scenario == 4 ? .15f : .05f;
			p[side ? 6 : 2].pos[2] = 0.f;
			p[side ? 6 : 2].pos[1] = travel;
			contact.Apply(p, a, b, {}, true, true, scenario == 5 ? .05f : dt, &trace, true);
			const auto foot = ComputeLegFk(p, side ? b : a);
			require(std::abs(foot.footPos.y - (scenario ? travel : 0.f)) < .002f,
				"wrong sprint contact history");
		}
		// A toe pivot with the heel up crosses the old drift limit. Only
		// the sprint support foot may carry that longer displacement.
		for (bool sprint : {false,true}) {
			WallStep carry;
			float last=0;
			for (int i=0;i*dt<.172f;++i) {
				auto p=rest;
				p[side ? 2 : 6].pos[2]=.25f;
				p[side ? 6 : 2].pos[1]=std::min(.43f,i*dt*4.f);
				Telemetry::WallStepTrace trace{};
				carry.Apply(p,a,b,{},true,true,dt,&trace,sprint);
				last=trace.holdXY;
				const auto fk=ComputeLegFk(p,side ? b : a);
				require(fk.footPos.IsFinite() && p[0].pos[2]==.82f,"unsafe pivot");
				if (i*dt>.115f && sprint) require(std::abs(fk.footPos.y)<.002f,"sprint toe drift");
			}
			require(std::abs(last-(sprint ? .43f : .235f))<.002f,"wrong stride correction");
		}
		// The long sprint pivot peaks at 492 mm with a stationary capsule.
		// Carry a low toe through that peak and its return. Keep a tighter
		// bound if the sprint arrived with both feet still off the floor.
		for (bool grounded : {false, true}) {
			WallStep pivot;
			for (int i = 0; i * dt < .33f; ++i) {
				const float now = i * dt;
				const float drift = .495f * Math::Smoothstep(.01f, .122f, now) *
					(1.f - Math::Smoothstep(.18f, .28f, now));
				auto pose = rest;
				// Leave enough knee bend to reach the anchor at peak drift.
				pose[side ? 7 : 3].pos[1] = .29f;
				pose[side ? 8 : 4].pos[1] = -.29f;
				pose[side ? 2 : 6].pos[2] = .25f;
				pose[side ? 6 : 2].pos[2] = grounded ? 0.f : .09f;
				pose[side ? 6 : 2].pos[1] = drift;
				Telemetry::WallStepTrace trace{};
				pivot.Apply(pose, a, b, {}, true, true, dt, &trace, true);
				const auto fk = ComputeLegFk(pose, side ? b : a);
				require(trace.phase == 0.f && fk.footPos.IsFinite(), "long pivot lost support");
				if (grounded) require(std::abs(fk.footPos.y) < .002f, "long sprint pivot slid");
				else require(trace.holdXY <= .4601f, "raised foot exceeded sprint carry limit");
			}
		}
		// Last sprint approach in the gym recording. The arriving toe drops
		// before a 24 cm horizontal sweep. It should settle before the
		// supporting foot releases, even when the heel is raised.
		for (bool exitEarly : {false, true}) {
			WallStep landing;
			bool transferred = false;
			for (int n = 0; n < hz; ++n) {
				const float now = n * dt;
				auto pose = rest;
				auto& incoming = pose[side ? 2 : 6];
				incoming.pos[2] = .23f * (1.f - Math::Smoothstep(.075f, .165f, now));
				incoming.pos[1] = .24f * (1.f - Math::Smoothstep(.14f, .30f, now));
				pose[side ? 6 : 2].pos[1] = std::min(.14f, now);
				const bool plant = !exitEarly || now < .225f;
				Telemetry::WallStepTrace trace{};
				landing.Apply(pose, a, b, {}, true, plant, dt, &trace, true);
				const auto moving = ComputeLegFk(pose, side ? a : b);
				const auto fixed = ComputeLegFk(pose, side ? b : a);
				require(moving.footPos.IsFinite() && fixed.footPos.IsFinite(), "invalid landing");
				if (plant && now > .175f && now < .265f) {
					require(moving.footPos.z > .115f, "sliding landing toe");
					require(fixed.footPos.z < .115f && trace.phase == 0.f, "lost support");
				}
				if (trace.phase > 0.f) transferred = true;
				if (now > (exitEarly ? .335f : .59f)) {
					require(std::abs(moving.footPos.z - .10f) < .001f &&
					        std::abs(fixed.footPos.y - .14f) < .001f, "landing did not release");
				}
			}
			require(transferred != exitEarly, "unexpected transfer during exit");
		}
		for (int i=0;i<2;++i){
			auto p=rest;
			Telemetry::WallStepTrace trace{};
			step.Apply(p,a,i?LegChainIndices{}:b,{},i!=0,true,dt,&trace);
			require(trace.side==0,"invalid binding or ownership");
		}
	}
	std::printf("recovery,%d,both,slide,passed\n",hz);
}

// Replay the lateral crossing seen around y=9.3 m in the straight test cell.
// The same plane remains under the ray, but capsule X moves in by ~4 cm.
// Vary the start phase to cross one or two estimation windows.
void slideWindows()
{
	int count = 0;
	for (const int hz : {30, 60, 90, 120, 144, 240}) {
		for (const float sign : {-1.f, 1.f}) {
			for (int phase = 0; phase < 20; ++phase) {
				WallResponse wall;
				const float dt = 1.f / hz;
				const float start = .32f + .003f * phase;
				for (int i = 0; i <= hz; ++i) {
					const float time = i * dt;
					const float x = .355f - .041f * std::clamp((time - start) / .026f, 0.f, 1.f);
					const bool leave = i == hz;
					float mx = leave ? 1.f : -.70710678f;
					float my = leave ? 0.f : sign * .70710678f;
					float vx = leave ? 1.f : 0.f, vy = sign * 2.65f;
					wall.Update(true, time, dt, x, sign * 2.65f * time, 0, 0, mx, my, vx, vy,
						[&](float ux, float, float, float) {
							return ux < -.5f ? WallHit{-x / ux, 1, 0, 0, .306f, false} : WallHit{};
						});
					if (leave) {
						require(!wall.Blocked() && mx == 1.f && vx == 1.f, "wall kept escape");
					} else if (time >= .2f) {
						require(wall.Blocked() && !wall.Planted() && !wall.CanReach(), "interrupted slide");
						require(sign * my > .69f && sign * vy > 2.6f && std::abs(mx) < .001f, "tangent altered");
					}
				}
				++count;
			}
		}
	}
	std::printf("slide_windows,%d,both,passed\n", count);
}

// The manual run stopped 14.5 degrees off normal. The mover still
// commanded 0.47 m/s sideways after only 3.6 mm of lateral travel.
void angledStops()
{
	for (const int hz : {30, 60, 75, 120, 144, 240}) {
		const float dt = 1.f / hz;
		for (const float sign : {-1.f, 1.f}) {
			for (int scenario = 0; scenario < 6; ++scenario) {
				WallResponse wall;
				const bool slide = scenario == 1;
				const bool low = scenario == 2;
				const bool walk = scenario == 3;
				const float angle = sign * (scenario == 4 ? 29.f : 14.5f) * Math::kDegToRad;
				const float speed = walk ? 1.3f : scenario == 5 ? 5.8f : 3.7f;
				bool reached = false;
				for (int i = 0; i <= hz / 3; ++i) {
					const float elapsed = i * dt;
					const float x = sign * elapsed * (slide ? 1.2f : .07f);
					float mx = 0, my = 1, vx = sign * (i == 0 ? .95f : .47f), vy = i == 0 ? speed : 1.22f;
					wall.Update(true, elapsed, dt, x, 0, 0, angle, mx, my, vx, vy,
						[&](float, float uy, float, float height) {
							return low && height > 1.f ? WallHit{} : WallHit{.36f / uy, 0, -1};
						});
					if (!wall.Blocked()) {
						require(!wall.CanReach() && my == 1.f, "anticipated a diagonal stop");
						continue;
					}
					if (slide) require(!wall.Planted() && sign * vx > .45f, "silenced a moving slide");
					if (scenario == 0 || scenario == 5) {
						require(wall.Planted() && vx == 0.f && vy == 0.f, "phantom reface step after impact");
						require(wall.CanReach() && wall.Incoming() == speed, "missed near-normal stop or lost gait");
						reached = true;
					} else {
						require(!wall.CanReach(), "unsupported diagonal reach");
					}
				}
				require(reached == (scenario == 0 || scenario == 5), "stop never measured");
				float mx = 0, my = -1, vx = 0, vy = -3;
				wall.Update(true, .35, dt, 0, 0, 0, angle, mx, my, vx, vy,
					[](float, float, float, float) { return WallHit{}; });
				require(!wall.CanReach() && !wall.Blocked() && my == -1.f && vy == -3.f, "late wall release");
			}
		}
	}
}

void wallRecording()
{
	RigMath::TelemetryRow sample{};
	sample.wallBlocked = true;
	sample.wallStudy.reach.weight = .75f;
	sample.wallStudy.response.planted = 1.f;
	sample.wallStudy.step.holdXY = .25f;
	sample.wallStudy.visualYaw = 1.5f;
	sample.steps = {12, 31, 7, 2};
	sample.gvGunReady = 0;
	sample.gvGunPose = 3;
	sample.gvGunDown = 1;
	sample.gvSighted = 2;
	sample.gvEquipping = 4;
	sample.gvReloading = 5;
	const std::string_view header = RigMath::kCsvHeader;
	RigMath::CsvRowBuffer buffer;
	const auto row = RigMath::FormatCsvRow(sample, buffer);
	require(std::count(header.begin(), header.end(), ',') == std::count(row.begin(), row.end(), ','),
		"wall capture lost CSV columns");
	require(header.ends_with(",steps_emitted,steps_suppressed,steps_forwarded,steps_bus"
			",gv_gun_ready,gv_gun_pose,gv_gun_down,gv_sighted,gv_equipping,gv_reloading\n") &&
		row.ends_with(",12,31,7,2,0,3,1,2,4,5\n"), "step counters or gun posture missing or swapped");
	auto check = [&](std::string_view name, std::string_view value) {
		const auto pos = header.find(name);
		require(pos != header.npos, "wall field missing");
		const auto prefix = header.substr(0, pos);
		auto count = std::count(prefix.begin(), prefix.end(), ',');
		std::string_view rest = row;
		while (count-- > 0) rest.remove_prefix(rest.find(',') + 1);
		require(rest.substr(0, rest.find(',')) == value, "wall field misaligned");
	};
	check("wall_blocked", "1");
	check("ws_weight", "0.75000");
	check("ws_plant", "1.00000");
	check("step_hold", "0.25000");
	check("visual_yaw", "1.50000");
}

int main()
{
	try
	{
		slideWindows();
		angledStops();
		wallRecording();
		for (int hz : {30,60,120,144}) regression(hz);
		for (int hz : {30, 60, 120, 144})
			for (int gait : {0, 1})
				for (bool suit : {false, true})
					run(hz, gait, suit);
	}
	catch (const std::exception& e)
	{
		std::fprintf(stderr, "%s\n", e.what());
		return 1;
	}
}
