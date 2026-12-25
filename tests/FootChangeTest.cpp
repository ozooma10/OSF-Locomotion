#include "Matching/FootChange.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace
{
	using namespace OSF::Locomotion::Matching;
	int failures = 0;

	void Check(bool ok, const char* message)
	{
		if (!ok) {
			std::fprintf(stderr, "FAIL: %s\n", message);
			++failures;
		}
	}

	MotionDatabase Fixture()
	{
		MotionDatabase db;
		for (const char* name : { "M_Neutral_Run_Shuffle_LR_to_LL_Lfoot", "M_Relaxed_Walk_Switch_RR_RL_Rfoot",
			"M_Neutral_Walk_Shuffle_F_RFF_to_LFF_Lfoot" }) {
			ClipEntry c;
			c.name = name;
			static_cast<ClipRole&>(c) = ClipRole::FromLegacyName(name, false);
			c.frameCount = 90;
			c.startFrameIndex = static_cast<std::uint32_t>(db.frames.size());
			c.fps = 30.0f;
			const bool forward = c.name.contains("_F_");
			const float speed = c.name.contains("_Walk_") ? 1.8f : 3.6f;
			for (int i = 0; i < 90; ++i) {
				MmdbFrame frame;
				const float lead = std::clamp((40 - i) * 0.025f, -0.15f, 0.15f);
				if (forward) frame.lFootLocal[0] = lead;
				else frame.rFootLocal[1] = lead;
				frame.lFootLocal[2] = frame.rFootLocal[2] = 0.12f;
				frame.trajPosXY[1][forward ? 1 : 0] = (speed > 3.0f ? -1 : 1) * speed * 0.2f;
				frame.rootSpeedXY = speed;
				db.frames.push_back(frame);
			}
			db.clips.push_back(c);
		}
		return db;
	}

	void SetFeet(QueryFeatures& q, const MmdbFrame& frame)
	{
		std::copy_n(frame.lFootLocal, 3, q.lFootLocal);
		std::copy_n(frame.rFootLocal, 3, q.rFootLocal);
		std::copy_n(frame.lFootVel, 3, q.lFootVel);
		std::copy_n(frame.rFootVel, 3, q.rFootVel);
	}

	void CheckTransfer(const MotionDatabase& db, int index, int crossing, int hz)
	{
		const auto& c = db.clips[index];
		const int entry = crossing - 4;
		const auto& pose = db.frames[c.startFrameIndex + entry];
		QueryFeatures q;
		q.isMoving = true;
		q.walkMode = c.name.contains("_Walk_");
		q.strafeMode = true;
		q.actualSpeedXY = pose.rootSpeedXY;
		SetFeet(q, pose);
		const float side = c.name.contains("_LR_") ? -1.0f : c.name.contains("_RR_") ? 1.0f : 0.0f;
		const float forward = side == 0 ? 1.0f : 0.0f;
		FootChangeInput in{ .enabled = true, .dt = 1.0f / hz, .velX = side * q.actualSpeedXY,
			.velY = forward * q.actualSpeedXY, .moveX = side, .moveY = forward };

		FootChange selector;
		selector.Configure(db);
		int begins = 0;
		float elapsed = 0;
		for (int tick = 0; tick < hz; ++tick) {
			if (const auto pick = selector.Update(db, q, in)) {
				if (!pick->continuing) {
					++begins;
					if (pick->clipIndex != index || std::abs(pick->entrySec * c.fps - entry) > 0.01f)
						std::fprintf(stderr, "%s expected %d:%d, got %d:%.1f\n",
							c.name.c_str(), index, entry, pick->clipIndex, pick->entrySec * c.fps);
					Check(pick->clipIndex == index && std::abs(pick->entrySec * c.fps - entry) < 0.01f,
						"Match the requested lead pose and source phase");
					in.currentClip = pick->clipIndex;
					in.localTimeSec = pick->entrySec;
				}
				in.localTimeSec += in.dt;
				elapsed += in.dt;
			}
		}
		if (begins != 1) std::fprintf(stderr, "begins=%d %s at %d Hz\n", begins, c.name.c_str(), hz);
		Check(begins == 1, "Enter once and return to ordinary matching during steady travel");
		Check(elapsed >= 0.20f && elapsed <= 0.27f, "Play through crossing without retaining long lead-in or tail");
	}

	void CheckPack(const MotionDatabase& db)
	{
		// Measured at 30 Hz on the local source tracks. Order independence
		// matters when the same takes are appended to different banks.
		struct Window { const char* name; int crossing; };
		constexpr Window sources[] = {
			{ "M_Neutral_Run_Shuffle_LR_to_LL_Lfoot", 35 },
			{ "M_Neutral_Run_Shuffle_LR_to_LL_Rfoot", 30 },
			{ "M_Neutral_Run_Shuffle_RR_to_RL_Lfoot", 36 },
			{ "M_Neutral_Run_Shuffle_RR_to_RL_Rfoot", 26 },
			{ "M_Relaxed_Run_Switch_LR_LL_Lfoot", 39 },
			{ "M_Relaxed_Run_Switch_LR_LL_Rfoot", 51 },
			{ "M_Relaxed_Run_Switch_RR_RL_Lfoot", 47 },
			{ "M_Relaxed_Run_Switch_RR_RL_Rfoot", 27 },
			{ "M_Neutral_Walk_Shuffle_F_RFF_to_LFF_Lfoot", 57 },
			{ "M_Neutral_Walk_Shuffle_F_RFF_to_LFF_Rfoot", 44 },
			{ "M_Neutral_Walk_Shuffle_LR_to_LL_Lfoot", 38 },
			{ "M_Neutral_Walk_Shuffle_LR_to_LL_Rfoot", 45 },
			{ "M_Neutral_Walk_Shuffle_RR_to_RL_Lfoot", 58 },
			{ "M_Neutral_Walk_Shuffle_RR_to_RL_Rfoot", 33 },
			{ "M_Relaxed_Walk_Switch_LR_LL_Lfoot", 53 },
			{ "M_Relaxed_Walk_Switch_LR_LL_Rfoot", 68 },
			{ "M_Relaxed_Walk_Switch_RR_RL_Lfoot", 63 },
			{ "M_Relaxed_Walk_Switch_RR_RL_Rfoot", 59 }
		};
		for (const auto& source : sources) {
			const auto it = std::ranges::find(db.clips, source.name, &ClipEntry::name);
			if (it == db.clips.end() || it->frameCount <= static_cast<unsigned>(source.crossing + 4)) {
				Check(false, source.name);
				continue;
			}
			for (int hz : { 60, 120 })
				CheckTransfer(db, static_cast<int>(it - db.clips.begin()), source.crossing, hz);
		}
	}

	void CheckCombatSources(const MotionDatabase& db)
	{
		FootChange selector;
		selector.Configure(db);
		for (const auto& gait : { std::string("Walk"), std::string("Run") }) {
			const bool walk = gait == "Walk";
			const float speed = walk ? 1.8f : 3.6f;
			for (auto target : { 'L', 'R', 'F' }) {
				if (target == 'F' && !walk) continue;
				int successes = 0;
				for (const auto& c : db.clips) {
					const std::string prefix = "M_Neutral_" + gait + "_Loop_";
					if (!c.name.starts_with(prefix)) continue;
					const auto source = c.name.substr(prefix.size());
					if (source != "FL" && source != "FR" && source != "BL" && source != "BR") continue;
					if (target != 'F' && target != source.back()) continue;
					const auto index = static_cast<int>(&c - db.clips.data());
					const float side = target == 'L' ? -1.0f : target == 'R' ? 1.0f : 0.0f;
					const float forward = target == 'F' ? 1.0f : 0.0f;
					FootChangeInput in{ .enabled = true, .dt = 1.0f / 60, .velX = side * speed,
						.velY = forward * speed, .moveX = side, .moveY = forward, .currentClip = index };
					QueryFeatures q;
					q.walkMode = walk;
					q.strafeMode = true;
					q.isMoving = true;
					q.actualSpeedXY = speed;
					// Probe the instant a new axis has stabilized while feet
					// still carry a pose from a real diagonal strafe loop.
					for (unsigned i = 0; i < c.frameCount; ++i) {
						SetFeet(q, db.frames[c.startFrameIndex + i]);
						selector.Reset();
						(void)selector.Update(db, q, in);
						if (selector.Update(db, q, in)) ++successes;
					}
				}
				std::printf("Matched %d diagonal source poses for %s %c\n", successes, gait.c_str(), target);
				Check(successes > 0, "A diagonal source pose can reach each target axis");
			}
		}
	}

	void CheckExclusions(const MotionDatabase& db)
	{
		const QueryFeatures q = [] {
			QueryFeatures pose;
			pose.isMoving = true;
			pose.strafeMode = true;
			pose.actualSpeedXY = 3.6f;
			pose.rFootLocal[1] = 0.1f;
			pose.lFootLocal[2] = pose.rFootLocal[2] = 0.12f;
			return pose;
		}();
		const FootChangeInput in{ .enabled = true, .dt = 1.0f / 60, .velX = -3.6f, .moveX = -1.0f };
		{
			FootChange selector;
			selector.Configure(db);
			auto late = q;
			late.rFootLocal[1] = 0.03f;
			late.rFootVel[1] = -3.6f;
			(void)selector.Update(db, late, in);
			const auto pick = selector.Update(db, late, in);
			Check(pick && pick->entrySec * 30.0f >= 40.0f, "Do not replay a lead change during blend-in");
		}
		for (int gate = 0; gate < 13; ++gate) {
			FootChange selector;
			selector.Configure(db);
			Check(!selector.Update(db, q, in), "A single sample cannot trigger a transfer");
			const auto pick = selector.Update(db, q, in);
			if (!pick) {
				Check(false, "Expected transfer before cancellation");
				continue;
			}
			auto pose = q;
			auto step = in;
			step.currentClip = pick->clipIndex;
			step.localTimeSec = pick->entrySec + step.dt;
			switch (gate) {
			case 0: pose.strafeReversal = true; break;
			case 1: pose.inReversal = true; break;
			case 2: pose.strafeCut90 = true; break;
			case 3: pose.sprintHeld = true; break;
			case 4: pose.isCrouching = true; break;
			case 5: step.moveX = 1.0f; break;
			case 6: step.velX = 0.0f; break;
			case 7: step.enabled = false; break;
			case 8: step.currentClip = -1; break;
			case 9: step.localTimeSec += 0.40f; break;
			case 10: step.dt = 0.15f; break;
			case 11: pose.walkMode = true; break;
			case 12: pose.strafeMode = false; break;
			}
			Check(!selector.Update(db, pose, step), "Cancel in the same tick on any takeover or trajectory mismatch");
		}
		FootChange selector;
		selector.Configure(db);
		auto lowered = q;
		lowered.strafeMode = false;
		for (int i = 0; i < 8; ++i)
			Check(!selector.Update(db, lowered, in), "No new side change while a lowered weapon turns back to travel");
		// The end of a walking turn crosses the feet as the forward clip does, but the body already faces its travel.
		auto turning = db.frames[db.clips[2].startFrameIndex + 36];
		auto walk = q;
		walk.walkMode = true;
		walk.strafeMode = false;
		walk.actualSpeedXY = turning.rootSpeedXY;
		SetFeet(walk, turning);
		const FootChangeInput ahead{ .enabled = true, .dt = 1.0f / 60, .velY = turning.rootSpeedXY, .moveY = 1.0f };
		for (int i = 0; i < 60; ++i)
			Check(!selector.Update(db, walk, ahead), "No forward change while the body faces its travel");
		auto settled = q;
		settled.rFootLocal[1] = -0.26f;
		for (int i = 0; i < 60; ++i)
			Check(!selector.Update(db, settled, in), "Already settled side step must not switch again");
		selector.Reset();
		auto badPose = q;
		badPose.lFootLocal[0] = -0.9f;
		for (int i = 0; i < 60; ++i)
			Check(!selector.Update(db, badPose, in), "Bad pose match declines the transfer");
		selector.Configure(MotionDatabase{});
		for (int i = 0; i < 60; ++i)
			Check(!selector.Update(db, q, in), "Reconfiguration clears all previous candidates");
	}
}

int main(int argc, char** argv)
{
	const auto db = Fixture();
	for (int i = 0; i < 3; ++i)
		for (int hz : { 30, 60, 120, 144 })
			CheckTransfer(db, i, 40, hz);
	CheckExclusions(db);
	for (int arg = 1; arg < argc; ++arg) {
		MotionDatabase bank;
		std::string error;
		if (!bank.LoadFromFile(argv[arg], error)) {
			std::fprintf(stderr, "%s\n", error.c_str());
			return 1;
		}
		CheckPack(bank);
		if (std::ranges::find(bank.clips, "M_Neutral_Run_Loop_FL", &ClipEntry::name) != bank.clips.end())
			CheckCombatSources(bank);
	}
	if (failures) return 1;
	std::printf("FootChangeTest passed. Synthetic gates and 30/60/120/144 Hz. Real banks checked at 60/120 Hz: %d\n", argc - 1);
	return 0;
}
