#include "Movement/AnimationHandoff.h"
#include "Movement/MovementHandoff.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <thread>

namespace
{
	using namespace OSF::Locomotion;
	using namespace OSF::Locomotion::Movement;
	using namespace std::chrono_literals;

	constexpr float kTick = 1.0f / 60.0f;

	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL: %s\n", msg);
			++g_failures;
		}
	}

	Config::SettingsSnapshot MakeSettings(bool directional = true, bool motionMatching = true)
	{
		auto settings = std::make_shared<Config::SettingsRevision>();
		settings->profile.enabled = true;
		settings->profile.enableMotionMatching = motionMatching;
		settings->profile.enableDirectional = directional;
		return settings;
	}

	MotionSample Moving(float speed)
	{
		MotionSample motion{ .hasVelocity = true, .velX = speed, .velY = -speed, .hasMoverState = true };
		motion.stopHeading.target = 1.0f;
		return motion;
	}

	constexpr SteeringState kPivot{
		.reversalBrake = true,
		.reversalPivot = true,
		.walkMode = true,
		.committedTurnSign = 1.0f,
		.activeTurnSign = -1.0f,
		.speedScale = 0.8f,
		.targetSpeedMps = 2.5f,
	};

	void TestMotionExpiresButSteeringHolds()
	{
		MovementHandoff movement;
		const auto settings = MakeSettings();
		movement.SelectSettings(settings);
		const MovementHandoff::Clock::time_point start{ 10s };
		movement.PublishTick(kTick, Moving(3.0f), kPivot, true, start);

		const auto fresh = movement.Read(false, start + 65ms);
		Check(fresh.motion.hasVelocity && fresh.motion.velX == 3.0f && fresh.motion.hasMoverState &&
			fresh.motion.simDt == kTick && fresh.settings == settings, "A fresh tick reaches animation");
		Check(fresh.steering == kPivot, "Steering arrives with its tick");

		for (const auto now : { start + 66ms, start - 6ms }) {
			const auto stale = movement.Read(false, now);
			Check(!stale.motion.hasVelocity && !stale.motion.hasSimDt && !stale.motion.stopHeading.Active(),
				"Motion outside its lifetime is dropped");
			Check(stale.steering == kPivot && stale.settings == settings, "Gait and settings outlive the tick");
		}

		const auto overridden = movement.Read(true, start);
		Check(!overridden.motion.hasVelocity && !overridden.motion.hasMoverState && overridden.motion.hasSimDt,
			"Native movement hides velocity but keeps the clock");
	}

	void TestYieldedAndExternalTicks()
	{
		MovementHandoff movement;
		movement.SelectSettings(MakeSettings());
		const MovementHandoff::Clock::time_point start{ 10s };
		movement.PublishTick(kTick, Moving(3.0f), kPivot, true, start);
		Check(movement.HasStopHeading(), "A tick arms its stop heading");

		movement.PublishYieldedTick(kTick / 2, start + 10ms);
		auto frame = movement.Read(false, start + 10ms);
		Check(frame.motion.simDt == kTick / 2 && !frame.motion.hasMoverState, "Native ticks replace the old movement clock");
		movement.PublishYieldedTick(kTick, start + 100ms);
		frame = movement.Read(false, start + 100ms);
		Check(!frame.motion.hasVelocity && frame.motion.hasSimDt && frame.steering == kPivot,
			"A yielded tick advances the clock and keeps the gait");
		Check(movement.Smoothing() && !movement.HasStopHeading(), "A yielded tick drops only its stop heading");

		movement.PublishExternalDriveTick(kTick, start);
		frame = movement.Read(false, start);
		Check(!movement.Smoothing() && !frame.steering.reversalBrake && !frame.steering.reversalPivot,
			"External movement ends smoothing and any pivot");
		Check(frame.steering.walkMode && frame.steering.speedScale == 0.8f, "External movement keeps the gait");

		movement.PublishTick(kTick, Moving(3.0f), kPivot, true, start);
		movement.StopSmoothing();
		Check(!movement.Read(false, start).motion.hasVelocity && !movement.HasStopHeading(),
			"Stopping smoothing withdraws the current velocity");

		movement.PublishYieldedTick(0.2f, start);
		Check(!movement.Read(false, start).motion.hasSimDt, "A hitch does not become a simulation step");
	}

	void TestCutHeading()
	{
		const MovementHandoff::Clock::time_point start{ 10s };
		MovementHandoff movement;
		movement.SelectSettings(MakeSettings());
		const MotionSample cut{ .hasVelocity = true, .cutHeading = 0.0f };
		const auto publish = [&] { movement.PublishTick(kTick, cut, {}, true, start); };
		publish();
		movement.ClearStopHeading();
		Check(movement.HasCutHeading() && movement.Read(false, start).motion.cutHeading == 0.0f && !movement.HasStopHeading(),
			"A steered cut keeps its heading, north too, when animation has no stop to turn");
		Check(!movement.Read(true, start).motion.hasVelocity && !movement.Read(false, start + 66ms).motion.cutHeading,
			"Native movement and an old tick turn nobody");
		movement.PublishTick(kTick, Moving(3.0f), {}, true, start);
		Check(!movement.HasCutHeading(), "The tick after a cut leaves the turn to the mover");
		publish();
		movement.PublishYieldedTick(kTick, start);
		Check(!movement.HasCutHeading(), "A yielded tick drops the heading of a cut");
		publish();
		movement.StopSmoothing();
		Check(!movement.HasCutHeading(), "So does the end of smoothing");
		publish();
		movement.OnWorldReset();
		Check(!movement.HasCutHeading(), "And another world");
	}

	void TestSettingsStayPairedWithTheirTick()
	{
		const MovementHandoff::Clock::time_point start{ 10s };
		const auto first = MakeSettings();
		const auto second = MakeSettings();
		MovementHandoff movement;
		movement.SelectSettings(first);

		movement.PublishTick(kTick, Moving(3.0f), kPivot, true, start);
		movement.SelectSettings(second);
		Check(movement.Settings() == first, "Settings wait for a pivot to finish");

		movement.PublishTick(kTick, Moving(3.0f), {}, true, start);
		movement.EndCompose(first, true);
		movement.SelectSettings(second);
		Check(movement.Settings() == first, "Settings wait for a busy pose");

		movement.EndCompose(first, false);
		movement.SelectSettings(second);
		Check(movement.Settings() == second, "Settings change between moves");
		auto frame = movement.Read(false, start);
		Check(frame.settings == first && frame.motion.hasVelocity, "A live command keeps the settings that produced it");
		movement.PublishTick(kTick, Moving(3.0f), {}, true, start);
		Check(movement.Read(false, start).settings == second, "The next tick adopts the new settings");

		const auto strafe = MakeSettings(/*directional=*/false);
		movement.SelectSettings(strafe);
		frame = movement.Read(false, start);
		Check(frame.settings == strafe && !frame.motion.hasVelocity && !movement.HasStopHeading(),
			"Changing the movement mode drops the old command");

		const auto vanilla = MakeSettings(true, /*motionMatching=*/false);
		movement.PublishTick(kTick, Moving(3.0f), {}, true, start);
		movement.SelectSettings(vanilla);
		Check(!movement.Read(false, start).motion.hasVelocity, "Switching to vanilla animations drops the old command");
		movement.PublishTick(kTick, Moving(3.0f), {}, true, start);
		movement.SelectSettings(MakeSettings(true, /*motionMatching=*/false));
		frame = movement.Read(false, start);
		Check(frame.settings == vanilla && frame.motion.hasVelocity,
			"Edits keep a live command over vanilla animations");
	}

	void TestMovementWorldReset()
	{
		const MovementHandoff::Clock::time_point start{ 10s };
		const auto settings = MakeSettings();
		MovementHandoff movement;
		movement.SelectSettings(settings);
		movement.Update([](SteeringState&, CameraState& camera) {
			camera = { .directionalEnabled = true, .loweredWeapon360 = true, .combatSnapAlign = true,
				.freeOrbiting = true, .scannerOpen = true, .worldYaw = 1.0f, .worldPitch = 0.5f };
		});
		movement.PublishTick(kTick, Moving(3.0f), kPivot, true, start);
		movement.OnWorldReset();

		const auto frame = movement.Read(false, start);
		Check(!frame.motion.hasVelocity && !frame.motion.hasSimDt && frame.steering == SteeringState{} &&
			!movement.Smoothing() && !movement.HasStopHeading(), "A world change clears motion and steering");
		Check(frame.camera.directionalEnabled && !frame.camera.loweredWeapon360 && !frame.camera.combatSnapAlign &&
			!frame.camera.freeOrbiting && !frame.camera.scannerOpen && !frame.camera.worldYaw && !frame.camera.worldPitch,
			"A world change clears the camera but keeps the feature enabled");
		Check(frame.settings == settings, "Settings survive a world change");
	}

	// Every field of tick n encodes n. A frame mixing two ticks fails the comparison.
	void TestMovementFramesNeverMixTicks()
	{
		constexpr int kMinTicks = 200'000;
		constexpr int kMaxTicks = 16'000'000;  // Largest run of integers a float counts exactly.
		MovementHandoff movement;
		movement.SelectSettings(MakeSettings());
		std::atomic_bool done{ false };
		std::atomic_int torn{ 0 };
		std::atomic_int seen{ 0 };
		std::thread reader{ [&] {
			float last = 0.0f;
			while (!done) {
				const auto frame = movement.Read(false);
				if (!frame.motion.hasVelocity) continue;
				const float n = frame.motion.velX;
				torn += frame.motion.velY != -n || frame.steering.targetSpeedMps != n || frame.steering.speedScale != -n ||
				        frame.steering.walkMode != (static_cast<int>(n) % 2 == 0) || n < last;
				seen += n != last;
				last = n;
			}
		} };
		for (int i = 1; i <= kMaxTicks && (i <= kMinTicks || seen < 100); ++i) {
			const auto n = static_cast<float>(i);
			movement.PublishTick(kTick, Moving(n),
				{ .walkMode = i % 2 == 0, .speedScale = -n, .targetSpeedMps = n }, true);
		}
		done = true;
		reader.join();
		Check(seen >= 100, "The reader overlapped the writer");
		Check(torn == 0, "A movement frame never mixes two ticks");
	}

	void TestAnimationFeedbackLifetime()
	{
		const AnimationHandoff::Clock::time_point start{ 10s };
		const AnimationFeedback turning{
			.rigCompatible = true,
			.smoothMoverAllowed = true,
			.powerTargetAimActive = true,
			.capsuleVelX = 2.0f,
			.rootMotion = { .mode = RootMotionMode::kTurn180, .speedMps = 1.5f, .yawRateCw = 3.0f, .hasYawRate = true },
		};
		AnimationHandoff animation;
		Check(!animation.Read(start).rigCompatible, "Nothing is allowed before the first frame");
		Check(animation.Publish(turning, start), "A turning clip carries root motion");
		Check(animation.Read(start + 120ms).rootMotion.mode == RootMotionMode::kTurn180, "Root motion bridges a short gap");
		for (const auto now : { start + 121ms, start - 11ms }) {
			const auto late = animation.Read(now);
			Check(late.rootMotion.mode == RootMotionMode::kNone && !late.rootMotion.hasYawRate, "Stalled root motion expires");
			Check(late.smoothMoverAllowed && late.capsuleVelX == 2.0f, "Permissions hold until the next frame");
		}

		animation.EndSteering();
		auto held = animation.Read(start);
		Check(!held.powerTargetAimActive && held.rootMotion.mode == RootMotionMode::kNone,
			"Leaving third person releases the heading");
		Check(held.rigCompatible && held.smoothMoverAllowed, "Leaving third person keeps permissions");

		Check(!animation.Publish({ .rigCompatible = true }, start), "A frame without a drive clears the old one");
		animation.Reset();
		Check(!animation.Read(start).rigCompatible, "A world change withdraws permission");
	}

	void TestRootMotionBounds()
	{
		constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
		const AnimationHandoff::Clock::time_point start{ 10s };
		AnimationHandoff animation;
		Check(animation.Publish({ .rootMotion = { .mode = RootMotionMode::kStop, .speedMps = 50.0f, .yawRateCw = -90.0f, .hasYawRate = true } }, start),
			"An extreme drive is still a drive");
		auto drive = animation.Read(start).rootMotion;
		Check(drive.speedMps == 10.0f && drive.yawRateCw == -12.0f && drive.hasYawRate, "Root motion is bounded");
		Check(animation.Publish({ .rootMotion = { .mode = RootMotionMode::kStop, .yawRateCw = kNaN, .hasYawRate = true } }, start),
			"A broken yaw rate leaves the speed usable");
		drive = animation.Read(start).rootMotion;
		Check(drive.yawRateCw == 0.0f && !drive.hasYawRate, "A broken yaw rate is dropped");
		Check(!animation.Publish({ .rootMotion = { .mode = RootMotionMode::kStop, .speedMps = kNaN } }, start) &&
			!animation.Publish({ .rootMotion = { .mode = RootMotionMode::kStopFacing, .stopHeadingRad = kNaN } }, start),
			"A broken speed or heading rejects the drive");
	}

	void TestMeleeStep()
	{
		const AnimationHandoff::Clock::time_point start{ 10s };
		AnimationHandoff animation;
		AnimationFeedback attack{
			.combatSmoothAllowed = true,
			.meleeStep = { true, -12.0f, 16.0f },
			.meleeFacing = { .active = true, .committed = true, .target = 1.2f },
			.combatRunMps = 3.4f,
		};
		(void)animation.Publish(attack, start);
		animation.ClearRootMotion();
		const auto held = animation.Read(start + 120ms);
		Check(held.meleeFacing.committed && held.meleeFacing.target == 1.2f, "Orbit dropped the committed strike heading");
		Check(held.meleeStep.active && held.meleeStep.rightMps == -6.0f && held.meleeStep.forwardMps == 8.0f,
			"Clearing turn steering preserves a speed-limited attack in its original direction");
		Check(!held.AllowsSmoothing(), "A full-body step owns travel even if the combat mover was active");
		Check(held.CombatPace(4.8f, true) == 3.4f && held.CombatPace(2.1f, true) == 2.1f &&
			held.CombatPace(6.0f, false) == 6.0f, "The run loop only limits faster strafes");
		for (const auto now : { start + 121ms, start - 11ms }) {
			const auto expired = animation.Read(now);
			Check(!expired.meleeFacing.active, "A stale melee frame still turns the player");
			Check(!expired.meleeStep.active && expired.AllowsSmoothing() && expired.combatRunMps == 0, "An expired step releases travel");
		}
		animation.EndSteering();
		Check(!animation.Read(start).meleeStep.active, "Leaving third person clears attack travel");
		Check(!animation.Read(start).meleeFacing.active, "Leaving third person clears attack facing");

		attack.meleeStep = { .active = true };
		(void)animation.Publish(attack, start);
		Check(animation.Read(start).meleeStep.active, "An authored pause is still a step");
		attack.meleeStep.travelYaw = 0.5f;
		(void)animation.Publish(attack, start);
		Check(animation.Read(start).AllowsSmoothing(), "Camera-relative steps keep the gait resolver alive");
		Check(!animation.Read(start).meleeStep.ExitVelocity(), "Ordinary travel keeps the current strafe velocity");
		attack.meleeStep.forwardMps = -3.5f;
		attack.meleeStep.carryVelocity = true;
		(void)animation.Publish(attack, start);
		const auto exit = animation.Read(start).meleeStep.ExitVelocity();
		Check(exit && std::abs(exit->x + 3.5f * std::sin(.5f)) < .001f &&
			std::abs(exit->y + 3.5f * std::cos(.5f)) < .001f, "A pivot returns its velocity in world space");
		Check(!animation.Read(start + 121ms).meleeStep.ExitVelocity(), "A stale pivot cannot restart travel");
		attack.meleeStep.travelYaw = std::numeric_limits<float>::quiet_NaN();
		(void)animation.Publish(attack, start);
		Check(!animation.Read(start).meleeStep.active, "Invalid step heading reached the controller");
		attack.meleeStep.travelYaw.reset();
		(void)animation.Publish({}, start);
		Check(!animation.Read(start).meleeStep.active, "The next frame can end a step immediately");
		for (const MeleeStep bad : { MeleeStep{ true, std::numeric_limits<float>::quiet_NaN(), 1.0f },
		                             MeleeStep{ true, 0.0f, std::numeric_limits<float>::infinity() } }) {
			(void)animation.Publish({ .meleeStep = bad }, start);
			Check(!animation.Read(start).meleeStep.active, "Malformed attack travel yields to native movement");
		}
		(void)animation.Publish(attack, start);
		animation.Reset();
		Check(!animation.Read(start).meleeStep.active, "A world change discards a planted step");
	}

	void TestSmoothingPermission()
	{
		Check(!AnimationFeedback{}.AllowsSmoothing(), "Smoothing needs permission");
		Check(AnimationFeedback{ .smoothMoverAllowed = true }.AllowsSmoothing() &&
			AnimationFeedback{ .combatSmoothAllowed = true }.AllowsSmoothing(), "Either mover can be allowed");
		Check(!AnimationFeedback{ .smoothMoverAllowed = true, .combatSmoothAllowed = true, .nativeMovementOverride = true }
			.AllowsSmoothing(), "Native movement overrides both");
	}

	void TestAnimationFramesNeverMix()
	{
		constexpr int kMinFrames = 200'000;
		constexpr int kMaxFrames = 16'000'000;
		// One fixed time, so a stalled thread cannot expire root motion and look like a mixed frame.
		const auto now = AnimationHandoff::Clock::now();
		AnimationHandoff animation;
		std::atomic_bool done{ false };
		std::atomic_int torn{ 0 };
		std::atomic_int seen{ 0 };
		std::thread reader{ [&] {
			float last = 0.0f;
			while (!done) {
				const auto frame = animation.Read(now);
				const float n = frame.capsuleVelX;
				if (n == 0.0f) continue;
				const bool even = static_cast<int>(n) % 2 == 0;
				torn += frame.capsuleVelY != -n || frame.smoothMoverAllowed != even ||
				        (frame.rootMotion.mode == RootMotionMode::kTurn180) != even ||
				        frame.meleeStep.active == even || n < last;
				seen += n != last;
				last = n;
			}
		} };
		for (int i = 1; i <= kMaxFrames && (i <= kMinFrames || seen < 100); ++i) {
			const auto n = static_cast<float>(i);
			const bool even = i % 2 == 0;
			(void)animation.Publish({
				.smoothMoverAllowed = even,
				.capsuleVelX = n,
				.capsuleVelY = -n,
				.rootMotion = { .mode = even ? RootMotionMode::kTurn180 : RootMotionMode::kNone },
				.meleeStep = { .active = !even },
			}, now);
		}
		done = true;
		reader.join();
		Check(seen >= 100, "The movement reader overlapped the animation writer");
		Check(torn == 0, "Permissions never mix with another frame's root motion");
	}
}

int main()
{
	TestMotionExpiresButSteeringHolds();
	TestYieldedAndExternalTicks();
	TestCutHeading();
	TestSettingsStayPairedWithTheirTick();
	TestMovementWorldReset();
	TestMovementFramesNeverMixTicks();
	TestAnimationFeedbackLifetime();
	TestRootMotionBounds();
	TestMeleeStep();
	TestSmoothingPermission();
	TestAnimationFramesNeverMix();
	if (g_failures == 0) {
		std::printf("osf-locomotion-handoff-test: PASS\n");
	}
	return g_failures;
}
