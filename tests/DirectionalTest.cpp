#include "Animation/ArmClearance.h"
#include "Animation/CombatTurnGate.h"
#include "Animation/LocomotionGate.h"
#include "Config/LocomotionConfig.h"
#include "Input/InputBindings.h"
#include "State/HudNotices.h"
#include "State/InterOp.h"
#include "Matching/MotionMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Movement/DirectionalMath.h"
#include "Movement/FirstPersonMover.h"
#include "Movement/GroundPosition.h"
#include "Movement/PowerCast.h"
#include "Movement/SmoothMover.h"
#include "Movement/LadderClimb.h"
#include "Movement/SlideCoverGuard.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace
{
	using namespace OSF::Locomotion::Movement;

	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL: %s\n", msg);
			++g_failures;
		}
	}

	bool Near(float a, float b, float eps = 1e-3f)
	{
		return std::abs(a - b) <= eps;
	}

	// Starfield's own speed for a held stick. It asks for twice the tilt, where 1 is a walk, 1.5 a jog and 2 a run, then
	// builds a partial walk or jog up to a full one. See the OSF RE module engine.player_controls.
	float StarfieldStickSpeed(float tilt, bool settled)
	{
		constexpr float kStarfieldJogMps = 3.05f;
		float gait = std::max(0.35f, 2.0f * tilt);
		if (settled && gait < 1.0f) gait = 1.0f;
		if (settled && gait > 1.114f && gait < 1.5f) gait = 1.5f;
		if (gait <= 1.0f) return kVanillaWalkSpeedMps * gait;
		if (gait <= 1.5f) return std::lerp(kVanillaWalkSpeedMps, kStarfieldJogMps, 2.0f * (gait - 1.0f));
		return std::lerp(kStarfieldJogMps, kVanillaJogSpeedMps, 2.0f * (gait - 1.5f));
	}

	void TestWrapParity()
	{
		namespace M = OSF::Locomotion::Math;
		auto reference = [](float x, float period) {
			float rem = std::fmod(x, period);
			return rem < 0.f ? rem + period : rem;
		};
		auto bits = [](float value) { return std::bit_cast<std::uint32_t>(value); };
		auto verify = [&](float x) {
			Check(bits(M::WrapPi(x)) == bits(reference(x + M::kPi, M::kTwoPi) - M::kPi),
				"Signed yaw retains offset rounding");
			Check(bits(M::Wrap2Pi(x)) == bits(reference(x, M::kTwoPi)), "Absolute yaw wraps exactly");
			Check(bits(M::WrapPeriod(x, .85f)) == bits(reference(x, .85f)), "Loop clock wraps exactly");
		};
		for (float edge : { -M::kTwoPi, -M::kPi, -.85f, -0.f, 0.f, .85f, M::kPi, M::kTwoPi }) {
			verify(edge);
			verify(std::nextafter(edge, -10.f));
			verify(std::nextafter(edge, 10.f));
		}
		for (int i = -4096; i <= 4096; ++i) verify(i * .017f);
	}

	void TestGroundPosition()
	{
		constexpr float dt = 1.0f / 60.0f;
		GroundPosition pos;
		auto sample = [&](float x, float y, unsigned ticks, float remainder) {
			return pos.Sample({ x, y }, { x, y }, ticks, dt, remainder, false);
		};

		// 4.24 m/s walk into a scripted lock. Native projection was 4.37 cm
		// ahead on the last moving frame. No physics step reaches that point.
		auto seed = [&] { (void)pos.Sample({}, {}, 0, dt, 0, true); };
		seed();
		auto a = sample(0, .0707f, 1, .00196f);
		auto b = sample(0, .0707f, 0, .01030f);
		auto c = sample(0, .0707f, 1, .00196f);
		Check(a && b && c && Near(b->y - a->y, .0354f) && b->y < c->y && Near(c->y, .0707f),
			"Lock settles on the last physical position without a backstep");

		// Lock between physics steps, before the pending segment finishes.
		seed();
		(void)sample(0, .0707f, 1, .00054f);
		a = pos.Sample({ 0, .0707f }, { 0, .0707f }, 0, dt, .0087f, true);
		b = sample(0, .0707f, 1, .0004f);
		Check(a && b && Near(a->y, .0707f) && a->y == b->y, "No second frame of motion after lock");

		// The first post-landing sync can be a zero-tick frame with 3 cm
		// of native lead already visible. Never retract that lead in one go.
		pos.Reset();
		float previous = .0326f;
		for (int i = 0; i < 16; ++i) {
			const float end = ((i + 1) / 2) * 5.0f * dt;
			const float rem = i % 2 ? .0065f : .0065f + dt / 2;
			auto xy = pos.Sample({ end, 0 }, { end + rem * 5, 0 }, i % 2, dt, rem, false);
			Check(xy && xy->x > previous && xy->x - previous < .045f, "Landing advances without rollback or catch-up");
			if (xy) {
				previous = xy->x;
			}
		}
		Check(Near(previous, 7 * dt * 5 + .0065f * 5), "Landing reaches full interpolation");

		// At a wall a sprint keeps only its tangential component.
		pos.Reset();
		seed();
		a = sample(-.032f, -.10f, 1, .01296f);
		b = sample(-.065f, -.10f, 1, .00446f);
		c = sample(-.065f, -.10f, 0, .01279f);
		Check(a && b && c && a->y > b->y && Near(b->y, -.10f) && Near(c->y, b->y) &&
			a->x > b->x && b->x > c->x, "Wall clips forward travel while lateral movement continues");

		pos.Reset();
		seed();
		a = sample(.30f, 0, 3, dt * .5f);
		b = sample(.30f, 0, 0, dt * .75f);
		Check(a && b && Near(a->x, .25f) && Near(b->x, .275f),
			"Multiple physics ticks lag by at most one tick");
		Check(!sample(.30f, 0, 0, dt * .5f), "Clock regression discards the old step");
		(void)sample(0, 0, 0, 0);
		Check(!sample(7, 0, 1, 0), "Teleport bypasses interpolation");
		(void)sample(0, 0, 0, 0);
		Check(!sample(0, .05f, 0, dt * .5f), "External displacement bypasses interpolation");
		Check(!sample(NAN, 0, 1, 0) && !sample(0, 0, 1, NAN) && !sample(0, 0, 1, dt) &&
			!pos.Sample({}, {}, 0, 0, 0, false), "Invalid positions and timing bypass interpolation");
		pos.Reset();
		a = sample(2, 3, 0, dt * .75f);
		Check(a && Near(a->x, 2) && Near(a->y, 3), "New ownership cannot inherit old movement");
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

	void TestTravelSpeeds()
	{
		using namespace OSF::Locomotion::Config;
		for (const auto preset : { FeelPreset::kSnappy, FeelPreset::kNatural, FeelPreset::kWeighted }) {
			const auto profile = FeelProfile::MakePreset(preset);
			Check(profile.trajectory.mover.walkSpeedMps == kWalkSpeedMps &&
			      profile.trajectory.mover.jogSpeedMps == kJogSpeedMps &&
			      profile.trajectory.mover.sprintSpeedMps == kVanillaSprintSpeedMps, "Prediction follows shared travel speeds");
			for (const bool pad : { false, true }) {
				for (const float scale : { 0.5f, 1.0f, 1.35f, 2.25f }) {
					for (const float speed : { kWalkSpeedMps, kJogSpeedMps, kVanillaSprintSpeedMps }) {
						GaitSpeedResolver resolver;
						const bool walk = speed == kWalkSpeedMps;
						const bool sprint = speed == kVanillaSprintSpeedMps;
						const auto gait = resolver.Resolve({ .inputMag = 1.0f, .usingGamepadStick = pad,
							.sprinting = sprint, .vanillaOutSpeed = (walk ? 1.5f : 5.0f) * scale,
							.speedScale = scale, .walkSpeedMps = profile.mover.walkSpeedMps,
							.jogSpeedMps = profile.mover.jogSpeedMps, .sprintSpeedMps = profile.mover.sprintSpeedMps });
						SmoothMover mover;
						for (int i = 0; i < 240; ++i) {
							(void)mover.Step(0, 1, gait.sprinting, gait.walkMode, 0, 0, 1.0f / 60,
								profile.mover, false, {}, scale, gait.SpeedOverride());
						}
						Check(Near(mover.Speed(), speed * scale, 0.01f), "Full input reaches the scaled travel target");
					}
				}
			}
		}
	}

	void TestSmoothMoverStartTurnReverseStopAndWall()
	{
		SmoothMover sm;
		constexpr float dt = 1.0f / 60.0f;
		float heading = 0.0f;

		// 1. Full forward input approaches the common jog target monotonically.
		float prevSpd = 0.0f;
		float spdAtFrame1 = 0.0f;
		for (int i = 0; i < 45; ++i) {
			const auto out = sm.Step(0.0f, 1.0f, false, false, 0.0f, heading, dt);
			heading = Wrap2Pi(heading + out.yawVelRadS * dt);
			if (i == 0) spdAtFrame1 = out.speed;
			Check(out.speed >= prevSpd - 1e-4f, "SmoothMover startup accelerates monotonically with zero dips");
			Check(out.speed <= kJogSpeedMps + 1e-4f, "Jog launch stays below its target");
			prevSpd = out.speed;
		}
		std::printf("  SmoothMover start: frame1=%.2f m/s, t=0.75s=%.2f m/s\n", spdAtFrame1, prevSpd);
		Check(spdAtFrame1 > 0.10f, "SmoothMover accelerates immediately on frame 1 (0 ms startup freeze)");
		Check(prevSpd > .95f * kJogSpeedMps, "Default mover reaches 95% of jog speed by 750 ms");

		// 2. 90-deg cut (W -> D): carves smooth curved arc (NO 1-frame 90-deg snap!).
		const auto cutFrame1 = sm.Step(1.0f, 0.0f, false, false, 0.0f, heading, dt);
		const float cutDirFrame1Deg = std::atan2(cutFrame1.velX, cutFrame1.velY) * (180.0f / kPi);
		Check(cutDirFrame1Deg > 1.0f && cutDirFrame1Deg < 20.0f, "90-deg cut curves smoothly on frame 1 (no instant snap)");
		for (int i = 0; i < 40; ++i) {
			const auto out = sm.Step(1.0f, 0.0f, false, false, 0.0f, heading, dt);
			heading = Wrap2Pi(heading + out.yawVelRadS * dt);
		}
		const float afterCutDirDeg = std::atan2(sm.VelX(), sm.VelY()) * (180.0f / kPi);
		Check(std::abs(afterCutDirDeg - 90.0f) < 3.0f, "90-deg cut converges cleanly onto +90 deg East");

		// 3. Straight-line 180-deg reversal (D -> A): 0.00 m lateral drift through exact 0.00 m/s apex!
		float capX = 0.0f, capY = 0.0f;
		float maxLatY = 0.0f;
		bool sawZeroCross = false;
		bool sawBrakeFlag = false;
		float prevVx = sm.VelX();
		for (int i = 0; i < 55; ++i) {
			const auto out = sm.Step(-1.0f, 0.0f, false, false, 0.0f, heading, dt);
			heading = Wrap2Pi(heading + out.yawVelRadS * dt);
			capX += out.velX * dt;
			capY += out.velY * dt;
			maxLatY = std::max(maxLatY, std::abs(capY));
			if (out.inReversalBrake) sawBrakeFlag = true;
			if (prevVx > 0.0f && out.velX <= 0.0f) sawZeroCross = true;
			Check(std::abs(out.velX - prevVx) < 0.45f, "180-deg reversal has zero velocity jump across plant apex");
			prevVx = out.velX;
		}
		std::printf("  SmoothMover 180: sawBrake=%d sawZeroCross=%d maxLatDrift=%.3f m endVx=%.2f m/s\n",
			sawBrakeFlag ? 1 : 0, sawZeroCross ? 1 : 0, maxLatY, sm.VelX());
		Check(sawBrakeFlag && sawZeroCross, "180-deg reversal brakes cleanly through 0.00 m/s apex");
		Check(maxLatY < 0.03f, "180-deg reversal has near-zero lateral U-turn drift (< 3 cm)");
		Check(sm.VelX() < -0.92f * kJogSpeedMps, "180-deg reversal exits smoothly to full reverse speed");

		// 4. Brake from the reversal exit without twisting during the stop.
		int framesToStop = 0;
		for (int i = 0; i < 45; ++i) {
			const auto out = sm.Step(0.0f, 0.0f, false, false, 0.0f, heading, dt);
			Check(Near(out.yawVelRadS, 0.0f, 1e-5f), "Idle/stop frames emit exactly zero yaw velocity");
			if (out.speed > 0.01f) ++framesToStop;
		}
		std::printf("  SmoothMover stop: %.2f s (%d frames), finalSpd=%.3f m/s\n",
			framesToStop * dt, framesToStop, sm.Speed());
		Check(framesToStop >= 20 && framesToStop <= 36, "Stop duration matches M_Relaxed_Run_Stop_F (~0.45-0.52s)");
		Check(sm.Speed() < 0.01f, "SmoothMover settles cleanly to exact 0.00 m/s");

		// 5. Wall-collision velocity bleed prevents phantom momentum when blocked against a solid wall.
		SmoothMover smWall;
		smWall.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
		for (int i = 0; i < 20; ++i) {
			smWall.ObserveCapsulePosition(0.0f, 0.0f, dt);  // capsule pinned at wall!
			(void)smWall.Step(0.0f, 1.0f, false, false, 0.0f, 0.0f, dt);
		}
		std::printf("  SmoothMover wall bleed: blocked speed = %.2f m/s\n", smWall.Speed());
		Check(smWall.Speed() < 1.5f, "Wall-collision observer bleeds phantom momentum against solid walls");
	}
	void TestDirectionalGateWithOsfScenes()
	{
		// 1. Suit Protocol / followActor overlay scene in 3P: 360 mode stays ON so Starfield never
		//    drops into camera-locked mode (ShouldTurnWithCamera=true / LookHeadingOffset=cam-head).
		const auto overlay = EvaluateDirectionalGate({
			.enabled = true,
			.inThirdPersonState = true,
			.holstered = true,
			.paused = false,
			.facingBlocked = FacingHandoff{ .blocksLocomotion = EvaluateOsfPlayback(OsfPlaybackFlags::kPlaying, true, false).blocksLocomotion }.Blocked(),
		});
		Check(overlay.wantsScreenSpaceSetting && overlay.active,
			"Third-person OSF overlay scene keeps 360 screen-space mode active (no camera-lock rotation snap)");

		for (const auto blocked : {
		         FacingHandoff{ .seated = true },
		         FacingHandoff{ .animation = kBlockCover }, FacingHandoff{ .movementLease = true },
		         FacingHandoff{ .animation = kBlockCarriedObject },
		         FacingHandoff{ .blocksLocomotion = EvaluateOsfPlayback(OsfPlaybackFlags::kAnchored, true, false).blocksLocomotion },
		         FacingHandoff{ .blocksLocomotion = EvaluateOsfPlayback(OsfPlaybackFlags::kLocksPlayerInput, true, false).blocksLocomotion },
		     }) {
			for (bool lowered : { false, true }) {
				const auto gate = EvaluateDirectionalGate({
					.enabled = true, .inThirdPersonState = true, .holstered = !lowered,
					.loweredWeapon360 = lowered, .facingBlocked = blocked.Blocked(),
				});
				Check(!gate.active && !gate.wantsScreenSpaceSetting,
					"Interaction in third person releases both free rotation and screen-space movement");
			}
		}
		Check(!FacingHandoff{}.BlocksStrafe() && !FacingHandoff{ .animation = kBlockCarriedObject }.BlocksStrafe() &&
		      FacingHandoff{ .animation = kBlockCarriedObject | kBlockLadder }.BlocksStrafe() &&
		      FacingHandoff{ .seated = true, .animation = kBlockCarriedObject }.BlocksStrafe() &&
		      FacingHandoff{ .animation = kBlockCarriedObject, .movementLease = true }.BlocksStrafe(),
			"A carried object leaves strafing available unless something else stops it");
		Check(!CanCorrectCombatAim(false, false, true) && !CanCorrectCombatAim(false, true, false),
			"Combat preference alone or inactive combat matching cannot turn a stationary character");
		Check(CanCorrectCombatAim(true, false, false) && CanCorrectCombatAim(false, true, true),
			"Standalone directional movement and active combat matching can each align aim");

		// 2. First-person, kAutoVanity, kFreeFly, or kPCTransition (currentState != kThirdPerson):
		//    yields BOTH bUseScreenSpaceMovement:Controls and active directional overrides cleanly
		//    (critical because Starfield's Actor::IsUsingScreenSpaceMovement does not check kFirstPerson).
		const auto firstPersonHolstered = EvaluateDirectionalGate({
			.enabled = true,
			.inThirdPersonState = false,
			.holstered = true,
			.paused = false,
			.facingBlocked = false,
		});
		Check(!firstPersonHolstered.wantsScreenSpaceSetting && !firstPersonHolstered.active,
			"Non-3P camera states (1st person/kFreeFly/kPCTransition) yield screen-space setting and overrides");

		const auto firstPersonDrawn = EvaluateDirectionalGate({
			.enabled = true,
			.inThirdPersonState = false,
			.holstered = false,
			.paused = false,
			.facingBlocked = false,
		});
		Check(!firstPersonDrawn.wantsScreenSpaceSetting && !firstPersonDrawn.active,
			"Weapon drawn outside 3P keeps screen-space setting off so holstering in 1P stays vanilla");

		// 3. Weapon drawn in 3P: keeps setting on (engine natively ignores it while drawn), active=false.
		const auto drawn = EvaluateDirectionalGate({
			.enabled = true,
			.inThirdPersonState = true,
			.holstered = false,
			.paused = false,
			.facingBlocked = false,
		});
		Check(drawn.wantsScreenSpaceSetting && !drawn.active,
			"Weapon drawn in 3P deactivates directional overrides cleanly");

		// 4. Disabled via F6: both wantsScreenSpaceSetting and active are false.
		const auto disabled = EvaluateDirectionalGate({
			.enabled = false,
			.inThirdPersonState = true,
			.holstered = true,
			.paused = false,
			.facingBlocked = false,
		});
		Check(!disabled.wantsScreenSpaceSetting && !disabled.active,
			"Disabled controller turns off screen-space setting and overrides");

		// 5. Input-locked anchored OSF scene (vanillaOutSpeed==0) blocks raw WASD turns, while
		//    free-walking Suit Protocol overlay (vanillaOutSpeed>0) allows 360 movement.
		Check(IsOsfSceneMovementLocked(true, 0.0f),
			"OSF scene with zero engine movement speed locks directional turn output");
		Check(!IsOsfSceneMovementLocked(true, 1.7f),
			"OSF followActor scene with live engine movement speed allows 360 walking");
		Check(!IsOsfSceneMovementLocked(false, 0.0f),
			"Normal gameplay outside OSF scenes is never movement-locked");

		// 6. Detailed OSF_GetActorPlaybackFlagsV1 classification keeps GASP locomotion & SmoothMover
		//    running underneath 3P unanchored, unlocked upper-body/arm overlays (Suit Protocol) while
		//    still yielding cleanly to full-body, lowerBody, anchored, or input-locked scenes.
		{
			const auto idle = EvaluateOsfPlayback(OsfPlaybackFlags::kNone, true, false, 0.0f);
			Check(!idle.playing && !idle.blocksLocomotion && !idle.locksMovement,
				"Detailed idle flags leave locomotion and movement unlocked");

			const auto suitOverlay = EvaluateOsfPlayback(OsfPlaybackFlags::kPlaying, true, true, 0.0f);
			Check(suitOverlay.playing && !suitOverlay.blocksLocomotion && !suitOverlay.locksMovement,
				"Suit Protocol 3P upperBody/rightArm followActor overlay keeps locomotion + SmoothMover active even at standstill");

			const auto fullBodyFollow = EvaluateOsfPlayback(
				OsfPlaybackFlags::kPlaying | OsfPlaybackFlags::kDrivesLowerBody, true, true, 2.0f);
			Check(fullBodyFollow.playing && fullBodyFollow.blocksLocomotion && !fullBodyFollow.locksMovement,
				"Full-body or lowerBody followActor scene yields locomotion without falsely locking input");

			const auto anchoredUpper = EvaluateOsfPlayback(
				OsfPlaybackFlags::kPlaying | OsfPlaybackFlags::kAnchored, true, true, 0.0f);
			Check(anchoredUpper.playing && anchoredUpper.blocksLocomotion && !anchoredUpper.locksMovement,
				"Anchored scene yields locomotion even when upper-body masked");

			const auto lockedScene = EvaluateOsfPlayback(
				OsfPlaybackFlags::kPlaying | OsfPlaybackFlags::kAnchored |
				OsfPlaybackFlags::kDrivesLowerBody | OsfPlaybackFlags::kLocksPlayerInput,
				true, true, 2.0f);
			Check(lockedScene.playing && lockedScene.blocksLocomotion && lockedScene.locksMovement,
				"Input-locked OSF scene yields locomotion and locks movement regardless of speed");

			const auto prepLock = EvaluateOsfPlayback(OsfPlaybackFlags::kLocksPlayerInput, true, false, 0.0f);
			Check(!prepLock.playing && prepLock.blocksLocomotion && prepLock.locksMovement,
				"Standalone or pre-start OSF input lock blocks locomotion and movement");

			const auto legacyFallback = EvaluateOsfPlayback(OsfPlaybackFlags::kNone, false, true, 0.0f);
			Check(legacyFallback.playing && legacyFallback.blocksLocomotion && legacyFallback.locksMovement,
				"Older OSF Animation without PlaybackFlagsV1 falls back conservatively to yielding");

			const auto legacyMoving = EvaluateOsfPlayback(OsfPlaybackFlags::kNone, false, true, 1.5f);
			Check(legacyMoving.playing && legacyMoving.blocksLocomotion && !legacyMoving.locksMovement,
				"Older OSF Animation fallback still allows 360 yaw redirection when engine reports live speed");
		}
	}

	void TestSmoothMoverMouseSweepPast180AndExitAlignment()
	{
		constexpr float dt = 1.0f / 60.0f;

		// 1. Sprint 210-deg LEFT mouse flick past 180 deg while holding W:
		//    Once reversal commits LEFT, capsule must NEVER flip RIGHT when mouse sweeps 10-35 deg past 180!
		{
			SmoothMover sm;
			sm.SyncFromActual(0.0f, 0.0f, 0.0f, 6.01f);
			float heading = 0.0f;
			bool enteredRev = false;
			int wrongWayFrames = 0;
			float maxPostApexSlipDeg = 0.0f;
			bool passedApex = false;

			for (int s = 0; s < 65; ++s) {
				const float t = static_cast<float>(s) * dt;
				const float camYaw = Wrap2Pi(-(210.0f * kPi / 180.0f) * std::min(1.0f, t / 0.14f));
				const auto out = sm.Step(0.0f, 1.0f, true, false, camYaw, heading, dt);
				if (out.inReversalPivot) {
					enteredRev = true;
					if (out.yawVelRadS > 0.5f) {
						++wrongWayFrames;
					}
				}
				if (enteredRev && out.speed < 0.40f) {
					passedApex = true;
				}
				heading = Wrap2Pi(heading + out.yawVelRadS * dt);
				if (passedApex && out.speed > 1.2f) {
					const float velYaw = Wrap2Pi(std::atan2(out.velX, out.velY));
					const float slipDeg = std::abs(WrapPi(velYaw - heading)) * (180.0f / kPi);
					maxPostApexSlipDeg = std::max(maxPostApexSlipDeg, slipDeg);
				}
			}
			const float finalErrDeg = std::abs(WrapPi(heading - Wrap2Pi(-210.0f * kPi / 180.0f))) * (180.0f / kPi);
			std::printf("  Sprint 210d LEFT mouse sweep: enteredRev=%d wrongWay=%d maxPostApexSlip=%.1f deg finalErr=%.1f deg\n",
				enteredRev ? 1 : 0, wrongWayFrames, maxPostApexSlipDeg, finalErrDeg);
			Check(enteredRev, "Sprint 210-deg mouse sweep engages reversal pivot");
			Check(wrongWayFrames == 0, "Sprint 210-deg LEFT mouse sweep never flips capsule rotation RIGHT mid-pivot");
			Check(maxPostApexSlipDeg < 45.0f, "Sprint 210-deg mouse sweep keeps post-apex velocity aligned with facing (< 45 deg)");
			Check(finalErrDeg < 5.0f, "Sprint 210-deg mouse sweep converges cleanly onto target heading");
		}

		// 2. Sprint straight 180-deg reversal (W -> S): apex matches Sprint_Turn_180 (~0.25-0.36s)
		//    and post-apex velocity stays aligned with body facing (eliminates 95-115 deg sideways skate!).
		{
			SmoothMover sm;
			sm.SyncFromActual(0.0f, 0.0f, 0.0f, 6.35f);
			float heading = 0.0f;
			float apexSec = -1.0f;
			float prevVy = 6.35f;
			float maxPostApexSlipDeg = 0.0f;

			for (int s = 0; s < 65; ++s) {
				const auto out = sm.Step(0.0f, -1.0f, true, false, 0.0f, heading, dt);
				if (apexSec < 0.0f && prevVy > 0.0f && out.velY <= 0.0f) {
					apexSec = static_cast<float>(s) * dt;
				}
				prevVy = out.velY;
				heading = Wrap2Pi(heading + out.yawVelRadS * dt);
				if (apexSec >= 0.0f && out.speed > 1.2f) {
					const float velYaw = Wrap2Pi(std::atan2(out.velX, out.velY));
					const float slipDeg = std::abs(WrapPi(velYaw - heading)) * (180.0f / kPi);
					maxPostApexSlipDeg = std::max(maxPostApexSlipDeg, slipDeg);
				}
			}
			std::printf("  Sprint 180 timing: apex=%.2fs maxPostApexSlip=%.1f deg endSpd=%.2f m/s\n",
				apexSec, maxPostApexSlipDeg, sm.Speed());
			Check(apexSec >= 0.25f && apexSec <= 0.36f, "Sprint 180 apex timing matches M_Relaxed_Sprint_Turn_180 (0.25-0.36s)");
			Check(maxPostApexSlipDeg < 38.0f, "Sprint 180 post-apex acceleration stays aligned with facing (< 38 deg)");
		}

		// 3. Fast continuous RIGHT mouse sweep crossing +180 deg at jog speed (~1.3 m/s, below reversal threshold):
		//    Must keep turning RIGHT smoothly instead of snapping +350 -> -450 deg/s LEFT!
		{
			SmoothMover sm;
			sm.SyncFromActual(0.0f, 0.0f, 0.0f, 1.30f);
			float heading = 0.0f;
			int snapLeftFrames = 0;
			// Sweep camera +195 deg RIGHT over 0.22s while holding W.
			for (int s = 0; s < 40; ++s) {
				const float t = static_cast<float>(s) * dt;
				const float camYaw = Wrap2Pi((195.0f * kPi / 180.0f) * std::min(1.0f, t / 0.22f));
				const auto out = sm.Step(0.0f, 1.0f, false, false, camYaw, heading, dt);
				if (out.yawVelRadS < -0.5f) {
					++snapLeftFrames;
				}
				heading = Wrap2Pi(heading + out.yawVelRadS * dt);
			}
			Check(snapLeftFrames == 0, "Continuous RIGHT mouse sweep past 180 deg never snaps capsule LEFT");
		}
	}

	void TestSmoothMoverRootMotionStopAndTurn180()
	{
		constexpr float dt = 1.0f / 60.0f;

		// 1. Root-motion-coupled Stop: monotonic non-increasing tracking (even if clip has a bump!),
		//    exact 0.00 m/s settle, and 0 ms cancel when W is pressed mid-stop.
		{
			SmoothMover sm;
			sm.SyncFromActual(0.0f, 0.0f, 0.0f, 4.00f);
			float prevSpd = 4.00f;
			float maxGap = 0.0f;
			for (int s = 0; s < 35; ++s) {
				// Simulate Run_Stop_F speed curve with an artificial upward bump on frame 3.
				float rmSpd = std::max(0.0f, 4.00f * (1.0f - static_cast<float>(s) / 22.0f));
				if (s == 3) rmSpd = 4.50f;
				const RootMotionDrive rm{ RootMotionMode::kStop, rmSpd, false };
				const auto out = sm.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, {}, false, rm);
				Check(out.speed <= prevSpd + 1e-4f, "Root-motion Stop never surges forward even on clip speed bump");
				if (s >= 6 && rmSpd > 0.10f) {
					maxGap = std::max(maxGap, std::abs(out.speed - rmSpd));
				}
				prevSpd = out.speed;
			}
			std::printf("  RootMotion Stop: maxGap=%.2f m/s endSpd=%.3f m/s\n", maxGap, sm.Speed());
			Check(maxGap < 0.25f, "Root-motion Stop tracks clip braking curve within 0.25 m/s");
			Check(sm.Speed() < 0.01f, "Root-motion Stop settles cleanly to exact 0.00 m/s");

			// Pressing W mid-stop ignores kStop and accelerates immediately.
			sm.SyncFromActual(0.0f, 0.0f, 0.0f, 2.00f);
			const RootMotionDrive stopRm{ RootMotionMode::kStop, 0.0f, false };
			const auto cancelOut = sm.Step(0.0f, 1.0f, false, false, 0.0f, 0.0f, dt, {}, false, stopRm);
			Check(cancelOut.speed > 2.05f, "Pressing W mid-Stop cancels root-motion Stop with 0 ms delay");
		}

		// 2. Root-motion-coupled Turn_180: holds near 0 until clip apex, then tracks push-off 1:1,
		//    and releasing W mid-Turn_180 cancels immediately into stop braking.
		{
			SmoothMover sm;
			sm.SyncFromActual(0.0f, 0.0f, 0.0f, 5.50f);
			float heading = 0.0f;
			float sumAlignedGap = 0.0f;
			int   alignedCount = 0;
			float maxSidewaysRatio = 0.0f;
			for (int s = 0; s < 50; ++s) {
				const bool postApex = (s >= 18);
				const float rmSpd = !postApex
					? std::max(0.08f, 5.50f * (1.0f - static_cast<float>(s) / 18.0f))
					: std::min(5.20f, 0.08f + (static_cast<float>(s - 18) / 28.0f) * 5.12f);
				const RootMotionDrive rm{ RootMotionMode::kTurn180, rmSpd, postApex };
				const auto out = sm.Step(0.0f, -1.0f, true, false, 0.0f, heading, dt, {}, false, rm);
				const float faceErr = std::abs(WrapPi(kPi - heading));
				heading = Wrap2Pi(heading + out.yawVelRadS * dt);
				if (postApex && faceErr > 1.15f && rmSpd > 0.50f) {
					maxSidewaysRatio = std::max(maxSidewaysRatio, out.speed / rmSpd);
				}
				if (postApex && faceErr < 0.72f && s >= 22 && s <= 44) {
					sumAlignedGap += std::abs(out.speed - rmSpd);
					++alignedCount;
				}
			}
			const float avgAlignedGap = (alignedCount > 0) ? (sumAlignedGap / static_cast<float>(alignedCount)) : 99.0f;
			std::printf("  RootMotion Turn_180: avgAlignedGap=%.2f m/s maxSidewaysRatio=%.2f endSpd=%.2f m/s\n",
				avgAlignedGap, maxSidewaysRatio, sm.Speed());
			Check(maxSidewaysRatio < 0.65f, "Root-motion Turn_180 holds push-off while facing > 65 deg sideways");
			Check(avgAlignedGap < 0.20f, "Root-motion Turn_180 push-off tracks clip rootSpeed within 0.20 m/s once aligned");
			Check(sm.Speed() > 4.60f, "Root-motion Turn_180 exits smoothly near clip exit speed");

			// Releasing movement input mid-Turn_180 immediately brakes instead of following Turn_180 speed.
			const float beforeRel = sm.Speed();
			const RootMotionDrive turnRm{ RootMotionMode::kTurn180, 6.0f, true };
			const auto relOut = sm.Step(0.0f, 0.0f, false, false, 0.0f, heading, dt, {}, false, turnRm);
			Check(relOut.speed < beforeRel - 0.10f, "Releasing W mid-Turn_180 cancels root-motion Turn immediately");
		}
	}

	void TestFeelPresetsAndSmoothYawInertia()
	{
		using namespace OSF::Locomotion::Config;

		// 1a. Shipped release assets/OSF Locomotion.ini loads Natural preset with all dev/toggle hotkeys unbound.
		FeelProfile shipped{};
		Check(LoadFromFile("assets/OSF Locomotion.ini", shipped), "Loads shipped release assets/OSF Locomotion.ini");
		Check(shipped.preset == FeelPreset::kNatural, "Shipped release INI defaults to Natural preset");
		Check(shipped.speedProfile == SpeedProfile::kFastSprint,
			"Shipped release INI defaults to Fast Sprint speed profile");
		Check(shipped.locomotionToggleVk == 0 &&
		      shipped.recordToggleVk == 0 &&
		      shipped.markerVk == 0 && shipped.recentVk == 0 && shipped.comparePacksVk == 0 &&
		      shipped.presetToggleVk == 0,
			"Shipped release INI leaves dev/telemetry and toggle hotkeys unbound by default");
		Check(shipped.enableMotionMatching &&
		      shipped.enableDirectional &&
		      shipped.enableCombatLocomotion &&
		      Near(shipped.walkSpeedMps, kWalkSpeedMps, 1e-3f) &&
		      Near(shipped.mover.jogSpeedMps, kJogSpeedMps, 1e-3f) &&
		      Near(shipped.mover.sprintSpeedMps, kVanillaSprintSpeedMps, 1e-3f) &&
		      Near(shipped.armCarriageDeg, 0.0f, 1e-3f),
			"Shipped INI enables decoupled locomotion defaults with neutral arm carriage and Fast Sprint speeds");

		// 1b. Dev INI (assets/dev/OSF Locomotion.ini) keeps F4/F6/F7/F8/F11 bound for day-to-day live debugging & telemetry.
		FeelProfile devIni{};
		Check(LoadFromFile("assets/dev/OSF Locomotion.ini", devIni), "Loads dev INI assets/dev/OSF Locomotion.ini");
		Check(devIni.speedProfile == SpeedProfile::kFastSprint &&
		      Near(devIni.mover.walkSpeedMps, kWalkSpeedMps, 1e-3f) &&
		      Near(devIni.mover.sprintSpeedMps, kVanillaSprintSpeedMps, 1e-3f),
			"Development and release builds use the same speed profile and walking pace");
		Check(devIni.preset == FeelPreset::kNatural &&
		      devIni.locomotionToggleVk == 0x75 &&
		      devIni.recordToggleVk == 0x73 && devIni.comparePacksVk == 0x76 &&
		      devIni.markerVk == 0x77 && devIni.recentVk == 0x7A &&
		      devIni.presetToggleVk == 0x77,
			"Dev INI binds F4 (record), F6 (toggle), F7 (compare packs), F8 (marker / preset toggle) and F11 (recent history)");
		const auto smoothPresetCheck = FeelProfile::MakePreset(FeelPreset::kWeighted);
		Check(smoothPresetCheck.mover.yawSmoothHalfLifeSec > 0.04f && Near(smoothPresetCheck.blendScale, 1.15f),
			"Weighted keeps slower steering with a 15 percent longer blend");

		// 2. INI parsing supports Natural preset + explicit [Tuning] overrides + comments.
		FeelProfile custom{};
		const char* sampleIni =
			"[General]\n"
			"Preset = Natural ; default style\n"
			"SpeedProfile = Custom\n"
			"CustomWalkMps = 1.70\n"
			"PresetToggleKey = 0x79 # F10\n"
			"[Tuning]\n"
			"TurnSmoothHalfLifeSec = 0.030\n"
			"JogTurnRateDegS = 300.0\n"
			"BlendDurationScale = 1.15\n";
		Check(ParseIniText(sampleIni, custom), "Parses custom INI text cleanly");
		Check(custom.preset == FeelPreset::kNatural, "Parses Preset = Natural");
		Check(Near(custom.mover.walkSpeedMps, 1.70f) && Near(custom.trajectory.mover.walkSpeedMps, 1.70f) &&
		      Near(custom.mover.jogSpeedMps, kJogSpeedMps) && Near(custom.mover.sprintSpeedMps, kSprintSpeedMps),
			"Custom speed profile applies CustomWalkMps with Matched defaults for unspecified gaits");
		Check(custom.presetToggleVk == 0x79, "Parses hex PresetToggleKey");
		Check(std::abs(custom.mover.yawSmoothHalfLifeSec - 0.030f) < 1e-4f, "Applies TurnSmoothHalfLifeSec override");
		Check(std::abs(custom.mover.jogTurnRateRadS - 300.0f * kPi / 180.0f) < 1e-3f, "Applies JogTurnRateDegS override");
		Check(std::abs(custom.blendScale - 1.15f) < 1e-4f, "Applies BlendDurationScale override");

		// 3. Smooth preset C1 angular inertia: 90-deg keyboard step ramps smoothly instead of 1-frame snap,
		//    and arrives cleanly at +90 deg with zero overshoot!
		constexpr float dt = 1.0f / 60.0f;
		const auto smoothProf = FeelProfile::MakePreset(FeelPreset::kWeighted);
		const auto respProf = FeelProfile::MakePreset(FeelPreset::kNatural);
		SmoothMover smSmooth, smResp;
		smSmooth.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
		smResp.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);

		float hSm = 0.0f, hRs = 0.0f;
		float f1SmoothYaw = 0.0f, f1RespYaw = 0.0f;
		float maxHSmDeg = 0.0f;
		for (int s = 0; s < 55; ++s) {
			const auto oSm = smSmooth.Step(1.0f, 0.0f, false, false, 0.0f, hSm, dt, smoothProf.mover);
			const auto oRs = smResp.Step(1.0f, 0.0f, false, false, 0.0f, hRs, dt, respProf.mover);
			if (s == 0) {
				f1SmoothYaw = oSm.yawVelRadS;
				f1RespYaw = oRs.yawVelRadS;
			}
			hSm = Wrap2Pi(hSm + oSm.yawVelRadS * dt);
			hRs = Wrap2Pi(hRs + oRs.yawVelRadS * dt);
			maxHSmDeg = std::max(maxHSmDeg, hSm * (180.0f / kPi));
		}
		std::printf("  Feel presets (90d step): frame1 yaw Smooth=%.0f d/s vs Natural=%.0f d/s | Smooth maxH=%.1f deg\n",
			f1SmoothYaw * 57.29578f, f1RespYaw * 57.29578f, maxHSmDeg);
		Check(f1SmoothYaw > 0.1f && f1SmoothYaw < f1RespYaw * 0.45f,
			"Smooth preset eliminates 1-frame keyboard step-turn snap vs Natural");
		Check(respProf.mover.yawSmoothHalfLifeSec > 0.010f && respProf.mover.yawSmoothHalfLifeSec < smoothProf.mover.yawSmoothHalfLifeSec &&
		      respProf.mover.accelSmoothHalfLifeSec > 0.010f && respProf.mover.accelSmoothHalfLifeSec < smoothProf.mover.accelSmoothHalfLifeSec &&
		      respProf.mover.inputDirHalfLifeSec > 0.005f && respProf.mover.inputDirHalfLifeSec < smoothProf.mover.inputDirHalfLifeSec,
			"Natural applies light C1/C2 yaw/accel/input smoothing strictly between Snappy (0ms) and Weighted");
		Check(maxHSmDeg < 92.0f && std::abs(hSm - kPi * 0.5f) < 0.05f,
			"Smooth preset converges cleanly to 90 deg with zero overshoot");

		// 4. TrajectoryPredictor config stays synced to FeelProfile::mover & RuntimeConfig::SnapshotIfChanged is lock-free on steady frames.
		Check(std::abs(smoothProf.trajectory.mover.accelRate - smoothProf.mover.accelRate) < 1e-5f &&
		      std::abs(smoothProf.trajectory.mover.walkAccelMps2 - smoothProf.mover.walkAccelMps2) < 1e-5f &&
		      std::abs(smoothProf.trajectory.mover.sprintAccelMps2 - smoothProf.mover.sprintAccelMps2) < 1e-5f &&
		      std::abs(smoothProf.trajectory.mover.gaitChangeDecelMps2 - smoothProf.mover.gaitChangeDecelMps2) < 1e-5f &&
		      std::abs(smoothProf.trajectory.mover.lateralFrictionRate - smoothProf.mover.lateralFrictionRate) < 1e-5f &&
		      std::abs(smoothProf.trajectory.mover.sprintLateralFrictionRate - smoothProf.mover.sprintLateralFrictionRate) < 1e-5f &&
		      std::abs(smoothProf.trajectory.mover.jogTurnRateRadS - smoothProf.mover.jogTurnRateRadS) < 1e-5f,
			"Smooth FeelProfile syncs gait-specific TrajectoryPredictor physics 1:1 with SmoothMover");

		// 5. UE 5.8 BP_MovementMode_Walking gait-specific SmoothMover physics (Smooth preset):
		//    - Walk launches gentler (5.0 m/s^2) than Run (7.8 m/s^2)
		//    - Run -> Sprint top-end ramps smoothly (~3.6 m/s^2, not an instant snap)
		//    - Sprint lateral carving (4.0) is wider/weightier than Run (5.8)
		//    - Fast continuous 340 deg/s mouse circling engages circling guard without false reversal pivots!
		{
			SmoothMover smWalk, smRun, smSprRamp, smRunCut, smSprCut, smCircle;
			const auto& smCfg = smoothProf.mover;
			const auto w1 = smWalk.Step(0.0f, 1.0f, false, true,  0.0f, 0.0f, dt, smCfg);
			const auto r1 = smRun.Step( 0.0f, 1.0f, false, false, 0.0f, 0.0f, dt, smCfg);
			Check(w1.speed < r1.speed * 0.80f, "Walk start accelerates gentler than Run start (5.0 vs 7.8 m/s^2)");

			smSprRamp.SyncFromActual(0.0f, 0.0f, 0.0f, smCfg.jogSpeedMps);
			float srPrev = smCfg.jogSpeedMps;
			float srAccel = 0.0f;
			for (int k = 0; k < 6; ++k) {
				const auto sr = smSprRamp.Step(0.0f, 1.0f, true, false, 0.0f, 0.0f, dt, smCfg);
				srAccel = (sr.speed - srPrev) / dt;
				srPrev = sr.speed;
			}
			Check(srAccel > 2.0f && srAccel <= smCfg.sprintAccelMps2 + 0.1f,
				"Run -> Sprint top-end ramp respects UE 5.8 sprintAccelMps2 ceiling (~3.6 m/s^2)");

			smRunCut.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
			smSprCut.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
			SmoothMover::StepOutput rc1{}, sc1{};
			for (int k = 0; k < 6; ++k) {
				rc1 = smRunCut.Step(1.0f, 0.0f, false, false, 0.0f, 0.0f, dt, smCfg);
				sc1 = smSprCut.Step(1.0f, 0.0f, true,  false, 0.0f, 0.0f, dt, smCfg);
			}
			Check(sc1.velY > rc1.velY + 0.05f, "Sprint retains wider lateral momentum arc than Run (SprintTurnStrength 4 vs 8)");

			// Fast 340 deg/s continuous mouse circling while holding W (1.5s): zero false reversal pivots!
			smCircle.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
			float hC = 0.0f, camC = 0.0f;
			int circleRevs = 0;
			for (int s = 0; s < 90; ++s) {
				camC = Wrap2Pi(camC + (340.0f * kPi / 180.0f) * dt);
				const auto oc = smCircle.Step(0.0f, 1.0f, false, false, camC, hC, dt, smCfg);
				hC = Wrap2Pi(hC + oc.yawVelRadS * dt);
				if (oc.inReversalPivot) ++circleRevs;
			}
			std::printf("  UE5 gait physics: walk1=%.2f run1=%.2f sprRamp=%.2f m/s^2 | 340d/s circleRevs=%d\n",
				w1.speed / dt, r1.speed / dt, srAccel, circleRevs);
			Check(circleRevs == 0, "Sustained 340 deg/s continuous circling never false-trips SmoothMover reversal pivot");
		}
		Check(std::abs(custom.trajectory.mover.jogTurnRateRadS - custom.mover.jogTurnRateRadS) < 1e-5f,
			"INI [Tuning] overrides propagate into FeelProfile::trajectory");

		auto& rt = RuntimeConfig::GetSingleton();
		rt.Apply({ .preset = FeelPreset::kWeighted });
		std::uint32_t ver = 0;
		FeelProfile cached{};
		Check(rt.SnapshotIfChanged(ver, cached) && cached.preset == FeelPreset::kWeighted,
			"RuntimeConfig::SnapshotIfChanged populates initial cache");
		Check(!rt.SnapshotIfChanged(ver, cached),
			"RuntimeConfig::SnapshotIfChanged returns false on unchanged steady frames");
		(void)rt.TogglePreset();
		Check(rt.SnapshotIfChanged(ver, cached) && cached.preset == FeelPreset::kNatural,
			"RuntimeConfig::SnapshotIfChanged detects live Weighted -> Natural toggle immediately");
		(void)rt.TogglePreset();
		Check(rt.SnapshotIfChanged(ver, cached) && cached.preset == FeelPreset::kSnappy,
			"RuntimeConfig::TogglePreset cycles Natural -> Snappy");
		(void)rt.TogglePreset();
		Check(rt.SnapshotIfChanged(ver, cached) && cached.preset == FeelPreset::kWeighted,
			"RuntimeConfig::TogglePreset cycles Snappy -> Weighted");

		// 5a2. SpeedProfile parsing (Matched / FastSprint / Vanilla) and live RuntimeConfig composition with Feel presets.
		{
			FeelProfile fastIni{}, vanIni{};
			Check(ParseIniText("[General]\nSpeedProfile = FastSprint\n", fastIni) &&
			      fastIni.speedProfile == SpeedProfile::kFastSprint &&
			      Near(fastIni.mover.walkSpeedMps, kWalkSpeedMps) &&
			      Near(fastIni.mover.jogSpeedMps, kJogSpeedMps) &&
			      Near(fastIni.mover.sprintSpeedMps, kVanillaSprintSpeedMps) &&
			      Near(fastIni.trajectory.mover.sprintSpeedMps, kVanillaSprintSpeedMps),
				"SpeedProfile = FastSprint keeps matched walk/jog with vanilla sprint");
			Check(ParseIniText("[General]\nSpeedProfile = Vanilla\nPreset = Snappy\n", vanIni) &&
			      vanIni.speedProfile == SpeedProfile::kVanilla &&
			      Near(vanIni.mover.walkSpeedMps, kVanillaWalkSpeedMps) &&
			      Near(vanIni.mover.jogSpeedMps, kVanillaJogSpeedMps) &&
			      Near(vanIni.mover.sprintSpeedMps, kVanillaSprintSpeedMps) &&
			      Near(vanIni.mover.stopLinearDecelMps2, 14.5f),
				"SpeedProfile = Vanilla restores vanilla endpoints and scales Snappy stop decel");

			rt.LoadIniText("[General]\nPreset = Snappy\nSpeedProfile = Matched\n");
			Check(rt.SnapshotIfChanged(ver, cached) &&
			      cached.speedProfile == SpeedProfile::kMatched &&
			      Near(cached.mover.walkSpeedMps, kWalkSpeedMps) &&
			      Near(cached.mover.stopLinearDecelMps2, 10.4f),
				"RuntimeConfig loads Matched + Snappy with 10.4 m/s^2 decel");
			rt.Apply({ .speedProfile = SpeedProfile::kFastSprint });
			Check(rt.SnapshotIfChanged(ver, cached) &&
			      cached.preset == FeelPreset::kSnappy &&
			      cached.speedProfile == SpeedProfile::kFastSprint &&
			      Near(cached.mover.walkSpeedMps, kWalkSpeedMps) &&
			      Near(cached.mover.sprintSpeedMps, kVanillaSprintSpeedMps),
				"Selecting Fast Sprint preserves Feel preset and raises sprint to 7.75 m/s");
			rt.Apply({ .speedProfile = SpeedProfile::kVanilla });
			Check(rt.SnapshotIfChanged(ver, cached) &&
			      cached.preset == FeelPreset::kSnappy &&
			      Near(cached.mover.walkSpeedMps, kVanillaWalkSpeedMps) &&
			      Near(cached.mover.jogSpeedMps, kVanillaJogSpeedMps) &&
			      Near(cached.mover.stopLinearDecelMps2, 14.5f),
				"Selecting Vanilla auto-updates walk speed and adapts Snappy decel to 14.5 m/s^2");
			rt.Apply({ .preset = FeelPreset::kNatural });
			Check(rt.SnapshotIfChanged(ver, cached) &&
			      cached.preset == FeelPreset::kNatural &&
			      cached.speedProfile == SpeedProfile::kVanilla &&
			      Near(cached.mover.jogSpeedMps, kVanillaJogSpeedMps),
				"Style change preserves active speed profile");
			rt.Apply({ .speedProfile = SpeedProfile::kMatched });
			Check(rt.SnapshotIfChanged(ver, cached) &&
			      Near(cached.mover.walkSpeedMps, kWalkSpeedMps) &&
			      Near(cached.mover.jogSpeedMps, kJogSpeedMps) &&
			      Near(cached.mover.sprintSpeedMps, kSprintSpeedMps),
				"Returning to Matched restores 1.69 / 3.83 / 5.98 m/s automatically");
		}

		// 5b. Snappy preset parsing, naming, trajectory sync, and 3-tier ordering (Snappy < Natural < Weighted inertia).
		{
			FeelProfile snappyIni{}, weightedIni{};
			Check(ParseIniText("[General]\nPreset = Snappy\n", snappyIni) && snappyIni.preset == FeelPreset::kSnappy,
				"ParseIniText parses Preset = Snappy");
			Check(ParseIniText("[General]\nPreset = Weighted\n", weightedIni) && weightedIni.preset == FeelPreset::kWeighted,
				"ParseIniText parses Preset = Weighted as kWeighted");
			{
				FeelProfile natIni{};
				Check(ParseIniText("[General]\nPreset = Weighted\nPreset = Natural\n", natIni) &&
					natIni.preset == FeelPreset::kNatural, "ParseIniText parses Preset = Natural");
			}
			for (const auto* removed : { "Responsive", "Balanced", "Smooth", "Arcade", "1" }) {
				IniIssues issues{};
				const auto rejected = ParsePreferences(std::string("[General]\nPreset = Weighted\nPreset = ") + removed, issues).Resolve();
				Check(issues.general && rejected.preset == FeelPreset::kWeighted,
					"Removed preset names are rejected without changing prior valid selection");
			}
			Check(std::string_view(FeelProfile::PresetName(FeelPreset::kSnappy)) == "Snappy" &&
			      std::string_view(FeelProfile::PresetName(FeelPreset::kNatural)) == "Natural" &&
			      std::string_view(FeelProfile::PresetName(FeelPreset::kWeighted)) == "Weighted",
				"FeelProfile::PresetName maps all three tiers to Snappy / Natural / Weighted");

			const auto snapProf = FeelProfile::MakePreset(FeelPreset::kSnappy);
			Check(std::abs(snapProf.trajectory.mover.accelRate - snapProf.mover.accelRate) < 1e-5f &&
			      std::abs(snapProf.trajectory.mover.stopDragRate - snapProf.mover.stopDragRate) < 1e-5f &&
			      std::abs(snapProf.trajectory.mover.stopLinearDecelMps2 - snapProf.mover.stopLinearDecelMps2) < 1e-5f &&
			      snapProf.trajectory.crispStops &&
			      snapProf.trajectory.startTapDebounceSec <= 1e-4f &&
			      snapProf.turn180SpeedScale > 1.15f &&
			      snapProf.blendScale < respProf.blendScale,
				"Snappy FeelProfile syncs mover/trajectory 1:1 with faster blends, 0ms tap debounce, and brisk 180 pivots");

			// Compare 3-tier launch speed, 90-deg turn convergence, and jog stopping distance.
			auto simStartFramesTo90Pct = [&](const SmoothMover::Config& c) {
				SmoothMover sm;
				for (int f = 1; f <= 60; ++f) {
					const auto o = sm.Step(0.0f, 1.0f, false, false, 0.0f, 0.0f, dt, c);
					if (o.speed >= c.jogSpeedMps * 0.90f) return f;
				}
				return 61;
			};
			auto simStopDist = [&](const SmoothMover::Config& c) {
				SmoothMover sm;
				sm.SeedVelocity(0.0f, c.jogSpeedMps);
				float d = 0.0f;
				for (int f = 0; f < 90; ++f) {
					const auto o = sm.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, c);
					d += o.speed * dt;
					if (o.speed <= 1e-4f) break;
				}
				return d;
			};
			auto simCut90HeadingAt10Frames = [&](const SmoothMover::Config& c, float& maxOvershootDeg) {
				SmoothMover sm;
				sm.SyncFromActual(0.0f, 0.0f, 0.0f, c.jogSpeedMps);
				float h = 0.0f;
				float hAt10 = 0.0f;
				maxOvershootDeg = 0.0f;
				for (int f = 0; f < 45; ++f) {
					const auto o = sm.Step(1.0f, 0.0f, false, false, 0.0f, h, dt, c);
					h = Wrap2Pi(h + o.yawVelRadS * dt);
					const float deg = h * (180.0f / kPi);
					if (f == 9) hAt10 = deg;
					if (deg > 90.0f) maxOvershootDeg = std::max(maxOvershootDeg, deg - 90.0f);
				}
				return hAt10;
			};

			const int startSnap = simStartFramesTo90Pct(snapProf.mover);
			const int startResp = simStartFramesTo90Pct(respProf.mover);
			const int startWgt  = simStartFramesTo90Pct(smoothProf.mover);
			const float stopSnap = simStopDist(snapProf.mover);
			const float stopResp = simStopDist(respProf.mover);
			const float stopWgt  = simStopDist(smoothProf.mover);
			float overSnap = 0.0f, overResp = 0.0f;
			const float turnSnap = simCut90HeadingAt10Frames(snapProf.mover, overSnap);
			const float turnResp = simCut90HeadingAt10Frames(respProf.mover, overResp);
			std::printf("  3-tier feel: start90%%=%df/%df/%df | stopDist=%.2f/%.2f/%.2fm | cut90@10f=%.1f/%.1f deg (over=%.1f)\n",
				startSnap, startResp, startWgt, stopSnap, stopResp, stopWgt, turnSnap, turnResp, overSnap);
			Check(startSnap < startResp && startResp < startWgt,
				"Start launch time is strictly ordered Snappy < Natural < Weighted");
			Check(stopSnap / kJogSpeedMps < 0.08f && stopResp >= 0.90f && stopResp <= 1.05f && stopWgt > stopResp + 0.20f,
				"Jog stops progress from Snappy to the GASP reference to Weighted");
			Check(turnSnap > turnResp + 10.0f && overSnap < 1.5f,
				"Snappy turns into 90-deg cuts markedly faster than Natural with zero heading overshoot");
		}

		// 6. DirectionalMovement & LoweredWeapon360 INI parsing & preservation across preset toggles.
		FeelProfile dirCustom{};
		Check(ParseIniText(
			"[General]\nPreset = Weighted\nDirectionalMovement = false\nLoweredWeapon360 = false\nUnknownKey = false\n",
			dirCustom), "ParseIniText accepts DirectionalMovement and LoweredWeapon360 and ignores unknown keys");
		Check(!dirCustom.enableDirectional,
			"INI DirectionalMovement=false parses cleanly");
		Check(!dirCustom.enableLoweredWeapon360,
			"INI LoweredWeapon360=false parses cleanly");

		rt.Apply({ .directional = false });
		Check(rt.SnapshotIfChanged(ver, cached) && !cached.enableDirectional,
			"Directional toggle propagates via version bump");
		rt.Apply({ .loweredWeapon360 = false });
		Check(rt.SnapshotIfChanged(ver, cached) && !cached.enableLoweredWeapon360,
			"Lowered weapon toggle propagates via version bump");
		(void)rt.TogglePreset();
		Check(rt.SnapshotIfChanged(ver, cached) && !cached.enableDirectional && !cached.enableLoweredWeapon360,
			"Toggling Smooth <-> Natural preserves 360 movement and LoweredWeapon360 switches");
		rt.Apply({ .directional = true });
		rt.Apply({ .loweredWeapon360 = true });
		Check(rt.SnapshotIfChanged(ver, cached) && cached.enableDirectional && cached.enableLoweredWeapon360,
			"RuntimeConfig::SnapshotIfChanged observes live 360 movement and LoweredWeapon360 switches");
		rt.Apply({ .preset = FeelPreset::kWeighted });

		// 7. Compositional configuration: explicit INI [Tuning] overrides must survive OSF Settings
		//    boot preset selection and live preset cycling while non-overridden fields follow the active preset.
		{
			rt.LoadIniText(" [TuNiNg] \r\nAccelRate=6.4\n"
				"[General]\nLocomotionToggleKey=0X79\nTelemetryRecordKey=120\n"
				"TelemetryMarkerKey=0x77\nTelemetryRecentKey=0x7B\nPresetToggleKey=0x76\nPresetToggleKey=256\n"
				"MotionMatching=OFF\nMotionMatching=invalid\n[Tuning]\nAccelRate=nan\nAccelRate=1e999\n");
			rt.Apply({ .preset = FeelPreset::kSnappy });
			rt.Apply({ .speedProfile = SpeedProfile::kVanilla });
			const auto configured = rt.Snapshot();
			Check(Near(configured.mover.accelRate, 6.4f) &&
			      !configured.enableMotionMatching, "Tuning overrides survive preset changes and bad duplicates are ignored");
			Check(configured.locomotionToggleVk == 0x79 && configured.recordToggleVk == 120 &&
			      configured.markerVk == 0x77 && configured.recentVk == 0x7B && configured.presetToggleVk == 0x76,
				"All custom keys survive preset and speed changes");

			const std::string tunedIni =
				"[General]\n"
				"Preset = Natural\n"
				"ArmCarriageDeg = 1.5\n"
				"[Tuning]\n"
				"JogTurnRateDegS = 400.0\n"
				"LateralFriction = 11.5\n"
				"AccelRate = 7.2\n"
				"BlendDurationScale = 0.85\n"
				"TurnSmoothHalfLifeSec = 0.030\n"
				"LeanHalfLifeSec = 0.110\n"
				"SlopePostureScale = 0.60\n"
				"PelvisDynamicsScale = 1.40\n";

			Check(rt.LoadIniText(tunedIni), "RuntimeConfig::LoadIniText parses tuned INI cleanly");
			// Simulate OSF Settings RefreshSettings({}) applying preset right after INI load:
			rt.Apply({ .preset = FeelPreset::kNatural });
			auto snap = rt.Snapshot();
			Check(std::abs(snap.mover.jogTurnRateRadS - 400.0f * (kPi / 180.0f)) < 1e-4f &&
			      std::abs(snap.trajectory.mover.jogTurnRateRadS - snap.mover.jogTurnRateRadS) < 1e-5f &&
			      std::abs(snap.mover.lateralFrictionRate - 11.5f) < 1e-4f &&
			      std::abs(snap.mover.accelRate - 7.2f) < 1e-4f &&
			      std::abs(snap.blendScale - 0.85f) < 1e-4f &&
			      std::abs(snap.mover.yawSmoothHalfLifeSec - 0.030f) < 1e-4f &&
			      snap.mover.jogCurve && Near(snap.mover.jogCurve->yawSmoothHalfLifeSec, 0.030f) &&
			      snap.trajectory.mover.jogCurve && Near(snap.trajectory.mover.jogCurve->lateralFrictionRate, 11.5f) &&
			      std::abs(snap.leanAndLook.leanHalfLifeSec - 0.110f) < 1e-4f &&
			      std::abs(snap.bodyDynamics.slopePostureScale - 0.60f) < 1e-4f &&
			      std::abs(snap.pelvisDynamicsScale - 1.40f) < 1e-4f,
				"OSF Settings startup preset preserves all explicit INI [Tuning] overrides & synced trajectory");

			// Switching preset to Weighted changes non-overridden preset fields (e.g. stopDragRate) while
			// preserving explicit INI [Tuning] overrides and live OSF Settings slider edits.
			rt.Apply({ .armCarriageDeg = 3.5f });
			rt.Apply({ .preset = FeelPreset::kWeighted });
			snap = rt.Snapshot();
			const auto baseSmooth = FeelProfile::MakePreset(FeelPreset::kWeighted);
			Check(snap.preset == FeelPreset::kWeighted &&
			      std::abs(snap.mover.stopDragRate - baseSmooth.mover.stopDragRate) < 1e-4f &&
			      std::abs(snap.mover.jogTurnRateRadS - 400.0f * (kPi / 180.0f)) < 1e-4f &&
			      std::abs(snap.blendScale - 0.85f) < 1e-4f &&
			      std::abs(snap.armCarriageDeg - 3.5f) < 1e-4f,
				"Preset switch updates non-overridden preset fields while preserving INI [Tuning] and live ArmCarriage");

			rt.ClearIniTuningOverrides();
			snap = rt.Snapshot();
			Check(Near(snap.bodyDynamics.slopePostureScale, baseSmooth.bodyDynamics.slopePostureScale) &&
			      Near(snap.pelvisDynamicsScale, baseSmooth.pelvisDynamicsScale) &&
			      Near(snap.mover.accelRate, baseSmooth.mover.accelRate) && Near(snap.armCarriageDeg, 3.5f),
				"Clearing INI tuning restores preset dynamics and preserves live arm carriage");
			rt.LoadIniText("[General]\nArmCarriageDeg=1.5\n[Tuning]\nArmCarriageDeg=2.5\n");
			Check(Near(rt.Snapshot().armCarriageDeg, 2.5f), "Tuning overrides general arm carriage");
			rt.ClearIniTuningOverrides();
			Check(Near(rt.Snapshot().armCarriageDeg, 1.5f), "Clearing tuning restores general arm carriage");
			rt.LoadIniText("[Tuning]\nArmCarriageDeg=2.5\n");
			rt.Apply({ .armCarriageDeg = 3.5f });
			rt.ClearIniTuningOverrides();
			Check(Near(rt.Snapshot().armCarriageDeg, 3.5f), "Live arm edit survives clearing an INI override");
			rt.Apply({ .armCarriageDeg = 0.0f });
			rt.Apply({ .preset = FeelPreset::kNatural });
		}
	}

	void TestSmoothMoverLandHoldAndLowSpeedSlipGuard()
	{
		using namespace OSF::Locomotion::Config;
		constexpr float dt = 1.0f / 60.0f;
		const auto smoothCfg = FeelProfile::MakePreset(FeelPreset::kWeighted).mover;

		// 1. Standing landing absorption (RootMotionMode::kLandHold):
		//    Landing from a mid-air momentum neutralization at 0.85 m/s while STILL holding S
		//    must brake smoothly toward 0 m/s onto planted feet instead of skating across Land_Stand,
		//    while still rotating gently toward the desired launch direction; clearing kLandHold launches cleanly!
		{
			SmoothMover sm;
			sm.SyncFromActual(0.0f, 0.0f, 0.0f, 0.85f);
			float heading = 0.0f;
			const RootMotionDrive holdRm{ RootMotionMode::kLandHold, 0.0f, false };
			for (int s = 0; s < 9; ++s) {  // 0.15 s Land_Stand absorption
				const auto out = sm.Step(0.0f, -1.0f, true, false, 0.0f, heading, dt, smoothCfg, false, holdRm);
				heading = Wrap2Pi(heading + out.yawVelRadS * dt);
			}
			const float absorbedSpd = sm.Speed();
			const float rotatedDeg = std::abs(WrapPi(heading)) * (180.0f / kPi);
			// Release kLandHold -> pivots smoothly with faceAlign during Reface_Start_180, then launches briskly!
			float midPivotSpd = 0.0f;
			for (int s = 0; s < 30; ++s) {
				const auto out = sm.Step(0.0f, -1.0f, true, false, 0.0f, heading, dt, smoothCfg);
				heading = Wrap2Pi(heading + out.yawVelRadS * dt);
				if (s == 14) midPivotSpd = out.speed;
			}
			std::printf("  SmoothMover kLandHold: absorbedSpd=%.3f m/s rot=%.1f deg -> midPivot=%.2f m/s launchSpd=%.2f m/s\n",
				absorbedSpd, rotatedDeg, midPivotSpd, sm.Speed());
			Check(absorbedSpd < 0.12f, "kLandHold absorbs residual neutralized landing drift to < 0.12 m/s even with S held");
			Check(rotatedDeg > 10.0f, "kLandHold still allows smooth facing pre-turn during standing land squat");
			Check(midPivotSpd > 0.20f && midPivotSpd < 0.90f, "Post-LandHold 180-deg reface paces launch while turning body");
			Check(sm.Speed() > 1.50f, "Clearing kLandHold accelerates cleanly once facing aligns");
		}

		// 2. High-slip guard during tight low-speed Smooth-preset sprint circling (165000.csv r=444..475 repro):
		//    Heading must track velocity without falling 130-144 deg behind into backwards skating!
		{
			SmoothMover sm;
			sm.SyncFromActual(0.0f, 0.0f, 0.0f, 1.70f);
			float heading = 0.0f;
			float maxSlipDeg = 0.0f;
			for (int s = 0; s < 45; ++s) {
				// Rapidly sweep desired direction CCW ~125 deg ahead of current facing while sprinting.
				const float desYaw = Wrap2Pi(-2.15f - static_cast<float>(s) * 0.045f);
				const auto out = sm.Step(std::sin(desYaw), std::cos(desYaw), true, false, 0.0f, heading, dt, smoothCfg);
				heading = Wrap2Pi(heading + out.yawVelRadS * dt);
				if (out.speed > 0.85f) {
					const float velYaw = Wrap2Pi(std::atan2(out.velX, out.velY));
					const float slipDeg = std::abs(WrapPi(velYaw - heading)) * (180.0f / kPi);
					maxSlipDeg = std::max(maxSlipDeg, slipDeg);
				}
			}
			std::printf("  SmoothMover low-speed sprint circle slip guard: maxSlip=%.1f deg (was 144 deg)\n", maxSlipDeg);
			Check(maxSlipDeg < 90.0f, "Low-speed sprint circling keeps velocity aligned within < 90 deg of facing");
		}
	}

	void TestNaturalReversalSide()
	{
		using namespace OSF::Locomotion::Config;
		const auto profile = FeelProfile::MakePreset(FeelPreset::kNatural);
		constexpr float dt = 1.0f / 120.0f;
		for (bool walk : { false, true }) {
			for (float yaw : { 0.0f, 1.3f, 3.14f, 5.7f }) {
				for (float toward : { -1.0f, 1.0f }) {
					SmoothMover mover;
					const float heading = Wrap2Pi(yaw + (toward > 0 ? kPi : 0.0f));
					for (int i = 0; i < 240; ++i)
						(void)mover.Step(0, -toward, false, walk, yaw, heading, dt, profile.mover);
					for (float offset : { -0.04f, -0.002f, 0.0f, 0.002f, 0.04f }) {
						auto state = mover.CapturePredictionState();
						const float side = std::abs(offset) < 0.005f ? toward : (offset < 0 ? 1.0f : -1.0f);
						state.turnSign = -side;  // Stale turn from an earlier maneuver.
						SmoothMover rollout;
						rollout.RestorePredictionState(mover.VelX(), mover.VelY(), state);
						const auto out = rollout.Step(0, toward, false, walk, Wrap2Pi(yaw + offset),
							heading, dt, profile.trajectory.mover);
						Check(out.activeTurnSign == side && out.yawVelRadS * side > 0,
							"Fresh reversal follows the shorter arc or uses the requested direction within the arrival tolerance");
					}
				}
			}
			for (float x : { -1.0f, 1.0f }) {
				SmoothMover mover;
				const float heading = Wrap2Pi(-x * kPi / 2);
				for (int i = 0; i < 240; ++i)
					(void)mover.Step(-x, 0, false, walk, 0, heading, dt, profile.mover);
				auto state = mover.CapturePredictionState();
				const auto straight = mover.Step(x, 0, false, walk, 0, heading, dt, profile.mover);
				Check(straight.activeTurnSign == x, "Side-to-side reversal respects the new stick direction");
				state.prevYawVel = state.smoothedYawVel = -x;
				SmoothMover turning;
				turning.RestorePredictionState(-x * (walk ? profile.mover.walkSpeedMps : profile.mover.jogSpeedMps), 0, state);
				const auto moving = turning.Step(x, 0, false, walk, 0, heading, dt, profile.mover);
				Check(moving.activeTurnSign == -x, "Ongoing rotation takes precedence over an exact reversal tie");
			}
		}
	}

	void TestNaturalJogSteering()
	{
		using namespace OSF::Locomotion::Config;
		const auto profile = FeelProfile::MakePreset(FeelPreset::kNatural);
		const auto cfg = profile.mover;
		const auto& predicted = profile.trajectory.mover;
		auto original = cfg;
		original.jogCurve.reset();
		Check(!FeelProfile::MakePreset(FeelPreset::kSnappy).mover.jogCurve &&
		      !FeelProfile::MakePreset(FeelPreset::kWeighted).mover.jogCurve,
			"Only Natural switches steering on jogging curves");

		constexpr float dt = 1.0f / 120.0f;
		const auto factors = SmoothMover::StepExpFactors::Make(dt, predicted);
		// Keep camera inertia in the trajectory rollout, including yaw wrap.
		// A key change after a pan still uses the new direction immediately.
		{
			SmoothMover mover;
			float heading = 5.0f;
			bool matches = true;
			for (int i = -180; i < 180; ++i) {
				const float camera = Wrap2Pi(5.0f + std::max(i, 0) * dt * 2.0f);
				SmoothMover rollout;
				rollout.RestorePredictionState(mover.VelX(), mover.VelY(), mover.CapturePredictionState());
				const auto future = rollout.StepPrecomputed(0, 1, false, false, camera, heading, dt, &factors, predicted);
				const auto out = mover.Step(0, 1, false, false, camera, heading, dt, cfg);
				matches &= Near(out.velX, future.velX) && Near(out.velY, future.velY) && Near(out.yawVelRadS, future.yawVelRadS);
				heading = Wrap2Pi(heading + out.yawVelRadS * dt);
			}
			Check(matches && mover.CapturePredictionState().camera.facingLag > 0.5f,
				"Camera tracking matches its rollout through a full heading wrap");
			const auto cut = mover.Step(-1, 0, false, false, Wrap2Pi(8.0f), heading, dt, cfg);
			const auto after = mover.CapturePredictionState().camera;
			Check(after.travelLag == 0.0f && after.facingLag == 0.0f && !cut.inReversalPivot,
				"Discrete cut cancels accumulated pan lag");
		}
		for (const float sign : { -1.0f, 1.0f }) {
			SmoothMover mover;
			OSF::Locomotion::Matching::TrajectoryPredictor trajectory;
			OSF::Locomotion::Matching::QueryFeatures query{};
			float px = 0.0f, py = 0.0f;
			int curveFrames = 0, falseArcFrames = 0;
			float heading = 0.0f;
			float minRate = 1000.0f, maxRate = 0.0f;
			bool predictionMatches = true;
			// Repeat the live compass at normal and rapid cadence, then steer continuously.
			constexpr int rapidStart = 8 * 52;
			constexpr int sweepStart = rapidStart + 8 * 30;
			for (int i = -180; i < sweepStart + 120; ++i) {
				float dir = i < 0 ? 0.0f : sign * (i / 52 + 1) * kPi / 4.0f;
				if (i >= rapidStart) dir = sign * ((i - rapidStart) / 30 + 1) * kPi / 4.0f;
				if (i >= sweepStart) dir = sign * (i - sweepStart) * dt * kPi / 2.0f;
				const float x = std::sin(dir), y = std::cos(dir);
				SmoothMover rollout;
				rollout.RestorePredictionState(mover.VelX(), mover.VelY(), mover.CapturePredictionState());
				const auto future = rollout.StepPrecomputed(x, y, false, false, 0, heading, dt, &factors, predicted);
				const auto step = mover.Step(x, y, false, false, 0, heading, dt, cfg);
				predictionMatches &= Near(step.velX, future.velX, 1e-5f) && Near(step.velY, future.velY, 1e-5f) &&
				                     Near(step.yawVelRadS, future.yawVelRadS, 1e-5f);
				heading = WrapPi(heading + step.yawVelRadS * dt);
				px += step.velX * dt;
				py += step.velY * dt;
				const auto state = mover.CapturePredictionState();
				trajectory.UpdateHistory({ .timeSec = (i + 180) * dt, .capX = px, .capY = py, .headingRad = heading,
					.moveX = x, .moveY = y, .inReversalHint = step.inReversalPivot,
					.committedTurnSign = step.committedTurnSign, .hasAuthVel = true, .authVelX = step.velX,
					.authVelY = step.velY, .capsuleTurnSign = step.activeTurnSign, .simDtSec = dt,
					.moverState = &state }, query, profile.trajectory);
				if (i < rapidStart && state.jogCurveActive) ++curveFrames;
				if (i >= 0 && i < sweepStart && query.sustainedCurveDir != 0) ++falseArcFrames;
				if (i == rapidStart - 1) {
					Check(std::abs(heading) < 0.20f, "Natural keeps up with the keyboard circle");
				}
				if (i >= 3 * 52 && i < rapidStart) {
					const float rate = sign * step.yawVelRadS * 180.0f / kPi;
					minRate = std::min(minRate, rate);
					maxRate = std::max(maxRate, rate);
				}
			}
			Check(minRate > 60.0f && maxRate < 135.0f && maxRate - minRate < 70.0f,
				"Natural carries rotation through 45-degree turns");
			Check(predictionMatches, "Predicted jog steering follows the live mover across heading wrap");
			Check(curveFrames > 300 && falseArcFrames == 0,
				"Momentum between discrete keys alone cannot trigger a continuous banked run clip");
			Check(query.sustainedCurveDir == sign, "Continuous steering restores banked clips after keyboard turns");
		}

		// Compare a straight launch, stop, isolated diagonal and sharp cuts with the original.
		for (float dir : { 0.0f, kPi / 4, kPi / 2, kPi }) {
			SmoothMover mover, reference;
			float heading = 0.0f;
			bool matches = true;
			for (int i = -180; i < 120; ++i) {
				const float x = i < 0 ? 0.0f : std::sin(dir);
				const float y = i < 0 ? 1.0f : (dir == 0.0f ? 0.0f : std::cos(dir));
				const auto step = mover.Step(x, y, false, false, 0, heading, dt, cfg);
				const auto base = reference.Step(x, y, false, false, 0, heading, dt, original);
				matches &= Near(step.velX, base.velX) && Near(step.velY, base.velY) &&
				           Near(step.yawVelRadS, base.yawVelRadS) && step.inReversalPivot == base.inReversalPivot;
				heading = WrapPi(heading + step.yawVelRadS * dt);
				if (i >= 0 && dir != 0.0f && std::abs(WrapPi(dir - heading)) < 5.0f * kPi / 180.0f) {
					break;
				}
			}
			Check(matches, "Natural preserves launches, stops and standalone turns to within five degrees of arrival");
		}
	}

	void TestJogTurnCadence()
	{
		using namespace OSF::Locomotion::Config;
		const auto cfg = FeelProfile::MakePreset(FeelPreset::kNatural).mover;
		auto original = cfg;
		original.jogCurve.reset();
		for (int fps : { 30, 60, 120, 144 }) {
			for (int ms : { 180, 240, 270, 300, 320, 360, 430, 500 }) {
				const float dt = 1.0f / fps;
				const int hold = static_cast<int>(std::lround(ms * fps / 1000.0));
				auto variation = [&](const SmoothMover::Config& tuning) {
					SmoothMover mover;
					float heading = 0.0f;
					double sum = 0, squares = 0;
					for (int i = -fps; i < 12 * hold; ++i) {
						const float dir = i < 0 ? 0.0f : (1 + i / hold) * kPi / 4;
						const auto step = mover.Step(std::sin(dir), std::cos(dir), false, false, 0, heading, dt, tuning);
						heading = WrapPi(heading + step.yawVelRadS * dt);
						if (i >= 4 * hold) {
							const double rate = step.yawVelRadS;
							sum += rate;
							squares += rate * rate;
						}
					}
					const int count = 8 * hold;
					Check(std::abs(sum * dt - kTwoPi) < 0.15, "Keep up with a full circuit at each input cadence");
					return std::sqrt(std::max(0.0, squares / count - (sum / count) * (sum / count)));
				};
				const auto baseline = variation(original);
				const auto current = variation(cfg);
				Check(current <= baseline + 0.001, "Rapid jog turns never alternate between fast and smooth responses");
				if (ms >= 360) {
					Check(current < 0.65 * baseline, "Successive jogging turns stay smoother across frame rates");
				}
			}
		}
	}

	void TestSmoothMoverSCurveAccelAndAuthoritativeVelocity()
	{
		using namespace OSF::Locomotion::Config;
		using namespace OSF::Locomotion::Matching;
		constexpr float dt = 1.0f / 60.0f;

		const auto smoothCfg = FeelProfile::MakePreset(FeelPreset::kWeighted).mover;
		const auto respCfg = FeelProfile::MakePreset(FeelPreset::kNatural).mover;

		// 1. Both profiles ramp up acceleration on the initial frame.
		SmoothMover smSmooth, smResp;
		const auto s0 = smSmooth.Step(0.0f, 1.0f, false, false, 0.0f, 0.0f, dt, smoothCfg);
		const auto r0 = smResp.Step(0.0f, 1.0f, false, false, 0.0f, 0.0f, dt, respCfg);
		const float accSmooth0 = s0.speed / dt;
		const float accResp0 = r0.speed / dt;
		Check(accSmooth0 > 0.5f && accSmooth0 < 3.0f && accResp0 > 0.5f && accResp0 < 2.0f,
			"Weighted and Natural ease into the first frame without a step in acceleration");

		float maxSmoothSpd = s0.speed;
		for (int i = 0; i < 65; ++i) {
			const auto out = smSmooth.Step(0.0f, 1.0f, false, false, 0.0f, 0.0f, dt, smoothCfg);
			maxSmoothSpd = std::max(maxSmoothSpd, out.speed);
		}
		Check(smSmooth.Speed() > .95f * kJogSpeedMps && maxSmoothSpd <= kJogSpeedMps + 1e-4f,
			"Weighted launch converges to jog speed with zero overshoot");

		// 2. Smooth keyboard 180-deg reversal (W -> S) bypasses inputDir slew for 0ms reversal trigger & 0 lateral drift!
		const auto rev0 = smSmooth.Step(0.0f, -1.0f, false, false, 0.0f, 0.0f, dt, smoothCfg);
		Check(rev0.inReversalPivot && std::abs(rev0.velX) < 1e-4f,
			"Smooth preset 180-deg reversal triggers on frame 0 with exact 0.000 m/s lateral drift");

		// 3. TrajectoryPredictor authoritative velocity feed: 0ms lag when unobstructed + wall-honesty bleed when pinned!
		TrajectoryPredictor tp;
		QueryFeatures q{};
		double t = 0.0;
		float capY = 0.0f;
		for (int i = 0; i < 6; ++i) {
			t += dt;
			capY += 4.25f * dt;
			tp.UpdateHistory({ .timeSec = t, .capY = capY, .moveY = 1.0f, .hasAuthVel = true, .authVelY = 4.25f }, q);
		}
		Check(Near(tp.SmoothedVelY(), 4.25f, 1e-3f),
			"TrajectoryPredictor uses authoritative SmoothMover velocity at 0ms phase lag when unobstructed");

		// Simulate wall block (capsule stops moving for 6 frames while SmoothMover hasn't bled yet):
		for (int i = 0; i < 6; ++i) {
			t += dt;
			tp.UpdateHistory({ .timeSec = t, .capY = capY, .moveY = 1.0f, .hasAuthVel = true, .authVelY = 4.25f }, q);
		}
		Check(tp.SmoothedVelY() < 2.5f,
			"TrajectoryPredictor wall-honesty guard blends down when physical capsule is pinned against a wall");
	}

	void TestBoostedSprintTurns()
	{
		using namespace OSF::Locomotion::Config;
		constexpr float dt = 1.0f / 120;
		for (const auto preset : { FeelPreset::kWeighted, FeelPreset::kNatural, FeelPreset::kSnappy }) {
			const auto cfg = FeelProfile::MakePreset(preset).mover;
			const auto factors = SmoothMover::StepExpFactors::Make(dt, cfg);
			for (float scale : { 1.35f, 1.5f, 2.25f }) {
				const float limit = cfg.sprintSpeedMps * scale;
				SmoothMover mover, rollout;
				mover.SeedVelocity(0, limit);
				rollout.SeedVelocity(0, limit);
				float heading = 0, peak = 0, minSpeed = limit, predictionError = 0;
				for (int i = 1; i <= 500; ++i) {
					const float yaw = WrapPi(i * dt * 1.5f);
					const auto v = mover.Step(0, 1, true, false, yaw, heading, dt, cfg, false, {}, scale);
					const auto p = rollout.StepPrecomputed(0, 1, true, false, yaw, heading, dt,
						&factors, cfg, false, {}, scale);
					heading = WrapPi(heading + v.yawVelRadS * dt);
					peak = std::max(peak, std::hypot(v.velX, v.velY));
					minSpeed = std::min(minSpeed, mover.Speed());
					predictionError = std::max(predictionError, std::hypot(v.velX - p.velX, v.velY - p.velY));
				}
				Check(peak <= limit + .001f, "Boosted sprint turns stay within the 2D speed limit");
				Check(minSpeed > .9f * limit, "A sustained sprint sweep keeps its stride");
				Check(predictionError < .001f, "Trajectory rollouts match capped sprint turns");
			}
			// A speed buff ends while moving. Retain the normal coast instead of
			// snapping to base sprint speed or preserving excess indefinitely.
			SmoothMover mover;
			const float boosted = cfg.sprintSpeedMps * 2.25f;
			mover.SeedVelocity(0, boosted);
			const auto first = mover.Step(0, 1, true, false, 0, 0, dt, cfg);
			Check(first.speed < boosted && first.speed > boosted - .5f, "Buff expiry preserves a smooth coast");
			for (int i = 0; i < 360; ++i)
				(void)mover.Step(0, 1, true, false, 0, 0, dt, cfg);
			Check(Near(mover.Speed(), cfg.sprintSpeedMps), "Buff expiry settles to base sprint");
		}
	}

	void TestNaturalStrideTiming()
	{
		using namespace OSF::Locomotion::Config;
		const auto feel = FeelProfile::MakePreset(FeelPreset::kNatural);
		for (int hz : { 30, 60, 120, 144 }) {
			for (bool walk : { true, false }) {
				SmoothMover mover;
				const float dt = 1.0f / hz;
				const float target = walk ? kWalkSpeedMps : kJogSpeedMps;
				auto until = [&](bool move, float fraction) {
					float time = 0;
					for (int i = 0; i < hz; ++i) {
						const float prev = mover.Speed() / target;
						const auto out = mover.Step(0, move ? 1.f : 0.f, false, move && walk, 0, 0, dt, feel.mover);
						const float v = out.speed / target;
						if (move ? v >= fraction : v <= fraction)
							return time + dt * (fraction - prev) / (v - prev);
						time += dt;
					}
					return 2.f;
				};
				for (int i = 0; i < hz; ++i) (void)mover.Step(0, 1, false, walk, 0, 0, dt, feel.mover);
				const float brake = until(false, 0.05f);
				for (int i = 0; i < hz / 4; ++i) (void)mover.Step(0, 0, false, false, 0, 0, dt, feel.mover);
				const float half = until(true, 0.50f);
				const float full = std::ceil(half / dt) * dt + until(true, 0.90f);
				std::printf("  Natural stride %d Hz walk=%d brake=%.3f half=%.3f full=%.3f\n", hz, walk, brake, half, full);
				Check(std::abs(brake - (walk ? 0.375f : 0.480f)) < 0.030f, "Natural release reaches 5% speed within the braking window");
				Check(std::abs(half - (walk ? 0.260f : 0.340f)) < 0.030f, "Natural restart eases into its first step");
				Check(std::abs(full - (walk ? 0.417f : 0.550f)) < 0.035f, "Natural restart reaches stride speed on time");
				// Press again before the last bit of braking has finished.
				const float pause = walk ? 0.25f : 0.45f;
				for (int i = 0; i < static_cast<int>(pause * hz); ++i)
					(void)mover.Step(0, 0, false, false, 0, 0, dt, feel.mover);
				const float before = mover.Speed();
				const auto resumed = mover.Step(0, 1, false, walk, 0, 0, dt, feel.mover);
				Check(before > 0 && resumed.velY >= before && mover.CapturePredictionState().launching,
					"Reapplying input keeps forward momentum without inheriting braking acceleration");
				SmoothMover prediction;
				prediction.RestorePredictionState(0, resumed.velY, mover.CapturePredictionState());
				const auto config = feel.trajectory.mover;
				const auto factors = SmoothMover::StepExpFactors::Make(dt, config);
				for (int i = 0; i < hz / 2; ++i) {
					const auto expected = mover.Step(0, 1, false, walk, 0, 0, dt, feel.mover);
					const auto predicted = prediction.StepPrecomputed(0, 1, false, walk, 0, 0, dt, &factors, config);
					Check(std::abs(expected.velY - predicted.velY) < 0.0001f, "Prediction preserves launch through an interrupted stop");
				}
				(void)mover.Step(1, 0, false, walk, 0, 0, dt, feel.mover);
				Check(!mover.CapturePredictionState().launching, "A cut cancels the straight launch ramp");
			}
		}
	}

	void TestStyleSeparation()
	{
		using namespace OSF::Locomotion::Config;
		struct Metrics
		{
			float launch = 0, turn = 0, plant = 0, travel = 0, rest = 0;
		};
		const auto compare = [](SpeedProfile speed, CustomSpeeds custom = {}) {
			for (int gait : { 0, 1, 2 }) {
				const bool walk = gait == 0, sprint = gait == 2;
				for (int hz : { 30, 60, 120, 144, 0 }) {
					const auto measure = [&](FeelPreset preset) {
						Preferences prefs{};
						prefs.options.preset = preset;
						prefs.options.speedProfile = speed;
						prefs.options.customSpeeds = custom;
						const auto profile = prefs.Resolve();
						const auto& cfg = profile.mover;
						const auto forecast = profile.trajectory.mover;
						const float target = walk ? cfg.walkSpeedMps : sprint ? cfg.sprintSpeedMps : cfg.jogSpeedMps;
						SmoothMover launch, turn, reverse, brake, prediction, predictedPivot;
						for (auto* mover : { &turn, &reverse, &brake, &prediction }) mover->SeedVelocity(0, target);
						float heading = 0, reverseHeading = 0, time = 0, lastSpeed = target;
						Metrics m;
						for (int i = 0; time < 3.f; ++i) {
							const float dt = hz ? 1.f / hz : (i % 7 == 4 ? .05f : .008f);
							time += dt;
							const auto start = launch.Step(0, 1, sprint, walk, 0, 0, dt, cfg);
							const auto cut = turn.Step(1, 0, sprint, walk, 0, heading, dt, cfg);
							predictedPivot.RestorePredictionState(reverse.VelX(), reverse.VelY(), reverse.CapturePredictionState());
							const auto expected = predictedPivot.Step(0, -1, sprint, walk, 0, reverseHeading, dt, forecast);
							const auto pivot = reverse.Step(0, -1, sprint, walk, 0, reverseHeading, dt, cfg);
							Check(Near(pivot.velY, expected.velY), "Restoring a mid-pivot prediction preserves the plant timing");
							heading += cut.yawVelRadS * dt;
							reverseHeading += pivot.yawVelRadS * dt;
							if (!m.launch && start.speed >= .9f * target) m.launch = time;
							if (!m.turn && std::atan2(cut.velX, cut.velY) >= 80.f * OSF::Locomotion::Math::kDegToRad)
								m.turn = time;
							if (!m.plant && pivot.velY <= .01f) m.plant = time;
							// The release can clear both native gait flags on the first frame.
							const auto stop = brake.Step(0, 0, false, false, 0, 0, dt, cfg);
							const auto predicted = prediction.Step(0, 0, false, false, 0, 0, dt, forecast);
							Check(stop.velY >= 0 && stop.velY <= lastSpeed && stop.velY == predicted.velY,
								"Release and predicted velocity agree through a monotonic stop");
							if (i == 0) Check(start.speed > 0 && stop.speed < target, "Launch and braking start on the first sample");
							m.travel += stop.velY * dt;
							if (!m.rest && stop.speed <= .05f * target) m.rest = time;
							lastSpeed = stop.speed;
						}
						Check(Near(launch.Speed(), target, .01f) && brake.Speed() == 0 && m.launch && m.turn && m.plant && m.rest,
							"Each style reaches the same speed and completes the cut, reversal and release");
						if (hz == 60)
							std::printf("  %s %s at %.2f m/s, %s launch %.3f cut %.3f plant %.3f stop %.3f m, %.3f s\n",
								FeelProfile::SpeedProfileName(speed), walk ? "walk" : sprint ? "sprint" : "jog", target, FeelProfile::PresetName(preset),
								m.launch, m.turn, m.plant, m.travel, m.rest);
						return m;
					};
					const auto fast = measure(FeelPreset::kSnappy);
					const auto source = measure(FeelPreset::kNatural);
					const auto heavy = measure(FeelPreset::kWeighted);
					const auto ordered = [&](float Metrics::*field) {
						return fast.*field < source.*field && source.*field < heavy.*field;
					};
					Check(ordered(&Metrics::launch), "Acceleration is quickest on Snappy and slowest on Weighted");
					Check(ordered(&Metrics::turn), "A right-angle cut redirects travel in style order");
					Check(ordered(&Metrics::rest) && ordered(&Metrics::travel), "Stopping time and distance increase together");
					Check(Near(heavy.travel / source.travel, walk ? 1.12f : sprint ? 1.18f : 1.25f),
						"Weighted adds the intended travel for the release gait");
					Check(ordered(&Metrics::plant), "A reversal brakes through progressively longer approaches");
				}
			}
		};
		for (auto speed : { SpeedProfile::kMatched, SpeedProfile::kFastSprint, SpeedProfile::kVanilla })
			compare(speed);
		compare(SpeedProfile::kCustom, { 1.90f, 2.00f, 5.75f });
		compare(SpeedProfile::kCustom, { .70f, 2.75f, 5.75f });
		compare(SpeedProfile::kCustom, { 2.50f, 5.50f, 10.0f });
		compare(SpeedProfile::kCustom, { 2.50f, 5.50f, 5.75f });
	}

	void TestSpringBrake(OSF::Locomotion::Config::FeelPreset preset, float distanceScale)
	{
		using namespace OSF::Locomotion::Config;
		using namespace OSF::Locomotion::Matching;
		const auto feel = FeelProfile::MakePreset(preset);
		for (int hz : { 30, 60, 120, 144, 0 }) {
			SmoothMover mover;
			mover.SeedVelocity(0.0f, kJogSpeedMps);
			TrajectoryPredictor predictor;
			QueryFeatures q{};
			float time = 0, pos = 0, rest = 0, speed = kJogSpeedMps;
			float firstDecel = 0, peakDecel = 0, lastDt = 0;
			const auto brake = BrakeSpring::Begin(speed, 1.0f, feel.mover.brakeSmoothingSec);
			const float stop = brake.DistanceLeft() * distanceScale;
			// A first-frame release can arrive before the mover publishes its spring.
			predictor.UpdateHistory({ .hasAuthVel = true, .authVelY = speed, .desiredPhysSpeedMps = 0,
				.simDtSec = 1.0f / 60 }, q, feel.trajectory);
			Check(Near(q.predictedStopDistM, stop), "First release prediction includes the style's momentum");
			for (int i = 0; i < 120 && speed > 0; ++i) {
				const float dt = hz ? 1.0f / hz : (i % 5 == 3 ? 0.05f : 0.008f);
				const auto out = mover.Step(0, 0, false, false, 0, 0, dt, feel.mover);
				pos += out.velY * dt;
				time += dt;
				if (!rest && stop - pos <= 0.01f) rest = time;
				Check(out.speed <= speed && out.velY >= 0, "Spring stop never surges or reverses");
				// Each speed is the average over a frame. Compare their midpoints.
				const float decel = 2.0f * (speed - out.speed) / (lastDt + dt);
				lastDt = dt;
				if (!i) firstDecel = decel;
				peakDecel = std::max(decel, peakDecel);
				speed = out.speed;
				const auto state = mover.CapturePredictionState();
				predictor.UpdateHistory({ .timeSec = time, .capY = pos, .hasAuthVel = true, .authVelY = speed,
					.desiredPhysSpeedMps = 0, .simDtSec = dt, .moverState = &state }, q, feel.trajectory);
				Check(std::abs(q.predictedStopDistM + pos - stop) < 0.001f,
					"Live spring snapshot and stop prediction agree within one millimetre");
				if (i == 2) {
					SmoothMover resumed;
					resumed.RestorePredictionState(0, speed, state);
					const auto next = resumed.Step(0, 1, false, false, 0, 0, dt, feel.mover);
					Check(!resumed.CapturePredictionState().brake.tau && next.velY > 0, "Reapplying input cancels braking");
					resumed.RestorePredictionState(0, speed, state);
					resumed.SyncFromActual(0, pos, 0, 0);
					Check(!resumed.CapturePredictionState().brake.tau && resumed.Speed() == 0, "Yield clears the spring");
				}
			}
			std::printf("  %s spring brake ", FeelProfile::PresetName(preset));
			if (hz) std::printf("%d Hz", hz);
			else std::printf("uneven frames");
			std::printf(": %.3f m, %.0f ms to 1 cm, decel %.2f to %.2f m/s^2\n",
				pos, 1000 * rest, firstDecel, peakDecel);
			Check(speed == 0 && Near(pos, stop) && rest >= 0.44f * distanceScale && rest < 0.52f * distanceScale,
				"Spring reaches rest on time without a frame-rate-dependent coast");
			Check(firstDecel < 0.5f * peakDecel && peakDecel <= 15.1f, "Spring eases into braking");
		}
	}

	void TestNaturalTightStopsDynamicSpeedAndGamepadWalk()
	{
		using namespace OSF::Locomotion::Config;
		using namespace OSF::Locomotion::Matching;
		constexpr float dt = 1.0f / 60.0f;

		const auto respProf = FeelProfile::MakePreset(FeelPreset::kNatural);
		const auto smoothProf = FeelProfile::MakePreset(FeelPreset::kWeighted);

		// Check spring vs root-motion vs weighted braking from mocap jog speed.
		// Explicit root motion still owns its own stop.
		SmoothMover smResp, smSmooth, smRespRm;
		smResp.SyncFromActual(0.0f, 0.0f, 0.0f, kJogSpeedMps);
		smSmooth.SyncFromActual(0.0f, 0.0f, 0.0f, kJogSpeedMps);
		smRespRm.SyncFromActual(0.0f, 0.0f, 0.0f, kJogSpeedMps);
		float distResp = 0.0f, distSmooth = 0.0f, distRespRm = 0.0f;
		for (int i = 0; i < 45; ++i) {
			const auto oR = smResp.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, respProf.mover);
			const auto oS = smSmooth.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, smoothProf.mover);
			// Simulate Run_Stop_F flat early prefix + decay (3.83 -> 0 over 0.48s)
			const float clipSpd = std::max(0.0f, kJogSpeedMps * (1.0f - static_cast<float>(i) / 28.0f));
			const RootMotionDrive rmStop{ RootMotionMode::kStop, clipSpd, false, 0.0f, false };
			const auto oRm = smRespRm.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, respProf.mover, false, rmStop);
			distResp += oR.speed * dt;
			distSmooth += oS.speed * dt;
			distRespRm += oRm.speed * dt;
		}
		std::printf("  Stop distance (%.2f m/s jog): Natural=%.2fm (RM=%.2fm) vs Smooth=%.2fm\n",
			kJogSpeedMps, distResp, distRespRm, distSmooth);
		Check(distResp >= 0.92f && distResp <= 1.02f && distResp < distSmooth,
			"Spring braking from mocap jog speed carries momentum through the braking stride");
		Check(distRespRm >= 0.40f && distRespRm <= 0.65f,
			"Natural root-motion-coupled jog stop stays tight (< 0.65 m)");
		Check(Near(distSmooth, 1.25f * distResp),
			"Weighted carries a quarter more travel from steady jog");
		Check(respProf.stopDebounceSec == smoothProf.stopDebounceSec,
			"Weighted gains distance through the braking stride without extra release delay");

		// 2. SpeedMult normalization covers Starfield 100%-based values, Amp buffs, debuffs, freeze, and 1.0-based mods.
		Check(Near(NormalizeSpeedMult(100.0f, 100.0f), 1.0f, 1e-4f), "SpeedMult 100 -> 1.0x");
		Check(Near(NormalizeSpeedMult(135.0f, 100.0f), 1.35f, 1e-4f), "SpeedMult 135 (Amp) -> 1.35x");
		Check(Near(NormalizeSpeedMult(50.0f, 100.0f), 0.50f, 1e-4f), "SpeedMult 50 (slowed) -> 0.50x");
		Check(Near(NormalizeSpeedMult(0.0f, 100.0f), 0.0f, 1e-4f), "SpeedMult 0 (frozen) -> 0.0x");
		Check(Near(NormalizeSpeedMult(1.25f, 1.0f), 1.25f, 1e-4f), "1.0-based SpeedMult 1.25 -> 1.25x");

		// 3. Gamepad analog walk plateau + hysteresis (ZERO double-scaling & ZERO gait cliff!)
		GaitSpeedResolver gr;
		const auto halfTilt = gr.Resolve({
			.inputMag = 0.50f, .usingGamepadStick = true, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 2.10f, .speedScale = 1.0f
		});
		Check(halfTilt.walkMode && Near(halfTilt.targetSpeedMps, 0.829f * kWalkSpeedMps, 0.01f),
			"Half stick stays in walk and applies the analog curve once");

		const auto highWalk = gr.Resolve({
			.inputMag = 0.68f, .usingGamepadStick = true, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 3.10f, .speedScale = 1.0f
		});
		Check(highWalk.walkMode && Near(highWalk.targetSpeedMps, kWalkSpeedMps + (kJogSpeedMps - kWalkSpeedMps) * (3.0f / 35.0f)),
			"Gamepad 68% stick stays inside Walk gait hysteresis while ramping speed smoothly toward jog");

		const auto enterJog = gr.Resolve({
			.inputMag = 0.74f, .usingGamepadStick = true, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 3.50f, .speedScale = 1.0f
		});
		Check(!enterJog.walkMode && Near(enterJog.targetSpeedMps, kWalkSpeedMps + (kJogSpeedMps - kWalkSpeedMps) * (9.0f / 35.0f)),
			"Gamepad 74% stick enters Jog smoothly with zero step cliff across 0.72 latch");

		// Once it has settled, Starfield's own speed leaps at about 56% tilt. Ours must not, then or while Starfield's builds up.
		for (bool settled : { false, true }) {
			GaitSpeedResolver sweep;
			const auto speedAt = [&](int percent) {
				const float tilt = static_cast<float>(percent) * 0.01f;
				return sweep.Resolve({ .inputMag = tilt, .usingGamepadStick = true,
					.vanillaOutSpeed = StarfieldStickSpeed(tilt, settled) }).targetSpeedMps;
			};
			constexpr float kSteepest = (kJogSpeedMps - kWalkSpeedMps) / 35;
			float previous = speedAt(9);
			for (int percent = 10; percent <= 100; ++percent) {
				const float speed = speedAt(percent);
				Check(speed > previous && speed - previous <= kSteepest + 1e-4f, "Pushing the stick further speeds up without a dip or a jump");
				previous = speed;
			}
			Check(Near(previous, kJogSpeedMps), "A full push of the stick jogs");
			for (int percent = 99; percent >= 9; --percent) {
				const float speed = speedAt(percent);
				Check(speed < previous && previous - speed <= kSteepest + 1e-4f, "Easing off the stick slows down without a bump or a jump");
				previous = speed;
			}
			Check(Near(previous, .3614f * kWalkSpeedMps), "A slight push of the stick creeps through tight interiors");
		}

		// Dip back to 0.64 -> hysteresis holds Jog without flickering back to Walk!
		const auto hystHold = gr.Resolve({
			.inputMag = 0.64f, .usingGamepadStick = true, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 2.60f, .speedScale = 1.0f
		});
		Check(!hystHold.walkMode, "Gamepad hysteresis holds Jog at 64% stick (no walk/jog flicker)");

		// Drop below 0.58 -> returns cleanly to Walk!
		const auto backToWalk = gr.Resolve({
			.inputMag = 0.55f, .usingGamepadStick = true, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 2.20f, .speedScale = 1.0f
		});
		Check(backToWalk.walkMode, "Gamepad drops cleanly back to Walk below 58% stick");

		// Over-encumbered gamepad full stick (vanillaOutSpeed capped to ~1.5 m/s) stays Walk!
		const auto encumberedPad = gr.Resolve({
			.inputMag = 1.0f, .usingGamepadStick = true, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 1.55f, .speedScale = 1.0f
		});
		Check(encumberedPad.walkMode && Near(encumberedPad.targetSpeedMps, kWalkSpeedMps, 0.05f),
			"Over-encumbered full stick honors Starfield walk cap cleanly");

		// Starfield walks on a light push anyway, so a forced walk may only show once the stick asks for more than a walk.
		for (float scale : { 0.5f, 1.0f, 1.35f }) {
			for (bool sneaking : { false, true }) {
				GaitSpeedResolver free;
				const float fullWalk = (sneaking ? GaitSpeedResolver::Input{}.crouchWalkSpeedMps : kWalkSpeedMps) * scale;
				for (int i = 9; i <= 100; ++i) {
					const float mag = i * 0.01f;
					const auto walk = gr.Resolve({ .inputMag = mag, .usingGamepadStick = true, .sneaking = sneaking,
						.vanillaOutSpeed = 1.09f * scale * mag, .speedScale = scale });
					const auto unforced = free.Resolve({ .inputMag = mag, .usingGamepadStick = true, .sneaking = sneaking,
						.vanillaOutSpeed = 5.0f * scale * mag, .speedScale = scale });
					Check(walk.walkMode && walk.walking && !unforced.walking &&
					      Near(walk.targetSpeedMps, std::min(unforced.targetSpeedMps, fullWalk)),
						"A forced walk follows the stick like any other and stops at a full walk");
				}
			}
		}
		const auto smallLock = gr.Resolve({ .inputMag = 0.10f, .usingGamepadStick = true, .vanillaOutSpeed = 0.0f });
		const auto released = gr.Resolve({});
		Check(smallLock.movementLocked && smallLock.SpeedOverride() == 0.0f && released.SpeedOverride() < 0.0f,
			"Low stick input respects the engine lock and release leaves braking to SmoothMover");
		auto stopStep = [&](float rootSpeed, float overrideSpeed) {
			SmoothMover mover;
			mover.SeedVelocity(0.0f, 1.5f);
			return mover.Step(0, 0, false, false, 0, 0, 1.0f / 60, {}, false,
				{ RootMotionMode::kStop, rootSpeed, false }, 1.0f, overrideSpeed).speed;
		};
		Check(stopStep(0, released.SpeedOverride()) < stopStep(1.5f, released.SpeedOverride()) &&
		      Near(stopStep(0, smallLock.SpeedOverride()), stopStep(1.5f, smallLock.SpeedOverride())),
			"Micro-step braking follows root speed only on unlocked release");

		// 4. Keyboard dynamic SpeedMult scaling: Amp (+35%) & slowed (50%) classify walk vs jog accurately
		//    and SmoothMover + TrajectoryPredictor + MotionMatcher stay in Run gait (never false Sprint_Stop!).
		const auto ampJogKb = gr.Resolve({
			.inputMag = 1.0f, .usingGamepadStick = false, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 6.50f, .speedScale = 1.35f
		});
		Check(!ampJogKb.walkMode && Near(ampJogKb.targetSpeedMps, kJogSpeedMps * 1.35f, 0.02f),
			"Amp (+35%) scales jog speed exactly once");

		const auto slowedJogKb = gr.Resolve({
			.inputMag = 1.0f, .usingGamepadStick = false, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 2.25f, .speedScale = 0.50f
		});
		Check(!slowedJogKb.walkMode && Near(slowedJogKb.targetSpeedMps, kJogSpeedMps * 0.50f, 0.02f),
			"Slowed (50% SpeedMult) keyboard jog is NOT misclassified as walk or double-slowed");

		const auto lockedMove = gr.Resolve({
			.inputMag = 1.0f, .usingGamepadStick = false, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 0.0f, .speedScale = 1.0f
		});
		Check(lockedMove.movementLocked && Near(lockedMove.targetSpeedMps, 0.0f, 1e-4f),
			"Explicit vanillaOutSpeed==0 movement lock zeroes target speed cleanly");

		// Verify boosted jog speed and prediction in clip space.
		SmoothMover smAmp;
		TrajectoryPredictor tpAmp;
		QueryFeatures qAmp{};
		float yAmp = 0.0f;
		double tAmp = 0.0;
		for (int i = 0; i < 120; ++i) {
			const auto out = smAmp.Step(0.0f, 1.0f, false, false, 0.0f, 0.0f, dt, respProf.mover, false, {}, 1.35f, ampJogKb.targetSpeedMps);
			tAmp += dt;
			yAmp += out.velY * dt;
			tpAmp.UpdateHistory({ .timeSec = tAmp, .capY = yAmp, .moveY = 1.0f, .hasAuthVel = true, .authVelX = out.velX,
				.authVelY = out.velY, .speedScale = 1.35f,
				.desiredPhysSpeedMps = ampJogKb.targetSpeedMps }, qAmp, respProf.trajectory);
		}
		Check(Near(smAmp.Speed(), ampJogKb.targetSpeedMps, 0.01f),
			"SmoothMover reaches the boosted jog speed under Amp (+35% SpeedMult)");
		Check(Near(qAmp.speedScale, 1.35f, 1e-3f) && qAmp.smoothedSpeedXY > 3.55f && qAmp.smoothedSpeedXY < 3.90f,
			"TrajectoryPredictor keeps Amp jog in exact Run mocap space (~3.75 m/s) at boosted speed");

		// A boosted full-speed jog must still enter a run stop.
		ClipEntry runStopClip{};
		runStopClip.isStop = true;
		runStopClip.gait = ClipGait::kRunStop;
		ClipEntry sprintStopClip{};
		sprintStopClip.isStop = true;
		sprintStopClip.gait = ClipGait::kSprint;
		QueryFeatures qAmpStop{};
		qAmpStop.actualSpeedXY = smAmp.Speed();
		qAmpStop.speedScale = 1.35f;
		qAmpStop.desiredSpeedXY = 0.0f;
		qAmpStop.isMoving = false;
		const auto qAmpStopCtx = MotionMatcher::QueryEvalContext::Build(qAmpStop);
		Check(MotionMatcher::IsClipAllowedForQueryCtx(runStopClip, qAmpStop, qAmpStopCtx, false, 0),
			"Amp jog release at 1.35x selects Run_Stop_F");
		Check(!MotionMatcher::IsClipAllowedForQueryCtx(sprintStopClip, qAmpStop, qAmpStopCtx, false, 0),
			"Amp jog release at 1.35x does NOT falsely trigger Sprint_Stop_F");

		// 5. Camera-facing holstered policy (360 movement off):
		Check(ResolveHolsteredMotionPolicy(true, true) == HolsteredMotionPolicy::kFree360FullBody,
			"Holstered 360 active uses Free360 full-body bank");
		Check(ResolveHolsteredMotionPolicy(false, true) == HolsteredMotionPolicy::kCameraStrafeFullBody,
			"360 movement off uses full-body 8-way camera strafe bank (no forward-only backpedal)");
		Check(ResolveHolsteredMotionPolicy(false, false) == HolsteredMotionPolicy::kYield,
			"360 movement off without a strafe bank yields cleanly to vanilla");
	}

	void TestControlMapBindingsAndGamepadSeparation()
	{
		using namespace OSF::Locomotion::Input;

		// 1. Starfield defaults separate Gamepad Jump (Y=0x8000) from Activate (A=0x1000) — never conflated!
		const auto defs = ActionBindingTable::MakeDefaults();
		Check(defs.MatchButton(BindingDevice::kGamepad, 0x8000u) == ActionBit(Action::kJump),
			"Default gamepad Y (0x8000) triggers ONLY Jump (never Activate)");
		Check(defs.MatchButton(BindingDevice::kGamepad, 0x1000u) == ActionBit(Action::kActivate),
			"Default gamepad A (0x1000) triggers ONLY Activate (never Jump)");

		// 2. Remapped ESDF keyboard, mouse-bound Sprint, swapped gamepad Jump/Activate, and explicitly unbound Draw.
		ActionBindingTable remapped{};
		remapped.RegisterControlMapRecord(BindingDevice::kKeyboard, "Forward", 0x45u);       // E
		remapped.RegisterControlMapRecord(BindingDevice::kKeyboard, "Back", 0x44u);          // D
		remapped.RegisterControlMapRecord(BindingDevice::kKeyboard, "StrafeLeft", 0x53u);    // S
		remapped.RegisterControlMapRecord(BindingDevice::kKeyboard, "StrafeRight", 0x46u);   // F
		remapped.RegisterControlMapRecord(BindingDevice::kKeyboard, "Activate", 0x52u);      // R
		remapped.RegisterControlMapRecord(BindingDevice::kKeyboard, "WeaponReadyReload", 0xFFu, true); // explicitly cleared
		remapped.RegisterControlMapRecord(BindingDevice::kMouse, "Sprint", 3u);              // Mouse X1
		remapped.RegisterControlMapRecord(BindingDevice::kGamepad, "Jump", 0x1000u);         // swapped to A
		remapped.RegisterControlMapRecord(BindingDevice::kGamepad, "Activate", 0x8000u);     // swapped to Y
		remapped.FinalizeWithDefaults(defs);

		Check(remapped.MatchButton(BindingDevice::kKeyboard, 0x45u) == ActionBit(Action::kForward),
			"ESDF remap: E triggers Forward (not Activate)");
		Check(remapped.MatchButton(BindingDevice::kKeyboard, 0x57u) == 0u,
			"ESDF remap: old W binding no longer triggers Forward");
		Check(remapped.MatchButton(BindingDevice::kKeyboard, 0x52u) == ActionBit(Action::kActivate),
			"ESDF remap: R triggers Activate and cleared WeaponReadyReload does not fall back");
		Check(remapped.MatchButton(BindingDevice::kMouse, 3u) == ActionBit(Action::kSprint),
			"Mouse button bound to Sprint resolves cleanly");
		Check(remapped.MatchButton(BindingDevice::kGamepad, 0x1000u) == ActionBit(Action::kJump),
			"Swapped gamepad Jump=A triggers ONLY Jump");
		Check(remapped.MatchButton(BindingDevice::kGamepad, 0x8000u) == ActionBit(Action::kActivate),
			"Swapped gamepad Activate=Y triggers ONLY Activate");
		Check(remapped.MatchButton(BindingDevice::kKeyboard, 0x99u, "Jump") == ActionBit(Action::kJump),
			"Starfield strUserEvent takes precedence over raw keyCode");

		Check(remapped.MatchButton(BindingDevice::kKeyboard, 0x45u, "WeaponReadyReload") == ActionBit(Action::kDraw),
			"Mixed-case translated draw action wins over the raw key");
		Check(remapped.MatchButton(BindingDevice::kKeyboard, 0x45u, "WeaponReadyReloadExtra") == ActionBit(Action::kForward),
			"Long unknown event names fall back to the mapped key without truncation");

		// 3. HeldActionTracker: holding both primary & alternate crouch keys and releasing one keeps Sneak held,
		//    and releasing a key after a remap still clears it cleanly without sticking!
		HeldActionTracker tracker;
		Check(tracker.Update(BindingDevice::kKeyboard, 0x45u, ActionBit(Action::kForward), true),
			"Pressing Forward reports movement change");
		Check(tracker.IsHeld(Action::kForward), "Forward held");
		(void)tracker.Update(BindingDevice::kKeyboard, 0xA2u, ActionBit(Action::kSneak), true);
		(void)tracker.Update(BindingDevice::kKeyboard, 0x43u, ActionBit(Action::kSneak), true);
		(void)tracker.Update(BindingDevice::kKeyboard, 0xA2u, ActionBit(Action::kSneak), false);
		Check(tracker.IsHeld(Action::kSneak), "Releasing LCtrl while C still held keeps Sneak active");
		const auto snapshot = tracker.ReadHeldActions(remapped);
		Check(snapshot.buttons.y == 1 && snapshot.IsHeld(Action::kForward) && snapshot.IsHeld(Action::kSneak) &&
			!snapshot.IsHeld(Action::kJump), "One input sample contains movement and all held actions");
		(void)tracker.Update(BindingDevice::kKeyboard, 0x43u, 0u, false); // simulate key-up after unbind
		Check(!tracker.IsHeld(Action::kSneak), "Releasing key after remap/unbind clears Sneak without sticking");
		tracker.Clear();
		const auto cleared = tracker.ReadHeldActions(remapped);
		Check(!cleared.mask && !cleared.buttons.ReleaseId() && snapshot.IsHeld(Action::kSneak),
			"Clearing held input leaves earlier samples intact");
	}

	void TestAutoMove()
	{
		using namespace OSF::Locomotion::Input;
		const auto near = [](const MoveInput& input, float x, float y) { return Near(input.x, x) && Near(input.y, y); };
		constexpr float diagonal = 0.70710678f;

		Check(near(ResolveMoveInput({ .x = -1, .y = 1 }, 0.0f, 0.0f, false), -diagonal, diagonal), "Diagonal keys keep unit length");
		Check(near(ResolveMoveInput({ .y = -1 }, 0.9f, 0.9f, false), 0.0f, -1.0f), "Keys win over the stick");
		const auto stick = ResolveMoveInput({}, 0.3f, 0.4f, false);
		Check(near(stick, 0.3f, 0.4f) && stick.usingStick, "A partial stick keeps its travel");
		const auto drift = ResolveMoveInput({}, 0.03f, 0.04f, false);
		Check(near(drift, 0.0f, 0.0f) && !drift.usingStick, "Stick drift is not stick input");

		const auto hands = ResolveMoveInput({}, 0.0f, 0.0f, true);
		Check(near(hands, 0.0f, 1.0f) && !hands.usingStick, "Auto-move holds forward with nothing pressed");
		Check(near(ResolveMoveInput({ .x = -1 }, 0.0f, 0.0f, true), -diagonal, diagonal), "Auto-move steers with a sideways key");
		const auto steered = ResolveMoveInput({}, 0.5f, -0.2f, true);
		Check(steered.usingStick && Near(steered.x / steered.y, 0.5f) && Near(std::hypot(steered.x, steered.y), 1.0f),
			"Auto-move steers with the stick and stays at full forward");
		const auto drifting = ResolveMoveInput({}, 0.07f, -0.03f, true);
		Check(near(drifting, 0.0f, 1.0f) && !drifting.usingStick, "Stick drift does not steer auto-move");

		// Run the third-person chain on Starfield's jog and toggled walk speeds.
		constexpr float dt = 1.0f / 60.0f;
		constexpr float cameraYaw = 0.6f;
		for (const float nativeSpeed : { kVanillaJogSpeedMps, kVanillaWalkSpeedMps }) {
			const bool walk = nativeSpeed == kVanillaWalkSpeedMps;
			GaitSpeedResolver gait;
			SmoothMover mover;
			SmoothMover::StepOutput out{};
			float heading = cameraYaw;
			const auto run = [&](bool autoMove, float native, int frames) {
				for (int i = 0; i < frames; ++i) {
					const auto input = ResolveMoveInput({}, 0.0f, 0.0f, autoMove);
					const auto speed = gait.Resolve({ .inputMag = std::hypot(input.x, input.y),
						.usingGamepadStick = input.usingStick, .vanillaOutSpeed = native });
					out = mover.Step(input.x, input.y, speed.sprinting, speed.walkMode, cameraYaw, heading, dt, {}, false, {},
						speed.effectiveSpeedScale, speed.SpeedOverride());
					heading = Wrap2Pi(heading + out.yawVelRadS * dt);
				}
			};
			run(true, nativeSpeed, 180);
			const float target = walk ? kWalkSpeedMps : kJogSpeedMps;
			Check(Near(out.speed, target, 0.05f), "Auto-move reaches the normal walk and jog speeds");
			Check(std::abs(WrapPi(std::atan2(out.velX, out.velY) - cameraYaw)) < 0.02f, "Auto-move travels where the camera faces");
			run(false, 0.0f, 1);
			Check(out.speed > 0.5f * target && out.speed < target, "Ending auto-move brakes instead of freezing");
			run(false, 0.0f, 180);
			Check(out.speed == 0.0f, "Ending auto-move comes to a stop");
			run(true, 0.0f, 30);
			Check(out.speed == 0.0f, "Auto-move cannot override a Starfield movement lock");
		}
	}

	void TestSignedArmCarriageAndAntiClipFloor()
	{
		using namespace OSF::Locomotion::Animation;
		using namespace OSF::Locomotion::Matching;

		// Build a minimal 10-joint chest/clavicle/biceps/forearm/wrist hierarchy in actor-space identity bind.
		// 0=COM, 1=Chest, 2=L_Clav, 3=L_Bi, 4=L_Fa, 5=L_Wr, 6=R_Clav, 7=R_Bi, 8=R_Fa, 9=R_Wr
		ArmClearanceChainIndices chain{};
		chain.com = 0;
		chain.spine = { 1, -1, -1, -1 };
		chain.lClavicle = 2; chain.lBiceps = 3; chain.lForearm = 4; chain.lWrist = 5;
		chain.rClavicle = 6; chain.rBiceps = 7; chain.rForearm = 8; chain.rWrist = 9;

		auto makePose = [](float baseAbductDeg, float elbowFlexDeg = 20.0f) {
			std::vector<InertialPoseJoint> pose(10);
			const float rad = baseAbductDeg * (OSF::Locomotion::Math::kPi / 180.0f);
			const float flex = elbowFlexDeg * (OSF::Locomotion::Math::kPi / 180.0f);
			// Forearm local vector points downward and outward at baseAbductDeg from -Z.
			pose[4].pos[0] = -std::sin(rad) * 0.30f; pose[4].pos[1] = 0.0f; pose[4].pos[2] = -std::cos(rad) * 0.30f;
			pose[8].pos[0] = +std::sin(rad) * 0.30f; pose[8].pos[1] = 0.0f; pose[8].pos[2] = -std::cos(rad) * 0.30f;
			// Wrist vector bends forward (+Y) by elbowFlexDeg from the upper-arm direction.
			pose[5].pos[0] = -std::sin(rad) * std::cos(flex) * 0.25f;
			pose[5].pos[1] = std::sin(flex) * 0.25f;
			pose[5].pos[2] = -std::cos(rad) * std::cos(flex) * 0.25f;
			pose[9].pos[0] = +std::sin(rad) * std::cos(flex) * 0.25f;
			pose[9].pos[1] = std::sin(flex) * 0.25f;
			pose[9].pos[2] = -std::cos(rad) * std::cos(flex) * 0.25f;
			return pose;
		};

		auto measureRightAbductDeg = [](const std::vector<InertialPoseJoint>& p) {
			float clavW[4], biW[4], u[3];
			OSF::Locomotion::Math::QuatMul(p[1].rot, p[6].rot, clavW);
			OSF::Locomotion::Math::QuatMul(clavW, p[7].rot, biW);
			OSF::Locomotion::Math::QuatRotVec(biW, p[8].pos, u);
			return std::atan2(u[0], -u[2]) * (180.0f / OSF::Locomotion::Math::kPi);
		};

		// 1. Narrow hanging arm (6 deg, civilian, 0 deg user) stays below splay knee (untouched).
		{
			auto p = makePose(6.0f);
			ArmClearanceController ctrl;
			ArmClearanceController::Config cfg{};
			cfg.userAbductDeg = 0.0f;
			ctrl.UpdateAndApply(p, chain, false, 1.0f / 60.0f, cfg);
			Check(Near(measureRightAbductDeg(p), 6.0f, 0.05f), "ArmCarriage narrow 6 deg civilian stays untouched");
		}
		// 2. Wide splayed hanging walk arm (24 deg, civilian) compresses to about the spread of Starfield's own walk.
		{
			auto p = makePose(24.0f, 25.0f);
			ArmClearanceController ctrl;
			ArmClearanceController::Config cfg{};
			cfg.userAbductDeg = 0.0f;
			ctrl.UpdateAndApply(p, chain, false, 1.0f / 60.0f, cfg);
			const float deg = measureRightAbductDeg(p);
			Check(deg > 18.0f && deg < 20.0f, "Wide 24 deg hanging walk arm tucks naturally inward (~19 deg)");
		}
		// The external pose is already displayed. A full clearance correction
		// on the very first sample caused a one-frame upper arm jump.
		for (const int hz : { 30, 60, 120, 144 }) {
			ArmClearanceController ctrl;
			ArmClearanceController::Config cfg{};
			cfg.userAbductDeg = -3.0f;
			const float dt = 1.0f / hz;
			auto target = makePose(32.0f);
			ctrl.UpdateAndApply(target, chain, true, dt, cfg);
			const float goal = measureRightAbductDeg(target);
			ctrl.BeginHandback(0.2f);
			float last = 32.0f;
			for (int i = 0; i <= hz / 4; ++i) {
				auto p = makePose(32.0f);
				ctrl.UpdateAndApply(p, chain, true, dt, cfg);
				const float current = measureRightAbductDeg(p);
				if (i == 0) Check(current > 31.0f, "External entry preserves the departing upper arm");
				Check(current <= last + 0.001f && current >= goal - 0.001f, "Arm handback converges without overshoot");
				last = current;
			}
			Check(goal < 25.0f && Near(last, goal, 0.01f), "Suit clearance returns after handback");
			ctrl.BeginHandback(0.2f);
			ctrl.Reset();
			auto p = makePose(32.0f);
			ctrl.UpdateAndApply(p, chain, true, dt, cfg);
			Check(Near(measureRightAbductDeg(p), goal, 0.01f), "No delayed adjustment after reset");
		}
		// 3. Narrow user offset (-5 deg, civilian) pulls arms further inward cleanly (~7 deg from 12 deg).
		{
			auto p = makePose(12.0f);
			ArmClearanceController ctrl;
			ArmClearanceController::Config cfg{};
			cfg.userAbductDeg = -5.0f;
			ctrl.UpdateAndApply(p, chain, false, 1.0f / 60.0f, cfg);
			const float deg = measureRightAbductDeg(p);
			Check(deg > 6.5f && deg < 7.5f, "ArmCarriage -5 deg tucks hanging arms closer cleanly");
		}
		// 4. Anti-clipping floors: civilian clamps >= 3.5 deg, spacesuit clamps >= 13.5 deg (clears hip pouches).
		{
			auto pCloth = makePose(5.0f);
			ArmClearanceController ctrlC;
			ArmClearanceController::Config cfgC{};
			cfgC.userAbductDeg = -6.0f;
			ctrlC.UpdateAndApply(pCloth, chain, false, 1.0f / 60.0f, cfgC);
			const float degC = measureRightAbductDeg(pCloth);
			Check(degC >= 3.4f && degC <= 3.7f, "ArmCarriage clothing anti-clipping floor stops inward tuck at >= 3.5 deg");

			auto pSuit = makePose(10.0f);
			ArmClearanceController ctrlS;
			ArmClearanceController::Config cfgS{};
			cfgS.userAbductDeg = -6.0f;
			ctrlS.UpdateAndApply(pSuit, chain, true, 1.0f / 60.0f, cfgS);
			const float degS = measureRightAbductDeg(pSuit);
			Check(degS >= 14.4f && degS <= 14.7f, "ArmCarriage spacesuit anti-clipping floor protects hip pouches at >= 14.5 deg");
		}
		// 5. Wide (+4 deg) stacks smoothly with spacesuit clearance on narrow pose (10 deg -> ~19.6 deg).
		{
			auto p = makePose(10.0f);
			ArmClearanceController ctrl;
			ArmClearanceController::Config cfg{};
			cfg.userAbductDeg = 4.0f;
			ctrl.UpdateAndApply(p, chain, true, 1.0f / 60.0f, cfg);
			const float deg = measureRightAbductDeg(p);
			Check(deg > 18.5f && deg < 21.0f, "ArmCarriage +4 deg widens spacesuit arm carriage smoothly");
		}
		// 6. Athletic bent-elbow Run/Sprint arm (26 deg abduct, 90 deg elbow flex) stays 100% untouched by default!
		{
			auto p = makePose(26.0f, 90.0f);
			ArmClearanceController ctrl;
			ArmClearanceController::Config cfg{};
			cfg.userAbductDeg = 0.0f;
			ctrl.UpdateAndApply(p, chain, true, 1.0f / 60.0f, cfg);
			Check(Near(measureRightAbductDeg(p), 26.0f, 0.05f),
				"Bent-elbow Run/Sprint arm (90 deg flex) bypasses hanging-arm splay tuck & spacesuit flare");
		}
		// 7. Female clothing athletic carriage tucks flared Run/Sprint arms smoothly, stays silent below knee
		//    (preventing double-tucking with female animation packs), and yields completely in spacesuits.
		{
			const auto femCfg = ArmClearanceController::Config::Female();

			// 7a. Flared male-source run arm (26 deg abduct, 90 deg elbow flex, 3.8 m/s) in clothing tucks inward.
			auto pFlared = makePose(26.0f, 90.0f);
			ArmClearanceController ctrlFlared;
			ctrlFlared.UpdateAndApply(pFlared, chain, false, 1.0f / 60.0f, femCfg, 3.8f);
			const float flaredDeg = measureRightAbductDeg(pFlared);
			Check(flaredDeg > 22.5f && flaredDeg < 25.0f,
				"Female clothing athletic carriage tucks flared 26 deg run arm smoothly (~24 deg)");

			// 7b. Already-narrow female-pack run arm (18 deg <= 20 deg knee) stays completely untouched.
			auto pNarrow = makePose(18.0f, 90.0f);
			ArmClearanceController ctrlNarrow;
			ctrlNarrow.UpdateAndApply(pNarrow, chain, false, 1.0f / 60.0f, femCfg, 3.8f);
			Check(Near(measureRightAbductDeg(pNarrow), 18.0f, 0.05f),
				"Female clothing athletic carriage avoids double-tucking already-tucked female packs");

			// 7c. Spacesuit wearing disables athletic inward tuck so bulky suit clearance stays intact.
			auto pSuit = makePose(26.0f, 90.0f);
			ArmClearanceController ctrlSuit;
			ctrlSuit.UpdateAndApply(pSuit, chain, true, 1.0f / 60.0f, femCfg, 3.8f);
			Check(Near(measureRightAbductDeg(pSuit), 26.0f, 0.05f),
				"Female athletic inward tuck disables completely when wearing a spacesuit");

			// 7d. Idle arms of either set keep clear of the hips in clothing.
			for (const auto& cfg : { ArmClearanceController::Config{}, femCfg }) {
				for (const auto& [spread, least] : { std::pair{ 14.7f, 14.6f }, { 21.3f, 17.5f } }) {
					auto pIdle = makePose(spread);
					ArmClearanceController ctrlIdle;
					ctrlIdle.UpdateAndApply(pIdle, chain, false, 1.0f / 60.0f, cfg);
					Check(measureRightAbductDeg(pIdle) > least, "Idle arms keep clear of the hips in clothing");
				}
			}
		}
		// 7e. Standing with the right shoulder lower, both arms hang alike. The chest's tilt must not press the right hand
		//     into the hip, in clothing or in a spacesuit. A walk keeps measuring from the chest.
		{
			constexpr float tilt = 5.0f, hang = 22.0f;
			auto tilted = makePose(hang + tilt);
			const auto leftArm = makePose(hang - tilt);
			std::copy_n(leftArm.begin() + 2, 4, tilted.begin() + 2);
			constexpr float forward[3]{ 0.0f, 1.0f, 0.0f };
			OSF::Locomotion::Math::QuatAxisAngle(forward, tilt * (OSF::Locomotion::Math::kPi / 180.0f), tilted[1].rot);
			const auto spreadDeg = [](const std::vector<InertialPoseJoint>& p, std::size_t clavicle) {
				float clavW[4], biW[4], u[3];
				OSF::Locomotion::Math::QuatMul(p[1].rot, p[clavicle].rot, clavW);
				OSF::Locomotion::Math::QuatMul(clavW, p[clavicle + 1].rot, biW);
				OSF::Locomotion::Math::QuatRotVec(biW, p[clavicle + 2].pos, u);
				return std::atan2(std::abs(u[0]), -u[2]) * (180.0f / OSF::Locomotion::Math::kPi);
			};
			Check(Near(spreadDeg(tilted, 2), hang, 0.05f) && Near(spreadDeg(tilted, 6), hang, 0.05f), "Tilted fixture hangs both arms alike");
			for (const bool suit : { false, true }) {
				auto level = makePose(hang), standing = tilted, walking = tilted;
				ArmClearanceController onLevel, onStanding, onWalking;
				onLevel.UpdateAndApply(level, chain, suit, 1.0f / 60.0f);
				onStanding.UpdateAndApply(standing, chain, suit, 1.0f / 60.0f);
				onWalking.UpdateAndApply(walking, chain, suit, 1.0f / 60.0f, {}, 1.4f);
				Check(Near(spreadDeg(standing, 2), spreadDeg(level, 2), 0.1f) && Near(spreadDeg(standing, 6), spreadDeg(level, 6), 0.1f),
					"A lower shoulder at rest leaves both hands the same room at the hips");
				Check(spreadDeg(walking, 6) < spreadDeg(standing, 6) - 2.0f, "A walk still measures the arms from the chest");
			}
		}
		// 8. Heavy bodies in clothing get spacesuit-like room. Average bodies and spacesuits stay as they were.
		{
			auto settle = [&](float abductDeg, float flexDeg, bool suit, ArmClearanceController::Config cfg, float bulk, float speed = 0.0f) {
				cfg.bodyBulk = bulk;
				auto p = makePose(abductDeg, flexDeg);
				ArmClearanceController ctrl;
				ctrl.UpdateAndApply(p, chain, suit, 1.0f / 60.0f, cfg, speed);
				return measureRightAbductDeg(p);
			};
			const ArmClearanceController::Config male{};
			const auto female = ArmClearanceController::Config::Female();
			for (const auto& cfg : { male, female }) {
				const float average = settle(15.4f, 20.0f, false, cfg, 0.0f);
				const float half = settle(15.4f, 20.0f, false, cfg, 0.5f);
				const float heavy = settle(15.4f, 20.0f, false, cfg, 1.0f);
				Check(average + 1.0f < half && half + 1.0f < heavy, "Hanging arms widen steadily with body bulk");
				Check(heavy > 19.0f && heavy < 22.0f, "Hanging arms clear the hips of the heaviest body (~20.5 deg)");
				Check(Near(settle(15.4f, 20.0f, true, cfg, 1.0f), settle(15.4f, 20.0f, true, cfg, 0.0f), 0.01f),
					"Hanging spacesuit clearance does not stack with body bulk");
			}
			for (const bool suit : { false, true }) {
				Check(Near(settle(26.0f, 90.0f, suit, male, 1.0f, 4.0f), 32.0f, 0.05f),
					"Bent running arms widen by 6 deg around the heaviest body");
			}
			auto narrow = male;
			narrow.userAbductDeg = -6.0f;
			Check(settle(10.0f, 20.0f, false, narrow, 1.0f) >= 14.4f, "The narrowest arm spread keeps out of a heavy body");

			Check(ArmClearanceController::BodyBulk(0.0f, 0.0f) == 0.0f && ArmClearanceController::BodyBulk(0.0f, 1.0f) == 1.0f &&
				Near(ArmClearanceController::BodyBulk(1.0f, 0.0f), 0.5f, 1e-6f) && ArmClearanceController::BodyBulk(1.0f, 1.0f) == 1.0f &&
				ArmClearanceController::BodyBulk(std::numeric_limits<float>::quiet_NaN(), 0.0f) == 0.0f,
				"Body bulk follows fat, counts muscle at half and stays between 0 and 1");

			// Changing the body in game eases the arms over.
			auto cfg = male;
			ArmClearanceController ctrl;
			auto p = makePose(15.4f);
			ctrl.UpdateAndApply(p, chain, false, 1.0f / 60.0f, cfg);
			float last = measureRightAbductDeg(p);
			cfg.bodyBulk = 1.0f;
			for (int i = 0; i < 90; ++i) {
				p = makePose(15.4f);
				ctrl.UpdateAndApply(p, chain, false, 1.0f / 60.0f, cfg);
				const float deg = measureRightAbductDeg(p);
				Check(deg >= last - 0.001f && deg - last < 1.0f, "Arms ease to a changed body without a jump");
				last = deg;
			}
			Check(Near(last, settle(15.4f, 20.0f, false, male, 1.0f), 0.05f), "Arms settle at the clearance of the changed body");
		}
	}

	void TestMovementRestrictions()
	{
		GaitSpeedResolver resolver;
		for (bool pad : { false, true }) {
			for (float scale : { 0.5f, 1.0f, 1.35f }) {
				for (float mag : { 1.0f, 0.84f, 0.30f }) {
					if (!pad && mag != 1.0f) continue;
					const auto allowed = resolver.Resolve({ .inputMag = mag, .usingGamepadStick = pad,
						.sprinting = true, .vanillaOutSpeed = 6.35f * mag * scale, .speedScale = scale });
					Check(allowed.sprinting && !allowed.walkMode, "Unrestricted sprint survives partial stick and SpeedMult");
					const auto denied = resolver.Resolve({ .inputMag = mag, .usingGamepadStick = pad,
						.sprinting = true, .vanillaOutSpeed = 1.55f * mag * scale, .speedScale = scale });
					Check(!denied.sprinting && denied.walkMode && denied.targetSpeedMps <= kWalkSpeedMps * scale + 1e-5f &&
					      denied.targetSpeedMps > 0 && !resolver.IsAnalogJogLatched(),
						"Forced walking wins over held sprint and clears the previous jog latch");
				}
			}
		}

		// A provider can request uniform drag or individual gait endpoints.
		{
			using OSF::Locomotion::SurfaceMotion;
			GaitSpeedResolver surfaceResolver;
			const SurfaceMotion uniform{ .5f, .5f, .5f };
			const SurfaceMotion varied{ .7f, .55f, .45f, .65f, .8f, 1.5f };
			for (auto motion : { uniform, varied }) {
				auto walk = surfaceResolver.Resolve({ .inputMag = 1, .vanillaOutSpeed = 1.7f, .surface = motion });
				auto jog = surfaceResolver.Resolve({ .inputMag = 1, .vanillaOutSpeed = 5, .surface = motion });
				auto sprint = surfaceResolver.Resolve({ .inputMag = 1, .sprinting = true, .vanillaOutSpeed = 7.75f, .surface = motion });
				Check(walk.walkMode && Near(walk.targetSpeedMps, kWalkSpeedMps * motion.walk), "Surface walk");
				Check(!jog.walkMode && Near(jog.targetSpeedMps, kJogSpeedMps * motion.jog), "Surface jog");
				Check(sprint.sprinting && Near(sprint.targetSpeedMps, kSprintSpeedMps * motion.sprint), "Surface sprint");
				Check(Near(NativeSurfaceScale(motion, kWalkSpeedMps), motion.walk) &&
					Near(NativeSurfaceScale(motion, kJogSpeedMps), motion.jog) &&
					Near(NativeSurfaceScale(motion, 8), motion.sprint), "Native movement uses provider endpoints");
				auto buff = surfaceResolver.Resolve({ .inputMag = 1, .sprinting = true, .vanillaOutSpeed = 9,
					.speedScale = 1.35f, .surface = motion });
				Check(Near(buff.effectiveSpeedScale, 1.35f * motion.sprint), "Surface composes with native buffs");
				float previous = 0;
				for (int i = 10; i <= 100; ++i) {
					const float m = i / 100.0f;
					const auto g = surfaceResolver.Resolve({ .inputMag = m, .usingGamepadStick = true,
						.vanillaOutSpeed = 5 * m, .surface = motion });
					Check(g.targetSpeedMps >= previous - 1e-4f, "Analog surface speed remains monotonic");
					previous = g.targetSpeedMps;
				}
			}
			auto profile = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kNatural);
			auto mover = profile.mover;
			varied.ApplyTo(mover);
			varied.ApplyTo(profile.trajectory.mover);
			const auto& predicted = profile.trajectory.mover;
			Check(Near(mover.straightLaunch->walkAccel, profile.mover.straightLaunch->walkAccel * varied.accel) &&
				Near(predicted.jogTurnRateRadS, profile.mover.jogTurnRateRadS * varied.turn) &&
				Near(predicted.stopDragRate, mover.stopDragRate) && predicted.surface.brake == varied.brake,
				"Prediction and capsule use the same provider controls");
			auto stop = [](const SmoothMover::Config& cfg) {
				SmoothMover movement;
				movement.SeedVelocity(0, 2);
				(void)movement.Step(0, 0, false, false, 0, 0, 1.f / 60, cfg);
				return movement.CapturePredictionState().brake.DistanceLeft();
			};
			Check(stop(mover) > 0 && stop(mover) < stop(profile.mover), "Provider braking shortens spring stops");
		}

		const auto cfg = OSF::Locomotion::Config::FeelProfile::MakePreset(OSF::Locomotion::Config::FeelPreset::kNatural).mover;
		for (float dt : { 1.0f / 30, 1.0f / 60, 1.0f / 144 }) {
			SmoothMover mover;
			mover.SeedVelocity(0, 4.25f);
			const auto lock = resolver.Resolve({ .inputMag = 1, .sprinting = true, .vanillaOutSpeed = 0 });
			const auto stop = mover.Step(0, 1, lock.sprinting, lock.walkMode, 0, 0, dt, cfg, false,
				{ RootMotionMode::kStop, 3.0f, false }, 1.0f, lock.targetSpeedMps);
			Check(lock.movementLocked && !lock.sprinting && stop.velX == 0 && stop.velY == 0 &&
			      stop.yawVelRadS == 0 && mover.Speed() == 0, "Hard lock clears jog and stop root motion on frame one");
			const auto resume = mover.Step(0, 1, false, false, 0, 0, dt, cfg);
			SmoothMover fresh;
			const auto start = fresh.Step(0, 1, false, false, 0, 0, dt, cfg);
			Check(resume.speed > 0 && Near(resume.speed, start.speed, 1e-5f), "Unlock starts cleanly without prior momentum");
			mover.SeedVelocity(0, 4.25f);
			const auto release = mover.Step(0, 0, false, false, 0, 0, dt, cfg);
			Check(release.speed > 0 && release.speed < 4.25f, "Normal release still brakes");
			const auto light = resolver.Resolve({ .inputMag = 0.09f, .usingGamepadStick = true,
				.sprinting = true, .vanillaOutSpeed = 0 });
			const auto lockedPad = mover.Step(0, 0.09f, light.sprinting, light.walkMode, 0, 0, dt, cfg, false,
				{}, 1.0f, light.targetSpeedMps);
			Check(light.movementLocked && lockedPad.speed == 0, "Light stick and sprint cannot restart movement during a lock");
			mover.SeedVelocity(0, 4.25f);
			const auto freeze = mover.Step(0, 1, false, false, 0, 0, dt, cfg, false, {}, 0.0f);
			Check(freeze.speed == 0 && mover.Speed() == 0, "Zero SpeedMult immediately clears residual motion");
		}
	}

	void TestReversalReleaseTiming()
	{
		using namespace OSF::Locomotion::Input;
		using namespace OSF::Locomotion::Config;
		ActionBindingTable bindings;
		bindings.RegisterControlMapRecord(BindingDevice::kKeyboard, "Forward", 'E');
		bindings.RegisterControlMapRecord(BindingDevice::kKeyboard, "Back", 'D');
		bindings.RegisterControlMapRecord(BindingDevice::kKeyboard, "StrafeLeft", 'S');
		bindings.RegisterControlMapRecord(BindingDevice::kKeyboard, "StrafeRight", 'F');
		HeldActionTracker held;
		held.Update(BindingDevice::kKeyboard, 'F', ActionBit(Action::kStrafeRight), true);
		const auto right = held.ReadMovementButtons(bindings);
		Check(right.x == 1 && right.y == 0 && right.ReleaseId() == 'F' && right.otherVk == 'S',
			"Keyboard release check follows the actual remapped strafe keys");
		Check(!right.ReleasedOrCancelled([](int vk) { return vk == 'F'; }) &&
		      right.ReleasedOrCancelled([](int) { return false; }) &&
		      right.ReleasedOrCancelled([](int) { return true; }),
			"Separate a held key from key-up and opposing-key overlap");
		held.Update(BindingDevice::kKeyboard, 'E', ActionBit(Action::kForward), true);
		const auto diagonal = held.ReadMovementButtons(bindings);
		Check(diagonal.x == 1 && diagonal.y == 1 && diagonal.ReleaseId() > 255 &&
		      !diagonal.ReleasedOrCancelled([](int) { return true; }) &&
		      !diagonal.ReleasedOrCancelled([](int vk) { return vk == 'F'; }) &&
		      !diagonal.ReleasedOrCancelled([](int vk) { return vk == 'E'; }) &&
		      diagonal.ReleasedOrCancelled([](int) { return false; }),
			"Both keys of a remapped diagonal must be up to confirm release");
		held.Update(BindingDevice::kKeyboard, 'F', 0, false);
		held.Update(BindingDevice::kKeyboard, 'S', ActionBit(Action::kStrafeLeft), true);
		const auto leftDiagonal = held.ReadMovementButtons(bindings);
		KeyboardReleaseGuard diagonalGuard;
		Check(!diagonalGuard.Update(diagonal.ReleaseId(), 4, true, false) &&
		      !diagonalGuard.Update(leftDiagonal.ReleaseId(), 0, true, true) &&
		      !diagonalGuard.Update(diagonal.ReleaseId(), 4, true, false) &&
		      !diagonalGuard.Update('E', 0, true, true) &&
		      !diagonalGuard.Update(diagonal.ReleaseId(), 4, true, false) &&
		      diagonalGuard.Update(diagonal.ReleaseId(), 0, true, true) &&
		      !diagonalGuard.Update(diagonal.ReleaseId(), 0, true, true),
			"Bridge exactly one zero for the same two keys, never a new direction or remaining single key");
		held.Update(BindingDevice::kKeyboard, 'W', ActionBit(Action::kForward), true);
		Check(!held.ReadMovementButtons(bindings).ReleaseId(), "Multiple held forward keys disqualify diagonal release");
		held.Clear();
		held.Update(BindingDevice::kKeyboard, 'E', ActionBit(Action::kForward) | ActionBit(Action::kStrafeRight), true);
		Check(!held.ReadMovementButtons(bindings).ReleaseId(), "A shared binding cannot confirm two releases");
		held.Clear();
		held.Update(BindingDevice::kGamepad, 'E', ActionBit(Action::kForward), true);
		held.Update(BindingDevice::kKeyboard, 'F', ActionBit(Action::kStrafeRight), true);
		Check(!held.ReadMovementButtons(bindings).ReleaseId(), "Mixed input diagonals stay under native control");
		held.Clear();
		held.Update(BindingDevice::kGamepad, 'F', ActionBit(Action::kStrafeRight), true);
		Check(!held.ReadMovementButtons(bindings).heldVk, "Gamepad buttons never become keyboard VKs");
		held.Update(BindingDevice::kKeyboard, 'F', ActionBit(Action::kStrafeRight), true);
		Check(!held.ReadMovementButtons(bindings).heldVk, "Mixed bindings cannot falsely indicate key-up");

		// Capture 20261212_102234: D -> neutral -> A with exactly one neutral frame
		// at 3.19 and 7.94 seconds. Simulate native speed reaching zero one tick early.
		const auto cfg = FeelProfile::MakePreset(FeelPreset::kNatural).mover;
		for (float dt : { 1.0f / 30, 1.0f / 60, 1.0f / 120, 1.0f / 144 }) {
			for (bool sprint : { false, true }) {
				const float speed = sprint ? cfg.sprintSpeedMps : cfg.jogSpeedMps;
				for (bool strafe : { false, true }) {
					KeyboardReleaseGuard guard;
					GaitSpeedResolver gait;
					SmoothMover mover;
					mover.SeedVelocity(speed, 0.0f);
					auto tick = [&](std::uint8_t key, float x, float native, bool neutral) {
						if (guard.Update(key, native, true, neutral)) x = 0.0f;
						const auto g = gait.Resolve({ .inputMag = std::abs(x), .sprinting = sprint, .vanillaOutSpeed = native });
						return strafe ? mover.StepStrafe(x, 0, native, 0, dt, cfg) :
						                mover.Step(x, 0, g.sprinting, g.walkMode, 0, kPi / 2, dt, cfg, false,
						                    {}, g.effectiveSpeedScale, g.SpeedOverride());
					};
					tick('F', 1, speed, false);
					const auto released = tick('F', 1, 0, true);
					const auto gap = tick(0, 0, 0, false);
					const auto reverse = tick('S', -1, speed, false);
					Check(released.velX < speed && gap.velX < released.velX && gap.velX > 0 &&
					      released.targetSpeed == 0 && std::abs(released.velY) < 1e-4f,
						"Early keyboard release brakes along the old heading through the neutral gap");
					Check(reverse.velX > 0 && reverse.velX < gap.velX, "Reversal continues braking without a standing restart");

					mover.SeedVelocity(speed, 0.0f);
					tick('F', 1, speed, false);
					Check(tick('F', 1, 0, false).speed == 0, "Held key or disabled walking still stops on the first tick");
				}
			}
		}
		KeyboardReleaseGuard guard;
		Check(!guard.Update('F', 0, true, true), "A stationary press cannot grant motion");
		Check(!guard.Update('F', 5, true, true) && guard.Update('F', 0, true, true) &&
		      !guard.Update('F', 0, true, true), "Only the first zero after a moving key can be a release");
		Check(!guard.Update('F', 5, true, false) && !guard.Update('S', 0, true, true),
			"Evidence for an old key does not release a newly pressed key");
		Check(!guard.Update('F', 5, true, false) && !guard.Update('F', 0, false, true),
			"Disarming movement cancels the previous release candidate");
	}

	void TestSlideAndCoverHandoff()
	{
		SlideCoverGuard guard;
		using Event = SlideCoverGuard::Event;
		auto sample = [&](std::uint64_t ms, bool slide, bool cover, Event event = Event::kNone) {
			return guard.Update(ms * 1'000'000, slide, cover, event);
		};
		Check(sample(100, false, false, Event::kStart).sliding, "Slide event yields before graph onset");
		Check(sample(120, true, false).sliding && sample(137, false, false).sliding,
			"Slide survives one missing graph frame");
		Check(sample(150, true, false).sliding && sample(349, false, false).sliding &&
		      !sample(350, false, false).sliding, "Short graph slide releases 200ms after last positive sample");
		Check(sample(400, true, false, Event::kStart).sliding && sample(1500, true, false).sliding,
			"Long graph slide outlasts the fallback");
		const auto transfer = sample(1530, true, true, Event::kEnd);
		Check(!transfer.sliding && transfer.inCover && !sample(1550, true, false).sliding,
			"Explicit exit cancels even a stale slide flag and preserves cover");
		Check(sample(1560, false, false).inCover && sample(1570, false, true).inCover,
			"Cover survives entry and exit graph gaps");
		guard.Pause();
		Check(sample(9000, false, false).inCover && sample(9199, false, false).inCover &&
		      !sample(9200, false, false).inCover, "Paused time does not consume cover grace");
		Check(sample(9300, true, false).sliding, "Graph-only slide works again after stale bit clears");
		guard.Reset();
		Check(!sample(9320, false, false).sliding, "World reset removes slide state");
		Check(sample(9400, false, false, Event::kStart).sliding, "Graphless slide starts");
		guard.Pause();
		Check(sample(20000, false, false).sliding && sample(20949, false, false).sliding &&
		      !sample(20950, false, false).sliding, "Graphless fallback pauses and expires without an extra tail");
		Check(sample(21000, false, false, Event::kStart).sliding && !sample(21020, false, false, Event::kEnd).sliding,
			"Jump or cancellation releases a graphless slide immediately");
	}

	void TestEvadeHandoff()
	{
		SlideCoverGuard guard;
		auto sample = [&](std::uint64_t ms, bool cover = false) {
			return guard.Update(ms * 1'000'000, false, cover, SlideCoverGuard::Event::kNone);
		};
		Check(!sample(100).evading, "Nothing evades before the first roll");
		guard.StartEvade(1650 * 1'000'000ull);
		const auto start = sample(116);
		Check(start.evading && !start.sliding && !start.inCover, "A roll yields from its first frame, as a roll only");
		Check(sample(1000).evading, "A roll holds without any graph flag");
		guard.EndEvade();
		Check(!sample(1016).evading, "The end event hands control back at once");
		Check(!sample(1100).evading, "An ended roll stays ended");

		guard.StartEvade(1350 * 1'000'000ull);
		Check(sample(2449).evading && !sample(2450).evading, "A roll whose end event is lost times out");

		guard.StartEvade(1650 * 1'000'000ull);
		Check(sample(2500).evading, "A second roll starts");
		guard.Pause();
		Check(sample(60000).evading && sample(61599).evading && !sample(61600).evading, "Paused time does not consume a roll");

		guard.StartEvade(1650 * 1'000'000ull);
		const auto intoCover = sample(61700, true);
		guard.EndEvade();
		Check(intoCover.evading && intoCover.inCover && sample(61716, true).inCover && !sample(61732, true).evading,
			"Rolling into cover ends the roll and keeps the cover");

		guard.StartEvade(1650 * 1'000'000ull);
		guard.Reset();
		Check(!sample(61800).evading, "World reset removes a roll");
	}

	void TestLadderClimb()
	{
		LadderClimb climb;
		Check(!climb.Update(0, 0.0f, 0.0f) && !climb.Update(0, 40.0f, 0.0f), "Walking around without a traversal is not climbing");
		Check(climb.Update(7, 40.0f, 0.0f), "A climb yields from the frame it starts");
		Check(climb.Update(7, 42.5f, 0.0f) && climb.Update(7, 42.5f, 0.0f), "Mounting and hanging still stay a climb");
		Check(climb.Update(7, 44.0f, 0.0f) && !climb.LeftBehind(), "Stepping off the far side stays a climb until the engine ends it");
		Check(!climb.Update(0, 44.0f, 0.0f), "The climb ends with the traversal");

		climb.Reset();
		Check(climb.Update(9, 100.0f, 100.0f), "A traversal restored from a save starts as a climb");
		Check(climb.Update(9, 103.0f, 103.0f), "Moving within reach of a ladder is still a climb");
		Check(!climb.Update(9, 104.0f, 104.0f) && climb.LeftBehind(), "Walking away from it hands movement back");
		Check(!climb.Update(9, 100.0f, 100.0f), "Coming back does not revive the leftover traversal");
		Check(climb.Update(11, 100.0f, 100.0f) && !climb.LeftBehind(), "A new climb works after a leftover one");
		Check(!climb.Update(0, 100.0f, 100.0f) && climb.Update(9, 300.0f, 100.0f), "A reused address starts a new climb");
	}

	void TestPowerHandoff()
	{
		InteractionYieldGuard guard;
		Check(guard.Update({ .nowSec = 1, .paralyzed = true }).fullBodyActionHeld,
			"Native paralysis yields the full body even without a stagger");
		Check(guard.Update({ .nowSec = 1.1 }).fullBodyActionHeld &&
		      !guard.Update({ .nowSec = 1.3 }).fullBodyActionHeld,
			"Paralysis release tolerates brief graph gaps then returns control");
		Check(NormalizeSpeedMult(1, 100) == 0, "Moon Form leaves 1 SpeedMult, treated as a movement lock");
		using Event = PowerCast::Event;
		using State = PowerCast::State;
		for (const int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.0f / hz;
			PowerCast cast;
			const auto tickNs = 1'000'000'000ull / hz;
			cast.Observe(Event::kTarget, 1);
			cast.Observe(Event::kFire, 2);
			for (int i = 1; i <= hz / 3; ++i) {
				const auto now = i * tickNs;
				Check(cast.Sample(now) == State::kAiming, "Input only reads a composing cast");
				Check(cast.Sample(now + 1, dt) == State::kAiming, "One follow-through step per compose");
				Check(cast.Sample(now + 1, dt) == State::kAiming, "Duplicate timestamp cannot consume a step");
			}
			cast.Observe(Event::kSelf, 1);
			for (int i = 1; i <= hz; ++i) cast.Sample(i * tickNs);
			Check(cast.Sample(1'000'000'001ull) == State::kIdle, "Input recovers when compose stops");

			for (const float scale : { 1.0f, 0.6f }) {
				const float step = scale * dt;
				for (float yaw : { -1.4f, 1.4f, kPi }) {
					for (int i = 0; i < int(.22f / step); ++i) {
						const float turn = ComputeTargetCastAimYawVel(0, yaw, step) * step;
						float nativeTurn = .03f;
						float x, y;
						SmoothMover::WorldDeltaToActorLocal(-.04f, 0, yaw + nativeTurn, x, y);
						CommitHeadingDelta(turn, nativeTurn, true, x, y);
						yaw = WrapPi(yaw + nativeTurn);
						SmoothMover::WorldDeltaToActorLocal(x, y, -yaw, x, y);
						Check(Near(x, -.04f) && Near(y, 0), "Cast correction preserves lateral travel");
					}
					Check(std::abs(yaw) < .15f, "Face crosshair by aimed power fire even in Phased Time");
				}
				Check(cast.Observe(Event::kDash) == State::kDash, "Dash owns the first tick");
				Check(cast.Observe(Event::kFire) == State::kDash, "Dash fire retains native ownership");
				for (int i = 0; i < int(0.8f * hz / scale); ++i) {
					Check(cast.Advance(scale * dt, dt) == State::kDash, "Dash lasts until graph release");
				}
				Check(cast.Observe(Event::kEnd) == State::kIdle, "CastEnd returns movement");
			}
			cast.Observe(Event::kTarget);
			cast.Observe(Event::kBegin);
			for (int i = 0; i < 2 * hz; ++i)
				Check(cast.Advance(0, dt) == State::kAiming, "Stationary slow cast retains aim");
			cast.Observe(Event::kFire);
			for (int i = 0; i < hz / 2; ++i)
				Check(cast.Advance(0.6f * dt, dt) == State::kAiming, "Slow follow-through uses simulation time");
			for (int i = 0; i < hz / 2; ++i) cast.Advance(0.6f * dt, dt);
			Check(cast.Advance(dt, dt) == State::kCasting, "Follow-through returns steering before cast exit");
			cast.Observe(Event::kDash);
			for (int i = 0; i < 3 * hz; ++i) cast.Advance(dt, dt);
			Check(cast.Advance(dt, dt) == State::kIdle, "Missing dash exit recovers");
			cast.Observe(Event::kSelf);
			for (int i = 0; i < hz / 2; ++i) cast.Advance(0, dt);
			Check(cast.Observe(Event::kFire) == State::kIdle, "Blocked cast and stray fire cannot stick");
		}
	}

	void TestInteractionYieldHysteresis()
	{
		InteractionYieldGuard guard;
		// 1. Multi-stage AnimObj brief 3-frame drop (50ms) stays held continuously (no chatter!).
		auto r1 = guard.Update({ .nowSec = 10.00, .animObjActive = true, .holdSec = 0.20 });
		Check(r1.animObjHeld && !r1.fullBodyActionHeld, "AnimObjActive triggers animObjHeld immediately");
		auto r2 = guard.Update({ .nowSec = 10.05, .animObjActive = false, .holdSec = 0.20 });
		Check(r2.animObjHeld, "Brief 50ms AnimObjActive drop stays held across sub-animation handoff");
		auto r3 = guard.Update({ .nowSec = 10.18, .animObjActive = false, .holdSec = 0.20 });
		Check(r3.animObjHeld, "AnimObj hold stays active within 200ms debounce window");
		auto r4 = guard.Update({ .nowSec = 10.22, .animObjActive = false, .holdSec = 0.20 });
		Check(!r4.animObjHeld, "AnimObj hold releases cleanly after 200ms");

		// 2. Furniture exit & paired animation hold across brief clear and reset on large time jump.
		auto f1 = guard.Update({ .nowSec = 11.00, .furnitureExit = true, .holdSec = 0.20 });
		Check(f1.fullBodyActionHeld, "FurnitureExit triggers fullBodyActionHeld immediately");
		auto f2 = guard.Update({ .nowSec = 11.12, .furnitureExit = false, .holdSec = 0.20 });
		Check(f2.fullBodyActionHeld, "FurnitureExit holds fullBodyActionHeld across 120ms exit settle");
		auto f3 = guard.Update({ .nowSec = 11.25, .furnitureExit = false, .holdSec = 0.20 });
		Check(!f3.fullBodyActionHeld, "FurnitureExit releases cleanly after 200ms");
		auto p1 = guard.Update({ .nowSec = 12.00, .pairedAnim = true, .holdSec = 0.20 });
		Check(p1.fullBodyActionHeld, "A paired animation triggers fullBodyActionHeld");
		auto pJump = guard.Update({ .nowSec = 30.00, .pairedAnim = false, .holdSec = 0.20 });
		Check(!pJump.fullBodyActionHeld && !pJump.animObjHeld && !pJump.powerCastHeld, "Large time jump resets hysteresis timers cleanly");

		// 3. Starborn Power cast hysteresis (120ms debounce, independent of animObj & fullBodyAction).
		auto c1 = guard.Update({ .nowSec = 31.00, .powerCastActive = true, .powerCastHoldSec = 0.12 });
		Check(c1.powerCastHeld && !c1.animObjHeld && !c1.fullBodyActionHeld,
			"Starborn powerCastActive triggers powerCastHeld without tripping animObj/fullBodyAction");
		auto c2 = guard.Update({ .nowSec = 31.06, .powerCastActive = false, .powerCastHoldSec = 0.12 });
		Check(c2.powerCastHeld, "Brief 60ms powerCast gap stays held inside 120ms hysteresis window");
		auto c3 = guard.Update({ .nowSec = 31.14, .powerCastActive = false, .powerCastHoldSec = 0.12 });
		Check(!c3.powerCastHeld, "Starborn powerCastHeld releases cleanly after 120ms");

		// Free arms swing with the stride. Starfield poses them for the guard, punches and blocks.
		{
			InteractionYieldGuard fists;
			double now = 50.0;
			const auto held = [&](bool drawn, bool busy, bool swinging, double advance = 0.0) {
				now += advance;
				const auto out = fists.Update({ .nowSec = now, .freeArms = drawn, .armsBusy = busy, .armsSwinging = swinging });
				Check(!out.animObjHeld && !out.powerCastHeld && !out.fullBodyActionHeld, "Fists never hold the other yields");
				Check(out.YieldsUpperBody() == out.armsHeld, "Held fists yield the upper body");
				return out.armsHeld;
			};
			Check(held(true, true, true), "Raising the fists belongs to Starfield");
			Check(held(true, false, true, 0.5), "The guard stays up between punches");
			Check(!held(true, false, true, 0.2), "The arms swing once the punches stop");
			Check(held(true, true, true, 1.0), "A punch while running takes the arms at once");
			Check(!held(true, false, true, 0.7), "The arms swing again after it");
			Check(held(true, false, false, 0.1), "Standing still brings the guard back");
			Check(held(true, false, true, 0.2) && !held(true, false, true, 0.2), "A short step finishes the guard before it swings");
			Check(!held(false, true, false, 0.1), "Holstered or armed hands never use the fist yield");

			InteractionYieldGuard carried;
			const auto carry = [&](double nowSec, bool atRest) {
				return carried.Update({ .nowSec = nowSec, .freeArms = true, .weaponAtRest = atRest, .armsSwinging = true }).armsHeld;
			};
			Check(carry(60.0, false) && carry(61.0, false), "Starfield keeps the arms until the weapon is drawn or reloaded");
			Check(!carry(61.02, true), "The arms swing as soon as it is");
		}

		// 4. Aimed Starborn Power (CastTarget) crosshair yaw steering (smooth, overshoot-free, converges <= 350ms).
		Check(std::abs(ComputeTargetCastAimYawVel(1.20f, 1.205f, 1.0f / 60.0f)) < 1e-6f,
			"ComputeTargetCastAimYawVel returns 0 inside deadband");
		float heading = 3.14159265f;  // Facing South (180 deg opposite camera facing North)
		const float camYaw = 0.0f;
		const float dt = 1.0f / 60.0f;
		bool overshot = false;
		float prevAbsErr = std::abs(WrapPi(camYaw - heading));
		for (int i = 0; i < 24; ++i) {  // 400ms
			const float w = ComputeTargetCastAimYawVel(camYaw, heading, dt, 13.5f);
			Check(std::abs(w) <= 13.501f, "ComputeTargetCastAimYawVel respects max angular velocity clamp");
			heading = Wrap2Pi(heading + w * dt);
			const float curAbsErr = std::abs(WrapPi(camYaw - heading));
			if (curAbsErr > prevAbsErr + 1e-4f) {
				overshot = true;
			}
			prevAbsErr = curAbsErr;
		}
		Check(!overshot, "ComputeTargetCastAimYawVel converges monotonically with zero overshoot");
		Check(std::abs(WrapPi(camYaw - heading)) < 0.08f,
			"ComputeTargetCastAimYawVel aligns even a 180-deg turnaround onto crosshair within 400ms");
	}

	void TestThirdPersonScreenSpaceFreeRotExitFromFirstPerson()
	{
		// Exact model of Starfield 1.16.244.0 ThirdPersonState::SetFreeRotationMode (0x141e9a300),
		// called by PlayerCamera::Update (0x141e8bfec) every frame before ThirdPersonState::Update:
		// when freeRotEnabled flips 1 -> 0 while isScreenSpaceFreeRot (+0x28F) == 0, Starfield treats
		// freeRotX as a vanilla relative offset and executes player->SetHeading(heading + freeRotX).
		auto runEngineSetFreeRotationMode = [](ThirdPersonFreeRotState& tp, float& playerHeading, bool enableFreeRot,
			bool snapHeading, bool usingScreenSpace, bool isMoving) {
			const bool desiredFreeRot = enableFreeRot && (!isMoving || usingScreenSpace);
			if (tp.freeRotEnabled != desiredFreeRot) {
				if (snapHeading && !tp.isScreenSpaceFreeRot && (isMoving || !enableFreeRot)) {
					playerHeading = Wrap2Pi(playerHeading + tp.freeRotX);
				}
				if (usingScreenSpace) {
					tp.freeRotX = tp.currentYaw;
					tp.freeRotEnabled = desiredFreeRot;
				} else {
					tp.freeRotX = 0.0f;
					tp.freeRotEnabled = desiredFreeRot;
				}
			}
			tp.isScreenSpaceFreeRot = usingScreenSpace;
		};

		// Exact model of ThirdPersonState::UpdateRotation (0x141e99a4a) when freeRotEnabled && usingScreenSpace.
		auto runEngineUpdateRotation = [](ThirdPersonFreeRotState& tp, bool usingScreenSpace) {
			if (tp.freeRotEnabled && usingScreenSpace) {
				tp.targetYaw = tp.freeRotX;
				tp.currentYaw = Wrap2Pi(tp.freeRotX);
			}
		};

		// 1. Reproduce locomotion_20261209_012900.csv (frames 85..88): exiting 1P -> 3P while sprinting
		//    South at heading = 3.0672 rad (~175.7 deg), plus all 4 cardinal headings.
		for (const float initialHeading : { 0.0f, 1.5708f, 3.0672f, 4.7124f }) {
			float playerHeading = initialHeading;
			// ThirdPersonState::Begin (0x141e94cb0) when bUseScreenSpaceMovement == 0 (disarmed in 1P):
			// clears +0x28F = 0, sets targetYaw = currentYaw = playerHeading, freeRotEnabled = 0.
			ThirdPersonFreeRotState tp{};
			tp.targetYaw = playerHeading;
			tp.currentYaw = playerHeading;
			tp.freeRotEnabled = false;
			tp.prevFreeRotEnabled = false;
			tp.isScreenSpaceFreeRot = false;

			// Frame 1 of 3P: SetFreeRotationMode runs while bUseScreenSpaceMovement is still 0 (no-op),
			// then Hook_ThirdPersonUpdate enables screen-space mode and arms free rotation.
			runEngineSetFreeRotationMode(tp, playerHeading, false, true, false, true);
			ArmScreenSpaceFreeRotation(tp);
			Check(tp.freeRotEnabled && tp.prevFreeRotEnabled && tp.isScreenSpaceFreeRot,
				"ArmScreenSpaceFreeRotation sets +0x288, +0x289, AND +0x28F together");
			Check(std::abs(WrapPi(tp.ResolveWorldYaw() - initialHeading)) < 1e-4f,
				"ArmScreenSpaceFreeRotation preserves exact world yaw before UpdateRotation runs");
			runEngineUpdateRotation(tp, true);

			// Frame 2 of 3P: PlayerCamera::Update calls SetFreeRotationMode(0, 1) BEFORE Hook_ThirdPersonUpdate.
			// Because +0x28F == 1, Starfield MUST NOT add freeRotX to playerHeading!
			runEngineSetFreeRotationMode(tp, playerHeading, false, true, true, true);
			Check(std::abs(WrapPi(playerHeading - initialHeading)) < 1e-4f,
				"Exiting 1P -> 3P never doubles player heading or turns player around");

			// Steady-state re-arm on Frame 2 preserves exact world yaw.
			ArmScreenSpaceFreeRotation(tp);
			runEngineUpdateRotation(tp, true);
			Check(std::abs(WrapPi(tp.currentYaw - initialHeading)) < 1e-4f,
				"Steady-state 3P re-arm preserves exact camera world yaw");

			// Weapon draw in 3P: IsUsingScreenSpaceMovement flips to false; +0x28F was 1 so no snap.
			runEngineSetFreeRotationMode(tp, playerHeading, false, true, false, true);
			Check(std::abs(WrapPi(playerHeading - initialHeading)) < 1e-4f,
				"Drawing weapon in 3P after 1P exit never snaps player heading");
			DisarmScreenSpaceFreeRotation(tp);
			Check(!tp.freeRotEnabled && !tp.prevFreeRotEnabled && !tp.isScreenSpaceFreeRot &&
			      tp.freeRotX == 0.0f && std::abs(WrapPi(tp.currentYaw - initialHeading)) < 1e-4f,
				"DisarmScreenSpaceFreeRotation clears +0x28F and hands back exact camera world yaw");
		}

		// 2. If ThirdPersonState::Begin already took its screen-space branch (+0x28F=1, freeRotEnabled=1,
		//    freeRotX=heading, currentYaw=0.0f), ArmScreenSpaceFreeRotation must keep freeRotX (not 0.0f!).
		{
			ThirdPersonFreeRotState tp{};
			tp.freeRotX = 3.0672f;
			tp.freeRotEnabled = true;
			tp.isScreenSpaceFreeRot = true;
			tp.targetYaw = 0.0f;
			tp.currentYaw = 0.0f;
			ArmScreenSpaceFreeRotation(tp);
			Check(std::abs(WrapPi(tp.freeRotX - 3.0672f)) < 1e-4f,
				"ArmScreenSpaceFreeRotation preserves world yaw when Begin already zeroed currentYaw");
			DisarmScreenSpaceFreeRotation(tp);
			Check(std::abs(WrapPi(tp.currentYaw - 3.0672f)) < 1e-4f && !tp.isScreenSpaceFreeRot,
				"DisarmScreenSpaceFreeRotation resolves freeRotX world yaw cleanly");
		}
	}

	void TestCombatStationaryAimHeadingCatchUp()
	{
		constexpr float dt = 1.0f / 60.0f;

		// 1. Exact locomotion_20261209_054300.csv scenario: stationary ADS with weapon drawn while
		//    actor heading (0.1425 rad) lags camera yaw (3.6667 rad) by -2.759 rad (-158 deg) and
		//    Starfield's speed-scaled FilterMovementData outputs vanillaAngVelZ == 0.0.
		{
			const float camYaw = 3.6667f;
			float heading = 0.1425f;
			const float initAngVel = ComputeCombatStationaryAimAngVel(
				camYaw, heading, 0.0f, dt,
				/*isAimingOrDrawing=*/true, /*isFreeOrbiting=*/false, 0.0f, 0.0f);
			Check(initAngVel < -7.5f && initAngVel >= -8.01f,
				"Stationary off-axis ADS emits strong shortest-arc CCW catch-up angVelZ (-8 rad/s)");

			bool overshot = false;
			float prevAbsErr = std::abs(WrapPi(camYaw - heading));
			for (int i = 0; i < 60; ++i) {
				const float w = ComputeCombatStationaryAimAngVel(
					camYaw, heading, 0.0f, dt, true, false, 0.0f, 0.0f);
				heading = Wrap2Pi(heading + w * dt);
				const float err = WrapPi(camYaw - heading);
				if (err > 0.01f) {
					overshot = true;
				}
				Check(std::abs(err) <= prevAbsErr + 1e-5f,
					"Stationary ADS heading catch-up converges monotonically without oscillation");
				prevAbsErr = std::abs(err);
			}
			Check(!overshot, "Stationary ADS heading catch-up never overshoots camera yaw");
			Check(std::abs(WrapPi(camYaw - heading)) <= 0.04f,
				"Stationary ADS heading converges within ~2 deg of camera yaw in < 1.0 s");
		}

		// 2. Seam-wrapping CW catch-up across 2*pi -> 0 boundary.
		{
			const float camYaw = 1.20f;
			float heading = 5.40f;  // err = WrapPi(1.20 - 5.40) = +2.083 rad CW
			for (int i = 0; i < 50; ++i) {
				const float w = ComputeCombatStationaryAimAngVel(
					camYaw, heading, 0.0f, dt, true, false, 0.0f, 0.0f);
				heading = Wrap2Pi(heading + w * dt);
			}
			Check(std::abs(WrapPi(camYaw - heading)) <= 0.04f,
				"Stationary ADS catch-up wraps cleanly across the 0 / 2*pi seam");
		}

		// 3. Normal aligned mouse aiming & fast flicks: must NOT double-count vanillaAngVelZ.
		{
			const float stillInsideDeadband = ComputeCombatStationaryAimAngVel(
				1.02f, 1.00f, 0.0f, dt, true, false, 0.0f, 0.0f);
			Check(stillInsideDeadband == 0.0f,
				"Stationary ADS within 2 deg deadband leaves vanillaAngVelZ untouched");

			const float movingInsideDeadband = ComputeCombatStationaryAimAngVel(
				1.12f, 1.00f, 2.5f, dt, true, false, 0.0f, 0.0f);
			Check(std::abs(movingInsideDeadband - 2.5f) < 1e-5f,
				"Active mouse pan within moving deadband passes through exact vanillaAngVelZ");

			const float fastFlickAlreadyCovered = ComputeCombatStationaryAimAngVel(
				1.30f, 1.00f, 20.0f, dt, true, false, 0.0f, 0.0f);
			Check(std::abs(fastFlickAlreadyCovered - 20.0f) < 1e-5f,
				"Fast 1-frame mouse flick already covered by vanillaAngVelZ*dt adds zero extra velocity");
		}

		// 4. Bypass/yield gates: hipfire idle, free-orbit, moving input, or running speed.
		{
			constexpr float kVanilla = 0.75f;
			Check(ComputeCombatStationaryAimAngVel(3.0f, 0.0f, kVanilla, dt, false, false, 0.0f, 0.0f) == kVanilla,
				"Non-aiming/non-drawing combat idle leaves vanillaAngVelZ untouched");
			Check(ComputeCombatStationaryAimAngVel(3.0f, 0.0f, kVanilla, dt, true, true, 0.0f, 0.0f) == kVanilla,
				"Free-orbit / vanity camera leaves vanillaAngVelZ untouched");
			Check(ComputeCombatStationaryAimAngVel(3.0f, 0.0f, kVanilla, dt, true, false, 0.5f, 0.0f) == kVanilla,
				"Active WASD/stick movement input leaves vanillaAngVelZ untouched");
			Check(ComputeCombatStationaryAimAngVel(3.0f, 0.0f, kVanilla, dt, true, false, 0.0f, 1.5f) == kVanilla,
				"Moving capsule speed >= 1.25 m/s leaves vanillaAngVelZ untouched");
		}
	}

	void TestWeaponLoweredFree360Exploration()
	{
		using namespace OSF::Locomotion::Input;

		// 1. DirectionalGate accepts loweredWeapon360 in 3P only when enabled & unpaused.
		{
			const auto lowered3P = EvaluateDirectionalGate({
				.enabled = true,
				.inThirdPersonState = true,
				.holstered = false,
				.loweredWeapon360 = true,
				.paused = false,
				.facingBlocked = false,
			});
			Check(lowered3P.wantsScreenSpaceSetting && lowered3P.active,
				"EvaluateDirectionalGate activates 360 mode for loweredWeapon360 in 3rd person");

			const auto lowered1P = EvaluateDirectionalGate({
				.enabled = true,
				.inThirdPersonState = false,
				.holstered = false,
				.loweredWeapon360 = true,
				.paused = false,
				.facingBlocked = false,
			});
			Check(!lowered1P.wantsScreenSpaceSetting && !lowered1P.active,
				"EvaluateDirectionalGate disarms loweredWeapon360 outside 3rd person (1st person)");

			const auto loweredOff = EvaluateDirectionalGate({
				.enabled = false,
				.inThirdPersonState = true,
				.holstered = false,
				.loweredWeapon360 = true,
				.paused = false,
				.facingBlocked = false,
			});
			Check(!loweredOff.wantsScreenSpaceSetting && !loweredOff.active,
				"EvaluateDirectionalGate respects DirectionalMovement=false even if loweredWeapon360 is set");
		}

		// 2. WeaponDrawnMotionPolicy bank selection truth table.
		{
			Check(ResolveWeaponDrawnMotionPolicy(true, true, false, true, true) == WeaponDrawnMotionPolicy::kLowered360LowerBody,
				"Lowered-weapon 360 active selects kLowered360LowerBody (holsteredBank legs)");
			Check(ResolveWeaponDrawnMotionPolicy(true, true, false, true, false) == WeaponDrawnMotionPolicy::kLowered360LowerBody,
				"Lowered-weapon 360 uses holsteredBank even when optional combatBank is absent");
			Check(ResolveWeaponDrawnMotionPolicy(true, true, true, true, true) == WeaponDrawnMotionPolicy::kCombatStrafeLowerBody,
				"Aimed Starborn Power cast forces 8-way combat strafe even when lowered360 is active");
			Check(ResolveWeaponDrawnMotionPolicy(true, false, false, true, true) == WeaponDrawnMotionPolicy::kCombatStrafeLowerBody,
				"Raised weapon or LoweredWeapon360=false selects 8-way kCombatStrafeLowerBody");
			Check(ResolveWeaponDrawnMotionPolicy(false, true, false, true, true) == WeaponDrawnMotionPolicy::kYield,
				"CombatLocomotion=false yields drawn legs to vanilla even while lowered360 is active");
		}

		// 3. LoweredWeapon360Controller full lifecycle:
		//    fight -> lowered confirmation -> active 360 -> 0-frame fire/aim/melee/throw snap-out
		//    -> 450ms anti-flicker tap latch -> re-lower -> sheathing continuity -> clean holster.
		{
			LoweredWeapon360Controller ctrl;
			bool fighting = false;
			const auto step = [&](LoweredWeapon360Controller::Input in) {
				in.fighting = fighting;
				const auto out = ctrl.Update(in);
				fighting = out.fighting;
				return out;
			};
			const auto restart = [&](bool inFight) {
				ctrl.Reset();
				fighting = inFight;
			};
			auto makeBase = [](double t) {
				LoweredWeapon360Controller::Input in{};
				in.nowSec = t;
				in.featureEnabled = true;
				in.inThirdPerson = true;
				in.weaponState = 3u;
				in.isWeaponLowered = true;
				return in;
			};

			// A weapon that is still raised after a fight stays in 8-way combat strafe.
			restart(true);
			auto raisedIn = makeBase(1.05);
			raisedIn.isWeaponLowered = false;
			auto rRaised = step(raisedIn);
			Check(!rRaised.active && !rRaised.justSnappedToCombat && rRaised.fighting,
				"A weapon raised in a fight stays in 8-way combat strafe");

			// Lowered weapon confirmation window (80ms): brief 40ms dip must NOT chatter into 360.
			auto rLow0 = step(makeBase(2.00));
			auto rLow1 = step(makeBase(2.04));
			Check(!rLow0.active && !rLow1.active,
				"LoweredWeapon360Controller waits through 80ms confirmation window before entering 360");

			auto rLow2 = step(makeBase(2.09));
			Check(rLow2.active && !rLow2.justSnappedToCombat && !rLow2.combatSnapAlignActive,
				"Continuous lowered posture enters Lowered-Weapon Free-360 cleanly after 80ms");

			// Quick 1-frame LMB fire tap: 0-frame snap-out + arms snapAlign + holds 450ms anti-flicker latch!
			auto fireTap = makeBase(2.50);
			fireTap.attackHeld = true;
			auto rFire = step(fireTap);
			Check(!rFire.active && rFire.justSnappedToCombat && rFire.combatSnapAlignActive && rFire.combatRaiseHeld,
				"Fire input snaps out of Lowered-Weapon 360 on frame 0 and arms crosshair snap alignment");

			// Frame after release (before Havok graph updates iSyncRelaxedReadyAlert): MUST NOT flicker back!
			auto rAfterTap1 = step(makeBase(2.55));
			auto rAfterTap2 = step(makeBase(2.85));
			Check(!rAfterTap1.active && rAfterTap1.combatRaiseHeld && !rAfterTap2.active && rAfterTap2.combatRaiseHeld,
				"Quick fire tap latch keeps 8-way combat strafe locked for 450ms with zero 360 flicker");

			// Early alignment notification disarms moving snap alignment immediately.
			ctrl.NotifySnapAligned();
			auto rAligned = step(makeBase(2.90));
			Check(!rAligned.combatSnapAlignActive,
				"NotifySnapAligned disarms moving crosshair snap-alignment immediately once aligned");

			// After 450ms latch expires + 80ms lowered confirmation, re-enters Lowered-360 smoothly.
			auto rRe0 = step(makeBase(2.96));
			auto rRe1 = step(makeBase(3.05));
			Check(!rRe0.active && rRe1.active,
				"Re-enters Lowered-Weapon Free-360 smoothly once raise latch expires and lowered posture holds");

			// Test every instant snap-out trigger from active Lowered-360:
			auto verifyInstantSnap = [&](const char* label, auto&& mutate) {
				// Re-enter active state cleanly.
				restart(false);
				(void)step(makeBase(10.00));
				const auto entered = step(makeBase(10.10));
				Check(entered.active, label);
				auto trig = makeBase(10.20);
				mutate(trig);
				const auto snapped = step(trig);
				Check(!snapped.active && snapped.justSnappedToCombat && snapped.combatSnapAlignActive, label);
			};
			verifyInstantSnap("RMB/LT Aim snaps out of Lowered-360 on frame 0", [](auto& i) { i.aimHeld = true; });
			verifyInstantSnap("Native ADS (middleHigh+0x518 / tp+0x290) snaps out on frame 0", [](auto& i) { i.isAimingNative = true; });
			verifyInstantSnap("Melee/Bash input snaps out on frame 0", [](auto& i) { i.meleeHeld = true; });
			verifyInstantSnap("AltAttack/Grenade input snaps out on frame 0", [](auto& i) { i.altAttackHeld = true; });
			verifyInstantSnap("1-frame combat tap pulse (recentCombatInput) snaps out on frame 0", [](auto& i) { i.recentCombatInput = true; });
			verifyInstantSnap("AnimGraph attack event (Sighted/Fire) snaps out on frame 0", [](auto& i) { i.attackEventActive = true; });
			verifyInstantSnap("Cover/Slide/Zero-G/Swim/Ladder special state exits Lowered-360 on frame 0", [](auto& i) { i.blockedBySpecialState = true; });
			verifyInstantSnap("Aimed Starborn Power cast exits Lowered-360 on frame 0", [](auto& i) { i.powerTargetAim = true; });

			// Sheathing (weaponState 3 -> 4 -> 5 -> 0) stays continuous in 360 even if Havok clears
			// isWeaponLowered mid-holster, and holsters cleanly WITHOUT a spurious combat snap!
			restart(false);
			(void)step(makeBase(20.00));
			Check(step(makeBase(20.10)).active, "Active lowered-360 before sheathing");
			auto sh4 = makeBase(20.20); sh4.weaponState = 4u; sh4.isWeaponLowered = false;
			auto sh5 = makeBase(20.30); sh5.weaponState = 5u; sh5.isWeaponLowered = false;
			auto hol0 = makeBase(20.50); hol0.weaponState = 0u; hol0.isWeaponLowered = false;
			Check(step(sh4).active && step(sh5).active,
				"Sheathing a lowered weapon (weaponState 4/5) stays seamlessly in 360 even if isWeaponLowered drops mid-holster");
			const auto rHol = step(hol0);
			Check(!rHol.active && !rHol.justSnappedToCombat && !rHol.combatSnapAlignActive,
				"Completing holster (weaponState==0) clears Lowered-360 cleanly with zero spurious combat snap");

			// Raised combat -> sheathing must NOT flicker into Lowered-360 mid-sheathe, and
			// aiming mid-sheathe from Lowered-360 waits until the weapon is out again.
			restart(true);
			auto shRaised = makeBase(21.00); shRaised.weaponState = 4u; shRaised.isWeaponLowered = true;
			(void)step(shRaised);
			shRaised.nowSec = 21.20;
			Check(!step(shRaised).active,
				"Sheathing from raised combat never flickers into Lowered-360 mid-sheathe");

			restart(false);
			(void)step(makeBase(22.00));
			Check(step(makeBase(22.10)).active, "Active lowered-360 before mid-sheathe combat cancel");
			auto shCancel = makeBase(22.20); shCancel.weaponState = 4u; shCancel.isWeaponLowered = false; shCancel.aimHeld = true;
			const auto rCancel = step(shCancel);
			Check(rCancel.active && !rCancel.justSnappedToCombat, "An aim while the weapon goes away only brings it back");
			for (const double t : { 22.30, 22.60 }) {
				auto back = makeBase(t); back.aimHeld = true;
				const auto rBack = step(back);
				Check(rBack.active == (t < 22.5) && rBack.combatSnapAlignActive == (t > 22.5), "Held on, it aims once the weapon is back");
			}

			// A menu interrupts neither 360 movement nor a fight.
			for (const bool inFight : { false, true }) {
				restart(inFight);
				auto before = makeBase(23.00);
				before.aimHeld = inFight;
				Check(step(before).active == !inFight, "Only a fight faces the camera");
				for (const double t : { 23.05, 23.10 }) {
					auto menu = makeBase(t);
					menu.paused = true;
					const auto rMenu = step(menu);
					Check(!rMenu.active && !rMenu.justSnappedToCombat, "A pause leaves Lowered-360 without a combat snap");
				}
				Check(step(makeBase(23.15)).active == !inFight, "The first frame after a pause goes on as before it");
			}
		}
		{
			// Draws, swaps and reloads while running somewhere else than the camera looks. The body must not turn there and back.
			struct Stage
			{
				double       until = 0.0;
				std::uint8_t weaponState = 0u;
				bool         handling = false;
				bool         lowered = true;
			};
			struct Buttons
			{
				bool aim = false;
				bool attack = false;
				bool melee = false;
				bool attackEvent = false;
				bool throwing = false;
				bool nativeAim = false;
			};
			struct Seen
			{
				double facedCameraAt = -1.0;
				double facedTravelAt = -1.0;  // Again.
				double atRestAt = -1.0;
				bool   snapped = false;
			};
			const auto play = [](const std::vector<Stage>& stages, auto&& buttons) {
				LoweredWeapon360Controller ctrl;
				Seen seen{};
				bool fighting = false;
				double heldAt = -10.0;
				for (double t = -0.5; t < stages.back().until; t += 1.0 / 60.0) {
					const auto stage = std::ranges::find_if(stages, [t](const Stage& s) { return t < s.until; });
					const Buttons held = buttons(t);
					if (held.aim || held.attack || held.melee || held.throwing) heldAt = t;
					const auto out = ctrl.Update({
						.nowSec = 10.0 + t, .featureEnabled = true, .inThirdPerson = true, .weaponState = stage->weaponState,
						.fighting = fighting, .isWeaponLowered = stage->lowered && !stage->handling, .isAimingNative = held.nativeAim,
						.aimHeld = held.aim, .attackHeld = held.attack, .meleeHeld = held.melee, .altAttackHeld = held.throwing,
						.recentCombatInput = t - heldAt <= 0.15, .attackEventActive = held.attackEvent, .handlingWeapon = stage->handling,
					});
					fighting = out.fighting;
					seen.snapped |= out.justSnappedToCombat;
					const bool facesTravel = stage->weaponState == 0u || out.active;
					if (!facesTravel && seen.facedCameraAt < 0.0) seen.facedCameraAt = t;
					if (facesTravel && seen.facedCameraAt >= 0.0 && seen.facedTravelAt < 0.0) seen.facedTravelAt = t;
					if (out.atRest && t >= 0.0 && seen.atRestAt < 0.0) seen.atRestAt = t;
				}
				return seen;
			};
			const auto nothing = [](double) { return Buttons{}; };
			// The draw begins at 0.05 s. Starfield reports the weapon as out 0.13 to 0.2 s later, and keeps it raised for a second.
			for (const double drawSec : { 0.13, 0.17, 0.2, 0.45 }) {
				const double outAt = 0.05 + drawSec;
				const std::vector<Stage> draw{ { 0.05, 0u }, { 0.1, 1u, true }, { outAt, 2u, true }, { 0.8, 3u, true }, { 1.5, 3u, false, false }, { 4.0, 3u } };
				const auto drawn = play(draw, nothing);
				Check(drawn.facedCameraAt < 0.0 && !drawn.snapped, "A draw on the move never turns the body to the camera");
				Check(drawn.atRestAt > 1.55 && drawn.atRestAt < 1.65, "A drawn weapon is at rest once Starfield has lowered it");

				// Every one of these buttons draws. A gun can begin to aim before the click ends, and takes a moment to stop.
				const double keptFrom = std::max(outAt, 0.35);
				for (const auto button : { &Buttons::attack, &Buttons::aim, &Buttons::melee, &Buttons::throwing }) {
					const auto press = [&](double from, double until, double t) {
						Buttons held{ .nativeAim = button == &Buttons::aim && t >= outAt && t < until + 0.04 };
						held.*button = t >= from && t < until;
						return held;
					};
					for (const double clickSec : { 0.02, 0.06, 0.1, 0.15, 0.25 }) {
						for (const double clicksAt : { 0.0, 0.05, 0.07, 0.1, outAt }) {  // We can see the click only after Starfield began the draw.
							const auto clicked = play(draw, [&](double t) { return press(clicksAt, clicksAt + clickSec, t); });
							Check(clicked.facedCameraAt < 0.0 && !clicked.snapped, "The click that draws the weapon does not turn the body");
						}
					}
					const auto kept = play(draw, [&](double t) { return press(0.0, 1.0, t); });
					Check(kept.facedCameraAt > keptFrom - 0.02 && kept.facedCameraAt < keptFrom + 0.03, "Holding the button turns the body once the weapon is out");
				}
				const auto toggled = play(draw, [&](double t) { return Buttons{ .aim = t >= 0.0 && t < 0.1, .nativeAim = t >= outAt }; });
				Check(toggled.facedCameraAt > keptFrom - 0.02 && toggled.facedCameraAt < keptFrom + 0.03, "So does an aim that a click leaves on");
				const auto aimedWhileDrawing = play(draw, [&](double t) { return Buttons{ .aim = t >= 0.12 && t < 1.0, .attack = t >= 0.0 && t < 0.1 }; });
				const double aimsFrom = std::max(outAt, 0.12 + 0.35);
				Check(aimedWhileDrawing.facedCameraAt >= aimsFrom - 0.02 && aimedWhileDrawing.facedCameraAt < aimsFrom + 0.03,
					"So does an aim that begins during the draw");
				const auto aimedWhileHeld = play(draw, [&](double t) { return Buttons{ .aim = t >= outAt + 0.05 && t < 1.0, .attack = t >= 0.0 && t < 1.0 }; });
				const double aimedFrom = std::min(outAt + 0.05, keptFrom);
				Check(aimedWhileHeld.facedCameraAt >= aimedFrom - 0.02 && aimedWhileHeld.facedCameraAt < aimedFrom + 0.03,
					"So does an aim while the button that drew is still held");
				const auto drawEvent = play(draw, [&](double t) { return Buttons{ .attackEvent = t >= 0.05 && t < outAt - 0.02 }; });
				Check(drawEvent.facedCameraAt < 0.0 && !drawEvent.snapped, "An attack state that Starfield sets for the draw does not turn the body");
				const auto keptFiring = play(draw, [&](double t) { return Buttons{ .attack = t >= 0.0 && t < 1.0, .attackEvent = t >= outAt + 0.05 && t < 1.0 }; });
				Check(keptFiring.facedCameraAt < outAt + 0.08, "A shot turns the body, however short the click");
				const auto again = play(draw, [&](double t) { return Buttons{ .attack = (t >= 0.0 && t < 0.1) || (t >= outAt + 0.02 && t < outAt + 0.1) }; });
				Check(again.facedCameraAt >= outAt && again.facedCameraAt < outAt + 0.05 && again.facedTravelAt > 1.5, "A second click is an attack");
			}
			// A click brings a weapon back that is just being put away. Starfield then goes straight from holstered to out.
			const auto redrawn = play({ { 0.0, 3u }, { 0.2, 5u }, { 0.34, 0u }, { 1.5, 3u, false, false }, { 4.0, 3u } },
				[](double t) { return Buttons{ .attack = t >= 0.15 && t < 0.25 }; });
			Check(redrawn.facedCameraAt < 0.0 && !redrawn.snapped, "The click that brings a weapon back does not turn the body");

			const std::vector<Stage> swap{ { 0.1, 3u }, { 0.234, 2u, true }, { 0.8, 3u, true }, { 1.6, 3u, false, false }, { 4.0, 3u } };
			const std::vector<Stage> reload{ { 0.1, 3u }, { 2.4, 3u, true }, { 3.0, 3u, false, false }, { 5.0, 3u } };
			for (const auto& stages : { swap, reload }) {
				const auto busy = play(stages, nothing);
				Check(busy.facedCameraAt < 0.0 && !busy.snapped, "A swap or reload on the move never turns the body to the camera");
				// In a fight the body goes on facing the camera, also when the button stays down.
				for (const double firesSec : { 0.08, 1.2 }) {
					const auto fight = play(stages, [&](double t) { return Buttons{ .attack = t >= 0.0 && t < firesSec }; });
					Check(fight.facedCameraAt >= 0.0 && fight.facedCameraAt < 0.02 && fight.facedTravelAt > stages.end()[-2].until,
						"A swap or reload in a fight does not turn the body away");
				}
			}

			// Starfield can report a weapon as lowered at once, while its arms still finish the reload.
			const auto atOnce = play({ Stage{ 0.1, 3u, true }, Stage{ 1.0, 3u } }, nothing);
			Check(atOnce.atRestAt > 0.6 && atOnce.atRestAt < 0.67, "A handled weapon is at rest half a second later");
			const auto plain = play({ { 0.05, 0u }, { 0.18, 2u }, { 2.0, 3u } }, nothing);
			Check(plain.atRestAt > 0.68 && plain.atRestAt < 0.75, "So is a drawn one");

			// Another mod or an unknown button can attack as well.
			const auto event = play({ Stage{ 4.0, 3u } }, [](double t) { return Buttons{ .attackEvent = t >= 1.0 && t < 1.45 }; });
			Check(event.facedCameraAt >= 0.99 && event.facedCameraAt < 1.03 && event.facedTravelAt > 1.9 && event.facedTravelAt < 2.1,
				"An attack that no button explains turns the body too");

			// The body is posed once with the weapon coming out before the camera notices the draw.
			LoweredWeapon360Controller::Input holstered{ .nowSec = 1.0, .featureEnabled = true, .inThirdPerson = true };
			const auto keeps360 = [](const LoweredWeapon360Controller::Input& in) { return LoweredWeapon360Controller{}.Update(in).drawKeeps360; };
			Check(keeps360(holstered), "A draw leaves 360 movement on");
			auto other = holstered;
			other.weaponState = 3u;
			Check(!keeps360(other), "Only a holstered weapon can still be drawn");
			auto drawnByAim = holstered;
			drawnByAim.aimHeld = true;
			Check(keeps360(drawnByAim), "So does one with the aim button");
			for (const auto member : { &LoweredWeapon360Controller::Input::blockedBySpecialState, &LoweredWeapon360Controller::Input::powerTargetAim,
					 &LoweredWeapon360Controller::Input::paused }) {
				other = holstered;
				other.*member = true;
				Check(!keeps360(other), "Cover, a power or a menu keeps a draw out of 360 movement");
			}
			other = holstered;
			other.featureEnabled = false;
			Check(!keeps360(other), "With the setting off a draw faces the camera");
		}

		// 4. Moving crosshair snap-alignment after exiting Lowered-360 while running toward camera (180 deg off-axis):
		{
			constexpr float dt = 1.0f / 60.0f;
			const float camYaw = 0.0f;
			float heading = kPi;  // Facing South (running toward camera)
			bool overshot = false;
			float prevAbsErr = std::abs(WrapPi(camYaw - heading));
			for (int i = 0; i < 24; ++i) {  // 400ms
				const float w = ComputeCombatStationaryAimAngVel(
					camYaw, heading, /*vanillaAngVelZ=*/0.0f, dt,
					/*isAimingOrDrawing=*/true, /*isFreeOrbiting=*/false,
					/*inputMag=*/1.0f, /*speedMps=*/4.25f,
					/*allowMovingSnap=*/true, /*maxCatchUpRateRadS=*/12.0f);
				Check(std::abs(w) <= 12.001f, "Moving combat snap catch-up respects 12 rad/s cap");
				heading = Wrap2Pi(heading + w * dt);
				const float absErr = std::abs(WrapPi(camYaw - heading));
				if (absErr > prevAbsErr + 1e-4f) overshot = true;
				prevAbsErr = absErr;
			}
			Check(!overshot, "Moving 180-deg Lowered-360 -> Combat snap converges monotonically with zero overshoot");
			Check(std::abs(WrapPi(camYaw - heading)) < 0.06f,
				"Moving 180-deg Lowered-360 -> Combat snap aligns character onto crosshair within 400ms");
		}

		// 5. ControlMap combat input defaults & separation from movement-change notifications.
		{
			const auto defs = ActionBindingTable::MakeDefaults();
			Check(defs.MatchButton(BindingDevice::kMouse, 0u) == ActionBit(Action::kPrimaryAttack),
				"Default Mouse LMB (0) maps to PrimaryAttack");
			Check(defs.MatchButton(BindingDevice::kMouse, 1u) == ActionBit(Action::kSecondaryAttack),
				"Default Mouse RMB (1) maps to SecondaryAttack");
			Check(defs.MatchButton(BindingDevice::kKeyboard, 0x56u) == ActionBit(Action::kMelee),
				"Default Keyboard V (0x56) maps to Melee");
			Check(defs.MatchButton(BindingDevice::kKeyboard, 0x47u) == ActionBit(Action::kAltAttack),
				"Default Keyboard G (0x47) maps to AltAttack");
			Check(defs.MatchButton(BindingDevice::kGamepad, 0x000Au) == ActionBit(Action::kPrimaryAttack),
				"Default Gamepad RT (0x000A) maps to PrimaryAttack");
			Check(defs.MatchButton(BindingDevice::kGamepad, 0x0009u) == ActionBit(Action::kSecondaryAttack),
				"Default Gamepad LT (0x0009) maps to SecondaryAttack");
			Check(defs.MatchButton(BindingDevice::kGamepad, 0x0080u) == ActionBit(Action::kMelee),
				"Default Gamepad RThumb (0x0080) maps to Melee");
			Check(defs.MatchButton(BindingDevice::kGamepad, 0x0200u) == ActionBit(Action::kAltAttack),
				"Default Gamepad RB (0x0200) maps to AltAttack");

			HeldActionTracker tracker;
			Check(!tracker.Update(BindingDevice::kMouse, 1u, ActionBit(Action::kSecondaryAttack), true),
				"Pressing SecondaryAttack (Aim) updates held state without falsely marking WASD moveChanged");
			Check(tracker.IsHeld(Action::kSecondaryAttack), "SecondaryAttack reports held while pressed");
			(void)tracker.Update(BindingDevice::kMouse, 1u, ActionBit(Action::kSecondaryAttack), false);
			Check(!tracker.IsHeld(Action::kSecondaryAttack), "Releasing SecondaryAttack clears held state cleanly");
		}
	}
	void TestFirstPersonPose()
	{
		using namespace OSF::Locomotion::Animation;
		LocomotionGateInput in{};
		in.driverEnabled = in.enableMotionMatching = in.enableCombatLocomotion = in.directionalEnabled = true;
		in.holsteredBankLoaded = in.combatBankLoaded = in.hasPlayer = true;
		in.isFirstPerson = true;
		Check(EvaluateBankGate(in).targetBankMode == BankMode::kNone, "First person stays native without the pose lease");

		in.firstPersonPose = true;
		for (const std::uint8_t weapon : { std::uint8_t{ 0 }, std::uint8_t{ 3 } }) {
			in.weaponState = weapon;
			const auto bank = EvaluateBankGate(in);
			const auto gate = EvaluateLocomotionGate(in, bank, {}, false, true);
			Check(gate.wantsActive && bank.targetBankMode == BankMode::kHolsteredStrafeFullBody && !bank.lowerBodyOnly,
				"The first-person pose drives the full strafe pose, armed or not");
			Check(!gate.allow360Smooth && !gate.allowCombatSmooth && !gate.allowDirectionalStops,
				"The first-person pose never authorizes third-person movement");
		}
		in.externalLeaseMask = kOSFLease_FirstPersonPose | kOSFLease_YieldFullBodyPose;
		Check(EvaluateBankGate(in).targetBankMode == BankMode::kNone, "A full-body action takes over the first-person pose");
		in.externalLeaseMask = kOSFLease_FirstPersonPose;
		for (const std::uint8_t weapon : { std::uint8_t{ 0 }, std::uint8_t{ 3 } }) {
			in.weaponState = weapon;
			in.isScannerOpen = true;
			const auto bank = EvaluateBankGate(in);
			const auto gate = EvaluateLocomotionGate(in, bank, {}, false, true);
			Check(gate.wantsActive && bank.targetBankMode == BankMode::kHolsteredStrafeFullBody && !bank.lowerBodyOnly,
				"The scanner keeps the full first-person pose, armed or not");
			Check(!gate.allow360Smooth && !gate.allowCombatSmooth && !gate.allowDirectionalStops,
				"The scanner never authorizes third-person movement in first person");
			in.isScannerOpen = false;
		}
		in.isSittingOrSleeping = true;
		Check(EvaluateBankGate(in).targetBankMode == BankMode::kNone, "No clip plays while the player sits");
	}

	void TestFurniturePose()
	{
		using namespace OSF::Locomotion::Animation;
		using In = LocomotionGateInput;
		using enum OSF::Locomotion::State::FurnitureStage;
		const auto thirdPerson = [](auto change) {
			In in{ .driverEnabled = true, .enableMotionMatching = true, .isSittingOrSleeping = true, .furnitureStage = kSeated,
				.externalLeaseMask = kOSFLease_FirstPersonPose };
			change(in);
			return EvaluateFurniturePose(in, EvaluateBankGate(in));
		};
		const auto firstPerson = [&](auto change) {
			return thirdPerson([&](In& in) {
				in.isFirstPerson = in.firstPersonPose = true;
				change(in);
			});
		};
		const auto asIs = [](In&) {};
		Check(thirdPerson(asIs) == FurniturePose::kCapture, "Sitting in third person records the pose, whichever camera shows it");
		Check(firstPerson(asIs) == FurniturePose::kHold, "First person holds the pose the player sat in");
		Check(thirdPerson([](In& in) { in.furnitureStage = kSittingDown; }) == FurniturePose::kCapture,
			"The way into the seat is recorded, because first person returns with the seated state");
		Check(firstPerson([](In& in) { in.furnitureStage = kSittingDown; }) == FurniturePose::kKeep,
			"Nothing is held before the player is seated");
		Check(firstPerson([](In& in) { in.starfieldShowsBody = true; }) == FurniturePose::kKeep,
			"Starfield animates the body in a pilot seat");
		Check(thirdPerson([](In& in) { in.externalLeaseMask = 0u; }) == FurniturePose::kKeep, "Nothing is recorded without the pose lease");
		Check(thirdPerson([](In& in) { in.isFirstPerson = true; }) == FurniturePose::kKeep,
			"A model that Starfield no longer animates is not recorded");
		for (const auto& view : { +[](In& in) { in.isFirstPerson = in.firstPersonPose = true; }, +[](In&) {} }) {
			for (const auto stage : { kNone, kGettingUp }) {
				Check(thirdPerson([&](In& in) { view(in); in.furnitureStage = stage; }) == FurniturePose::kForget, "Getting up drops the pose");
			}
			Check(thirdPerson([&](In& in) { view(in); in.osfBlocksLocomotion = true; }) == FurniturePose::kKeep &&
			      thirdPerson([&](In& in) { view(in); in.fullBodyActionHeld = true; }) == FurniturePose::kKeep &&
			      thirdPerson([&](In& in) { view(in); in.externalLeaseMask |= kOSFLease_YieldFullBodyPose; }) == FurniturePose::kKeep &&
			      thirdPerson([&](In& in) { view(in); in.enableMotionMatching = false; }) == FurniturePose::kKeep,
				"Scenes, full-body actions and other plugins pose a seated player themselves");
		}
	}

	void TestFirstPersonInteractions()
	{
		InteractionYieldGuard guard;
		const auto standing = guard.Update({ .nowSec = 1.0, .firstPersonPose = true, .animObjActive = true,
			.powerCastActive = true, .staggered = true });
		Check(!standing.fullBodyActionHeld && !standing.YieldsUpperBody(),
			"Items, powers and staggers keep the first-person pose");
		Check(guard.Update({ .nowSec = 1.1, .animObjActive = true }).YieldsUpperBody(),
			"The same item hands back the arms once the view is third person");
		using Input = InteractionYieldGuard::Input;
		for (const auto& action : { Input{ .furnitureExit = true }, Input{ .pairedAnim = true },
				 Input{ .paralyzed = true }, Input{ .bleedingOut = true } }) {
			auto in = action;
			in.nowSec = 1.2;
			in.firstPersonPose = true;
			Check(InteractionYieldGuard{}.Update(in).fullBodyActionHeld, "Actions that move the view still end the first-person pose");
		}
	}

	void TestPairedAnimationHandoff()
	{
		using namespace OSF::Locomotion::Animation;
		InteractionYieldGuard guard;
		LocomotionGateInput in{};
		in.driverEnabled = in.enableMotionMatching = in.directionalEnabled = true;
		in.holsteredBankLoaded = in.isThirdPerson = in.rawHasMoveInput = true;
		in.smoothedSpeedXY = 5.0f;
		const auto step = [&](double nowSec, bool pairedActive) {
			in.isPairedAnim = pairedActive;
			in.fullBodyActionHeld = guard.Update({ .nowSec = nowSec, .pairedAnim = pairedActive }).fullBodyActionHeld;
			return EvaluateLocomotionGate(in, EvaluateBankGate(in), {}, false, true);
		};
		const auto before = step(0.9, false);
		Check(before.wantsActive && before.allow360Smooth && before.facingBlockers == 0u,
			"Ordinary running starts immediately with no active pair");
		const auto active = step(1.0, true);
		Check(!active.wantsActive && !active.allow360Smooth && active.facingBlockers == kBlockPairedAnimation,
			"Movement input cannot take over an active paired animation");
		const auto ending = step(1.1, false);
		Check(!ending.wantsActive && ending.facingBlockers == kBlockInteractionEnd,
			"Leaving the pair keeps the short full-body hold");
		const auto running = step(1.21, false);
		Check(running.wantsActive && running.allow360Smooth && running.facingBlockers == 0u,
			"Motion matching and 360 movement resume together after the hold");
	}

	void TestFacingBlockers()
	{
		using namespace OSF::Locomotion::Animation;
		const auto blockers = [](auto change) {
			LocomotionGateInput in{};
			in.driverEnabled = in.enableMotionMatching = in.directionalEnabled = in.holsteredBankLoaded = in.isThirdPerson = true;
			change(in);
			return EvaluateLocomotionGate(in, EvaluateBankGate(in), {}, false, true).facingBlockers;
		};
		using In = LocomotionGateInput;
		Check(blockers([](In&) {}) == 0u, "Ordinary running has no facing blocker");
		Check(blockers([](In& in) { in.isInCover = true; }) == kBlockCover &&
		      blockers([](In& in) { in.isMantling = true; }) == kBlockMantle &&
		      blockers([](In& in) { in.isClimbingLadder = true; }) == kBlockLadder &&
		      blockers([](In& in) { in.isZeroG = true; }) == kBlockZeroG, "Each traversal names itself");
		Check(blockers([](In& in) { in.fullBodyActionHeld = in.isPairedAnim = true; }) == kBlockPairedAnimation &&
		      blockers([](In& in) { in.fullBodyActionHeld = in.isParalyzed = true; }) == kBlockParalysis &&
		      blockers([](In& in) { in.fullBodyActionHeld = in.isStaggered = in.isBleedingOut = true; }) == (kBlockStagger | kBlockBleedout) &&
		      blockers([](In& in) { in.fullBodyActionHeld = true; }) == kBlockInteractionEnd,
			"A full-body action names its causes, or the hold that outlasts them");
		Check(blockers([](In& in) { in.animObjHeld = true; }) == kBlockAnimatedObject &&
		      blockers([](In& in) { in.animObjHeld = in.rawHasMoveInput = true; }) == 0u,
			"An animated object blocks facing only while standing");
		Check(FacingHandoff{ .seated = true, .animation = kBlockCover, .movementLease = true }.Blockers() ==
			(kBlockSeated | kBlockCover | kBlockMovementLease), "Movement and animation blockers combine");

		Check(FacingBlockerNames(0u) == "none" && FacingBlockerNames(kBlockCover | kBlockSeated) == "seated, cover",
			"Blockers read as a list");
		for (std::uint32_t bit = 1u; bit <= kAllFacingBlockers; bit <<= 1u) {
			Check(FacingBlockerNames(bit) != "none", "Every blocker has a name");
		}
	}

	void TestBlockedRunWatch()
	{
		constexpr std::uint64_t kFrameNs = 20'000'000;
		constexpr auto kFrames = static_cast<int>(BlockedRunWatch::kLimitNs / kFrameNs);
		std::uint64_t now = 1;
		BlockedRunWatch watch;
		const auto run = [&](int frames, bool active, bool running, std::uint32_t blockers) {
			int reports = 0;
			for (int i = 0; i < frames; ++i) reports += watch.Update(now += kFrameNs, active, running, blockers);
			return reports;
		};
		Check(run(kFrames * 3, true, true, 0u) == 0, "Working 360 movement is never reported");
		Check(run(kFrames - 1, false, true, kBlockCover) == 0 && run(1, false, true, kBlockCover) == 1,
			"Ten seconds of blocked running is reported");
		Check(run(kFrames * 3, false, true, kBlockCover) == 0, "The same cause is reported once");
		Check(run(kFrames, false, true, kBlockCover | kBlockStagger) == 1, "A second cause is reported too");

		watch.Reset();
		Check(run(1 + kFrames / 2, false, true, kBlockCover) == 0 && run(kFrames * 3, false, false, kBlockCover) == 0 &&
		      run(kFrames / 2, false, true, kBlockCover) == 1, "Standing still neither counts nor clears short runs");
		watch.Reset();
		Check(run(kFrames - 5, false, true, kBlockSlide) == 0 && run(1, true, true, 0u) == 0 &&
		      run(kFrames - 5, false, true, kBlockSlide) == 0, "A moment of 360 movement starts the count again");
		watch.Reset();
		(void)watch.Update(now, false, true, kBlockCover);
		Check(!watch.Update(now += BlockedRunWatch::kLimitNs * 6, false, true, kBlockCover), "A load or hitch is not running");
	}

	void TestLocomotionGate()
	{
		using namespace OSF::Locomotion::Animation;
		auto makeBase = []() {
			LocomotionGateInput in{};
			in.driverEnabled = true;
			in.enableMotionMatching = true;
			in.enableCombatLocomotion = true;
			in.directionalEnabled = true;
			in.holsteredBankLoaded = true;
			in.combatBankLoaded = true;
			in.hasPlayer = true;
			in.hasAuthVelocity = true;
			in.isThirdPerson = true;
			return in;
		};
		const AirborneStepResult groundedAir{};

		// 1. Holstered 360 grounded exploration
		{
			const auto in = makeBase();
			const auto bank = EvaluateBankGate(in);
			Check(bank.baseCommon && bank.targetBankMode == BankMode::kHolsteredFullBody && !bank.combatMode && !bank.lowerBodyOnly,
				"LocomotionGate selects HolsteredFullBody in third-person 360 mode");
			Check(EvaluateWallProbeAllowed(in, bank, false),
				"LocomotionGate allows wall probe during grounded HolsteredFullBody");
			const auto gate = EvaluateLocomotionGate(in, bank, groundedAir, false, true);
			Check(gate.wantsActive && gate.allow360Smooth && gate.allowCombatSmooth && !gate.realNativeOverride && gate.allowDirectionalStops,
				"LocomotionGate authorizes 360 SmoothMover, directional stops and the strafe of a weapon drawn next frame");
			Check(std::string_view(gate.yieldReason) == "none", "Active gate reports yieldReason 'none'");
		}

		// 2. Holstered with 360 disabled falls back to HolsteredStrafeFullBody
		{
			auto in = makeBase();
			in.directionalEnabled = false;
			const auto bank = EvaluateBankGate(in);
			Check(bank.targetBankMode == BankMode::kHolsteredStrafeFullBody && bank.combatMode && !bank.lowerBodyOnly,
				"LocomotionGate selects HolsteredStrafeFullBody when 360 is disabled");
			const auto gate = EvaluateLocomotionGate(in, bank, groundedAir, false, true);
			Check(gate.wantsActive && !gate.allow360Smooth && gate.allowCombatSmooth && !gate.allowDirectionalStops,
				"HolsteredStrafeFullBody authorizes combat SmoothMover without 360 stops");
		}

		// 3. Weapon-drawn raised vs lowered-360 pre-authorizes paired SmoothMover mode
		{
			auto in = makeBase();
			in.weaponState = 3;
			const auto bankCombat = EvaluateBankGate(in);
			Check(bankCombat.targetBankMode == BankMode::kCombatLowerBody && bankCombat.combatMode && bankCombat.lowerBodyOnly,
				"Raised weapon selects CombatLowerBody");
			const auto gateCombat = EvaluateLocomotionGate(in, bankCombat, groundedAir, false, true);
			Check(gateCombat.wantsActive && gateCombat.allowCombatSmooth && gateCombat.allow360Smooth,
				"Grounded CombatLowerBody pre-authorizes paired 360 SmoothMover for zero-gap transitions");

			in.loweredWeapon360Active = true;
			const auto bankLowered = EvaluateBankGate(in);
			Check(bankLowered.targetBankMode == BankMode::kWeaponLowered360LowerBody && !bankLowered.combatMode && bankLowered.lowerBodyOnly,
				"Lowered weapon selects WeaponLowered360LowerBody");
			const auto gateLowered = EvaluateLocomotionGate(in, bankLowered, groundedAir, false, true);
			Check(gateLowered.wantsActive && gateLowered.allow360Smooth && gateLowered.allowCombatSmooth,
				"Grounded WeaponLowered360LowerBody pre-authorizes paired combat SmoothMover");
		}

		// Fists and a lowered one-handed melee weapon travel like any other weapon, but the clips pose the arms too.
		{
			for (const bool lowered : { false, true }) {
				auto armed = makeBase();
				armed.weaponState = 3;
				armed.loweredWeapon360Active = lowered;
				auto fists = armed;
				fists.freeArms = true;
				const auto armedBank = EvaluateBankGate(armed);
				const auto fistsBank = EvaluateBankGate(fists);
				Check(fistsBank.targetBankMode == (lowered ? BankMode::kHolsteredFullBody : BankMode::kHolsteredStrafeFullBody) &&
				      !fistsBank.lowerBodyOnly && fistsBank.combatMode == armedBank.combatMode,
					"Fists use the full-body clips of the same movement");
				const auto armedGate = EvaluateLocomotionGate(armed, armedBank, groundedAir, false, true);
				const auto fistsGate = EvaluateLocomotionGate(fists, fistsBank, groundedAir, false, true);
				Check(fistsBank.movementMode == armedBank.movementMode && fistsGate.wantsActive &&
				      fistsGate.allow360Smooth == armedGate.allow360Smooth &&
				      fistsGate.allowCombatSmooth == armedGate.allowCombatSmooth &&
				      fistsGate.allowDirectionalStops == armedGate.allowDirectionalStops &&
				      fistsGate.facingBlockers == armedGate.facingBlockers,
					"Fists travel exactly like any other drawn weapon");
				Check(!EvaluateWallProbeAllowed(fists, fistsBank, false), "Fists do not brace against walls");

				fists.enableMotionMatching = false;
				Check(EvaluateBankGate(fists).targetBankMode == BankMode::kNone, "Fists stay native with motion matching off");
				fists.enableMotionMatching = true;
				fists.enableCombatLocomotion = false;
				Check(EvaluateBankGate(fists).targetBankMode == BankMode::kNone, "Fists stay native with combat footwork off");
			}
		}

		// 4. Aimed Starborn Power cast forces holstered target-strafe and sets allowPowerTargetAim
		{
			auto in = makeBase();
			in.isPowerTargetAim = true;
			in.powerCastHeld = true;
			in.rawHasMoveInput = true;
			const auto bank = EvaluateBankGate(in);
			Check(bank.targetBankMode == BankMode::kHolsteredStrafeFullBody && !bank.stationaryPowerCast,
				"Moving aimed power cast switches holstered player into strafe bank");
			const auto gate = EvaluateLocomotionGate(in, bank, groundedAir, false, true);
			Check(gate.allowPowerTargetAim && gate.facingBlockers == 0u,
				"Moving aimed power cast enables allowPowerTargetAim without interaction-facing block");
		}

		// The hand scanner travels like a lowered weapon: our legs, under the arms that Starfield poses.
		{
			struct Case
			{
				const char*  name;
				std::uint8_t weaponState;
				bool         lowered;
				bool         directional;
				BankMode     expected;
			};
			for (const auto& [name, weaponState, lowered, directional, expected] : {
			         Case{ "Holstered, the scanner keeps 360 movement", 0, false, true, BankMode::kWeaponLowered360LowerBody },
			         Case{ "A lowered weapon keeps 360 movement with the scanner open", 3, true, true, BankMode::kWeaponLowered360LowerBody },
			         Case{ "A raised weapon strafes with the scanner open", 3, false, true, BankMode::kCombatLowerBody },
			         Case{ "With 360 movement off, the scanner strafes", 0, false, false, BankMode::kCombatLowerBody },
			     }) {
				auto in = makeBase();
				in.isScannerOpen = true;
				in.weaponState = weaponState;
				in.loweredWeapon360Active = lowered;
				in.directionalEnabled = directional;
				const bool is360 = expected == BankMode::kWeaponLowered360LowerBody;
				const auto bank = EvaluateBankGate(in);
				const auto gate = EvaluateLocomotionGate(in, bank, groundedAir, false, true);
				Check(bank.targetBankMode == expected && bank.combatMode == !is360 && bank.lowerBodyOnly, name);
				Check(gate.wantsActive && (is360 ? gate.allow360Smooth : gate.allowCombatSmooth) && !gate.realNativeOverride &&
				      gate.facingBlockers == 0u && gate.allowDirectionalStops == is360 &&
				      !EvaluateWallProbeAllowed(in, bank, false) && std::string_view(gate.yieldReason) == "none",
					"The scanner drives the travel, with 360 stops and no wall bracing");

				// Apart from the arms, opening the scanner changes nothing about how the player travels.
				auto closed = in;
				closed.isScannerOpen = false;
				const auto closedBank = EvaluateBankGate(closed);
				const auto closedGate = EvaluateLocomotionGate(closed, closedBank, groundedAir, false, true);
				Check(FullBodyBankMode(bank.movementMode) == FullBodyBankMode(closedBank.movementMode) &&
				      gate.allowCombatSmooth == closedGate.allowCombatSmooth &&
				      gate.allowDirectionalStops == closedGate.allowDirectionalStops,
					"Opening the scanner keeps the same travel");
			}

			auto in = makeBase();
			in.isScannerOpen = true;
			in.isPowerTargetAim = in.powerCastHeld = in.rawHasMoveInput = true;
			const auto cast = EvaluateLocomotionGate(in, EvaluateBankGate(in), groundedAir, false, true);
			Check(cast.allowPowerTargetAim && EvaluateBankGate(in).movementMode == BankMode::kCombatLowerBody,
				"An aimed power still faces its target with the scanner open");
			in.isPowerTargetAim = in.powerCastHeld = false;

			const auto yields = [&](std::string_view reason, const char* message) {
				const auto bank = EvaluateBankGate(in);
				const auto gate = EvaluateLocomotionGate(in, bank, groundedAir, false, true);
				Check(bank.movementMode == BankMode::kNone && !gate.wantsActive &&
				      !gate.allow360Smooth && !gate.allowCombatSmooth && gate.yieldReason == reason, message);
			};
			in.weaponState = 3;
			in.enableCombatLocomotion = false;
			yields("combatLocomotionOff", "The scanner stays native with a drawn weapon and combat footwork off");
			in.weaponState = 0;
			Check(EvaluateBankGate(in).targetBankMode == BankMode::kWeaponLowered360LowerBody,
				"Combat footwork does not control the holstered scanner");
			in.fullBodyActionHeld = true;
			yields("interactionHold", "A full-body action still takes over with the scanner open");
		}

		// Starfield holds a carried object in front of the body. Turning toward travel would swing it around the player.
		{
			const auto camera360 = [](const LocomotionGateInput& in) {
				const auto gate = EvaluateLocomotionGate(in, EvaluateBankGate(in), AirborneStepResult{}, false, true);
				return EvaluateDirectionalGate({
					.enabled = true,
					.inThirdPersonState = true,
					.holstered = in.weaponState == 0,
					.loweredWeapon360 = in.loweredWeapon360Active,
					.facingBlocked = FacingHandoff{ .animation = gate.facingBlockers }.Blocked(),
				});
			};
			for (const std::uint8_t weaponState : { std::uint8_t{ 0 }, std::uint8_t{ 3 } }) {
				auto in = makeBase();
				in.weaponState = weaponState;
				in.loweredWeapon360Active = weaponState != 0;
				in.rawHasMoveInput = true;
				Check(camera360(in).active, "360 movement is on before the grab");

				in.isCarryingObject = true;
				const auto bank = EvaluateBankGate(in);
				const auto gate = EvaluateLocomotionGate(in, bank, groundedAir, false, true);
				const auto strafe = weaponState != 0 ? BankMode::kCombatLowerBody : BankMode::kHolsteredStrafeFullBody;
				Check(bank.targetBankMode == strafe && bank.combatMode, "Carrying an object strafes, armed or not");
				Check(gate.wantsActive && gate.allowCombatSmooth && !gate.realNativeOverride &&
				      gate.facingBlockers == kBlockCarriedObject &&
				      !gate.allowDirectionalStops && !EvaluateWallProbeAllowed(in, bank, false),
					"Carrying an object keeps our strafing travel without 360 stops or wall bracing");
				Check(!camera360(in).active && !camera360(in).wantsScreenSpaceSetting, "Carrying an object faces the camera");

				in.enableMotionMatching = false;
				Check(EvaluateBankGate(in).targetBankMode == BankMode::kNone && !camera360(in).active,
					"Carrying an object faces the camera over vanilla animations too");
				in.enableMotionMatching = true;

				in.isCarryingObject = false;
				Check(camera360(in).active, "360 movement resumes on release");
			}

			auto in = makeBase();
			in.isCarryingObject = true;
			in.combatBankLoaded = false;
			Check(EvaluateBankGate(in).movementMode == BankMode::kNone && !camera360(in).active,
				"Without strafe clips Starfield moves the player with a carried object");
		}

		// 5. Boostpack / Zero-G / native slide yield and external full-body lease
		{
			auto in = makeBase();
			AirborneStepResult boostAir{};
			boostAir.shouldYieldToVanilla = true;
			boostAir.yieldReason = AirborneYieldReason::kBoostPack;
			const auto bank = EvaluateBankGate(in);
			const auto gate = EvaluateLocomotionGate(in, bank, boostAir, false, true);
			Check(!gate.wantsActive && gate.realNativeOverride && gate.blockLowered360Special &&
			      gate.additiveFlightEligible && gate.yieldAirMode == AerialDynamicsMode::kBoost &&
			      std::string_view(gate.yieldReason) == "boostPack",
				"Boostpack yield sets additive flight kBoost and yieldReason 'boostPack'");

			// Native Gymnastics combat slide yields to Starfield and blocks wall probe / lowered-360 / facing overrides.
			auto slideIn = makeBase();
			slideIn.isSliding = true;
			AirborneStepResult slideAir{};
			slideAir.shouldYieldToVanilla = true;
			slideAir.yieldReason = AirborneYieldReason::kSlide;
			const auto bankSlide = EvaluateBankGate(slideIn);
			Check(!EvaluateWallProbeAllowed(slideIn, bankSlide, false),
				"Native slide disables wall probe");
			const auto gateSlide = EvaluateLocomotionGate(slideIn, bankSlide, slideAir, false, true);
			Check(!gateSlide.wantsActive && gateSlide.realNativeOverride && gateSlide.blockLowered360Special &&
			      gateSlide.facingBlockers == kBlockSlide && std::string_view(gateSlide.yieldReason) == "combatSlide",
				"Native combat slide yields cleanly to Starfield");

			// A roll from another mod owns the pose and the travel. Unlike a slide it still turns the body to the camera.
			for (const bool lowered : { false, true }) {
				auto evadeIn = makeBase();
				evadeIn.weaponState = 3;
				evadeIn.loweredWeapon360Active = lowered;
				evadeIn.isEvading = true;
				AirborneStepResult evadeAir{};
				evadeAir.shouldYieldToVanilla = true;
				evadeAir.yieldReason = AirborneYieldReason::kEvade;
				const auto evade = [&] {
					return EvaluateLocomotionGate(evadeIn, EvaluateBankGate(evadeIn), evadeAir, false, true);
				};
				const auto gateEvade = evade();
				Check(!gateEvade.wantsActive && gateEvade.realNativeOverride && gateEvade.blockLowered360Special &&
				      !gateEvade.allow360Smooth && std::string_view(gateEvade.yieldReason) == "evade",
					"A roll hands the pose and the travel to Starfield");
				Check(gateEvade.facingBlockers == 0u && gateEvade.turnForEvade, "A roll still turns the body to the camera");
				Check(!EvaluateWallProbeAllowed(evadeIn, EvaluateBankGate(evadeIn), false), "A roll disables wall probe");
				evadeIn.osfBlocksLocomotion = true;
				Check(!evade().turnForEvade, "A scene keeps the heading during a roll");
				evadeIn.osfBlocksLocomotion = false;
				evadeIn.externalLeaseMask = kOSFLease_YieldFullBodyPose;
				Check(!evade().turnForEvade, "A full-body lease keeps the heading during a roll");
			}
			Check(!gate.turnForEvade && !gateSlide.turnForEvade, "Only a roll turns the body while Starfield moves the player");

			// Zero-G returns the camera and heading to Starfield, holstered or lowered, and 360 resumes on landing.
			for (const std::uint8_t weaponState : { std::uint8_t{ 0 }, std::uint8_t{ 3 } }) {
				auto floatIn = makeBase();
				floatIn.weaponState = weaponState;
				floatIn.loweredWeapon360Active = weaponState != 0;
				const auto cameraGate = [&](const LocomotionGateDecision& gate) {
					return EvaluateDirectionalGate({
						.enabled = true,
						.inThirdPersonState = true,
						.holstered = weaponState == 0,
						.loweredWeapon360 = weaponState != 0,
						.facingBlocked = FacingHandoff{ .animation = gate.facingBlockers }.Blocked(),
					});
				};
				floatIn.isZeroG = true;
				AirborneStepResult floatAir{};
				floatAir.shouldYieldToVanilla = true;
				floatAir.yieldReason = AirborneYieldReason::kZeroG;
				const auto gateFloat = EvaluateLocomotionGate(floatIn, EvaluateBankGate(floatIn), floatAir, false, true);
				const auto cameraFloat = cameraGate(gateFloat);
				Check(gateFloat.realNativeOverride && gateFloat.blockLowered360Special &&
				      !cameraFloat.active && !cameraFloat.wantsScreenSpaceSetting,
					"Zero-G hands the camera and heading back to Starfield");
				Check(gateFloat.yieldAirMode == AerialDynamicsMode::kOff, "Zero-G adds no lean to Starfield's flight pose");

				floatIn.isZeroG = false;
				const auto cameraLanded = cameraGate(
					EvaluateLocomotionGate(floatIn, EvaluateBankGate(floatIn), groundedAir, false, true));
				Check(cameraLanded.active && cameraLanded.wantsScreenSpaceSetting, "360 resumes when gravity returns");
			}

			// Full-body external lease disables additive flight and reports externalFullBodyLease
			in.externalLeaseMask = kOSFLease_YieldFullBodyPose;
			const auto bankLease = EvaluateBankGate(in);
			const auto gateLease = EvaluateLocomotionGate(in, bankLease, groundedAir, false, true);
			Check(!gateLease.wantsActive && !gateLease.additiveFlightEligible &&
			      std::string_view(gateLease.yieldReason) == "externalFullBodyLease",
				"External full-body lease yields locomotion, disables additive flight, and reports reason");
		}

		// Vanilla animations keep 360 travel, but Locomotion owns no pose, stop clip or strafe.
		{
			auto in = makeBase();
			in.enableMotionMatching = false;
			auto check = [&](const AirborneStepResult& air, bool smooth, const char* message) {
				const auto bank = EvaluateBankGate(in);
				const auto gate = EvaluateLocomotionGate(in, bank, air, false, true);
				Check(bank.targetBankMode == BankMode::kNone && !EvaluateWallProbeAllowed(in, bank, false) &&
				      !gate.wantsActive && !gate.allowDirectionalStops && !gate.allowCombatSmooth &&
				      !gate.additiveFlightEligible && gate.allow360Smooth == smooth, message);
			};
			check(groundedAir, true, "Vanilla animations keep holstered 360 speeds and style");
			in.weaponState = 3;
			in.loweredWeapon360Active = true;
			check(groundedAir, true, "Vanilla animations keep lowered-weapon 360 speeds and style");
			in.weaponState = 0;
			in.loweredWeapon360Active = false;

			// A native jump must keep Starfield's travel through its landing.
			AirborneController air;
			JumpHandoff handoff;
			AirborneInput airIn{};
			airIn.jumpAnimations = false;
			airIn.hasSyncJumpState = true;
			airIn.syncJumpState = 1;
			const auto jump = air.Update({}, airIn, -1, 0.0f, {}, &handoff);
			Check(jump.yieldReason == AirborneYieldReason::kNativeJump, "Vanilla animations keep the native jump");
			check(jump, false, "A native jump keeps Starfield's travel");

			in.externalLeaseMask = kOSFLease_YieldMovement;
			check(groundedAir, false, "A movement lease stops 360 travel over vanilla animations");
			in.externalLeaseMask = 0;
			in.isScannerOpen = true;
			check(groundedAir, true, "The scanner keeps 360 travel over vanilla animations");
			in.isScannerOpen = false;
			in.directionalEnabled = false;
			check(groundedAir, false, "Camera-facing movement stays native over vanilla animations");
			in.directionalEnabled = true;
			in.driverEnabled = false;
			check(groundedAir, false, "The master switch stops all movement changes");
		}

		// 6. Diagnostic yield reason priority (disabled, motionMatchingOff, cameraState, boostPack)
		{
			auto in = makeBase();
			in.driverEnabled = false;
			Check(std::string_view(ResolveYieldReason(in, AirborneYieldReason::kNone)) == "disabled(F6)", "Yield reason: disabled");
			in.driverEnabled = true;
			in.enableMotionMatching = false;
			Check(std::string_view(ResolveYieldReason(in, AirborneYieldReason::kNone)) == "motionMatchingOff", "Yield reason: motionMatchingOff");
			in.enableMotionMatching = true;
			in.isThirdPerson = false;
			Check(std::string_view(ResolveYieldReason(in, AirborneYieldReason::kNone)) == "cameraState", "Yield reason: cameraState");
			in.isThirdPerson = true;
			in.isScannerOpen = true;
			Check(std::string_view(ResolveYieldReason(in, AirborneYieldReason::kBoostPack)) == "boostPack",
				"An open scanner does not hide the real yield reason");
		}
	}

	// Uses a weapon on the run. Starfield raises it and asks for 5 m/s, or for less during an aim.
	void TestWeaponKeepsPace()
	{
		constexpr double kFrame = 1.0 / 60.0;
		struct Span
		{
			double from = 0.0;
			double to = 0.0;
			[[nodiscard]] bool Holds(double t) const { return t >= from && t < to; }
		};
		struct Scene
		{
			double            drawsAt = -10.0;
			double            lowersAt = -10.0;
			std::vector<Span> busy{};   // Swaps and reloads.
			std::vector<Span> shots{};
			std::vector<Span> aims{};
			float             nativeMps = 5.0f;
			float             aimedMps = 2.5f;
			float             shotMps = 0.0f;       // Starfield's speed in an attack, if it differs.
			double            walksFrom = 100.0;    // The walk toggle.
			float             jogMps = kJogSpeedMps;
			float             walkMps = kWalkSpeedMps;
			bool              lowered360 = true;
			bool              ownPace = true;
		};
		struct Range
		{
			float slowest = 100.0f;
			float fastest = 0.0f;
			float last = 0.0f;

			[[nodiscard]] bool Keeps(float mps) const { return slowest > mps - 0.1f && fastest < mps + 0.1f; }
		};
		const auto run = [](const Scene& scene) {
			const SmoothMover::Config cfg{};
			GaitSpeedResolver resolver;
			SmoothMover mover;
			LoweredWeapon360Controller lowered;
			bool fighting = false;
			bool walking = false;
			Range range{};
			for (double t = -2.0; t < 6.0; t += kFrame) {
				const auto during = [t](const std::vector<Span>& spans) {
					return std::ranges::any_of(spans, [t](const Span& span) { return span.Holds(t); });
				};
				const std::uint8_t weaponState = t < scene.drawsAt ? 0u : (t < scene.drawsAt + 0.12 ? 2u : 3u);
				const bool busy = during(scene.busy), firing = during(scene.shots), aiming = during(scene.aims);
				const bool down = weaponState == 3u && t >= scene.lowersAt && !busy && !firing && !aiming;
				const auto carried = lowered.Update({
					.nowSec = 10.0 + t, .featureEnabled = scene.lowered360, .inThirdPerson = true, .weaponState = weaponState,
					.fighting = fighting, .isWeaponLowered = down, .aimHeld = aiming, .attackHeld = firing, .handlingWeapon = busy,
				});
				const bool free360 = carried.active || weaponState == 0u;
				fighting = carried.fighting;
				const float native = aiming ? scene.aimedMps : firing && scene.shotMps > 0.0f ? scene.shotMps :
					t >= scene.walksFrom ? kVanillaWalkSpeedMps : scene.nativeMps;
				const auto pace = resolver.Resolve({ .inputMag = 1.0f, .holstered = weaponState == 0u, .fighting = fighting,
					.walking = walking, .vanillaOutSpeed = native, .walkSpeedMps = scene.walkMps, .jogSpeedMps = scene.jogMps });
				walking = pace.walking;
				if (free360) {
					(void)mover.Step(0.0f, 1.0f, pace.sprinting, pace.walkMode, 0.0f, 0.0f, static_cast<float>(kFrame), cfg, false, {},
						pace.effectiveSpeedScale, pace.SpeedOverride());
				} else {
					(void)mover.StepStrafe(0.0f, 1.0f, scene.ownPace ? DrawnSpeed(native, pace) : native,
						0.0f, static_cast<float>(kFrame), cfg);
				}
				if (t < 0.0) continue;
				range.slowest = std::min(range.slowest, mover.Speed());
				range.fastest = std::max(range.fastest, mover.Speed());
				range.last = mover.Speed();
			}
			return range;
		};
		constexpr double kNever = 100.0;

		Check(run({ .drawsAt = 0.0, .lowersAt = 0.79, .lowered360 = false, .ownPace = false }).fastest > 4.7f,
			"Starfield's speed alone rushes the player through a draw");
		for (const bool lowered360 : { false, true }) {
			// Recorded draws lower the weapon after 0.79 to 1.36 s. Some weapons stay up.
			for (const double lowersAt : { 0.79, 1.36, kNever }) {
				Check(run({ .drawsAt = 0.0, .lowersAt = lowersAt, .lowered360 = lowered360 }).Keeps(kJogSpeedMps), "A draw on the move keeps the jog's pace");
			}
			for (const double busySec : { 0.5, 0.9, 3.5 }) {
				Check(run({ .busy = { { 0.0, busySec } }, .lowered360 = lowered360 }).Keeps(kJogSpeedMps), "A swap or reload on the move keeps the jog's pace");
			}
		}
		Check(run({ .shots = { { 0.0, 0.1 }, { 0.4, 0.5 }, { 2.0, 3.5 } } }).Keeps(kJogSpeedMps), "Shooting from the hip keeps the jog's pace");
		Check(run({ .busy = { { 0.3, 2.8 } }, .shots = { { 0.0, 0.2 }, { 3.0, 3.1 } } }).Keeps(kJogSpeedMps), "A reload in a fight keeps the jog's pace");

		// Aims slow the player to 2.2 to 3.2 m/s, on either side of the speed that means walking.
		for (const float aimedMps : { 2.2f, 2.5f, 3.2f }) {
			const auto aim = run({ .aims = { { 0.5, 2.5 } }, .aimedMps = aimedMps });
			Check(std::abs(aim.slowest - aimedMps) < 0.1f && aim.fastest < kJogSpeedMps + 0.1f, "An aim slows the player as Starfield does and never rushes them");
			Check(run({ .aims = { { 0.5, 2.5 } }, .aimedMps = aimedMps, .jogMps = 2.0f }).Keeps(2.0f), "An aim never rushes a slow jog");
		}

		// A walk toggle. Starfield walks at 1.09 m/s and we at 1.69.
		for (const bool lowered360 : { false, true }) {
			Check(run({ .drawsAt = 0.0, .lowersAt = 0.79, .nativeMps = 1.09f, .lowered360 = lowered360 }).Keeps(kWalkSpeedMps), "A draw on the move keeps the walk's pace");
			Check(run({ .busy = { { 0.0, 0.9 } }, .nativeMps = 1.09f, .lowered360 = lowered360 }).Keeps(kWalkSpeedMps), "A swap or reload on the move keeps the walk's pace");
			for (const float walkMps : { 0.7f, kWalkSpeedMps }) {
				Check(run({ .shots = { { 0.0, 0.1 }, { 1.0, 1.1 }, { 2.0, 3.0 } }, .nativeMps = 1.09f, .walkMps = walkMps,
					.lowered360 = lowered360 }).Keeps(walkMps), "Shooting from the hip keeps the walk's pace");
			}
			for (const float aimedMps : { 1.09f, 2.2f, 2.5f, 3.2f }) {
				Check(run({ .aims = { { 0.5, 2.5 } }, .nativeMps = 1.09f, .aimedMps = aimedMps, .lowered360 = lowered360 }).Keeps(kWalkSpeedMps),
					"An aim or a block keeps the walk's pace");
			}
			Check(std::abs(run({ .aims = { { 0.0, 0.5 } }, .walksFrom = 3.0, .lowered360 = lowered360 }).last - kWalkSpeedMps) < 0.1f,
				"The walk toggle walks at the player's pace once an earlier fight is over");
		}
		Check(run({ .shots = { { 0.0, 0.5 } }, .shotMps = 0.5f }).slowest < 0.6f, "Starfield can still slow an attack to a crawl");

		GaitSpeedResolver resolver;
		const auto pace = [&](float stick, float nativeFullMps) {
			resolver.Reset();
			return DrawnSpeed(nativeFullMps * stick, resolver.Resolve({ .inputMag = stick, .usingGamepadStick = true, .holstered = false,
				.fighting = true, .vanillaOutSpeed = nativeFullMps * stick }));
		};
		float before = 0.0f;
		for (float stick = 0.1f; stick <= 1.0f; stick += 0.05f) {
			const float speed = pace(stick, 5.0f);
			Check(speed >= before && speed <= kJogSpeedMps + 0.01f, "Pushing the stick further never slows a raised weapon");
			Check(pace(stick, 2.4f) <= 2.4f * stick + 0.01f, "An aim slows every push of the stick");
			before = speed;
		}
		Check(DrawnSpeed(5.0f, {}) == 5.0f, "Without a pace of ours, Starfield's speed stands");

		// Starfield sneaks at 1.74 m/s, or at 0.72 with the walk toggle and 0.81 in an aim.
		bool walking = false;
		const auto sneak = [&](float nativeMps, bool fighting) {
			const auto pace = resolver.Resolve({ .inputMag = 1.0f, .sneaking = true, .holstered = false,
				.fighting = fighting, .walking = walking, .vanillaOutSpeed = nativeMps });
			walking = pace.walking;
			return DrawnSpeed(nativeMps, pace);
		};
		Check(sneak(1.74f, false) == 2.0f && sneak(1.74f, true) == 2.0f && sneak(0.81f, true) == 0.81f, "A fight keeps the sneaking pace and an aim slows it");
		Check(sneak(0.72f, false) == 1.35f && sneak(0.72f, true) == 1.35f && sneak(0.81f, true) == 1.35f, "A fight keeps a sneaking walk's pace");

		const auto walks = [&](float stick, float nativeMps) {
			return resolver.Resolve({ .inputMag = stick, .holstered = false, .fighting = true, .walking = true, .vanillaOutSpeed = nativeMps }).walking;
		};
		Check(walks(0.0f, 1.09f) && walks(1.0f, 0.0f), "Standing still or held in place in a fight does not forget the walk toggle");
		Check(!walks(1.0f, 4.4f), "Starfield's run in a fight means the walk toggle is off");

		Check(!StillFighting(false, 3u, false, false), "A weapon that Starfield raised is not a fight");
		Check(StillFighting(false, 3u, false, true) && StillFighting(true, 3u, false, false), "A fight lasts until the weapon is down again");
		Check(!StillFighting(true, 3u, true, false) && !StillFighting(true, 0u, false, false), "Lowering or holstering the weapon ends the fight");
	}

	// Aims, lets go and runs off. Starfield keeps the gun up for ten seconds after the aim unless it is asked to lower it,
	// and then blends it down.
	void TestGunLowersOnTheMove()
	{
		struct Run
		{
			int    requests = 0;
			double loweredAt = -1.0;  // Starfield's arms are down.
			double heldAt = -1.0;     // Our arms take the gun.
		};
		constexpr double kAimEnds = 1.0;
		constexpr double kStarfieldWaitSec = 10.0;
		const auto aimThenMove = [](double movesAt, double untilSec, bool accepts, double shotEverySec = 0.0) {
			LoweredWeapon360Controller lowered;
			RaisedGunRelease raisedGun;
			InteractionYieldGuard arms;
			Run run{};
			bool fighting = false;
			std::int32_t pose = 0;
			double relaxesAt = 1e9;
			for (double t = 0.0; t < untilSec; t += 1.0 / 60.0) {
				const bool aiming = t > 0.3 && t < kAimEnds;
				const bool moving = t >= movesAt;
				const bool firing = shotEverySec > 0.0 && t < 5.0 && std::fmod(t, shotEverySec) < 0.08;
				if (aiming || firing) {
					pose = 1;
					relaxesAt = t + kStarfieldWaitSec;
				}
				if (t >= relaxesAt) pose = 0;
				const bool raised = OSF::Locomotion::Animation::IsGunPoseRaised(pose);
				const auto carried = lowered.Update({
					.nowSec = 10.0 + t, .featureEnabled = true, .inThirdPerson = true, .weaponState = 3u,
					.fighting = fighting, .isWeaponLowered = !aiming, .aimHeld = aiming, .attackHeld = firing,
				});
				const bool free360 = carried.active;
				fighting = carried.fighting;
				if (raisedGun.Update(10.0 + t, free360 && carried.atRest && raised && moving, firing)) {
					++run.requests;
					if (accepts) relaxesAt = t;
				}
				if (t > kAimEnds && !raised && run.loweredAt < 0.0) run.loweredAt = t;
				const auto yield = arms.Update({
					.nowSec = 10.0 + t, .freeArms = free360, .armsBusy = aiming || (free360 && raised),
					.weaponAtRest = carried.atRest, .armsSwinging = moving,
				});
				if (t > kAimEnds && free360 && !yield.armsHeld && run.heldAt < 0.0) run.heldAt = t;
			}
			return run;
		};
		constexpr double kStarfieldBlendSec = 0.5;

		const auto running = aimThenMove(0.0, 5.0, true);
		Check(running.requests == 1 && running.loweredAt < kAimEnds + 0.6, "A gun comes down as soon as 360 movement is back");
		Check(running.heldAt >= running.loweredAt + kStarfieldBlendSec, "Our arms wait until Starfield has lowered the gun");
		const auto later = aimThenMove(3.0, 5.0, true);
		Check(later.requests == 1 && later.loweredAt >= 3.0 && later.loweredAt < 3.1, "A gun stays up until the player runs off");
		const auto standing = aimThenMove(100.0, 13.0, true);
		Check(standing.requests == 0 && standing.loweredAt > kAimEnds + kStarfieldWaitSec - 0.1, "Starfield lowers the gun of a player who stands still");
		const auto shooting = aimThenMove(0.0, 8.0, true, 1.0);
		Check(shooting.requests == 1 && shooting.loweredAt > 4.0 + RaisedGunRelease::kAfterAttackSec, "A gun stays up between single shots on the run");
		const auto refused = aimThenMove(0.0, 5.0, false);
		Check(refused.requests > 1 && refused.requests <= 8 && refused.heldAt < 0.0, "Our arms never hold a gun that is still raised");

		Check(!OSF::Locomotion::Animation::IsGunPoseRaised(0) && OSF::Locomotion::Animation::IsGunPoseRaised(1) && !OSF::Locomotion::Animation::IsGunPoseRaised(2) && OSF::Locomotion::Animation::IsGunPoseRaised(3), "Only ready and alert hold a gun up");
	}

	void TestHudNotices()
	{
		using OSF::Locomotion::State::HudNotices;
		HudNotices notices;
		Check(!notices.Ready() && !notices.Claim(), "Idle HUD needs no task");
		notices.Enqueue("first");
		const auto world = notices.Claim();
		notices.Enqueue("second");
		Check(world && !notices.Claim(), "Only one HUD task may own the batch");
		Check(notices.Finish(world, false).empty() && notices.Ready(), "Inline fallback retries");
		Check(notices.Finish(notices.Claim(), true) == HudNotices::Batch{ "first", "second" },
			"Retry preserves order and consumes notices once");
		notices.Enqueue("old");
		const auto stale = notices.Claim();
		notices.Reset();
		for (int i = 0; i < 10; ++i) notices.Enqueue("current");
		const auto current = notices.Claim();
		Check(!notices.Current(stale) && notices.Finish(stale, true).empty(), "Ignore retired HUD tasks");
		Check(notices.Finish(current, true) == HudNotices::Batch(8, "current") && !notices.Ready(),
			"A retired task cannot steal the next world's bounded batch");
	}

	void TestFirstPersonStopHandoff()
	{
		using Start = FirstPersonControl::Start;
		constexpr float dt = 1.f / 60.f;
		float previousDistance = 100.f;
		for (const float brake : { 1.f, 2.f, 3.f }) {
			const auto cfg = FirstPersonMover::Config::FromFeel(1.f, {}, kJogSpeedMps, { .brake = brake });
			FirstPersonMover mover;
			FirstPersonControl control;
			Check(control.Begin(true, 5.f) == Start::kSeed, "1P takes over from native velocity");
			mover.SyncFromActual(0, 0, 0, kJogSpeedMps);
			const auto jog = mover.Step(0, 1, 0, kJogSpeedMps, false, 1, dt, cfg);
			Check(control.Finish(true, false, jog), "1P owns the moving command");

			// At 60 Hz the second native delta can outlast the 3x stop. At 1x
			// the filtered capsule velocity can still be 0.716 m/s after rest.
			float distance = 0.f;
			float previousSpeed = jog.speed;
			bool stopped = false;
			for (int tick = 0; tick < 12; ++tick) {
				const float native = tick == 0 ? 10.f / 3.f : tick == 1 ? 5.f / 3.f : 0.f;
				const auto start = control.Begin(false, native);
				Check(start != Start::kYield, "1P does not yield to the native release tail");
				if (start == Start::kSeed) {
					mover.SyncFromActual(0, distance, 0, previousSpeed == 0.f ? 0.716f : 0.f);
				} else {
					mover.ObserveCapsulePosition(0, distance, dt);
				}
				const auto out = mover.Step(0, 0, 0, 0, false, 1, dt, cfg);
				const bool apply = control.Finish(false, false, out);
				const float delivered = apply ? out.speed : native;
				Check(delivered <= previousSpeed, "1P committed speed never rebounds after release");
				if (!stopped && out.speed == 0.f) {
					Check(apply, "1P commits the final zero over any residual native delta");
					stopped = true;
				}
				previousSpeed = delivered;
				distance += delivered * dt;
			}
			Check(stopped && previousSpeed == 0.f && !control.Driving(), "1P settles and releases control at idle");
			Check(distance < previousDistance, "1P committed distance decreases at each stronger brake scale");
			previousDistance = distance;
			Check(control.Begin(true, 5.f) == Start::kContinue, "1P restarts from rest without capsule lag");
			Check(!control.Finish(true, true, {}) && control.Begin(true, 5.f) == Start::kSeed,
				"A movement lock drops 1P ownership and allows a fresh seed");
		}

		FirstPersonControl control;
		Check(control.Begin(false, 0.f) == Start::kSeed && !control.Finish(false, false, {}),
			"Idle 1P leaves native movement alone");
		Check(control.Begin(false, 1.f) == Start::kYield, "1P yields immediately to a scripted walk from idle");
		Check(control.Begin(true, 5.f) == Start::kSeed && control.Finish(true, false, { .speed = 1.f }),
			"1P reseeds after a scripted walk");
		for (int i = 0; i < 2; ++i) {
			Check(control.Begin(false, 1.f) == Start::kContinue && control.Finish(false, false, {}),
				"1P absorbs up to two trailing ticks even when the first step reaches zero");
		}
		Check(control.Begin(false, 1.f) == Start::kYield, "1P yields to a sustained scripted walk on tick three");
	}

	void TestFirstPersonAdaptiveMovement()
	{
		using namespace OSF::Locomotion::Config;
		constexpr float dt = 1.0f / 60.0f;

		// 1. Steady travel parity with third-person profiles, styles, SpeedMult, and gamepad/keyboard.
		for (const auto speedProf : { SpeedProfile::kMatched, SpeedProfile::kFastSprint, SpeedProfile::kVanilla }) {
			for (const auto preset : { FeelPreset::kSnappy, FeelPreset::kNatural, FeelPreset::kWeighted }) {
				const auto profile = FeelProfile::MakePreset(preset, speedProf);
				const float styleScale = (preset == FeelPreset::kSnappy) ? 1.10f
					: ((preset == FeelPreset::kWeighted) ? 0.88f : 1.00f);
				const auto fpCfg = FirstPersonMover::Config::FromFeel(
					styleScale, profile.mover.response, profile.mover.jogSpeedMps, {});

				for (const bool pad : { false, true }) {
					for (const float scale : { 0.5f, 1.0f, 1.35f, 2.25f }) {
						for (int gaitIdx = 0; gaitIdx < 3; ++gaitIdx) {
							const bool walk = (gaitIdx == 0);
							const bool sprint = (gaitIdx == 2);
							const float expectedTarget = (walk ? profile.mover.walkSpeedMps
								: (sprint ? profile.mover.sprintSpeedMps : profile.mover.jogSpeedMps)) * scale;
							GaitSpeedResolver resolver;
							const auto gait = resolver.Resolve({
								.inputMag = 1.0f,
								.usingGamepadStick = pad,
								.sprinting = sprint,
								.vanillaOutSpeed = (walk ? 1.09f : (sprint ? 7.75f : 5.00f)) * scale,
								.speedScale = scale,
								.walkSpeedMps = profile.mover.walkSpeedMps,
								.jogSpeedMps = profile.mover.jogSpeedMps,
								.sprintSpeedMps = profile.mover.sprintSpeedMps,
							});
							FirstPersonMover mover;
							for (int i = 0; i < 90; ++i) {
								(void)mover.Step(0.0f, 1.0f, 0.4f, gait.targetSpeedMps,
									gait.movementLocked, gait.effectiveSpeedScale, dt, fpCfg);
							}
							Check(Near(mover.Speed(), expectedTarget, 0.01f),
								"Adaptive 1P matches 3P travel speed across profiles, styles, SpeedMult and input devices");
						}
					}
				}
			}
		}

		// 2. Crisp 1P launch, stop distance (strictly tighter than 3P Natural/Snappy), 90-deg cut, and 180-deg reversal.
		{
			const auto natMatched = FeelProfile::MakePreset(FeelPreset::kNatural, SpeedProfile::kMatched);
			const auto fpCfg = FirstPersonMover::Config::FromFeel(1.0f, natMatched.mover.response, natMatched.mover.jogSpeedMps, {});

			// Launch from rest to Matched Jog (3.83 m/s)
			FirstPersonMover fp;
			float launch90Sec = 0.0f;
			for (int i = 0; i < 60; ++i) {
				const auto out = fp.Step(0.0f, 1.0f, 0.0f, kJogSpeedMps, false, 1.0f, dt, fpCfg);
				if (launch90Sec == 0.0f && out.speed >= 0.90f * kJogSpeedMps) {
					launch90Sec = static_cast<float>(i + 1) * dt;
				}
			}
			Check(launch90Sec > 0.0f && launch90Sec <= 0.16f, "Adaptive 1P jog launch reaches 90% promptly (<= 160 ms)");

			// Stop from Matched Sprint (5.98 m/s): strictly shorter than 3P Natural (2.31 m) & Snappy (0.59 m), no reverse bounce.
			fp.SyncFromActual(0.0f, 0.0f, 0.0f, kSprintSpeedMps);
			float stopDistM = 0.0f;
			float prevVy = kSprintSpeedMps;
			for (int i = 0; i < 60; ++i) {
				const auto out = fp.Step(0.0f, 0.0f, 0.0f, 0.0f, false, 1.0f, dt, fpCfg);
				Check(out.velY >= -1e-5f && out.velY <= prevVy + 1e-5f,
					"Adaptive 1P release brakes monotonically to zero without reversing");
				stopDistM += out.speed * dt;
				prevVy = out.velY;
			}
			Check(Near(fp.Speed(), 0.0f, 1e-4f), "Adaptive 1P settles cleanly to exact 0.0 m/s");
			Check(stopDistM > 0.10f && stopDistM < 0.50f, "Adaptive 1P Matched sprint stop stays tight (< 0.50 m)");

			// 180-deg reversal from Jog (W -> S): removes forward component through zero without 1-frame instant flip.
			fp.SyncFromActual(0.0f, 0.0f, 0.0f, kJogSpeedMps);
			const auto revFrame1 = fp.Step(0.0f, -1.0f, 0.0f, kJogSpeedMps, false, 1.0f, dt, fpCfg);
			Check(revFrame1.reversing && revFrame1.velY > 0.0f && revFrame1.velY < kJogSpeedMps,
				"Adaptive 1P 180-deg reversal brakes forward speed cleanly instead of instant full-speed flip");
			float rev90Sec = 0.0f;
			for (int i = 1; i < 60; ++i) {
				const auto out = fp.Step(0.0f, -1.0f, 0.0f, kJogSpeedMps, false, 1.0f, dt, fpCfg);
				if (rev90Sec == 0.0f && out.velY <= -0.90f * kJogSpeedMps) {
					rev90Sec = static_cast<float>(i + 1) * dt;
				}
			}
			Check(rev90Sec > 0.05f && rev90Sec <= 0.25f, "Adaptive 1P 180-deg reversal reaches 90% reverse speed promptly");

			// 90-deg strafe cut (W -> D): stays within target speed and converges quickly.
			fp.SyncFromActual(0.0f, 0.0f, 0.0f, kJogSpeedMps);
			for (int i = 0; i < 15; ++i) {
				const auto out = fp.Step(1.0f, 0.0f, 0.0f, kJogSpeedMps, false, 1.0f, dt, fpCfg);
				Check(out.speed <= kJogSpeedMps + 1e-3f, "Adaptive 1P 90-deg cut never exceeds target speed");
			}
			Check(fp.VelX() > 0.95f * kJogSpeedMps && std::abs(fp.VelY()) < 0.15f,
				"Adaptive 1P 90-deg strafe converges crisply onto lateral input");
		}

		// 3. Frame-rate invariance across 30/60/120/144 Hz and 200 ms hitch cap (clamped to 50 ms).
		{
			const FirstPersonMover::Config cfg{};
			float dist60 = 0.0f;
			for (const float hz : { 30.0f, 60.0f, 120.0f, 144.0f }) {
				FirstPersonMover fp;
				fp.SyncFromActual(0.0f, 0.0f, 0.0f, kJogSpeedMps);
				const float stepDt = 1.0f / hz;
				const int steps = static_cast<int>(std::lround(hz * 0.40f));
				float dist = 0.0f;
				for (int i = 0; i < steps; ++i) {
					const auto out = fp.Step(0.0f, 0.0f, 0.0f, 0.0f, false, 1.0f, stepDt, cfg);
					dist += out.speed * stepDt;
				}
				if (hz == 60.0f) dist60 = dist;
				if (hz != 30.0f) {
					Check(std::abs(dist - dist60) < 0.04f, "Adaptive 1P stop distance stays consistent across 60/120/144 Hz");
				}
				Check(Near(fp.Speed(), 0.0f, 1e-4f), "Adaptive 1P reaches zero at every refresh rate");
			}

			FirstPersonMover hitchFp;
			const auto hitchOut = hitchFp.Step(0.0f, 1.0f, 0.0f, kSprintSpeedMps, false, 1.0f, 0.25f, cfg);
			Check(hitchOut.speed <= cfg.accelMps2 * cfg.maxStepDtSec + 1e-3f,
				"A 250 ms hitch is capped to maxStepDtSec without launching the player");
		}

		// 4. Surface scaling, movement lock, wall-collision rebase, and teleport guards.
		{
			OSF::Locomotion::SurfaceMotion icy{ .walk = 0.80f, .jog = 0.80f, .sprint = 0.80f, .accel = 0.50f, .turn = 0.50f, .brake = 0.40f };
			const auto icyCfg = FirstPersonMover::Config::FromFeel(1.0f, {}, kJogSpeedMps, icy);
			const auto dryCfg = FirstPersonMover::Config::FromFeel(1.0f, {}, kJogSpeedMps, {});
			FirstPersonMover icyFp, dryFp;
			icyFp.SyncFromActual(0.0f, 0.0f, 0.0f, 3.0f);
			dryFp.SyncFromActual(0.0f, 0.0f, 0.0f, 3.0f);
			float icyDist = 0.0f, dryDist = 0.0f;
			for (int i = 0; i < 60; ++i) {
				icyDist += icyFp.Step(0.0f, 0.0f, 0.0f, 0.0f, false, 1.0f, dt, icyCfg).speed * dt;
				dryDist += dryFp.Step(0.0f, 0.0f, 0.0f, 0.0f, false, 1.0f, dt, dryCfg).speed * dt;
			}
			Check(icyDist > dryDist * 1.8f, "Icy surface modifier lengthens 1P braking distance");

			for (const int hz : { 30, 60, 120, 144 }) {
				float previous = 100.0f;
				for (const float brake : { 1.f, 2.f, 3.f }) {
					const auto cfg = FirstPersonMover::Config::FromFeel(1.f, {}, kJogSpeedMps, { .brake = brake });
					FirstPersonMover mover;
					mover.SeedVelocity(0, 6);
					float distance = 0;
					for (int i = 0; i < hz; ++i) {
						distance += mover.Step(0, 0, 0, 0, false, 1, 1.f / hz, cfg).speed / hz;
					}
					Check(distance < previous && mover.Speed() == 0, "Every accepted braking scale shortens the stop");
					previous = distance;
				}
			}

			FirstPersonMover lockFp;
			lockFp.SyncFromActual(0.0f, 0.0f, 0.0f, 4.0f);
			const auto locked = lockFp.Step(0.0f, 1.0f, 0.0f, 0.0f, /*movementLocked=*/true, 1.0f, dt, dryCfg);
			Check(locked.speed == 0.0f && lockFp.Speed() == 0.0f, "Engine movement lock immediately zeroes 1P velocity");

			FirstPersonMover wallFp;
			wallFp.SyncFromActual(0.0f, 0.0f, 0.0f, kJogSpeedMps);
			for (int i = 0; i < 20; ++i) {
				wallFp.ObserveCapsulePosition(0.0f, 0.0f, dt);
				(void)wallFp.Step(0.0f, 1.0f, 0.0f, kJogSpeedMps, false, 1.0f, dt, dryCfg);
			}
			Check(wallFp.Speed() < 2.2f, "Wall-collision observer bleeds phantom 1P velocity against solid walls");

			wallFp.SyncFromActual(0.0f, 0.0f, 0.0f, 5.0f);
			wallFp.ObserveCapsulePosition(0.0f, 10.0f, dt, /*preserveTeleportVelocity=*/false);
			Check(Near(wallFp.Speed(), 0.0f, 1e-4f), "Unpreserved teleport zeroes 1P velocity");

			wallFp.SyncFromActual(0.0f, 0.0f, 0.0f, 5.0f);
			wallFp.ObserveCapsulePosition(0.0f, 10.0f, dt, /*preserveTeleportVelocity=*/true);
			Check(Near(wallFp.Speed(), 5.0f, 1e-4f), "Preserved Blink teleport retains 1P velocity");
		}

		// Controller velocity is displacement over the engine's step, so it must match the command at any step.
		{
			for (const float engineDt : { 1.0e-4f, 2.0e-4f, 1.0e-3f, 1.0f / 144.0f, 1.0f / 60.0f, 0.1f }) {
				const auto step = ResolveMoveStep(engineDt);
				Check(step && Near(kVanillaSprintSpeedMps * *step / engineDt, kVanillaSprintSpeedMps, 1e-3f),
					"Commanded speed survives the engine's step without amplification");
			}
			const auto hitch = ResolveMoveStep(0.5f);
			Check(hitch && *hitch <= 0.1f, "A hitch never travels more than 100 ms of command");
			Check(!ResolveMoveStep(0.0f) && !ResolveMoveStep(-0.01f) &&
				!ResolveMoveStep(std::numeric_limits<float>::quiet_NaN()),
				"A move with no usable step stays native");
		}

		// 5. First-person ownership and diagnostics.
		{
			FirstPersonGateInput seated{ .canDriveAdaptive = true, .inFirstPerson = true, .onGround = true, .seated = true };
			Check(FirstPersonBlockers(seated) != 0, "Furniture yields Adaptive 1P");
			FirstPersonGateInput base{
				.canDriveAdaptive = true,
				.inFirstPerson = true,
				.onGround = true,
			};
			Check(FirstPersonBlockers(base) == 0, "Holstered grounded 1P is eligible for Adaptive movement");
			auto blocked = base; blocked.canDriveAdaptive = false;
			Check(FirstPersonBlockers(blocked) != 0, "Vanilla or disabled config blocks Adaptive 1P");
			blocked = base; blocked.inFirstPerson = false;
			Check(FirstPersonBlockers(blocked) != 0, "Non-1P camera blocks Adaptive 1P");
			blocked = base; blocked.paused = true;
			Check(FirstPersonBlockers(blocked) != 0, "Paused game blocks Adaptive 1P");
			blocked = base; blocked.onGround = false;
			Check(FirstPersonBlockers(blocked) != 0, "Airborne state blocks Adaptive 1P");
			blocked = base; blocked.jumpHeld = true;
			Check(FirstPersonBlockers(blocked) == (1u << 5), "A holstered jump reports only the jump blocker");
			blocked = base;
			blocked.speedScale = 0.01f;
			Check(FirstPersonBlockers(blocked) == (1u << 17), "Speed lock alone blocks first person");
			blocked = base; blocked.specialStateBlocked = true;
			Check(FirstPersonBlockers(blocked) != 0, "Special state (slide/cover/mantle/Zero-G/swim/ladder) yields Adaptive 1P");
			blocked = base; blocked.osfBlocksLocomotion = true;
			Check(FirstPersonBlockers(blocked) != 0, "Blocking OSF scene yields Adaptive 1P");
			blocked = base; blocked.externalDriveActive = true;
			Check(FirstPersonBlockers(blocked) != 0, "Active external drive owns movement over Adaptive 1P");

			// Jog, aim, let go and shoot. Starfield asks for 2.5 m/s in an aim and for 5 otherwise.
			for (const float aimedMps : { 2.2f, 2.5f, 3.2f }) {
				GaitSpeedResolver resolver;
				FirstPersonMover mover;
				float fastest = 0.0f, slowest = 100.0f, aimed = 0.0f;
				for (float sec = -1.0f; sec < 3.0f; sec += 1.0f / 60.0f) {
					const bool aiming = sec >= 0.0f && sec < 1.0f;
					const float native = aiming ? aimedMps : 5.0f;
					const auto pace = resolver.Resolve({ .inputMag = 1.0f, .holstered = false, .fighting = sec >= 0.0f, .vanillaOutSpeed = native });
					const float target = sec < 0.0f ? pace.targetSpeedMps : DrawnSpeed(native, pace);
					const float speed = mover.Step(0.0f, 1.0f, 0.0f, target, false, pace.effectiveSpeedScale, 1.0f / 60.0f).speed;
					fastest = std::max(fastest, speed);
					if (aiming) aimed = speed;
					if (sec >= 1.5f) slowest = std::min(slowest, speed);
				}
				Check(fastest < kJogSpeedMps + 0.05f && slowest > kJogSpeedMps - 0.05f, "A first-person fight keeps the jog's pace");
				Check(Near(aimed, aimedMps, 0.05f), "Aiming in first person slows the player as Starfield does");
			}
		}

		// 6. 1P <-> 3P ViewVelocityCarry handoff and CapsuleVelocityTracker.
		{
			ViewVelocityCarry carry;
			constexpr std::uint64_t t0 = 10'000'000'000ull;
			carry.Record(t0, Perspective::kThirdPerson, 1.5f, 5.8f, 10.0f, 20.0f, true);
			Check(!carry.Consume(t0 + 16'000'000ull, Perspective::kThirdPerson, 10.1f, 20.1f).has_value(),
				"Same-view query never consumes handoff carry");
			const auto to1P = carry.Consume(t0 + 50'000'000ull, Perspective::kFirstPerson, 10.2f, 20.3f);
			Check(to1P && Near(to1P->velX, 1.5f) && Near(to1P->velY, 5.8f) && to1P->analogJogLatched,
				"3P -> 1P handoff transfers world velocity and analog jog latch");
			Check(!carry.Consume(t0 + 66'000'000ull, Perspective::kFirstPerson, 10.2f, 20.3f).has_value(),
				"Handoff carry is consumed at most once");

			carry.Record(t0, Perspective::kFirstPerson, 0.0f, 7.75f, 0.0f, 0.0f, true);
			Check(!carry.Consume(t0 + 400'000'000ull, Perspective::kThirdPerson, 0.0f, 0.5f).has_value(),
				"Expired carry (> 350 ms) is rejected");

			carry.Record(t0, Perspective::kFirstPerson, 0.0f, 7.75f, 0.0f, 0.0f, true);
			Check(!carry.Consume(t0 + 16'000'000ull, Perspective::kThirdPerson, 0.0f, 5.0f).has_value(),
				"Teleport discontinuity (> 3 m) rejects carry");

			// Continuity check: steady sprint 1P -> 3P preserves speed within 3% on frame 1.
			const auto natFast = FeelProfile::MakePreset(FeelPreset::kNatural, SpeedProfile::kFastSprint);
			FirstPersonMover fp;
			const auto fpCfg = FirstPersonMover::Config::FromFeel(1.0f, natFast.mover.response, natFast.mover.jogSpeedMps, {});
			for (int i = 0; i < 60; ++i) {
				(void)fp.Step(0.0f, 1.0f, 0.0f, kVanillaSprintSpeedMps, false, 1.0f, dt, fpCfg);
			}
			carry.Record(t0, Perspective::kFirstPerson, fp.VelX(), fp.VelY(), 0.0f, 0.0f, true);
			const auto to3P = carry.Consume(t0 + 16'000'000ull, Perspective::kThirdPerson, 0.0f, 0.13f);
			Check(to3P.has_value(), "1P -> 3P carry succeeds on steady sprint switch");
			SmoothMover tp;
			tp.SyncFromActual(0.0f, 0.13f, to3P->velX, to3P->velY);
			const auto tpFirst = tp.Step(0.0f, 1.0f, true, false, 0.0f, 0.0f, dt, natFast.mover, false, {}, 1.0f, kVanillaSprintSpeedMps);
			Check(std::abs(tpFirst.speed - fp.Speed()) / fp.Speed() < 0.03f,
				"1P -> 3P steady sprint switch preserves speed within 3%");

			CapsuleVelocityTracker tracker;
			for (int i = 0; i < 20; ++i) {
				tracker.Observe(0.0f, static_cast<float>(i) * 4.0f * dt, dt);
			}
			Check(tracker.HasSample() && Near(tracker.VelY(), 4.0f, 0.05f),
				"CapsuleVelocityTracker measures live world velocity independently of 3P model compose");
			tracker.Observe(0.0f, 50.0f, dt, /*preserveTeleport=*/false);
			Check(Near(tracker.Speed(), 0.0f, 1e-4f), "CapsuleVelocityTracker clears velocity on teleport");
		}
	}
}

int main()
{
	TestWrapParity();
	TestFirstPersonPose();
	TestFurniturePose();
	TestFirstPersonInteractions();
	TestFacingBlockers();
	TestPairedAnimationHandoff();
	TestBlockedRunWatch();
	TestLocomotionGate();
	TestWeaponKeepsPace();
	TestGunLowersOnTheMove();
	TestHudNotices();
	for (unsigned mask = 0; mask < 8; ++mask) {
		int calls = 0;
		const bool ready = OSF::Locomotion::State::InstallGameplayHooks(
			[&] { ++calls; return mask & 1; }, [&] { ++calls; return mask & 2; }, [&] { ++calls; return mask & 4; });
		Check(ready == (mask == 7), "Startup requires every gameplay dependency");
		Check(calls == (!(mask & 1) ? 1 : !(mask & 2) ? 2 : 3),
			"Stop hook installation at the first failed dependency");
	}
	TestGroundPosition();
	TestCameraToActorRemapping();
	TestReversalBrakingAndSeamWrap();
	TestStandingFreeOrbitPreservesHeading();
	TestTravelSpeeds();
	TestSmoothMoverStartTurnReverseStopAndWall();
	TestDirectionalGateWithOsfScenes();
	TestSmoothMoverMouseSweepPast180AndExitAlignment();
	TestSmoothMoverRootMotionStopAndTurn180();
	TestFeelPresetsAndSmoothYawInertia();
	TestNaturalReversalSide();
	TestNaturalJogSteering();
	TestJogTurnCadence();
	TestSmoothMoverLandHoldAndLowSpeedSlipGuard();
	TestSmoothMoverSCurveAccelAndAuthoritativeVelocity();
	TestBoostedSprintTurns();
	TestSpringBrake(OSF::Locomotion::Config::FeelPreset::kNatural, 1.0f);
	TestSpringBrake(OSF::Locomotion::Config::FeelPreset::kWeighted, 1.25f);
	TestStyleSeparation();
	TestNaturalStrideTiming();
	TestNaturalTightStopsDynamicSpeedAndGamepadWalk();
	TestControlMapBindingsAndGamepadSeparation();
	TestAutoMove();
	TestSignedArmCarriageAndAntiClipFloor();
	TestMovementRestrictions();
	TestReversalReleaseTiming();
	TestSlideAndCoverHandoff();
	TestEvadeHandoff();
	TestLadderClimb();
	TestPowerHandoff();
	TestInteractionYieldHysteresis();
	TestThirdPersonScreenSpaceFreeRotExitFromFirstPerson();
	TestCombatStationaryAimHeadingCatchUp();
	TestWeaponLoweredFree360Exploration();
	TestFirstPersonStopHandoff();
	TestFirstPersonAdaptiveMovement();
	if (g_failures == 0) {
		std::printf("osf-locomotion-directional-test: PASS\n");
	}
	return g_failures;
}
