#include "Config/LocomotionConfig.h"
#include "Input/InputBindings.h"
#include "Matching/MotionMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Movement/CameraFraming.h"
#include "Movement/CameraSpring.h"
#include "Movement/DirectionalMath.h"
#include "Movement/SmoothMover.h"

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
	void TestCameraSpringLagAndZeroOrbitLag()
	{
		using namespace OSF::Locomotion::Config;
		constexpr float dt = 1.0f / 60.0f;
		auto smoothCam = FeelProfile::MakePreset(FeelPreset::kSmooth).camera;
		smoothCam.enableCrouchOffset = true;
		smoothCam.enableWallEaseOut = true;

		CameraSpringController cs;
		// 1. Standing still while orbiting camera 360 deg at 3m radius -> ZERO mouse orbit lag!
		const CameraVec3 p0{ 10.0f, 20.0f, 0.0f };
		for (int i = 0; i < 36; ++i) {
			const float yaw = static_cast<float>(i) * (kTwoPi / 36.0f);
			const CameraVec3 rawCam{ p0.x - std::sin(yaw) * 3.0f, p0.y - std::cos(yaw) * 3.0f, 1.5f };
			const CameraVec3 lag = cs.ComputeLagOffset(p0, rawCam, yaw, true, dt, smoothCam);
			Check(Near(lag.x, 0.0f, 1e-5f) && Near(lag.y, 0.0f, 1e-5f) && Near(lag.z, 0.0f, 1e-5f),
				"CameraSpring injects zero lag during standing mouse orbit");
		}

		// 2. Smooth preset launching into +Y run (4.25 m/s) at Starfield's ~1.85 m default close 3P zoom
		//    pitched -45 deg downward -> full 3D pivot wallScale=1.0 (not muted by 2D projection!) and GASP-grade pull-back!
		CameraVec3 p = p0;
		float peakRunLag = 0.0f;
		constexpr float pitchDown45 = -0.785398f;
		for (int i = 0; i < 40; ++i) {
			p.y += 4.25f * dt;
			// Camera 1.85 m from shoulder pivot (z=1.45), pitched 45 deg down: horiz = 1.31 m, dZ = +1.31 m.
			const CameraVec3 rawCam{ p.x, p.y - 1.31f, p.z + 1.45f + 1.31f };
			const CameraVec3 lag = cs.ComputeLagOffset(p, rawCam, 0.0f, true, dt, smoothCam, false, pitchDown45);
			peakRunLag = std::max(peakRunLag, -lag.y);
			Check(std::abs(lag.y) <= smoothCam.maxForwardLagM + 1e-4f, "CameraSpring forward lag stays within maxForwardLagM");
		}
		std::printf("  CameraSpring Smooth 4.25 m/s run (1.85m zoom, -45d pitch) pull-back = %.1f cm\n", peakRunLag * 100.0f);
		Check(peakRunLag >= 0.48f && peakRunLag <= 0.60f,
			"Smooth 2nd-order FCriticalDamper produces elastic GASP (~53 cm) run pull-away at 1.85 m pitched zoom");

		// Duplicate sub-millisecond update (dt = 0) holds last offset cleanly instead of snapping to 0!
		const CameraVec3 heldCam{ p.x, p.y - 1.31f, p.z + 1.45f + 1.31f };
		const CameraVec3 heldLag = cs.ComputeLagOffset(p, heldCam, 0.0f, true, 0.0f, smoothCam, false, pitchDown45);
		Check(heldLag.y < -0.45f, "CameraSpring holds previous offset across duplicate dt=0 ticks without flicker");

		// 3. Abrupt stop from 6.35 m/s sprint must settle monotonically with ZERO forward overshoot!
		CameraSpringController csSpr;
		CameraVec3 pSpr = p0;
		float peakSprintLag = 0.0f;
		for (int i = 0; i < 90; ++i) {
			pSpr.y += 6.35f / 120.0f;
			const CameraVec3 rawCam{ pSpr.x, pSpr.y - 2.2f, 1.5f };
			const CameraVec3 lag = csSpr.ComputeLagOffset(pSpr, rawCam, 0.0f, true, 1.0f / 120.0f, smoothCam);
			peakSprintLag = std::max(peakSprintLag, -lag.y);
		}
		float prevLagY = -999.0f;
		float maxOvershootY = 0.0f;
		for (int i = 0; i < 90; ++i) {
			const CameraVec3 rawCam{ pSpr.x, pSpr.y - 2.2f, 1.5f };
			const CameraVec3 lag = csSpr.ComputeLagOffset(pSpr, rawCam, 0.0f, true, 1.0f / 120.0f, smoothCam);
			Check(lag.y >= prevLagY - 1e-5f, "FCriticalDamper settles monotonically on abrupt sprint stop");
			maxOvershootY = std::max(maxOvershootY, lag.y);
			prevLagY = lag.y;
		}
		std::printf("  CameraSpring Smooth sprint peak=%.1f cm maxOvershoot=%.4f m\n", peakSprintLag * 100.0f, maxOvershootY);
		Check(peakSprintLag >= 0.68f && peakSprintLag <= smoothCam.maxForwardLagM + 1e-4f,
			"Smooth FCriticalDamper produces dramatic elastic sprint pull-away (~70-78 cm)");
		Check(maxOvershootY <= 1e-4f, "FCriticalDamper has zero forward lunge/overshoot on abrupt sprint stop");

		// Fast 90-deg mouse flick while sprinting must NOT inject phantom ForcedMovement spikes!
		{
			CameraSpringController csFlick;
			CameraVec3 pf = p0;
			for (int i = 0; i < 40; ++i) {
				pf.y += 6.35f * dt;
				const CameraVec3 rawCam{ pf.x, pf.y - 2.2f, 1.5f };
				(void)csFlick.ComputeLagOffset(pf, rawCam, 0.0f, true, dt, smoothCam);
			}
			const float magBefore = csFlick.OffsetMagnitudeM();
			// Snap camera yaw +90 deg in a single frame with player still moving +Y.
			pf.y += 6.35f * dt;
			const CameraVec3 flickCam{ pf.x - 2.2f, pf.y, 1.5f };
			(void)csFlick.ComputeLagOffset(pf, flickCam, kPi * 0.5f, true, dt, smoothCam);
			const float magAfter = csFlick.OffsetMagnitudeM();
			Check(std::abs(magAfter - magBefore) < 0.08f,
				"Fast 90-deg mouse flick during sprint preserves damper state with zero phantom spike");
		}

		// 4. Running TOWARD the camera at 6.35 m/s in 1.85 m close 3P stays capped by maxApproachLagM (no actor fade!).
		CameraSpringController csApp;
		CameraVec3 pApp = p0;
		float peakApproachLag = 0.0f;
		for (int i = 0; i < 40; ++i) {
			pApp.y -= 6.35f * dt;
			const CameraVec3 rawCam{ pApp.x, pApp.y - 1.85f, 1.5f };
			const CameraVec3 lag = csApp.ComputeLagOffset(pApp, rawCam, 0.0f, true, dt, smoothCam);
			peakApproachLag = std::max(peakApproachLag, lag.y);
		}
		Check(peakApproachLag > 0.25f && peakApproachLag <= smoothCam.maxApproachLagM + 1e-4f,
			"Toward-camera sprint lag stays bounded by maxApproachLagM to avoid Starfield actor fade-out");

		// 5. Lateral 4.25 m/s run across screen yields dramatic UE 5.8 FCriticalDamper lateral sweep (~50-60 cm).
		CameraSpringController csLat;
		CameraVec3 pLat = p0;
		float peakLatLag = 0.0f;
		for (int i = 0; i < 45; ++i) {
			pLat.x += 4.25f * dt;
			const CameraVec3 rawCam{ pLat.x, pLat.y - 2.2f, 1.5f };
			const CameraVec3 lag = csLat.ComputeLagOffset(pLat, rawCam, 0.0f, true, dt, smoothCam);
			peakLatLag = std::max(peakLatLag, -lag.x);
		}
		std::printf("  CameraSpring Smooth 4.25 m/s lateral sweep = %.1f cm\n", peakLatLag * 100.0f);
		Check(peakLatLag >= 0.48f && peakLatLag <= smoothCam.maxLateralLagM + 1e-4f,
			"Smooth FCriticalDamper delivers dramatic GASP lateral sweep on cross-screen runs");

		// 6. Vertical jump takeoff & landing absorption + floor-clearance guard!
		CameraSpringController csVert;
		CameraVec3 pVert = p0;
		float vz = 5.4f;
		float peakAscentLagDown = 0.0f;
		float peakDescentLagUp = 0.0f;
		for (int i = 0; i < 75; ++i) {
			if (i < 55) {
				pVert.z = std::max(0.0f, pVert.z + vz * dt);
				vz -= 9.81f * dt;
				if (pVert.z <= 0.0f) vz = 0.0f;
			}
			const CameraVec3 rawCam{ pVert.x, pVert.y - 2.0f, pVert.z + 1.55f };
			const CameraVec3 lag = csVert.ComputeLagOffset(pVert, rawCam, 0.0f, true, dt, smoothCam);
			peakAscentLagDown = std::max(peakAscentLagDown, -lag.z);
			peakDescentLagUp = std::max(peakDescentLagUp, lag.z);
			Check(std::abs(lag.z) <= smoothCam.maxVerticalLagM + 1e-4f, "Vertical lag stays within maxVerticalLagM");
		}
		std::printf("  CameraSpring jump vertical give: ascentDown=%.1f cm descentUp=%.1f cm\n",
			peakAscentLagDown * 100.0f, peakDescentLagUp * 100.0f);
		Check(peakAscentLagDown >= 0.16f && peakDescentLagUp >= 0.12f,
			"Vertical damping absorbs jump takeoff & landing impact visibly (well above old 5 cm cap)");

		// 7. Wall proximity (< 1.05 m 3D from shoulder pivot) zeroes follow lag cleanly (zero wall clipping!).
		const CameraVec3 closeCam{ p.x, p.y - 0.98f, p.z + 1.45f };
		const CameraVec3 wallLag = cs.ComputeLagOffset(p, closeCam, 0.0f, true, dt, smoothCam);
		Check(Near(wallLag.x, 0.0f, 1e-5f) && Near(wallLag.y, 0.0f, 1e-5f) && Near(wallLag.z, 0.0f, 1e-5f),
			"CameraSpring fades to 0 when 3D pivot distance is squeezed tight against walls");

		// 8. Smooth UE 5.8 SmootherStep crouch offset: debounces 30 ms blips, eases smoothly on sustained crouch,
		//    respects floor clearance when pitched steeply up, and fades out smoothly when deactivated!
		CameraSpringController csCrouch;
		const CameraVec3 standCam{ p0.x, p0.y - 2.0f, p0.z + 1.45f };
		(void)csCrouch.ComputeLagOffset(p0, standCam, 0.0f, true, dt, smoothCam, false, 0.0f);
		// 2-frame (33 ms) crouch blip < 60 ms debounce -> zero crouch offset!
		for (int i = 0; i < 2; ++i) {
			const CameraVec3 blip = csCrouch.ComputeLagOffset(p0, standCam, 0.0f, true, dt, smoothCam, true, 0.0f);
			Check(Near(blip.y, 0.0f, 1e-5f) && Near(blip.z, 0.0f, 1e-5f),
				"Crouch debounce ignores transient 33 ms stance blips");
		}
		// Sustained crouch -> smooth monotonic blend to (+crouchForwardM, crouchVerticalM).
		float prevCz = 0.0f;
		CameraVec3 crouched{};
		for (int i = 0; i < 30; ++i) {
			crouched = csCrouch.ComputeLagOffset(p0, standCam, 0.0f, true, dt, smoothCam, true, 0.0f);
			Check(crouched.z <= prevCz + 1e-5f, "Crouch vertical offset eases down monotonically");
			prevCz = crouched.z;
		}
		std::printf("  CameraSpring crouch offset settled: fwd=+%.1f cm z=%.1f cm\n",
			crouched.y * 100.0f, crouched.z * 100.0f);
		Check(Near(crouched.y, smoothCam.crouchForwardM, 0.01f) && Near(crouched.z, smoothCam.crouchVerticalM, 0.01f),
			"Sustained crouch converges smoothly to UE 5.8 GASP crouch pull-in & vertical drop");

		// Floor clearance guard: if rawCam is only 0.44 m above feet (steep upward pitch), crouch drop stops at 0.38 m!
		const CameraVec3 lowCam{ p0.x, p0.y - 1.8f, p0.z + 0.44f };
		const CameraVec3 floorSafe = csCrouch.ComputeLagOffset(p0, lowCam, 0.0f, true, dt, smoothCam, true, 0.9f);
		Check((lowCam.z + floorSafe.z) >= (p0.z + smoothCam.minFloorClearanceM - 1e-4f),
			"Floor-clearance guard prevents downward camera offset from dipping near floor when looking up");

		// Deactivating (e.g. weapon draw / F6 OFF) smoothly fades crouch offset back to 0.
		CameraVec3 faded = crouched;
		for (int i = 0; i < 45; ++i) {
			faded = csCrouch.ComputeLagOffset(p0, standCam, 0.0f, false, dt, smoothCam, true, 0.0f);
		}
		Check(Near(faded.y, 0.0f, 1e-3f) && Near(faded.z, 0.0f, 1e-3f),
			"Deactivating camera follow fades crouch offset cleanly back to 0");

		// 9. UE 5.8 GASP CameraRig_CollisionOffset wall ease-out (Pull = 10):
		//    - Instant inward compliance on wall squeeze (1.90 m -> 1.00 m -> 0 wall clipping!)
		//    - C1-smooth monotonic outward glide on doorframe clear (1.00 m -> 1.90 m, 0 frame-1 snap, 0 overshoot!)
		//    - Mid-ease second pillar hit (1.90 m -> 1.20 m) complies immediately with 0 wall penetration!
		//    - Mouse-wheel zoom (userZooming=true) & open-space pitch drift never false-trigger wall ease-out!
		{
			CameraSpringController csWall;
			const CameraVec3 openCam{ p0.x, p0.y - 1.90f, p0.z + 1.45f };
			const CameraVec3 tightCam{ p0.x, p0.y - 1.00f, p0.z + 1.45f };
			(void)csWall.ComputeLagOffset(p0, openCam, 0.0f, true, dt, smoothCam);
			(void)csWall.ComputeLagOffset(p0, openCam, 0.0f, true, dt, smoothCam);
			Check(!csWall.IsWallEasingOut(), "Open space does not trigger wall ease-out");

			// Wall squeezes camera in from 1.90 m -> 1.00 m in 1 frame: instant compliance (0 clipping!).
			const CameraVec3 pushOff = csWall.ComputeLagOffset(p0, tightCam, 0.0f, true, dt, smoothCam);
			const float pushRenderedDist = std::abs((tightCam.y + pushOff.y) - p0.y);
			Check(Near(pushRenderedDist, 1.00f, 1e-3f) && csWall.IsWallEasingOut(),
				"Wall push-in complies immediately to 1.00 m with zero wall clipping and arms ease-out");

			// Doorframe clears: raw camera snaps 1.00 m -> 1.90 m in 1 frame!
			float prevDist = 1.00f;
			float f1Dist = 0.0f;
			float t30Dist = 0.0f;
			float maxOver = 0.0f;
			for (int i = 0; i < 60; ++i) {
				const CameraVec3 off = csWall.ComputeLagOffset(p0, openCam, 0.0f, true, dt, smoothCam);
				const float dist = std::abs((openCam.y + off.y) - p0.y);
				if (i == 0) f1Dist = dist;
				if (i == 17) t30Dist = dist;  // ~0.30 s
				Check(dist >= prevDist - 1e-4f, "Wall Pull=10 ease-out glides outward monotonically");
				maxOver = std::max(maxOver, dist - 1.90f);
				prevDist = dist;
			}
			std::printf("  CameraSpring Wall Pull=10 (1.00->1.90m): f1=%.2fm t0.30s=%.2fm end=%.2fm over=%.4fm\n",
				f1Dist, t30Dist, prevDist, maxOver);
			Check(f1Dist < 1.04f, "Wall release eliminates frame-1 snap (moves < 4 cm on first frame)");
			Check(t30Dist > 1.55f && t30Dist < 1.85f, "Wall Pull=10 eases smoothly across ~0.30-0.45 s");
			Check(Near(prevDist, 1.90f, 0.01f) && !csWall.IsWallEasingOut(), "Wall ease-out settles cleanly and disarms");
			Check(maxOver <= 1e-4f, "Wall Pull=10 ease-out has zero outward overshoot");

			// Mid-ease second pillar hit: drop back to 1.20 m mid-release -> must never exceed 1.20 m!
			(void)csWall.ComputeLagOffset(p0, tightCam, 0.0f, true, dt, smoothCam);
			for (int i = 0; i < 8; ++i) {
				(void)csWall.ComputeLagOffset(p0, openCam, 0.0f, true, dt, smoothCam);
			}
			const CameraVec3 midPillarCam{ p0.x, p0.y - 1.20f, p0.z + 1.45f };
			const CameraVec3 midOff = csWall.ComputeLagOffset(p0, midPillarCam, 0.0f, true, dt, smoothCam);
			const float midDist = std::abs((midPillarCam.y + midOff.y) - p0.y);
			Check(midDist <= 1.2005f, "Mid-ease second pillar hit never penetrates past collision distance");

			// Mouse-wheel zoom (userZooming=true) in open space never triggers wall ease-out!
			CameraSpringController csZoom;
			(void)csZoom.ComputeLagOffset(p0, openCam, 0.0f, true, dt, smoothCam, false, 0.0f, false);
			for (int i = 1; i <= 20; ++i) {
				const float zDist = 1.90f + 1.60f * (static_cast<float>(i) / 20.0f);
				const CameraVec3 zCam{ p0.x, p0.y - zDist, p0.z + 1.45f };
				const CameraVec3 zOff = csZoom.ComputeLagOffset(p0, zCam, 0.0f, true, dt, smoothCam, false, 0.0f, true);
				Check(!csZoom.IsWallEasingOut() && Near(zOff.y, 0.0f, 1e-4f),
					"Scroll-wheel zoom passes straight through without wall ease-out interference");
			}

			// Slow open-space pitch drift (1.75 m -> 1.95 m over 0.4 s) never false-triggers wall ease-out!
			CameraSpringController csPitch;
			const CameraVec3 pStart{ p0.x, p0.y - 1.75f, p0.z + 1.45f };
			(void)csPitch.ComputeLagOffset(p0, pStart, 0.0f, true, dt, smoothCam);
			for (int i = 1; i <= 24; ++i) {
				const float d = 1.75f + 0.20f * (static_cast<float>(i) / 24.0f);
				const CameraVec3 pCam{ p0.x, p0.y - d, p0.z + 1.45f };
				const CameraVec3 pOff = csPitch.ComputeLagOffset(p0, pCam, 0.0f, true, dt, smoothCam);
				Check(!csPitch.IsWallEasingOut() && Near(pOff.y, 0.0f, 1e-4f),
					"Open-space pitch drift never false-triggers wall ease-out");
			}
		}
	}

	void TestSmoothMoverStartTurnReverseStopAndWall()
	{
		SmoothMover sm;
		constexpr float dt = 1.0f / 60.0f;
		float heading = 0.0f;

		// 1. 0 ms startup acceleration: monotonic C1 ramp 0 -> ~4.25 m/s over ~0.55s with zero dips!
		float prevSpd = 0.0f;
		float spdAtFrame1 = 0.0f;
		for (int i = 0; i < 45; ++i) {
			const auto out = sm.Step(0.0f, 1.0f, false, false, 0.0f, heading, dt);
			heading = Wrap2Pi(heading + out.yawVelRadS * dt);
			if (i == 0) spdAtFrame1 = out.speed;
			Check(out.speed >= prevSpd - 1e-4f, "SmoothMover startup accelerates monotonically with zero dips");
			Check(out.speed <= 4.26f, "SmoothMover jog speed stays cleanly at 4.25 m/s");
			prevSpd = out.speed;
		}
		std::printf("  SmoothMover start: frame1=%.2f m/s, t=0.75s=%.2f m/s\n", spdAtFrame1, prevSpd);
		Check(spdAtFrame1 > 0.10f, "SmoothMover accelerates immediately on frame 1 (0 ms startup freeze)");
		Check(prevSpd > 4.10f && prevSpd <= 4.26f, "SmoothMover reaches 4.25 m/s calibrated jog speed");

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
		Check(sm.VelX() < -3.90f, "180-deg reversal exits smoothly to full reverse speed");

		// 4. Clean 1:1 stop braking (4.25 -> 0.00 m/s in ~0.48s with zero yaw twitch).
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
			.osfScenePlaying = true,
		});
		Check(overlay.wantsScreenSpaceSetting && overlay.active,
			"Third-person OSF overlay scene keeps 360 screen-space mode active (no camera-lock rotation snap)");

		// 2. First-person, kAutoVanity, kFreeFly, or kPCTransition (currentState != kThirdPerson):
		//    yields BOTH bUseScreenSpaceMovement:Controls and active directional overrides cleanly
		//    (critical because Starfield's Actor::IsUsingScreenSpaceMovement does not check kFirstPerson).
		const auto firstPersonHolstered = EvaluateDirectionalGate({
			.enabled = true,
			.inThirdPersonState = false,
			.holstered = true,
			.paused = false,
			.osfScenePlaying = false,
		});
		Check(!firstPersonHolstered.wantsScreenSpaceSetting && !firstPersonHolstered.active,
			"Non-3P camera states (1st person/kFreeFly/kPCTransition) yield screen-space setting and overrides");

		const auto firstPersonDrawn = EvaluateDirectionalGate({
			.enabled = true,
			.inThirdPersonState = false,
			.holstered = false,
			.paused = false,
			.osfScenePlaying = false,
		});
		Check(!firstPersonDrawn.wantsScreenSpaceSetting && !firstPersonDrawn.active,
			"Weapon drawn outside 3P keeps screen-space setting off so holstering in 1P stays vanilla");

		// 3. Weapon drawn in 3P: keeps setting on (engine natively ignores it while drawn), active=false.
		const auto drawn = EvaluateDirectionalGate({
			.enabled = true,
			.inThirdPersonState = true,
			.holstered = false,
			.paused = false,
			.osfScenePlaying = false,
		});
		Check(drawn.wantsScreenSpaceSetting && !drawn.active,
			"Weapon drawn in 3P deactivates directional overrides cleanly");

		// 4. Disabled via F6: both wantsScreenSpaceSetting and active are false.
		const auto disabled = EvaluateDirectionalGate({
			.enabled = false,
			.inThirdPersonState = true,
			.holstered = true,
			.paused = false,
			.osfScenePlaying = false,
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

		// 1. Default shipped assets/OSF Locomotion.ini loads Responsive preset with F8 toggle!
		FeelProfile shipped{};
		Check(LoadFromFile("assets/OSF Locomotion.ini", shipped), "Loads shipped assets/OSF Locomotion.ini");
		Check(shipped.preset == FeelPreset::kResponsive, "Shipped INI defaults to Responsive preset");
		Check(shipped.presetToggleVk == 0x77, "Shipped INI binds F8 (0x77) for live preset toggle");
		Check(shipped.enableMotionMatching &&
		      shipped.directionalMode == DirectionalMode::kAuto &&
		      shipped.enableCombatLocomotion &&
		      shipped.scaleWithNativeSpeed &&
		      Near(shipped.walkSpeedMps, 1.70f, 1e-3f) &&
		      Near(shipped.armCarriageDeg, 0.0f, 1e-3f) &&
		      !shipped.scannerCameraFacing,
			"Shipped INI enables decoupled locomotion defaults with dynamic speed scaling, neutral arm carriage, and 1.70 m/s walk pace");
		Check(!shipped.cameraFollow &&
		      !shipped.cameraCrouchOffset &&
		      !shipped.cameraWallEaseOut &&
		      shipped.cameraFraming.preset == CameraFramingPreset::kOff &&
		      !shipped.cameraFraming.overrideFov &&
		      !shipped.cameraFraming.enableDynamicFraming &&
		      shipped.framingToggleVk == 0 &&
		      shipped.shoulderSwapVk == 0,
			"Shipped INI keeps all camera follow, framing, FOV, dynamic effects, and camera hotkeys disabled for now");
		const auto smoothPresetCheck = FeelProfile::MakePreset(FeelPreset::kSmooth);
		Check(smoothPresetCheck.mover.yawSmoothHalfLifeSec > 0.04f && smoothPresetCheck.blendScale > 1.25f,
			"Smooth preset enables C1 angular inertia and silkier BlendStack scale");
		Check(!smoothPresetCheck.cameraFollow && !smoothPresetCheck.cameraCrouchOffset &&
		      !smoothPresetCheck.cameraWallEaseOut && smoothPresetCheck.cameraFraming.preset == CameraFramingPreset::kOff,
			"C++ fallback camera defaults match shipped INI (OFF) even without an INI file");

		// 2. INI parsing supports Responsive preset + explicit [Tuning] overrides + comments.
		FeelProfile custom{};
		const char* sampleIni =
			"[General]\n"
			"Preset = Responsive ; snappy mode\n"
			"PresetToggleKey = 0x79 # F10\n"
			"[Tuning]\n"
			"TurnSmoothHalfLifeSec = 0.030\n"
			"JogTurnRateDegS = 300.0\n"
			"BlendDurationScale = 1.15\n";
		Check(ParseIniText(sampleIni, custom), "Parses custom INI text cleanly");
		Check(custom.preset == FeelPreset::kResponsive, "Parses Preset = Responsive");
		Check(custom.presetToggleVk == 0x79, "Parses hex PresetToggleKey");
		Check(std::abs(custom.mover.yawSmoothHalfLifeSec - 0.030f) < 1e-4f, "Applies TurnSmoothHalfLifeSec override");
		Check(std::abs(custom.mover.jogTurnRateRadS - 300.0f * kPi / 180.0f) < 1e-3f, "Applies JogTurnRateDegS override");
		Check(std::abs(custom.blendScale - 1.15f) < 1e-4f, "Applies BlendDurationScale override");

		// 3. Smooth preset C1 angular inertia: 90-deg keyboard step ramps smoothly instead of 1-frame snap,
		//    and arrives cleanly at +90 deg with zero overshoot!
		constexpr float dt = 1.0f / 60.0f;
		const auto smoothProf = FeelProfile::MakePreset(FeelPreset::kSmooth);
		const auto respProf = FeelProfile::MakePreset(FeelPreset::kResponsive);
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
		std::printf("  Feel presets (90d step): frame1 yaw Smooth=%.0f d/s vs Responsive=%.0f d/s | Smooth maxH=%.1f deg\n",
			f1SmoothYaw * 57.29578f, f1RespYaw * 57.29578f, maxHSmDeg);
		Check(f1SmoothYaw > 0.1f && f1SmoothYaw < f1RespYaw * 0.45f,
			"Smooth preset eliminates 1-frame keyboard step-turn snap vs Responsive");
		Check(maxHSmDeg < 92.0f && std::abs(hSm - kPi * 0.5f) < 0.05f,
			"Smooth preset converges cleanly to 90 deg with zero overshoot");

		// 4. TrajectoryPredictor config stays synced to FeelProfile::mover & RuntimeConfig::SnapshotIfChanged is lock-free on steady frames.
		Check(std::abs(smoothProf.trajectory.accelRate - smoothProf.mover.accelRate) < 1e-5f &&
		      std::abs(smoothProf.trajectory.walkAccelMps2 - smoothProf.mover.walkAccelMps2) < 1e-5f &&
		      std::abs(smoothProf.trajectory.sprintAccelMps2 - smoothProf.mover.sprintAccelMps2) < 1e-5f &&
		      std::abs(smoothProf.trajectory.gaitChangeDecelMps2 - smoothProf.mover.gaitChangeDecelMps2) < 1e-5f &&
		      std::abs(smoothProf.trajectory.lateralFrictionRate - smoothProf.mover.lateralFrictionRate) < 1e-5f &&
		      std::abs(smoothProf.trajectory.sprintLateralFrictionRate - smoothProf.mover.sprintLateralFrictionRate) < 1e-5f &&
		      std::abs(smoothProf.trajectory.jogTurnRateRadS - smoothProf.mover.jogTurnRateRadS) < 1e-5f,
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

			smSprRamp.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
			float srPrev = 4.25f;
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
		Check(std::abs(custom.trajectory.jogTurnRateRadS - custom.mover.jogTurnRateRadS) < 1e-5f,
			"INI [Tuning] overrides propagate into FeelProfile::trajectory");

		auto& rt = RuntimeConfig::GetSingleton();
		rt.SetPreset(FeelPreset::kSmooth);
		std::uint32_t ver = 0;
		FeelProfile cached{};
		Check(rt.SnapshotIfChanged(ver, cached) && cached.preset == FeelPreset::kSmooth,
			"RuntimeConfig::SnapshotIfChanged populates initial cache");
		Check(!rt.SnapshotIfChanged(ver, cached),
			"RuntimeConfig::SnapshotIfChanged returns false on unchanged steady frames");
		(void)rt.TogglePreset();
		Check(rt.SnapshotIfChanged(ver, cached) && cached.preset == FeelPreset::kResponsive,
			"RuntimeConfig::SnapshotIfChanged detects live preset toggle immediately");

		// 6. Footstep Audio Bridge + CameraFollow / CameraCrouchOffset INI parsing & preservation across preset toggles.
		FeelProfile footCustom{};
		Check(ParseIniText(
			"[General]\nPreset = Smooth\nFootstepAudioBridge = false\nFootstepToggleKey = 0x7A\n"
			"CameraFollow = false\nCameraCrouchOffset = false\nCameraWallEaseOut = false\n"
			"[Tuning]\nCameraVerticalHalfLifeSec = 0.095\nCameraMaxForwardLagM = 0.55\n"
			"CameraMaxLateralLagM = 0.42\nCameraMaxVerticalLagM = 0.40\n"
			"CameraCrouchForwardM = 0.30\nCameraCrouchVerticalM = -0.22\n"
			"CameraWallPullDamping = 7.5\n",
			footCustom), "ParseIniText accepts FootstepAudioBridge and CameraFollow / crouch / wallEase tuning keys");
		Check(!footCustom.footstepAudioBridge && footCustom.footstepToggleVk == 0x7A,
			"INI FootstepAudioBridge=false and FootstepToggleKey=0x7A parse cleanly");
		Check(!footCustom.cameraFollow && !footCustom.cameraCrouchOffset && !footCustom.camera.enableCrouchOffset &&
		      !footCustom.cameraWallEaseOut && !footCustom.camera.enableWallEaseOut,
			"INI CameraFollow=false, CameraCrouchOffset=false, and CameraWallEaseOut=false parse cleanly");
		Check(Near(footCustom.camera.verticalHalfLifeSec, 0.095f, 1e-4f) &&
		      Near(footCustom.camera.maxForwardLagM, 0.55f, 1e-4f) &&
		      Near(footCustom.camera.maxLateralLagM, 0.42f, 1e-4f) &&
		      Near(footCustom.camera.maxVerticalLagM, 0.40f, 1e-4f) &&
		      Near(footCustom.camera.crouchForwardM, 0.30f, 1e-4f) &&
		      Near(footCustom.camera.crouchVerticalM, -0.22f, 1e-4f) &&
		      Near(footCustom.camera.wallPullDampingFactor, 7.5f, 1e-4f),
			"INI camera [Tuning] overrides apply cleanly");

		rt.SetFootstepAudioBridge(false);
		Check(rt.SnapshotIfChanged(ver, cached) && !cached.footstepAudioBridge,
			"RuntimeConfig::SetFootstepAudioBridge propagates via version bump");
		(void)rt.TogglePreset();
		Check(rt.SnapshotIfChanged(ver, cached) && !cached.footstepAudioBridge,
			"Toggling Smooth <-> Responsive preserves FootstepAudioBridge toggle state");
		Check(rt.ToggleFootstepAudioBridge() == true,
			"RuntimeConfig::ToggleFootstepAudioBridge flips OFF -> ON");
		Check(rt.SnapshotIfChanged(ver, cached) && cached.footstepAudioBridge,
			"RuntimeConfig::SnapshotIfChanged observes live FootstepAudioBridge toggle");
		rt.SetPreset(FeelPreset::kSmooth);

		// 7. CameraFraming INI parsing, live F11 cycling, and preservation across Smooth <-> Responsive toggles.
		FeelProfile framingCustom{};
		Check(ParseIniText(
			"[General]\nPreset = Smooth\nCameraFraming = Far\nCameraFramingFov = false\nCameraDynamicFraming = false\nCameraFramingToggleKey = 0x7B\nCameraShoulderSwapKey = 0x58\n"
			"[Tuning]\nCameraDampingFactor = 14.0\nCameraFramingFovDeg = 82.0\nCameraFramingAimFovDeg = 68.0\n"
			"CameraFramingDistanceScale = 1.10\nCameraFramingShoulderScale = 0.85\nCameraFramingHeightBiasM = 0.08\n"
			"CameraSprintFovKickDeg = 7.0\nCameraSprintArmPullM = 0.40\nCameraPitchFramingScale = 0.75\n"
			"CameraCorridorTuckScale = 0.60\nCameraLandingPitchNodScale = 0.50\nCameraImpactShakeScale = 0.40\n"
			"CameraLateralLeadScale = 0.70\nCameraCurveRollScale = 0.80\n",
			framingCustom), "ParseIniText accepts CameraFraming keys and [Tuning] overrides");
		Check(framingCustom.cameraFraming.preset == CameraFramingPreset::kFar &&
		      !framingCustom.cameraFraming.overrideFov &&
		      !framingCustom.cameraFraming.enableDynamicFraming &&
		      framingCustom.framingToggleVk == 0x7B &&
		      framingCustom.shoulderSwapVk == 0x58 &&
		      Near(framingCustom.camera.forwardDampingFactor, 14.0f, 1e-3f) &&
		      Near(framingCustom.cameraFraming.worldFovDeg, 82.0f, 1e-3f) &&
		      Near(framingCustom.cameraFraming.aimFovDeg, 68.0f, 1e-3f) &&
		      Near(framingCustom.cameraFraming.armDistanceScale, 1.10f, 1e-3f) &&
		      Near(framingCustom.cameraFraming.shoulderOffsetScale, 0.85f, 1e-3f) &&
		      Near(framingCustom.cameraFraming.heightBiasM, 0.08f, 1e-3f) &&
		      Near(framingCustom.cameraFraming.sprintFovKickDeg, 7.0f, 1e-3f) &&
		      Near(framingCustom.cameraFraming.sprintArmPullBackM, 0.40f, 1e-3f) &&
		      Near(framingCustom.cameraFraming.pitchFramingScale, 0.75f, 1e-3f) &&
		      Near(framingCustom.cameraFraming.corridorTuckScale, 0.60f, 1e-3f) &&
		      Near(framingCustom.cameraFraming.lateralLeadScale, 0.70f, 1e-3f) &&
		      Near(framingCustom.camera.landingPitchNodScale, 0.50f, 1e-3f) &&
		      Near(framingCustom.camera.impactShakeScale, 0.40f, 1e-3f) &&
		      Near(framingCustom.camera.curveRollScale, 0.80f, 1e-3f),
			"CameraFraming & AAA dynamic camera INI settings and tuning overrides parse cleanly");

		rt.SetCameraFraming(CameraFramingPreset::kOff);
		Check(rt.CycleCameraFraming() == CameraFramingPreset::kMedium, "CycleCameraFraming Off -> Medium");
		Check(rt.CycleCameraFraming() == CameraFramingPreset::kFar, "CycleCameraFraming Medium -> Far");
		Check(rt.ToggleCameraShoulder() == true, "ToggleCameraShoulder Right -> Left");
		(void)rt.TogglePreset();
		Check(rt.SnapshotIfChanged(ver, cached) &&
		      cached.cameraFraming.preset == CameraFramingPreset::kFar &&
		      cached.cameraFraming.leftShoulder == true,
			"Toggling Smooth <-> Responsive preserves active CameraFraming preset and Left/Right shoulder");
		Check(rt.ToggleCameraShoulder() == false, "ToggleCameraShoulder Left -> Right");
		Check(rt.CycleCameraFraming() == CameraFramingPreset::kClose, "CycleCameraFraming Far -> Close");
		Check(rt.CycleCameraFraming() == CameraFramingPreset::kOff, "CycleCameraFraming Close -> Off");
		rt.SetPreset(FeelPreset::kSmooth);
	}

	void TestCameraFramingAndCombatSpringModes()
	{
		using namespace OSF::Locomotion::Config;
		constexpr float dt = 1.0f / 60.0f;

		// 1. Opt-in Off mode leaves Starfield framing & FOV 100% untouched.
		//    Verify exact static UE 5.8 base rig geometry first (dynamic choreography tested separately below).
		CameraFramingController fc;
		CameraFramingConfig cfg{};
		cfg.preset = CameraFramingPreset::kOff;
		cfg.enableDynamicFraming = false;
		CameraFramingInput in{};
		in.canApply = true;
		in.hasValidNodes = true;
		in.vanillaCamX = 0.20f;
		in.vanillaCamY = -1.70f;
		in.vanillaCamZ = -0.05f;
		in.vanillaTgtX = 0.20f;
		in.vanillaTgtY = 0.0f;
		in.vanillaTgtZ = 1.55f;  // inferredPivotH = 1.55 - (-0.05) = 1.60 m
		in.vanillaWorldFovDeg = 90.0f;
		in.dt = dt;
		const auto offOut = fc.Step(in, cfg);
		Check(!offOut.applyNodeOverride && !offOut.applyFovOverride && Near(offOut.framingWeight, 0.0f, 1e-5f),
			"CameraFraming Off produces zero node or FOV overrides");

		// 2. Opt-in Medium Freecam glides monotonically via SmootherStep to exact UE 5.8 GASP Medium
		//    (-2.20 m arm, +0.40 m right, 1.30 m height, 80 deg world FOV, 70 deg / 0.20 s Aim FOV)
		//    with zero crosshair yaw skew (camX == 0) and exact level horizon (tgtZ == inferredPivotH + camZ)!
		cfg.preset = CameraFramingPreset::kMedium;
		CameraFramingOutput medOut{};
		float prevW = 0.0f;
		for (int i = 0; i < 40; ++i) {
			medOut = fc.Step(in, cfg);
			Check(medOut.framingWeight >= prevW - 1e-5f, "CameraFraming enable blend rises monotonically");
			prevW = medOut.framingWeight;
		}
		const float inferredH = in.vanillaTgtZ - in.vanillaCamZ;
		std::printf("  GASP Medium settled: cam=(%.2f, %.2f, %.2f) tgt=(%.2f, %.2f, %.2f) fov=%.1f aim=%.1f\n",
			medOut.camX, medOut.camY, medOut.camZ, medOut.tgtX, medOut.tgtY, medOut.tgtZ,
			medOut.worldFovDeg, medOut.aimFovDeg);
		Check(medOut.applyNodeOverride && medOut.applyFovOverride && Near(medOut.framingWeight, 1.0f, 1e-4f),
			"GASP Medium engages node and FOV overrides cleanly");
		Check(Near(medOut.camX, 0.0f, 1e-3f) && Near(medOut.camY, -2.20f, 0.01f) &&
		      Near(medOut.tgtX, 0.40f, 0.01f) && Near(medOut.tgtZ, 1.30f, 0.01f),
			"GASP Medium converges to exact UE 5.8 Medium_Freecam (-2.20 m, +0.40 m, 1.30 m) with 0 yaw skew");
		Check(Near(medOut.tgtZ - (inferredH + medOut.camZ), 0.0f, 1e-4f),
			"GASP Medium preserves exact level horizon (zero unintended pitch tilt)");
		Check(Near(medOut.worldFovDeg, 80.0f, 0.05f) && Near(medOut.aimFovDeg, 70.0f, 0.05f) &&
		      Near(medOut.aimFovBlendSec, 0.20f, 1e-3f),
			"GASP Medium sets UE 5.8 80 deg 3P FOV and 70 deg / 0.20 s Aim FOV");

		// 3. Even when Starfield is in Far 3P (isFarCamera=true, zoom=1.0), explicit F11 presets ALWAYS
		//    deliver exact UE 5.8 GASP distances (Medium=-2.20 m, Far=-3.00 m, Close=-1.65 m)
		//    by counter-compensating Starfield's pitch-scaled 2.20 m zoom subtraction!
		in.isFarCamera = true;
		in.currentZoom = 1.0f;
		in.enginePitchRad = -0.30f;
		CameraFramingOutput far3pMed{}, far3pFar{}, far3pClose{};
		for (int i = 0; i < 60; ++i) {
			far3pMed = fc.Step(in, cfg);
		}
		const float engineSubY = CameraFramingController::ComputeEngineFarZoomSubtraction(
			in.isFarCamera, in.currentZoom, in.farDistSettingM, in.pitchZoomScalar, in.enginePitchRad);
		const float effMedY = far3pMed.camY - engineSubY;

		cfg.preset = CameraFramingPreset::kFar;
		for (int i = 0; i < 60; ++i) far3pFar = fc.Step(in, cfg);
		const float effFarY = far3pFar.camY - engineSubY;

		cfg.preset = CameraFramingPreset::kClose;
		for (int i = 0; i < 60; ++i) far3pClose = fc.Step(in, cfg);
		const float effCloseY = far3pClose.camY - engineSubY;

		cfg.preset = CameraFramingPreset::kMedium;
		for (int i = 0; i < 60; ++i) (void)fc.Step(in, cfg);

		std::printf("  GASP F11 in Starfield Far3P (pitch=-0.30): Close=%.2fm Medium=%.2fm Far=%.2fm\n",
			effCloseY, effMedY, effFarY);
		Check(Near(effCloseY, -1.65f, 0.02f) && Near(effMedY, -2.20f, 0.02f) && Near(effFarY, -3.00f, 0.02f),
			"F11 presets deliver exact UE 5.8 Close (-1.65 m), Medium (-2.20 m), Far (-3.00 m) even in Starfield Far 3P");

		// 4. Weapon Drawn Hip-Fire (Strafe) and ADS (Aim) transitions + follow damping scales!
		in.isFarCamera = false;
		in.currentZoom = 0.0f;
		in.enginePitchRad = 0.0f;
		in.weaponDrawn = true;
		in.isAiming = false;
		CameraFramingOutput strafeOut{};
		for (int i = 0; i < 60; ++i) {
			strafeOut = fc.Step(in, cfg);
		}
		Check(Near(strafeOut.camY, -1.80f, 0.02f) && Near(strafeOut.tgtX, 0.50f, 0.01f) &&
		      Near(strafeOut.tgtZ, 1.40f, 0.02f) && Near(strafeOut.followDampingScale, 0.67f, 0.01f),
			"Combat Hip-Fire glides to exact UE 5.8 Medium_Strafe (-1.80 m, +0.50 m, 1.40 m, 0.67x Strafe follow)");

		in.isAiming = true;
		CameraFramingOutput aimOut{};
		for (int i = 0; i < 45; ++i) {
			aimOut = fc.Step(in, cfg);
		}
		Check(Near(aimOut.camY, -1.60f, 0.02f) && Near(aimOut.tgtX, 0.50f, 0.01f) &&
		      Near(aimOut.tgtZ, 1.40f, 0.02f) && Near(aimOut.followDampingScale, 0.0f, 1e-4f),
			"Combat ADS glides to exact UE 5.8 Medium_Aim (-1.60 m, +0.50 m, 1.40 m, 0.0x aim-ray-safe follow)");

		// 5. Pre-collision crouch applies UE 5.8 (+0.40 m, -0.30 m) cleanly & F11 -> Off disarms completely!
		in.weaponDrawn = false;
		in.isAiming = false;
		in.isCrouching = true;
		CameraFramingOutput crouchOut{};
		for (int i = 0; i < 70; ++i) {
			crouchOut = fc.Step(in, cfg);
		}
		Check(Near(crouchOut.camY, -1.80f, 0.02f) && Near(crouchOut.tgtZ, 1.00f, 0.05f),
			"Pre-collision crouch applies UE 5.8 (+0.40 m pull-in, -0.30 m drop) cleanly");

		cfg.preset = CameraFramingPreset::kOff;
		CameraFramingOutput disarmed{};
		for (int i = 0; i < 40; ++i) {
			disarmed = fc.Step(in, cfg);
		}
		Check(!disarmed.applyNodeOverride && !disarmed.applyFovOverride && Near(disarmed.framingWeight, 0.0f, 1e-4f),
			"Cycling CameraFraming back to Off glides smoothly to vanilla and disarms node/FOV overrides");

		// 6. Combat CameraSpring modes: Strafe tighter follow (0.67x), ADS exact 0 lag with wall ease-out preserved,
		//    and postCrouchScale=0 avoids double-crouching when GASP framing owns crouch!
		auto smoothCam = FeelProfile::MakePreset(FeelPreset::kSmooth).camera;
		smoothCam.enableCrouchOffset = true;
		smoothCam.enableWallEaseOut = true;
		CameraSpringController csFree, csStrafe, csAim;
		CameraVec3 pF{ 0.0f, 0.0f, 0.0f }, pS{ 0.0f, 0.0f, 0.0f }, pA{ 0.0f, 0.0f, 0.0f };
		float peakFree = 0.0f, peakStrafe = 0.0f, aimLagEnd = 99.0f;
		for (int i = 0; i < 45; ++i) {
			pF.y += 4.25f * dt;
			pS.y += 4.25f * dt;
			pA.y += 4.25f * dt;
			const CameraVec3 camF{ pF.x, pF.y - 2.20f, 1.45f };
			const CameraVec3 camS{ pS.x, pS.y - 1.80f, 1.45f };
			const CameraVec3 camA{ pA.x, pA.y - 1.60f, 1.45f };
			const auto lF = csFree.ComputeLagOffset(pF, camF, 0.0f, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f);
			const auto lS = csStrafe.ComputeLagOffset(pS, camS, 0.0f, true, dt, smoothCam, false, 0.0f, false, 0.67f, 1.0f);
			const auto lA = csAim.ComputeLagOffset(pA, camA, 0.0f, true, dt, smoothCam, true, 0.0f, false, 0.0f, 0.0f);
			peakFree = std::max(peakFree, -lF.y);
			peakStrafe = std::max(peakStrafe, -lS.y);
			aimLagEnd = std::abs(lA.y) + std::abs(lA.z);
		}
		std::printf("  Combat CameraSpring: Freecam=%.1fcm Strafe(0.67x)=%.1fcm ADS(0.0x,noPostCrouch)=%.4fm\n",
			peakFree * 100.0f, peakStrafe * 100.0f, aimLagEnd);
		Check(peakStrafe > 0.16f && peakStrafe < peakFree * 0.78f,
			"Combat Strafe (0.67x) delivers tighter follow lag than Freecam");
		Check(aimLagEnd < 1e-4f,
			"Combat ADS (0.0x follow, 0.0x post-crouch) produces exact zero follow/crouch sway");

		// Wall ease-out still works while ADS (followScale = 0.0) so backing out of cover stays silky!
		const CameraVec3 tightAds{ pA.x, pA.y - 1.00f, 1.45f };
		const CameraVec3 openAds{ pA.x, pA.y - 1.80f, 1.45f };
		(void)csAim.ComputeLagOffset(pA, tightAds, 0.0f, true, dt, smoothCam, false, 0.0f, false, 0.0f, 0.0f);
		const auto adsWallRelease = csAim.ComputeLagOffset(pA, openAds, 0.0f, true, dt, smoothCam, false, 0.0f, false, 0.0f, 0.0f);
		Check(csAim.IsWallEasingOut() && adsWallRelease.y > 0.50f,
			"Wall Pull=10 ease-out remains active during ADS even with zero follow lag");
	}

	void TestSmoothMoverLandHoldAndLowSpeedSlipGuard()
	{
		using namespace OSF::Locomotion::Config;
		constexpr float dt = 1.0f / 60.0f;
		const auto smoothCfg = FeelProfile::MakePreset(FeelPreset::kSmooth).mover;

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

	void TestTactileAerialCameraFeelAndBlinkGlide()
	{
		using namespace OSF::Locomotion::Config;
		constexpr float dt = 1.0f / 60.0f;
		auto smoothCam = FeelProfile::MakePreset(FeelPreset::kSmooth).camera;
		smoothCam.enableCrouchOffset = true;
		smoothCam.enableWallEaseOut = true;
		const CameraVec3 p0{ 0.0f, 0.0f, 0.0f };
		const CameraVec3 cam0{ 0.0f, -2.20f, 1.45f };

		// 1. Landing impact cushion: Light vs Heavy+Spacesuit dip with exact 0 upward overshoot.
		{
			CameraSpringController csL, csH;
			(void)csL.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
			(void)csH.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
			csL.TriggerLandingImpact(7.0f, false, false, smoothCam);
			csH.TriggerLandingImpact(11.0f, true, true, smoothCam);

			float minLightZ = 0.0f, maxLightZ = 0.0f;
			float minHeavyZ = 0.0f, maxHeavyZ = 0.0f;
			for (int i = 0; i < 45; ++i) {
				const auto lL = csL.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
				const auto lH = csH.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
				minLightZ = std::min(minLightZ, lL.z);
				maxLightZ = std::max(maxLightZ, lL.z);
				minHeavyZ = std::min(minHeavyZ, lH.z);
				maxHeavyZ = std::max(maxHeavyZ, lH.z);
			}
			const auto endH = csH.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
			std::printf("  Tactile Landing Dip: Light=%.1fcm Heavy+Suit=%.1fcm overshoot=%.4fm end=%.4fm\n",
				minLightZ * 100.0f, minHeavyZ * 100.0f, std::max(maxLightZ, maxHeavyZ), endH.z);
			Check(minLightZ < -0.030f && minLightZ > -0.075f, "Light landing dips 3-7.5 cm smoothly");
			Check(minHeavyZ < -0.105f && minHeavyZ > -0.185f, "Heavy spacesuit landing dips deeper (10.5-18.5 cm)");
			Check(maxLightZ <= 1e-4f && maxHeavyZ <= 1e-4f, "Landing dip settles with zero upward overshoot");
			Check(std::abs(endH.z) < 0.005f, "Landing dip settles cleanly back to neutral within 0.75 s");
		}

		// 2. Boost/GravDash thrust kick + high-speed carry extra lag & FOV surge (strictly 0 at 6.35 m/s sprint!).
		{
			CameraSpringController cs;
			CameraVec3 p{ 0.0f, 0.0f, 0.0f };
			for (int i = 0; i < 30; ++i) {
				p.y += 6.35f * dt;
				const CameraVec3 cam{ p.x, p.y - 2.20f, 1.45f };
				(void)cs.ComputeLagOffset(p, cam, 0.0f, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f, 6.35f);
			}
			Check(cs.CarryExtraLagM() == 0.0f && cs.SpeedFovSurgeDeg() == 0.0f,
				"Normal 6.35 m/s sprint leaves carry extra lag and FOV surge at exact 0");

			cs.TriggerThrustKick(/*a_isGravDash=*/true, smoothCam);
			float peakBackM = 0.0f;
			for (int i = 0; i < 35; ++i) {
				p.y += 14.5f * dt;
				const CameraVec3 cam{ p.x, p.y - 2.20f, 1.45f };
				const auto off = cs.ComputeLagOffset(p, cam, 0.0f, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f, 14.5f);
				peakBackM = std::max(peakBackM, -off.y);
			}
			const float highFovSurge = cs.SpeedFovSurgeDeg();
			const float highCarryLag = cs.CarryExtraLagM();
			std::printf("  High-Speed Carry (14.5 m/s + Dash): peakBack=%.1fcm extraLag=+%.1fcm fovSurge=+%.2f deg\n",
				peakBackM * 100.0f, highCarryLag * 100.0f, highFovSurge);
			Check(highCarryLag > 0.28f, "14.5 m/s carry smoothly opens >28 cm extra backward pull-back allowance");
			Check(highFovSurge > 4.5f && highFovSurge <= 6.1f, "14.5 m/s carry smoothly ramps FOV surge (+4.5..6.0 deg)");
			Check(peakBackM > 0.90f, "Grav Dash thrust kick + high-speed carry extends pull-back beyond normal 78 cm sprint cap");
		}

		// 3. Blink 6m elastic whip-glide vs normal fast-travel snap.
		{
			CameraSpringController csBlink, csSnap;
			(void)csBlink.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
			(void)csSnap.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);

			const CameraVec3 pBlink{ 0.0f, 6.0f, 0.0f };
			const CameraVec3 camBlink{ 0.0f, 6.0f - 2.20f, 1.45f };
			const auto snapOff = csSnap.ComputeLagOffset(pBlink, camBlink, 0.0f, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f, 0.0f, false);
			Check(std::abs(snapOff.y) < 1e-4f, "Normal >2.5m teleport with allowBlinkGlide=false still hard-snaps to 0");

			const auto f0 = csBlink.ComputeLagOffset(pBlink, camBlink, 0.0f, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f, 0.0f, true);
			float maxOvershootY = 0.0f;
			CameraVec3 at150ms{};
			for (int i = 1; i <= 15; ++i) {
				const auto off = csBlink.ComputeLagOffset(pBlink, camBlink, 0.0f, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f, 0.0f, false);
				maxOvershootY = std::max(maxOvershootY, off.y);
				if (i == 9) at150ms = off;  // ~150 ms
			}
			std::printf("  Blink 6m Whip-Glide: f0=%.2fm @150ms=%.2fm overshoot=%.4fm\n",
				f0.y, at150ms.y, maxOvershootY);
			Check(f0.y < -4.5f && f0.y > -6.0f, "Blink frame 0 holds camera smoothly behind 6m jump instead of hard-cutting");
			Check(std::abs(at150ms.y) < 1.15f, "Blink whip-glide closes >80% of 6m jump within 150 ms");
			Check(maxOvershootY <= 1e-4f, "Blink whip-glide settles with exact zero forward overshoot");
		}
	}

	void TestDynamicAAACameraChoreography()
	{
		using namespace OSF::Locomotion::Config;
		constexpr float dt = 1.0f / 60.0f;

		CameraFramingController fc;
		CameraFramingConfig cfg{};
		cfg.preset = CameraFramingPreset::kMedium;
		cfg.enableDynamicFraming = true;

		CameraFramingInput in{};
		in.canApply = true;
		in.hasValidNodes = true;
		in.vanillaCamX = 0.01f;
		in.vanillaCamY = -1.18f;
		in.vanillaCamZ = -0.02f;
		in.vanillaTgtX = 0.56f;
		in.vanillaTgtY = -0.43f;
		in.vanillaTgtZ = 1.54f;
		in.vanillaWorldFovDeg = 90.0f;
		in.prevWallArmDistM = 2.20f;
		in.dt = dt;

		// 1. Idle / Walk intimacy (-2.06 m, 80.0 deg) -> Jog exact (-2.20 m, 80.0 deg) -> Sprint momentum (-2.52 m, 85.5 deg).
		CameraFramingOutput idleOut{};
		for (int i = 0; i < 60; ++i) idleOut = fc.Step(in, cfg);

		in.horizontalSpeedMps = 4.0f;
		CameraFramingOutput jogOut{};
		for (int i = 0; i < 90; ++i) jogOut = fc.Step(in, cfg);

		in.horizontalSpeedMps = 6.35f;
		in.isSprinting = true;
		CameraFramingOutput sprAt180ms{}, sprOut{};
		for (int i = 0; i < 120; ++i) {
			sprOut = fc.Step(in, cfg);
			if (i == 10) sprAt180ms = sprOut;
		}
		Check(!sprOut.transitioning, "Continuous sprint breathing never raises discrete transitioning flag (keeps WallEaseOut armed)");

		// Verify asymmetric sprint decay: slower unhurried ease-out on stop than fast ramp-in on launch!
		in.horizontalSpeedMps = 4.0f;
		in.isSprinting = false;
		CameraFramingOutput decelAt180ms{};
		for (int i = 0; i < 11; ++i) decelAt180ms = fc.Step(in, cfg);

		std::printf("  AAA Gait Breathing: Idle=%.2fm Jog=%.2fm(%.1fd) Sprint=%.2fm(%.1fd)\n",
			idleOut.camY, jogOut.camY, jogOut.worldFovDeg, sprOut.camY, sprOut.worldFovDeg);
		Check(Near(idleOut.camY, -2.06f, 0.03f) && Near(idleOut.worldFovDeg, 80.0f, 0.1f),
			"Idle/walk holstered framing eases gently closer (-2.06 m) for cinematic intimacy");
		Check(Near(jogOut.camY, -2.20f, 0.03f) && Near(jogOut.worldFovDeg, 80.0f, 0.1f),
			"Jog holstered framing settles at exact UE 5.8 GASP Medium (-2.20 m, 80 deg)");
		Check(Near(sprOut.camY, -2.52f, 0.04f) && Near(sprOut.worldFovDeg, 85.5f, 0.25f),
			"Full sprint smoothly pulls boom arm back (-2.52 m) and kicks FOV (+5.5 deg -> 85.5 deg)");
		Check((sprAt180ms.worldFovDeg - 80.0f) > (85.5f - decelAt180ms.worldFovDeg),
			"Sprint FOV kick ramps in faster on launch than it settles out on deceleration");

		// 2. Tactical combat focus (weapon drawn narrows FOV 80 -> 76 deg) & Airborne open-up (+0.34 m, +3.5 deg).
		in.horizontalSpeedMps = 4.0f;
		in.isSprinting = false;
		in.weaponDrawn = true;
		CameraFramingOutput combatOut{};
		for (int i = 0; i < 90; ++i) combatOut = fc.Step(in, cfg);
		Check(Near(combatOut.worldFovDeg, 76.0f, 0.2f) && Near(combatOut.camY, -1.80f, 0.03f),
			"Weapon-drawn Strafe tightens tactical focus FOV (80 -> 76 deg) at -1.80 m arm");

		in.weaponDrawn = false;
		in.isAirborne = true;
		CameraFramingOutput airOut{};
		for (int i = 0; i < 90; ++i) airOut = fc.Step(in, cfg);
		std::printf("  AAA Tactical & Airborne: CombatFov=%.1fd | Airborne=%.2fm h=%.2fm fov=%.1fd\n",
			combatOut.worldFovDeg, airOut.camY, airOut.tgtZ, airOut.worldFovDeg);
		Check(airOut.camY < -2.48f && airOut.tgtZ > 1.35f && airOut.worldFovDeg > 83.0f,
			"Airborne/boostpack state smoothly opens boom arm (+0.34 m), height (+0.08 m), and FOV (+3.5 deg)");

		// 3. Pitch-aware Look-Up / Look-Down framing curve (disabled cleanly in ADS).
		in.isAirborne = false;
		in.horizontalSpeedMps = 4.0f;
		in.enginePitchRad = -0.95f;  // steep look UP (~-54 deg)
		CameraFramingOutput lookUpOut{};
		for (int i = 0; i < 90; ++i) lookUpOut = fc.Step(in, cfg);

		in.enginePitchRad = +0.95f;  // steep look DOWN (~+54 deg)
		CameraFramingOutput lookDownOut{};
		for (int i = 0; i < 90; ++i) lookDownOut = fc.Step(in, cfg);

		in.weaponDrawn = true;
		in.isAiming = true;
		in.enginePitchRad = -0.95f;
		CameraFramingOutput aimPitchOut{};
		for (int i = 0; i < 70; ++i) aimPitchOut = fc.Step(in, cfg);

		std::printf("  AAA Pitch Curve: Up(-54d) arm=%.2fm h=%.2fm right=%.2fm | Down(+54d) arm=%.2fm h=%.2fm | ADS arm=%.2fm\n",
			lookUpOut.camY, lookUpOut.tgtZ, lookUpOut.tgtX, lookDownOut.camY, lookDownOut.tgtZ, aimPitchOut.camY);
		Check(lookUpOut.camY > -1.85f && lookUpOut.tgtZ > 1.46f && lookUpOut.tgtX > 0.45f,
			"Looking steeply UP shortens arm (avoids ground/thigh slam) and raises pivot heroically");
		Check(lookDownOut.camY < -2.48f && lookDownOut.tgtZ > 1.38f,
			"Looking steeply DOWN extends arm and raises pivot to clear character head/backpack");
		Check(Near(aimPitchOut.camY, -1.60f, 0.02f) && Near(aimPitchOut.tgtZ, 1.40f, 0.02f),
			"ADS suppresses pitch curve completely for rock-steady aiming");

		// 4. Tight-space / Corridor Shoulder Tuck: 0% tuck in open-air Close, smooth inward tuck under wall squeeze,
		//    asymmetric outward hysteresis prevents doorway pumping, and ADS keeps clear sightline!
		in.weaponDrawn = false;
		in.isAiming = false;
		in.enginePitchRad = 0.0f;
		cfg.preset = CameraFramingPreset::kClose;
		in.prevWallArmDistM = 1.65f;  // open air Close preset (no wall squeeze!)
		CameraFramingOutput closeOpenOut{};
		for (int i = 0; i < 90; ++i) closeOpenOut = fc.Step(in, cfg);
		Check(Near(closeOpenOut.tgtX, 0.40f, 0.01f) && fc.CorridorTuckFactor() < 0.02f,
			"Open-air GASP Close (1.65 m) stays 0% corridor-tucked");

		cfg.preset = CameraFramingPreset::kMedium;
		in.prevWallArmDistM = 1.02f;  // Havok wall squeezed Medium arm tight in ship corridor!
		CameraFramingOutput corridorOut{};
		for (int i = 0; i < 90; ++i) corridorOut = fc.Step(in, cfg);
		const float tuckedFactor = fc.CorridorTuckFactor();

		// Brief 100 ms doorway gap: slow outward hysteresis keeps shoulder calm instead of pumping!
		in.prevWallArmDistM = 2.20f;
		for (int i = 0; i < 6; ++i) (void)fc.Step(in, cfg);
		const float afterBriefGapFactor = fc.CorridorTuckFactor();

		in.prevWallArmDistM = 1.02f;
		in.weaponDrawn = true;
		in.isAiming = true;
		CameraFramingOutput adsCorridorOut{};
		for (int i = 0; i < 90; ++i) adsCorridorOut = fc.Step(in, cfg);

		std::printf("  AAA Corridor Tuck: OpenClose=+%.2fm | Corridor(1.02m)=+%.2fm (tuck=%.2f -> gap=%.2f) | ADS=+%.2fm\n",
			closeOpenOut.tgtX, corridorOut.tgtX, tuckedFactor, afterBriefGapFactor, adsCorridorOut.tgtX);
		Check(corridorOut.tgtX < 0.24f && tuckedFactor > 0.70f,
			"Wall-compressed corridor smoothly tucks right shoulder inward to prevent screen-edge clipping");
		Check(afterBriefGapFactor > tuckedFactor * 0.65f,
			"Asymmetric corridor release hysteresis prevents doorway/pillar shoulder pumping");
		Check(adsCorridorOut.tgtX >= 0.37f,
			"ADS corridor tuck stays conservative so player helmet never blocks crosshair");

		// 5. Holstered Landing Impact Pitch Nod + SO(3) NiMatrix3 basis rotation integrity.
		auto smoothCam = FeelProfile::MakePreset(FeelPreset::kSmooth).camera;
		smoothCam.enableCrouchOffset = true;
		smoothCam.enableWallEaseOut = true;
		const CameraVec3 p0{ 0.0f, 0.0f, 0.0f };
		const CameraVec3 cam0{ 0.0f, -2.20f, 1.45f };
		CameraSpringController csL, csH;
		(void)csL.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
		(void)csH.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
		csL.TriggerLandingImpact(7.0f, false, false, smoothCam);
		csH.TriggerLandingImpact(11.0f, true, true, smoothCam);

		float minLightNodDeg = 0.0f, maxLightNodDeg = 0.0f;
		float minHeavyNodDeg = 0.0f, maxHeavyNodDeg = 0.0f;
		for (int i = 0; i < 45; ++i) {
			(void)csL.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
			(void)csH.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
			const float lDeg = csL.LandingPitchNodRad() * (180.0f / kPi);
			const float hDeg = csH.LandingPitchNodRad() * (180.0f / kPi);
			minLightNodDeg = std::min(minLightNodDeg, lDeg);
			maxLightNodDeg = std::max(maxLightNodDeg, lDeg);
			minHeavyNodDeg = std::min(minHeavyNodDeg, hDeg);
			maxHeavyNodDeg = std::max(maxHeavyNodDeg, hDeg);
		}
		std::printf("  AAA Landing Pitch Nod: Light=%.2f deg Heavy+Suit=%.2f deg overshoot=%.4f deg\n",
			minLightNodDeg, minHeavyNodDeg, std::max(maxLightNodDeg, maxHeavyNodDeg));
		Check(minLightNodDeg < -0.45f && minLightNodDeg > -1.25f, "Light landing dips pitch gently (-0.45..-1.25 deg)");
		Check(minHeavyNodDeg < -1.65f && minHeavyNodDeg >= -2.21f, "Heavy spacesuit landing dips pitch weightily (-1.65..-2.2 deg)");
		Check(maxLightNodDeg <= 1e-4f && maxHeavyNodDeg <= 1e-4f, "Landing pitch nod has exact zero upward bounce/overshoot");

		// Verify exact SO(3) local pitch nod on row-vector (Forward, Up) basis & Zero-G inversion guard.
		CameraVec3 fwd{ 0.0f, 1.0f, 0.0f };
		CameraVec3 up{ 0.0f, 0.0f, 1.0f };
		const float nodRad = -1.5f * (kPi / 180.0f);
		Check(CameraSpringController::ApplyLocalPitchNod(fwd, up, nodRad), "ApplyLocalPitchNod accepts upright unit basis");
		const float fwdLen = std::sqrt(fwd.x * fwd.x + fwd.y * fwd.y + fwd.z * fwd.z);
		const float upLen = std::sqrt(up.x * up.x + up.y * up.y + up.z * up.z);
		const float dotFU = fwd.x * up.x + fwd.y * up.y + fwd.z * up.z;
		Check(Near(fwdLen, 1.0f, 1e-5f) && Near(upLen, 1.0f, 1e-5f) && Near(dotFU, 0.0f, 1e-5f),
			"ApplyLocalPitchNod preserves exact SO(3) orthonormality");
		Check(Near(std::atan2(fwd.z, std::hypot(fwd.x, fwd.y)), nodRad, 1e-5f),
			"Negative pitch nod tilts camera forward vector downward by exact delta angle");
		CameraVec3 invFwd{ 0.0f, 1.0f, 0.0f };
		CameraVec3 invUp{ 0.0f, 0.0f, -1.0f };
		Check(!CameraSpringController::ApplyLocalPitchNod(invFwd, invUp, nodRad),
			"ApplyLocalPitchNod safely rejects upside-down Zero-G camera basis");

		// 6. UE 5.8 Fluidity Parity:
		//    (a) 3D CameraPose basis: fast 60-deg mouse pitch flick during sprint injects ZERO phantom spike!
		{
			CameraSpringController csPitch;
			CameraVec3 pp{ 0.0f, 0.0f, 0.0f };
			for (int i = 0; i < 40; ++i) {
				pp.y += 6.35f * dt;
				const CameraVec3 rawCam{ pp.x, pp.y - 2.20f, 1.45f };
				(void)csPitch.ComputeLagOffset(pp, rawCam, 0.0f, true, dt, smoothCam, false, 0.0f);
			}
			const float magBefore = csPitch.OffsetMagnitudeM();
			pp.y += 6.35f * dt;
			const CameraVec3 pitchedCam{ pp.x, pp.y - 1.10f, 1.45f + 1.90f };
			(void)csPitch.ComputeLagOffset(pp, pitchedCam, 0.0f, true, dt, smoothCam, false, -60.0f * (kPi / 180.0f));
			const float magAfter = csPitch.OffsetMagnitudeM();
			Check(std::abs(magAfter - magBefore) < 0.08f,
				"Fast 60-deg mouse pitch flick during sprint preserves 3D damper state with zero phantom spike");
		}

		//    (b) True W0 frequency scaling in Combat Strafe (0.67 -> 1.49x W0): settles strictly faster on abrupt stop!
		{
			CameraSpringController csFree, csStrafe;
			CameraVec3 pf{ 0.0f, 0.0f, 0.0f }, ps{ 0.0f, 0.0f, 0.0f };
			for (int i = 0; i < 60; ++i) {
				pf.y += 4.25f * dt;
				ps.y += 4.25f * dt;
				(void)csFree.ComputeLagOffset(pf, { pf.x, pf.y - 2.20f, 1.45f }, 0.0f, true, dt, smoothCam, false, 0.0f, false, 1.0f);
				(void)csStrafe.ComputeLagOffset(ps, { ps.x, ps.y - 1.80f, 1.45f }, 0.0f, true, dt, smoothCam, false, 0.0f, false, 0.67f);
			}
			const float freeStart = csFree.OffsetMagnitudeM();
			const float strafeStart = csStrafe.OffsetMagnitudeM();
			for (int i = 0; i < 9; ++i) {  // 150 ms after abrupt stop
				(void)csFree.ComputeLagOffset(pf, { pf.x, pf.y - 2.20f, 1.45f }, 0.0f, true, dt, smoothCam, false, 0.0f, false, 1.0f);
				(void)csStrafe.ComputeLagOffset(ps, { ps.x, ps.y - 1.80f, 1.45f }, 0.0f, true, dt, smoothCam, false, 0.0f, false, 0.67f);
			}
			const float freeRemainRatio = csFree.OffsetMagnitudeM() / std::max(1e-4f, freeStart);
			const float strafeRemainRatio = csStrafe.OffsetMagnitudeM() / std::max(1e-4f, strafeStart);
			std::printf("  UE5 True-W0 Strafe Stop Decay @150ms: Freecam=%.1f%% vs Strafe(1.49x W0)=%.1f%%\n",
				freeRemainRatio * 100.0f, strafeRemainRatio * 100.0f);
			Check(strafeRemainRatio < freeRemainRatio * 0.68f,
				"True W0 frequency shift makes Combat Strafe settle strictly faster than Freecam on abrupt stops");
		}

		//    (c) Exact expectedArmDistM catches gentle slow oblique wall grazing in GASP Medium (2.24m -> 1.80m)!
		{
			CameraSpringController csWall;
			const CameraVec3 pw{ 0.0f, 0.0f, 0.0f };
			const float expectedDist = 2.24f;
			(void)csWall.ComputeLagOffset(pw, { 0.0f, -2.24f, 1.45f }, 0.0f, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f, 0.0f, false, expectedDist);
			// Slowly graze a wall at 0.8 m/s down to 1.80 m (never hitting wallFadeFarM=1.55m or 2.5 m/s rate!).
			for (int i = 1; i <= 33; ++i) {
				const float d = 2.24f - 0.44f * (static_cast<float>(i) / 33.0f);
				(void)csWall.ComputeLagOffset(pw, { 0.0f, -d, 1.45f }, 0.0f, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f, 0.0f, false, expectedDist);
			}
			// Now step past corner -> raw camera snaps back out to 2.24 m; Wall Pull=10 must ease it out smoothly!
			const auto rel = csWall.ComputeLagOffset(pw, { 0.0f, -2.24f, 1.45f }, 0.0f, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f, 0.0f, false, expectedDist);
			Check(csWall.IsWallEasingOut() && rel.y > 0.30f,
				"Known expectedArmDistM arms Wall Pull=10 ease-out even on slow oblique grazing (> 1.55 m)");
		}

		//    (d) Exact rawDt frame-time jitter immunity: varying dt [8ms..24ms] with matching dPivot=v*dt has <2mm ripple!
		{
			CameraSpringController csJit;
			CameraVec3 pj{ 0.0f, 0.0f, 0.0f };
			constexpr float kJitDts[] = { 0.008f, 0.024f, 0.011f, 0.019f, 0.009f, 0.022f };
			float minSteady = 99.0f, maxSteady = 0.0f;
			for (int i = 0; i < 90; ++i) {
				const float jdt = kJitDts[i % 6];
				pj.y += 4.25f * jdt;
				const auto off = csJit.ComputeLagOffset(pj, { 0.0f, pj.y - 2.20f, 1.45f }, 0.0f, true, jdt, smoothCam);
				if (i >= 60) {
					minSteady = std::min(minSteady, -off.y);
					maxSteady = std::max(maxSteady, -off.y);
				}
			}
			std::printf("  UE5 Exact-dt Jitter Immunity (8..24ms): steady=%.1fcm ripple=%.4fm\n",
				maxSteady * 100.0f, maxSteady - minSteady);
			Check((maxSteady - minSteady) < 0.002f,
				"Exact matched dt eliminates velocity-spike micro-judder across 8..24 ms frame-time jitter");
		}

		// 7. Exact UE 5.8 GASP Close/Far Combat rigs & CameraShake_Basic Perlin micro-rumble.
		{
			const auto closeStrafe = CameraFramingController::ResolveTargetRig(CameraFramingPreset::kClose, true, false, false, 0.0f);
			const auto closeAim = CameraFramingController::ResolveTargetRig(CameraFramingPreset::kClose, true, true, false, 0.0f);
			const auto farStrafe = CameraFramingController::ResolveTargetRig(CameraFramingPreset::kFar, true, false, false, 0.0f);
			const auto farAim = CameraFramingController::ResolveTargetRig(CameraFramingPreset::kFar, true, true, false, 0.0f);
			Check(Near(closeStrafe.armDistM, 1.40f, 1e-3f) && Near(closeStrafe.rightOffsetM, 0.40f, 1e-3f) && Near(closeStrafe.heightM, 1.50f, 1e-3f),
				"Close_Strafe matches exact UE 5.8 GASP (-1.40 m, +0.40 m, 1.50 m)");
			Check(Near(closeAim.armDistM, 1.25f, 1e-3f) && Near(closeAim.rightOffsetM, 0.40f, 1e-3f) && Near(closeAim.heightM, 1.50f, 1e-3f),
				"Close_Aim matches UE 5.8 GASP (+0.40 m, 1.50 m) clamped at 1.25 m fade-safe arm");
			Check(Near(farStrafe.armDistM, 2.50f, 1e-3f) && Near(farStrafe.rightOffsetM, 0.60f, 1e-3f) && Near(farStrafe.heightM, 1.40f, 1e-3f),
				"Far_Strafe matches exact UE 5.8 GASP (-2.50 m, +0.60 m, 1.40 m)");
			Check(Near(farAim.armDistM, 2.20f, 1e-3f) && Near(farAim.rightOffsetM, 0.60f, 1e-3f) && Near(farAim.heightM, 1.40f, 1e-3f),
				"Far_Aim matches exact UE 5.8 GASP (-2.20 m, +0.60 m, 1.40 m)");

			// Perlin impact shake: calm 1G hop = exact 0.0 deg; heavy slam = subtle bounded rumble settling to 0.0 deg.
			CameraSpringController csHop, csSlam, csBoost;
			(void)csHop.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
			(void)csSlam.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
			(void)csBoost.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
			csHop.TriggerLandingImpact(3.5f, false, false, smoothCam);
			csSlam.TriggerLandingImpact(11.0f, true, true, smoothCam);
			csBoost.TriggerThrustKick(true, smoothCam);

			float maxHopShake = 0.0f, maxSlamPitch = 0.0f, maxSlamRoll = 0.0f, maxBoostPitch = 0.0f;
			for (int i = 0; i < 25; ++i) {
				(void)csHop.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
				(void)csSlam.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
				(void)csBoost.ComputeLagOffset(p0, cam0, 0.0f, true, dt, smoothCam);
				maxHopShake = std::max(maxHopShake, std::abs(csHop.ImpactShakePitchRad()) + std::abs(csHop.ImpactShakeRollRad()));
				maxSlamPitch = std::max(maxSlamPitch, std::abs(csSlam.ImpactShakePitchRad()) * (180.0f / kPi));
				maxSlamRoll = std::max(maxSlamRoll, std::abs(csSlam.ImpactShakeRollRad()) * (180.0f / kPi));
				maxBoostPitch = std::max(maxBoostPitch, std::abs(csBoost.ImpactShakePitchRad()) * (180.0f / kPi));
			}
			std::printf("  UE5 GASP Perlin Shake: hop=%.4f | heavySlam=(P=%.2fd, R=%.2fd) end=%.4f | dashP=%.2fd\n",
				maxHopShake, maxSlamPitch, maxSlamRoll,
				std::abs(csSlam.ImpactShakePitchRad()) + std::abs(csSlam.ImpactShakeRollRad()), maxBoostPitch);
			Check(maxHopShake < 1e-6f, "Normal light 1G hop stays completely calm (zero Perlin shake)");
			Check(maxSlamPitch > 0.08f && maxSlamPitch <= 0.85f && maxSlamRoll > 0.05f && maxSlamRoll <= 0.65f,
				"Heavy spacesuit slam triggers subtle bounded Perlin pitch/roll micro-rumble");
			Check(std::abs(csSlam.ImpactShakePitchRad()) < 1e-6f && std::abs(csSlam.ImpactShakeRollRad()) < 1e-6f,
				"Perlin impact shake decays cleanly back to exact 0.000 deg after 0.30 s");
			Check(maxBoostPitch > 0.05f && maxBoostPitch <= 0.70f,
				"Grav Dash ignition triggers crisp bounded Perlin micro-rumble");

			// Combined SO(3) Pitch + Roll matrix integrity check.
			CameraVec3 r{ 1.0f, 0.0f, 0.0f }, f{ 0.0f, 1.0f, 0.0f }, u{ 0.0f, 0.0f, 1.0f };
			Check(CameraSpringController::ApplyLocalPitchAndRoll(r, f, u, -1.2f * (kPi / 180.0f), 0.5f * (kPi / 180.0f)),
				"ApplyLocalPitchAndRoll accepts upright unit basis");
			auto dot3 = [](const CameraVec3& a, const CameraVec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; };
			Check(Near(dot3(r, r), 1.0f, 1e-5f) && Near(dot3(f, f), 1.0f, 1e-5f) && Near(dot3(u, u), 1.0f, 1e-5f) &&
			      Near(dot3(r, f), 0.0f, 1e-5f) && Near(dot3(f, u), 0.0f, 1e-5f) && Near(dot3(r, u), 0.0f, 1e-5f),
				"ApplyLocalPitchAndRoll preserves exact SO(3) orthonormality across all 3 basis axes");
		}

		// 8. Dynamic Lateral Framing Lead, Smooth Left/Right Shoulder Swap, and Steadicam Curve Roll Banking.
		{
			// (a) Dynamic Lateral Lead: running screen-left opens left view; running screen-right opens right view;
			//     combat/ADS cleanly anchors back to chosen shoulder.
			CameraFramingController fcLead;
			CameraFramingConfig cfgLead{};
			cfgLead.preset = CameraFramingPreset::kMedium;
			cfgLead.enableDynamicFraming = true;
			CameraFramingInput inLead = in;
			inLead.weaponDrawn = false;
			inLead.isAiming = false;
			inLead.enginePitchRad = 0.0f;
			inLead.prevWallArmDistM = 2.20f;
			inLead.horizontalSpeedMps = 4.25f;

			inLead.cameraLateralSpeedMps = -4.25f;  // carving LEFT across screen
			CameraFramingOutput leadLeftOut{};
			for (int i = 0; i < 120; ++i) leadLeftOut = fcLead.Step(inLead, cfgLead);

			inLead.cameraLateralSpeedMps = +4.25f;  // carving RIGHT across screen
			CameraFramingOutput leadRightOut{};
			for (int i = 0; i < 120; ++i) leadRightOut = fcLead.Step(inLead, cfgLead);

			inLead.weaponDrawn = true;              // combat Strafe cancels lateral lead cleanly
			CameraFramingOutput leadCombatOut{};
			for (int i = 0; i < 120; ++i) leadCombatOut = fcLead.Step(inLead, cfgLead);

			// (b) Smooth Left Shoulder Swap: flips +0.40/-0.40 (Freecam) & +0.50/-0.50 (ADS) with 0 yaw skew!
			inLead.weaponDrawn = false;
			inLead.cameraLateralSpeedMps = 0.0f;
			cfgLead.leftShoulder = true;
			CameraFramingOutput leftFreeOut{};
			for (int i = 0; i < 100; ++i) leftFreeOut = fcLead.Step(inLead, cfgLead);

			inLead.weaponDrawn = true;
			inLead.isAiming = true;
			CameraFramingOutput leftAdsOut{};
			for (int i = 0; i < 60; ++i) leftAdsOut = fcLead.Step(inLead, cfgLead);

			inLead.weaponDrawn = false;
			inLead.isAiming = false;
			inLead.prevWallArmDistM = 1.02f;        // Left-shoulder corridor tuck stays symmetric!
			CameraFramingOutput leftCorridorOut{};
			for (int i = 0; i < 100; ++i) leftCorridorOut = fcLead.Step(inLead, cfgLead);

			std::printf("  AAA Lateral Lead & Shoulder Swap: LeftCarve=+%.2fm RightCarve=+%.2fm Combat=+%.2fm | LeftFree=%.2fm LeftADS=%.2fm LeftCorr=%.2fm\n",
				leadLeftOut.tgtX, leadRightOut.tgtX, leadCombatOut.tgtX,
				leftFreeOut.tgtX, leftAdsOut.tgtX, leftCorridorOut.tgtX);
			Check(leadLeftOut.tgtX < 0.23f && leadLeftOut.tgtX > 0.14f,
				"Carving screen-LEFT shifts framing left (+0.40 -> ~+0.19 m) to see into the turn");
			Check(leadRightOut.tgtX > 0.57f && leadRightOut.tgtX < 0.65f,
				"Carving screen-RIGHT shifts framing right (+0.40 -> ~+0.61 m) to see into the turn");
			Check(Near(leadCombatOut.tgtX, 0.50f, 0.02f),
				"Weapon-drawn combat relaxes lateral lead back to exact +0.50 m shoulder anchor");
			Check(Near(leftFreeOut.camX, 0.0f, 1e-4f) && Near(leftFreeOut.tgtX, -0.40f, 0.02f),
				"Left shoulder swap smoothly mirrors Freecam to -0.40 m with exact 0 crosshair yaw skew");
			Check(Near(leftAdsOut.camX, 0.0f, 1e-4f) && Near(leftAdsOut.tgtX, -0.50f, 0.02f),
				"Left shoulder swap mirrors ADS to -0.50 m with exact 0 crosshair yaw skew");
			Check(leftCorridorOut.tgtX > -0.24f && leftCorridorOut.tgtX < -0.10f,
				"Left shoulder corridor tuck mirrors symmetrically toward center");

			// (c) Steadicam Curve Roll Banking: 0 deg standing mouse spin, subtle +/-0.7..1.45 deg carving,
			//     zero twitch on fast 90-deg snap, and 0 deg in combat/ADS!
			CameraSpringController csRoll;
			CameraVec3 pr{ 0.0f, 0.0f, 0.0f };
			float yaw = 0.0f;
			// Standing still while spinning mouse at 2.0 rad/s -> exact 0.0000 deg roll!
			float maxStandRollDeg = 0.0f;
			for (int i = 0; i < 45; ++i) {
				yaw += 2.0f * dt;
				const CameraVec3 rCam{ pr.x - 2.20f * std::sin(yaw), pr.y - 2.20f * std::cos(yaw), 1.45f };
				(void)csRoll.ComputeLagOffset(pr, rCam, yaw, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f, 0.0f, false, 0.0f, true);
				maxStandRollDeg = std::max(maxStandRollDeg, std::abs(csRoll.CurveRollRad()) * (180.0f / kPi));
			}
			// Holstered right curve: moving screen-right + turning right -> positive clockwise bank!
			yaw = 0.0f;
			csRoll.Reset();
			for (int i = 0; i < 60; ++i) {
				yaw += 1.5f * dt;
				const float rx = std::cos(yaw), ry = -std::sin(yaw);
				const float fx = std::sin(yaw), fy = std::cos(yaw);
				pr.x += (fx * 4.5f + rx * 2.5f) * dt;
				pr.y += (fy * 4.5f + ry * 2.5f) * dt;
				const CameraVec3 rCam{ pr.x - 2.20f * fx, pr.y - 2.20f * fy, 1.45f };
				(void)csRoll.ComputeLagOffset(pr, rCam, yaw, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f, 0.0f, false, 0.0f, true);
			}
			const float rightCurveDeg = csRoll.CurveRollRad() * (180.0f / kPi);

			// Combat draw (allowCurveRoll = false) settles smoothly back to exact 0.000 deg!
			for (int i = 0; i < 45; ++i) {
				yaw += 1.5f * dt;
				const float fx = std::sin(yaw), fy = std::cos(yaw);
				pr.x += fx * 4.5f * dt;
				pr.y += fy * 4.5f * dt;
				const CameraVec3 rCam{ pr.x - 2.20f * fx, pr.y - 2.20f * fy, 1.45f };
				(void)csRoll.ComputeLagOffset(pr, rCam, yaw, true, dt, smoothCam, false, 0.0f, false, 0.67f, 1.0f, 0.0f, false, 0.0f, false);
			}
			const float combatRollDeg = csRoll.CurveRollRad() * (180.0f / kPi);

			// Single-frame 90-deg mouse snap while running straight forward injects ZERO roll twitch!
			csRoll.Reset();
			pr = { 0.0f, 0.0f, 0.0f };
			for (int i = 0; i < 20; ++i) {
				pr.y += 5.0f * dt;
				(void)csRoll.ComputeLagOffset(pr, { 0.0f, pr.y - 2.20f, 1.45f }, 0.0f, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f, 0.0f, false, 0.0f, true);
			}
			pr.y += 5.0f * dt;
			(void)csRoll.ComputeLagOffset(pr, { -2.20f, pr.y, 1.45f }, kPi * 0.5f, true, dt, smoothCam, false, 0.0f, false, 1.0f, 1.0f, 0.0f, false, 0.0f, true);
			const float snapRollDeg = std::abs(csRoll.CurveRollRad()) * (180.0f / kPi);

			std::printf("  AAA Steadicam Curve Roll: StandSpin=%.4fd | RightCurve=+%.2fd | Combat=%.4fd | 90dSnap=%.4fd\n",
				maxStandRollDeg, rightCurveDeg, combatRollDeg, snapRollDeg);
			Check(maxStandRollDeg < 1e-4f, "Standing mouse spin produces exact 0.000 deg curve roll");
			Check(rightCurveDeg > 0.70f && rightCurveDeg <= 1.46f,
				"Holstered right curve banks smoothly right (+0.70..+1.45 deg)");
			Check(std::abs(combatRollDeg) < 0.02f, "Weapon-drawn combat settles Steadicam curve roll cleanly back to 0 deg");
			Check(snapRollDeg < 0.05f, "Instant 90-deg mouse snap injects zero horizon roll twitch");
		}
	}

	void TestSmoothMoverSCurveAccelAndAuthoritativeVelocity()
	{
		using namespace OSF::Locomotion::Config;
		using namespace OSF::Locomotion::Matching;
		constexpr float dt = 1.0f / 60.0f;

		const auto smoothCfg = FeelProfile::MakePreset(FeelPreset::kSmooth).mover;
		const auto respCfg = FeelProfile::MakePreset(FeelPreset::kResponsive).mover;

		// 1. C2 S-curve acceleration ramp: Smooth preset ramps initial frame-0 acceleration smoothly
		//    (< 55% of Responsive's step jump) while converging cleanly to 4.25 m/s with 0 overshoot!
		SmoothMover smSmooth, smResp;
		const auto s0 = smSmooth.Step(0.0f, 1.0f, false, false, 0.0f, 0.0f, dt, smoothCfg);
		const auto r0 = smResp.Step(0.0f, 1.0f, false, false, 0.0f, 0.0f, dt, respCfg);
		const float accSmooth0 = s0.speed / dt;
		const float accResp0 = r0.speed / dt;
		Check(accSmooth0 > 0.5f && accSmooth0 < accResp0 * 0.55f,
			"Smooth preset S-curve accel eliminates infinite-jerk frame-0 acceleration jump");

		float maxSmoothSpd = s0.speed;
		for (int i = 0; i < 65; ++i) {
			const auto out = smSmooth.Step(0.0f, 1.0f, false, false, 0.0f, 0.0f, dt, smoothCfg);
			maxSmoothSpd = std::max(maxSmoothSpd, out.speed);
		}
		Check(smSmooth.Speed() > 4.05f && maxSmoothSpd <= 4.26f,
			"Smooth preset S-curve accel converges cleanly to 4.25 m/s jog speed with zero overshoot");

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
			tp.UpdateHistory(t, 0.0f, capY, 0.0f, 0.0f, 0.0f, 1.0f, false, false, q, {}, false, false, 0.0f,
				/*a_hasAuthVel=*/true, 0.0f, 4.25f);
		}
		Check(Near(tp.SmoothedVelY(), 4.25f, 1e-3f),
			"TrajectoryPredictor uses authoritative SmoothMover velocity at 0ms phase lag when unobstructed");

		// Simulate wall block (capsule stops moving for 6 frames while SmoothMover hasn't bled yet):
		for (int i = 0; i < 6; ++i) {
			t += dt;
			tp.UpdateHistory(t, 0.0f, capY, 0.0f, 0.0f, 0.0f, 1.0f, false, false, q, {}, false, false, 0.0f,
				/*a_hasAuthVel=*/true, 0.0f, 4.25f);
		}
		Check(tp.SmoothedVelY() < 2.5f,
			"TrajectoryPredictor wall-honesty guard blends down when physical capsule is pinned against a wall");
	}

	void TestResponsiveTightStopsDynamicSpeedAndGamepadWalk()
	{
		using namespace OSF::Locomotion::Config;
		using namespace OSF::Locomotion::Matching;
		constexpr float dt = 1.0f / 60.0f;

		const auto respProf = FeelProfile::MakePreset(FeelPreset::kResponsive);
		const auto smoothProf = FeelProfile::MakePreset(FeelPreset::kSmooth);

		// 1. Responsive preset stops ~35-45% shorter from 4.25 m/s jog than Smooth (~0.56 m vs ~0.92 m)
		//    so players don't overshoot terminals or doorways, both free-braking and with kStop root motion.
		SmoothMover smResp, smSmooth, smRespRm;
		smResp.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
		smSmooth.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
		smRespRm.SyncFromActual(0.0f, 0.0f, 0.0f, 4.25f);
		float distResp = 0.0f, distSmooth = 0.0f, distRespRm = 0.0f;
		for (int i = 0; i < 45; ++i) {
			const auto oR = smResp.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, respProf.mover);
			const auto oS = smSmooth.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, smoothProf.mover);
			// Simulate Run_Stop_F flat early prefix + decay (4.2 -> 0 over 0.48s)
			const float clipSpd = std::max(0.0f, 4.25f * (1.0f - static_cast<float>(i) / 28.0f));
			const RootMotionDrive rmStop{ RootMotionMode::kStop, clipSpd, false, 0.0f, false };
			const auto oRm = smRespRm.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, respProf.mover, false, rmStop);
			distResp += oR.speed * dt;
			distSmooth += oS.speed * dt;
			distRespRm += oRm.speed * dt;
		}
		std::printf("  Stop distance (4.25 m/s jog): Responsive=%.2fm (RM=%.2fm) vs Smooth=%.2fm\n",
			distResp, distRespRm, distSmooth);
		Check(distResp >= 0.42f && distResp <= 0.65f,
			"Responsive jog stop lands crisply in ~0.42-0.65 m (no terminal overshoot)");
		Check(distRespRm >= 0.42f && distRespRm <= 0.68f,
			"Responsive root-motion-coupled jog stop stays tight (< 0.68 m)");
		Check(distSmooth >= 0.80f && distSmooth <= 1.05f,
			"Smooth preset preserves full UE 5.8 GASP weighted ~0.92 m stop settle");
		Check(respProf.stopDebounceSec < smoothProf.stopDebounceSec,
			"Responsive preset uses shorter stop debounce than Smooth");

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
		Check(halfTilt.walkMode && halfTilt.targetSpeedMps > 1.30f && halfTilt.targetSpeedMps < 1.55f,
			"Gamepad 50% stick stays in Walk mode with natural ~1.41 m/s pace (no double-scaling to 0.85 m/s)");

		const auto highWalk = gr.Resolve({
			.inputMag = 0.68f, .usingGamepadStick = true, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 3.10f, .speedScale = 1.0f
		});
		Check(highWalk.walkMode && highWalk.targetSpeedMps > 1.70f && highWalk.targetSpeedMps < 2.05f,
			"Gamepad 68% stick stays inside Walk gait hysteresis while ramping speed smoothly toward jog");

		const auto enterJog = gr.Resolve({
			.inputMag = 0.74f, .usingGamepadStick = true, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 3.50f, .speedScale = 1.0f
		});
		Check(!enterJog.walkMode && enterJog.targetSpeedMps > 2.25f && enterJog.targetSpeedMps < 2.50f,
			"Gamepad 74% stick enters Jog smoothly with zero step cliff across 0.72 latch");

		// Sweep upward (0.09 -> 1.00) and downward (1.00 -> 0.09) in 0.01 steps: strictly monotonic & C0 continuous!
		GaitSpeedResolver grSweep;
		float prevSpd = 0.0f;
		float maxJumpUp = 0.0f;
		for (int i = 9; i <= 100; ++i) {
			const float m = static_cast<float>(i) * 0.01f;
			const auto s = grSweep.Resolve({
				.inputMag = m, .usingGamepadStick = true, .sprinting = false, .sneaking = false,
				.holstered = true, .vanillaOutSpeed = 4.25f * m, .speedScale = 1.0f
			});
			if (i > 9) {
				Check(s.targetSpeedMps >= prevSpd - 1e-5f, "Gamepad analog speed is strictly non-decreasing upward");
				maxJumpUp = std::max(maxJumpUp, std::abs(s.targetSpeedMps - prevSpd));
			}
			prevSpd = s.targetSpeedMps;
		}
		float maxJumpDown = 0.0f;
		for (int i = 99; i >= 9; --i) {
			const float m = static_cast<float>(i) * 0.01f;
			const auto s = grSweep.Resolve({
				.inputMag = m, .usingGamepadStick = true, .sprinting = false, .sneaking = false,
				.holstered = true, .vanillaOutSpeed = 4.25f * m, .speedScale = 1.0f
			});
			Check(s.targetSpeedMps <= prevSpd + 1e-5f, "Gamepad analog speed is strictly non-increasing downward");
			maxJumpDown = std::max(maxJumpDown, std::abs(s.targetSpeedMps - prevSpd));
			prevSpd = s.targetSpeedMps;
		}
		Check(maxJumpUp < 0.085f && maxJumpDown < 0.085f,
			"Gamepad analog speed curve has zero cliff across 0.58/0.72 gait hysteresis (C0 continuous)");
		Check(prevSpd > 0.55f && prevSpd < 0.72f,
			"Gamepad subtle stick tilt (0.09) provides fine ~0.61 m/s creep speed for tight interiors");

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
		Check(encumberedPad.walkMode && Near(encumberedPad.targetSpeedMps, 1.70f, 0.05f),
			"Over-encumbered full stick honors Starfield walk cap cleanly");

		// 4. Keyboard dynamic SpeedMult scaling: Amp (+35%) & slowed (50%) classify walk vs jog accurately
		//    and SmoothMover + TrajectoryPredictor + MotionMatcher stay in Run gait (never false Sprint_Stop!).
		const auto ampJogKb = gr.Resolve({
			.inputMag = 1.0f, .usingGamepadStick = false, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 6.50f, .speedScale = 1.35f
		});
		Check(!ampJogKb.walkMode && Near(ampJogKb.targetSpeedMps, 4.25f * 1.35f, 0.02f),
			"Amp (+35%) keyboard jog scales SmoothMover target to 5.74 m/s");

		const auto slowedJogKb = gr.Resolve({
			.inputMag = 1.0f, .usingGamepadStick = false, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 2.25f, .speedScale = 0.50f
		});
		Check(!slowedJogKb.walkMode && Near(slowedJogKb.targetSpeedMps, 4.25f * 0.50f, 0.02f),
			"Slowed (50% SpeedMult) keyboard jog is NOT misclassified as walk or double-slowed");

		const auto lockedMove = gr.Resolve({
			.inputMag = 1.0f, .usingGamepadStick = false, .sprinting = false, .sneaking = false,
			.holstered = true, .vanillaOutSpeed = 0.0f, .speedScale = 1.0f
		});
		Check(lockedMove.movementLocked && Near(lockedMove.targetSpeedMps, 0.0f, 1e-4f),
			"Explicit vanillaOutSpeed==0 movement lock zeroes target speed cleanly");

		// Verify SmoothMover reaches 5.74 m/s on Amp and TrajectoryPredictor normalizes mocap speed to ~3.75 m/s!
		SmoothMover smAmp;
		TrajectoryPredictor tpAmp;
		QueryFeatures qAmp{};
		float yAmp = 0.0f;
		double tAmp = 0.0;
		for (int i = 0; i < 60; ++i) {
			const auto out = smAmp.Step(0.0f, 1.0f, false, false, 0.0f, 0.0f, dt, respProf.mover, false, {}, 1.35f, ampJogKb.targetSpeedMps);
			tAmp += dt;
			yAmp += out.velY * dt;
			tpAmp.UpdateHistory(tAmp, 0.0f, yAmp, 0.0f, 0.0f, 0.0f, 1.0f, false, false, qAmp,
				respProf.trajectory, false, false, 0.0f, true, out.velX, out.velY, 1.35f, ampJogKb.targetSpeedMps);
		}
		Check(smAmp.Speed() > 5.50f && smAmp.Speed() <= 5.76f,
			"SmoothMover reaches 5.74 m/s jog speed under Amp (+35% SpeedMult)");
		Check(Near(qAmp.speedScale, 1.35f, 1e-3f) && qAmp.smoothedSpeedXY > 3.55f && qAmp.smoothedSpeedXY < 3.90f,
			"TrajectoryPredictor keeps Amp jog in exact Run mocap space (~3.75 m/s) while actualSpeedXY=5.74 m/s");

		// Verify MotionMatcher stop eligibility normalizes Amp jog (5.74 m/s / 1.35 = 4.25 m/s) into RunStop, NOT SprintStop!
		ClipEntry runStopClip{};
		runStopClip.isStop = true;
		runStopClip.gait = ClipGait::kRunStop;
		ClipEntry sprintStopClip{};
		sprintStopClip.isStop = true;
		sprintStopClip.gait = ClipGait::kSprint;
		QueryFeatures qAmpStop{};
		qAmpStop.actualSpeedXY = 5.65f;
		qAmpStop.speedScale = 1.35f;
		qAmpStop.desiredSpeedXY = 0.0f;
		qAmpStop.isMoving = false;
		const auto qAmpStopCtx = MotionMatcher::QueryEvalContext::Build(qAmpStop);
		Check(MotionMatcher::IsClipAllowedForQueryCtx(runStopClip, qAmpStop, qAmpStopCtx, false, 0),
			"Amp jog release (5.65 m/s @ 1.35x) selects Run_Stop_F");
		Check(!MotionMatcher::IsClipAllowedForQueryCtx(sprintStopClip, qAmpStop, qAmpStopCtx, false, 0),
			"Amp jog release (5.65 m/s @ 1.35x) does NOT falsely trigger Sprint_Stop_F");

		// 5. DirectionalMode Stride coexistence & Hand Scanner gate.
		Check(ResolveDirectionalEnabled(DirectionalMode::kAuto, false), "DirectionalMode=Auto active when Stride absent");
		Check(!ResolveDirectionalEnabled(DirectionalMode::kAuto, true), "DirectionalMode=Auto yields when Stride present");
		Check(ResolveDirectionalEnabled(DirectionalMode::kEnabled, true), "DirectionalMode=On forces active even with Stride");
		Check(!ResolveDirectionalEnabled(DirectionalMode::kDisabled, false), "DirectionalMode=Off disables directional independently");

		const auto scanGate = EvaluateDirectionalGate({
			.enabled = true, .inThirdPersonState = true, .holstered = true,
			.paused = false, .osfScenePlaying = false, .scannerForcesCameraFacing = true
		});
		Check(!scanGate.active && !scanGate.wantsScreenSpaceSetting,
			"Optional scannerCameraFacing reverts to camera-facing cleanly when Hand Scanner is open");

		// 6. Camera-facing holstered policy (DirectionalMode=Off without Stride OR ScannerCameraFacing active):
		Check(ResolveHolsteredMotionPolicy(true, false, false, true) == HolsteredMotionPolicy::kFree360FullBody,
			"Holstered 360 active uses Free360 full-body bank");
		Check(ResolveHolsteredMotionPolicy(false, true, false, true) == HolsteredMotionPolicy::kFree360FullBody,
			"Stride standby (DyMC owns 360) still uses Free360 full-body bank");
		Check(ResolveHolsteredMotionPolicy(false, false, false, true) == HolsteredMotionPolicy::kCameraStrafeFullBody,
			"DirectionalMode=Off without Stride uses full-body 8-way camera strafe bank (no forward-only backpedal)");
		Check(ResolveHolsteredMotionPolicy(false, false, false, false) == HolsteredMotionPolicy::kYield,
			"DirectionalMode=Off without Stride or strafe bank yields cleanly to vanilla");
		Check(ResolveHolsteredMotionPolicy(true, false, true, true) == HolsteredMotionPolicy::kCameraStrafeFullBody,
			"ScannerCameraFacing while Hand Scanner open routes holstered MM into 8-way camera strafe");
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
		(void)tracker.Update(BindingDevice::kKeyboard, 0x43u, 0u, false); // simulate key-up after unbind
		Check(!tracker.IsHeld(Action::kSneak), "Releasing key after remap/unbind clears Sneak without sticking");
	}

	void TestSignedArmCarriageAndAntiClipFloor()
	{
		using namespace OSF::Locomotion::Animation;
		using namespace OSF::Locomotion::Matching;

		// Build a minimal 8-joint chest/clavicle/biceps/forearm hierarchy in actor-space identity bind.
		// 0=COM, 1=Chest, 2=L_Clav, 3=L_Bi, 4=L_Fa, 5=R_Clav, 6=R_Bi, 7=R_Fa
		ArmClearanceChainIndices chain{};
		chain.com = 0;
		chain.spine = { 1, -1, -1, -1 };
		chain.lClavicle = 2; chain.lBiceps = 3; chain.lForearm = 4;
		chain.rClavicle = 5; chain.rBiceps = 6; chain.rForearm = 7;

		auto makePose = [](float a_baseAbductDeg) {
			std::vector<InertialPoseJoint> pose(8);
			const float rad = a_baseAbductDeg * (OSF::Locomotion::Math::kPi / 180.0f);
			// Forearm local vector points downward and outward at a_baseAbductDeg from -Z.
			pose[4].pos[0] = -std::sin(rad) * 0.30f; pose[4].pos[1] = 0.0f; pose[4].pos[2] = -std::cos(rad) * 0.30f;
			pose[7].pos[0] = +std::sin(rad) * 0.30f; pose[7].pos[1] = 0.0f; pose[7].pos[2] = -std::cos(rad) * 0.30f;
			return pose;
		};

		auto measureRightAbductDeg = [](const std::vector<InertialPoseJoint>& a_p) {
			float clavW[4], biW[4], u[3];
			detail::QuatMul(a_p[1].rot, a_p[5].rot, clavW);
			detail::QuatMul(clavW, a_p[6].rot, biW);
			warp_detail::QuatRotVec(biW, a_p[7].pos, u);
			return std::atan2(u[0], -u[2]) * (180.0f / OSF::Locomotion::Math::kPi);
		};

		// 1. Neutral (0 deg, civilian) leaves pose untouched.
		{
			auto p = makePose(12.0f);
			ArmClearanceController ctrl;
			ArmClearanceController::Config cfg{};
			cfg.userAbductDeg = 0.0f;
			ctrl.UpdateAndApply(p, chain, false, 1.0f / 60.0f, cfg);
			Check(Near(measureRightAbductDeg(p), 12.0f, 0.05f), "ArmCarriage 0 deg civilian leaves arm angle unchanged");
		}
		// 2. Narrow (-5 deg, civilian) pulls arms symmetrically inward (12 deg -> ~7 deg).
		{
			auto p = makePose(12.0f);
			ArmClearanceController ctrl;
			ArmClearanceController::Config cfg{};
			cfg.userAbductDeg = -5.0f;
			ctrl.UpdateAndApply(p, chain, false, 1.0f / 60.0f, cfg);
			const float deg = measureRightAbductDeg(p);
			Check(deg > 6.5f && deg < 7.5f, "ArmCarriage -5 deg tucks wide arms inward cleanly (~7 deg)");
		}
		// 3. Anti-clipping floor: base 5 deg + -6 deg user offset clamps safely at >= 3.5 deg (never clips torso!).
		{
			auto p = makePose(5.0f);
			ArmClearanceController ctrl;
			ArmClearanceController::Config cfg{};
			cfg.userAbductDeg = -6.0f;
			ctrl.UpdateAndApply(p, chain, false, 1.0f / 60.0f, cfg);
			const float deg = measureRightAbductDeg(p);
			Check(deg >= 3.4f && deg <= 3.7f, "ArmCarriage anti-clipping floor stops inward tuck at >= 3.5 deg");
		}
		// 4. Wide (+4 deg) stacks cleanly with spacesuit clearance (+4.5 deg).
		{
			auto p = makePose(10.0f);
			ArmClearanceController ctrl;
			ArmClearanceController::Config cfg{};
			cfg.userAbductDeg = 4.0f;
			ctrl.UpdateAndApply(p, chain, true, 1.0f / 60.0f, cfg);
			const float deg = measureRightAbductDeg(p);
			Check(deg > 18.0f && deg < 19.0f, "ArmCarriage +4 deg stacks smoothly with +4.5 deg spacesuit clearance");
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
		Check(p1.fullBodyActionHeld, "PairedAnim (bPairedLead) triggers fullBodyActionHeld");
		auto pJump = guard.Update({ .nowSec = 30.00, .pairedAnim = false, .holdSec = 0.20 });
		Check(!pJump.fullBodyActionHeld && !pJump.animObjHeld, "Large time jump resets hysteresis timers cleanly");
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
				/*a_isAimingOrDrawing=*/true, /*a_isFreeOrbiting=*/false, 0.0f, 0.0f);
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
}

int main()
{
	TestCameraToActorRemapping();
	TestReversalBrakingAndSeamWrap();
	TestStandingFreeOrbitPreservesHeading();
	TestCameraSpringLagAndZeroOrbitLag();
	TestSmoothMoverStartTurnReverseStopAndWall();
	TestDirectionalGateWithOsfScenes();
	TestSmoothMoverMouseSweepPast180AndExitAlignment();
	TestSmoothMoverRootMotionStopAndTurn180();
	TestFeelPresetsAndSmoothYawInertia();
	TestCameraFramingAndCombatSpringModes();
	TestSmoothMoverLandHoldAndLowSpeedSlipGuard();
	TestTactileAerialCameraFeelAndBlinkGlide();
	TestDynamicAAACameraChoreography();
	TestSmoothMoverSCurveAccelAndAuthoritativeVelocity();
	TestResponsiveTightStopsDynamicSpeedAndGamepadWalk();
	TestControlMapBindingsAndGamepadSeparation();
	TestSignedArmCarriageAndAntiClipFloor();
	TestInteractionYieldHysteresis();
	TestThirdPersonScreenSpaceFreeRotExitFromFirstPerson();
	TestCombatStationaryAimHeadingCatchUp();
	if (g_failures == 0) {
		std::printf("osf-locomotion-directional-test: PASS\n");
	}
	return g_failures;
}
