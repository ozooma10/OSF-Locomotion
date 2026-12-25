#include "Telemetry/RigMath.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

namespace
{
	using namespace OSF::Locomotion::RigMath;

	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL: %s\n", msg);
			++g_failures;
		}
	}

	bool Near(float a, float b, float eps = 1e-4f)
	{
		return std::abs(a - b) <= eps;
	}

	bool NearVec(const Vec3& a, const Vec3& b, float eps = 1e-4f)
	{
		return Near(a.x, b.x, eps) && Near(a.y, b.y, eps) && Near(a.z, b.z, eps);
	}

	// Starfield row-vector yaw matrix: local +Y maps to world +X at +90 deg.
	std::array<float, 16> MakeYawSlot(float yawRad, Vec3 pos, float scale = 1.0f)
	{
		const float c = std::cos(yawRad);
		const float s = std::sin(yawRad);
		return {
			c, -s, 0.0f, 0.0f,
			s,  c, 0.0f, 0.0f,
			0.0f, 0.0f, 1.0f, 0.0f,
			pos.x, pos.y, pos.z, scale
		};
	}

	void TestFailedRigRetry()
	{
		int model{}, rig{}, locals{}, nodes{}, rebuilt{};
		const RigIdentity key{ &model, &rig, &locals, &nodes, 75, 82 };
		FailedRigBinding failure{};
		Check(!failure.ShouldSkip(key), "Initial rig can bind");
		failure.Remember(key);
		Check(failure.ShouldSkip(key), "Failed rig avoids repeated full scans");
		auto next = key;
		next.rig = &rebuilt;
		Check(!failure.ShouldSkip(next), "New rig on same model and bone count retries immediately");
		next = key;
		next.localData = &rebuilt;
		Check(!failure.ShouldSkip(next), "New local pose buffer retries an incomplete binding immediately");
		next = key;
		next.nodesData = &rebuilt;
		Check(!failure.ShouldSkip(next), "Replacement nodes retry immediately");
		next = key;
		++next.nodeCount;
		Check(!failure.ShouldSkip(next), "Appended missing node retries immediately");
		for (int i = 1; i < 30; ++i) Check(failure.ShouldSkip(key), "Bounded retry interval");
		Check(!failure.ShouldSkip(key), "In-place completion gets a fresh validation");
		failure.Remember(key);
		failure = {};
		Check(!failure.ShouldSkip(key), "Reset cancels the backoff");
	}

	void TestRowVectorRoundTrip()
	{
		const float halfPi = std::numbers::pi_v<float> * 0.5f;
		const auto  slot = MakeYawSlot(halfPi, { 10.0f, -4.0f, 2.0f }, 1.25f);
		const auto  t = ReadNiTransform(slot.data());
		Check(t.has_value(), "ReadNiTransform parses valid yaw slot");
		if (!t) return;

		// Local +Y rotated by +90 deg in Starfield row-vector convention -> world +X.
		const Vec3 worldPt = TransformPoint(*t, { 0.0f, 2.0f, 0.5f });
		Check(NearVec(worldPt, { 12.5f, -4.0f, 2.625f }), "TransformPoint +90 deg maps local +Y to world +X with scale");

		const Vec3 back = InversePoint(*t, worldPt);
		Check(NearVec(back, { 0.0f, 2.0f, 0.5f }), "InversePoint round-trips world point to exact local");
	}

	void TestScaledPoseCapture()
	{
		float out[4]{};
		MatrixToUnitQuat(nullptr, out);
		Check(out[0] == 0 && out[1] == 0 && out[2] == 0 && out[3] == 1, "Absent pose returns identity");
		for (int i = 0; i < 512; ++i) {
			const float angle = 0.03125f * i;
			float q[]{ std::sin(angle), std::cos(2 * angle), std::sin(3 * angle), std::cos(5 * angle) };
			OSF::Locomotion::Math::QuatNormalize(q);
			float slot[16]{};
			QuatToMatrix3x3(q, slot);
			for (int row = 0; row < 3; ++row) {
				const float scale = row == 0 ? 0.2f : row == 1 ? 1.1f : 3.5f;
				for (int col = 0; col < 3; ++col) slot[4 * row + col] *= scale;
				slot[4 * row + 3] = std::numeric_limits<float>::quiet_NaN();
			}
			MatrixToUnitQuat(slot, out);
			const float dot = q[0]*out[0] + q[1]*out[1] + q[2]*out[2] + q[3]*out[3];
			Check(Near(std::abs(dot), 1.f, 1e-6f), "Pose capture normalizes each row and ignores padding");
		}
	}

	void TestWeaponFollowsHand()
	{
		const auto native = *ReadNiTransform(MakeYawSlot(0.5f, { 0.3f, 0.2f, -0.1f }, 1.1f).data());
		const auto weapon = *ReadNiTransform(MakeYawSlot(-1.2f, { 0.4f, 0.35f, -0.2f }).data());
		const auto grip = Relative(native, weapon);

		const auto same = Compose(native, grip);
		Check(NearVec(same.pos, weapon.pos) && NearVec(same.row0, weapon.row0) && NearVec(same.row1, weapon.row1) &&
			NearVec(same.row2, weapon.row2) && Near(same.scale, weapon.scale), "An unmoved hand leaves the weapon alone");

		const auto shown = *ReadNiTransform(MakeYawSlot(2.1f, { -0.2f, 0.6f, 0.1f }, 1.1f).data());
		const auto held = Compose(shown, grip);
		Check(NearVec(InversePoint(shown, held.pos), InversePoint(native, weapon.pos)), "The grip stays at the same place in the hand");
		const Vec3 muzzle{ 0.0f, 0.25f, 0.05f };
		Check(NearVec(InversePoint(shown, TransformPoint(held, muzzle)), InversePoint(native, TransformPoint(weapon, muzzle))),
			"The weapon turns with the hand");
	}

	void TestComposeAssociativityAndBoneWalk()
	{
		const auto s0 = MakeYawSlot(0.5f, { 1.0f, 2.0f, 0.0f }, 1.0f);
		const auto s1 = MakeYawSlot(-0.3f, { 0.0f, 0.2f, 0.9f }, 1.0f);
		const auto s2 = MakeYawSlot(0.8f, { 0.1f, -0.15f, -0.45f }, 1.0f);
		const auto s3 = MakeYawSlot(0.0f, { 0.0f, 0.05f, -0.45f }, 1.0f);

		const auto t0 = *ReadNiTransform(s0.data());
		const auto t1 = *ReadNiTransform(s1.data());
		const auto t2 = *ReadNiTransform(s2.data());
		const auto t3 = *ReadNiTransform(s3.data());

		const auto leftAssoc = Compose(Compose(t0, t1), Compose(t2, t3));
		const auto rightAssoc = Compose(t0, Compose(t1, Compose(t2, t3)));
		Check(NearVec(leftAssoc.pos, rightAssoc.pos), "Compose associativity holds for position");
		Check(NearVec(leftAssoc.row0, rightAssoc.row0), "Compose associativity holds for row0");
		Check(NearVec(leftAssoc.row1, rightAssoc.row1), "Compose associativity holds for row1");

		// Build a 3-bone rig (slots 0=hips root, 1=thigh, 2=foot) with order={0,1,2}.
		std::vector<float> locals;
		locals.insert(locals.end(), s1.begin(), s1.end());
		locals.insert(locals.end(), s2.begin(), s2.end());
		locals.insert(locals.end(), s3.begin(), s3.end());
		const std::uint16_t parents[3] = { 0, 0, 1 };
		const std::uint16_t order[3] = { 0, 1, 2 };

		const auto footWorld = ComposeBoneWorld(locals.data(), parents, order, 1, 3, 2, t0);
		Check(footWorld.has_value(), "ComposeBoneWorld resolves valid chain");
		if (footWorld) {
			Check(NearVec(footWorld->pos, rightAssoc.pos), "ComposeBoneWorld matches manual Compose chain");
		}

		// Cycle guard: parent cycle must return nullopt cleanly.
		const std::uint16_t badParents[3] = { 0, 2, 1 };
		Check(!ComposeBoneWorld(locals.data(), badParents, order, 1, 3, 2, t0).has_value(),
			"ComposeBoneWorld rejects parent cycles");
	}

	void TestFootSlipTracker()
	{
		FootSlipTracker tracker(0.15f);
		// 4 frames @ 60 Hz: left foot planted and drifting 1 cm/frame in +X; right foot airborne.
		for (int i = 0; i < 4; ++i) {
			tracker.Update(1.0f / 60.0f, 3.5f, 0.0f,
				{ 0.01f * static_cast<float>(i), 0.0f, 0.08f },
				{ 0.0f, 0.0f, 0.30f },
				0.002f, 0.001f);
		}
		// Lift left foot, then teleport, then plant again for a second window.
		tracker.Update(1.0f / 60.0f, 3.5f, 0.0f, { 0.03f, 0.0f, 0.25f }, { 0.0f, 0.0f, 0.30f }, 0.0f, 0.0f);
		tracker.Update(1.0f / 60.0f, 0.0f, 0.0f, { 5.00f, 0.0f, 0.08f }, { 5.00f, 0.0f, 0.08f }, 0.0f, 0.0f);
		tracker.Update(1.0f / 60.0f, 0.0f, 0.0f, { 5.00f, 0.02f, 0.08f }, { 5.00f, 0.00f, 0.08f }, 0.0f, 0.0f);

		const auto left = tracker.Left();
		const auto right = tracker.Right();
		Check(left.contactWindows == 2, "Left foot counts 2 distinct contact windows");
		Check(Near(left.totalDriftM, 0.05f, 1e-4f), "Left foot integrates 3cm + 2cm = 5cm drift");
		Check(Near(left.maxWindowDriftM, 0.03f, 1e-4f), "Left foot max single-window drift is 3cm");
		Check(Near(left.peakSlipSpeedMps, 1.2f, 1e-2f), "Left foot peak slip speed is 0.02m / (1/60s) = 1.2 m/s");
		Check(right.contactWindows == 1 && Near(right.totalDriftM, 0.0f), "Right foot stationary plant records 0 drift");
		Check(Near(tracker.MaxPreFkErrM(), 0.002f), "Tracks max pre-FK vs post-world error");
	}

	void TestCsvColumnCountParity()
	{
		const std::string header{ kCsvHeader };
		TelemetryRow sample{};
		sample.speedScale = 1.35f;
		sample.mmLowerOwner = "gasp_360";
		sample.mmUpperOwner = "animObj_vanilla";
		sample.mmYieldReason = "none";
		sample.gravityG = 1.5f;
		sample.pelvisDynMm = -12.25f;
		sample.slopeRollDeg = 2.5f;
		sample.mmMicroStep = 1;
		sample.movement = {
			.filterQpc = 12345678901, .commitQpc = 12345678999,
			.inputX = -1, .inputY = 0, .nativeSpeed = 0,
			.movementLocked = false, .earlyRelease = true,
			.cmdVelX = -6.125f, .cmdVelY = 0.25f,
			.commitLocalX = -0.001f, .commitLocalY = 0.051f, .commitHeading = 4.75f, .stopHeading = 4.76f
		};
		CsvRowBuffer buffer;
		const auto row = FormatCsvRow(sample, buffer);
		const auto headerCols = std::count(header.begin(), header.end(), ',') + 1;
		const auto rowCols = std::count(row.begin(), row.end(), ',') + 1;
		Check(headerCols == rowCols, "CSV header and row have identical column count");
		Check(!row.empty() && row.back() == '\n', "CSV row ends with newline");
		Check(row.find("1.350,gasp_360,animObj_vanilla,none,1.500,0.000,-12.25,") != std::string::npos,
			"CSV diagnostic ownership and speed_scale columns format cleanly");
		Check(header.ends_with(",slope_roll_deg,mm_micro,filter_qpc,filter_move_x,filter_move_y,native_speed,"
			"movement_locked,early_release,cmd_vel_x,cmd_vel_y,commit_qpc,commit_local_x,commit_local_y,commit_heading,stop_heading\n") &&
		      row.ends_with(",2.500,1,12345678901,-1.000,0.000,0.0000,0,1,-6.1250,0.2500,12345678999,-0.001000,0.051000,4.75000,4.76000\n"),
			"CSV preserves secondary-motion columns and appends filter and commit data in order");
		const std::string oversized(buffer.size(), 'x');
		sample.mmLowerOwner = oversized.c_str();
		Check(FormatCsvRow(sample, buffer).empty(), "Reject truncated CSV rows before writing the next frame");
		Check(FormatCsvRow({}, buffer).ends_with(",0,0.000,0.000,-1.0000,0,0,0.0000,0.0000,0,0.000000,0.000000,0.00000,-1.00000\n"),
			"Unobserved movement samples are distinguishable from a measured zero speed");
	}
}

int main()
{
	TestFailedRigRetry();
	TestRowVectorRoundTrip();
	TestScaledPoseCapture();
	TestWeaponFollowsHand();
	TestComposeAssociativityAndBoneWalk();
	TestFootSlipTracker();
	TestCsvColumnCountParity();
	if (g_failures == 0) {
		std::printf("osf-locomotion-rigmath-test: PASS\n");
	}
	return g_failures;
}
