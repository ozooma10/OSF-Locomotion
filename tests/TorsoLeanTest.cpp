#include "Animation/ArmIK.h"
#include "Animation/ChestFacing.h"
#include "Animation/TorsoLean.h"
#include "Math/JointMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>

namespace
{
	using namespace OSF::Locomotion;
	using namespace OSF::Locomotion::Animation;
	using RigMath::Vec3;
	using Pose = std::vector<Math::PoseJoint>;

	constexpr std::array kFrameRates{ 30, 60, 144 };

	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL: %s\n", msg);
			++g_failures;
		}
	}

	constexpr std::size_t kCom = 0, kHips = 1, kSpine = 2, kChest = 5, kHead = 8, kRight = 9, kLeft = 13, kWaist = 17, kJoints = 18;
	const TorsoLean::Joints kBody{
		.body = { .com = 0, .hips = 1, .spine = { 2, 3, 4, 5 }, .head = { 6, 7, 8 } },
		.arms = {
			.com = 0,
			.spine = { 2, 3, 4, 5 },
			.lClavicle = 13, .lBiceps = 14, .lForearm = 15, .lWrist = 16,
			.rClavicle = 9, .rBiceps = 10, .rForearm = 11, .rWrist = 12,
		},
		.waist = kWaist,
	};
	// As in Starfield's rig, no axis of the hips points up.
	constexpr float kHipsRest[4]{ 0.5f, 0.5f, 0.5f, 0.5f };

	struct Hips
	{
		float right = 0.0f;
		float front = 0.0f;
		float yaw = 0.0f;
	};

	// Both hands hold a gun in front of the chest.
	Pose MakePose(const Hips& hips, float rightElbowRad = 1.3f)
	{
		Pose pose(kJoints);
		pose[kCom].pos[2] = 1.0f;
		const float axis[3]{ -hips.front, hips.right, 0.0f };
		float       tilt[4], yaw[4], turned[4];
		Math::ScaledAngleAxisToQuat(axis, tilt);
		Math::QuatYawZ(hips.yaw, yaw);
		Math::QuatMul(tilt, yaw, turned);
		Math::QuatMul(turned, kHipsRest, pose[kHips].rot);
		for (std::size_t i = kSpine; i <= kHead; ++i) pose[i].pos[2] = 0.1f;
		for (const auto [arm, side] : { std::pair{ kRight, 1.0f }, std::pair{ kLeft, -1.0f } }) {
			pose[arm].pos[0] = 0.05f * side;
			pose[arm + 1].pos[0] = 0.13f * side;
			pose[arm + 2].pos[2] = -0.28f;
			Math::QuatPitchX(arm == kRight ? rightElbowRad : 1.3f, pose[arm + 2].rot);
			pose[arm + 3].pos[2] = -0.27f;
		}
		return pose;
	}

	struct Shown
	{
		Math::PoseJoint chest, head;
		LegFkSnapshot   right, left;

		explicit Shown(const Pose& pose)
		{
			chest = pose[kCom];
			for (std::size_t i = kSpine; i <= kChest; ++i) chest = Compose(chest, pose[i]);
			head = chest;
			for (std::size_t i = kChest + 1; i <= kHead; ++i) head = Compose(head, pose[i]);
			const auto arms = ArmsOf(kBody.arms);
			right = ComputeLegFk(pose, arms[0], chest);
			left = ComputeLegFk(pose, arms[1], chest);
		}
	};

	float Apart(const float a[4], const float b[4])
	{
		float minus = 0.0f, plus = 0.0f;
		for (int k = 0; k < 4; ++k) {
			minus += (a[k] - b[k]) * (a[k] - b[k]);
			plus += (a[k] + b[k]) * (a[k] + b[k]);
		}
		return 2.0f * std::sqrt(std::min(minus, plus));
	}

	bool Same(const Pose& a, const Pose& b, std::size_t to = kJoints)
	{
		for (std::size_t i = 0; i < to; ++i) {
			if (Apart(a[i].rot, b[i].rot) > 1e-3f) return false;
		}
		return true;
	}

	struct Body
	{
		TorsoLean lean;
		Pose      before;
		Pose      pose;
		float     rightElbow = 1.3f;

		Body() { lean.Bind(kBody, kHipsRest); }

		// Where the chest's up axis points, right and front.
		Vec3 Step(const Hips& ours, const Hips& starfield, float dt, float share = TorsoLean::kShare)
		{
			before = MakePose(ours, rightElbow);
			pose = before;
			lean.Apply(pose, MakePose(starfield, rightElbow), share, dt);
			return RigMath::QuatRotate(Shown(pose).chest.rot, { 0.0f, 0.0f, 1.0f });
		}
	};

	// The hips tip as they do on a start: 28 degrees and back within half a second.
	float Pulse(float time) { return time > 0.0f && time < 0.5f ? 0.49f * std::sin(2.0f * Math::kPi * time) : 0.0f; }

	void TestStart()
	{
		std::array<float, kFrameRates.size()> peaks{};
		for (std::size_t r = 0; r < kFrameRates.size(); ++r) {
			for (const Hips way : { Hips{ .front = 1.0f }, Hips{ .front = -1.0f }, Hips{ .right = 1.0f }, Hips{ .right = -1.0f } }) {
				const float dt = 1.0f / kFrameRates[r];
				Body        body;
				float       peak = 0.0f, across = 0.0f, lowest = 0.0f;
				for (int i = 0; i < 7 * kFrameRates[r]; ++i) {
					const float tilt = Pulse(i * dt - 0.5f);
					const auto  up = body.Step({ .right = way.right * tilt, .front = way.front * tilt, .yaw = 0.7f }, {}, dt);
					peak = std::max(peak, up.x * way.right + up.y * way.front);
					across = std::max(across, std::abs(up.x * way.front) + std::abs(up.y * way.right));

					const Shown was{ body.before }, is{ body.pose };
					Check(Same(body.before, body.pose, kSpine), "The hips and legs are left alone");
					Check(Apart(was.right.footRot, is.right.footRot) < 2e-3f, "The gun keeps its direction");
					Check(Apart(was.head.rot, is.head.rot) < 2e-3f, "The head stays level");
					Check(RigMath::Length((is.left.footPos - is.right.footPos) - (was.left.footPos - was.right.footPos)) < 1e-3f &&
						Apart(was.left.footRot, is.left.footRot) < 2e-3f, "Both hands keep their place on the gun");
					const auto along = is.right.footPos - was.right.footPos;
					Check(RigMath::Length(along) < 0.12f, "The gun stays near its place");
					const auto shoulders = (is.right.thighPos - was.right.thighPos + is.left.thighPos - was.left.thighPos) * 0.5f;
					Check(RigMath::Length(along - shoulders) < 1e-3f, "The gun goes along with the shoulders");
					Check(Apart(body.pose[kSpine].rot, body.pose[kWaist].rot) < 1e-3f, "The waist goes along with the lower spine");
					const auto low = RigMath::QuatRotate(body.pose[kSpine].rot, { 0.0f, 0.0f, 1.0f });
					lowest = std::max(lowest, low.x * way.right + low.y * way.front);
				}
				Check(peak > 0.08f && peak < 0.21f, "The chest leans part of the way");
				Check(across < 0.01f, "It leans the way the hips do");
				Check(lowest > 1.2f * peak, "The lower spine leans further");
				Check(!body.lean.Active() && Same(body.before, body.pose), "It comes back upright");
				if (way.front > 0.0f) peaks[r] = peak;
			}
		}
		Check(std::ranges::max(peaks) - std::ranges::min(peaks) < 0.01f, "All frame rates look alike");
	}

	void TestStarfieldLeansToo()
	{
		constexpr float dt = 1.0f / 60.0f;
		Body            body;
		// It stands tilted by itself, in a stance turned from ours.
		for (int i = 0; i < 60; ++i) (void)body.Step({}, { .right = -0.1f, .front = -0.17f, .yaw = 0.9f }, dt);
		Check(!body.lean.Active(), "Another stance is no reason to lean");
		float most = 0.0f;
		for (int i = 0; i < 60; ++i) {
			const float tilt = Pulse(i * dt);
			const auto  up = body.Step({ .front = tilt }, { .right = -0.1f, .front = tilt - 0.17f, .yaw = 0.9f }, dt);
			most = std::max(most, std::hypot(up.x, up.y));
		}
		Check(most < 0.02f, "A lean that Starfield plays already is not doubled");
		most = 0.0f;
		for (int i = 0; i < 60; ++i) {
			const float tilt = Pulse(i * dt);
			const auto  up = body.Step({ .front = 0.2f * tilt }, { .right = -0.1f, .front = -tilt - 0.17f, .yaw = 0.9f }, dt);
			most = std::max(most, std::hypot(up.x, up.y));
		}
		Check(most < 0.04f, "Hips of Starfield that tip the other way do not push the torso");

		Vec3 up;
		for (int i = 0; i < 300; ++i) up = body.Step({ .front = 0.35f }, {}, dt);
		Check(std::hypot(up.x, up.y) < 0.01f, "A run that leans all the time lets the torso come back");
		most = 0.0f;
		for (int i = 0; i < 30; ++i) most = std::max(most, std::abs(body.Step({ .front = -1.0f }, {}, dt).y));
		Check(most < 0.21f, "Even hips that fold keep the torso up");
	}

	void TestShares()
	{
		constexpr float dt = 1.0f / 60.0f;
		const auto      peak = [&](float share, const Hips& starfield = {}) {
			Body  body;
			float most = 0.0f;
			for (int i = 0; i < 60; ++i) most = std::max(most, body.Step({ .front = Pulse(i * dt) }, starfield, dt, share).y);
			return most;
		};
		Check(peak(TorsoLean::kAimedShare) < 0.6f * peak(TorsoLean::kShare), "Aiming is calmer");
		Check(std::abs(peak(TorsoLean::kShare, { .front = 0.3f }) - peak(TorsoLean::kShare)) < 1e-3f, "The first start knows both stances");

		Body body;
		for (int i = 0; i < 60; ++i) {
			(void)body.Step({ .front = Pulse(i * dt) }, {}, dt, 0.0f);
			Check(!body.lean.Active(), "Without a gun nothing leans");
		}

		body = {};
		float last = 0.0f, step = 0.0f;
		for (int i = 0; i < 90; ++i) {
			const float lean = body.Step({ .front = Pulse(i * dt) }, {}, dt, i < 15 ? TorsoLean::kShare : 0.0f).y;
			step = std::max(step, std::abs(lean - last));
			Check(body.lean.Active() || std::abs(lean - last) < 0.005f, "It ends without a jerk");
			last = lean;
		}
		Check(step < 0.03f && last < 1e-3f, "Putting the gun away eases the torso upright");
	}

	void TestReachAndPause()
	{
		constexpr float dt = 1.0f / 60.0f;
		Body            body;
		body.rightElbow = 0.35f;  // Nearly straight, as with a raised pistol.
		for (int i = 0; i < 60; ++i) {
			(void)body.Step({ .right = Pulse(i * dt) }, {}, dt);
			const Shown was{ body.before }, is{ body.pose };
			Check(RigMath::Length((is.left.footPos - is.right.footPos) - (was.left.footPos - was.right.footPos)) < 1e-3f, "A straight arm keeps the gun too");
		}

		body = {};
		for (int i = 0; i < 15; ++i) (void)body.Step({ .front = Pulse(i * dt) }, {}, dt);
		const auto shown = body.pose;
		(void)body.Step({ .front = Pulse(14 * dt) }, {}, 0.0f);
		Check(body.lean.Active() && Same(shown, body.pose), "A paused torso stays put");
		// Starfield skips its update, so the rig still holds what we made.
		for (int i = 0; i < 60; ++i) {
			Pose rig = body.pose;
			for (float& v : rig[kHips].rot) v = -v;  // The rig keeps matrices, so the sign can flip.
			body.pose[kHips] = MakePose({ .front = Pulse((15 + i) * dt) }).at(kHips);
			const Pose handed = body.pose;
			body.lean.Apply(body.pose, rig, TorsoLean::kShare, dt);
			Check(Same(handed, body.pose), "Our own pose is not leaned again");
		}
		body.lean.Reset();
		(void)body.Step({ .front = Pulse(15 * dt) }, {}, dt);
		Check(!body.lean.Active(), "The next lean starts upright");

		auto joints = kBody;
		joints.arms.lWrist = -1;
		body.lean.Bind(joints, kHipsRest);
		for (int i = 0; i < 15; ++i) (void)body.Step({ .front = Pulse(i * dt) }, {}, dt);
		Check(Same(body.before, body.pose), "A rig without wrists keeps Starfield's torso");
	}

	// Clockwise, as the chest of a pose faces.
	float ChestCw(const Pose& pose)
	{
		const auto forward = RigMath::QuatRotate(pose[kCom].rot, { 0.0f, 1.0f, 0.0f });
		return std::atan2(forward.x, forward.y);
	}

	void TestChestTurnsWithTheBody()
	{
		constexpr auto kLowered = BankMode::kWeaponLowered360LowerBody;
		const auto     isNear = [](float a, float b) { return std::abs(Math::WrapPi(a - b)) < 0.01f; };
		const Pose     starfield = MakePose({});
		const Pose     ours = MakePose({ .front = 0.2f });
		for (const int hz : kFrameRates) {
			const float dt = 1.0f / hz;
			const auto  shown = [&](ChestFacing& chest) {
				Pose pose = starfield;
				chest.Turn(pose, ours, kCom, kHips);
				return pose;
			};

			ChestFacing chest;
			for (int i = 0; i < hz; ++i) chest.Update(kLowered, 0.0f, 0.0f, dt);
			(void)shown(chest);
			// The capsule turns back at once and the body stays behind.
			for (const float body : { -2.4f, -3.1f, 3.1f, 1.0f }) {
				chest.Update(kLowered, 3.0f, body, dt);
				Pose pose = shown(chest);
				Check(isNear(ChestCw(pose), body), "A lowered weapon turns with the body");

				// Starfield has written nothing since, so the rig holds our hips and our chest.
				pose[kHips] = ours[kHips];
				chest.Turn(pose, ours, kCom, kHips);
				Check(isNear(ChestCw(pose), body), "Our own chest is not turned again");
			}

			// Raising the weapon brings the chest round to the view without a jump.
			float last = ChestCw(shown(chest));
			for (int i = 0; i < hz; ++i) {
				chest.Update(BankMode::kCombatLowerBody, 3.0f, 1.0f, dt);
				const float now = ChestCw(shown(chest));
				Check(now < last + 1e-4f && last - now < 12.0f * dt, "The chest eases over to the view");
				last = now;
			}
			Check(isNear(last, 0.0f), "A raised weapon keeps the chest on the view");

			// A body that is turned already when we take over.
			chest.Reset();
			chest.Update(kLowered, 0.0f, 1.0f, dt);
			Check(ChestCw(shown(chest)) < 12.0f * dt, "The chest starts from Starfield's");
		}
	}
}

int main()
{
	TestChestTurnsWithTheBody();
	TestStart();
	TestStarfieldLeansToo();
	TestShares();
	TestReachAndPause();
	if (g_failures != 0) return 1;
	std::puts("[OK] The torso leans with our hips while the head and the gun hold their direction");
	return 0;
}
