#include "Animation/WeaponWeight.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <utility>
#include <vector>

namespace
{
	using namespace OSF::Locomotion;
	using namespace OSF::Locomotion::Animation;
	using RigMath::Vec3;
	using Pose = std::vector<Math::PoseJoint>;

	constexpr float kJogHz = 1.4f;        // Strides. The chest turns once each way in one.
	constexpr float kChestTurnRad = 0.12f;
	constexpr float kBounceM = 0.05f;  // Up and down once with each step.
	constexpr std::array kFrameRates{ 30, 60, 144 };

	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL: %s\n", msg);
			++g_failures;
		}
	}

	// COM, four spine joints, then clavicle, upper arm, forearm and wrist of the right and the left arm.
	constexpr std::size_t kChest = 4, kRight = 5, kLeft = 9, kJoints = 13;
	const ArmClearanceChainIndices kChain{
		.com = 0,
		.spine = { 1, 2, 3, 4 },
		.lClavicle = 9, .lBiceps = 10, .lForearm = 11, .lWrist = 12,
		.rClavicle = 5, .rBiceps = 6, .rForearm = 7, .rWrist = 8,
	};

	// Both arms hang beside the thighs with bent elbows.
	Pose MakePose(float chestCcw, float height)
	{
		Pose pose(kJoints);
		pose[0].pos[2] = 1.0f + height;
		for (std::size_t i = 1; i <= kChest; ++i) pose[i].pos[2] = 0.1f;
		Math::QuatYawZ(chestCcw, pose[kChest].rot);
		for (const auto [arm, side] : { std::pair{ kRight, 1.0f }, std::pair{ kLeft, -1.0f } }) {
			pose[arm].pos[0] = 0.05f * side;
			pose[arm + 1].pos[0] = 0.15f * side;
			pose[arm + 2].pos[2] = -0.28f;
			Math::QuatPitchX(0.7f, pose[arm + 2].rot);
			pose[arm + 3].pos[2] = -0.27f;
		}
		return pose;
	}

	Math::PoseJoint Shown(const Pose& pose, std::size_t arm)
	{
		Math::PoseJoint out = pose[0];
		const auto add = [&](std::size_t joint) {
			float offset[3], turned[4];
			Math::QuatRotVec(out.rot, pose[joint].pos, offset);
			for (int k = 0; k < 3; ++k) out.pos[k] += offset[k];
			Math::QuatMul(out.rot, pose[joint].rot, turned);
			std::ranges::copy(turned, out.rot);
		};
		for (std::size_t i = 1; i <= kChest; ++i) add(i);
		for (std::size_t i = 0; i < 4; ++i) add(arm + i);
		return out;
	}

	Vec3 Hand(const Pose& pose, std::size_t arm)
	{
		const auto hand = Shown(pose, arm);
		return { hand.pos[0], hand.pos[1], hand.pos[2] };
	}

	// The left hand as the right one sees it.
	Vec3 OtherHand(const Pose& pose)
	{
		float back[4];
		Math::QuatConj(Shown(pose, kRight).rot, back);
		return RigMath::QuatRotate(back, Hand(pose, kLeft) - Hand(pose, kRight));
	}

	float YawCcw(const Math::PoseJoint& joint)
	{
		const Vec3 forward = RigMath::QuatRotate(joint.rot, { 1.0f, 0.0f, 0.0f });
		return std::atan2(forward.y, forward.x);
	}

	struct Body
	{
		WeaponWeight weight;
		Pose         held;
		Pose         pose;

		// How far the right hand is from where the hold has it.
		Vec3 Step(WeaponWeightInput in, float chestCcw = 0.0f, float height = 0.0f)
		{
			held = MakePose(chestCcw, height);
			pose = held;
			weight.Apply(pose, kChain, in);
			return Hand(pose, kRight) - Hand(held, kRight);
		}
	};

	bool Same(const Pose& a, const Pose& b, std::size_t from, std::size_t to)
	{
		for (std::size_t i = from; i < to; ++i) {
			for (int k = 0; k < 4; ++k) {
				if (std::abs(a[i].rot[k] - b[i].rot[k]) > 1e-4f) return false;
			}
		}
		return true;
	}

	void TestStride()
	{
		float leastKept = 1.0f, mostKept = 0.0f;
		for (const int hz : kFrameRates) {
			for (const bool both : { false, true }) {
				Body  body;
				float low = 1.0f, high = -1.0f, farthest = 0.0f, apart = 0.0f, lowest = 2.0f, highest = 0.0f;
				for (int i = 0; i < 6 * hz; ++i) {
					const float time = static_cast<float>(i) / hz;
					const float stride = 2.0f * Math::kPi * kJogHz * time;
					const auto  moved = body.Step({ .velY = 4.0f, .deltaTime = 1.0f / hz, .bothArms = both },
						kChestTurnRad * std::sin(stride), kBounceM * std::sin(2.0f * stride));
					if (time < 3.0f) continue;
					const float hand = YawCcw(Shown(body.pose, kRight));
					low = std::min(low, hand);
					high = std::max(high, hand);
					farthest = std::max(farthest, RigMath::Length(moved));
					lowest = std::min(lowest, Hand(body.pose, kRight).z);
					highest = std::max(highest, Hand(body.pose, kRight).z);
					apart = std::max(apart, RigMath::Length(OtherHand(body.pose) - OtherHand(body.held)));
					Check(both || Same(body.pose, body.held, kLeft, kJoints), "The free arm is left alone");
					Check(Same(body.pose, body.held, 0, kRight), "The body under the arms is left alone");
				}
				const float kept = (high - low) / (2.0f * kChestTurnRad);
				Check(both ? kept > 0.6f && kept < 0.9f : kept > 0.4f && kept < 0.8f, "A held weapon turns less than the chest");
				Check(farthest > 0.01f && farthest < 0.05f, "The hand gives a little with each step");
				Check(highest - lowest < 0.85f * 2.0f * kBounceM, "A held weapon bounces less than the chest");
				Check(!both || apart < 0.001f, "Both hands stay on a heavy weapon");
				if (!both) {
					leastKept = std::min(leastKept, kept);
					mostKept = std::max(mostKept, kept);
				}
			}
		}
		Check(mostKept - leastKept < 0.03f, "All frame rates look alike");
	}

	void TestStartAndStop()
	{
		for (const int hz : kFrameRates) {
			for (const float heading : { 0.0f, 2.0f }) {
				Body       body;
				const auto run = [&](float from, float to, float seconds) {
					float      back = 0.0f, front = 0.0f;
					const int  frames = static_cast<int>(seconds * hz);
					Vec3       moved;
					for (int i = 0; i < frames; ++i) {
						const float speed = from + (to - from) * std::min(1.0f, (i + 1.0f) / hz / 0.35f);
						moved = body.Step({ .headingRad = heading, .velX = speed * std::sin(heading), .velY = speed * std::cos(heading), .deltaTime = 1.0f / hz });
						back = std::min(back, moved.y);
						front = std::max(front, moved.y);
						Check(std::abs(moved.x) < 0.005f, "Straight travel does not swing the arm sideways");
					}
					Check(RigMath::Length(moved) < 0.004f, "The arm settles where it was");
					return std::pair{ back, front };
				};
				(void)run(0.0f, 0.0f, 0.5f);
				Check(Same(body.pose, body.held, 0, kJoints), "Standing still moves nothing");
				const auto [back, overshoot] = run(0.0f, 4.0f, 3.0f);
				Check(back < -0.03f && back > -0.12f, "The arm hangs back on a start");
				Check(overshoot > 0.002f && overshoot < -back, "It swings through before it settles");
				const auto [under, front] = run(4.0f, 0.0f, 3.0f);
				Check(front > 0.03f && front < 0.12f && -under < front, "It swings ahead on a stop");
			}
		}
	}

	// Both ways round. A curve pulls an arm to one side for as long as it lasts.
	void TestCurve()
	{
		for (const int hz : kFrameRates) {
			for (const float turnRadS : { 2.5f, -2.5f }) {
				Body  body;
				float heading = 0.0f, farthest = 0.0f, inward = 0.0f;
				Vec3  moved;
				for (int i = 0; i < 5 * hz; ++i) {
					const float time = static_cast<float>(i) / hz;
					if (time > 1.0f) heading += turnRadS / hz;
					moved = body.Step({ .headingRad = heading, .velX = 4.0f * std::sin(heading), .velY = 4.0f * std::cos(heading), .deltaTime = 1.0f / hz });
					farthest = std::max(farthest, RigMath::Length(moved));
					inward = std::max(inward, -moved.x);
				}
				Check(farthest > 0.03f && farthest < 0.2f, "A curve swings the arm out at first");
				Check(RigMath::Length(moved) < 0.02f, "In a long curve the arm comes back beside the body");
				Check(inward <= 0.031f, "One hand stays clear of the thigh");
			}
		}
	}

	void TestLimits()
	{
		Body body;
		for (int i = 0; i < 60; ++i) (void)body.Step({ .deltaTime = 1.0f / 60.0f });
		// The view is flicked around while the body changes direction.
		float heading = 0.0f, farthest = 0.0f;
		for (int i = 0; i < 60; ++i) {
			heading += 14.0f / 60.0f;
			farthest = std::max(farthest, RigMath::Length(body.Step({ .headingRad = heading, .velX = i % 20 < 10 ? 6.0f : -6.0f, .deltaTime = 1.0f / 60.0f })));
		}
		Check(farthest < 0.2f, "A violent turn stays within reach");

		const auto shown = body.pose;
		(void)body.Step({ .headingRad = heading, .velX = -6.0f });
		Check(Same(body.pose, shown, 0, kJoints), "A paused arm stays put");
		(void)body.Step({ .headingRad = heading, .velX = std::numeric_limits<float>::quiet_NaN(), .deltaTime = 1.0f / 60.0f });
		(void)body.Step({ .headingRad = heading, .deltaTime = 1.0f / 60.0f });
		Check(Same(body.pose, body.held, 0, kJoints), "Bad input starts over");
		(void)body.Step({ .headingRad = heading, .velY = 5.0f, .deltaTime = 1.0f / 60.0f });
		body.weight.Reset();
		(void)body.Step({ .headingRad = heading, .velY = 1.0f, .deltaTime = 1.0f / 60.0f });
		Check(Same(body.pose, body.held, 0, kJoints), "A new hold starts at rest");

		auto noHands = kChain;
		noHands.rWrist = -1;
		auto pose = body.held;
		body.weight.Apply(pose, noHands, { .velY = 5.0f, .deltaTime = 1.0f / 60.0f });
		Check(Same(pose, body.held, 0, kJoints), "A rig without wrists keeps the hold");
	}
}

int main()
{
	TestStride();
	TestStartAndStop();
	TestCurve();
	TestLimits();
	if (g_failures != 0) return 1;
	std::puts("[OK] A held weapon trails the body, settles, and stays in both hands");
	return 0;
}
