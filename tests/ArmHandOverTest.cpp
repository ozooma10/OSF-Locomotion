#include "Animation/ArmHandOver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <vector>

namespace
{
	std::size_t g_allocations = 0;
}

void* operator new(std::size_t size)
{
	++g_allocations;
	if (void* memory = std::malloc(size)) return memory;
	throw std::bad_alloc{};
}

void operator delete(void* memory) noexcept { std::free(memory); }
void operator delete(void* memory, std::size_t) noexcept { std::free(memory); }

namespace
{
	using namespace OSF::Locomotion;
	using namespace OSF::Locomotion::Animation;
	using Pose = std::vector<Math::PoseJoint>;

	constexpr std::size_t   kJoints = 6;
	constexpr std::uint16_t kHips = 1;
	constexpr std::uint16_t kArm = 4;

	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL: %s\n", msg);
			++g_failures;
		}
	}

	// Each joint turns about one axis, so its pose is one angle.
	Pose MakePose(float hips, float arm)
	{
		Pose pose(kJoints);
		Math::QuatPitchX(hips, pose[kHips].rot);
		Math::QuatPitchX(arm, pose[kArm].rot);
		return pose;
	}

	float Angle(const Pose& pose, std::size_t joint)
	{
		return 2.0f * std::atan2(pose[joint].rot[0], pose[joint].rot[3]);
	}

	// A jogging arm of ours, and an arm that Starfield holds up and sways.
	float Swing(float t) { return 0.7f * std::sin(8.4f * t); }
	float Guard(float t) { return -0.8f + 0.08f * std::sin(5.0f * t); }

	// Plays the frame order of the driver.
	struct Arms
	{
		ArmHandOver                 handOver;
		Matching::Inertializer      history;
		Matching::PoseHistoryJoints aboveHips;
		Pose                        shown = MakePose(0.0f, 0.0f);
		float                       time = 0.0f;

		Arms()
		{
			handOver.BindSkeleton(kJoints);
			history.Resize(kJoints);
			aboveHips.Bind(std::array<std::uint16_t, 3>{ 3, 4, 5 });
		}

		float Step(ArmSource source, float dt, bool restart = false, float blendSec = 0.18f, float nudge = 0.0f)
		{
			time += dt;
			handOver.SetSource({ source, blendSec }, restart, shown, history.History(), aboveHips);
			shown = MakePose(Swing(time), (source == ArmSource::kStarfield ? Guard(time) : Swing(time)) + nudge);
			handOver.Apply(shown, dt);
			history.RecordFinalDisplayedPose(shown, dt);
			return Angle(shown, kArm);
		}
	};

	// The largest change of speed per second. A jump grows with the frame rate, and a smooth curve does not.
	class Jerkiness
	{
	public:
		void Add(float angle, float dt)
		{
			const float speed = (angle - m_angle) / dt;
			if (m_count >= 2) m_worst = std::max(m_worst, std::abs(speed - m_speed) / dt);
			m_angle = angle;
			m_speed = speed;
			++m_count;
		}

		[[nodiscard]] float Worst() const { return m_worst; }

	private:
		float m_angle = 0.0f;
		float m_speed = 0.0f;
		float m_worst = 0.0f;
		int   m_count = 0;
	};

	constexpr std::array kFrameRates{ 30.0f, 60.0f, 144.0f };

	void TestPlan()
	{
		constexpr auto is = [](const ArmPlanInput& in, ArmSource source, float sec) {
			const auto plan = PlanArms(in);
			return plan.source == source && plan.blendSec == sec;
		};
		using enum ArmSource;
		static_assert(is({ .lowerBodyOnly = true }, kStarfield, 0.18f), "Raising a weapon is quick");
		static_assert(is({ .lowerBodyOnly = true, .holstering = true }, kStarfield, 0.25f), "Putting it away is not");
		static_assert(is({ .lowerBodyOnly = true, .striking = true }, kStarfield, 0.12f), "A shot comes first");
		static_assert(is({ .yielded = true }, kStarfield, 0.25f), "Coming to a stand is calm");
		static_assert(is({ .yielded = true, .busy = true }, kStarfield, 0.18f), "Aiming with lowered hands is quick");
		static_assert(is({ .yielded = true, .busy = true, .holstering = true }, kStarfield, 0.25f));
		static_assert(is({ .yielded = true, .striking = true, .busy = true }, kStarfield, 0.12f), "A punch comes first");
		static_assert(is({}, kClip, 0.25f));
		static_assert(is({ .striking = true, .busy = true, .heldStill = 2 }, kClip, 0.25f), "Empty hands hold nothing still");
		static_assert(is({ .carriesWeapon = true }, kCarried, 0.25f));
		static_assert(is({ .carriesWeapon = true, .heldStill = 1 }, kHeldRight, 0.25f));
		static_assert(is({ .carriesWeapon = true, .heldStill = 2 }, kHeldBoth, 0.25f));
		static_assert(is({ .lowerBodyOnly = true, .carriesWeapon = true, .heldStill = 1 }, kStarfield, 0.18f));
	}

	void TestJumps()
	{
		using enum ArmSource;
		static_assert(!ArmsJump(kClip, false, false, true) && !ArmsJump(kStarfield, false, false, true), "Nothing happened");
		static_assert(ArmsJump(kClip, true, false, true) && ArmsJump(kHeldRight, true, false, true), "A new bank starts another clip");
		static_assert(!ArmsJump(kStarfield, true, false, true), "Starfield's arms know nothing of our banks");
		static_assert(ArmsJump(kClip, false, true, true) && ArmsJump(kCarried, false, true, false), "Our clips start anew after a yield");
		static_assert(ArmsJump(kStarfield, true, true, true), "A yield cut short still shows some of our arms");
		static_assert(!ArmsJump(kStarfield, true, true, false), "It had Starfield's arms all along");
	}

	// A punch while the guard comes up.
	void TestStrikesHurry()
	{
		for (const float fps : kFrameRates) {
			const float dt = 1.0f / fps;
			Arms arms;
			Jerkiness jerkiness;
			for (int i = 0; i * dt < 1.0f; ++i) jerkiness.Add(arms.Step(ArmSource::kClip, dt), dt);
			for (int i = 0; i * dt < 0.05f; ++i) jerkiness.Add(arms.Step(ArmSource::kStarfield, dt, false, 0.25f), dt);
			float hurriedSec = 0.0f;
			for (; arms.handOver.IsActive() && hurriedSec < 1.0f; hurriedSec += dt) jerkiness.Add(arms.Step(ArmSource::kStarfield, dt, false, 0.12f), dt);
			Check(hurriedSec < 0.12f + 1.5f * dt, "A strike hurries a slower hand-over once");
			for (int i = 0; i * dt < 0.2f; ++i) jerkiness.Add(arms.Step(ArmSource::kStarfield, dt, false, 0.12f), dt);
			Check(!arms.handOver.IsActive(), "Arms that have arrived stay");
			std::printf("  Hurried at %.0f fps: at most %.0f rad/s2\n", fps, jerkiness.Worst());
			Check(jerkiness.Worst() < 900.0f, "Hurrying keeps the arm smooth");
		}
	}

	void TestHandOverIsSmooth()
	{
		for (const float fps : kFrameRates) {
			const float dt = 1.0f / fps;
			for (const auto [from, to] : { std::pair{ ArmSource::kClip, ArmSource::kStarfield }, std::pair{ ArmSource::kStarfield, ArmSource::kClip } }) {
				float worst = 0.0f;
				for (int phase = 0; phase < 12; ++phase) {
					Arms arms;
					Jerkiness jerkiness;
					for (int i = 0; i < static_cast<int>(fps) + phase * static_cast<int>(fps / 15.0f); ++i) (void)arms.Step(from, dt, false);
					arms.handOver.Stop();
					for (int i = 0; i < 4; ++i) jerkiness.Add(arms.Step(from, dt), dt);
					for (int i = 0; i * dt < 0.4f; ++i) jerkiness.Add(arms.Step(to, dt), dt);
					worst = std::max(worst, jerkiness.Worst());
					Check(!arms.handOver.IsActive(), "The hand-over ends");
					Check(std::abs(Angle(arms.shown, kArm) - (to == ArmSource::kStarfield ? Guard(arms.time) : Swing(arms.time))) < 1e-4f,
						"The arm ends in the new pose");
				}
				std::printf("  Hand-over at %.0f fps to %s: at most %.0f rad/s2\n", fps, to == ArmSource::kClip ? "our arms" : "Starfield", worst);
				Check(worst < 520.0f, "The arm keeps its speed into and out of the hand-over");
			}
		}
	}

	void TestInterruptions()
	{
		for (const float fps : kFrameRates) {
			const float dt = 1.0f / fps;
			float worst = 0.0f;
			for (int turnBack = 1; turnBack * dt < 0.2f; ++turnBack) {
				Arms arms;
				Jerkiness jerkiness;
				for (int i = 0; i * dt < 1.0f; ++i) jerkiness.Add(arms.Step(ArmSource::kClip, dt), dt);
				for (int i = 0; i < turnBack; ++i) jerkiness.Add(arms.Step(ArmSource::kStarfield, dt), dt);
				for (int i = 0; i * dt < 0.4f; ++i) jerkiness.Add(arms.Step(ArmSource::kClip, dt), dt);
				worst = std::max(worst, jerkiness.Worst());
			}
			Arms arms;
			Jerkiness jerkiness;
			for (int i = 0; i * dt < 1.0f; ++i) jerkiness.Add(arms.Step(ArmSource::kClip, dt), dt);
			for (int i = 0; i * dt < 0.8f; ++i) {
				const bool ours = static_cast<int>(i * dt / 0.04f) % 2 != 0;
				jerkiness.Add(arms.Step(ours ? ArmSource::kClip : ArmSource::kStarfield, dt), dt);
			}
			std::printf("  Interrupted at %.0f fps: at most %.0f rad/s2, changing its mind every 40 ms %.0f\n", fps, worst, jerkiness.Worst());
			Check(worst < 700.0f, "Turning back at any moment keeps the arm smooth");
			Check(jerkiness.Worst() < 900.0f, "Changing its mind every 40 ms keeps the arm smooth");
		}
	}

	void TestOwnersThatStay()
	{
		constexpr float dt = 1.0f / 60.0f;
		Arms arms;
		arms.handOver.Cut(ArmSource::kStarfield);
		for (int i = 0; i < 30; ++i) (void)arms.Step(ArmSource::kStarfield, dt);
		Check(!arms.handOver.IsActive() && !arms.handOver.Ours() && !arms.handOver.OnScreen() && Angle(arms.shown, kArm) == Angle(MakePose(0.0f, Guard(arms.time)), kArm),
			"Starfield's arms run on untouched");
		(void)arms.Step(ArmSource::kClip, dt);
		Check(arms.handOver.IsActive() && arms.handOver.Ours(), "A new owner starts a hand-over");
		for (int i = 0; i < 30; ++i) (void)arms.Step(ArmSource::kClip, dt);
		Check(!arms.handOver.IsActive() && arms.handOver.OnScreen(), "Our arms stay on screen");
		(void)arms.Step(ArmSource::kClip, dt, /*restart=*/true);
		Check(arms.handOver.IsActive(), "A clip of ours that starts anew blends too");
		(void)arms.Step(ArmSource::kStarfield, dt);
		Check(arms.handOver.OnScreen() && !arms.handOver.Ours(), "Starfield's arms are ours to show until they arrive");
		arms.handOver.Cut(ArmSource::kStarfield);
		Check(!arms.handOver.IsActive() && !arms.handOver.OnScreen(), "Another mod gets the arms at once");
	}

	void TestTargetStaysLive()
	{
		constexpr float dt = 1.0f / 144.0f;
		constexpr float kKick = 0.05f;
		float share = 0.0f;
		for (int kicked = 0; kicked * dt < 0.4f; ++kicked) {
			const auto play = [&](float kick) {
				Arms arms;
				for (int i = 0; i < 144; ++i) (void)arms.Step(ArmSource::kClip, dt);
				for (int i = 0; i <= kicked; ++i) (void)arms.Step(ArmSource::kStarfield, dt, false, 0.18f, i == kicked ? kick : 0.0f);
				return Angle(arms.shown, kArm);
			};
			const float passed = (play(kKick) - play(0.0f)) / kKick;
			Check(passed >= share - 0.01f && passed <= 1.01f, "More and more of Starfield's arm comes through");
			share = passed;
			if ((kicked + 1) * dt >= 0.18f) Check(std::abs(passed - 1.0f) < 1e-3f, "All of a recoil shows once the arms have arrived");
		}
	}

	void TestLegsAreLeftAlone()
	{
		constexpr float dt = 1.0f / 60.0f;
		Arms arms;
		for (int i = 0; i < 30; ++i) (void)arms.Step(ArmSource::kClip, dt);
		for (int i = 0; i < 20; ++i) {
			(void)arms.Step(ArmSource::kStarfield, dt);
			Check(Angle(arms.shown, kHips) == Angle(MakePose(Swing(arms.time), 0.0f), kHips), "Hips and legs take no part");
		}
	}

	void TestOddFrameTimes()
	{
		constexpr float dt = 1.0f / 60.0f;
		Arms arms;
		for (int i = 0; i < 40; ++i) (void)arms.Step(ArmSource::kClip, dt);
		for (int i = 0; i < 4; ++i) (void)arms.Step(ArmSource::kStarfield, dt);
		const float paused = Angle(arms.shown, kArm);
		for (int i = 0; i < 5; ++i) {
			arms.shown = MakePose(0.0f, Guard(arms.time));
			arms.handOver.Apply(arms.shown, 0.0f);
			Check(std::abs(Angle(arms.shown, kArm) - paused) < 1e-4f && arms.handOver.IsActive(), "A pause holds the arm");
		}
		(void)arms.Step(ArmSource::kStarfield, 0.25f);
		const float after = Angle(arms.shown, kArm);
		Check(std::isfinite(after) && after < paused + 0.05f && after > -1.0f, "A long frame lands between the poses");
	}

	void TestStartsFromTheScreen()
	{
		Arms arms;
		for (int i = 0; i < 40; ++i) (void)arms.Step(ArmSource::kClip, 1.0f / 60.0f);
		// A hand on a wall is added after the history.
		arms.shown = MakePose(0.0f, 1.3f);
		(void)arms.Step(ArmSource::kStarfield, 0.0005f);
		Check(std::abs(Angle(arms.shown, kArm) - 1.3f) < 0.01f, "The hand-over starts from what was shown last");

		Arms fresh;
		(void)fresh.Step(ArmSource::kStarfield, 1.0f / 60.0f);
		Check(!fresh.handOver.IsActive(), "With no pose to leave, the new one shows at once");
	}

	void TestNoAllocation()
	{
		Arms arms;
		const auto target = MakePose(0.0f, 0.4f);
		auto pose = target;
		for (int i = 0; i < 30; ++i) (void)arms.Step(ArmSource::kClip, 1.0f / 60.0f);
		const auto before = g_allocations;
		for (int i = 0; i < 60; ++i) {
			arms.handOver.SetSource({ i % 7 < 3 ? ArmSource::kStarfield : ArmSource::kHeldRight, 0.18f }, i % 11 == 0, arms.shown, arms.history.History(), arms.aboveHips);
			arms.handOver.Apply(pose, 1.0f / 60.0f);
			arms.history.RecordFinalDisplayedPose(pose, 1.0f / 60.0f, &arms.aboveHips);
		}
		Check(g_allocations == before, "Handing over allocates nothing");
	}
}

int main()
{
	std::printf("=== OSF Locomotion Arm Hand-Over Tests ===\n");
	TestPlan();
	TestJumps();
	TestStrikesHurry();
	TestHandOverIsSmooth();
	TestInterruptions();
	TestOwnersThatStay();
	TestTargetStaysLive();
	TestLegsAreLeftAlone();
	TestOddFrameTimes();
	TestStartsFromTheScreen();
	TestNoAllocation();
	if (g_failures == 0) std::printf("All arm hand-over tests passed.\n");
	return g_failures == 0 ? 0 : 1;
}
