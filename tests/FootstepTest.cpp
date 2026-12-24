// Which boots sound a step, and when. The clips supply the legs, and the shipped foot placement puts them on the floor.

#include "Animation/ClipLoader.h"
#include "Animation/FootLockIK.h"
#include "Audio/FootstepController.h"
#include "Matching/MotionDatabase.h"

#include "ozz/animation/runtime/sampling_job.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace
{
	using namespace OSF::Locomotion::Animation;
	using namespace OSF::Locomotion::Matching;
	using namespace OSF::Locomotion::RigMath;
	using OSF::Locomotion::Audio::FootMotion;
	using OSF::Locomotion::Audio::FootstepController;
	using OSF::Locomotion::Audio::FootstepKind;

	int g_failures = 0;

	void Check(bool ok, const std::string& message)
	{
		if (!ok) {
			std::fprintf(stderr, "FAIL: %s\n", message.c_str());
			++g_failures;
		}
	}

	constexpr FootMotion kLeftStands{ 0.1f, 0.0f, 0.0f };
	constexpr FootMotion kRightStands{ -0.1f, 0.0f, 0.0f };

	void TestTags()
	{
		for (const char* tag : { "FootLeft", "FootRight", "FootSprintLeft", "FootSprintRight", "FootSneakLeft", "FootSneakRight", "footleft" }) {
			Check(FootstepController::IsLocomotionFootstepTag(tag), std::string("Mute Starfield's ") + tag);
		}
		for (const char* tag : { "JumpLand", "JumpUp", "WeaponFire", "MantleHands", "Slide", "" }) {
			Check(!FootstepController::IsLocomotionFootstepTag(tag), std::string("Let through ") + tag);
		}
	}

	// Lifts the left boot, carries it forward and sets it down again.
	FootstepKind TakeLeftStep(FootstepController& steps, bool sneaking, bool sprinting, bool quiet = false, float lift = 0.1f, float stride = 0.6f)
	{
		constexpr float dt = 1.0f / 60.0f;
		(void)steps.Update({ kLeftStands, kRightStands }, dt, sneaking, sprinting, quiet);
		auto heard = FootstepKind::kNone;
		for (int i = 1; i <= 24; ++i) {
			const float u = std::min(i / 20.0f, 1.0f);
			const FootMotion left{ kLeftStands.x, stride * u, lift * 4.0f * u * (1.0f - u) };
			if (const auto kind = steps.Update({ left, kRightStands }, dt, sneaking, sprinting, quiet); kind != FootstepKind::kNone) {
				Check(heard == FootstepKind::kNone, "One step sounds once");
				heard = kind;
			}
		}
		return heard;
	}

	void TestSingleSteps()
	{
		struct Case { bool sneaking, sprinting; FootstepKind kind; const char* name; };
		for (const auto& c : { Case{ false, false, FootstepKind::kLeft, "A walking step sounds FootLeft" },
			Case{ false, true, FootstepKind::kSprintLeft, "A sprinting step sounds FootSprintLeft" },
			Case{ true, true, FootstepKind::kLeft, "Sneaking wins over sprinting" } }) {
			FootstepController steps;
			Check(TakeLeftStep(steps, c.sneaking, c.sprinting) == c.kind, c.name);
		}
		FootstepController steps;
		Check(TakeLeftStep(steps, false, false, true) == FootstepKind::kNone, "A fidgeting player is silent");
		steps.Reset();
		for (const float stride : { 0.2f, 0.4f, 0.8f }) {
			steps.Reset();
			Check(TakeLeftStep(steps, false, false, false, 0.01f, stride) == FootstepKind::kLeft, "A boot that is dragged along the floor sounds where it stops");
		}
		steps.Reset();
		Check(TakeLeftStep(steps, false, false, false, 0.015f, 0.1f) == FootstepKind::kNone, "A boot that shifts a little is silent");
		steps.ResetWithGrace(1.0f);
		Check(TakeLeftStep(steps, false, false) == FootstepKind::kNone, "Nothing sounds on top of Starfield's landing");
	}

	void TestStandingBoots()
	{
		constexpr float dt = 1.0f / 60.0f;
		FootstepController steps;
		const auto heard = [&](const FootMotion& left, const FootMotion& right) {
			return steps.Update({ left, right }, dt, false, false) != FootstepKind::kNone;
		};
		Check(!heard(kLeftStands, kRightStands), "The first frame is silent");
		int count = 0;
		for (int i = 0; i < 120; ++i) {
			const float shake = i % 2 ? 0.016f : 0.024f;
			count += heard({ 0.1f, 0.0f, shake }, { -0.1f, 0.0f, 0.04f - shake });
		}
		Check(count == 0, "Boots that shake at the landing height are silent");

		// A load door or a teleport carries both boots away at once.
		(void)heard(kLeftStands, kRightStands);
		Check(!heard({ 50.1f, 0.0f, 0.0f }, { 49.9f, 0.0f, 0.0f }) && !heard({ 50.1f, 0.0f, 0.0f }, { 49.9f, 0.0f, 0.0f }),
			"A teleport is silent");

		steps.Reset();
		(void)heard(kLeftStands, kRightStands);
		count = 0;
		for (int i = 0; i < 60; ++i) {
			const float height = i < 10 ? 0.06f : 0.0f;
			count += heard({ 0.1f, 0.0f, height }, { -0.1f, 0.0f, height });
		}
		Check(count == 1, "Two boots that land together sound once");
	}

	struct Strike
	{
		float time = 0.0f;
		int   side = 0;
	};

	struct Walk
	{
		std::vector<Strike> steps;     // sounded
		std::vector<Strike> contacts;  // where the clip marks a flat foot
	};

	class ClipWalker
	{
	public:
		explicit ClipWalker(std::vector<std::string> names) : m_names(std::move(names))
		{
			std::string error;
			if (!m_db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", error)) {
				Check(false, "Load the holstered bank: " + error);
				return;
			}
			std::vector<std::string> files;
			for (const auto& name : m_names) {
				const auto clip = std::ranges::find(m_db.clips, name, &ClipEntry::name);
				if (clip == m_db.clips.end()) {
					Check(false, "Find " + name);
					return;
				}
				m_clips.push_back(&*clip);
				files.push_back(clip->glbRelPath);
			}
			if (!LoadClipLibrary(m_db.rootDir, files, m_library, error)) {
				Check(false, "Load the clips: " + error);
				return;
			}
			const auto bones = m_library.skeleton->joint_names();
			const auto bone = [&](std::string_view name) {
				const auto same = [&](const char* other) {
					return std::ranges::equal(std::string_view(other), name, {}, [](char c) { return std::tolower(static_cast<unsigned char>(c)); });
				};
				const auto found = std::ranges::find_if(bones, same);
				return found == bones.end() ? -1 : static_cast<int>(found - bones.begin());
			};
			m_left = { bone("com"), bone("c_hips"), bone("l_thigh"), bone("l_calf"), bone("l_foot"), bone("l_toe") };
			m_right = { bone("com"), bone("c_hips"), bone("r_thigh"), bone("r_calf"), bone("r_foot"), bone("r_toe") };
			m_ready = m_left.HasToe() && m_right.HasToe();
			Check(m_ready, "Find the legs");
		}

		[[nodiscard]] bool Ready() const noexcept { return m_ready; }

		// Plays a clip for some seconds over a floor whose height depends on how far along it is.
		[[nodiscard]] Walk Play(std::string_view name, float seconds, float hz, const std::function<float(float)>& floor = {}, float climb = 0.0f)
		{
			const auto  index = static_cast<std::size_t>(std::ranges::find(m_names, name) - m_names.begin());
			const auto& clip = *m_clips[index];
			const float dt = 1.0f / hz;
			ozz::animation::SamplingJob::Context context(m_library.NumJoints());
			std::vector<ozz::math::SoaTransform> soa(static_cast<std::size_t>(m_library.skeleton->num_soa_joints()));
			std::vector<JointTrs>          joints;
			std::vector<InertialPoseJoint> pose(static_cast<std::size_t>(m_library.NumJoints()));

			Walk                       walk;
			FootLockController         footLock;
			FootLockController::Config config{};
			FootstepController         steps;
			Vec3                       actor{};
			float                      yaw = 0.0f;
			std::array<bool, 2>        flat{ true, true };
			for (float time = 0.0f; time < seconds; time += dt) {
				const float clipTime = clip.isLoop ? std::fmod(time, clip.DurationSec()) : std::min(time, clip.DurationSec());
				const auto& frame = m_db.frames[clip.startFrameIndex + std::min(static_cast<std::uint32_t>(clipTime * clip.fps), clip.frameCount - 1u)];
				ozz::animation::SamplingJob job;
				job.animation = m_library.animations[index].get();
				job.context = &context;
				job.ratio = std::clamp(clipTime / clip.DurationSec(), 0.0f, 1.0f);
				job.output = ozz::make_span(soa);
				Check(job.Run(), "Sample " + clip.name);
				UnpackSoaToTrs(soa, m_library.NumJoints(), joints);
				for (std::size_t j = 0; j < pose.size(); ++j) {
					std::copy_n(joints[j].pos, 3, pose[j].pos);
					std::copy_n(joints[j].rot, 4, pose[j].rot);
				}

				const float speed = clip.isStandTurn || time > clip.DurationSec() && !clip.isLoop ? 0.0f : frame.rootSpeedXY;
				actor.y += speed * dt;
				actor.z = climb * actor.y;
				if (clip.isStandTurn && time < clip.DurationSec()) yaw += frame.rootYawRate * dt;
				Transform world{};
				world.row0 = { std::cos(yaw), std::sin(yaw), 0.0f };
				world.row1 = { -std::sin(yaw), std::cos(yaw), 0.0f };
				world.row2 = { 0.0f, 0.0f, 1.0f };
				world.pos = actor;

				if (floor) {
					TerrainInput terrain{};
					const auto probe = [&](TerrainFootSample& sample, const LegChainIndices& leg) {
						sample.valid = true;
						sample.groundLocalZ = floor(TransformPoint(world, ComputeLegFk(pose, leg).footPos).y) - actor.z;
					};
					probe(terrain.left, m_left);
					probe(terrain.right, m_right);
					(void)footLock.Apply(pose, m_left, m_right, world, { .contactL = frame.contactL, .contactR = frame.contactR,
						.actualSpeedMps = speed, .effectiveClipSpeedMps = speed, .deltaTime = dt, .cfg = &config, .terrain = &terrain });
				}

				const auto motionOf = [&](std::size_t foot, const LegChainIndices& leg) {
					const auto fk = ComputeLegFk(pose, leg);
					const auto ankle = TransformPoint(world, fk.footPos);
					return FootMotion{ ankle.x, ankle.y, footLock.SoleHeight(foot, pose, leg, fk) };
				};
				const auto kind = steps.Update({ motionOf(0, m_left), motionOf(1, m_right) }, dt, false, false);
				if (kind != FootstepKind::kNone) walk.steps.push_back({ time, kind == FootstepKind::kLeft ? 0 : 1 });
				for (int side = 0; side < 2; ++side) {
					const float contact = side ? frame.contactR : frame.contactL;
					if (!flat[side] && contact >= 0.65f) walk.contacts.push_back({ time, side });
					flat[side] = flat[side] ? contact > 0.35f : contact >= 0.65f;
				}
			}
			return walk;
		}

	private:
		std::vector<std::string>      m_names;
		MotionDatabase                m_db;
		std::vector<const ClipEntry*> m_clips;
		ClipLibrary                   m_library;
		LegChainIndices               m_left{};
		LegChainIndices               m_right{};
		bool                          m_ready = false;
	};

	[[nodiscard]] bool Alternates(const std::vector<Strike>& steps)
	{
		return std::ranges::adjacent_find(steps, {}, &Strike::side) == steps.end();
	}

	// How long after a step the clip marks that foot flat, at worst either way.
	[[nodiscard]] std::pair<float, float> LeadRange(const Walk& walk)
	{
		std::pair range{ 9.0f, -9.0f };
		for (const auto& step : walk.steps) {
			float nearest = 9.0f;
			for (const auto& contact : walk.contacts) {
				if (contact.side == step.side && std::abs(contact.time - step.time) < std::abs(nearest)) nearest = contact.time - step.time;
			}
			// The first and the last step may have no contact in the recording.
			if (std::abs(nearest) < 0.4f) range = { std::min(range.first, nearest), std::max(range.second, nearest) };
		}
		return range;
	}

	void TestClips(ClipWalker& walker)
	{
		Check(walker.Play("M_Relaxed_Stand_Idle_Loop", 20.0f, 60.0f).steps.empty(), "A standing player is silent");

		struct Gait { const char* name; float minLead; };
		for (const auto& gait : { Gait{ "M_Relaxed_Walk_Loop_F", 0.02f }, Gait{ "M_Relaxed_Run_Loop_F", -0.02f },
			Gait{ "M_Relaxed_Sprint_Loop_F", -0.02f }, Gait{ "M_Relaxed_Crouch_Loop_F", 0.10f } }) {
			for (const float hz : { 30.0f, 60.0f, 144.0f }) {
				const auto walk = walker.Play(gait.name, 10.0f, hz);
				const auto [least, most] = LeadRange(walk);
				const auto label = std::string(gait.name) + " at " + std::to_string(static_cast<int>(hz)) + " Hz";
				std::printf("  %s: %zu steps, %zu flat feet, %.0f to %.0f ms before the foot is flat\n", label.c_str(),
					walk.steps.size(), walk.contacts.size(), least * 1000.0f, most * 1000.0f);
				Check(walk.steps.size() + 1 >= walk.contacts.size() && walk.steps.size() <= walk.contacts.size() + 1 && walk.steps.size() >= 8,
					label + " sounds every step once");
				Check(Alternates(walk.steps), label + " sounds left and right in turn");
				Check(least >= gait.minLead - 1.0f / hz, label + " sounds as the boot comes down");
			}
		}

		for (const char* name : { "M_Relaxed_Stand_Turn_090_L", "M_Relaxed_Stand_Turn_180_R" }) {
			const auto turn = walker.Play(name, 3.0f, 60.0f);
			const auto left = std::ranges::count(turn.steps, 0, &Strike::side);
			const auto right = std::ranges::count(turn.steps, 1, &Strike::side);
			std::printf("  %s: %td left, %td right\n", name, left, right);
			Check(left >= 1 && right >= 1 && turn.steps.size() <= 5, std::string(name) + " sounds both feet");
		}

		for (const char* name : { "M_Relaxed_Walk_Stop_F_Lfoot", "M_Relaxed_Run_Stop_F_Rfoot", "M_Relaxed_Sprint_Stop_F_Lfoot" }) {
			const auto stop = walker.Play(name, 5.0f, 60.0f);
			std::printf("  %s: %zu steps, last at %.2f s\n", name, stop.steps.size(), stop.steps.empty() ? 0.0f : stop.steps.back().time);
			Check(stop.steps.size() >= 2 && stop.steps.size() <= 6, std::string(name) + " sounds the feet that settle");
		}
	}

	void TestStairs(ClipWalker& walker)
	{
		constexpr float kRise = 0.17f;
		constexpr float kRun = 0.30f;
		for (const auto& [name, up] : { std::pair{ "M_Relaxed_Walk_Loop_F", true }, std::pair{ "M_Relaxed_Walk_Loop_F", false },
			std::pair{ "M_Relaxed_Run_Loop_F", true }, std::pair{ "M_Relaxed_Run_Loop_F", false } }) {
			const float side = up ? 1.0f : -1.0f;
			const auto walk = walker.Play(name, 10.0f, 60.0f, [&](float y) { return side * kRise * std::floor(y / kRun); }, side * kRise / kRun);
			const auto [least, most] = LeadRange(walk);
			const auto label = std::string(name) + (up ? " up the stairs" : " down the stairs");
			std::printf("  %s: %zu steps, %zu flat feet, %.0f to %.0f ms before the foot is flat\n", label.c_str(),
				walk.steps.size(), walk.contacts.size(), least * 1000.0f, most * 1000.0f);
			Check(walk.steps.size() + 1 >= walk.contacts.size() && walk.steps.size() <= walk.contacts.size() + 1, label + " sounds every step once");
			Check(Alternates(walk.steps), label + " sounds left and right in turn");
		}
	}
}

int main()
{
	TestTags();
	TestSingleSteps();
	TestStandingBoots();
	ClipWalker walker({ "M_Relaxed_Stand_Idle_Loop", "M_Relaxed_Walk_Loop_F", "M_Relaxed_Run_Loop_F", "M_Relaxed_Sprint_Loop_F",
		"M_Relaxed_Crouch_Loop_F", "M_Relaxed_Stand_Turn_090_L", "M_Relaxed_Stand_Turn_180_R", "M_Relaxed_Walk_Stop_F_Lfoot",
		"M_Relaxed_Run_Stop_F_Rfoot", "M_Relaxed_Sprint_Stop_F_Lfoot" });
	if (walker.Ready()) {
		TestClips(walker);
		TestStairs(walker);
	}
	if (g_failures == 0) {
		std::printf("osf-locomotion-footstep-test: PASS\n");
	}
	return g_failures;
}
