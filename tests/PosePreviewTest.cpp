// Checks the body preview page offline: its controls, and that every slider visibly moves the character.

#include "Animation/ClipLoader.h"
#include "Preview/PosePreview.h"
#include "Preview/PreviewSession.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace
{
	using namespace OSF::Locomotion;
	using namespace OSF::Locomotion::Preview;
	using namespace std::chrono_literals;

	constexpr float kDt = 1.0f / 60.0f;
	int             g_failures = 0;

	void Check(bool ok, const std::string& message)
	{
		if (ok) return;
		std::fprintf(stderr, "FAIL: %s\n", message.c_str());
		++g_failures;
	}

	struct Assets
	{
		Animation::ResolvedBank             bank;
		Animation::AdditiveLeanLibrary      leans;
		Animation::AdditiveAimOffsetLibrary aimOffset;

		[[nodiscard]] bool Load()
		{
			std::string error;
			Matching::MotionDatabase db;
			Animation::ClipLibrary clips;
			std::vector<std::string> files;
			if (!db.LoadFromFile("assets/gasp_holstered/holstered.mmdb", error)) return false;
			for (const auto& clip : db.clips) files.push_back(clip.glbRelPath);
			if (!Animation::LoadClipLibrary(db.rootDir, files, clips, error)) return false;
			const auto names = clips.skeleton->joint_names();
			const std::vector<std::string> joints(names.begin(), names.end());
			bank.BindBase(Animation::BankKind::Holstered, std::move(db), std::move(clips));
			if (!leans.LoadFromFile("assets/gasp_holstered/holstered_leans.mmlp", error) ||
				!aimOffset.LoadFromFile("assets/gasp_holstered/holstered_aimoffset.mmao", error)) return false;
			leans.BindSkeleton(joints);
			aimOffset.BindSkeleton(joints);
			return true;
		}
	};

	std::vector<RigMath::Vec3> ActorSpace(const PosePreview::Pose& pose, const Animation::ClipLibrary& clips)
	{
		struct Joint { RigMath::Vec3 pos; float rot[4]; };
		std::vector<Joint> world(pose.size());
		std::vector<RigMath::Vec3> points(pose.size());
		const auto parents = clips.skeleton->joint_parents();
		for (std::size_t i = 0; i < pose.size(); ++i) {
			const RigMath::Vec3 local{ pose[i].pos[0], pose[i].pos[1], pose[i].pos[2] };
			if (parents[i] < 0) {
				world[i].pos = local;
				std::ranges::copy(pose[i].rot, world[i].rot);
			} else {
				const auto& parent = world[static_cast<std::size_t>(parents[i])];
				world[i].pos = parent.pos + RigMath::QuatRotate(parent.rot, local);
				Math::QuatMul(parent.rot, pose[i].rot, world[i].rot);
			}
			points[i] = world[i].pos;
		}
		return points;
	}

	void Motions(const Assets& assets)
	{
		const auto& clips = assets.bank.Clips();
		for (int m = 0; m < static_cast<int>(Motion::kCount); ++m) {
			PosePreview preview;
			Check(preview.Use({ &assets.bank, &assets.leans, &assets.aimOffset }), "The standard clips drive the preview");
			const int feet[2]{ preview.FindJoint("l_foot"), preview.FindJoint("r_foot") };
			const int head = preview.FindJoint("c_head");
			const auto motion = static_cast<Motion>(m);
			std::vector<RigMath::Vec3> previous;
			float jump = 0.0f, lowest = 1.0f, highest = 0.0f, headLow = 9.0f, headHigh = 0.0f, travel = 0.0f;
			for (int frame = 0; frame < 60 * 16; ++frame) {
				const auto points = ActorSpace(preview.Update(motion, Config::FeelProfile{}, {}, kDt), clips);
				for (const auto& p : points) {
					if (!p.IsFinite()) return Check(false, "Preview motion " + std::to_string(m) + " stays finite");
				}
				for (const int foot : feet) {
					lowest = std::min(lowest, points[foot].z);
					highest = std::max(highest, points[foot].z);
					if (!previous.empty()) {
						const float step = RigMath::Length(points[foot] - previous[foot]);
						jump = std::max(jump, step);
						travel += step;
					}
				}
				headLow = std::min(headLow, points[head].z);
				headHigh = std::max(headHigh, points[head].z);
				previous = points;
			}
			std::printf("motion %d: foot %.3f..%.3f m, fastest %.1f m/s, travel %.1f m, head %.3f..%.3f m\n",
				m, lowest, highest, jump / kDt, travel, headLow, headHigh);
			const auto name = "Preview motion " + std::to_string(m);
			Check(lowest > 0.07f, name + " keeps both boots on the floor");
			Check(headLow > 1.3f && headHigh < 1.9f, name + " stays upright");
			Check(jump / kDt < 16.0f, name + " never snaps a foot");
			const bool standing = motion == Motion::kStand || motion == Motion::kLookAround;
			Check(standing ? travel < 5.0f : travel > 20.0f, name + (standing ? " stands still" : " takes steps"));
		}
	}

	// The largest difference each slider makes anywhere on the body.
	void Sliders(const Assets& assets)
	{
		const auto& clips = assets.bank.Clips();
		for (const auto& control : kBodyControls) {
			for (const double end : { control.min, control.max }) {
				if (end == control.initial) continue;
				Config::Preferences prefs{};
				PosePreview standard, changed;
				(void)standard.Use({ &assets.bank, &assets.leans, &assets.aimOffset });
				(void)changed.Use({ &assets.bank, &assets.leans, &assets.aimOffset });
				control.Set(prefs, static_cast<float>(control.initial));
				const auto before = prefs.Resolve();
				control.Set(prefs, static_cast<float>(end));
				const auto after = prefs.Resolve();
				const Character body{ .spacesuit = control.percentField == &Config::BodyPercentages::suitClearance };
				float largest = 0.0f;
				for (int frame = 0; frame < 60 * 10; ++frame) {
					const auto a = ActorSpace(standard.Update(control.motion, before, body, kDt), clips);
					const auto b = ActorSpace(changed.Update(control.motion, after, body, kDt), clips);
					for (std::size_t i = 0; i < a.size(); ++i) largest = std::max(largest, RigMath::Length(a[i] - b[i]));
				}
				std::printf("%-26s %6g: %.1f cm\n", control.label, end, largest * 100.0f);
				// Some sliders have little room above their default.
				const bool wide = std::abs(end - control.initial) * 2.0 >= control.max - control.min;
				Check(largest > (wide ? 0.01f : 0.0005f), std::string(control.label) + " changes the character in its own motion");
			}
		}
	}

	void StandingIdle(const Assets& assets)
	{
		// Stand in for Starfield's pose with the clips' reference pose, which holds the arms out.
		PosePreview::Pose vanilla;
		for (const auto& joint : assets.bank.Clips().restPose) {
			auto& out = vanilla.emplace_back();
			std::ranges::copy(joint.pos, out.pos);
			std::ranges::copy(joint.rot, out.rot);
		}
		const auto wristAfter = [&](Config::StandingIdle idle, float armSpread, Motion motion) {
			PosePreview preview;
			(void)preview.Use({ &assets.bank, &assets.leans, &assets.aimOffset });
			Config::FeelProfile feel{};
			feel.standingIdle = idle;
			feel.armCarriageDeg = armSpread;
			for (int frame = 0; frame < 120; ++frame) (void)preview.Update(motion, feel, { .vanillaPose = &vanilla }, kDt);
			return ActorSpace(preview.Update(motion, feel, { .vanillaPose = &vanilla }, kDt),
				assets.bank.Clips())[preview.FindJoint("l_wrist")];
		};
		using enum Config::StandingIdle;
		const auto own = wristAfter(kOsf, 0.0f, Motion::kStand), theirs = wristAfter(kVanilla, 0.0f, Motion::kStand);
		Check(RigMath::Length(own - theirs) > 0.1f, "The vanilla standing idle shows Starfield's arms");
		Check(RigMath::Length(wristAfter(kVanilla, 6.0f, Motion::kStand) - theirs) < 0.001f, "Arm spread leaves Starfield's idle alone");
		Check(RigMath::Length(wristAfter(kVanilla, 6.0f, Motion::kWalk) - wristAfter(kVanilla, 0.0f, Motion::kWalk)) > 0.02f,
			"Arm spread returns once the character walks");
	}

	void Proportions(const Assets& assets)
	{
		PosePreview preview;
		(void)preview.Use({ &assets.bank, &assets.leans, &assets.aimOffset });
		const auto& rest = assets.bank.Clips().restPose;
		std::vector<BoneOffset> shorter;
		for (std::size_t i = 0; i < rest.size(); ++i) {
			shorter.push_back({ static_cast<std::uint16_t>(i), { rest[i].pos[0] * 0.93f, rest[i].pos[1] * 0.93f, rest[i].pos[2] * 0.93f } });
		}
		const int foot = preview.FindJoint("l_foot"), head = preview.FindJoint("c_head");
		for (int frame = 0; frame < 120; ++frame) (void)preview.Update(Motion::kStand, {}, { .skeleton = shorter }, kDt);
		const auto points = ActorSpace(preview.Update(Motion::kStand, {}, { .skeleton = shorter }, kDt), assets.bank.Clips());
		Check(points[foot].z > 0.08f && points[foot].z < 0.16f, "A shorter character still stands on the floor");
		PosePreview standard;
		(void)standard.Use({ &assets.bank, &assets.leans, &assets.aimOffset });
		const auto tall = ActorSpace(standard.Update(Motion::kStand, {}, {}, kDt), assets.bank.Clips());
		Check(points[head].z < tall[head].z - 0.05f, "The preview keeps the character's own proportions");
	}

	void Session()
	{
		using S = PreviewSession;
		const auto start = S::Clock::now();
		Config::Preferences saved{};
		saved.body.cameraLook = 80.0f;
		S session(saved);
		const auto row = [](const char* key) {
			for (std::size_t i = 0; i < kBodyControls.size(); ++i) {
				if (std::string_view(kBodyControls[i].key) == key) return S::kFirstControlRow + static_cast<int>(i);
			}
			return -1;
		};
		const int arm = row("locomotion.armCarriageDeg"), look = row("locomotion.cameraLookPct");
		const int turn = row("locomotion.turnLeanPct"), suit = row("locomotion.suitClearancePct");
		Check(session.Describe(look).text == "80%" && session.Describe(turn).text == "100%", "The page opens on the saved values");
		Check(!session.Describe(S::kUndoRow).enabled && session.Describe(S::kResetRow).enabled, "Undo waits for a change, Reset for a custom value");

		session.Step(arm, 1, start);
		session.Drag(turn, 0.5, start);
		Check(session.Profile().armCarriageDeg == 0.5f && session.Describe(arm).text == "+0.5\u00B0", "One step moves a slider by its own step");
		Check(session.Describe(turn).text == "65%", "Dragging snaps to the slider's steps");
		Check(session.TakeUnsaved(start + 100ms, false).empty(), "Dragging does not save every frame");
		const auto values = session.TakeUnsaved(start + 1s, false);
		Check(values.size() == 2 && values[0].second == 0.5 && values[1].second == 65.0, "A settled edit saves only what changed");
		Check(session.TakeUnsaved(start + 2s, true).empty(), "Nothing is saved twice");
		session.Drag(turn, 9.0, start);
		session.Drag(look, std::nan(""), start);
		Check(session.Describe(turn).text == "125%" && session.Describe(look).text == "80%", "Sliders stay inside their limits");
		Check(session.TakeUnsaved(start, true).size() == 1, "Closing saves at once");

		session.Press(S::kUndoRow, start);
		Check(session.Describe(arm).text == "0\u00B0" && session.Describe(turn).text == "100%" && session.Describe(look).text == "80%",
			"Undo returns to the values from when the page opened");
		session.Press(S::kResetRow, start);
		Check(session.Describe(look).text == "100%" && !session.Describe(S::kResetRow).enabled, "Reset returns every slider to its default");
		Check(session.TakeUnsaved(start, true).size() == 3, "Undo and Reset save the sliders they moved");

		session.Select(turn);
		Check(session.ShownMotion() == Motion::kTurns, "Selecting a slider shows its motion");
		session.Select(S::kMotionRow);
		Check(session.ShownMotion() == Motion::kTurns, "Choosing a motion keeps the last one until it changes");
		session.Step(S::kMotionRow, 1, start);
		session.Select(turn);
		Check(session.ShownMotion() == Motion::kStand, "A chosen motion stays for every slider");
		Check(session.Describe(arm).hint.contains("Starfield's own idle") && !session.Describe(turn).hint.contains("Starfield"),
			"The page says why a posture slider does nothing while standing");
		session.Step(S::kMotionRow, -1, start);
		Check(session.ShownMotion() == Motion::kTurns, "Auto follows the selected slider again");
		session.Select(suit);
		Check(session.ShownOutfit() == Outfit::kSpacesuit, "Spacesuit clearance is shown on a spacesuit");
		session.Select(arm);
		Check(session.ShownOutfit() == Outfit::kCurrent, "Other sliders keep the chosen outfit");
	}
}

int main()
{
	Session();
	Assets assets;
	Check(assets.Load(), "Load the standard clips");
	if (!g_failures) {
		Motions(assets);
		Sliders(assets);
		StandingIdle(assets);
		Proportions(assets);
	}
	if (g_failures) return 1;
	std::puts("Body preview tests passed");
	return 0;
}
