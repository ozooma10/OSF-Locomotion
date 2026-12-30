#include "API/CharacterBusCore.h"
#include "API/MeleePose.h"
#include "Animation/LocomotionPack.h"
#include "Animation/LocomotionBank.h"
#include "Animation/LocomotionGate.h"
#include "Animation/BinaryFile.h"
#include "Animation/AnimPacks.h"
#include "Animation/PackEquipment.h"
#include "Animation/FootLockIK.h"
#include "Animation/StopFootLock.h"
#include "Animation/WallReach.h"
#include "Matching/MotionMatcher.h"
#include "Matching/Inertializer.h"
#include "Movement/MeleeFacing.h"
#include "Movement/SmoothMover.h"
#include "PackBuilder.h"

#include <nlohmann/json.hpp>
#include <ozz/animation/offline/raw_skeleton.h>
#include <ozz/animation/offline/skeleton_builder.h>

#include <chrono>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>

using namespace OSF::Locomotion;
using namespace OSF::Locomotion::Animation;
namespace fs = std::filesystem;

namespace
{
	void Require(bool ok, const std::string& message)
	{
		if (!ok) throw std::runtime_error(message);
	}

	// Run full-body poses through the actual ground solver on the combat
	// skeleton. Measure ankle travel on the first tick after each pin releases.
	void CheckLightReleases(const MeleeMotions& motions)
	{
		Matching::MotionDatabase db;
		std::string error;
		Require(db.LoadFromFile("assets/gasp_combat/combat.mmdb", error) && !db.Empty(), "missing combat rig");
		ClipLibrary rig;
		Require(LoadClipLibrary(db.rootDir, { db.clips.front().glbRelPath }, rig, error), error);
		std::array<int, kDrivenLocomotionBones.size()> indices{};
		indices.fill(-1);
		for (int i = 0; i < rig.NumJoints(); ++i) {
			const auto name = Math::ToLower(rig.skeleton->joint_names()[i]);
			const auto it = std::ranges::find(kDrivenLocomotionBones, name);
			if (it != kDrivenLocomotionBones.end()) indices[it - kDrivenLocomotionBones.begin()] = i;
		}
		const LegChainIndices left{ indices[0], indices[1], indices[11], indices[14], indices[15], indices[16] };
		const LegChainIndices right{ indices[0], indices[1], indices[17], indices[20], indices[21], indices[22] };
		Require(left.Valid() && right.Valid() && left.HasToe() && right.HasToe(), "missing saber foot joints");
		const auto& a = motions.lights[0];
		const auto& b = motions.lights[1];
		FootLockController::Config cfg{};
		cfg.EnableBallPivots();
		cfg.minAnkleFloorZ = .095f;
		cfg.swingClearance = kMovingBootClearanceM;
		const TerrainInput ground{ { .valid = true }, { .valid = true } };
		constexpr float dt = 1.f / 60.f;
		auto pose = rig.restPose;
		const auto advance = [&](FootLockController& feet, RigMath::Transform& root, const StepSample& strike) {
			pose = rig.restPose;
			float l{}, r{};
			strike.Blend(pose, indices, indices[0], l, r);
			root.pos.x += strike.velocity.x * dt;
			root.pos.y += strike.velocity.y * dt;
			const float speed = strike.velocity.Length();
			return feet.Apply(pose, left, right, root, { .contactL = l, .contactR = r,
				.actualSpeedMps = speed, .effectiveClipSpeedMps = speed, .deltaTime = dt, .cfg = &cfg, .terrain = &ground });
		};
		for (unsigned lead : { 11u, 12u, 13u }) {
			const auto& light = *motions.Directional(lead);
			unsigned releases = 0;
			float peak = 0.f;
			for (const auto& track : light.tracks) {
				FootLockController feet;
				RigMath::Transform root{};
				const auto velocity = light.NominalVelocity(track);
				RigMath::Vec3 ankle[2]{};
				bool locked[2]{};
				for (float frame = light.entryEnd; frame <= light.end - 4.f; frame += .5f) {
					StepFrame body;
					auto strike = light.Sample(velocity, frame, body);
					strike.velocity = strike.velocity * light.TravelPace(frame - dt * StepTracks::kFps, dt);
					const auto result = advance(feet, root, strike);
					const auto fk = ComputeLegPairFk(pose, left, right);
					for (unsigned j : { 0u, 1u }) {
						const auto position = RigMath::TransformPoint(root, fk[j].footPos);
						Require(position.IsFinite(), "invalid solved ankle");
						const bool planted = j ? result.lockedR : result.lockedL;
						if (locked[j] && !planted) {
							++releases;
							peak = std::max(peak, RigMath::LengthXY(position - ankle[j]));
						}
						ankle[j] = position;
						locked[j] = planted;
					}
				}
			}
			std::cout << "Lead " << lead << " releases " << releases << " peak first step " << peak*100 << " cm\n";
			Require(releases > 0 && peak < .10f, "missing or abrupt lift-off on directional cut");
		}
		if (motions.lights[2].chainEntry != DirectionalLight::Entry::kChainSpin) return;
		// Single's recorded quick left lift into B and right push-off from B17.
		for (const float last : { 22.f, 23.f, 24.f, 25.f }) {
			FootLockController feet;
			RigMath::Transform root{};
			RigMath::Vec3 ankle[2]{}, previousStep[2]{};
			constexpr float speed = 3.83f;
			float peak[2]{};
			for (float frame = 1.5f - (last - 12.f); frame <= 19.f; frame += .5f) {
				StepFrame body;
				const Math::Vec2 travel{ 0.f, speed };
				const auto strike = frame <= 1.5f ? a.Sample(travel, last + frame - 1.5f, body) :
					b.Sample(travel, frame, body, &a, last, motions.LightEntry(12, &a));
				(void)advance(feet, root, strike);
				const auto fk = ComputeLegPairFk(pose, left, right);
				for (unsigned j : { 0u, 1u }) {
					const auto position = RigMath::TransformPoint(root, fk[j].footPos);
					const auto step = position - ankle[j];
					if (j == 0 ? frame >= 2.f && frame <= 5.5f : frame >= 16.f) {
						peak[j] = std::max(peak[j], RigMath::LengthXY(step - previousStep[j]));
					}
					previousStep[j] = step;
					ankle[j] = position;
				}
			}
			std::cout << "A" << last << " to B peak step change (cm) " << peak[0]*100 << ", " << peak[1]*100 << '\n';
			// The recorded lifts jumped by over 10 cm in one 60 Hz step.
			Require(peak[0] < .10f && peak[1] < .08f, "saber foot snapped into a passing step");
		}
	}

	void CheckSingleTiming(const MeleeMotions& motions);
	void CheckGuard(const MeleeMotions& motions);

	void CheckLightHeader(const MeleeMotions& motions, const fs::path& path, const fs::path& scratch)
	{
		// Exercise the real reader on the supplied variable-length records.
		std::vector<char> bytes(fs::file_size(path));
		std::ifstream in(path, std::ios::binary);
		Require(static_cast<bool>(in.read(bytes.data(), bytes.size())), "could not read test pack");
		const auto reject = [&](std::size_t offset, auto invalid) {
			Require(offset + sizeof(invalid) <= bytes.size(), "test record missing");
			std::ofstream out(scratch, std::ios::binary | std::ios::trunc);
			out.write(bytes.data(), bytes.size());
			out.seekp(offset);
			out.write(reinterpret_cast<const char*>(&invalid), sizeof(invalid));
			out.close();
			MeleeMotions rejected;
			Require(out.good() && !rejected.Load(scratch), "accepted invalid light timing or guard");
		};
		std::size_t offset = 16 + 32 * kDrivenLocomotionBones.size();
		for (const auto& clip : motions.clips) {
			if (clip.audience == 2 && clip.lead == 11) reject(offset + 12, clip.hit + 1);
			offset += 24 + clip.frames.size() * sizeof(MeleeFrame);
		}
		for (const auto& light : motions.lights) {
			reject(offset, std::numeric_limits<float>::quiet_NaN());
			reject(offset + 4, light.entryStart);
			reject(offset + 8, 4u);
			reject(offset + 12, light.end - 1);
			offset += 16;
			if (!light.travelFrames.empty()) {
				reject(offset, .1f);
				reject(offset + 4, .8f);
				reject(offset + 8, std::numeric_limits<float>::quiet_NaN());
				reject(offset + 8, .9f);
				reject(offset + 8, 2.4f);
				reject(offset + 4 * light.end, light.travelFrames.back() - .1f);
				offset += light.travelFrames.size() * sizeof(float);
				// A legal speed on the idle track, but off the shared path.
				reject(offset + 4 + sizeof(StepFrame), .01f);
			}
			reject(offset + 4 + sizeof(StepFrame), std::numeric_limits<float>::infinity());
			reject(offset + 4 + sizeof(StepFrame), .5f);
			offset += light.tracks.size() * (4 + (light.end + 1) * sizeof(StepFrame));
		}
		reject(offset, 9u);
		reject(offset, 91u);
	}

	void CheckCommittedCuts(const MeleeMotions& motions, unsigned audience, float dt)
	{
		for (const int lead : { 16, 17, 22 }) {
			const auto* clip = motions.Find(audience, lead);
			Require(clip, "missing committed strike");
			MeleePlayback attack;
			auto pose = attack.Update(&motions, audience, 77, lead, 1, dt, true);
			Require(pose.entering && pose.clip == clip && pose.rate == 1.25f && !pose.freeLight, "wrong power clock");
			const bool longEntry = motions.timedLights && lead == 17 && clip->hit >= 9;
			Require(MeleePlant::BlendSec(pose) == (longEntry ? .15f : .085f), "wrong sprint launch blend");
			const float start = pose.frame;
			Math::Vec2 travel{};
			int remaining = static_cast<int>(3.f / dt);
			while (pose.frame < clip->hit) {
				Require(--remaining > 0, "power windup stalled");
				travel = travel + Math::Vec2{ pose.rightMps, pose.forwardMps } * dt;
				pose = attack.Update(&motions, audience, 77, lead, 1, dt, true);
				Require(pose.clip == clip, "power interrupted by light cancel");
			}
			pose = attack.Update(&motions, audience, 77, clip->Tail(), 1, dt, true);
			Require(pose.clip == clip && pose.frame == clip->hit, "wrong committed contact");
			while (pose.clip) {
				Require(--remaining > 0, "power recovery stalled");
				if (lead == 17 && motions.timedLights)
					Require(pose.NativeBlend() == 0.f, "introduced the native jump into the sprint landing");
				travel = travel + Math::Vec2{ pose.rightMps, pose.forwardMps } * dt;
				pose = attack.Update(&motions, audience, 77, 0, 0, dt, true);
			}
			const auto& end = clip->frames[clip->free].root;
			const Math::Vec2 expected{ end[0] - clip->Root(start, 0), end[1] - clip->Root(start, 1) };
			Require((travel - expected).Length() < .0001f, "committed travel changed through recovery");
			const bool landing = motions.timedLights && lead == 17;
			Require(attack.ReturningFromSprint() == landing, "wrong recovery ownership");
			for (int n = 1; n * dt < .2f; ++n) {
				(void)attack.Update(&motions, audience, 77, 0, 0, dt);
				if (std::abs(n * dt - MeleePlayback::kSprintReturnSec) > .0001f)
					Require(attack.ReturningFromSprint() == (landing && n * dt < MeleePlayback::kSprintReturnSec),
						"sprint clearance outlived its handback");
			}
		}
	}

	void CheckDodgeRelease()
	{
		constexpr auto bank = BankMode::kCombatLowerBody;
		const auto release = SelectPoseRelease(bank, false, true, true, false);
		Require(IsFullBodyBankMode(release.bank) && release.duration == .11f, "dodge dropped the outgoing arms");
		Require(SelectPoseRelease(bank, false, true, false, false).bank == bank &&
			SelectPoseRelease(bank, false, true, true, true).bank == bank &&
			SelectPoseRelease(bank, false, false, true, false).bank == bank, "dodge overrode native ownership");
		// Reproduce the 80 degree shoulder discontinuity on native entry.
		Matching::Inertializer blend;
		blend.Resize(1);
		std::vector<Math::PoseJoint> pose(1), native(1);
		pose[0].rot[3] = 1.f;
		const float yaw[]{ 0.f, 0.f, 80.f * Math::kDegToRad };
		Math::ScaledAngleAxisToQuat(yaw, native[0].rot);
		blend.SeedDisplayed(pose);
		blend.TriggerTransition(native, release.duration);
		float angle = 0.f;
		float peak = 0.f;
		for (int i = 0; i < 9; ++i) {
			blend.Update(native, 1.f / 60.f, pose);
			float axis[3];
			Math::QuatToScaledAngleAxis(pose[0].rot, axis);
			const float next = axis[2] * Math::kRadToDeg;
			peak = std::max(peak, std::abs(next - angle));
			angle = next;
		}
		Require(peak < 25.f && std::abs(angle - 80.f) < .01f, "dodge snapped or failed to release");
		std::cout << "Dodge 80 degree shoulder change, peak at 60 Hz " << peak << " deg\n";
	}

	void CheckSpinSteering(const MeleeMotions& motions)
	{
		const auto& last = motions.lights[2];
		Require(!motions.lights[0].spinSign && !motions.lights[1].spinSign, "ordinary cut treated as spin");
		if (!last.spinSign) return;
		const auto& clip = *motions.Find(1, 13);
		for (float hz : { 30.f, 60.f, 120.f, 144.f }) {
			const float dt = 1.f / hz;
			for (float angle : { 0.f, 45.f, -45.f, -167.f, 167.f, 180.f }) {
				Movement::MeleeSteering steering;
				const float camera = Math::Wrap2Pi(.05f + last.spinSign * angle * Math::kDegToRad);
				Movement::MeleeSteering::Input in{ .weapon = 77, .stick = { 1.f, 0.f }, .camera = camera,
					.heading = .05f, .moving = true, .light = true, .entering = true, .spinSign = last.spinSign };
				float turn = 0.f;
				for (float f = kMeleeLeadFrame + dt * clip.fps; f < clip.hit; f += dt * clip.fps) {
					in.windupSec = (clip.hit - f) / clip.fps;
					const auto facing = steering.Update(in);
					const float change = facing.Turn(in.heading, dt);
					Require(std::abs(change) <= 6.001f * Math::kPi * dt, "spin steered too quickly");
					Require(std::abs(Math::WrapPi(steering.TravelYaw() - camera - Math::kPi * .5f)) < .001f,
						"spin redirected the stick");
					in.heading = Math::Wrap2Pi(in.heading + change);
					turn += change;
					in.entering = false;
				}
				Require(std::abs(Math::WrapPi(in.heading - camera)) < .001f, "missed the camera at spin contact");
				Require(turn * last.spinSign <= .601f * Math::kPi, "added another half-turn to a spin");
				in.atContact = true;
				(void)steering.Update(in);
				in.camera = 1.2f;
				Require(steering.Update(in).target == camera, "spin retargeted on the follow-up hit");
				in.guarding = true;
				const auto cancel = steering.Update(in);
				Require(cancel.guarding && cancel.target == in.camera && !cancel.windupSec, "spin locked a cancel");
				if (hz == 60.f && angle == 167.f)
					std::cout << "Spin direction " << last.spinSign << ", 167 degree aim via " << turn * Math::kRadToDeg << " degrees\n";
			}
		}
	}

	// A late chain can begin on either side of a half-turn. Verify the
	// actual quaternion path across both normal joins and a skipped middle cut.
	void CheckTimedHandoffs(const MeleeMotions& motions)
	{
		using Support = DirectionalLight::Support;
		for (unsigned lead : { 12u, 13u }) {
			const auto& light = *motions.Directional(lead);
			const auto hit = motions.Find(1, lead)->hit;
			Require(light.StrikeFoot(static_cast<float>(hit), hit, 1.f, .2f) == Support::kLeft &&
				light.StrikeFoot(static_cast<float>(hit), hit, .2f, .2f) == Support::kNone,
				"non-orbit strike did not honor the loaded foot");
			if (light.secondHit)
				Require(light.StrikeFoot(static_cast<float>(light.secondHit), hit, .1f, .95f) == Support::kRight,
					"second strike did not change supporting feet");
			for (unsigned prior = 11; prior < lead; ++prior) {
				const auto* from = motions.Directional(prior);
				const auto entry = motions.LightEntry(lead, from);
				Require(entry == (light.releaseMask && prior + 1 == lead ?
					DirectionalLight::Entry::kTransfer : DirectionalLight::Entry::kNormal), "wrong transfer policy");
				float peak = 0.f;
				for (const auto& track : light.tracks) {
					const auto travel = light.NominalVelocity(track);
					for (float last = static_cast<float>(from->end) - 10.f; last <= from->end - 4.f; last += .5f) {
						StepFrame previous{};
						(void)from->Sample(travel, last, previous);
						for (float frame = kMeleeLeadFrame + .5f; frame <= hit; frame += .5f) {
							StepFrame pose{};
							const auto step = light.Sample(travel, frame, pose, from, last, entry);
							Require(step.a && step.weight == 1.f, "gait interrupted a timed chain");
							if (travel.Length() > .5f && prior + 1 == lead && frame > light.entryStart && frame < light.entryEnd) {
								for (unsigned foot : { 0u, 1u }) {
									if (light.releaseMask & (1u << foot))
										Require(pose.contact[foot] == 0.f, "transfer locked the passing foot");
								}
							}
							for (unsigned bone : { 1u, 2u, 3u }) {
								float dot = 0.f;
								for (unsigned i = 0; i < 4; ++i) dot += previous.rotations[bone][i] * pose.rotations[bone][i];
								peak = std::max(peak, 2.f * std::acos(std::min(1.f, std::abs(dot))));
							}
							previous = pose;
						}
					}
				}
				std::cout << "Leads " << prior << " to " << lead << " peak torso turn at 60 Hz " << peak * 180.f / Math::kPi << " deg\n";
				Require(peak < Math::kPi * .25f, "sudden rotation during a timed chain");
			}
		}
	}

	// Compare the mover's integrated displacement with the exported root
	// at every tick, including a fractional exit at the end of the clip.
	void CheckLightTravel(const DirectionalLight& light, unsigned slot, float hz)
	{
		const auto& track = light.tracks[slot];
		const auto velocity = light.NominalVelocity(track);
		const auto speed = velocity.Length();
		const auto axis = speed > 0.f ? velocity * (1.f / speed) : Math::Vec2{};
		Movement::SmoothMover mover;
		mover.SyncFromActual(0.f, 0.f, velocity.x, velocity.y);
		Math::Vec2 pos{};
		const float dt = 1.f / hz;
		const float span = dt * StepTracks::kFps;
		for (unsigned tick = 0; tick * span < light.end + 1.f; ++tick) {
			const float frame = tick * span;
			const float pace = light.TravelPace(frame, dt);
			if (light.travelFrames.empty() || frame >= light.end)
				Require(pace == 1.f, "paced an old pack or continued past release");
			const auto move = mover.StepStrafe(axis.x, axis.y, speed, 0.f, dt, {}, false, {}, pace);
			const Math::Vec2 actual{ move.velX, move.velY };
			Require(light.Select(actual * (1.f / move.strideScale)).landing == slot, "plant changed the landing gait");
			pos = pos + actual * dt;
			mover.ObserveCapsulePosition(pos.x, pos.y, dt);
			if (light.travelFrames.empty()) continue;
			const float next = frame + span;
			const unsigned i = std::min(static_cast<unsigned>(next), light.end - 1);
			const auto root = [&](unsigned j) {
				return std::lerp(track.frames[i].root[j], track.frames[i + 1].root[j], std::min(1.f, next - i));
			};
			const auto expected = Math::Vec2{ root(0), root(1) } +
				velocity * (std::max(0.f, next - light.end) / StepTracks::kFps);
			Require((pos - expected).Length() < .001f, "mover drifted from the attack root");
		}
	}

	void CheckLights(const fs::path& path, const fs::path& scratch)
	{
		MeleeMotions motions;
		Require(motions.Load(path) && motions.freeformLights, "could not read the directional attack pack");
		StepFrame out{};
		unsigned count = 0;
		for (unsigned lead : { 11u, 12u, 13u }) {
			const auto* clipInfo = motions.Find(1, lead);
			const auto& light = motions.lights[lead-11];
			Require(clipInfo && light.end == clipInfo->free && light.end > 0, "wrong directional release");
			Require(light.tracks.size() == 17, "missing directional lights");
			for (unsigned i = 0; i < light.tracks.size(); ++i) {
				const auto& clip = light.tracks[i];
				const auto velocity = light.NominalVelocity(clip);
				const auto hit = light.Sample(velocity, static_cast<float>(clipInfo->hit), out);
				Require(hit.a && hit.destination == StepTracks::kSlots[i] && hit.landingPhase == clip.landingPhase &&
					hit.weight == 1.f && hit.LoopTime(hit.destination, 1.f, 1.f), "strike lost its exit foot or direction");
				for (unsigned bone : { 0, 1, 3, 6, 11, 14, 17, 20, 40 }) {
					for (unsigned k = 0; k < 4; ++k) {
						Require(std::abs(out.rotations[bone][k] - clip.frames[clipInfo->hit].rotations[bone][k]) < .002f,
							"direction or whole-body sample differs at contact");
					}
				}
				if (light.secondHit) {
					const auto second = light.Sample(velocity, static_cast<float>(light.secondHit), out);
					Require(second.weight == 1.f && second.destination == hit.destination &&
						std::abs(out.com[2] - clip.frames[light.secondHit].com[2]) < .0001f,
						"lost second strike or its landing");
				}
				for (float hz : { 30.f, 60.f, 120.f, 144.f }) {
					CheckLightTravel(light, i, hz);
					for (unsigned n = 0; n < hz; ++n) {
						const float t = n / hz;
						const auto strike = light.Sample(Math::Turned(velocity, t * 6.283185f) * std::abs(1.f - 2*t), light.end*t, out);
						Require(strike.a && strike.weight >= 0 && strike.weight <= 1, "bad fractional strike");
						for (const auto& q : out.rotations) {
							const float norm = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
							Require(std::abs(norm - 1.f) < .002f, "turning produced an invalid pose");
						}
					}
				}
				Require(!light.Sample(velocity, static_cast<float>(light.end), out).a, "light failed to hand off to locomotion");
			}
			count += static_cast<unsigned>(light.tracks.size());
		}
		for (const float hz : { 30.f, 60.f, 120.f, 144.f }) {
			for (unsigned rig : { 1u, 2u }) CheckCommittedCuts(motions, rig, 1.f / hz);
			MeleePlayback chain;
			OSF::Locomotion::API::MeleePoses poses;
			const auto generation = poses.Generation();
			using PoseClock = OSF::Locomotion::API::MeleePoses::Clock;
			const auto now = PoseClock::time_point{};
			OSFMeleePoseV1 sample{};
			unsigned last = 0;
			for (int lead : { 11, 12, 13 }) {
				const auto first = chain.Update(&motions, 1, 77, lead, 0, 1.f/hz);
				poses.Publish(generation, first.ContactPose(77), first.entering, now);
				Require(poses.Read(sample, now) && sample.weapon == 77 && sample.sequence && sample.sequence != last &&
					sample.frame < sample.hitFrame && sample.lead == static_cast<unsigned>(lead), "missing pre-event pose");
				last = sample.sequence;
				Require(first.entering && first.freeLight && first.previous == motions.Directional(lead-1),
					"combo entry lost the last cut");
				const auto* light = motions.Directional(lead);
				const auto entry = motions.LightEntry(lead, first.previous);
				const auto strike = light->Sample({ 0.f, 3.83f }, first.frame, out, first.previous, first.previousFrame, entry);
				Require(strike.a && (lead == 11 || strike.weight == 1.f), "locomotion leaked through a combo transition");
				const auto hit = chain.Update(&motions, 1, 77, lead - 10, 0, 1.f/hz);
				poses.Publish(generation, hit.ContactPose(77), hit.entering, now);
				Require(poses.Read(sample, now) && sample.sequence == last && sample.frame == sample.hitFrame,
					"native event rearmed the attack");
				Require(!poses.Read(sample, now + std::chrono::milliseconds{ 151 }), "stale pose remained armed");
				Require(hit.freeLight && hit.frame == hit.clip->hit, "missed directional contact");
				if (light->secondHit) {
					// A second native hit uses the same tail. It must not
					// restart the clip, re-aim the cut or generate a stride.
					float frame = hit.frame;
					while (frame < light->secondHit) {
						const auto next = chain.Update(&motions, 1, 77, lead - 10, 0, 1.f/hz);
						Require(next.clip == hit.clip && !next.entering && next.frame > frame &&
							next.forwardMps == 0 && next.rightMps == 0, "second hit restarted the cut");
						frame = next.frame;
					}
				}
				for (const bool guard : { true, false }) {
					MeleePlayback cancel;
					(void)cancel.Update(&motions, 1, 77, lead, 0, 1.f/hz);
					Require(!cancel.Update(&motions, 1, 77, lead, guard ? 0 : 1, 1.f/hz, guard).clip &&
						!cancel.Update(&motions, 1, 77, lead-10, 0, 1.f/hz).clip, "cancelled strike re-entered");
				}
			}
			poses.Publish(generation, {}, false, now);
			Require(!poses.Read(sample, now), "cancelled pose remained armed");
			poses.Reset();
			poses.Publish(generation, sample, true, now);
			Require(!poses.Read(sample, now), "retired compose republished a cut");
		}
		if (motions.lights[2].chainEntry == DirectionalLight::Entry::kChainSpin) {
			CheckSingleTiming(motions);
		} else {
			CheckLightHeader(motions, path, scratch);
			CheckTimedHandoffs(motions);
			CheckSpinSteering(motions);
			CheckDodgeRelease();
		}
		CheckGuard(motions);
		if (motions.faceTravel) CheckLightReleases(motions);
		std::cout << count << " full-body lights, contacts, steering, chain, cancels and exits matched at 30, 60, 120 and 144 Hz\n";
	}

	void CheckSingleTiming(const MeleeMotions& motions)
	{
		StepFrame out{};
		// The manual sprint slashes had 22–23 wind-up ticks at 60 Hz.
		// They must already show contact when the graph dispatches the hit.
		for (const int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.f / hz;
			for (const int ticks : { 22, 23 }) {
				MeleePlayback sprint;
				MeleeSample previous{};
				float distance = 0.f;
				float start = 0.f;
				for (int k = 0; k < std::lround(ticks * hz / 60.f); ++k) {
					const auto pose = sprint.Update(&motions, 1, 77, 17, 1, dt);
					Require(pose.clip && pose.rate == 1.25f && !pose.freeLight, "wrong sprint attack clock");
					if (!k) start = pose.clip->Root(pose.frame, 1);
					else Require(pose.frame - previous.frame <= 37.51f * dt, "sprint skipped a wind-up frame");
					distance += pose.forwardMps * dt;
					previous = pose;
				}
				const auto hit = sprint.Update(&motions, 1, 77, 7, 1, dt);
				Require(hit.clip && hit.frame == 15 && hit.frame == previous.frame && hit.clip->free == 32,
					"sprint snapped into contact");
				distance += hit.forwardMps * dt;
				for (int tick = 1; tick <= hz; ++tick) {
					const auto pose = sprint.Update(&motions, 1, 77, 7, 0, dt);
					if (!pose.clip) {
						Require(tick == static_cast<int>(std::ceil(17.f * hz / 37.5f)), "sprint released at the block unlock");
						break;
					}
					distance += pose.forwardMps * dt;
				}
				Require(!sprint.Update(&motions, 1, 77, 7, 0, dt).clip &&
					std::abs(start + distance - hit.clip->Root(32.f, 1)) < .0001f, "sprint lost recovery travel");
			}
		}
		// At 60 Hz a delayed B used to replace 74% of the visible pose
		// on its first tick, even if A was nearly back in locomotion.
		for (const float hz : { 30.f, 60.f, 120.f, 144.f }) {
			const Math::Vec2 velocity{ -3.5f, 0.f };
			const auto& a = motions.lights[0];
			const auto& b = motions.lights[1];
			MeleePlayback chain;
			(void)chain.Update(&motions, 1, 77, 11, 0, 1.f/hz);
			(void)chain.Update(&motions, 1, 77, 1, 0, 1.f/hz);
			for (int tick = 0; tick < 100; ++tick) {
				if (chain.Update(&motions, 1, 77, 0, 0, 1.f/hz).frame >= 28.f) break;
			}
			const auto first = chain.Update(&motions, 1, 77, 12, 0, 1.f/hz);
			Require(first.previous == &a, "late B lost A's release");
			StepFrame outgoing{};
			const auto from = a.Sample(velocity, first.previousFrame, outgoing);
			const auto into = b.Sample(velocity, first.frame, out, first.previous, first.previousFrame);
			const float limit = hz == 30.f ? .20f : .06f;
			Require(from.weight > 0.f && from.weight <= .501f && into.weight > from.weight &&
				into.weight <= from.weight + (1.f - from.weight) * limit, "late B snapped out of recovery");
			Require(b.Sample(velocity, first.frame, out).weight <= limit, "B snapped from free movement");
			Require(b.Sample(velocity, 5.f, out).weight == 1.f, "B entry changed the left foot plant");
			const auto hit = chain.Update(&motions, 1, 77, 2, 0, 1.f/hz);
			Require(hit.frame == 7.f && b.Sample(velocity, hit.frame, out, hit.previous, hit.previousFrame).weight == 1.f,
				"B entry changed contact");
		}
		for (float previous : { 10.f, 12.f, 12.5f, 15.f, 18.f }) {
			float phase = DirectionalLight::SpinPhase(1.5f, previous);
			Require(phase == std::clamp(previous - 12.f, 0.f, 3.f), "spin skipped the outgoing stride");
			for (int tick = 1; tick <= 38; ++tick) {
				const float frame = 1.5f + .25f * tick;
				const float next = DirectionalLight::SpinPhase(frame, previous);
				Require(next > phase && next - phase <= .32f, "spin reversed or jumped");
				phase = next;
			}
			Require(phase == 11.f, "spin shifted the strike clock");
			const auto velocity = Math::Vec2{ 0.f, 3.83f };
			StepFrame expected{};
			const auto& c = motions.lights[2];
			(void)c.Sample(velocity, 11.f, expected);
			const auto strike = c.Sample(velocity, 11.f, out, &motions.lights[1], previous, motions.LightEntry(13, &motions.lights[1]));
			Require(strike.weight == 1.f && out.com[0] == expected.com[0] && out.contact[1] == expected.contact[1],
				"rephasing the spin changed the hit stance");
		}
		Require(motions.guard.frames.size() == 21, "missing guard transition");
		if (motions.faceTravel) {
			const auto& a = motions.lights[0];
			const auto& b = motions.lights[1];
			const auto& c = motions.lights[2];
			// In free play a direct A-to-C cut after A19 replaced 74% of the
			// torso in a tick. Also catch a shortest-arc flip later in the mix.
			for (const float hz : { 30.f, 60.f, 120.f, 144.f }) {
				const float step = 30.f / hz;
				const auto direct = motions.LightEntry(13, &a);
				for (const auto& track : c.tracks) {
					const auto& root = track.frames.back().root;
					const Math::Vec2 velocity{ root[0] * 30.f / c.end, root[1] * 30.f / c.end };
					const float first = MeleePlayback::kLeadFrame + step;
					const auto entry = c.Sample(velocity, first, out, nullptr, 0.f, motions.LightEntry(13, nullptr));
					Require(entry.weight <= .16f, "direct spin from gait skipped its blend");
					for (const float last : { 17.f, 19.f, 20.f, 23.f }) {
						StepFrame prior{};
						(void)a.Sample(velocity, last, prior);
						for (float frame = first; frame <= 11.f; frame += step) {
							const auto pose = c.Sample(velocity, frame, out, &a, last, direct);
							Require(pose.weight == 1.f, "direct spin dropped the outgoing pose");
							for (unsigned j : { 1u, 2u, 3u }) {
								float dot = 0.f;
								for (unsigned k = 0; k < 4; ++k) dot += prior.rotations[j][k] * out.rotations[j][k];
								Require(std::abs(dot) > std::cos(45.f * Math::kPi / 180.f * step),
									"direct spin turned more than 45 degrees per 60 Hz tick");
							}
							prior = out;
						}
						const auto hit = c.Sample(velocity, 11.f, out, &a, last, direct);
						Require(hit.weight == 1.f && DirectionalLight::DirectSpinPhase(11.f) == 11.f,
							"direct spin delayed contact");
					}
				}
			}
			for (const float hz : { 30.f, 60.f, 144.f }) {
				for (const float last : { 17.f, 18.f, 22.f }) {
					const auto velocity = Math::Vec2{ 0.f, 3.83f };
					const float first = MeleePlayback::kLeadFrame + 30.f / hz;
					StepFrame from{}, to{};
					const auto outgoing = b.Sample(velocity, last, from);
					(void)c.Sample(velocity, DirectionalLight::SpinPhase(first, last), to);
					const auto handoff = c.Sample(velocity, first, out, &b, last, motions.LightEntry(13, &b));
					const float weight = Math::Smoothstep(0.f, 3.f, 30.f / hz);
					const float total = std::lerp(outgoing.weight, 1.f, weight);
					Require(std::abs(handoff.weight - total) < .0001f, "delayed spin dropped the outgoing gait");
					for (unsigned axis = 0; axis < 3; ++axis) {
						const float expected = std::lerp(from.com[axis], to.com[axis], weight / total);
						Require(std::abs(out.com[axis] - expected) < .0001f, "delayed spin jumped into C");
					}
				}
			}
		}
	}

	void CheckGuard(const MeleeMotions& motions)
	{
		std::array<int, kDrivenLocomotionBones.size()> indices{};
		std::vector<Math::PoseJoint> pose(indices.size());
		for (unsigned i = 0; i < indices.size(); ++i) {
			indices[i] = static_cast<int>(i);
			pose[i].rot[3] = 1.f;
		}
		LightGuardBlend guard;
		const auto update = [&](unsigned weapon, bool light, bool block) {
			return guard.Update(weapon, light, block, 1.f/60.f, pose, indices, {}, {});
		};
		Require(!update(1, false, true) && !update(1, true, false), "ordinary block armed an attack release");
		pose[0].pos[2] = .9f;
		Require(update(1, false, true), "guard failed to capture light");
		pose[0].pos[2] = 0.f;
		guard.Apply(motions.guard, pose, indices, 0, {}, {});
		const auto step = [](bool early, float phase) {
			return LightGuardBlend::GuardStep({ .2f, 0.f, .12f }, { 0.f, 0.f, .12f }, { .4f, 0.f, .12f }, phase, early);
		};
		Require(step(true, .5f).x > step(false, .5f).x && step(false, .5f).z > .19f &&
			step(true, .9f).z == .12f && step(false, .1f).z == .12f, "guard feet did not step in turn");
		Require(pose[0].pos[2] > .8f && pose[0].pos[2] < .9f, "guard dropped the outgoing hips");
		for (int i = 0; i < 20; ++i) {
			if (update(1, false, true)) guard.Apply(motions.guard, pose, indices, 0, {}, {});
		}
		Require(!update(1, false, true), "guard bridge failed to yield");
		Require(!update(1, true, false) && !update(2, false, true), "guard crossed a weapon change");
		Require(!update(2, true, false) && update(2, false, true) && !update(2, true, false), "guard blocked next swing");
	}

	void CheckTransitions(const fs::path& path, bool supplied)
	{
		if (!supplied) {
			std::ofstream out(path, std::ios::binary);
			const auto write = [&](const auto& value) { out.write(reinterpret_cast<const char*>(&value), sizeof(value)); };
			out.write("OSFT", 4);
			write(1u);
			write(static_cast<unsigned>(kDrivenLocomotionBones.size()));
			write(StepTracks::kCount);
			for (const auto bone : kDrivenLocomotionBones) {
				char name[32]{};
				std::memcpy(name, bone.data(), bone.size());
				write(name);
			}
			StepFrame frame{};
			for (auto& q : frame.rotations) q[3] = 1.f;
			for (unsigned i = 0; i < StepTracks::kStates; ++i) {
				for (unsigned j = 0; j < StepTracks::kStates; ++j) {
					if (i == j) continue;
					for (unsigned foot : {0u, 1u}) {
						for (auto value : {i, j, foot, 10u}) write(value);
						write(.25f);
						write(.2f);
						write(foot ? .4f : -.4f);
						write(0.f);
						for (unsigned k = 0; k < 10; ++k) {
							frame.root[1] = k * .07f;
							write(frame);
						}
					}
				}
			}
		}
		StepTracks tracks;
		Require(tracks.Load(path), "invalid step tracks");
		const auto input = [&](unsigned state, unsigned foot, float dt) {
			const int direction = state < 17 ? (static_cast<int>(state) - 1) % 8 : state == 19 ? -1 : state - 17;
			return StepPlayer::Input{ .tracks = &tracks, .weapon = 1,
				.stick = Math::Ahead(direction * std::numbers::pi_v<float> / 4.f), .moving = state != 0,
				.walk = state <= 8, .sprint = state >= 17, .dt = dt, .speed = 7.f,
				.leftZ = foot ? .24f : .115f, .rightZ = foot ? .115f : .24f };
		};
		for (const float dt : {1.f / 30, 1.f / 60, 1.f / 144}) {
			for (unsigned i = 0; i < StepTracks::kStates; ++i) {
				for (unsigned j = 0; j < StepTracks::kStates; ++j) {
					if (i == j) continue;
					for (unsigned foot : {0u, 1u}) {
						StepPlayer player;
						(void)player.Update(input(i, foot, dt));
						const auto& track = tracks.clips[StepTracks::Index(i, j, foot != 0)];
						const auto& clip = track.frames;
						Math::Vec2 distance{};
						for (int k = 0; k <= 150; ++k) {
							const auto step = player.Update(input(j, foot, dt));
							if (!k) Require(step.entering && step.a == clip.data(), "wrong foot or direction");
							if (!step.a) break;
							if (step.settling) {
								Require(!j && step.a == &clip.back() && step.velocity.Length() == 0.f &&
									!step.LoopTime(step.destination, .7f, 1.f), "idle settle drove travel or sought the loop");
							} else if (step.weight == 1.f) {
								const auto time = step.LoopTime(StepTracks::kSlots[j], .7f, 1.1f);
								// A loop landing at zero can round to just below its duration.
								Require(time && std::abs(std::remainder(*time + 1.1f * step.remainingSec -
									track.landingPhase * .7f, .7f)) < 1e-5f, "lost receiving foot phase");
								Require(!step.LoopTime(StepTracks::kSlots[i], .7f, 1.f), "retimed unrelated loop");
							}
							distance = distance + step.velocity * dt;
						}
						Require(std::abs(distance.x - clip.back().root[0]) < .0001f &&
							std::abs(distance.y - clip.back().root[1]) < .0001f, "lost or repeated travel");
					}
				}
			}
		}
		for (unsigned key = 0; key < tracks.extra.size(); ++key) {
			for (const auto& candidate : tracks.extra[key]) {
				for (const float dt : {1.f / 30, 1.f / 60, 1.f / 144}) {
					StepPlayer entry;
					(void)entry.Update(input(key / StepTracks::kStates, 0, dt));
					auto next = input(key % StepTracks::kStates, 0, dt);
					next.ankleSpan = Math::Vec2{candidate.ankleSpan[0], candidate.ankleSpan[1]};
					next.rightZ = next.leftZ + candidate.ankleSpan[2];
					next.midpoint = std::to_array(candidate.midpoint);
					Math::Vec2 distance{};
					bool landed = false;
					for (int k = 0; k <= 150; ++k) {
						const auto step = entry.Update(next);
						if (!k) Require(step.entering && step.a == candidate.frames.data(), "missed stride phase");
						if (!step.a) break;
						if (step.settling) {
							Require(step.a == &candidate.frames.back() && step.velocity.Length() == 0.f &&
								!step.LoopTime(step.destination, .7f, 1.f), "replayed a stop during idle handoff");
							if (!landed) Require(step.weight == 1.f, "missed the final plant");
							landed = true;
						} else {
							Require(step.weight == 1.f && step.matchedBrake, "another stride overrode a matched brake");
						}
						distance = distance + step.velocity * dt;
					}
					Require(landed == !next.moving, "wrong idle handoff");
					Require(!entry.Update(next).a, "replayed a completed brake");
					const auto& end = candidate.frames.back();
					Require(std::abs(distance.x - end.root[0]) < .0001f &&
						std::abs(distance.y - end.root[1]) < .0001f, "stride phase lost travel");
				}
			}
		}
		// A controller losing 6% of a decelerating stride should finish
		// within 1 cm. Turn the camera east to exercise the world axis.
		for (int hz : { 30, 60, 144 }) {
			const float dt = 1.f / hz;
			BrakeTravel brake;
			Math::Vec2 capsule{};
			float target = 0.f;
			for (int tick = 0; tick < hz / 4; ++tick) {
				const float speed = 5.5f * (1.f - 4.f * tick * dt);
				const auto drive = brake.Drive({ 0.f, speed }, capsule, std::numbers::pi_v<float> / 2, dt);
				Require(drive.x == 0.f && drive.y <= 1.201f * speed, "unbounded stride correction");
				target += speed * dt;
				capsule.x += drive.y * dt * .94f;
			}
			Require(std::abs(target - capsule.x) < .01f, "controller shortened a brake");
			Require(brake.Drive({}, capsule, 0.f, dt).Length() == 0.f, "moved after stop");
		}
		{
			BrakeTravel brake;
			const auto pace = [&](Math::Vec2 capsule) {
				return brake.Drive({ 0.f, 4.f }, capsule, 0.f, .02f).y;
			};
			Require(pace({}) == 4.f && pace({ 0.f, .07f }) > 4.f, "missed short interval");
			Require(pace({ 0.f, .07f }) == 4.f, "repaid a wall");
			Require(pace({ .06f, .13f }) == 4.f, "repaid a deflection");
			Require(pace({ 2.f, 5.f }) == 4.f, "retained a teleport");
			// The controller alternates 3 and 5 cm intervals at a
			// constant 4 cm request. Reject the alternating component.
			BrakeTravel alternating;
			for (int i = 0; i < 8; ++i) {
				const float at = .04f * i - (i % 2 ? .01f : 0.f);
				const float speed = alternating.Drive({ 0.f, 2.f }, { 0.f, at }, 0.f, .02f).y;
				if (i) Require(std::abs(speed - 2.2f) < .001f, "amplified alternating travel");
			}
		}
		// A 100 ms tap never reached a running stride. Releasing should
		// target ready and keep the scaled braking delta, even on a re-tap.
		for (const int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.f / hz;
			StepPlayer taps;
			StepHandoff handoff;
			LightTravel travel;
			std::array<int, kDrivenLocomotionBones.size()> joints;
			joints.fill(-1);
			joints[0] = 0;
			std::vector<Math::PoseJoint> pose(1);
			float left = 0.f, right = 0.f;
			(void)taps.Update(input(0, 0, dt));
			for (const auto state : { 11u, 15u, 3u, 7u }) {
				for (int k = 0; k < hz / 10; ++k) {
					const auto launch = taps.Update(input(state, 0, dt));
					Require(launch.a != nullptr, "short launch disappeared");
					if (!k) Require(launch.entering, "ignored re-tap");
					handoff.Apply(launch, dt, pose, joints, 0, left, right);
				}
				auto release = input(0, 0, dt);
				release.speed = .3f;
				const auto brake = taps.Update(release);
				Require(brake.a && brake.a == brake.b && brake.entering && brake.velocity.Length() < .301f,
					"tap entered a full running stop");
				const float before = pose[0].pos[2];
				pose[0].pos[2] += .2f; // A different gait beneath the overlay.
				handoff.Apply(brake, dt, pose, joints, 0, left, right);
				Require(std::abs(pose[0].pos[2] - before) < .03f, "interruption exposed hidden gait");
			}
			// The outgoing launch is still visible beneath the ready pose.
			// Advance a complete forward tap through the last plant and fade.
			for (int k = 0; k < hz / 10; ++k) (void)taps.Update(input(9, 0, dt));
			float held = 0.f, previousWeight = 1.f;
			bool faded = false;
			for (int k = 0; k < hz; ++k) {
				const auto stop = taps.Update(input(0, 0, dt));
				if (!stop.a) break;
				if (stop.settling) {
					Require(stop.weight <= previousWeight && stop.velocity.Length() == 0.f, "settle bounced or moved");
					previousWeight = stop.weight;
					if (stop.weight == 1.f) held += dt;
					else faded = true;
				} else if (k * dt >= .075f) {
					Require(stop.a == stop.b && stop.weight == 1.f, "short stop exposed the outgoing stride");
				}
			}
			Require(held >= .12f && faded && !taps.Update(input(0, 0, dt)).a, "ready plant did not settle into idle");
			StepPlayer restart;
			(void)restart.Update(input(9, 0, dt));
			for (int k = 0; k < hz; ++k) {
				if (restart.Update(input(0, 0, dt)).settling) break;
			}
			Require(restart.Update(input(9, 0, dt)).entering, "settle blocked a new launch");
			handoff.Reset();
			auto fresh = input(9, 1, dt);
			pose[0].pos[2] = .84f;
			handoff.Apply(taps.Update(fresh), dt, pose, joints, 0, left, right);
			Require(pose[0].pos[2] == .84f, "handoff survived reset");
			auto previous = travel.Update({ 3.5f, 0.f }, dt);
			for (int k = 0; k < hz / 4; ++k) {
				const auto next = travel.Update({ -3.5f, 0.f }, dt);
				Require((next - previous).Length() <= 38.01f * dt, "flipped light stride");
				previous = next;
			}
			Require(previous.x == -3.5f, "failed to reach reversed stride");
			travel.Reset();
			Require(travel.Update({ 3.5f, 0.f }, dt).x == 3.5f, "stale light velocity");
		}
		StepPlayer player;
		(void)player.Update(input(0, 0, .02f));
		Require(player.Update(input(9, 1, .02f)).entering && player.Update(input(13, 0, .02f)).entering,
			"reversal did not interrupt launch");
		Require(!player.Update({}).a && !player.Update(input(13, 0, .02f)).a, "replayed a yielded step");
		auto stop = input(0, 1, .02f);
		stop.speed = 0.f;
		Require(player.Update(stop).velocity.Length() == 0.f, "braked through an obstacle");
		if (!supplied) {
			StepPlayer crossing;
			(void)crossing.Update(input(9, 0, .02f));
			auto pivot = input(11, 0, .02f);
			pivot.ankleSpan = Math::Vec2{ .2f, .4f };
			Require(crossing.Update(pivot).a == tracks.clips[StepTracks::Index(9, 11, true)].frames.data(),
				"ignored crossing stance");
			std::ofstream(path, std::ios::app).put('x');
			Require(!tracks.Load(path), "trailing step data accepted");
			fs::resize_file(path, 32);
			Require(!tracks.Load(path), "truncated steps accepted");
		}
		std::cout << "760 combat transitions and " << tracks.phaseCount << " extra entry phases matched at 30, 60 and 144 Hz\n";
	}

	void CheckSkeletonCompatibility()
	{
		using namespace ozz::animation::offline;
		RawSkeleton raw;
		auto& root = raw.roots.emplace_back();
		root.name = "Root";
		root.children.resize(2);
		root.children[0].name = "A";
		root.children[1].name = "B";
		const auto reference = SkeletonBuilder{}(raw);
		const auto matching = SkeletonBuilder{}(raw);
		Require(reference && matching && SameSkeleton(*reference, *matching), "matching skeleton rejected");
		root.children[1].name = "b";
		const auto renamed = SkeletonBuilder{}(raw);
		Require(renamed && !SameSkeleton(*reference, *renamed), "different joint name accepted");
		root.children.resize(1);
		root.children[0].children.emplace_back().name = "B";
		const auto reparented = SkeletonBuilder{}(raw);
		Require(reparented && !SameSkeleton(*reference, *reparented), "different joint parent accepted");
	}

	void CheckBaseCatalog(const Matching::MotionDatabase& source, BankKind bank)
	{
		Matching::MotionDatabase candidate;
		candidate.clips = source.clips;
		std::string error;
		auto reject = [&] {
			error.clear();
			Require(!ValidateBaseBank(candidate, bank, error) && !error.empty(), "incorrect catalog accepted");
		};
		Require(ValidateBaseBank(candidate, bank, error), error);
		auto& clips = candidate.clips;
		std::swap(clips[0], clips[1]);
		reject();
		std::swap(clips[0], clips[1]);
		clips[0].isLoop = !clips[0].isLoop;
		reject();
		clips[0] = source.clips[0];
		clips[0].name = clips[1].name;
		reject();
		clips[0] = source.clips[0];
		clips[0].glbRelPath = clips[1].glbRelPath;
		reject();
		clips[0] = clips[1];
		reject();
		clips[0] = source.clips[0];
		clips.pop_back();
		reject();
	}

	ResolvedBank BindAndCheck(BankKind kind, Matching::MotionDatabase& db, ClipLibrary& clips)
	{
		const auto* frames = db.frames.data();
		const auto* search = db.soaTrajBlocks.data();
		const auto* poses = clips.animations.data();
		ResolvedBank result;
		result.BindBase(kind, std::move(db), std::move(clips));
		Require(result.Database().frames.data() == frames && result.Database().soaTrajBlocks.data() == search &&
			result.Clips().animations.data() == poses, "base binding rebuilt or copied the bank");
		const auto catalog = BaseCatalog(kind);
		const auto bindings = result.Bindings();
		Require(bindings.size() == catalog.size(), "incomplete slot table");
		for (std::size_t i = 0; i < catalog.size(); ++i) {
			Require(bindings[i].slot == catalog[i].slot && bindings[i].provider == "base" &&
				bindings[i].sourceIndex == i && result.FindSlot(bindings[i].slot) == i &&
				result.Database().clips[i].name == catalog[i].name, "ambiguous slot or changed index");
		}
		return result;
	}

	void Malformed(const fs::path& source, const fs::path& out, std::size_t offset, std::uint32_t value)
	{
		std::vector<std::byte> bytes(fs::file_size(source));
		std::ifstream(source, std::ios::binary).read(reinterpret_cast<char*>(bytes.data()), bytes.size());
		std::memcpy(bytes.data() + offset, &value, sizeof(value));
		const auto hash = FastHash64(bytes.data() + sizeof(std::uint64_t), bytes.size() - sizeof(std::uint64_t));
		std::memcpy(bytes.data(), &hash, sizeof(hash));
		std::ofstream(out, std::ios::binary).write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
	}

	void CheckEquipment()
	{
		using namespace PackEquipment;
		Require(FormID(0x6a, 0, 0, 0x456) == 0x6a000456 && FormID(0xfd, 4, 0, 0xfab1) == 0xfd04fab1 &&
			FormID(0xfe, 0, 0x134, 0xabc) == 0xfe134abc && !FormID(0xfe, 0, 1, 0x1000) &&
			!FormID(0xfd, 2, 0, 0x10000) && !FormID(0xff, 0, 0, 1), "incorrect local form resolution");
		TypeKeywords keys;
		Require(keys.Bind([](std::string_view file, std::uint32_t local) {
			return file == "starfield.esm" ? 0x01000000u | local : 0u;
		}), "missing category keywords");
		auto classify = [&](std::initializer_list<std::uint32_t> keywords) {
			return keys.Classify(keywords, [](auto id) { return id; }).type;
		};
		auto swings = [&](std::initializer_list<std::uint32_t> keywords) {
			return keys.Classify(keywords, [](auto id) { return id; }).swings;
		};
		Require(classify({ 0x0104a0a0, 0 }) == WeaponType::Pistol &&
			classify({ 0x0104a0a1, 0x011e325d }) == WeaponType::Rifle &&
			classify({ 0x01226455 }) == WeaponType::Rifle &&
			classify({ 0x01226454 }) == WeaponType::Shotgun &&
			classify({ 0x0104a0a3, 0x0103165e }) == WeaponType::Heavy &&
			classify({ 0x0104a0a4 }) == WeaponType::Melee && classify({ 0x0104a0a5 }) == WeaponType::Melee &&
			classify({ 0x0204a0a0 }) == WeaponType::Unknown && classify({}) == WeaponType::Unknown &&
			classify({ 0x0104a0a1, 0x0104a0a0 }) == WeaponType::Unknown, "base category keyword mismatch");
		Require(swings({ 0, 0x0104a0a4 }) && !swings({ 0x0104a0a5 }) &&
			!swings({ 0x0104a0a4, 0x0104a0a5 }) && !swings({ 0x0104a0a5, 0x0104a0a4 }) &&
			!swings({ 0x0104a0a0 }) && !swings({ 0x0104a0a1 }) && !swings({}),
			"only one-handed melee weapons swing with our arms");
		SampleCache cache;
		unsigned submissions = 0;
		std::uint32_t token = 0;
		auto post = [&](std::uint32_t next) { ++submissions; token = next; return true; };
		Require(cache.Poll(1, post).id == kUnknownWeapon && cache.Pending(token), "missing equipment request");
		const auto old = token;
		cache.Publish(token, { 73, { WeaponType::Melee, true } });
		const auto primary = cache.Poll(1.05, post);
		Require(primary.id == 73 && primary.category.type == WeaponType::Melee && primary.category.swings && submissions == 1,
			"equipment sample missed or polled per frame");
		Require(cache.Poll(1.2, post).id == 73 && cache.Pending(token) && old != token, "refresh failed");
		cache.Publish(old, { 62, { WeaponType::Pistol } });
		Require(cache.Poll(1.4, post).category.type == WeaponType::Melee && submissions == 2, "stale callback or overlapping poll");
		const auto pending = token;
		const auto expired = cache.Poll(1.8, post);
		Require(primary.CanSwingArms(true, true) && !primary.CanSwingArms(false, true) &&
			expired.id == kUnknownWeapon && !expired.CanSwingArms(true, true) && token != pending,
			"dropped equipment read retained melee arms");
		cache.Publish(pending, { 71 });
		Require(cache.Pending(token), "expired callback accepted");
		cache.Reset();
		cache.Publish(token, { 73, { WeaponType::Heavy } });
		const auto reset = cache.Poll(2, post);
		Require(reset.id == kUnknownWeapon && reset.category.type == WeaponType::Unknown, "equipment survived world reset");
		cache.Publish(token, { 0 });
		Require(cache.Poll(2.01, post).CanSwingArms(false, false), "unarmed pose unavailable");
		const auto rejected = cache.Poll(2.2, [](auto) { return false; });
		Require(rejected.id == kUnknownWeapon && !rejected.CanSwingArms(true, true), "failed queue retained unarmed pose");
		(void)cache.Poll(2.4, post);
		cache.Publish(token, { 71, { WeaponType::Rifle } });
		const auto rifle = cache.Poll(2.41, post);
		Require(rifle.id == 71 && !rifle.CanSwingArms(true, true), "rifle did not recover native arms");
		Require(!PackState::LowGravity(false, 1, false) && !PackState::LowGravity(true, 0.02f, false) &&
			!PackState::LowGravity(true, 0.16f, true) && !PackState::LowGravity(true, NAN, false) &&
			PackState::LowGravity(true, 0.16f, false) == true && PackState::LowGravity(true, 0.8f, false) == false,
			"unknown, zero or low gravity classification");
	}

	void CheckConditions(const ResolvedBank& base, const ResolvedBank& combat, const fs::path& dir)
	{
		CheckEquipment();
		Require(fs::create_directory(dir), "conditional folder unavailable");
		std::string error;
		const auto manifest = dir / "manifest.json";
		const auto walk = *base.FindSlot("walk.forward");
		const auto run = *base.FindSlot("run.forward");
		const auto strafe = *combat.FindSlot("combat.walk.forward");
		auto build = [&](const char* filename, const std::string& json, bool expected = true) {
			std::ofstream(manifest) << json;
			error.clear();
			Require(BuildAddon(manifest, "assets/gasp_holstered/holstered.mmdb", dir / filename, error) == expected,
				"unexpected condition compiler result: " + error);
		};
		AnimPacks packs;
		Require(BuildAddon("tools/pack/examples/suit-movement.json", "assets/gasp_combat/combat.mmdb",
			dir / "suit.ozzpack", error), error);
		auto report = packs.Load(dir, base, combat);
		Require(report.loaded.size() == 1 && report.warnings.empty() && packs.HasConditions() &&
			!packs.NeedsEquipment() && !packs.HasSexOverrides(), "unnecessary actor probes");
		PackState state{ Audience::Female, true, false, true };
		const auto suit = packs.Select(state);
		Require(suit.holstered && suit.holstered->Bindings()[walk].provider == "suitmovement" &&
			suit.holstered->Bindings()[run].provider == "suitmovement" && !suit.combat,
			"conditional sample did not load");
		state.weaponDrawn = true;
		Require(!packs.Select(state).holstered, "draw predicate ignored");
		state.weaponDrawn = false;
		state.lowGravity.reset();
		Require(!packs.Select(state).holstered, "unknown gravity treated as low");
		state.lowGravity = true;
		state.spacesuit = false;
		Require(!packs.Select(state).holstered, "suit predicate ignored");
		state.spacesuit = true;
		Require(packs.Select(state) == suit, "repeat state rebuilt bank");
		const auto invalid = dir / "invalid.ozzpack";
		const auto firstSet = sizeof(AddonHeader) + sizeof(std::uint32_t);
		Malformed(dir / "suit.ozzpack", invalid,
			firstSet + offsetof(AddonSetHeader, when) + offsetof(AddonConditions, lowGravity), 42);
		AnimPack rejected;
		Require(!rejected.Load(invalid, error), "bad condition with valid checksum accepted");
		fs::remove(invalid);

		for (const auto* bad : { "{}", R"({"spacesuit":0})", R"({"gravity":true})", R"({"weaponDrawn":null})",
			R"({"weaponType":"xyz"})", R"({"weaponType":"unknown"})", R"({"weaponType":42})",
			R"({"weaponType":"rifle","equippedWeapon":"none"})", R"({"equippedWeapon":"type:rifle"})",
			R"({"lowGravity":false,"lowGravity":true})", R"({"equippedWeapon":"01001234"})",
			R"({"equippedWeapon":"../Test.esm:1"})", R"({"equippedWeapon":"Test.esm:FFFFFFF"})",
			R"({"equippedWeapon":"Test.esm:000000"})", R"({"equippedWeapon":"Test.esm:12junk"})" }) {
			build("suit.ozzpack", std::string(R"({"id":"bad","sets":[{"when":)") + bad +
				R"(,"overrides":{"walk.forward":"M_Relaxed_Walk_Loop_F"}}]})", false);
		}
		for (int badVer : { 0, 2, 3, 4, 5 }) {
			build("suit.ozzpack", R"({"version":)" + std::to_string(badVer) +
				R"(,"id":"bad","sets":[{"overrides":{"walk.forward":"M_Relaxed_Walk_Loop_F"}}]})", false);
		}
		build("suit.ozzpack", R"({"id":"bad","overrides":{"walk.forward":"M_Relaxed_Walk_Loop_F"}})", false);
		build("suit.ozzpack", R"({"id":"low_g_suit","priority":10,"sets":[
			{"when":{"spacesuit":true,"lowGravity":true,"weaponDrawn":false},
			"overrides":{"walk.forward":"M_Relaxed_Walk_Slope_up_Loop_F"}}]})");
		build("base.ozzpack", R"({"version":1,"id":"common","priority":10,"default":{
			"walk.forward":"M_Relaxed_Walk_Loop_F","run.forward":"M_Relaxed_Run_Loop_F"}})");
		build("weak.ozzpack", R"({"id":"weak","priority":5,"sex":"female","sets":[
			{"when":{"lowGravity":true,"spacesuit":true},"overrides":{"run.forward":"M_Relaxed_Run_Loop_F"}}]})");
		build("normal.ozzpack", R"({"id":"normal","priority":10,"sex":"female","sets":[
			{"when":{"lowGravity":false,"spacesuit":false},"overrides":{"run.forward":"M_Relaxed_Run_Slope_down_Loop_F"}}]})");
		build("any.ozzpack", R"({"id":"any","sets":[{"when":{"equippedWeapon":"any"},
			"overrides":{"combat.walk.forward":"M_Relaxed_Walk_Loop_F"}}]})");
		build("none.ozzpack", R"({"id":"empty","unarmed":{"combat.walk.forward":"M_Relaxed_Walk_Loop_F"}})");
		build("exact.ozzpack", R"({"id":"specific","sets":[{"when":{"equippedWeapon":"Test.ESM:001234"},
			"overrides":{"combat.walk.forward":"M_Relaxed_Walk_Slope_up_Loop_F"}}]})");
		build("combo.ozzpack", R"({"id":"combo","sex":"male","sets":[
			{"when":{"weaponDrawn":true,"equippedWeapon":"Test.esm:1234","spacesuit":true},
			"overrides":{"combat.walk.forward":"M_Relaxed_Walk_Loop_F"}}]})");
		report = packs.Load(dir, base, combat);
		Require(report.loaded.size() == 6 && report.warnings.size() == 2, "unavailable files should skip exact matches");
		report = packs.Load(dir, base, combat, [](std::string_view file, std::uint32_t local) {
			return file == "test.esm" && local == 0x1234 ? 0x47001234u : 0u;
		});
		Require(report.loaded.size() == 8 && report.warnings.empty() && packs.NeedsEquipment() && packs.HasSexOverrides(),
			"conditional mix failed to resolve");
		Require(packs.Select(state).holstered->Bindings()[walk].provider == "low_g_suit" &&
			packs.Select(state).holstered->Bindings()[run].provider == "common" && !packs.Select(state).combat,
			"unconditional fallback, condition priority or unknown equipment failed");
		state.spacesuit = false;
		state.lowGravity.reset();
		Require(packs.Select(state).holstered->Bindings()[run].provider == "common", "unknown matched false");
		state.lowGravity = false;
		Require(packs.Select(state).holstered->Bindings()[run].provider == "normal", "negative condition failed");
		state.player = Audience::Male;
		Require(packs.Select(state).holstered->Bindings()[run].provider == "common", "sex override leaked");
		auto check = [&](std::uint32_t id, std::string_view wanted) {
			state.weapon = id;
			const auto* bank = packs.Select(state).combat;
			Require(bank && bank->Bindings()[strafe].provider == wanted, "wrong primary equipment provider");
		};
		check(0, "empty");
		check(0x01001234, "any");
		check(0x47001234, "specific");
		state.spacesuit = true;
		check(0x47001234, "specific");
		state.weaponDrawn = true;
		check(0x47001234, "combo");
		state.player = Audience::Female;
		check(0x47001234, "specific");
		state.weapon = kUnknownWeapon;
		Require(!packs.Select(state).combat, "lost equipment signal kept previous override");
		Require(BuildAddon("tools/pack/examples/pistol-walk.json", "assets/gasp_holstered/holstered.mmdb",
			dir / "pistol.ozzpack", error), error);
		for (const std::string name : { "rifle", "melee", "shotgun", "heavy" }) {
			build((name + ".ozzpack").c_str(), R"({"id":"class_)" + name +
				R"(","sets":[{"when":{"weaponType":")" + name + R"("},"overrides":{
				"combat.walk.forward":"M_Relaxed_Walk_Loop_F","combat.run.forward":"M_Relaxed_Run_Loop_F"}}]})");
		}
		report = packs.Load(dir, base, combat, [](std::string_view, std::uint32_t) { return 0x47001234u; });
		Require(report.warnings.empty() && packs.NeedsEquipment(), "type packs failed");
		state = { Audience::Female, false, true, false };
		state.weaponType = WeaponType::Pistol;
		check(0x01001234, "demo_pistol_walk");
		const auto pistol = packs.Select(state);
		check(0x02000001, "demo_pistol_walk");
		Require(packs.Select(state) == pistol, "same type triggered a redundant transition");
		state.weaponDrawn = false;
		check(0x02000001, "any");
		state.weaponType = WeaponType::Melee;
		check(0x02000001, "class_melee");
		state.weaponType = WeaponType::Shotgun;
		check(0x02000001, "class_shotgun");
		state.weaponType = WeaponType::Heavy;
		check(0x02000001, "class_heavy");
		state.weaponType = WeaponType::Rifle;
		check(0x02000001, "class_rifle");
		check(0x47001234, "specific");
		Require(packs.Select(state).combat->Bindings()[*combat.FindSlot("combat.run.forward")].provider == "class_rifle",
			"exact match suppressed category fallback on a different slot");
		check(0, "empty");
		state.weapon = kUnknownWeapon;
		Require(!packs.Select(state).combat, "category leaked through missing equipment");
		state.weaponType = WeaponType::Unknown;
		check(0x02000001, "any");
		check(0x47001234, "specific");
		std::cout << "Category packs: keyword mapping, transitions, ambiguous tags and per-slot priority matched\n";
		std::cout << "Conditional packs: suit, gravity, draw, equipment, fallback and reset matched\n";
	}

	// First person strafes with the combat clips and goes straight ahead with the holstered ones, in every state of the packs.
	void CheckFirstPerson(const ResolvedBank& base, const ResolvedBank& combat, const fs::path& dir)
	{
		struct Slots
		{
			std::size_t ahead, strafe;
		};
		std::vector<Slots> forward;
		for (std::string gait : { "walk", "run", "sprint", "crouch" })
			forward.push_back({ base.FindSlot(gait + ".forward").value(), combat.FindSlot("combat." + gait + ".forward").value() });
		const auto matches = [&](const AnimPacks::Selection& selected) {
			const auto& holstered = selected.holstered ? *selected.holstered : base;
			const auto& strafe = selected.combat ? *selected.combat : combat;
			const auto* bank = selected.firstPerson;
			Require(bank && bank->ForwardClips() && !holstered.ForwardClips() && !strafe.ForwardClips(), "no first-person bank");
			Require(bank->ForwardClips()->jog == holstered.ClipSpeeds().jog && bank->ForwardClips()->crouch == holstered.ClipSpeeds().crouch &&
				bank->ForwardClips()->walkStride == holstered.ClipSpeeds().walkStride &&
				bank->ClipSpeeds().jog == strafe.ClipSpeeds().jog, "first person lost the pace of its clips");
			auto expected = strafe.Clips().animations;
			for (const auto& [ahead, aside] : forward) expected[aside] = holstered.Clips().animations[ahead];
			Require(bank->Clips().animations == expected, "first person plays other clips than third person ahead or aside");
			const auto& db = bank->Database();
			for (std::size_t i = 0; i < db.clips.size(); ++i) {
				const auto& clip = db.clips[i];
				Require(static_cast<bool>(clip.frameCount) == clip.PlaysInFirstPerson() &&
					static_cast<bool>(db.FindPlayableClip(static_cast<std::int32_t>(i))) == clip.PlaysInFirstPerson(), "wrong frames left for " + clip.name);
				if (clip.frameCount)
					Require(std::abs(bank->Clips().animations[i]->duration() - clip.DurationSec()) < 0.0001f, "frames of another clip for " + clip.name);
			}
			Require(db.frames.size() * 4 < strafe.Database().frames.size(), "first person keeps clips that it never plays");
			return bank;
		};

		AnimPacks packs;
		Require(packs.Load(dir / "missing", base, combat).warnings.empty(), "missing folder reported");
		const auto* plain = matches(packs.Select({}));
		Require(packs.Select({ Audience::Female }).firstPerson == plain, "identical first-person bank built twice");

		Require(fs::create_directory(dir), "first-person folder unavailable");
		const auto manifest = dir / "manifest.json";
		std::string error;
		std::ofstream(manifest) << R"({"id":"osf_locomotion_female","female":{"walk.forward":"M_Relaxed_Walk_Slope_down_Loop_F"}})";
		Require(BuildAddon(manifest, "assets/gasp_holstered/holstered.mmdb", dir / "female.ozzpack", error), error);
		std::ofstream(manifest) << R"({"id":"moon","sets":[{"when":{"lowGravity":true},"overrides":{
			"run.forward":"M_Relaxed_Run_Slope_up_Loop_F","combat.run.forward":"M_Relaxed_Run_Loop_F",
			"combat.run.left":"M_Relaxed_Walk_Loop_F"}}]})";
		Require(BuildAddon(manifest, "assets/gasp_holstered/holstered.mmdb", dir / "moon.ozzpack", error), error);
		const auto report = packs.Load(dir, base, combat);
		Require(report.loaded.size() == 2 && report.warnings.empty(), "first-person packs rejected");
		for (auto sex : { Audience::Universal, Audience::Male, Audience::Female }) {
			for (bool drawn : { false, true }) {
				for (auto low : { std::optional<bool>{}, std::optional{ true }, std::optional{ false } }) {
					const auto selected = packs.Select({ .player = sex, .weaponDrawn = drawn, .lowGravity = low });
					const auto* bank = matches(selected);
					const bool moon = low && *low, female = sex == Audience::Female;
					Require(bank->Database().clips[forward[1].strafe].name == (moon ? "M_Relaxed_Run_Slope_up_Loop_F" : "M_Relaxed_Run_Loop_F") &&
						bank->Bindings()[forward[0].strafe].provider == (female ? "osf_locomotion_female" : "base.holstered") &&
						bank->ForwardClips()->walkStride == (female ? 0.90f : 1.0f) &&
						bank->ClipSpeeds().walkStride == 1.0f, "a pack did not reach first person");
				}
			}
		}
		std::cout << "First person: straight ahead and strafing clips matched in every state\n";
	}

	void CheckFullBodyMelee(const ResolvedBank& base, const ResolvedBank& combat, const fs::path& dir)
	{
		Require(fs::create_directory(dir), "melee pack folder unavailable");
		const auto manifest = dir / "manifest.json";
		auto build = [&](const char* filename, const char* rules) {
			std::ofstream(manifest) << rules;
			std::string error;
			Require(BuildAddon(manifest, "assets/gasp_holstered/holstered.mmdb", dir / filename, error), error);
		};
		build("style.ozzpack", R"({"id":"swings","sets":[{"when":{"weaponDrawn":true,"equippedWeapon":"Test.esm:1234"},
			"overrides":{"combat.idle.standing":"M_Relaxed_Stand_Idle_Loop","combat.walk.forward":"M_Relaxed_Walk_Loop_F",
			"combat.run.forward":"M_Relaxed_Run_Loop_F"}}]})");
		build("other.ozzpack", R"({"id":"other","priority":20,"spacesuit":{"combat.idle.standing":"M_Relaxed_Stand_Idle_Loop"}})");
		AnimPacks packs;
		auto reload = [&] {
			const auto report = packs.Load(dir, base, combat, [](std::string_view file, std::uint32_t local) {
				return file == "test.esm" && local == 0x1234 ? 0x47001234u : 0u;
			});
			Require(report.loaded.size() == 2 && report.warnings.empty(), "melee packs did not load");
		};
		PackState state{ Audience::Male, false, true, false, 0x47001234u, WeaponType::Melee };
		LocomotionGateInput in{
			.driverEnabled = true, .enableMotionMatching = true, .enableCombatLocomotion = true,
			.holsteredBankLoaded = true, .combatBankLoaded = true, .isThirdPerson = true, .weaponState = kWeaponDrawn
		};
		MeleeAttackWindow window;
		double now = 0.0;
		auto step = [&](bool attacking, int blockLock = 0, double dt = 0.25) {
			now += dt;
			const auto weapon = packs.Select(state).UsesNativeMelee(state, in.isThirdPerson) ? state.weapon : 0u;
			in.fullBodyActionHeld = window.Update(weapon, now, attacking, blockLock);
			const auto bank = EvaluateBankGate(in);
			const auto gate = EvaluateLocomotionGate(in, bank, {}, false, true);
			Require(gate.wantsActive == (bank.targetBankMode != BankMode::kNone) &&
				gate.realNativeOverride == in.fullBodyActionHeld, "grounded pose ownership disagrees with the bank");
			return bank.targetBankMode;
		};
		reload();
		Require(step(true) == BankMode::kCombatLowerBody, "unmarked pack changed attacks");
		const auto marker = dir / "style.fullbody";
		std::ofstream(marker).close();
		Require(step(true) == BankMode::kCombatLowerBody, "marker took effect before pack reload");
		reload();
		Require(step(false) == BankMode::kCombatLowerBody && step(true) == BankMode::kNone &&
			step(true) == BankMode::kNone && step(false) == BankMode::kCombatLowerBody,
			"lost native attack ownership through a chain or failed to resume footwork");
		Require(step(false, 2) == BankMode::kNone && step(false, 1) == BankMode::kNone &&
			step(false, 0, 0.117) == BankMode::kNone && step(false, 1) == BankMode::kNone &&
			step(false) == BankMode::kCombatLowerBody, "clip locks did not bridge the Genesis combo");
		Require(step(false, 1) == BankMode::kNone, "missed the start of the next swing");
		state.weapon = 1234;
		Require(step(false, 1, 0.01) == BankMode::kCombatLowerBody, "block lock leaked to an unmarked weapon");
		state.weapon = 0x47001234u;
		Require(step(false, 0, 0.01) == BankMode::kCombatLowerBody, "old swing survived reequipping");
		in.loweredWeapon360Active = true;
		Require(step(true) == BankMode::kNone && step(false) == BankMode::kWeaponLowered360LowerBody,
			"travel bank hid the combat idle or failed to recover");
		in.loweredWeapon360Active = false;
		state.spacesuit = true;
		Require(step(true) == BankMode::kCombatLowerBody, "winning walk overruled another pack's combat idle");
		state.spacesuit = false;
		state.weapon = 1234;
		Require(step(true) == BankMode::kCombatLowerBody, "old weapon kept control");
		state.weapon = 0x47001234u;
		state.weaponType = WeaponType::Rifle;
		Require(step(true) == BankMode::kCombatLowerBody, "shot treated as a swing");
		state.weaponType = WeaponType::Melee;
		in.isThirdPerson = false;
		in.isFirstPerson = in.firstPersonPose = true;
		Require(step(true) == BankMode::kHolsteredStrafeFullBody, "melee pack took the first-person pose");
		in.isThirdPerson = true;
		in.isFirstPerson = in.firstPersonPose = false;
		Require(step(true) == BankMode::kNone, "native attack lost after camera change");
		in.driverEnabled = false;
		Require(step(false) == BankMode::kNone, "attack recovery reactivated a disabled driver");
		in.driverEnabled = true;
		const auto track = dir / "style.melee";
		{
			std::ofstream out(track, std::ios::binary);
			const auto write = [&](const auto& value) { out.write(reinterpret_cast<const char*>(&value), sizeof(value)); };
			out.write("OSFM", 4);
			write(1u);
			write(static_cast<unsigned>(kDrivenLocomotionBones.size()));
			write(6u);
			for (const auto bone : kDrivenLocomotionBones) {
				char name[32]{};
				std::memcpy(name, bone.data(), bone.size());
				write(name);
			}
			for (unsigned lead : { 11u, 12u, 13u, 16u, 17u, 22u }) {
				for (unsigned field : { 1u, lead, 31u, 12u, 30u }) write(field);
				write(30.0f);
				MeleeFrame pose{};
				pose.gripRot[3] = 1.0f;
				for (auto& q : pose.rotations) q[3] = 1.0f;
				for (unsigned i = 0; i < 31; ++i) {
					pose.root[1] = (i > 12 ? 12 + 2 * (i - 12) : i) / 30.0f;
					write(pose);
				}
			}
		}
		reload();
		const auto* travel = packs.Select(state).combat;
		Require(travel && travel->CombatRunLoop(0, 1) == static_cast<int>(combat.FindSlot("combat.run.forward").value()) &&
			travel->CombatRunLoop(-1, -1) == -1 && travel->CombatRunLoop(0, 0) == -1 &&
			travel->CombatWalkLoop(0, 1) == static_cast<int>(combat.FindSlot("combat.walk.forward").value()) &&
			travel->CombatWalkLoop(1, 0) == -1 && travel->CombatWalkLoop(0, 0) == -1,
			"light exit forced a loop from a different provider or a stationary input");
		const auto* motions = packs.Select(state).melee;
		Require(motions && motions->Find(1, 11) && !motions->Find(2, 11), "clips not resolved per audience");
		Require(travel->CombatIdleLoop(motions->provider) == static_cast<int>(combat.FindSlot("combat.idle.standing").value()) &&
			travel->CombatIdleLoop("other") == -1, "stop lost its matching ready pose");
		state.spacesuit = true;
		Require(!packs.Select(state).melee, "losing provider drove movement");
		state.spacesuit = false;
		const auto plantStep = [](FootPositions from, FootPositions to, float dt) {
			MeleePlant plant;
			plant.Begin(from, to);
			float total = 0.0f;
			for (int tick = 0; tick < 60; ++tick) {
				MeleeSample step{};
				plant.Apply(step, dt);
				total += step.forwardMps * dt;
			}
			return total;
		};
		FootPositions from{ .left = { 0, 0, 0.2f }, .right = { 0, 0.35f, 0.12f } };
		FootPositions to{ .left = { 0, 0, 0.17f }, .right = { 0, 0.18f, 0.13f } };
		for (const float dt : { 1.0f / 30, 1.0f / 60, 1.0f / 144 }) {
			Require(std::abs(plantStep(from, to, dt) - 0.17f) < 0.0001f, "lost or doubled the planted step");
		}
		to.right.z = 0.18f;
		Require(plantStep(from, to, 0.016f) == 0, "drove an airborne foot");
		to.right.z = 0.12f;
		to.right.y = -0.42f;
		Require(plantStep(from, to, 0.016f) == 0, "accepted a mismatched stance");

		MeleePlayback playback;
		auto sample = [&](int code, int lock) { return playback.Update(motions, 1u, state.weapon, code, lock, 1.0f / 60); };
		Require(!sample(1, 1).clip && !sample(0, 2).clip, "guessed attack from tail or lock");
		const auto start = sample(11, 2);
		Require(start.entering && start.frame == 2 && std::abs(start.forwardMps - 1.0f) < 0.001f &&
			start.rightMps == 0, "pose and travel did not share the opening step");
		Require(sample(11, 1).frame == 2.5f && sample(1, 1).frame == 12 && sample(1, 0).frame == 12.5f,
			"failed to lock to contact or continue into recovery");
		Require(sample(12, 1).entering && !sample(0, 0).clip, "missed chained attack or cancellation");
		for (int tick = 0; tick < 20; ++tick) {
			const auto approach = sample(11, 1);
			Require(approach.clip && std::abs(approach.forwardMps - 1.0f) < 0.001f, "missed the step into contact");
		}
		const auto hold = sample(11, 1);
		Require(hold.frame == 12 && hold.forwardMps == 0, "moved while waiting on the hit marker");
		const auto recover = sample(1, 1);
		Require(recover.frame == 12 && std::abs(recover.forwardMps - 2.0f) < 0.001f,
			"recovery stride was a simulation tick late");
		Require(sample(11, 1).clip && sample(1, 1).clip, "attack did not restart");
		for (int i = 0; i < 35; ++i) Require(sample(0, 0).clip, "lost recovery before free movement");
		Require(!sample(0, 0).clip, "root still owned after free movement");
		{
			std::fstream file(track, std::ios::in | std::ios::out | std::ios::binary);
			file.seekp(4);
			file.put(2);
		}
		MeleeMotions layered;
		Require(layered.Load(track) && layered.freeformLights && !motions->freeformLights, "light policy leaked between packs");
		for (const float dt : { 1.f / 30, 1.f / 60, 1.f / 144 }) {
			MeleePlayback combo;
			const auto play = [&](int code, int lock = 0, bool guard = false) {
				return combo.Update(&layered, 1, state.weapon, code, lock, dt, guard);
			};
			Require(play(11).entering && !play(11, 1).clip && !play(11).clip, "dodge lock did not interrupt a stale lead");
			(void)play(0);
			for (int lead : { 11, 12, 13 }) {
				const auto open = play(lead);
				Require(open.freeLight && open.entering && open.rightMps == 0 && open.forwardMps == 0, "light took the root");
				Require(!play(lead, 0, true).clip && !play(lead).clip && !play(lead - 10).clip, "cancelled light restarted");
				Require(play(lead).entering && !play(0).clip, "cleared light windup persisted");
				Require(play(lead).entering, "light failed to chain");
				const auto hit = play(lead - 10);
				Require(hit.freeLight && hit.frame == 12 && hit.forwardMps == 0, "contact drove travel");
				std::array<int, kDrivenLocomotionBones.size()> joints{};
				for (std::size_t j = 0; j < joints.size(); ++j) joints[j] = static_cast<int>(j);
				std::vector<Math::PoseJoint> shown(joints.size());
				shown[0] = { { .3f, .2f, 1.0f }, { 0, 0, .6f, .8f } };
				for (const auto j : { 1, 11, 15, 22, 23, 40 }) shown[j].rot[2] = .5f;
				hit.LayerLight(shown, joints);
				for (const auto j : { 2, 3 }) {
					float actor[4];
					Math::QuatMul(shown[0].rot, shown[j].rot, actor);
					Require(std::abs(actor[2]) < .001f && actor[3] > .999f, "moving COM rotated the blade");
				}
				Require(shown[0].pos[0] == .3f && shown[0].rot[2] == .6f && shown[1].rot[2] == .5f &&
					shown[11].rot[2] == .5f && shown[15].rot[2] == .5f && shown[22].rot[2] == .5f &&
					shown[23].rot[2] == 0 && shown[40].rot[2] == 0, "incorrect moving light mask");
				Require(!play(lead - 10, 0, true).clip, "guard could not interrupt recovery");
			}
			for (int lead : { 16, 17, 22 }) {
				const auto heavy = play(lead, 1, true);
				Require(heavy.clip && !heavy.freeLight && heavy.forwardMps > 0 && play(lead, 1, true).clip,
					"power attack lost commitment");
			}
		}
		std::ofstream(track, std::ios::app).put('x');
		MeleeMotions malformed;
		Require(!malformed.Load(track), "accepted trailing melee data");
		fs::resize_file(track, 32);
		Require(!malformed.Load(track), "accepted truncated melee data");
		fs::remove(marker);
		reload();
		Require(!packs.Select(state).melee, "missing marker still selected attack tracks");
		Require(step(true) == BankMode::kCombatLowerBody, "removed marker survived reload");
	}

	void CheckMultipleSets(const ResolvedBank& base, const ResolvedBank& combat, const fs::path& dir)
	{
		Require(fs::create_directory(dir), "multi-set folder unavailable");
		const auto example = dir / "weapons.ozzpack";
		const auto manifest = dir / "manifest.json";
		const fs::path input = "assets/gasp_holstered/holstered.mmdb";
		std::string error;
		Require(BuildAddon("tools/pack/examples/weapon-sets.json", input, example, error), error);
		AnimPacks packs;
		auto report = packs.Load(dir, base, combat);
		Require(report.loaded.size() == 1 && report.loaded.front() == "demo_weapon_sets" &&
			report.warnings.empty(), "pack reported per set or not loaded");
		const auto walk = combat.FindSlot("combat.walk.forward").value();
		const auto run = combat.FindSlot("combat.run.forward").value();
		PackState state{ Audience::Male, false, true, false, 123 };
		const auto fallback = packs.Select(state);
		Require(!fallback.holstered && fallback.combat && fallback.combat->Bindings()[walk].provider == "base" &&
			fallback.combat->Bindings()[run].provider == "demo_weapon_sets", "shared set failed");
		auto select = [&](WeaponType type, std::string_view expected) {
			state.weaponType = type;
			const auto* result = packs.Select(state).combat;
			Require(result && result->Database().clips[walk].name == expected &&
				result->Bindings()[walk].provider == "demo_weapon_sets" &&
				result->Clips().animations[run] == fallback.combat->Clips().animations[run],
				"wrong set, stale clip index or missing shared run");
			return result;
		};
		const auto* pistol = select(WeaponType::Pistol, "M_Relaxed_Walk_Loop_F");
		const auto* rifle = select(WeaponType::Rifle, "M_Relaxed_Walk_Slope_up_Loop_F");
		const auto* melee = select(WeaponType::Melee, "M_Relaxed_Walk_Slope_down_Loop_F");
		Require(pistol->Clips().animations[walk] != rifle->Clips().animations[walk] &&
			melee->Clips().animations[walk] != rifle->Clips().animations[walk] &&
			select(WeaponType::Pistol, "M_Relaxed_Walk_Loop_F") == pistol, "set poses aliased or rebuilt");

		auto build = [&](const fs::path& path, const std::string& json, bool expected = true) {
			std::ofstream(manifest) << json;
			error.clear();
			const auto ok = BuildAddon(manifest, input, path, error);
			Require(ok == expected && (ok || !error.empty()), "unexpected multi-set compiler result: " + error);
		};
		for (const char* bad : {
			R"({"id":"bad","sets":[]})",
			R"({"id":"bad","sets":[{"overrides":{}}]})",
			R"({"id":"bad","sets":[{"overrides":{"walk.forward":"a","walk.forward":"M_Relaxed_Walk_Loop_F"}}]})",
			R"({"id":"bad","sets":[{"overrides":{"run.forward":"M_Relaxed_Run_Loop_F"}},
				{"when":{"weaponType":"bogus"},"overrides":{"walk.forward":"M_Relaxed_Walk_Loop_F"}}]})",
			R"({"id":"bad","sets":[{"overrides":{"walk.forward":"M_Relaxed_Walk_Loop_F"},"typo":1}]})" })
			build(example, bad, false);

		const auto mixed = dir / "mixed.ozzpack";
		build(mixed, R"({"version":1,"id":"layers","priority":20,"sex":"female","sets":[
			{"when":{"spacesuit":true},"overrides":{"combat.walk.forward":"M_Relaxed_Walk_Slope_down_Loop_F"}},
			{"when":{"weaponDrawn":true},"overrides":{"combat.walk.forward":"M_Relaxed_Walk_Loop_F"}},
			{"when":{"weaponType":"rifle","spacesuit":true},"overrides":{"combat.walk.forward":"M_Relaxed_Walk_Loop_F"}},
			{"sex":"male","priority":5,"when":{"weaponType":"pistol"},"overrides":{"combat.walk.forward":"M_Relaxed_Walk_Loop_F"}},
			{"sex":"universal","when":{"equippedWeapon":"Absent.esm:ab"},"overrides":{"walk.forward":"M_Relaxed_Walk_Loop_F"}}
		]})");
		AnimPack decoded;
		Require(decoded.Load(mixed, error) && decoded.sets.size() == 5 && decoded.slots.size() == 3 &&
			decoded.sets[1].indices == decoded.sets[2].indices, "repeated slot/clip was not shared");
		report = packs.Load(dir, base, combat);
		Require(report.loaded.size() == 2 && report.warnings.size() == 1 && packs.HasSexOverrides() &&
			!packs.Select(state).holstered && packs.Select(state).combat->Bindings()[walk].provider == "demo_weapon_sets",
			"unavailable plugin, per-set priority or sex inheritance failed");
		state.player = Audience::Female;
		state.spacesuit = true;
		const auto* first = packs.Select(state).combat;
		Require(first->Bindings()[walk].provider == "layers" &&
			first->Database().clips[walk].name == "M_Relaxed_Walk_Slope_down_Loop_F" &&
			first->Bindings()[run].provider == "demo_weapon_sets", "manifest order or cross-pack fallback failed");
		state.weaponType = WeaponType::Rifle;
		Require(packs.Select(state).combat->Database().clips[walk].name == "M_Relaxed_Walk_Loop_F",
			"more specific set did not win");

		const auto broken = dir / "invalid.ozzpack";
		Malformed(example, broken, sizeof(AddonHeader), kMaxAddonSets + 1);
		Require(!decoded.Load(broken, error), "invalid set count accepted");
		Malformed(example, broken, sizeof(AddonHeader) + sizeof(std::uint32_t) + sizeof(AddonSetHeader), UINT32_MAX);
		Require(!decoded.Load(broken, error), "invalid clip reference accepted");
		fs::copy_file(example, dir / "duplicate.ozzpack");
		report = packs.Load(dir, base, combat);
		Require(report.loaded.size() == 1 && report.loaded.front() == "layers" && report.warnings.size() == 3 &&
			packs.Select(state).combat->Bindings()[run].provider == "base", "duplicate pack leaked one of its sets");
		std::cout << "Multi-set packs: weapon sets, shared clips, ordering, partial fallback and invalid files matched\n";
	}

	void CheckShortcuts(const ResolvedBank& base, const ResolvedBank& combat, const fs::path& dir)
	{
		Require(fs::create_directory(dir), "shortcut folder unavailable");
		const auto path = dir / "simple.ozzpack";
		const auto manifest = dir / "manifest.json";
		const fs::path input = "assets/gasp_holstered/holstered.mmdb";
		std::string error;
		AnimPack decoded;
		auto build = [&](const std::string& json, bool expected = true) {
			std::ofstream(manifest) << json;
			error.clear();
			const auto ok = BuildAddon(manifest, input, path, error);
			Require(ok == expected && (ok || !error.empty()), "unexpected shorthand compiler result: " + error);
		};
		auto version = [&]() {
			AddonHeader header;
			std::ifstream file(path, std::ios::binary);
			Require(bool(file.read(reinterpret_cast<char*>(&header), sizeof(header))), "missing shorthand archive");
			Require(decoded.Load(path, error), error);
			return header.version;
		};
		Require(BuildAddon("tools/pack/examples/simple-female-walk.json", "assets/gasp_combat/combat.mmdb", path, error), error);
		Require(version() == 1 && decoded.id == "femalewalk" && decoded.sets.front().rule.audience == Audience::Female &&
			decoded.sets.front().rule.priority == 0, "single female shortcut or default priority failed");
		build(R"({"id":"Walk","priority":7,"rifle":{"combat.walk.forward":"M_Relaxed_Walk_Loop_F"}})");
		Require(version() == 1 && decoded.sets.front().weaponType == WeaponType::Rifle &&
			decoded.sets.front().rule.priority == 7, "single conditional shortcut failed");
		build(R"({"id":"Mixed","priority":3,"male":{"walk.forward":"M_Relaxed_Walk_Loop_F"},
			"lowGravity":{"walk.forward":"M_Relaxed_Walk_Loop_F"},"weaponDrawn":{"walk.forward":"M_Relaxed_Walk_Loop_F"},
			"holstered":{"walk.forward":"M_Relaxed_Walk_Loop_F"},"unarmed":{"walk.forward":"M_Relaxed_Walk_Loop_F"},
			"shotgun":{"walk.forward":"M_Relaxed_Walk_Loop_F"},"heavy":{"walk.forward":"M_Relaxed_Walk_Loop_F"},
			"sets":[{"when":{"sex":"female"},"priority":9,"overrides":{"walk.forward":"M_Relaxed_Walk_Loop_F"}}]})");
		Require(version() == 1 && decoded.sets.size() == 8 && decoded.slots.size() == 1 &&
			decoded.sets.front().rule.priority == 9 && decoded.sets.front().rule.audience == Audience::Female &&
			decoded.sets[1].rule.audience == Audience::Male && decoded.sets[1].rule.priority == 3 &&
			decoded.sets[2].weaponType == WeaponType::Shotgun && decoded.sets[3].weaponType == WeaponType::Heavy &&
			decoded.sets[4].rule.when.lowGravity == ConditionTest::Yes &&
			decoded.sets[5].rule.when.weaponDrawn == ConditionTest::Yes &&
			decoded.sets[6].rule.when.weaponDrawn == ConditionTest::No &&
			std::string_view(decoded.sets[7].rule.when.equippedWeapon) == "none", "shortcut or advanced rule mismatch");

		// Only our own female walk starts from a shorter step. Another author's keeps the step it was made with.
		for (const auto& [id, stride] : { std::pair{ "osf_locomotion_female", 0.90f }, std::pair{ "another_walk", 1.0f } }) {
			build(R"({"id":")" + std::string(id) + R"(","female":{"walk.forward":"M_Relaxed_Walk_Loop_F"}})");
			Require(decoded.Load(path, error), error);
			ResolvedBank bank;
			Require(base.ApplyOverrides(std::array{ decoded.Item(0) }, bank, error) &&
				bank.ClipSpeeds().walkStride == stride && base.ClipSpeeds().walkStride == 1.0f,
				"unexpected walking stride for " + std::string(id));
		}

		Require(BuildAddon("tools/pack/examples/simple-movement.json", input, path, error), error);
		for (const char* bad : {
			R"({"id":"bad"})", R"({"id":"bad","sets":{}})", R"({"id":"bad","female":{}})",
			R"({"id":"bad","pistols":{"walk.forward":"M_Relaxed_Walk_Loop_F"}})",
			R"({"id":"bad","female":{"walk.forward":"M_Relaxed_Walk_Loop_F","walk.forward":"M_Relaxed_Walk_Loop_F"}})",
			R"({"id":"bad","sets":[{"sex":"female","when":{"sex":"male"},"overrides":{"walk.forward":"M_Relaxed_Walk_Loop_F"}}]})",
			R"({"id":"bad","sets":[{"when":{"sex":"other"},"overrides":{"walk.forward":"M_Relaxed_Walk_Loop_F"}}]})" })
			build(bad, false);

		AnimPacks packs;
		const auto report = packs.Load(dir, base, combat);
		Require(report.loaded == std::vector<std::string>{ "mymovementpack" } && report.warnings.empty(),
			"failed edits replaced the working shorthand pack");
		const auto walk = *base.FindSlot("walk.forward");
		const auto run = *base.FindSlot("run.forward");
		const auto strafe = *combat.FindSlot("combat.walk.forward");
		PackState state{ Audience::Female, false, true, false, 123, WeaponType::Pistol };
		const auto regular = packs.Select(state);
		Require(regular.holstered && regular.combat &&
			regular.holstered->Database().clips[walk].name == "M_Relaxed_Walk_Slope_down_Loop_F" &&
			regular.holstered->Database().clips[run].name == "M_Relaxed_Run_Loop_F" &&
			regular.combat->Database().clips[strafe].name == "M_Relaxed_Walk_Loop_F", "shorthand fallback failed");
		state.spacesuit = true;
		const auto suited = packs.Select(state);
		Require(suited.holstered->Database().clips[run].name == "M_Relaxed_Run_Slope_up_Loop_F" &&
			suited.combat->Database().clips[strafe].name == "M_Relaxed_Walk_Slope_down_Loop_F",
			"advanced combination did not override the shortcut");
		state.player = Audience::Male;
		Require(packs.Select(state).combat == regular.combat, "when.sex leaked to male player");
		std::cout << "Simple manifests: shortcuts, format selection, advanced sets and fallback matched\n";
	}

	using Json = nlohmann::json;

	// Turn a built-in clip back into what an author would export: the same poses
	// with their original travel on Root, optionally in a Y-up scene.
	void WriteSourceClip(const Matching::MotionDatabase& db, const char* clipName, const fs::path& output, bool yUp = false,
		const std::function<void(Json&)>& change = {})
	{
		const auto clip = std::ranges::find(db.clips, clipName, &Matching::ClipEntry::name);
		Require(clip != db.clips.end(), "missing fixture clip");
		const fs::path path = db.rootDir / clip->glbRelPath;
		std::vector<char> bytes(fs::file_size(path));
		std::ifstream(path, std::ios::binary).read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
		std::uint32_t size = 0;
		std::memcpy(&size, bytes.data() + 12, 4);
		auto gltf = Json::parse(bytes.begin() + 20, bytes.begin() + 20 + size);
		std::vector<char> data(bytes.begin() + 28 + size, bytes.end());

		// Undo the centered differences used for speed and yaw rate.
		std::vector<std::array<float, 3>> positions;
		std::vector<std::array<float, 4>> rotations;
		std::vector<float> times;
		std::vector<double> x(clip->frameCount), y(clip->frameCount), yaw(clip->frameCount);
		const auto* frames = &db.frames[clip->startFrameIndex];
		for (std::uint32_t i = 0; i < clip->frameCount; ++i) {
			if (i) {
				const auto from = i == 1 ? 0 : i - 2;
				const double dt = (i - from) / static_cast<double>(clip->fps);
				const auto& f = frames[i - 1];
				yaw[i] = yaw[from] + f.rootYawRate * dt;
				// Direction from the trajectory 0.2 s either side, length from the speed.
				const double angle = yaw[i - 1] +
					std::atan2(f.trajPosXY[1][1] - f.trajPosXY[0][1], f.trajPosXY[1][0] - f.trajPosXY[0][0]);
				x[i] = x[from] + f.rootSpeedXY * dt * std::cos(angle);
				y[i] = y[from] + f.rootSpeedXY * dt * std::sin(angle);
			}
			times.push_back(i / clip->fps);
			const float s = std::sqrt(0.5f), a = static_cast<float>(std::sin(yaw[i] / 2)), c = static_cast<float>(std::cos(yaw[i] / 2));
			const float px = static_cast<float>(x[i]), py = static_cast<float>(y[i]);
			if (yUp) {  // Rotate -90 degrees about X: Z becomes Y.
				positions.push_back({ px, 0, -py });
				rotations.push_back({ -s * c, s * a, s * a, s * c });
			} else {
				positions.push_back({ px, py, 0 });
				rotations.push_back({ 0, 0, a, c });
			}
		}
		if (yUp) gltf["nodes"][0]["rotation"] = { -std::sqrt(0.5f), 0, 0, std::sqrt(0.5f) };
		auto add = [&](const auto& values, const char* type) {
			const auto part = std::as_bytes(std::span(values));
			gltf["bufferViews"].push_back({ { "buffer", 0 }, { "byteOffset", data.size() }, { "byteLength", part.size() } });
			gltf["accessors"].push_back({ { "bufferView", gltf["bufferViews"].size() - 1 }, { "componentType", 5126 },
				{ "count", values.size() }, { "type", type } });
			data.insert(data.end(), reinterpret_cast<const char*>(part.data()), reinterpret_cast<const char*>(part.data() + part.size()));
			return gltf["accessors"].size() - 1;
		};
		const auto input = add(times, "SCALAR");
		gltf["accessors"].back()["min"] = { times.front() };
		gltf["accessors"].back()["max"] = { times.back() };
		auto& animation = gltf["animations"][0];
		auto track = [&](std::size_t values, const char* target) {
			animation["samplers"].push_back({ { "input", input }, { "output", values } });
			animation["channels"].push_back({ { "sampler", animation["samplers"].size() - 1 },
				{ "target", { { "node", 0 }, { "path", target } } } });
		};
		track(add(positions, "VEC3"), "translation");
		track(add(rotations, "VEC4"), "rotation");
		gltf["buffers"][0]["byteLength"] = data.size();
		if (change) change(gltf);

		auto text = gltf.dump();
		text.resize((text.size() + 3) & ~std::size_t{ 3 }, ' ');
		const std::uint32_t head[]{ 0x46546C67, 2, static_cast<std::uint32_t>(28 + text.size() + data.size()),
			static_cast<std::uint32_t>(text.size()), 0x4E4F534A };
		const std::uint32_t tail[]{ static_cast<std::uint32_t>(data.size()), 0x004E4942 };
		fs::create_directories(output.parent_path());
		std::ofstream file(output, std::ios::binary);
		file.write(reinterpret_cast<const char*>(head), sizeof(head));
		file.write(text.data(), static_cast<std::streamsize>(text.size()));
		file.write(reinterpret_cast<const char*>(tail), sizeof(tail));
		file.write(data.data(), static_cast<std::streamsize>(data.size()));
		Require(file.good(), "could not write fixture clip");
	}

	void CheckFolder(const ResolvedBank& base, const ResolvedBank& combat, const fs::path& dir)
	{
		const auto folder = dir / "My Walk Pack";
		const fs::path skeleton = "assets/gasp_holstered/clips/M_Relaxed_Stand_Idle_Loop.glb";
		Matching::MotionDatabase source;
		std::string error;
		Require(source.LoadFromFile("assets/gasp_holstered/holstered.mmdb", error), error);
		struct Fixture { const char* file; const char* clip; bool yUp; };
		const Fixture fixtures[]{
			{ "walk.forward.glb", "M_Relaxed_Walk_Loop_F", false },
			{ "Female/Run.Forward.glb", "M_Relaxed_Run_Loop_F", true },
			{ "lowGravity/run.arc.wide.left.glb", "M_Neutral_Run_Arc_Wide_L", false },
			{ "surface.DynamicMud.Deep/run.forward.glb", "M_Relaxed_Run_Loop_F", false },
			{ "pistol/combat.walk.forward.glb", "M_Relaxed_Walk_Loop_F", true },
		};
		for (const auto& f : fixtures) WriteSourceClip(source, f.clip, folder / f.file, f.yUp);
		fs::create_directory(folder / "blender files");
		std::ofstream(folder / "notes.txt") << "ignored";

		fs::path output;
		std::ostringstream log;
		Require(BuildFolder(folder, skeleton, output, log, error), error);
		Require(output == dir / "my_walk_pack.ozzpack", "wrong pack name " + output.string());
		AnimPack pack;
		Require(pack.Load(output, error), error);
		Require(pack.id == "my_walk_pack" && pack.slots.size() == std::size(fixtures), "wrong folder pack contents");
		for (const auto& f : fixtures) {
			const auto name = Math::ToLower(fs::path(f.file).replace_extension().string());
			const auto made = std::ranges::find(pack.source.clips, name, &Matching::ClipEntry::name);
			const auto wanted = std::ranges::find(source.clips, f.clip, &Matching::ClipEntry::name);
			Require(made != pack.source.clips.end() && made->frameCount == wanted->frameCount, "wrong clip length for " + name);
			// Positions in metres, directions, then velocities and speeds.
			float position = 0, velocity = 0, contact = 0;
			for (std::uint32_t i = 0; i < made->frameCount; ++i) {
				const auto a = std::bit_cast<std::array<float, 41>>(pack.source.frames[made->startFrameIndex + i]);
				const auto b = std::bit_cast<std::array<float, 41>>(source.frames[wanted->startFrameIndex + i]);
				for (std::size_t k = 0; k < 41; ++k) {
					const float gap = std::abs(a[k] - b[k]);
					if (k < 6 || (k >= 15 && k < 35)) position = std::max(position, gap);
					else if (k < 37) velocity = std::max(velocity, gap);
					else if (k < 39) contact += gap;
				}
				Require(a[39] == 1 && a[40] == 0, "wrong default warp or lean mask");
			}
			contact /= 2.0f * made->frameCount;
			std::cout << "Folder clip " << name << ": position " << position << ", velocity " << velocity << ", contact " << contact << '\n';
			Require(position < 0.02f && velocity < 0.15f && contact < 0.35f, "baked features differ for " + name);
		}

		AnimPacks packs;
		const auto report = packs.Load(dir, base, combat);
		Require(report.loaded == std::vector<std::string>{ "my_walk_pack" } && report.warnings.empty(), "runtime rejected folder pack");
		const auto walk = *base.FindSlot("walk.forward"), run = *base.FindSlot("run.forward");
		const auto* female = packs.Select({ Audience::Female }).holstered;
		const auto* male = packs.Select({ Audience::Male }).holstered;
		Require(female && male && female->Bindings()[walk].provider == "my_walk_pack" &&
			female->Bindings()[run].provider == "my_walk_pack" && male->Bindings()[walk].provider == "my_walk_pack" &&
			male->Bindings()[run].provider == "base", "folder conditions did not apply");

		PackState state{ Audience::Male };
		state.surface = "dynamicmud.deep";
		Require(packs.Select(state).holstered->Bindings()[run].provider == "my_walk_pack",
			"surface folder did not compile into a named set");
		const auto reject = [&](const char* file, const char* expected, const std::function<void(Json&)>& change = {}) {
			WriteSourceClip(source, "M_Relaxed_Walk_Loop_F", folder / file, false, change);
			error.clear();
			Require(!BuildFolder(folder, skeleton, output, log, error) && error.contains(expected),
				std::string("expected '") + expected + "', got: " + error);
			fs::remove(folder / file);
		};
		reject("walk.foward.glb", "no animation slot");
		reject("femal/walk.forward.glb", "unknown folder");
		reject("surface.bad/walk.forward.glb", "unknown folder");
		fs::remove(folder / "femal");
		reject("male/walk.forward.glb", "Root does not travel", [](Json& g) {
			g["animations"][0]["channels"].erase(g["animations"][0]["channels"].size() - 2);
		});
		reject("male/walk.forward.glb", "missing bone", [](Json& g) { g["nodes"][0]["name"] = "Armature"; });
		reject("male/walk.forward.glb", "scale or bone axes", [](Json& g) {
			for (auto& node : g["nodes"]) for (auto& v : node["translation"]) v = v.get<float>() * 100;
		});
		reject("male/walk.forward.glb", "not at 0 seconds", [](Json& g) { g["accessors"].back()["min"] = { 0.04 };
			g["animations"][0]["samplers"].back()["input"] = g["accessors"].size() - 1; });
		reject("male/walk.forward.glb", "one animation", [](Json& g) { g["animations"].push_back(g["animations"][0]); });
		const std::string longest = "test." + std::string(58, 'z');
		WriteSourceClip(source, "M_Relaxed_Run_Loop_F", folder / ("surface." + longest) / "Run.Forward.GLB", false);
		Require(BuildFolder(folder, skeleton, output, log, error), "folder did not recover: " + error);
		AnimPacks rebuilt;
		const auto updated = rebuilt.Load(dir, base, combat);
		state.surface = longest;
		Require(updated.warnings.empty() && rebuilt.Select(state).holstered->Bindings()[run].provider == "my_walk_pack",
			"long provider key lost its clip binding");
		const auto tooLong = "surface." + longest + "x/walk.forward.glb";
		reject(tooLong.c_str(), "unknown folder");
	}

	void CheckSurfaces(const ResolvedBank& base, const ResolvedBank& combat, const fs::path& dir)
	{
		Require(fs::create_directory(dir), "surface folder unavailable");
		std::string error;
		const auto manifest = dir / "manifest.json";
		const auto walk = *base.FindSlot("walk.forward");
		const auto run = *base.FindSlot("run.forward");
		auto build = [&](const char* filename, const std::string& json, bool expected = true) {
			std::ofstream(manifest) << json;
			error.clear();
			const bool ok = BuildAddon(manifest, "assets/gasp_holstered/holstered.mmdb", dir / filename, error);
			Require(ok == expected, "unexpected surface compiler result: " + error);
		};
		build("bad.ozzpack", R"({"version":2,"id":"bad","sets":[{"when":{"surface":"Test.Lane"},
			"overrides":{"walk.forward":"M_Relaxed_Walk_Loop_F"}}]})", false);
		build("bad.ozzpack", R"({"id":"bad","sets":[{"when":{"surface":"../invalid"},
			"overrides":{"walk.forward":"M_Relaxed_Walk_Loop_F"}}]})", false);
		build("mud.ozzpack", R"({"id":"mud","sets":[{"when":{"surface":"DynamicMud.Deep"},
			"overrides":{"walk.forward":"M_Relaxed_Walk_Slope_up_Loop_F"}},
			{"when":{"surface":"dynamicmud.deep","spacesuit":true},
			"overrides":{"run.forward":"M_Relaxed_Run_Slope_up_Loop_F"}}]})");
		build("sand.ozzpack", R"({"version":1,"id":"sand","sets":[{"when":{"surface":"Sand.Dune"},
			"overrides":{"walk.forward":"M_Relaxed_Walk_Slope_down_Loop_F"}}]})");
		build("common.ozzpack", R"({"version":1,"id":"common",
			"default":{"walk.forward":"M_Relaxed_Walk_Loop_F"}})");

		AnimPacks packs;
		const auto report = packs.Load(dir, base, combat);
		Require(report.loaded.size() == 3 && report.warnings.empty() && packs.HasSurfaces() &&
			!packs.NeedsEquipment(), "named surfaces should work without equipment");
		API::CharacterBusCore bus;
		OSFSurfaceModifierV1 mud{ .structSize = sizeof(mud), .ttlMs = 500, .context = "DYNAMICMUD.deep" };
		OSFSurfaceModifierV1 sand{ .structSize = sizeof(sand), .ttlMs = 100, .priority = 1, .context = "sand.dune" };
		auto select = [&](std::uint64_t ms, bool suit = false) {
			const auto snapshot = bus.QuerySurfaceModifier(ms * 1'000'000);
			PackState state{};
			state.spacesuit = suit;
			state.surface = snapshot.context.View();
			return packs.Select(state).holstered;
		};
		const auto* ordinary = select(0);
		Require(ordinary && ordinary->Bindings()[walk].provider == "common", "expected ordinary pack");
		const auto handle = bus.SubmitSurfaceModifier(&mud, 0);
		const auto* active = select(1);
		Require(handle && active && active->Bindings()[walk].provider == "mud" && active->Bindings()[run].provider == "base",
			"bus context did not select mud overrides");
		Require(select(2, true)->Bindings()[run].provider == "mud", "combined suit and surface selector failed");
		Require(std::abs(ordinary->ClipSpeeds().walk - 1.69f) < 0.05f &&
			std::abs(active->ClipSpeeds().walk - 1.46f) < 0.05f, "selected bank lost authored speeds");
		Require(bus.SubmitSurfaceModifier(&sand, 3'000'000) && select(4)->Bindings()[walk].provider == "sand",
			"second provider could not switch packs");
		Require(select(103) == active && select(500) == ordinary, "context expiry did not restore the previous selection");
		PackState unknown{};
		unknown.surface = "other.unknown";
		Require(packs.Select(unknown).holstered == ordinary, "unknown surface did not fall back");

		const auto bad = dir / "bad.ozzpack";
		Malformed(dir / "mud.ozzpack", bad,
			sizeof(AddonHeader) + sizeof(std::uint32_t) + offsetof(AddonSetHeader, surface), UINT32_MAX);
		AnimPack rejected;
		Require(!rejected.Load(bad, error), "corrupt surface selector accepted");
		Malformed(dir / "mud.ozzpack", bad, offsetof(AddonHeader, version), 2);
		Require(!rejected.Load(bad, error), "unsupported OSFA version must fail closed");
	}

	void CheckExternal(const ResolvedBank& base, const ResolvedBank& combat, fs::path dir)
	{
		dir += ".addons";
		AnimPacks packs;
		constexpr auto h = BankKind::Holstered;
		constexpr auto c = BankKind::Combat;
		constexpr auto unknown = Audience::Universal;
		constexpr auto male = Audience::Male;
		constexpr auto female = Audience::Female;
		const auto walk = base.FindSlot("walk.forward").value();
		const auto run = base.FindSlot("run.forward").value();
		const auto idle = base.FindSlot("idle.standing").value();
		const auto strafe = combat.FindSlot("combat.walk.forward").value();
		auto report = packs.Load(dir, base, combat);
		Require(report.loaded.empty() && report.warnings.empty() && !packs.HasSexOverrides() &&
			!packs.Find(h, female) && !packs.Find(c, male), "missing folder changed default playback");
		Require(fs::create_directory(dir), "could not create private pack folder");
		struct Cleanup {
			fs::path folder;
			~Cleanup() { std::error_code ec; fs::remove_all(folder, ec); }
		} cleanup{ dir };
		CheckFirstPerson(base, combat, dir / "first-person");
		CheckConditions(base, combat, dir / "conditional");
		CheckFullBodyMelee(base, combat, dir / "melee");
		CheckMultipleSets(base, combat, dir / "multi");
		CheckShortcuts(base, combat, dir / "shortcuts");
		CheckFolder(base, combat, dir / "folder");
		CheckSurfaces(base, combat, dir / "surfaces");
		const fs::path input = "assets/gasp_holstered/holstered.mmdb";
		const auto manifest = dir / "manifest.json";
		std::string error;
		auto build = [&](const char* filename, const char* json, bool expected = true) {
			std::ofstream(manifest) << json;
			error.clear();
			const bool ok = BuildAddon(manifest, input, dir / filename, error);
			Require(ok == expected && (ok || !error.empty()), "unexpected compiler result: " + error);
		};

		Require(BuildAddon("tools/pack/examples/simple-female-walk.json", "assets/gasp_combat/combat.mmdb",
			dir / "z.ozzpack", error), error);
		report = packs.Load(dir, base, combat);
		Require(report.loaded.size() == 1 && report.warnings.empty() && packs.HasSexOverrides() &&
			!packs.Find(h, unknown) && !packs.Find(h, male) && !packs.Find(c, female), "female pack leaked");
		auto* first = packs.Find(h, female);
		Require(first && first->Bindings()[walk].provider == "femalewalk" &&
			first->Clips().animations[run] == base.Clips().animations[run] &&
			first->Database().clips[walk].frameCount == combat.Database().clips[strafe].frameCount,
			"external partial replacement or fallback failed");
		const auto& replaced = first->Database().clips[walk];
		const auto& original = combat.Database().clips[strafe];
		Require(!std::memcmp(&first->Database().frames[replaced.startFrameIndex],
			&combat.Database().frames[original.startFrameIndex], original.frameCount * sizeof(Matching::MmdbFrame)),
			"external feature table changed");
		ozz::animation::SamplingJob::Context ctx(first->Clips().NumJoints());
		std::vector<ozz::math::SoaTransform> a(first->Clips().skeleton->num_soa_joints()), b(a.size());
		ozz::animation::SamplingJob sample;
		sample.context = &ctx;
		sample.ratio = .37f;
		sample.animation = first->Clips().animations[walk].get();
		sample.output = ozz::make_span(a);
		Require(sample.Run(), "external sampling failed");
		sample.animation = combat.Clips().animations[strafe].get();
		sample.output = ozz::make_span(b);
		Require(sample.Run() && !std::memcmp(a.data(), b.data(), a.size() * sizeof(a[0])), "external pose changed");

		build("a.ozzpack", R"({"version":1,"id":"common","priority":0,"default":{
			"walk.forward":"M_Relaxed_Walk_Loop_F","run.forward":"M_Relaxed_Run_Loop_F",
			"combat.walk.forward":"M_Relaxed_Walk_Loop_F"}})");
		build("b.ozzpack", R"({"id":"men","priority":20,"male":{
			"walk.forward":"M_Relaxed_Walk_Slope_up_Loop_F","idle.standing":"M_Relaxed_Stand_Idle_Loop"}})");
		build("c.ozzpack", R"({"id":"weak","priority":-1,"female":{
			"run.forward":"M_Relaxed_Run_Slope_down_Loop_F"}})");
		build("d.ozzpack", R"({"id":"alpha","priority":20,"male":{
			"idle.standing":"M_Relaxed_Stand_Idle_Loop"}})");
		// Failed edits must not replace a previous working file.
		for (const char* bad : {
			R"({"id":"trial","sex":"other","default":{"walk.forward":"M_Relaxed_Walk_Loop_F"}})",
			R"({"id":"trial","default":{"walk.forward":"Missing"}})",
			R"({"id":"trial","default":{"walk.invalid":"M_Relaxed_Walk_Loop_F"}})",
			R"({"id":"trial","default":{"walk.forward":"M_Relaxed_Walk_Start_F_Lfoot"}})",
			R"({"id":"trial","default":{"walk.forward":"a","walk.forward":"M_Relaxed_Walk_Loop_F"}})" })
			build("a.ozzpack", bad, false);
		std::ofstream(dir / "truncated.ozzpack") << "bad";
		fs::copy_file(dir / "z.ozzpack", dir / "corrupt.ozzpack");
		std::ofstream(dir / "corrupt.ozzpack", std::ios::app) << "bad";
		// A correct checksum cannot make malformed features or a bad audience valid.
		const auto validPath = dir / "z.ozzpack";
		const auto setOffset = sizeof(AddonHeader) + sizeof(std::uint32_t);
		const auto clipOffset = setOffset + sizeof(AddonSetHeader) + sizeof(std::uint32_t);
		Malformed(validPath, dir / "bad-sex.ozzpack", setOffset + offsetof(AddonSetHeader, audience), 42);
		Malformed(validPath, dir / "nan.ozzpack", clipOffset + sizeof(AddonClip), 0x7fc00000);
		Malformed(validPath, dir / "range.ozzpack", clipOffset + offsetof(AddonClip, frameCount), UINT32_MAX);
		report = packs.Load(dir, base, combat);
		Require(report.loaded.size() == 5 && report.warnings.size() == 5, "bad packs affected valid neighbors");
		const auto* universal = packs.Find(h, unknown);
		const auto* women = packs.Find(h, female);
		const auto* men = packs.Find(h, male);
		Require(universal && women && men && universal->Bindings()[walk].provider == "common" &&
			women->Bindings()[walk].provider == "femalewalk" && men->Bindings()[walk].provider == "men" &&
			men->Bindings()[idle].provider == "alpha" && women->Bindings()[idle].provider == "base" &&
			women->Bindings()[run].provider == "common" && women->Clips().animations[run] == men->Clips().animations[run],
			"priority, sex, alphabetical tie or shared fallback mismatch");
		Require(packs.Find(c, female) && packs.Find(c, female) == packs.Find(c, male) &&
			packs.Find(c, male)->Bindings()[strafe].provider == "common", "cross-bank or universal selection failed");
		Matching::TrajectoryPredictor predictor;
		Matching::QueryFeatures query{};
		for (int i = 0; i < 30; ++i)
			predictor.UpdateAndPredict({ .timeSec = i / 60.0, .capY = 4.25f * i / 60, .moveY = 1 }, query);
		const auto match = Matching::MotionMatcher::Search(women->Database(), query, -1, 0, true);
		Require(match.clipIndex == run && women->Bindings()[match.clipIndex].provider == "common",
			"matcher did not select the effective provider");
		fs::copy_file(dir / "z.ozzpack", dir / "duplicate.ozzpack");
		report = packs.Load(dir, base, combat);
		Require(report.loaded.size() == 4 && report.warnings.size() == 6 &&
			packs.Find(h, female) == packs.Find(h, unknown), "duplicate IDs did not fall back");
		report = packs.Load(dir / "missing", base, combat);
		Require(!packs.HasSexOverrides() && !packs.Find(h, female) && !packs.Find(c, male), "stale providers after removal");
		std::cout << "External packs: no-pack, partial, sex, priorities, mixed banks, corruption and removal matched\n";
	}

	void CheckOverrides(LocomotionPack& pack, const fs::path& path)
	{
		using namespace Matching;
		auto bank = BindAndCheck(BankKind::Holstered, pack.holsteredDb, pack.holsteredClips);
		auto combat = BindAndCheck(BankKind::Combat, pack.combatDb, pack.combatClips);
		CheckExternal(bank, combat, path);
		Require(!bank.FindSlot("combat.walk.forward") && !combat.FindSlot("walk.forward") &&
			combat.FindSlot("combat.walk.forward") && combat.FindSlot("combat.crouch.stop.forward_right.right_foot"),
			"bank namespace or crouch alias lost");
		const auto run = bank.FindSlot("run.forward").value();
		const auto walk = bank.FindSlot("walk.forward").value();
		const auto idle = bank.FindSlot("idle.standing").value();
		const auto stop = bank.FindSlot("walk.stop.left.180.right_foot").value();
		const auto* idlePose = bank.Clips().animations[idle].get();
		const auto* walkPose = bank.Clips().animations[walk].get();
		const auto* frames = bank.Database().frames.data();
		const auto stopSettle = bank.Database().clips[stop].stopSettleFrame;

		// Use real paired data with different lengths and deliberately misleading
		// source roles. Reverse provider order to catch index-based overrides.
		std::string error;
		LocomotionPack other;
		Require(other.Load(path, error), error);
		MotionDatabase source;
		source.frames = std::move(other.holsteredDb.frames);
		ClipLibrary poses;
		poses.skeleton = std::move(other.holsteredClips.skeleton);
		for (auto key : { "run.uphill", "walk.downhill" }) {
			const auto i = bank.FindSlot(key).value();
			source.clips.push_back(other.holsteredDb.clips[i]);
			poses.animations.push_back(std::move(other.holsteredClips.animations[i]));
		}
		source.clips[0].name = "CustomA";
		source.clips[1].name = "CustomB";
		const auto* replacement = poses.animations[1].get();
		const std::string_view slots[]{ "run.forward", "walk.forward" };
		auto apply = [&](std::string_view second) {
			const ResolvedBank::Override items[]{
				{ "trial", slots[0], source, poses, 0 }, { "trial", second, source, poses, 1 }
			};
			return bank.ApplyOverrides(items, bank, error);
		};
		auto reject = [&](std::string_view second) {
			error.clear();
			Require(!apply(second) && !error.empty(),
				"accepted invalid overrides");
			Require(bank.Clips().animations[walk].get() == walkPose && bank.Database().frames.data() == frames &&
				bank.Bindings()[run].provider == "base" && poses.animations[1].get() == replacement &&
				poses.animations[0], "rejected set consumed clips or published partial data");
		};
		reject("missing");
		reject(slots[0]);
		reject("combat.walk.forward");
		reject("walk.stop.left.180.right_foot");
		source.clips[1].fps *= 2;
		reject(slots[1]);
		source.clips[1].fps *= 0.5f;
		const auto start = source.clips[1].startFrameIndex;
		source.clips[1].startFrameIndex = UINT32_MAX;
		reject(slots[1]);
		source.clips[1].startFrameIndex = start;
		Require(apply(slots[1]), error);

		const auto& db = bank.Database();
		const auto& entry = db.clips[walk];
		Require(std::ranges::count_if(db.clips, &ClipRole::RequiresGroundSelector) == 24 &&
			db.clips[bank.FindSlot("sprint.angle.left.20").value()].sprintTrack == 0 &&
			db.clips[bank.FindSlot("walk.shuffle.forward.left_foot").value()].footChange == FootChangeKind::kForward &&
			db.clips[bank.FindSlot("jump.start.back.left_foot").value()].jumpDirection == JumpDirection::kBack,
			"Resolving a walk replacement lost the dedicated motion selectors");
		Require(bank.Bindings()[walk].provider == "trial" && bank.Bindings()[walk].sourceIndex == 1 &&
			bank.Clips().animations[walk].get() == replacement && entry.name == "CustomB" &&
			entry.frameCount == source.clips[1].frameCount && entry.gait == ClipGait::kWalk && !entry.slopeDir &&
			!std::memcmp(&db.frames[entry.startFrameIndex], &source.frames[source.clips[1].startFrameIndex],
				entry.frameCount * sizeof(MmdbFrame)), "replacement pose, role or features mismatched");
		Require(bank.Bindings()[idle].provider == "base" && bank.Clips().animations[idle].get() == idlePose &&
			db.clips[stop].stopSettleFrame == stopSettle && db.clips[stop].stopStyle == StopStyle::kLeft180 &&
			db.hasDirectionalStops && db.hasSearchIndex, "untouched slots or derived data changed");
		for (std::size_t i = 0; i < db.clips.size(); ++i) {
			const auto& clip = db.clips[i];
			for (std::uint32_t f = 0; f < clip.frameCount; ++f) {
				const auto global = clip.startFrameIndex + f;
				Require(db.frameClipIndex[global] == i && db.frameLocalIndex[global] == f &&
					db.soaTrajBlocks[clip.soaBlockStart + f / 4].rootSpeedXY[f % 4] == db.frames[global].rootSpeedXY,
					"stale frame index or SIMD block");
			}
		}
		TrajectoryPredictor predictor;
		QueryFeatures query{};
		for (int i = 0; i < 30; ++i) {
			const double t = i / 60.0;
			predictor.UpdateAndPredict({ .timeSec = t, .capY = static_cast<float>(4.25 * t), .moveY = 1 }, query);
		}
		const auto match = MotionMatcher::Search(db, query, -1, 0, true);
		Require(match.clipIndex == run && db.clips[match.clipIndex].name == "CustomA" &&
			match.globalFrame == db.clips[run].startFrameIndex + match.localFrame,
			"matcher failed to select the replacement forward run");

		// An older or experimental library can have a different order, extra
		// clips or ambiguous names. Binding must never change playback indices.
		auto& legacy = other.combatDb;
		auto& library = other.combatClips;
		std::swap(legacy.clips[0], legacy.clips[1]);
		std::swap(library.animations[0], library.animations[1]);
		legacy.clips[2].name = "Unknown";
		legacy.clips[3].name = legacy.clips[4].name;
		const auto* unknown = library.animations[2].get();
		combat.BindBase(BankKind::Combat, std::move(legacy), std::move(library));
		Require(combat.FindSlot("combat.idle.standing") == 1 && combat.Bindings()[2].slot.empty() &&
			combat.Clips().animations[2].get() == unknown && !combat.FindSlot("") &&
			!combat.FindSlot("combat.turn.standing.left.45"), "legacy slot fallback changed");
	}

	void CheckInitialVariant(LocomotionPack& pack)
	{
		ResolvedBank replacement;
		LocomotionBank bank;
		bank.BindBase(BankKind::Holstered, std::move(pack.holsteredDb), std::move(pack.holsteredClips));
		const auto& base = bank.Base();
		constexpr auto slot = "sprint.crossover.forward_left.forward_right.left_foot";
		const auto target = static_cast<int>(base.FindSlot(slot).value());
		const auto shorter = base.FindSlot("jump.step_off.run.left_foot").value();
		Require(bank.sprintCurve.Diamond(target), "Base sprint crossover missing");
		// A structurally valid replacement can be too short for the dedicated selector.
		const ResolvedBank::Override items[]{ { "trial", slot, base.Database(), base.Clips(), shorter } };
		std::string error;
		Require(base.ApplyOverrides(items, replacement, error), error);
		Require(bank.SelectVariant(&replacement) && !bank.sprintCurve.Owns(target) &&
			bank.Motion().Database().clips[target].frameCount < base.Database().clips[target].frameCount,
			"Initial pack kept the base crossover timing");
		Require(!bank.SelectVariant(&replacement) && bank.hasGroundSelectors,
			"Repeated pack selection must preserve the existing controllers");
		Require(bank.SelectVariant(nullptr) && bank.sprintCurve.Diamond(target) && &bank.Motion() == &base,
			"Returning to the base bank must restore sprint choices");
	}

	void CheckWallReach(const ClipLibrary& clips)
	{
		const auto joint = [&](const char* name) {
			for (int i = 0; i < clips.NumJoints(); ++i) {
				if (Math::ToLower(clips.skeleton->joint_names()[i]) == name) return i;
			}
			return -1;
		};
		const ArmClearanceChainIndices arms{
			joint("com"), { joint("c_spine"), joint("c_spine1"), joint("c_spine2"), joint("c_chest") },
			joint("l_clavicle"), joint("l_biceps"), joint("l_forearm"), joint("l_wrist"),
			joint("r_clavicle"), joint("r_biceps"), joint("r_forearm"), joint("r_wrist")
		};
		ozz::animation::SamplingJob::Context context(clips.NumJoints());
		std::vector<ozz::math::SoaTransform> soa(clips.skeleton->num_soa_joints());
		ozz::animation::SamplingJob sample;
		sample.animation = clips.animations.front().get();
		sample.context = &context;
		sample.ratio = .5f;
		sample.output = ozz::make_span(soa);
		Require(sample.Run(), "Cannot sample the standing pose for wall contact");
		std::vector<JointTrs> idle;
		UnpackSoaToAoS(soa, clips.NumJoints(), idle);
		for (const float speed : { 3.83f, 7.75f }) {
			WallReach reach;
			reach.Bind(joint);
			auto pose = idle;
			for (int i = 0; i < 20; ++i) {
				pose = idle;
				reach.Apply(pose, arms, true, true, speed, 0, -1, .38f, 0, 1.f / 60, true);
			}
			Require(reach.Active() && reach.Sprint() == (speed > 5.f), "Wall reach failed to bind on the packed skeleton");
			for (const int wrist : { arms.lWrist, arms.rWrist }) {
				Require(wrist >= 0 && !std::ranges::equal(pose[wrist].rot, idle[wrist].rot),
					"Wall contact left a packed wrist unchanged");
			}
		}
	}

	void CheckBank(const fs::path& source, const Matching::MotionDatabase& db,
		const ClipLibrary& clips, std::size_t count)
	{
		Matching::MotionDatabase loose;
		std::string error;
		Require(loose.LoadFromFile(source, error), error);
		Require(db.clips.size() == count && loose.clips.size() == count &&
			clips.animations.size() == count && db.rootDir.empty(), "wrong bank or clip count");
		Require(db.frames.size() == loose.frames.size() &&
			std::memcmp(db.frames.data(), loose.frames.data(), db.frames.size() * sizeof(Matching::MmdbFrame)) == 0,
			"motion features changed");
		std::vector<std::string> paths;
		for (std::size_t i = 0; i < count; ++i) {
			Require(loose.clips[i].name == db.clips[i].name, "changed clip order");
			paths.push_back(loose.clips[i].glbRelPath);
		}
		ClipLibrary original;
		Require(LoadClipLibrary(loose.rootDir, paths, original, error), error);
		Require(original.NumJoints() == clips.NumJoints(), "wrong skeleton");
		ozz::animation::SamplingJob::Context ca(clips.NumJoints()), cb(clips.NumJoints());
		std::vector<ozz::math::SoaTransform> a(clips.skeleton->num_soa_joints()), b(a.size());
		for (std::size_t i = 0; i < count; ++i) {
			ozz::animation::SamplingJob left, right;
			left.animation = original.animations[i].get();
			right.animation = clips.animations[i].get();
			left.context = &ca;
			right.context = &cb;
			left.output = ozz::make_span(a);
			right.output = ozz::make_span(b);
			Require(left.animation->duration() == right.animation->duration(), "changed clip duration");
			for (float ratio : { 0.f, .25f, .5f, .75f, 1.f }) {
				left.ratio = right.ratio = ratio;
				Require(left.Run() && right.Run() && !std::memcmp(a.data(), b.data(), a.size() * sizeof(a[0])),
					"pose mismatch: " + paths[i] + " at " + std::to_string(ratio));
			}
		}
		std::cout << count << " clips, " << db.frames.size() << " frames, " << count * 5 << " poses matched\n";
	}
}

int main(int argc, char** argv) try
{
	const auto path = fs::temp_directory_path() /
		("osf-pack-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".ozzpack");
	struct Cleanup {
		fs::path file;
		~Cleanup() { std::error_code ec; fs::remove(file, ec); }
	} cleanup{ path };
	std::string error;
	LocomotionPack pack;
	Require(!pack.Load(path, error), "missing pack accepted");
	if (argc == 2) {
		if (fs::path(argv[1]).extension() == ".melee") CheckLights(argv[1], path);
		else CheckTransitions(argv[1], true);
		return 0;
	}
	CheckTransitions(path, false);
	fs::remove(path);
	Require(BuildLocomotionPack("assets", path, error), error);
	Require(pack.Load(path, error), error);
	Require(pack.leans.IsReady() && pack.aimOffset.IsReady(), "unbound additives");
	CheckWallReach(pack.holsteredClips);
	CheckBank("assets/gasp_holstered/holstered.mmdb", pack.holsteredDb, pack.holsteredClips, 252);
	CheckBank("assets/gasp_combat/combat.mmdb", pack.combatDb, pack.combatClips, 316);

	CheckSkeletonCompatibility();
	CheckBaseCatalog(pack.holsteredDb, BankKind::Holstered);
	CheckBaseCatalog(pack.combatDb, BankKind::Combat);
	CheckOverrides(pack, path);
	Require(pack.Load(path, error), error);
	CheckInitialVariant(pack);
	Require(pack.Load(path, error), error);
	const auto id = pack.checksum;
	Require(!BuildLocomotionPack("assets/missing", path, error) && pack.Load(path, error) && pack.checksum == id,
		"failed build replaced a valid pack");
	std::vector<std::byte> bytes(fs::file_size(path));
	std::ifstream(path, std::ios::binary).read(reinterpret_cast<char*>(bytes.data()), bytes.size());
	auto reject = [&](const char* test) {
		std::ofstream out(path, std::ios::binary | std::ios::trunc);
		out.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
		out.close();
		Require(out.good() && !pack.Load(path, error) && !error.empty(), test);
		Require(pack.checksum == id && pack.combatClips.Valid() && pack.holsteredClips.Valid(), "partial publish");
	};
	for (auto pos : { offsetof(PackHeader, magic), offsetof(PackHeader, version),
		offsetof(PackHeader, sizes), bytes.size() / 2, bytes.size() - 1 }) {
		bytes[pos] ^= std::byte{0xff};
		reject("corrupt pack accepted");
		bytes[pos] ^= std::byte{0xff};
	}
	bytes.push_back(std::byte{0});
	reject("trailing bytes accepted");
	bytes.pop_back();
	// An intact outer checksum must not hide a wrong database format.
	bytes[sizeof(PackHeader)] ^= std::byte{0xff};
	const auto hash = FastHash64(bytes.data() + sizeof(id), bytes.size() - sizeof(id));
	std::memcpy(bytes.data(), &hash, sizeof(hash));
	reject("invalid inner table accepted");
	bytes.resize(sizeof(PackHeader) + 1);
	reject("truncated section accepted");
	bytes.resize(sizeof(PackHeader) - 1);
	reject("truncated header accepted");
	return 0;
} catch (const std::exception& ex) {
	std::cerr << "Pack test failed: " << ex.what() << '\n';
	return 1;
}
