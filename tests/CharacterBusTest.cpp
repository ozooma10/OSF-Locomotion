// Engine-free unit tests for OSF Locomotion Character Bus v1 (Parkour, Aerial, Camera & Rig interop).

#include "API/CharacterBusCore.h"
#include "Animation/AirborneController.h"
#include "Animation/PoseStamp.h"
#include "Movement/DirectionalMath.h"
#include "Movement/SmoothMover.h"
#include "Movement/PlayerMove.h"
#include "Telemetry/GraphVarCache.h"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <future>
#include <latch>
#include <limits>
#include <string>
#include <thread>
#include <vector>

namespace
{
	int g_failures = 0;

	void Check(bool cond, const char* msg, int line)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL [line %d]: %s\n", line, msg);
			++g_failures;
		}
	}

#define EXPECT(cond) Check((cond), #cond, __LINE__)

	using namespace OSF::Locomotion;

	constexpr std::uint64_t MsToNs(std::uint64_t ms) noexcept
	{
		return ms * 1'000'000ull;
	}

	static_assert(OSF_LOCOMOTION_API_VERSION_1 == 1u);
	static_assert(sizeof(OSFSurfaceModifierV1) == 104);
	static_assert(sizeof(OSFLookTargetV1) == 40);

	void TestDriveStep()
	{
		for (const float dt : { 1.f / 30, 1.f / 60, 1.f / 120, 1.f / 144, 0.05f }) {
			for (const bool direct : { false, true }) {
				API::CharacterBusCore bus;
				OSFMovementDriveV1 drive{};
				drive.structSize = sizeof(drive);
				drive.flags = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_AdditiveZ;
				drive.velWorld[1] = 2;
				drive.velWorld[2] = 3;
				const auto handle = bus.SubmitMovementDrive(&drive, MsToNs(10));
				Movement::PlayerMove move{ .active = true, .dt = dt };
				float delta[]{ 0, 0, -0.12f };
				if (!direct) {
					EXPECT(move.ResolveDrive(bus, MsToNs(11)).active);
					EXPECT(move.ApplyTranslation(0, delta));
					EXPECT(std::abs(delta[1] - 2 * dt) < 1e-5f);
					drive.velWorld[1] = 4;
					EXPECT(bus.UpdateMovementDrive(handle, &drive, MsToNs(12)));
				}
				EXPECT(move.ResolveDrive(bus, MsToNs(13)).active);
				EXPECT(move.ApplyTranslation(Movement::kPi / 2, delta));
				EXPECT(std::abs(delta[0] + 2 * dt) < 1e-5f);
				EXPECT(std::abs(delta[2] - (-0.12f + 3 * dt)) < 1e-5f);
				drive.flags |= kOSFMoveDrive_OverrideZ;
				EXPECT(bus.UpdateMovementDrive(handle, &drive, MsToNs(14)));
				Movement::PlayerMove next{ .active = true, .dt = dt };
				EXPECT(next.ResolveDrive(bus, MsToNs(15)).active);
				EXPECT(next.ApplyTranslation(0, delta));
				EXPECT(std::abs(delta[2] - 3 * dt) < 1e-5f);
			}
		}
	}

	void TestMeleeFacing()
	{
		using Movement::MeleeSteering;
		for (const int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.f / hz;
			constexpr float camera = 5.92f;
			MeleeSteering steering;
			MeleeSteering::Input in{ .weapon = 77, .camera = camera, .heading = camera };
			EXPECT(!steering.Update(in).target);
			for (int sector : { 0, 4, 2, 6, 1, 5, 3, 7 }) {
				const float angle = sector * Math::kPi / 4.f;
				in.stick = Math::Ahead(angle);
				in.moving = true;
				for (int tick = 0; tick < hz / 3; ++tick) {
					const auto facing = steering.Update(in);
					EXPECT(facing.active && !facing.guarding && !facing.light && !facing.committed);
					const float turn = facing.Turn(in.heading, dt);
					EXPECT(std::abs(turn) <= 4.001f * Math::kPi * dt);
					if (sector == 4 && tick == 0) {
						EXPECT(turn > 0.f && turn < 4.f * Math::kPi * dt);
						EXPECT(steering.TravelYaw() == *facing.target);
						EXPECT(facing.Turn(in.heading, dt) == turn);
					}
					in.heading = Math::Wrap2Pi(in.heading + turn);
					in.entering = false;
				}
				EXPECT(std::abs(Math::WrapPi(in.heading - camera - angle)) < .0001f);
			}
			// Circle, reverse, then release movement. The hit direction stays
			// where the camera was at contact, even through a held hit frame.
			in.light = true;
			in.heading = Math::Wrap2Pi(camera + Math::kPi);
			for (int tick = 0; tick < hz / 4; ++tick) {
				in.entering = tick == 0;
				const float angle = (tick % 8) * Math::kPi / 4.f;
				in.stick = Math::Ahead(angle);
				const auto facing = steering.Update(in);
				EXPECT(facing.light && !facing.committed && facing.target == camera);
				const float turn = facing.Turn(in.heading, dt);
				EXPECT(std::abs(turn) <= 6.001f * Math::kPi * dt);
				Movement::PlayerMove strafe{ .active = true, .dt = dt, .meleeStep = { true, 0.f, 3.f, steering.TravelYaw() },
					.meleeFacing = facing };
				strafe.drive.emplace();
				float yaw{}, delta[]{ 0.f, 0.f, -.2f };
				strafe.FaceMelee(in.heading, yaw, delta);
				EXPECT(yaw == turn && strafe.ApplyMeleeStep(delta, in.heading + yaw));
				const auto world = Math::Turned({ delta[0], delta[1] }, in.heading + yaw);
				EXPECT((world - Math::Ahead(camera + angle) * (3.f * dt)).Length() < .0001f && delta[2] == -.2f);
				in.heading = Math::Wrap2Pi(in.heading + turn);
			}
			EXPECT(std::abs(Math::WrapPi(in.heading - camera)) < .0001f);
			in.camera = .15f;
			EXPECT(steering.Update(in).target == in.camera);
			in.atContact = true;
			const auto contact = steering.Update(in);
			EXPECT(contact.target == in.camera);
			in.camera = 1.f;
			in.stick = { 1.f, 0.f };
			EXPECT(steering.Update(in).target == contact.target);
			const auto stopped = steering.TravelYaw();
			EXPECT(!steering.RedirectsLaunch(true, true));
			in.moving = false;
			EXPECT(steering.Update(in).target == contact.target && steering.TravelYaw() == stopped);
			in.atContact = false;
			in.entering = true;
			EXPECT(steering.Update(in).target == in.camera);
			in.entering = false;
			in.light = false;
			EXPECT(!steering.Update(in).target);
			in.moving = in.guarding = true;
			in.stick = { -1.f, 0.f };
			const auto guard = steering.Update(in);
			EXPECT(guard.guarding && guard.target == in.camera);
			EXPECT(steering.RedirectsLaunch(false, true));
			EXPECT(!steering.RedirectsLaunch(true, true));
			in.entering = in.committed = true;
			in.guarding = false;
			const auto launch = steering.Update(in);
			EXPECT(launch.committed && launch.target == steering.TravelYaw());
			in.camera += Math::kPi;
			in.stick = { 1.f, 0.f };
			in.entering = false;
			const auto locked = steering.Update(in);
			EXPECT(locked.target == launch.target);
			Movement::PlayerMove move{ .active = true, .dt = dt,
				.meleeStep = { true, 0.f, 3.f }, .meleeFacing = locked };
			move.drive.emplace();
			float yaw = .8f, delta[]{ 0.f, 0.f, -.3f };
			move.FaceMelee(in.heading, yaw, delta);
			EXPECT(move.ApplyMeleeStep(delta, in.heading + yaw));
			const auto world = Math::Turned({ delta[0], delta[1] }, in.heading + yaw);
			EXPECT((world - Math::Ahead(*launch.target) * (3.f * dt)).Length() < .0001f && delta[2] == -.3f);
			move.drive->active = true;
			const float before = yaw;
			move.FaceMelee(0.f, yaw, delta);
			EXPECT(yaw == before && !move.ApplyMeleeStep(delta));
			in.moving = false;
			in.weapon = 78;
			EXPECT(steering.Update(in).target == in.camera);
			in.entering = in.sprintAttack = true;
			EXPECT(steering.Update(in).target == in.heading);
			EXPECT(!steering.Update({}).active);
		}
	}

	void TestLightTravel()
	{
		using namespace std::chrono_literals;
		Movement::AnimationHandoff bus;
		const auto now = Movement::AnimationHandoff::Clock::now();
		Movement::AnimationFeedback pose{ .meleeStep = { true, 0.f, 4.f, 0.f, true }, .lightPace = .35f };
		(void)bus.Publish(pose, now);
		const auto feedback = bus.Read(now);
		EXPECT(feedback.DrivenStep(true, false).forwardMps == 1.4f);
		EXPECT(feedback.DrivenStep(true, true).forwardMps == 4.f);
		EXPECT(!feedback.DrivenStep(false, false).active);
		const auto exit = feedback.meleeStep.ExitVelocity();
		EXPECT(exit && exit->y == 4.f);
		EXPECT(bus.Read(now + 121ms).lightPace == 1.f);
		bus.EndSteering();
		EXPECT(bus.Read(now).lightPace == 1.f);
		pose.meleeStep.forwardMps = 9.f;
		pose.lightPace = 1.3f;
		(void)bus.Publish(pose, now);
		EXPECT(bus.Read(now).DrivenStep(true, false).forwardMps <= 10.00001f);
		pose.lightPace = std::numeric_limits<float>::quiet_NaN();
		(void)bus.Publish(pose, now);
		EXPECT(bus.Read(now).lightPace == 1.f);

		for (const float dt : { 1.f / 30, 1.f / 60, 1.f / 120, 1.f / 144 }) {
			Movement::SmoothMover paced, ordinary;
			float x = 0.f, y = 0.f;
			for (auto* mover : { &paced, &ordinary }) mover->SyncFromActual(0.f, 0.f, 0.f, 3.83f);
			for (unsigned i = 0; i < 110; ++i) {
				const float sideways = i >= 80 ? 1.f : 0.f;
				const float forward = i < 36 ? 1.f : i < 80 ? -1.f : 0.f;
				const float pace = i < 60 ? .35f : i < 95 ? .75f : 1.f;
				const auto base = ordinary.StepStrafe(sideways, forward, 3.83f, 0.f, dt);
				const auto move = paced.StepStrafe(sideways, forward, 3.83f, 0.f, dt, {}, false, {}, pace);
				EXPECT(std::abs(move.velX - base.velX * pace) < .0001f);
				EXPECT(std::abs(move.velY - base.velY * pace) < .0001f);
				EXPECT(move.inReversalBrake == base.inReversalBrake);
				x += move.velX * dt;
				y += move.velY * dt;
				paced.ObserveCapsulePosition(x, y, dt);
			}
			paced.SeedVelocity(0.f, 3.83f);
			const auto plant = paced.StepStrafe(0.f, 1.f, 3.83f, 0.f, dt, {}, false, {}, .35f);
			const auto release = paced.StepStrafe(0.f, 0.f, 0.f, 0.f, dt, {}, false, {}, .35f);
			EXPECT(release.strideScale == 1.f && release.speed < plant.speed);
			paced.SeedVelocity(0.f, 3.83f);
			EXPECT(paced.StepStrafe(0.f, 1.f, 0.f, 0.f, dt, {}, false, {}, .35f).speed == 0.f);
		}
	}

	void TestMeleeStep()
	{
		constexpr Movement::MeleeStep cut{ true, -0.75f, 2.0f };
		for (const float dt : { 1.f / 30, 1.f / 60, 1.f / 120, 1.f / 144, 0.05f, 0.0005f }) {
			for (const bool direct : { false, true }) {
				API::CharacterBusCore bus;
				Movement::PlayerMove move{ .active = true, .dt = dt, .smoothGround = true, .meleeStep = cut };
				float delta[]{ 0.2f, -0.1f, -0.12f };
				EXPECT(!move.ApplyMeleeStep(delta));  // Check external ownership first.
				if (!direct) {
					EXPECT(!move.ResolveDrive(bus, MsToNs(11)).active);
					EXPECT(move.ApplyMeleeStep(delta));
					EXPECT(delta[0] == -0.75f * dt && delta[1] == 2.0f * dt);
				}
				EXPECT(!move.ResolveDrive(bus, MsToNs(12)).active);
				EXPECT(move.ApplyMeleeStep(delta));
				EXPECT(move.appliedDelta && !move.smoothGround);
				EXPECT(delta[0] == -0.75f * dt && delta[1] == 2.0f * dt && delta[2] == -0.12f);
				move.meleeStep = { true, 0.f, 2.f, 1.57079633f };
				EXPECT(move.ApplyMeleeStep(delta, 0.f));
				EXPECT(std::abs(delta[0] - 2.f * dt) < .00001f && std::abs(delta[1]) < .00001f);
				EXPECT(move.ApplyMeleeStep(delta, 1.57079633f));
				EXPECT(delta[0] == 0.f && delta[1] == 2.f * dt && delta[2] == -.12f);
			}
		}

		API::CharacterBusCore bus;
		constexpr float kDt = 1.f / 60;
		float delta[]{ 0.2f, 0.3f, 0.05f };
		Movement::PlayerMove plant{ .active = true, .dt = kDt, .meleeStep = { .active = true } };
		EXPECT(!plant.ResolveDrive(bus, MsToNs(10)).active);
		OSFMovementDriveV1 drive{};
		drive.structSize = sizeof(drive);
		drive.flags = kOSFMoveDrive_OverrideXY;
		drive.velWorld[0] = 3;
		EXPECT(bus.SubmitMovementDrive(&drive, MsToNs(11)));
		EXPECT(!plant.ResolveDrive(bus, MsToNs(12)).active);
		EXPECT(plant.ApplyMeleeStep(delta));
		EXPECT(delta[0] == 0 && delta[1] == 0 && delta[2] == 0.05f);

		Movement::PlayerMove next{ .active = true, .dt = kDt, .meleeStep = cut };
		EXPECT(next.ResolveDrive(bus, MsToNs(13)).active);
		EXPECT(!next.ApplyMeleeStep(delta));
		EXPECT(next.ApplyTranslation(0, delta));
		EXPECT(delta[0] == 3 * kDt && delta[1] == 0 && delta[2] == 0.05f);

		for (auto skipped : { Movement::PlayerMove{ .meleeStep = cut },
		                      Movement::PlayerMove{ .active = true, .seated = true, .dt = kDt, .meleeStep = cut },
		                      Movement::PlayerMove{ .active = true, .dt = kDt } }) {
			skipped.drive.emplace();
			EXPECT(!skipped.ApplyMeleeStep(delta) && !skipped.appliedDelta);
			EXPECT(delta[0] == 3 * kDt && delta[1] == 0 && delta[2] == 0.05f);
		}
	}

	void TestBusVersion()
	{
		OSFLocomotionAPIv1 api{ .structSize = sizeof(api), .apiVersion = OSF_LOCOMOTION_API_VERSION_1 };
		EXPECT(!OSF_IsLocomotionAPIv1(nullptr));
		EXPECT(OSF_IsLocomotionAPIv1(&api));
		for (auto version : { 0u, 2u, 0x10000u, 0x10005u }) {
			api.apiVersion = version;
			EXPECT(!OSF_IsLocomotionAPIv1(&api));
		}
		api.apiVersion = OSF_LOCOMOTION_API_VERSION_1;
		--api.structSize;
		EXPECT(!OSF_IsLocomotionAPIv1(&api));
		api.structSize = sizeof(api) + 8;
		EXPECT(!OSF_IsLocomotionAPIv1(&api));
	}

	void TestFirstPersonPoseLease()
	{
		API::CharacterBusCore bus;
		const auto now = MsToNs(100);
		static_assert((OSF_ACTION_CONFLICTING_LEASES & kOSFLease_FirstPersonPose) == 0u);
		const auto body = bus.AcquireLease(kOSFLease_FirstPersonPose, 0, kOSFLeaseOpt_PersistAcrossLoads, now);
		const auto owner = bus.RegisterActionOwner([](const OSFActionInterruptedV1*, void*) {}, nullptr);
		const OSFActionRequestV1 request{ sizeof(request), kOSFActionPriority_Traversal, 150, 0, 0.1f, 0.2f };
		const auto action = bus.AcquireAction(owner, &request, nullptr, now);
		EXPECT(body && action);
		EXPECT(bus.ActiveLeaseMask(now) == (kOSFLease_FirstPersonPose | kOSFLease_YieldFullBodyPose));
		bus.OnWorldReset();
		EXPECT(bus.ActiveLeaseMask(now + MsToNs(60'000)) == kOSFLease_FirstPersonPose);
		EXPECT(bus.ReleaseLease(body) && bus.ActiveLeaseMask(now) == 0u);
	}

	void TestExclusiveActions()
	{
		API::CharacterBusCore bus;
		const auto now = MsToNs(100);
		using Interrupt = std::function<void(const OSFActionInterruptedV1&)>;
		const auto add = [&](Interrupt& cb) {
			return bus.RegisterActionOwner([](const OSFActionInterruptedV1* e, void* ctx) {
				(*static_cast<Interrupt*>(ctx))(*e);
			}, &cb);
		};
		std::vector<OSFActionInterruptedV1> events;
		Interrupt listener = [&](const auto& e) {
			// Re-enter from notification. Replacement and removal must already be visible.
			EXPECT(e.structSize == sizeof(e));
			EXPECT(!bus.GetActionPriority(e.action, now));
			EXPECT(bus.GetActionPriority(0, now) == e.replacementPriority);
			EXPECT(!bus.ReleaseAction(e.action, true, now));
			events.push_back(e);
		};
		EXPECT(!bus.RegisterActionOwner(nullptr, nullptr));
		auto parkour = add(listener), dodge = add(listener);
		OSFActionRequestV1 request{ sizeof(request), kOSFActionPriority_Traversal, 150,
			kOSFLease_SuppressVanillaFootsteps, 0.1f, 0.2f };
		OSFMovementDriveV1 drive{};
		drive.structSize = sizeof(drive);
		drive.flags = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_SeedExitVelocity;
		drive.velWorld[0] = 4;
		drive.priority = 999;
		drive.ttlMs = 16;

		// Fail closed on conflicts in either direction, including attempts to
		// turn a harmless lease into a conflicting one via RefreshLease.
		const auto guard = bus.AcquireLease(kOSFLease_TakeOverVanillaMantle, 0, 0, now);
		const auto head = bus.AcquireLease(kOSFLease_YieldHeadNeck, 0, 0, now);
		EXPECT(!bus.AcquireAction(parkour, &request, &drive, now));
		EXPECT(bus.ReleaseLease(head));
		const auto independent = bus.SubmitMovementDrive(&drive, now);
		EXPECT(!bus.AcquireAction(parkour, &request, &drive, now));
		EXPECT(bus.ReleaseMovementDrive(independent, now));
		const auto first = bus.AcquireAction(parkour, &request, &drive, now);
		EXPECT(first && !bus.ConsumePendingExitVelocity(now).hasVelocity);
		EXPECT(!bus.AcquireLease(kOSFLease_YieldFullBodyPose, 0, 0, now));
		EXPECT(!bus.RefreshLease(guard, kOSFLease_YieldMovement, 10, now));
		EXPECT(!bus.SubmitMovementDrive(&drive, now));
		EXPECT(!bus.ReleaseMovementDrive(first, now) && !bus.ReleaseLease(first));
		EXPECT(bus.ActiveLeaseMask(now) == (kOSFLease_YieldFullBodyPose | kOSFLease_SuppressVanillaFootsteps |
			kOSFLease_TakeOverVanillaMantle));
		EXPECT(bus.QueryActiveMovementDrive(now + MsToNs(20)).priority == kOSFActionPriority_Traversal);
		float blend{};
		bus.SetPoseHandoffBlend(0, 0, 100, now);
		EXPECT(bus.ConsumeEntryBlendSec(now, blend) && blend == 0.1f);
		for (auto priority : { 0u, 999u, 50u, 100u }) {
			auto denied = request;
			denied.priority = priority;
			EXPECT(!bus.AcquireAction(dodge, &denied, nullptr, now));
		}
		auto higher = request;
		higher.priority = kOSFActionPriority_Evasion;
		higher.leaseFlags = 0;
		EXPECT(!bus.AcquireAction(parkour, &higher, nullptr, now));
		auto invalid = higher;
		invalid.structSize--;
		EXPECT(!bus.AcquireAction(dodge, &invalid, nullptr, now));
		invalid = higher;
		invalid.ttlMs = 0;
		EXPECT(!bus.AcquireAction(dodge, &invalid, nullptr, now));
		invalid = higher;
		invalid.leaseFlags = kOSFLease_YieldMovement;
		EXPECT(!bus.AcquireAction(dodge, &invalid, nullptr, now));
		OSFMovementDriveV1 bad{};
		EXPECT(!bus.AcquireAction(dodge, &higher, &bad, now));
		EXPECT(!bus.UpdateAction(first, 150, &bad, now));
		EXPECT(events.empty() && bus.GetActionPriority(first, now) == request.priority);
		const auto second = bus.AcquireAction(dodge, &higher, nullptr, now);
		EXPECT(second && events.size() == 1 && events.back().action == first);
		EXPECT(events.back().reason == kOSFActionInterrupt_Preempted && events.back().priority == request.priority);
		EXPECT(events.back().replacementPriority == higher.priority);
		EXPECT(!bus.QueryActiveMovementDrive(now).active && !bus.ConsumePendingExitVelocity(now).hasVelocity);
		EXPECT(!bus.UpdateAction(first, 150, &drive, now));
		EXPECT(!(bus.ActiveLeaseMask(now) & kOSFLease_SuppressVanillaFootsteps));
		EXPECT(bus.UpdateAction(second, 150, &drive, now));
		EXPECT(bus.UpdateAction(second, 1000, nullptr, now + MsToNs(100)));
		EXPECT(!bus.QueryActiveMovementDrive(now + MsToNs(500)).active);
		EXPECT(bus.GetActionPriority(second, now + MsToNs(1099)) == higher.priority);
		EXPECT(bus.ActiveLeaseMask(now + MsToNs(1100)) == kOSFLease_TakeOverVanillaMantle);
		EXPECT(events.size() == 2 && events.back().reason == kOSFActionInterrupt_Expired);
		EXPECT(!bus.ReleaseAction(second, true, now + MsToNs(1101)) && events.size() == 2);
		EXPECT(!bus.ConsumeExitBlendSec(now, blend));

		for (bool completed : { false, true }) {
			const auto action = bus.AcquireAction(parkour, &request, &drive, now);
			EXPECT(bus.ReleaseAction(action, completed, now));
			EXPECT(!bus.ReleaseAction(action, true, now));
			const auto exit = bus.ConsumePendingExitVelocity(now);
			EXPECT(exit.hasVelocity == completed && (!completed || exit.velX == 4));
			EXPECT(!bus.ConsumePendingExitVelocity(now).hasVelocity);
			EXPECT(bus.ConsumeExitBlendSec(now, blend) == completed && (!completed || blend == 0.2f));
			EXPECT(events.size() == 2);
		}
		for (bool reset : { false, true }) {
			const auto action = bus.AcquireAction(parkour, &request, &drive, now);
			if (reset) bus.OnWorldReset();
			else bus.SetActionsBlocked(true);
			EXPECT(events.back().action == action && events.back().reason ==
				(reset ? kOSFActionInterrupt_WorldReset : kOSFActionInterrupt_Scene));
			EXPECT(!bus.QueryActiveMovementDrive(now).active && !bus.ConsumePendingExitVelocity(now).hasVelocity);
			EXPECT(!bus.AcquireAction(dodge, &higher, nullptr, now));
			bus.SetActionsBlocked(false);
		}
		EXPECT(bus.AcquireAction(parkour, &request, &drive, now));
		EXPECT(bus.UnregisterActionOwner(parkour));
		EXPECT(!bus.ActiveLeaseMask(now) && !bus.QueryActiveMovementDrive(now).active);
		EXPECT(!bus.AcquireAction(parkour, &request, &drive, now) && events.size() == 4);

		const auto timed = bus.AcquireAction(dodge, &request, &drive, now);
		EXPECT(timed && !bus.ConsumeEntryBlendSec(now + MsToNs(151), blend));
		EXPECT(events.size() == 4);  // A blend read under the driver lock cannot call another mod.
		EXPECT(!bus.ActiveLeaseMask(now + MsToNs(151)));
		EXPECT(events.size() == 5 && events.back().action == timed && events.back().reason == kOSFActionInterrupt_Expired);
	}

	void TestActionCallbackLifetime()
	{
		using namespace std::chrono_literals;
		static OSFActionOwnerHandle failedOwner{};
		API::CharacterBusCore bus{ [](OSFActionOwnerHandle owner) noexcept { failedOwner = owner; } };
		const OSFActionRequestV1 req{ sizeof(req), kOSFActionPriority_Traversal, 100, 0, -1, -1 };
		struct Context {
			API::CharacterBusCore& bus;
			OSFActionOwnerHandle owner{};
			std::latch entered{ 1 }, finish{ 1 };
		} ctx{ bus };
		ctx.owner = bus.RegisterActionOwner([](const OSFActionInterruptedV1*, void* data) {
			auto& c = *static_cast<Context*>(data);
			c.bus.UnregisterActionOwner(c.owner);
			c.entered.count_down();
			c.finish.wait();
			throw 42;
		}, &ctx);
		EXPECT(bus.AcquireAction(ctx.owner, &req, nullptr, 1));
		auto dispatch = std::async(std::launch::async, [&] { bus.OnWorldReset(); });
		ctx.entered.wait();
		auto drain = std::async(std::launch::async, [&] { bus.UnregisterActionOwner(ctx.owner); });
		EXPECT(drain.wait_for(20ms) == std::future_status::timeout);
		ctx.finish.count_down();
		dispatch.get();
		drain.get();
		EXPECT(failedOwner == ctx.owner);
		EXPECT(!bus.GetActionPriority(0, 2));
	}

	void TestConcurrentActions()
	{
		API::CharacterBusCore bus;
		constexpr auto now = MsToNs(100);
		std::atomic_uint losses{};
		auto interrupted = [](const OSFActionInterruptedV1*, void* data) { ++*static_cast<std::atomic_uint*>(data); };
		const auto a = bus.RegisterActionOwner(interrupted, &losses);
		const auto b = bus.RegisterActionOwner(interrupted, &losses);
		const auto c = bus.RegisterActionOwner(interrupted, &losses);
		OSFActionRequestV1 req{ sizeof(req), kOSFActionPriority_Traversal, 100, 0, -1, -1 };
		std::latch ready{ 2 };
		const auto compete = [&](OSFActionOwnerHandle owner, float speed) {
			OSFMovementDriveV1 drive{};
			drive.structSize = sizeof(drive);
			drive.flags = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_SeedExitVelocity;
			drive.velWorld[0] = speed;
			ready.arrive_and_wait();
			return bus.AcquireAction(owner, &req, &drive, now);
		};
		auto worker = std::async(std::launch::async, compete, a, 1.0f);
		const auto second = compete(b, 2.0f);
		const auto first = worker.get();
		EXPECT((first != 0) != (second != 0));
		EXPECT(bus.QueryActiveMovementDrive(now).velWorld[0] == (first ? 1.0f : 2.0f));
		EXPECT(losses == 0);
		OSFMovementDriveV1 forced{};
		forced.structSize = sizeof(forced);
		forced.flags = kOSFMoveDrive_OverrideZ;
		forced.velWorld[2] = 3.0f;
		req.priority = kOSFActionPriority_Reaction;
		const auto reaction = bus.AcquireAction(c, &req, &forced, now);
		EXPECT(reaction && losses == 1);
		EXPECT(!bus.ReleaseAction(first ? first : second, true, now));
		const auto current = bus.QueryActiveMovementDrive(now);
		EXPECT(current.flags == forced.flags && current.velWorld[2] == 3 && current.velWorld[0] == 0);
		req.priority = kOSFActionPriority_Scripted;
		const auto scripted = bus.AcquireAction(a, &req, nullptr, now);
		EXPECT(scripted && losses == 2 && !bus.QueryActiveMovementDrive(now).active);
		EXPECT(bus.ReleaseAction(scripted, true, now));
		EXPECT(!bus.ConsumePendingExitVelocity(now).hasVelocity);
	}

	void TestLeaseLifecycleAndWorldReset()
	{
		API::CharacterBusCore bus;
		std::uint64_t now = MsToNs(10'000);

		EXPECT(bus.ActiveLeaseMask(now) == 0u);

		// Persistent headtracking lease + transient Glide lease with 200ms TTL.
		const auto headHandle = bus.AcquireLease(
			kOSFLease_YieldHeadNeck,
			0u,
			kOSFLeaseOpt_PersistAcrossLoads,
			now);
		const auto glideHandle = bus.AcquireLease(
			kOSFLease_YieldMovement | kOSFLease_YieldAirbornePose,
			200u,
			kOSFLeaseOpt_Default,
			now);

		EXPECT(headHandle != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(glideHandle != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.ActiveLeaseMask(now) ==
		       (kOSFLease_YieldHeadNeck | kOSFLease_YieldMovement | kOSFLease_YieldAirbornePose));

		// Refresh Glide at +150ms for another 200ms (expires at +350ms).
		EXPECT(bus.RefreshLease(glideHandle, kOSFLease_YieldMovement | kOSFLease_YieldAirbornePose, 200u, now + MsToNs(150)));
		EXPECT(bus.ActiveLeaseMask(now + MsToNs(250)) ==
		       (kOSFLease_YieldHeadNeck | kOSFLease_YieldMovement | kOSFLease_YieldAirbornePose));

		// After +350ms, Glide auto-expires while persistent HeadTrack remains active.
		EXPECT(bus.ActiveLeaseMask(now + MsToNs(351)) == kOSFLease_YieldHeadNeck);
		EXPECT(!bus.RefreshLease(glideHandle, kOSFLease_YieldMovement, 200u, now + MsToNs(360)));

		// Transient manual lease clears on world reset; persistent lease survives.
		const auto dashHandle = bus.AcquireLease(
			kOSFLease_YieldMovement | kOSFLease_YieldFullBodyPose,
			0u,
			kOSFLeaseOpt_Default,
			now + MsToNs(400));
		EXPECT(dashHandle != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT((bus.ActiveLeaseMask(now + MsToNs(400)) & kOSFLease_YieldFullBodyPose) != 0u);

		bus.OnWorldReset();
		EXPECT(bus.ActiveLeaseMask(now + MsToNs(450)) == kOSFLease_YieldHeadNeck);
		EXPECT(bus.ReleaseLease(headHandle));
		EXPECT(bus.ActiveLeaseMask(now + MsToNs(500)) == 0u);
	}

	void TestBlinkTeleportCarryAndSmoothMover()
	{
		API::CharacterBusCore bus;
		std::uint64_t now = MsToNs(50'000);

		bus.NotifyTeleportCarry(0.0f, 14.5f, true, 150u, now);
		const auto snap1 = bus.QueryTeleportCarry(now + MsToNs(16), true);
		EXPECT(snap1.active);
		EXPECT(snap1.hasVelocity);
		EXPECT(std::abs(snap1.velY - 14.5f) < 1e-4f);

		// Second consume inside window still preserves displacement without re-seeding velocity.
		const auto snap2 = bus.QueryTeleportCarry(now + MsToNs(50), true);
		EXPECT(snap2.active);
		EXPECT(!snap2.hasVelocity);

		// Expires cleanly after 150ms.
		const auto snap3 = bus.QueryTeleportCarry(now + MsToNs(151), true);
		EXPECT(!snap3.active);

		// Verify SmoothMover high-speed Grav Dash / Boost landing carry (> 10 m/s, not clipped at 10!).
		Movement::SmoothMover mover;
		mover.SyncFromActual(0.0f, 0.0f, 0.0f, 15.0f);
		const auto step0 = mover.Step(0.0f, 1.0f, true, false, 0.0f, 0.0f, 1.0f / 60.0f);
		EXPECT(step0.velY > 14.0f);
		EXPECT(step0.velY < 15.0f);

		// Verify Blink 6m single-frame jump preserves velocity when preserveTeleportVelocity=true,
		// while normal fast-travel teleport still zeroes velocity when false.
		mover.SeedVelocity(0.0f, 12.0f);
		mover.ObserveCapsulePosition(0.0f, 6.0f, 1.0f / 60.0f, /*preserveTeleportVelocity=*/true);
		const auto afterBlink = mover.Step(0.0f, 1.0f, true, false, 0.0f, 0.0f, 1.0f / 60.0f);
		EXPECT(afterBlink.velY > 11.0f);

		mover.ObserveCapsulePosition(0.0f, 20.0f, 1.0f / 60.0f, /*preserveTeleportVelocity=*/false);
		const auto afterFastTravel = mover.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, 1.0f / 60.0f);
		EXPECT(afterFastTravel.speed < 0.01f);
	}

	void TestParkourMovementDrivesAndExitVelocity()
	{
		API::CharacterBusCore bus;
		std::uint64_t now = MsToNs(80'000);

		// Reject null / undersized / zero-flag drives.
		OSFMovementDriveV1 bad{};
		bad.structSize = sizeof(OSFMovementDriveV1);
		bad.flags = kOSFMoveDrive_None;
		EXPECT(bus.SubmitMovementDrive(nullptr, now) == OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.SubmitMovementDrive(&bad, now) == OSF_LOCOMOTION_INVALID_HANDLE);
		bad.flags = kOSFMoveDrive_OverrideXY;
		bad.structSize = 0u;
		EXPECT(bus.SubmitMovementDrive(&bad, now) == OSF_LOCOMOTION_INVALID_HANDLE);
		bad.structSize = 8u;
		EXPECT(bus.SubmitMovementDrive(&bad, now) == OSF_LOCOMOTION_INVALID_HANDLE);

		// Submit low-priority slide drive (prio 50) and high-priority vault drive (prio 100).
		OSFMovementDriveV1 slide{};
		slide.structSize = sizeof(OSFMovementDriveV1);
		slide.flags = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_SeedExitVelocity;
		slide.priority = 50;
		slide.ttlMs = 300u;
		slide.velWorld[0] = 0.0f;
		slide.velWorld[1] = 7.5f;
		const auto hSlide = bus.SubmitMovementDrive(&slide, now);
		EXPECT(hSlide != OSF_LOCOMOTION_INVALID_HANDLE);

		OSFMovementDriveV1 vault{};
		vault.structSize = sizeof(OSFMovementDriveV1);
		vault.flags = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ |
		              kOSFMoveDrive_TargetHeading | kOSFMoveDrive_SeedExitVelocity;
		vault.priority = 100;
		vault.ttlMs = 150u;
		vault.velWorld[0] = 999.0f;  // must clamp to +35 m/s
		vault.velWorld[1] = 5.0f;
		vault.velWorld[2] = 40.0f;   // must clamp to +25 m/s
		vault.targetHeadingRad = 1.25f;
		vault.maxYawRateRadS = 14.0f;
		const auto hVault = bus.SubmitMovementDrive(&vault, now + MsToNs(10));
		EXPECT(hVault != OSF_LOCOMOTION_INVALID_HANDLE);

		// Highest priority wins and values are safely clamped.
		const auto q1 = bus.QueryActiveMovementDrive(now + MsToNs(20));
		EXPECT(q1.active);
		EXPECT(q1.priority == 100);
		EXPECT(std::abs(q1.velWorld[0] - 35.0f) < 1e-4f);
		EXPECT(std::abs(q1.velWorld[1] - 5.0f) < 1e-4f);
		EXPECT(std::abs(q1.velWorld[2] - 25.0f) < 1e-4f);

		// Update vault velocity cleanly before release.
		vault.velWorld[0] = 3.2f;
		vault.velWorld[1] = 6.4f;
		vault.velWorld[2] = 0.0f;
		EXPECT(bus.UpdateMovementDrive(hVault, &vault, now + MsToNs(50)));

		// Release vault -> slide resumes because it is still alive; no exit velocity seeded yet.
		EXPECT(bus.ReleaseMovementDrive(hVault, now + MsToNs(55)));
		EXPECT(!bus.ConsumePendingExitVelocity(now + MsToNs(55)).hasVelocity);
		Movement::PlayerMove resumed{ .active = true, .dt = 1.0f / 60 };
		const auto q2 = resumed.ResolveDrive(bus, now + MsToNs(60));
		EXPECT(q2.active);
		EXPECT(q2.priority == 50);
		EXPECT(std::abs(q2.velWorld[1] - 7.5f) < 1e-4f);

		// Slide expires at +300ms -> seeds its XY exit velocity once for SmoothMover carry!
		const auto q3 = bus.QueryActiveMovementDrive(now + MsToNs(301));
		EXPECT(!q3.active);
		const auto exitVel = bus.ConsumePendingExitVelocity(now + MsToNs(301));
		EXPECT(exitVel.hasVelocity);
		EXPECT(std::abs(exitVel.velX) < 1e-4f);
		EXPECT(std::abs(exitVel.velY - 7.5f) < 1e-4f);
		EXPECT(!bus.ConsumePendingExitVelocity(now + MsToNs(302)).hasVelocity);

		// World reset clears active drives & exit velocity.
		const auto hRoll = bus.SubmitMovementDrive(&slide, now + MsToNs(400));
		EXPECT(hRoll != OSF_LOCOMOTION_INVALID_HANDLE);
		bus.OnWorldReset();
		EXPECT(!bus.QueryActiveMovementDrive(now + MsToNs(410)).active);
		EXPECT(!bus.ConsumePendingExitVelocity(now + MsToNs(410)).hasVelocity);

		// Verify ComputeExternalDriveAngVelZ for YawRate and TargetHeading (wrap-around & no-overshoot).
		float angVelZ = 0.0f;
		EXPECT(Movement::ComputeExternalDriveAngVelZ(
			kOSFMoveDrive_YawRate, 0.0f, 12.0f, -6.5f, 0.0f, 1.0f / 60.0f, angVelZ));
		EXPECT(std::abs(angVelZ - (-6.5f)) < 1e-4f);

		EXPECT(Movement::ComputeExternalDriveAngVelZ(
			kOSFMoveDrive_TargetHeading, 0.5f, 10.0f, 0.0f, 0.0f, 1.0f / 60.0f, angVelZ));
		EXPECT(angVelZ > 0.0f && angVelZ <= 10.0f);

		// Small error must not overshoot within a single frame.
		EXPECT(Movement::ComputeExternalDriveAngVelZ(
			kOSFMoveDrive_TargetHeading, 0.02f, 20.0f, 0.0f, 0.0f, 0.05f, angVelZ));
		EXPECT(angVelZ * 0.05f <= 0.0201f);
	}

	void TestPoseHandoffBlendHints()
	{
		API::CharacterBusCore bus;
		std::uint64_t now = MsToNs(100'000);
		float sec = -1.0f;

		EXPECT(!bus.ConsumeEntryBlendSec(now, sec));
		EXPECT(!bus.ConsumeExitBlendSec(now, sec));

		// Set both entry (0.09s) and exit (0.18s); each is one-shot consumed independently.
		bus.SetPoseHandoffBlend(0.09f, 0.18f, 500u, now);
		EXPECT(bus.ConsumeEntryBlendSec(now + MsToNs(16), sec));
		EXPECT(std::abs(sec - 0.09f) < 1e-5f);
		EXPECT(!bus.ConsumeEntryBlendSec(now + MsToNs(32), sec));

		EXPECT(bus.ConsumeExitBlendSec(now + MsToNs(100), sec));
		EXPECT(std::abs(sec - 0.18f) < 1e-5f);
		EXPECT(!bus.ConsumeExitBlendSec(now + MsToNs(116), sec));

		// Instant 0.0s entry cut works; negative exit keeps previous/default unset.
		bus.SetPoseHandoffBlend(0.0f, -1.0f, 200u, now + MsToNs(200));
		EXPECT(bus.ConsumeEntryBlendSec(now + MsToNs(210), sec));
		EXPECT(std::abs(sec) < 1e-6f);
		EXPECT(!bus.ConsumeExitBlendSec(now + MsToNs(210), sec));

		// Expiry and world reset clear hints cleanly.
		bus.SetPoseHandoffBlend(0.10f, 0.20f, 100u, now + MsToNs(300));
		EXPECT(!bus.ConsumeEntryBlendSec(now + MsToNs(401), sec));
		EXPECT(!bus.ConsumeExitBlendSec(now + MsToNs(401), sec));

		bus.SetPoseHandoffBlend(0.10f, 0.20f, 500u, now + MsToNs(500));
		bus.OnWorldReset();
		EXPECT(!bus.ConsumeEntryBlendSec(now + MsToNs(510), sec));
		EXPECT(!bus.ConsumeExitBlendSec(now + MsToNs(510), sec));
	}

	void TestBlackboardAndThreeStagePoseLayers()
	{
		API::CharacterBusCore bus;
		OSFLocomotionBlackboardV1 readBack{};
		readBack.structSize = static_cast<uint32_t>(sizeof(OSFLocomotionBlackboardV1));
		EXPECT(!bus.CopyBlackboard(&readBack));

		OSFLocomotionBlackboardV1 pub{};
		pub.engineFrameStamp = 4242u;
		pub.horizontalSpeedMps = 6.35f;
		pub.gait = kOSFGait_Sprint;
		pub.locomotionActive = 1u;
		pub.simDtSec = 1.0f / 60.0f;
		pub.landingImpactSpeedMps = 9.4f;
		pub.inputMoveX = -0.25f;
		pub.inputMoveY = 1.0f;
		pub.inputFlags = kOSFInput_SprintHeld | kOSFInput_CrouchHeld;
		pub.speedScale = 1.35f;
		pub.groundNormal[0] = 0.0f;
		pub.groundNormal[1] = -0.20f;
		pub.groundNormal[2] = 0.98f;
		pub.slopeGrade = -1;
		pub.externalMoveDriveActive = 1u;
		pub.extFlags2 = kOSFBBExt2_BoostPackActive | kOSFBBExt2_TeleportCarryActive |
		                kOSFBBExt2_HeavyLanding | kOSFBBExt2_ScannerOpen | kOSFBBExt2_JustTouchedDown |
		                kOSFBBExt2_ClimbingLadder | kOSFBBExt2_ExternalPoseActive;
		bus.PublishBlackboard(pub);

		// Reject undersized structSize.
		OSFLocomotionBlackboardV1 bad{};
		bad.structSize = 16u;
		EXPECT(!bus.CopyBlackboard(&bad));

		EXPECT(bus.CopyBlackboard(&readBack));
		EXPECT(readBack.engineFrameStamp == 4242u);
		EXPECT(readBack.gait == kOSFGait_Sprint);
		EXPECT(std::abs(readBack.horizontalSpeedMps - 6.35f) < 1e-4f);
		EXPECT(std::abs(readBack.simDtSec - (1.0f / 60.0f)) < 1e-5f);
		EXPECT(std::abs(readBack.landingImpactSpeedMps - 9.4f) < 1e-4f);
		EXPECT(std::abs(readBack.inputMoveX - (-0.25f)) < 1e-4f);
		EXPECT(std::abs(readBack.inputMoveY - 1.0f) < 1e-4f);
		EXPECT(readBack.inputFlags == (kOSFInput_SprintHeld | kOSFInput_CrouchHeld));
		EXPECT(std::abs(readBack.speedScale - 1.35f) < 1e-4f);
		EXPECT(std::abs(readBack.groundNormal[2] - 0.98f) < 1e-4f);
		EXPECT(readBack.slopeGrade == -1);
		EXPECT(readBack.externalMoveDriveActive == 1u);
		EXPECT((readBack.extFlags2 & kOSFBBExt2_ExternalPoseActive) != 0u);
		EXPECT((readBack.extFlags2 & kOSFBBExt2_ClimbingLadder) != 0u);

		// 3-Stage pose layer ordering (ActionOverride -> PostLocomotion -> PreComposeFinal) & re-entrancy.
		struct TraceState
		{
			API::CharacterBusCore* bus = nullptr;
			std::vector<int>       order;
			bool                   reentrantReadOk = false;
		};
		TraceState trace{ &bus, {}, false };

		auto cbParkour = [](const OSFPoseLayerContextV1*, void* ud) {
			static_cast<TraceState*>(ud)->order.push_back(50);
		};
		auto cbHead = [](const OSFPoseLayerContextV1*, void* ud) {
			auto* st = static_cast<TraceState*>(ud);
			st->order.push_back(120);
			OSFLocomotionBlackboardV1 inner{};
			inner.structSize = static_cast<uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			st->reentrantReadOk = st->bus->CopyBlackboard(&inner) && inner.engineFrameStamp == 4242u;
		};
		auto cbBreath = [](const OSFPoseLayerContextV1*, void* ud) {
			static_cast<TraceState*>(ud)->order.push_back(110);
		};
		auto cbMetaHuman = [](const OSFPoseLayerContextV1*, void* ud) {
			static_cast<TraceState*>(ud)->order.push_back(200);
		};

		// Invalid stage / null callback rejected.
		EXPECT(bus.RegisterPoseLayer(999u, 0, cbBreath, &trace) == OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.RegisterPoseLayer(kOSFPoseStage_ActionOverride, 0, nullptr, &trace) == OSF_LOCOMOTION_INVALID_HANDLE);

		EXPECT(!bus.HasStageLayers(kOSFPoseStage_ActionOverride));
		const auto hHead = bus.RegisterPoseLayer(kOSFPoseStage_PostLocomotion, 20, cbHead, &trace);
		const auto hMeta = bus.RegisterPoseLayer(kOSFPoseStage_PreComposeFinal, 0, cbMetaHuman, &trace);
		const auto hParkour = bus.RegisterPoseLayer(kOSFPoseStage_ActionOverride, 0, cbParkour, &trace);
		const auto hBreath = bus.RegisterPoseLayer(kOSFPoseStage_PostLocomotion, 10, cbBreath, &trace);
		EXPECT(hHead != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(hMeta != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(hParkour != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(hBreath != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.HasPoseLayers());
		EXPECT(bus.HasStageLayers(kOSFPoseStage_ActionOverride));
		EXPECT(bus.HasStageLayers(kOSFPoseStage_PostLocomotion));
		EXPECT(bus.HasStageLayers(kOSFPoseStage_PreComposeFinal));

		std::array<API::PoseLayerDispatchEntry, API::CharacterBusCore::kMaxPoseLayers> entries{};
		OSFPoseLayerContextV1 dummyCtx{};
		dummyCtx.structSize = static_cast<uint32_t>(sizeof(OSFPoseLayerContextV1));
		dummyCtx.blackboard = &readBack;

		const std::size_t nAction = bus.SnapshotStageLayers(kOSFPoseStage_ActionOverride, entries);
		EXPECT(nAction == 1u);
		for (std::size_t i = 0; i < nAction; ++i) bus.InvokePoseLayer(entries[i].handle, &dummyCtx);

		const std::size_t nPost = bus.SnapshotStageLayers(kOSFPoseStage_PostLocomotion, entries);
		EXPECT(nPost == 2u);
		for (std::size_t i = 0; i < nPost; ++i) bus.InvokePoseLayer(entries[i].handle, &dummyCtx);

		const std::size_t nFinal = bus.SnapshotStageLayers(kOSFPoseStage_PreComposeFinal, entries);
		EXPECT(nFinal == 1u);
		for (std::size_t i = 0; i < nFinal; ++i) bus.InvokePoseLayer(entries[i].handle, &dummyCtx);

		EXPECT(trace.order.size() == 4u);
		EXPECT(trace.order[0] == 50);
		EXPECT(trace.order[1] == 110);
		EXPECT(trace.order[2] == 120);
		EXPECT(trace.order[3] == 200);
		EXPECT(trace.reentrantReadOk);

		EXPECT(bus.UnregisterPoseLayer(hParkour));
		EXPECT(!bus.HasStageLayers(kOSFPoseStage_ActionOverride));
		EXPECT(bus.UnregisterPoseLayer(hHead));
		EXPECT(bus.UnregisterPoseLayer(hBreath));
		EXPECT(bus.UnregisterPoseLayer(hMeta));
		EXPECT(!bus.HasPoseLayers());
	}

	void TestMovementGraph()
	{
		Telemetry::InputGraphSample cache;
		Telemetry::MovementGraph sample{}, read{};
		EXPECT(!sample.BlocksFirstPerson());
		sample.hasIsTouchingGround = true;
		sample.isTouchingGround = false;
		EXPECT(sample.Airborne() && sample.BlocksFirstPerson());
		sample.isTouchingGround = true;
		sample.isSliding = true;
		cache.Publish(1, MsToNs(10), sample);
		EXPECT(!cache.Read(2, MsToNs(11), read) && !cache.Read(1, MsToNs(9), read));
		EXPECT(cache.Read(1, MsToNs(22), read) && read.BlocksFirstPerson() && !read.Airborne());
		EXPECT(!cache.Read(1, MsToNs(22) + 1, read));
		cache.Reset(MsToNs(30));
		cache.Publish(1, MsToNs(29), sample);
		EXPECT(!cache.Read(1, MsToNs(31), read));
		cache.Publish(1, MsToNs(32), {});
		EXPECT(cache.Read(1, MsToNs(32), read) && !read.BlocksFirstPerson());
	}

	void TestGraphEventListeners()
	{
		API::CharacterBusCore bus;
		EXPECT(bus.GraphEventSourceMask() == 0u);

		std::vector<std::string> seen;
		auto cbNotify = [](const OSFGraphEventV1* e, void* ud) {
			static_cast<std::vector<std::string>*>(ud)->push_back(std::string("N:") + e->tag);
		};
		auto cbAll = [](const OSFGraphEventV1* e, void* ud) {
			static_cast<std::vector<std::string>*>(ud)->push_back(std::string("A:") + e->tag);
		};

		// Reject null callback or zero source mask.
		EXPECT(bus.RegisterGraphEventListener(kOSFGraphEvent_All, nullptr, &seen) == OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.RegisterGraphEventListener(0u, cbNotify, &seen) == OSF_LOCOMOTION_INVALID_HANDLE);

		const auto hNotify = bus.RegisterGraphEventListener(kOSFGraphEvent_Notify, cbNotify, &seen);
		const auto hAll = bus.RegisterGraphEventListener(kOSFGraphEvent_All, cbAll, &seen);
		EXPECT(hNotify != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(hAll != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.GraphEventSourceMask() == kOSFGraphEvent_All);

		// Listeners persist across save/load resets.
		bus.OnWorldReset();
		EXPECT(bus.GraphEventSourceMask() == kOSFGraphEvent_All);

		std::array<API::GraphEventDispatchEntry, API::CharacterBusCore::kMaxGraphEventListeners> snap{};
		OSFGraphEventV1 evt{ sizeof(OSFGraphEventV1), kOSFGraphEvent_Sink, "JumpStart", "" };
		const std::size_t nSink = bus.SnapshotGraphEventListeners(kOSFGraphEvent_Sink, snap);
		EXPECT(nSink == 1u);
		bus.InvokeGraphEventListener(snap[0].handle, &evt);

		evt.source = kOSFGraphEvent_Notify;
		evt.tag = "GravDashStart_Medium";
		const std::size_t nNotify = bus.SnapshotGraphEventListeners(kOSFGraphEvent_Notify, snap);
		EXPECT(nNotify == 2u);
		for (std::size_t i = 0; i < nNotify; ++i) bus.InvokeGraphEventListener(snap[i].handle, &evt);

		EXPECT(seen.size() == 3u);
		EXPECT(seen[0] == "A:JumpStart");
		EXPECT(seen[1] == "N:GravDashStart_Medium");
		EXPECT(seen[2] == "A:GravDashStart_Medium");

		EXPECT(bus.UnregisterGraphEventListener(hNotify));
		EXPECT(bus.GraphEventSourceMask() == kOSFGraphEvent_All);
		EXPECT(bus.UnregisterGraphEventListener(hAll));
		EXPECT(bus.GraphEventSourceMask() == 0u);
	}

	template <bool Pose>
	void TestDispatchRemoval()
	{
		using namespace std::chrono_literals;
		using Callback = std::function<void()>;
		API::CharacterBusCore bus;
		const auto add = [&](Callback& fn) {
			if constexpr (Pose) {
				return bus.RegisterPoseLayer(kOSFPoseStage_ActionOverride, 0,
					[](const OSFPoseLayerContextV1*, void* p) { (*static_cast<Callback*>(p))(); }, &fn);
			} else {
				return bus.RegisterGraphEventListener(kOSFGraphEvent_Sink,
					[](const OSFGraphEventV1*, void* p) { (*static_cast<Callback*>(p))(); }, &fn);
			}
		};
		const auto remove = [&](std::uint64_t handle) {
			if constexpr (Pose) return bus.UnregisterPoseLayer(handle);
			else return bus.UnregisterGraphEventListener(handle);
		};
		const auto listening = [&] {
			if constexpr (Pose) return bus.HasPoseLayers();
			else return bus.GraphEventSourceMask() != 0;
		};
		const auto dispatch = [&] {
			if constexpr (Pose) {
				std::array<API::PoseLayerDispatchEntry, API::CharacterBusCore::kMaxPoseLayers> entries{};
				const auto n = bus.SnapshotStageLayers(kOSFPoseStage_ActionOverride, entries);
				OSFPoseLayerContextV1 ctx{};
				for (std::size_t i = 0; i < n; ++i) bus.InvokePoseLayer(entries[i].handle, &ctx);
			} else {
				std::array<API::GraphEventDispatchEntry, API::CharacterBusCore::kMaxGraphEventListeners> entries{};
				const auto n = bus.SnapshotGraphEventListeners(kOSFGraphEvent_Sink, entries);
				OSFGraphEventV1 evt{};
				for (std::size_t i = 0; i < n; ++i) bus.InvokeGraphEventListener(entries[i].handle, &evt);
			}
		};

		std::vector<int> order;
		std::uint64_t a{}, b{}, c{};
		Callback later = [&] { order.push_back(3); };
		Callback first = [&] {
			order.push_back(1);
			EXPECT(remove(b));
			c = add(later);
			EXPECT(remove(a));
		};
		Callback second = [&] { order.push_back(2); };
		a = add(first);
		b = add(second);
		dispatch();
		EXPECT(order == std::vector<int>{ 1 });
		dispatch();
		EXPECT((order == std::vector<int>{ 1, 3 }));
		EXPECT(remove(c));
		EXPECT(!listening());

		// A thrown callback must release its in-flight reference before the ABI guard catches it.
		Callback throwing = [] { throw 42; };
		const auto bad = add(throwing);
		try { dispatch(); EXPECT(false); } catch (int e) { EXPECT(e == 42); }
		EXPECT(remove(bad));

		for (bool selfRemove : { false, true }) {
			std::latch entered{ 1 }, finish{ 1 };
			std::uint64_t handle{};
			Callback active = [&] {
				if (selfRemove) remove(handle);
				entered.count_down();
				finish.wait();
			};
			handle = add(active);
			std::jthread worker{ dispatch };
			entered.wait();
			std::latch started{ 1 };
			auto outside = std::async(std::launch::async, [&] {
				started.count_down();
				return remove(handle);
			});
			started.wait();
			const auto deadline = std::chrono::steady_clock::now() + 2s;
			while (listening() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
			EXPECT(!listening());
			EXPECT(outside.wait_for(10ms) == std::future_status::timeout);
			finish.count_down();
			EXPECT(outside.get() == !selfRemove);
			worker.join();
			EXPECT(!listening());
		}
	}

	void TestLeaseChangesDuringReplay()
	{
		using Animation::PoseStampCount;
		for (const bool paused : { false, true }) {
			API::CharacterBusCore bus;
			const auto handle = bus.AcquireLease(kOSFLease_FirstPersonPose, 50, 0, MsToNs(10));
			OSFLocomotionBlackboardV1 replay{};
			EXPECT(bus.BeginCompose(MsToNs(10), false, true, 55, replay));
			replay.activeLeaseMask = bus.ActiveLeaseMask(MsToNs(10));
			EXPECT(PoseStampCount(1, 2, 3, true, true, &replay, true) == 3);
			if (!paused) EXPECT(bus.ReleaseLease(handle));
			EXPECT(!bus.BeginCompose(MsToNs(61), paused, true, 55, replay));
			replay.activeLeaseMask = bus.ActiveLeaseMask(MsToNs(61));
			EXPECT(PoseStampCount(1, 2, 3, true, true, &replay, true) == 0);
			EXPECT(PoseStampCount(1, 2, 3, true, true, &replay, false) == 3);
		}
		for (const bool paused : { false, true }) {
			for (const auto flag : { kOSFLease_YieldFullBodyPose, kOSFLease_YieldUpperBody,
					kOSFLease_YieldHeadNeck, kOSFLease_YieldAirbornePose }) {
				API::CharacterBusCore bus;
				OSFLocomotionBlackboardV1 replay{}, original{};
				EXPECT(bus.BeginCompose(MsToNs(10), false, true, 55, replay));
				original.engineFrameStamp = 55;
				original.simDtSec = 0.016f;
				original.extFlags2 = kOSFBBExt2_JustTouchedDown;
				original.airbornePhase = kOSFAir_Landing;
				EXPECT(bus.PublishBlackboardForFrame(original, true, false));
				EXPECT(!bus.BeginCompose(MsToNs(20), paused, true, 55, replay));

				struct Claim {
					API::CharacterBusCore& bus;
					OSFLocomotionLeaseFlags flag;
					OSFLocomotionLeaseHandle handle{};
				} claim{ bus, flag };
				auto layer = bus.RegisterPoseLayer(kOSFPoseStage_ActionOverride, 0,
					[](const OSFPoseLayerContextV1* ctx, void* data) {
						auto& c = *static_cast<Claim*>(data);
						c.handle = c.bus.AcquireLease(c.flag, 0, 0, MsToNs(20));
						for (int i = 0; i < 3; ++i) ctx->rigLocalTransforms[i * 16] = 0.75f;
					}, &claim);
				OSFPoseLayerContextV1 ctx{};
				float slots[48]{};
				ctx.rigLocalTransforms = slots;
				ctx.rigBoneCount = 3;
				EXPECT(bus.InvokePoseLayer(layer, &ctx));
				replay.activeLeaseMask = bus.ActiveLeaseMask(MsToNs(20));
				const auto n = PoseStampCount(1, 2, 3, true, true, &replay);
				for (std::size_t i = 0; i < n; ++i) slots[i * 16] = 1.f;
				EXPECT(slots[0] == ((flag == kOSFLease_YieldUpperBody || flag == kOSFLease_YieldHeadNeck) ? 1.f : 0.75f));
				EXPECT(slots[16] == (flag == kOSFLease_YieldHeadNeck ? 1.f : 0.75f));
				EXPECT(slots[32] == 0.75f);
				EXPECT(replay.simDtSec == 0.f && !(replay.extFlags2 & kOSFBBExt2_JustTouchedDown));
				EXPECT(bus.ReleaseLease(claim.handle));
				EXPECT(bus.UnregisterPoseLayer(layer));
				replay.activeLeaseMask = bus.ActiveLeaseMask(MsToNs(21));
				EXPECT(PoseStampCount(1, 2, 3, false, true, &replay) == 1);
				EXPECT(PoseStampCount(1, 2, 3, true, false, &replay) == 2);
				EXPECT(PoseStampCount(1, 2, 3, true, true, &replay) == 3);
				EXPECT(bus.BeginCompose(MsToNs(30), false, true, 56, replay));
			}
		}
		OSFLocomotionBlackboardV1 ground{};
		ground.activeLeaseMask = kOSFLease_YieldAirbornePose;
		EXPECT(PoseStampCount(1, 2, 3, true, true, &ground) == 3);
		ground.flags |= kOSFBB_InAir;
		EXPECT(PoseStampCount(1, 2, 3, true, true, &ground) == 0);
	}

	Matching::MotionDatabase BuildMinimalAirborneDb()
	{
		Matching::MotionDatabase db;
		auto addClip = [&](Matching::JumpClipKind kind, std::uint8_t gait) {
			Matching::ClipEntry c{};
			c.name = "test_jump";
			c.fps = 30.0f;
			c.frameCount = 20u;
			c.startFrameIndex = static_cast<std::uint32_t>(db.frames.size());
			c.isJump = true;
			c.jumpKind = kind;
			c.jumpTargetGait = gait;
			c.jumpFootSide = 0;
			db.clips.push_back(c);
			for (std::uint32_t i = 0; i < c.frameCount; ++i) {
				Matching::MmdbFrame f{};
				db.frames.push_back(f);
			}
		};
		addClip(Matching::JumpClipKind::kStart, 0u);
		addClip(Matching::JumpClipKind::kFallLoop, 0u);
		addClip(Matching::JumpClipKind::kLandLight, 0u);
		return db;
	}

	void TestAirborneAerialCompatYields()
	{
		const auto db = BuildMinimalAirborneDb();
		Animation::AirborneController ctrl;
		ctrl.Configure(db);
		EXPECT(ctrl.IsConfigured());

		// 1. Grav Dash yields cleanly even on ground.
		Animation::AirborneInput in{};
		in.nowSec = 1.0;
		in.dt = 1.0f / 60.0f;
		in.hasSyncJumpState = true;
		in.syncJumpState = 0;
		in.isGravDashing = true;
		auto res = ctrl.Update(db, in, -1, 0.0f);
		EXPECT(res.shouldYieldToVanilla);
		EXPECT(res.yieldReason == Animation::AirborneYieldReason::kGravDash);

		// 2. Passive Glide event yields cleanly.
		in.nowSec = 1.1;
		in.isGravDashing = false;
		in.isExternalGlide = true;
		in.syncJumpState = 2;
		res = ctrl.Update(db, in, -1, 0.0f);
		EXPECT(res.shouldYieldToVanilla);
		EXPECT(res.yieldReason == Animation::AirborneYieldReason::kExternalGlide);

		// 3. External airborne-only lease keeps grounded locomotion active, yields on jump/air!
		in.nowSec = 1.2;
		in.isExternalGlide = false;
		in.externalYieldAirborne = true;
		in.syncJumpState = 0;
		res = ctrl.Update(db, in, -1, 0.0f);
		EXPECT(!res.shouldYieldToVanilla);
		EXPECT(res.phase == Animation::AirbornePhase::kGrounded);

		in.nowSec = 1.25;
		in.syncJumpState = 1;  // JumpStart
		res = ctrl.Update(db, in, -1, 0.0f);
		EXPECT(res.shouldYieldToVanilla);
		EXPECT(res.yieldReason == Animation::AirborneYieldReason::kExternalLease);
	}

	void TestMantleTakeoverAndBlackboard()
	{
		API::CharacterBusCore bus;
		constexpr std::uint64_t t0 = 5'000'000'000ull;

		// 1. Persistent kOSFLease_TakeOverVanillaMantle survives OnWorldReset and clears cleanly on release.
		const auto hMantle = bus.AcquireLease(
			kOSFLease_TakeOverVanillaMantle,
			0u,
			kOSFLeaseOpt_PersistAcrossLoads,
			t0);
		EXPECT(hMantle != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT((bus.ActiveLeaseMask(t0) & kOSFLease_TakeOverVanillaMantle) != 0u);
		bus.OnWorldReset();
		EXPECT((bus.ActiveLeaseMask(t0 + 1'000'000ull) & kOSFLease_TakeOverVanillaMantle) != 0u);
		EXPECT(bus.ReleaseLease(hMantle));
		EXPECT((bus.ActiveLeaseMask(t0 + 2'000'000ull) & kOSFLease_TakeOverVanillaMantle) == 0u);

		// 2. Blackboard includes Havok contact and visual heading in one snapshot.
		OSFLocomotionBlackboardV1 bb{};
		bb.engineFrameStamp = 777u;
		bb.havokWallContact = 1u;
		bb.havokCapsuleRadiusM = 0.34f;
		bb.havokWallNormal[0] = 0.0f;
		bb.havokWallNormal[1] = -1.0f;
		bb.havokWallNormal[2] = 0.0f;
		bb.visualHeadingRad = 0.65f;
		bus.PublishBlackboard(bb);

		OSFLocomotionBlackboardV1 fullOut{};
		fullOut.structSize = static_cast<uint32_t>(sizeof(OSFLocomotionBlackboardV1));
		EXPECT(bus.CopyBlackboard(&fullOut));
		EXPECT(fullOut.structSize == sizeof(OSFLocomotionBlackboardV1));
		EXPECT(fullOut.engineFrameStamp == 777u);
		EXPECT(fullOut.havokWallContact == 1u);
		EXPECT(std::abs(fullOut.havokCapsuleRadiusM - 0.34f) < 1e-4f);
		EXPECT(std::abs(fullOut.havokWallNormal[1] - (-1.0f)) < 1e-4f);
		EXPECT(std::abs(fullOut.visualHeadingRad - 0.65f) < 1e-4f);

		// Reject incorrect sizes without writing a partial snapshot.
		for (auto size : { 0u, static_cast<uint32_t>(offsetof(OSFLocomotionBlackboardV1, havokWallNormal)),
		                   static_cast<uint32_t>(sizeof(fullOut) + 1) }) {
			OSFLocomotionBlackboardV1 out{ .structSize = size };
			EXPECT(!bus.CopyBlackboard(&out));
			EXPECT(out.structSize == size && out.engineFrameStamp == 0);
		}
	}

	void TestDuplicateComposeAndLosingDriveAndGraphVarRetries()
	{
		// 1. Duplicate same-frame compose pass must NEVER overwrite Character Bus velocity/gravity/landing state.
		{
			API::CharacterBusCore bus;
			OSFLocomotionBlackboardV1 realBb{};
			OSFLocomotionBlackboardV1 replay{};
			EXPECT(bus.BeginCompose(MsToNs(10), false, true, 4200, replay));
			realBb.simDtSec = 1.0f / 60.0f;
			realBb.engineFrameStamp = 4200u;
			realBb.capsuleVel[0] = 2.4f;
			realBb.capsuleVel[1] = 3.9f;
			realBb.capsuleVel[2] = -6.5f;
			realBb.horizontalSpeedMps = 4.58f;
			realBb.gravityScaleG = 0.38f;
			realBb.landingImpactSpeedMps = 7.4f;
			realBb.gait = kOSFGait_Run;
			realBb.extFlags2 = kOSFBBExt2_JustTouchedDown | kOSFBBExt2_HeavyLanding;
			EXPECT(bus.PublishBlackboardForFrame(realBb, /*hasFrameStamp=*/true, /*isDuplicatePass=*/false));

			EXPECT(!bus.BeginCompose(MsToNs(11), false, false, 0, replay));
			EXPECT(!bus.BeginCompose(MsToNs(14), false, true, 4200, replay));
			EXPECT(replay.simDtSec == 0.0f && (replay.extFlags2 & kOSFBBExt2_JustTouchedDown) == 0u);
			EXPECT(replay.horizontalSpeedMps == realBb.horizontalSpeedMps && replay.gravityScaleG == realBb.gravityScaleG);
			EXPECT(!bus.BeginCompose(MsToNs(15), true, true, 4200, replay));
			EXPECT(bus.BeginCompose(MsToNs(16), false, true, 4200, replay));

			// Same-frame shadow/reflection pass with zeroed defaults must be rejected.
			OSFLocomotionBlackboardV1 dupBb{};
			dupBb.engineFrameStamp = 4200u;
			dupBb.gravityScaleG = 1.0f;
			EXPECT(!bus.PublishBlackboardForFrame(dupBb, /*hasFrameStamp=*/true, /*isDuplicatePass=*/false));
			// Sub-2ms duplicate pass without engineFrameStamp must also be rejected.
			EXPECT(!bus.PublishBlackboardForFrame(dupBb, /*hasFrameStamp=*/false, /*isDuplicatePass=*/true));

			OSFLocomotionBlackboardV1 readBack{};
			readBack.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			EXPECT(bus.CopyBlackboard(&readBack));
			EXPECT(std::abs(readBack.capsuleVel[0] - 2.4f) < 1e-4f);
			EXPECT(std::abs(readBack.capsuleVel[1] - 3.9f) < 1e-4f);
			EXPECT(std::abs(readBack.gravityScaleG - 0.38f) < 1e-4f);
			EXPECT(std::abs(readBack.landingImpactSpeedMps - 7.4f) < 1e-4f);
			EXPECT((readBack.extFlags2 & kOSFBBExt2_JustTouchedDown) != 0u);
			EXPECT((readBack.extFlags2 & kOSFBBExt2_HeavyLanding) != 0u);
			EXPECT(readBack.gait == kOSFGait_Run);

			// Next real frame advances cleanly.
			OSFLocomotionBlackboardV1 nextBb{};
			nextBb.engineFrameStamp = 4201u;
			nextBb.horizontalSpeedMps = 1.5f;
			nextBb.gravityScaleG = 0.38f;
			EXPECT(bus.PublishBlackboardForFrame(nextBb, /*hasFrameStamp=*/true, /*isDuplicatePass=*/false));
			EXPECT(bus.CopyBlackboard(&readBack));
			EXPECT(readBack.engineFrameStamp == 4201u);
			EXPECT(std::abs(readBack.horizontalSpeedMps - 1.5f) < 1e-4f);

			// Paused pass clears frame-stamp dedup so unpausing on the same stamp still publishes fresh.
			OSFLocomotionBlackboardV1 pauseBb = readBack;
			pauseBb.extFlags |= kOSFBBExt_Paused;
			bus.PublishBlackboard(pauseBb);
			OSFLocomotionBlackboardV1 unpauseBb = nextBb;
			unpauseBb.horizontalSpeedMps = 2.8f;
			EXPECT(bus.PublishBlackboardForFrame(unpauseBb, /*hasFrameStamp=*/true, /*isDuplicatePass=*/false));
			EXPECT(bus.CopyBlackboard(&readBack));
			EXPECT(std::abs(readBack.horizontalSpeedMps - 2.8f) < 1e-4f);
		}

		// 2. External movement drives must NEVER inherit exit velocity from a losing/superseded request.
		{
			API::CharacterBusCore bus;
			const std::uint64_t t0 = MsToNs(200'000);

			// Case A: high-priority non-seeding drive + low-priority seeding drive expire together.
			OSFMovementDriveV1 lowSeed{};
			lowSeed.structSize = sizeof(OSFMovementDriveV1);
			lowSeed.flags = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_SeedExitVelocity;
			lowSeed.priority = 50;
			lowSeed.ttlMs = 100u;
			lowSeed.velWorld[0] = 0.0f;
			lowSeed.velWorld[1] = 9.5f;

			OSFMovementDriveV1 highNoSeed{};
			highNoSeed.structSize = sizeof(OSFMovementDriveV1);
			highNoSeed.flags = kOSFMoveDrive_OverrideXY;  // intentionally no SeedExitVelocity
			highNoSeed.priority = 100;
			highNoSeed.ttlMs = 100u;
			highNoSeed.velWorld[0] = 0.0f;
			highNoSeed.velWorld[1] = 0.0f;

			const auto hLowA = bus.SubmitMovementDrive(&lowSeed, t0);
			const auto hHighA = bus.SubmitMovementDrive(&highNoSeed, t0);
			EXPECT(hLowA != OSF_LOCOMOTION_INVALID_HANDLE && hHighA != OSF_LOCOMOTION_INVALID_HANDLE);
			EXPECT(bus.QueryActiveMovementDrive(t0 + MsToNs(16)).priority == 100);
			// Both expire together -> winning high-priority drive had NO SeedExitVelocity -> must NOT seed 9.5 m/s!
			EXPECT(!bus.QueryActiveMovementDrive(t0 + MsToNs(150)).active);
			EXPECT(!bus.ConsumePendingExitVelocity(t0 + MsToNs(150)).hasVelocity);

			// Case B: high-priority drive released, then low-priority drive released before driving a single tick.
			const auto hLowB = bus.SubmitMovementDrive(&lowSeed, t0 + MsToNs(200));
			const auto hHighB = bus.SubmitMovementDrive(&highNoSeed, t0 + MsToNs(200));
			EXPECT(bus.QueryActiveMovementDrive(t0 + MsToNs(216)).priority == 100);
			EXPECT(bus.ReleaseMovementDrive(hHighB, t0 + MsToNs(217)));
			// A blackboard or camera query sees the winner but cannot grant it momentum.
			EXPECT(bus.QueryActiveMovementDrive(t0 + MsToNs(217)).priority == 50);
			EXPECT(bus.ReleaseMovementDrive(hLowB, t0 + MsToNs(218)));
			EXPECT(!bus.ConsumePendingExitVelocity(t0 + MsToNs(218)).hasVelocity);

			// Case C: both have SeedExitVelocity and expire together -> winning high-priority velocity seeds, not loser.
			OSFMovementDriveV1 highSeed = highNoSeed;
			highSeed.flags = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_SeedExitVelocity;
			highSeed.velWorld[0] = 4.2f;
			highSeed.velWorld[1] = 1.1f;
			const auto hLowC = bus.SubmitMovementDrive(&lowSeed, t0 + MsToNs(400));
			const auto hHighC = bus.SubmitMovementDrive(&highSeed, t0 + MsToNs(400));
			EXPECT(hLowC != OSF_LOCOMOTION_INVALID_HANDLE && hHighC != OSF_LOCOMOTION_INVALID_HANDLE);
			EXPECT(bus.QueryActiveMovementDrive(t0 + MsToNs(416)).priority == 100);
			EXPECT(!bus.QueryActiveMovementDrive(t0 + MsToNs(550)).active);
			const auto exitC = bus.ConsumePendingExitVelocity(t0 + MsToNs(550));
			EXPECT(exitC.hasVelocity);
			EXPECT(std::abs(exitC.velX - 4.2f) < 1e-4f && std::abs(exitC.velY - 1.1f) < 1e-4f);

			const auto hNext = bus.SubmitMovementDrive(&highSeed, t0 + MsToNs(600));
			EXPECT(bus.ReleaseMovementDrive(hNext, t0 + MsToNs(620)));
			EXPECT(bus.ConsumePendingExitVelocity(t0 + MsToNs(660)).hasVelocity);
			EXPECT(!bus.ConsumePendingExitVelocity(t0 + MsToNs(661)).hasVelocity);
			EXPECT(bus.SubmitMovementDrive(&highSeed, t0 + MsToNs(700)) != 0);
			EXPECT(!bus.QueryActiveMovementDrive(t0 + MsToNs(1200)).active);
			EXPECT(!bus.ConsumePendingExitVelocity(t0 + MsToNs(1200)).hasVelocity);

			float hint = 0.0f;
			bus.SetPoseHandoffBlend(0.09f, 0.44f, 50, t0);
			bus.SetPoseHandoffBlend(0.11f, -1.0f, 50, t0 + MsToNs(100));
			EXPECT(!bus.ConsumeExitBlendSec(t0 + MsToNs(110), hint));
			EXPECT(bus.ConsumeEntryBlendSec(t0 + MsToNs(110), hint) && std::abs(hint - 0.11f) < 1e-5f);
			bus.SetPoseHandoffBlend(0.09f, 0.44f, 50, t0 + MsToNs(120));
			bus.SetPoseHandoffBlend(-1.0f, 0.22f, 50, t0 + MsToNs(121));
			EXPECT(!bus.ConsumeEntryBlendSec(t0 + MsToNs(122), hint));
		}

		// 3. GraphVarCache sparse/throttled polling must never phase-lock permanently on kAbsent slots.
		{
			struct FakeGraphHolder
			{
				bool         present = false;
				float        gravity = 0.16f;
				std::int32_t syncGravity = 1;
				std::int32_t syncSwim = 2;

				bool GetGraphVariableImplBool(int, bool&) const noexcept { return false; }
				bool GetGraphVariableImplFloat(int id, float& out) const noexcept
				{
					if (!present || id != 6) return false;
					out = gravity;
					return true;
				}
				bool GetGraphVariableImplInt(int id, std::int32_t& out) const noexcept
				{
					if (!present) return false;
					if (id == 9) { out = syncGravity; return true; }
					if (id == 11) { out = syncSwim; return true; }
					return false;
				}
			};

			// Test with TelemetryObserver's exact slot indices (6, 9, 11) and exact outer poll modulos
			// (gvFrame % 16 == 0, gvFrame % 8 == 0, gvFrame % 8 == 1) EVEN when absentPeriod == 16!
			Telemetry::GraphVarCache<16> cache;
			FakeGraphHolder holder{};
			bool recoveredGravity = false;
			bool recoveredSyncGrav = false;
			bool recoveredSyncSwim = false;

			for (int step = 0; step < 96; ++step) {
				const std::uint32_t f = cache.NextFrame();
				if (step == 16) {
					holder.present = true;
				}
				if ((f & 15u) == 0u) {
					float fv = 0.0f;
					if (cache.ReadFloat(6u, holder, 6, fv, f, /*forceProbe=*/false, 16u) && std::abs(fv - 0.16f) < 1e-4f) {
						recoveredGravity = true;
					}
				}
				if ((f & 7u) == 0u) {
					std::int32_t iv = 0;
					if (cache.ReadInt(9u, holder, 9, iv, f, /*forceProbe=*/false, 16u) && iv == 1) {
						recoveredSyncGrav = true;
					}
				}
				if ((f & 7u) == 1u) {
					std::int32_t iv = 0;
					if (cache.ReadInt(11u, holder, 11, iv, f, /*forceProbe=*/false, 16u) && iv == 2) {
						recoveredSyncSwim = true;
					}
				}
			}
			EXPECT(recoveredGravity);
			EXPECT(recoveredSyncGrav);
			EXPECT(recoveredSyncSwim);
		}
	}

	void TestSurfaceModifiers()
	{
		API::CharacterBusCore bus;
		const auto t = MsToNs(10'000);
		EXPECT(!bus.QuerySurfaceModifier(t).active);
		OSFSurfaceModifierV1 plain{ .structSize = sizeof(plain), .ttlMs = 200, .speedMultiplier = 0.5f };
		EXPECT(!bus.SubmitSurfaceModifier(nullptr, t));
		auto bad = plain;
		bad.structSize--;
		EXPECT(!bus.SubmitSurfaceModifier(&bad, t));
		bad = plain;
		bad.turnMultiplier = std::numeric_limits<float>::quiet_NaN();
		EXPECT(!bus.SubmitSurfaceModifier(&bad, t));
		bad = plain;
		std::memset(bad.context, 'a', sizeof(bad.context));
		EXPECT(!bus.SubmitSurfaceModifier(&bad, t));
		bad = plain;
		std::memcpy(bad.context, "bad..key", sizeof("bad..key"));
		EXPECT(!bus.SubmitSurfaceModifier(&bad, t));

		const auto a = bus.SubmitSurfaceModifier(&plain, t);
		auto snap = bus.QuerySurfaceModifier(t);
		EXPECT(a && snap.active && snap.context.View().empty());
		EXPECT(snap.motion.walk == .5f && snap.motion.jog == .5f && snap.motion.sprint == .5f);
		EXPECT(snap.motion.accel == 1 && snap.motion.turn == 1 && snap.motion.brake == 1);

		OSFSurfaceModifierV1 mud{ .structSize = sizeof(mud), .priority = 10, .speedMultiplier = .8f,
			.jogMultiplier = .45f, .sprintMultiplier = .1f, .accelMultiplier = .65f,
			.turnMultiplier = .85f, .brakeMultiplier = 1.5f, .context = "DynamicMud.Deep" };
		const auto b = bus.SubmitSurfaceModifier(&mud, t);
		mud.context[0] = 'X';  // caller storage is never borrowed
		snap = bus.QuerySurfaceModifier(t);
		EXPECT(b && snap.context.View() == "dynamicmud.deep");
		EXPECT(snap.motion.walk == .5f && snap.motion.jog == .45f && snap.motion.sprint == .30f);
		EXPECT(snap.motion.accel == .65f && snap.motion.turn == .85f && snap.motion.brake == 1.5f);
		OSFSurfaceModifierV1 other{ .structSize = sizeof(other), .ttlMs = 1, .priority = 10,
			.turnMultiplier = .6f, .brakeMultiplier = 5, .context = "Sand.Dune" };
		const auto c = bus.SubmitSurfaceModifier(&other, t);
		EXPECT(c && bus.QuerySurfaceModifier(t).context.View() == "dynamicmud.deep");
		other.priority++;
		EXPECT(bus.UpdateSurfaceModifier(c, &other, t));
		EXPECT(!bus.UpdateSurfaceModifier(c, &bad, t));
		snap = bus.QuerySurfaceModifier(t);
		EXPECT(snap.context.View() == "sand.dune" && snap.motion.turn == .6f && snap.motion.brake == 3);
		EXPECT(!bus.UpdateSurfaceModifier(c, &other, t + MsToNs(50)));
		EXPECT(bus.QuerySurfaceModifier(t + MsToNs(50)).context.View() == "dynamicmud.deep");
		EXPECT(!bus.UpdateSurfaceModifier(a, &plain, t + MsToNs(200)));
		EXPECT(bus.QuerySurfaceModifier(t + MsToNs(200)).motion.walk == .8f);
		EXPECT(!bus.QuerySurfaceModifier(t + MsToNs(300)).active);

		const auto now = t + MsToNs(500);
		for (std::size_t i = 0; i < bus.kMaxSurfaceModifiers; ++i)
			EXPECT(bus.SubmitSurfaceModifier(&plain, now));
		EXPECT(!bus.SubmitSurfaceModifier(&plain, now));
		const auto replacement = bus.SubmitSurfaceModifier(&other, now + MsToNs(200));
		EXPECT(replacement && bus.ReleaseSurfaceModifier(replacement));
		EXPECT(!bus.ReleaseSurfaceModifier(replacement));
		const auto fresh = bus.SubmitSurfaceModifier(&other, now + MsToNs(200));
		bus.OnWorldReset();
		EXPECT(fresh && !bus.QuerySurfaceModifier(now + MsToNs(201)).active);
		EXPECT(!bus.UpdateSurfaceModifier(fresh, &other, now + MsToNs(201)));
	}

	void TestLookTargets()
	{
		API::CharacterBusCore bus;
		const auto t = MsToNs(20'000);
		EXPECT(!bus.QueryLookTarget(t).active);

		// Validation rejects null, undersized, unknown mode, negative or NaN values.
		OSFLookTargetV1 validWorld{};
		validWorld.structSize = sizeof(validWorld);
		validWorld.mode = kOSFLookTarget_WorldPosition;
		validWorld.priority = 10;
		validWorld.ttlMs = 200u;
		validWorld.weight = 0.85f;
		validWorld.targetWorld[0] = 2.0f;
		validWorld.targetWorld[1] = 2.0f;
		validWorld.targetWorld[2] = 1.80f;

		EXPECT(!bus.SubmitLookTarget(nullptr, t));
		auto bad = validWorld;
		bad.structSize--;
		EXPECT(!bus.SubmitLookTarget(&bad, t));
		bad = validWorld;
		bad.mode = kOSFLookTarget_None;
		EXPECT(!bus.SubmitLookTarget(&bad, t));
		bad = validWorld;
		bad.mode = 99u;
		EXPECT(!bus.SubmitLookTarget(&bad, t));
		bad = validWorld;
		bad.weight = -0.1f;
		EXPECT(!bus.SubmitLookTarget(&bad, t));
		bad = validWorld;
		bad.weight = std::numeric_limits<float>::quiet_NaN();
		EXPECT(!bus.SubmitLookTarget(&bad, t));
		bad = validWorld;
		bad.targetWorld[2] = std::numeric_limits<float>::infinity();
		EXPECT(!bus.SubmitLookTarget(&bad, t));

		OSFLookTargetV1 badAng{};
		badAng.structSize = sizeof(badAng);
		badAng.mode = kOSFLookTarget_RelativeAngles;
		badAng.weight = 0.5f;
		badAng.yawRad = std::numeric_limits<float>::quiet_NaN();
		EXPECT(!bus.SubmitLookTarget(&badAng, t));

		// Zero weight keeps handle alive without preempting lower-priority active targets.
		OSFLookTargetV1 dormantHigh = validWorld;
		dormantHigh.priority = 50;
		dormantHigh.weight = 0.0f;
		const auto hDormant = bus.SubmitLookTarget(&dormantHigh, t);
		EXPECT(hDormant != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(!bus.QueryLookTarget(t).active);

		const auto hWorld = bus.SubmitLookTarget(&validWorld, t);
		auto snap = bus.QueryLookTarget(t);
		EXPECT(hWorld && snap.active && snap.priority == 10 && std::abs(snap.weight - 0.85f) < 1e-5f);

		// Tie-breaking favors oldest live handle; promoting priority wins; invalid update preserves existing entry.
		OSFLookTargetV1 rel{};
		rel.structSize = sizeof(rel);
		rel.mode = kOSFLookTarget_RelativeAngles;
		rel.priority = 10;
		rel.ttlMs = 1u;  // clamps to 50 ms
		rel.weight = 1.5f;  // clamps to 1.0
		rel.yawRad = -0.5f;
		rel.pitchRad = 0.2f;
		const auto hRel = bus.SubmitLookTarget(&rel, t);
		EXPECT(hRel && bus.QueryLookTarget(t).mode == kOSFLookTarget_WorldPosition);
		rel.priority = 20;
		EXPECT(bus.UpdateLookTarget(hRel, &rel, t));
		EXPECT(!bus.UpdateLookTarget(hRel, &bad, t));
		snap = bus.QueryLookTarget(t);
		EXPECT(snap.active && snap.mode == kOSFLookTarget_RelativeAngles && std::abs(snap.weight - 1.0f) < 1e-5f);

		// Ramping dormant high-priority handle above zero preempts immediately.
		dormantHigh.weight = 0.7f;
		EXPECT(bus.UpdateLookTarget(hDormant, &dormantHigh, t));
		EXPECT(bus.QueryLookTarget(t).priority == 50);
		EXPECT(bus.ReleaseLookTarget(hDormant));
		EXPECT(!bus.ReleaseLookTarget(hDormant));

		// Expiry falls back cleanly (hRel expires at +50 ms, hWorld at +200 ms).
		EXPECT(!bus.UpdateLookTarget(hRel, &rel, t + MsToNs(50)));
		EXPECT(bus.QueryLookTarget(t + MsToNs(50)).mode == kOSFLookTarget_WorldPosition);
		EXPECT(!bus.QueryLookTarget(t + MsToNs(200)).active);

		// Cooperative look targets NEVER conflict with exclusive full-body actions.
		const auto owner = bus.RegisterActionOwner([](const OSFActionInterruptedV1*, void*) {}, nullptr);
		const auto hCoop = bus.SubmitLookTarget(&validWorld, t + MsToNs(300));
		OSFActionRequestV1 actReq{ sizeof(actReq), kOSFActionPriority_Traversal, 150, 0, -1, -1 };
		const auto hAct = bus.AcquireAction(owner, &actReq, nullptr, t + MsToNs(300));
		EXPECT(hCoop && hAct);
		EXPECT(bus.SubmitLookTarget(&rel, t + MsToNs(300)) != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.ReleaseAction(hAct, true, t + MsToNs(310)));
		EXPECT(bus.UnregisterActionOwner(owner));

		// Capacity limit (16 slots), expiry reclamation, and world reset cleanup.
		const auto tCap = t + MsToNs(1000);
		bus.OnWorldReset();
		for (std::size_t i = 0; i < bus.kMaxLookTargets; ++i) {
			EXPECT(bus.SubmitLookTarget(&validWorld, tCap) != OSF_LOCOMOTION_INVALID_HANDLE);
		}
		EXPECT(!bus.SubmitLookTarget(&validWorld, tCap));
		const auto hFresh = bus.SubmitLookTarget(&validWorld, tCap + MsToNs(200));
		EXPECT(hFresh != OSF_LOCOMOTION_INVALID_HANDLE);
		bus.OnWorldReset();
		EXPECT(!bus.QueryLookTarget(tCap + MsToNs(201)).active);
		EXPECT(!bus.UpdateLookTarget(hFresh, &validWorld, tCap + MsToNs(201)));

		// ResolveLookTarget projection geometry: WorldPosition, WorldAngles, RelativeAngles,
		// crouch eye height, close-range fade, overhead yaw attenuation, and rear-hemisphere fade.
		const float cap[3]{ 0.0f, 0.0f, 0.0f };
		{
			API::LookTargetSnapshot s{};
			s.active = true;
			s.mode = kOSFLookTarget_WorldPosition;
			s.weight = 0.9f;
			s.targetWorld[0] = 2.0f;
			s.targetWorld[1] = 2.0f;
			s.targetWorld[2] = 1.56f;  // exact standing eye level, +45 deg right
			const auto stand = API::ResolveLookTarget(s, cap, /*isCrouching=*/false, 0.0f);
			EXPECT(stand.active && std::abs(stand.yawDeg - 45.0f) < 0.2f && std::abs(stand.pitchDeg) < 0.2f);
			EXPECT(std::abs(stand.weight - 0.9f) < 1e-4f);

			// Same point while crouched (eyeZ = 1.05 m) tilts pitch upward.
			const auto crouch = API::ResolveLookTarget(s, cap, /*isCrouching=*/true, 0.0f);
			EXPECT(crouch.active && crouch.pitchDeg > 8.0f && crouch.pitchDeg < 13.0f);

			// Turning body +90 deg CW puts (2, 2) at -45 deg left of visual forward.
			const auto turned = API::ResolveLookTarget(s, cap, false, Math::kPi * 0.5f);
			EXPECT(turned.active && std::abs(turned.yawDeg - (-45.0f)) < 0.2f);

			// Behind the back (+140 deg) fades completely to inactive (no rear-seam snap).
			s.targetWorld[0] = 1.0f;
			s.targetWorld[1] = -1.5f;
			EXPECT(!API::ResolveLookTarget(s, cap, false, 0.0f).active);

			// Inside transition cone (~112.5 deg) fades smoothly to partial weight.
			s.targetWorld[0] = 2.0f;
			s.targetWorld[1] = -0.828f;
			const auto edge = API::ResolveLookTarget(s, cap, false, 0.0f);
			EXPECT(edge.active && edge.weight > 0.2f && edge.weight < 0.7f && edge.yawDeg <= 90.0f);

			// Practically inside the player's head (< 0.25 m) fades to inactive.
			s.targetWorld[0] = 0.05f;
			s.targetWorld[1] = 0.05f;
			s.targetWorld[2] = 1.56f;
			EXPECT(!API::ResolveLookTarget(s, cap, false, 0.0f).active);

			// Directly overhead keeps upward pitch while attenuating unstable yaw to 0.
			s.targetWorld[0] = 0.02f;
			s.targetWorld[1] = 0.02f;
			s.targetWorld[2] = 3.56f;
			const auto overhead = API::ResolveLookTarget(s, cap, false, 0.0f);
			EXPECT(overhead.active && std::abs(overhead.yawDeg) < 1e-3f && overhead.pitchDeg > 45.0f);
		}
		{
			API::LookTargetSnapshot s{};
			s.active = true;
			s.mode = kOSFLookTarget_WorldAngles;
			s.weight = 0.8f;
			s.yawRad = 1.0f;
			s.pitchRad = -0.25f;
			const auto out = API::ResolveLookTarget(s, cap, false, 0.5f);
			EXPECT(out.active && std::abs(out.yawDeg - (0.5f * Math::kRadToDeg)) < 0.2f);
			EXPECT(std::abs(out.pitchDeg - (-0.25f * Math::kRadToDeg)) < 0.2f);
			// Facing opposite direction fades out.
			EXPECT(!API::ResolveLookTarget(s, cap, false, 1.0f + Math::kPi).active);
		}
		{
			API::LookTargetSnapshot s{};
			s.active = true;
			s.mode = kOSFLookTarget_RelativeAngles;
			s.weight = 0.75f;
			s.yawRad = 2.0f;    // clamps to +90 deg
			s.pitchRad = -1.5f; // clamps to -55 deg
			const auto out = API::ResolveLookTarget(s, cap, false, 1.23f);
			EXPECT(out.active && std::abs(out.yawDeg - 90.0f) < 1e-3f && std::abs(out.pitchDeg - (-55.0f)) < 1e-3f);
			EXPECT(std::abs(out.weight - 0.75f) < 1e-4f);
		}
	}
}

int main()
{
	TestLeaseLifecycleAndWorldReset();
	TestDriveStep();
	TestMeleeFacing();
	TestMeleeStep();
	TestLightTravel();
	TestBusVersion();
	TestFirstPersonPoseLease();
	TestExclusiveActions();
	TestActionCallbackLifetime();
	TestConcurrentActions();
	TestBlinkTeleportCarryAndSmoothMover();
	TestParkourMovementDrivesAndExitVelocity();
	TestPoseHandoffBlendHints();
	TestBlackboardAndThreeStagePoseLayers();
	TestMovementGraph();
	TestGraphEventListeners();
	TestDispatchRemoval<true>();
	TestDispatchRemoval<false>();
	TestLeaseChangesDuringReplay();
	TestAirborneAerialCompatYields();
	TestMantleTakeoverAndBlackboard();
	TestDuplicateComposeAndLosingDriveAndGraphVarRetries();
	TestSurfaceModifiers();
	TestLookTargets();

	if (g_failures > 0) {
		std::fprintf(stderr, "CharacterBusTest FAILED (%d failure(s))\n", g_failures);
		return EXIT_FAILURE;
	}
	std::printf("CharacterBusTest PASSED (leases, blink carry, movement drives, pose handoff, 3-stage pose layers, graph events, aerial yields, mantle takeover, surfaces, look targets)\n");
	return EXIT_SUCCESS;
}
