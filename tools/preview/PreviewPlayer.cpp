#include "PreviewPlayer.h"

#include "Math/JointMath.h"
#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace OSF::Locomotion::Offline
{
	using namespace Animation;
	using Math::PoseJoint;

	namespace
	{
		[[nodiscard]] Config::FeelProfile Settings()
		{
			Config::Preferences defaults{};
			return defaults.Resolve();
		}
	}

	PreviewPlayer::PreviewPlayer(const PlayerAssets& assets)
		: m_assets(assets)
		, m_joints(JointsByName(assets.holstered.Clips()))
		, m_armChain(ArmChain(m_joints, assets.holstered.Clips()))
		, m_body(assets.holstered, Settings(), 0.0f, 0.0f, 0.0f, assets.hasWeapon ? &assets.combat : nullptr)
	{
		m_body.footing.hills = assets.hills;
		if (assets.female) m_arms = ArmClearanceController::Config::Female();
		const auto find = [&](std::string_view name) { return m_joints.at(std::string(name)); };
		m_upperBody = {
			.com = find("com"),
			.hips = find("c_hips"),
			.spine = m_armChain.spine,
			.head = { find("c_neck"), find("c_neck1"), find("c_head") },
		};
		if (!assets.hasWeapon) return;

		const auto lower = LowerJoints(assets.holstered.Clips());
		m_isLower.resize(m_joints.size());
		m_isDriven.resize(m_joints.size());
		for (const auto joint : lower) m_isLower[joint] = 1;
		std::vector<std::uint16_t> hipsAndLegs, aboveHips;
		for (const auto& [name, joint] : m_joints) {
			if (!IsDrivenLocomotionBoneName(name)) continue;
			m_isDriven[joint] = 1;
			(IsLowerBodyBoneName(name) ? hipsAndLegs : aboveHips).push_back(static_cast<std::uint16_t>(joint));
		}
		std::ranges::sort(hipsAndLegs);
		std::ranges::sort(aboveHips);
		m_hipsAndLegs.Bind(hipsAndLegs);
		m_aboveHips.Bind(aboveHips);
		m_waist = {
			.com = find("com"), .hips = find("c_hips"), .waist = find("c_waist"),
			.spine0 = find("c_spine"), .spine1 = find("c_spine1"), .spine2 = find("c_spine2"), .chest = find("c_chest"),
		};
		const auto& rest = assets.holstered.Clips().restPose;
		float       hipsRest[4];
		Math::QuatMul(rest[m_upperBody.com].rot, rest[m_upperBody.hips].rot, hipsRest);
		m_torsoLean.Bind({ .body = m_upperBody, .arms = m_armChain, .waist = m_waist.waist }, hipsRest);
		std::ranges::transform(WeaponCarry::kBoneNames, m_carryJoints.begin(), [&](std::string_view name) { return static_cast<std::size_t>(find(name)); });
		m_handOver.BindSkeleton(m_joints.size());
		m_strides.Resize(m_joints.size());
		m_weapon = std::make_unique<StarfieldWeapon>(assets.weapon, lower, assets.armedRun);
	}

	void PreviewPlayer::Step(const Input& in, std::vector<char>& out)
	{
		m_timeSec += in.dt;
		const bool jump = (in.flags & kJump) != 0;
		BodyInput body{
			.timeSec = m_timeSec,
			.dt = in.dt,
			.moveX = in.moveX,
			.moveY = in.moveY,
			.cameraYaw = in.cameraYaw,
			.sprint = (in.flags & kSprint) != 0,
			.walk = (in.flags & kWalk) != 0,
			.crouch = (in.flags & kCrouch) != 0,
			.jump = jump && !m_jumpHeld,
		};
		m_jumpHeld = jump;
		const auto mode = m_weapon ? UseWeapon(in, body) : m_body.Mode();
		m_body.Move(body);
		if (m_weapon) {
			const float target = m_body.move.targetSpeed;
			// The mod tells Starfield its own pace. A lowered pistol keeps the run, which holds it best.
			const bool matched = m_weapon->Grip() != WeaponGrip::kPistol && target > 0.0f;
			const float told = body.strafing ? m_body.strafeMps : matched ? std::min(body.nativeSpeedMps, target) : body.nativeSpeedMps;
			const float facing = body.strafing ? Math::WrapPi(in.cameraYaw + std::atan2(in.moveX, in.moveY) - m_body.heading) : 0.0f;
			m_weapon->SetTravel(told, facing, m_body.sprinting);
			const bool active = m_body.selection->mode == DriveMode::kActive;
			const bool newBank = mode != m_body.Mode();
			if (newBank) SwitchBank(mode);
			const auto plan = PlanArms({
				.lowerBodyOnly = IsLowerBodyOnlyBankMode(mode),
				.yielded = m_yield.YieldsUpperBody(),
				.striking = m_weapon->Aimed() && m_weapon->Grip() >= WeaponGrip::kMelee,
				.busy = m_armsBusy,
				.holstering = m_weapon->State() > kWeaponDrawn,
				.carriesWeapon = WeaponDrawn() && Carried(),
				.heldStill = static_cast<std::uint8_t>(HeldInBothHands() ? 2 : HeldStill() ? 1 : 0),
			});
			if (active) {
				m_handOver.SetSource(plan, ArmsJump(plan.source, newBank, /*released=*/false, /*ownArmsShown=*/false),
					m_body.Pose(), m_body.selection->inertializer.History(), m_aboveHips);
			} else {
				m_handOver.Cut(plan.source);
			}
			m_body.entryHistory = active ? &m_strides : nullptr;
			m_body.entryJoints = active ? &m_hipsAndLegs : nullptr;
		}
		if (!m_body.Choose(m_weapon ? &m_starfieldFeet : nullptr)) throw std::runtime_error("clip selection gave no pose");
		Append(Place(in), out);
	}

	// Decides like the driver which clips play and who poses the arms.
	BankMode PreviewPlayer::UseWeapon(const Input& in, BodyInput& body)
	{
		auto& state = *m_body.selection;
		const auto& feel = m_body.feel;
		const bool hasInput = Movement::HasActiveMoveInput(std::hypot(in.moveX, in.moveY));
		m_weapon->Update({
			.nowSec = m_timeSec,
			.dt = in.dt,
			.out = (in.flags & kWeaponOut) != 0,
			.raised = (in.flags & kWeaponRaised) != 0,
			.aimed = (in.flags & kWeaponAimed) != 0,
			.moving = hasInput,
			.crouching = body.crouch,
			.airborne = m_body.jump.inAir,
		});
		m_starfieldFeet.Update(StarfieldJoints(), state.leftLegChain, state.rightLegChain, in.dt);

		const auto weaponState = m_weapon->State();
		const auto lowered = m_lowered360.Update({
			.nowSec = m_timeSec,
			.featureEnabled = feel.enableDirectional && feel.enableLoweredWeapon360,
			.inThirdPerson = true,
			.weaponState = weaponState,
			.fighting = m_fighting,
			.isWeaponLowered = m_weapon->Lowered(),
			.isAimingNative = m_weapon->Aimed(),
			.aimHeld = m_weapon->Aimed(),
		});
		body.snapAlign = lowered.combatSnapAlignActive;
		if (body.snapAlign && std::abs(Math::WrapPi(in.cameraYaw - m_body.heading)) <= 0.05f) {
			m_lowered360.NotifySnapAligned();
			body.snapAlign = false;
		}
		body.fighting = m_fighting = lowered.fighting;
		body.loweredWeapon = m_weapon->Drawn() && m_weapon->Lowered();
		body.nativeSpeedMps = m_weapon->SpeedMps(in.moveX, in.moveY, body.walk, body.sprint, body.crouch);

		const auto grip = m_weapon->Grip();
		const bool freeArms = m_weapon->Drawn() && (grip == WeaponGrip::kFists || (Carried() && lowered.active));
		m_armsBusy = weaponState != kWeaponDrawn || m_weapon->Aimed();
		m_yield = m_yieldGuard.Update({
			.nowSec = m_timeSec,
			.freeArms = freeArms,
			.armsBusy = m_armsBusy,
			.weaponAtRest = lowered.atRest || !Carried(),
			.armsSwinging = !body.crouch && !(HeldStill() && m_body.sprinting) &&
				(hasInput || state.trajectory.SmoothedSpeedXY() >= 0.25f),
		});
		body.armsHeld = m_yield.armsHeld;

		const auto gate = EvaluateBankGate({
			.driverEnabled = true,
			.enableMotionMatching = feel.enableMotionMatching,
			.enableCombatLocomotion = feel.enableCombatLocomotion,
			.directionalEnabled = feel.enableDirectional,
			.loweredWeapon360Active = lowered.active,
			.holsteredBankLoaded = true,
			.combatBankLoaded = true,
			.hasPlayer = true,
			.hasAuthVelocity = true,
			.isThirdPerson = true,
			.weaponState = weaponState,
			.freeArms = freeArms,
			.rawHasMoveInput = hasInput,
			.smoothedSpeedXY = state.trajectory.SmoothedSpeedXY(),
			.isSneaking = body.crouch,
		});
		body.strafing = IsStrafeBankMode(gate.movementMode);
		if (body.strafing) body.sprint = body.sprint && m_weapon->MaySprint(in.moveX, in.moveY);
		return gate.targetBankMode;
	}

	// As HandleBankModeTransition in the driver.
	void PreviewPlayer::SwitchBank(BankMode next)
	{
		auto& state = *m_body.selection;
		if (state.mode == DriveMode::kActive) {
			state.stackInertializer.Reset();
			state.blendStack.Reset();
			state.offsetRoot.Reset();
			m_leans.Reset();
			m_armClearance.Reset();
			state.turnPhase.Reset();
			state.idleBreak.Reset();
			state.footLock.SoftReleasePins();
			state.offsetRoot.SyncCapsuleHeading(m_body.heading);
			state.offsetRoot.SyncCapsulePosition(m_body.x, m_body.y);
			state.stopRotation = {};
			state.holsteredBank.airborne.OnYielded();
			state.combatBank.airborne.OnYielded();
			state.mode = DriveMode::kReleasing;
		}
		state.currentClip = -1;
		state.activeBankMode = next;
		state.poseHistory.valid = false;
		state.lastSearchSec = -1.0;
		state.lastSwitchSec = -1.0;
		state.prevStrafeReversal = false;
		state.prevStrafeCut90 = false;
		state.standTurnStalled = false;
		state.combatTurnGate.SyncHeading(m_body.heading);
	}

	GroundedPose PreviewPlayer::Place(const Input& in)
	{
		const auto selection = m_body.SelectionInput();
		auto& state = *m_body.selection;
		auto& pose = state.displayedPose;
		const auto& clip = m_body.Clip();
		const auto& sampled = m_body.sampled;
		if (m_weapon) {
			// The mod only moves the COM. Starfield places every other joint.
			for (std::size_t i = 1; i < pose.size(); ++i) {
				if (static_cast<int>(i) != m_upperBody.com) std::copy_n(StarfieldJoints()[i].pos, 3, pose[i].pos);
			}
		}
		if (selection.combatMode) ClampPelvis();
		(void)PlaceRoot(state, selection, m_body.query, clip, sampled);

		if (selection.lowerBodyOnly) {
			m_leans.Reset();
		} else {
			if (!selection.combatMode) {
				const float facing = state.offsetRoot.VisualWorldHeading(m_body.heading);
				const bool crouched = m_body.input.crouch;
				const auto& leans = m_body.feel.leanAndLook;
				m_leans.UpdateAndApply(pose, m_upperBody, facing,
					state.trajectory.SmoothedVelX(), state.trajectory.SmoothedVelY(), in.cameraYaw, in.cameraPitch,
					sampled.hasMoveInput ? sampled.desiredWorldYaw : facing, sampled.hasMoveInput, in.dt,
					crouched ? leans.Crouched() : leans, &m_assets.pack.leans,
					LeanWeight(m_body.airStep, m_body.query, clip, sampled), &m_assets.pack.aimOffset, crouched,
					m_body.airStep.isAirbornePose ? 0.45f : 1.0f, false, 0.0f, 0.0f, 0.0f, sampled.offsetRootCw);
			}
		}
		if (m_weapon) m_strides.Record(pose, in.dt, &m_hipsAndLegs);
		if (!selection.lowerBodyOnly) {
			if (m_assets.hills.slopeRad != 0.0f) LeanWithSlope(in.dt);
			m_armClearance.UpdateAndApply(pose, m_armChain, false, in.dt, m_arms, m_body.query.actualSpeedXY);
		}

		// Starfield's armed upper body rides on our hips.
		const bool airborne = m_body.airStep.isAirbornePose;
		const bool carries = selection.lowerBodyOnly || m_yield.armsHeld;
		if (m_weapon && !airborne) {
			(void)ApplyCombatCrouchComHeightLift(pose, state.leftLegChain, state.rightLegChain,
				StarfieldJoints()[m_upperBody.com].pos[2], m_crouchLift.Update(carries && selection.isSneaking, in.dt));
		}
		const auto ground = PlaceFeet(state, m_body.brake, selection, m_body.query, clip, sampled, false,
			m_assets.hills.slopeRad != 0.0f ? &m_body.footing : nullptr);
		if (m_weapon) {
			const float offset = m_hipBounce.Update(pose[m_upperBody.com].pos[2], StarfieldJoints()[m_upperBody.com].pos[2],
				carries && !selection.isSneaking && !airborne && !m_body.airStep.isLandingPose, in.dt);
			if (offset < -1e-4f) MoveHipsOverFeet(pose, state.leftLegChain, state.rightLegChain, offset);
			PlaceArms(in.dt);
		}
		m_shown = pose;
		if (m_weapon) ShowStarfieldArms();
		return ground;
	}

	void PreviewPlayer::LeanWithSlope(float dt)
	{
		auto& state = *m_body.selection;
		const auto& clip = m_body.Clip();
		const auto& normal = m_body.footing.normal;
		const auto& cfg = m_body.feel.bodyDynamics;
		const auto lean = m_slopeLean.Update({
			.dt = dt,
			.groundedActive = !m_body.airStep.isAirbornePose,
			.airbornePose = m_body.airStep.isAirbornePose,
			.isLandingPose = m_body.airStep.isLandingPose,
			.speedXY = m_body.query.actualSpeedXY,
			.velX = state.trajectory.SmoothedVelX(),
			.velY = state.trajectory.SmoothedVelY(),
			.visualWorldHeadingRad = state.offsetRoot.VisualWorldHeading(m_body.heading),
			.offsetRootYawCw = m_body.sampled.offsetRootCw,
			.isSprinting = m_body.query.sprintHeld,
			.isSneaking = m_body.input.crouch,
			.isTurn180 = clip.isTurn && clip.isTurn180,
			.travelSlopeRad = m_body.footing.estimator.SmoothedSlopeRad(),
			.hasGroundNormal = m_body.footing.hasNormal,
			.groundNormalWorld = { normal.x, normal.y, normal.z },
		}, cfg);
		GroundedBodyDynamicsController::ApplyToPose(state.displayedPose,
			{ .com = m_upperBody.com, .spine = m_upperBody.spine, .head = m_upperBody.head }, lean, false, cfg);
	}

	// Legs that stand turned from the view must not wring the waist.
	void PreviewPlayer::ClampPelvis()
	{
		auto& state = *m_body.selection;
		const auto& bank = state.combatBank;
		const auto& clip = m_body.Clip();
		const auto& sampled = m_body.sampled;
		if (m_body.input.snapAlign || sampled.entering || sampled.combatFreeOrbit || sampled.hasMoveInput || state.offsetRoot.TurnedByTravel() ||
			m_body.airStep.ownsPose || m_body.query.actualSpeedXY >= 0.30f || clip.isStop || clip.isMicroStep || !bank.hasIdleHipsRef) {
			return;
		}
		const float hipsCw = ComputeClipHipsYawDeltaCw(state.displayedPose[m_waist.com].rot, state.displayedPose[m_waist.hips].rot,
			m_body.input.crouch ? bank.crouchIdleHipsActorRef : bank.standIdleHipsActorRef);
		(void)state.offsetRoot.ClampCombatPelvisTwist(m_body.heading,
			m_body.input.loweredWeapon ? m_body.heading : m_body.input.cameraYaw, hipsCw, 0.84f);
	}

	void PreviewPlayer::PlaceArms(float dt)
	{
		auto& state = *m_body.selection;
		auto& pose = state.displayedPose;
		m_chestFacing.Update(state.activeBankMode, m_body.heading, state.offsetRoot.VisualWorldHeading(m_body.heading) - m_body.heading, dt);
		m_starfieldPose = StarfieldJoints();
		m_chestFacing.Turn(m_starfieldPose, pose, m_waist.com, m_waist.hips);
		const auto& starfield = m_starfieldPose;
		const auto source = m_handOver.Source();
		const bool bothHands = source == ArmSource::kHeldBoth;
		if (m_handOver.IsActive() || (source != ArmSource::kHeldRight && !bothHands)) m_weaponCarry.Reset();
		if (source == ArmSource::kHeldRight || bothHands) {
			WeaponCarry::Rotations arms;
			for (std::size_t i = 0; i < arms.size(); ++i) std::copy_n(starfield[m_carryJoints[i]].rot, 4, arms[i].begin());
			m_weaponCarry.Apply(pose, m_carryJoints, arms, bothHands, dt);
			m_weaponWeight.Apply(pose, m_armChain, {
				.headingRad = m_body.heading,
				.velX = state.trajectory.SmoothedVelX(),
				.velY = state.trajectory.SmoothedVelY(),
				.deltaTime = dt,
				.bothArms = bothHands,
			});
		} else {
			m_weaponWeight.Reset();
		}
		if (source == ArmSource::kStarfield) {
			ApplyUpperBodyPreservation(pose, starfield, m_waist, 0.30f);
			for (std::size_t i = 0; i < pose.size(); ++i) {
				if (m_isDriven[i] && !m_isLower[i]) pose[i] = starfield[i];
			}
			const bool aims = WeaponDrawn() && m_weapon->Grip() < WeaponGrip::kMelee;
			m_torsoLean.Apply(pose, starfield, !aims ? 0.0f : m_weapon->Aimed() ? TorsoLean::kAimedShare : TorsoLean::kShare, dt);
		} else if (source != ArmSource::kClip) {
			for (const auto& [name, joint] : m_joints) {
				if (IsFingerBoneName(name, 'r') || (bothHands && IsFingerBoneName(name, 'l'))) pose[joint] = starfield[joint];
			}
		}
		if (source != ArmSource::kStarfield) m_torsoLean.Reset();
		m_handOver.Apply(pose, dt);
		state.inertializer.RecordFinalDisplayedPose(pose, dt, &m_body.allJoints);
	}

	void PreviewPlayer::ShowStarfieldArms()
	{
		const auto& starfield = StarfieldJoints();
		for (std::size_t i = 0; i < m_shown.size(); ++i) {
			if (m_isLower[i]) continue;
			if (!(OwnArms() || m_torsoLean.Active()) || !m_isDriven[i]) m_shown[i] = starfield[i];
		}
	}

	// Starfield hangs the weapon from the chest and animates the hand to meet it. One that we carry follows our hand.
	PoseJoint PreviewPlayer::WeaponInHand() const
	{
		const auto& weapon = m_weapon->Pose().Weapon();
		if (!WeaponDrawn() || !(OwnArms() || m_torsoLean.Active())) return weapon;
		PoseJoint starfieldHand, shownHand;
		for (const int joint : { m_armChain.rClavicle, m_armChain.rBiceps, m_armChain.rForearm, m_armChain.rWrist }) {
			starfieldHand = Compose(starfieldHand, StarfieldJoints()[joint]);
			shownHand = Compose(shownHand, m_shown[joint]);
		}
		return Compose(shownHand, Relative(starfieldHand, weapon));
	}

	void PreviewPlayer::Append(const GroundedPose& ground, std::vector<char>& out)
	{
		const auto& state = *m_body.selection;
		const auto& sampled = m_body.sampled;
		const bool combat = IsStrafeBankMode(m_body.Mode());
		const Frame frame{
			.timeSec = static_cast<float>(m_timeSec),
			.x = m_body.x,
			.y = m_body.y,
			.z = m_body.jump.height,
			.heading = m_body.heading,
			.visualHeading = state.offsetRoot.VisualWorldHeading(m_body.heading),
			.speed = m_body.move.speed,
			.clipFrame = state.localTimeSec * m_body.Clip().fps,
			.playRate = state.playRate,
			.contactL = sampled.contactL,
			.contactR = sampled.contactR,
			.lockL = ground.ik.lockWeightL,
			.lockR = ground.ik.lockWeightR,
			.clip = state.currentClip + (combat ? static_cast<std::int32_t>(m_assets.holstered.Bindings().size()) : 0),
			.reason = static_cast<std::uint32_t>(sampled.switchReason),
			.flags = (sampled.SwitchedClip() ? kSwitchedClip : 0u) | (m_body.airStep.isAirbornePose ? kAirborne : 0u) |
				(WeaponDrawn() ? kWeaponShown : 0u) | (OwnArms() ? 0u : kStarfieldArms),
		};
		const auto parents = m_assets.holstered.Clips().skeleton->joint_parents();
		std::vector<PoseJoint> actor(m_shown.size());
		for (std::size_t i = 0; i < m_shown.size(); ++i) {
			actor[i] = parents[i] < 0 ? m_shown[i] : Compose(actor[static_cast<std::size_t>(parents[i])], m_shown[i]);
		}
		if (m_weapon) actor.push_back(Compose(actor[static_cast<std::size_t>(m_armChain.spine.back())], WeaponInHand()));
		m_actorPose.resize(actor.size());
		for (std::size_t i = 0; i < actor.size(); ++i) {
			std::copy_n(actor[i].rot, 4, m_actorPose[i].rot);
			std::copy_n(actor[i].pos, 3, m_actorPose[i].pos);
		}
		const auto append = [&](const void* data, std::size_t size) {
			const auto* bytes = static_cast<const char*>(data);
			out.insert(out.end(), bytes, bytes + size);
		};
		append(&frame, sizeof(frame));
		append(m_actorPose.data(), m_actorPose.size() * sizeof(JointPose));
	}
}
