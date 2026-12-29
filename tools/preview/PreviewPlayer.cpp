#include "PreviewPlayer.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string_view>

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

		[[nodiscard]] PoseJoint Compose(const PoseJoint& parent, const PoseJoint& local) noexcept
		{
			PoseJoint out;
			Math::QuatRotVec(parent.rot, local.pos, out.pos);
			for (int axis = 0; axis < 3; ++axis) out.pos[axis] += parent.pos[axis];
			Math::QuatMul(parent.rot, local.rot, out.rot);
			Math::QuatNormalize(out.rot);
			return out;
		}

		// The local transform for which Compose(parent, local) gives child.
		[[nodiscard]] PoseJoint Relative(const PoseJoint& parent, const PoseJoint& child) noexcept
		{
			const float back[4]{ -parent.rot[0], -parent.rot[1], -parent.rot[2], parent.rot[3] };
			const float offset[3]{ child.pos[0] - parent.pos[0], child.pos[1] - parent.pos[1], child.pos[2] - parent.pos[2] };
			PoseJoint out;
			Math::QuatRotVec(back, offset, out.pos);
			Math::QuatMul(back, child.rot, out.rot);
			return out;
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
		const auto find = [&](const char* name) { return m_joints.at(name); };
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
		for (const auto& [name, joint] : m_joints) {
			if (!IsDrivenLocomotionBoneName(name)) continue;
			m_isDriven[joint] = 1;
			if (!m_isLower[joint]) m_upperJoints.push_back(static_cast<std::uint16_t>(joint));
		}
		m_waist = {
			.com = find("com"), .hips = find("c_hips"), .waist = find("c_waist"),
			.spine0 = find("c_spine"), .spine1 = find("c_spine1"), .spine2 = find("c_spine2"), .chest = find("c_chest"),
		};
		m_gunArm = { static_cast<std::size_t>(find("r_wrist")), static_cast<std::size_t>(find("r_forearm")),
			static_cast<std::size_t>(find("r_biceps")), static_cast<std::size_t>(find("r_clavicle")) };
		m_release.BindSkeleton(m_joints.size());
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
			// The mod tells Starfield its own pace for lowered arms. A pistol keeps the run, which holds it best.
			const bool matched = !body.strafing && m_weapon->Grip() != WeaponGrip::kPistol && target > 0.0f;
			const float facing = body.strafing ? Math::WrapPi(in.cameraYaw + std::atan2(in.moveX, in.moveY) - m_body.heading) : 0.0f;
			m_weapon->SetTravel(matched ? std::min(body.nativeSpeedMps, target) : body.nativeSpeedMps, facing, m_body.sprinting);
			const bool active = m_body.selection->mode == DriveMode::kActive;
			if (mode != m_body.Mode()) SwitchBank(mode);
			if (active) HandOverArms();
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
			.isWeaponLowered = m_weapon->Lowered(),
			.isAimingNative = m_weapon->Aimed(),
			.aimHeld = m_weapon->Aimed(),
		});
		body.snapAlign = lowered.combatSnapAlignActive;
		if (body.snapAlign && std::abs(Math::WrapPi(in.cameraYaw - m_body.heading)) <= 0.05f) {
			m_lowered360.NotifySnapAligned();
			body.snapAlign = false;
		}
		body.drawCarry = m_drawCarry.Update(m_timeSec, weaponState, m_weapon->Lowered(), m_weapon->Aimed());
		body.loweredWeapon = m_weapon->Drawn() && m_weapon->Lowered();
		body.nativeSpeedMps = m_weapon->SpeedMps(in.moveX, in.moveY, body.walk, body.sprint, body.crouch);

		const auto grip = m_weapon->Grip();
		const bool freeArms = m_weapon->Drawn() && (grip == WeaponGrip::kFists || (CarriedAtSide() && lowered.active));
		const bool armsBusy = weaponState != kWeaponDrawn || m_weapon->Aimed();
		m_easeArms = freeArms && !armsBusy;
		m_yield = m_yieldGuard.Update({
			.nowSec = m_timeSec,
			.freeArms = freeArms,
			.armsBusy = armsBusy,
			.armsSwinging = !body.crouch && !(grip == WeaponGrip::kPistol && m_body.sprinting) &&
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
		const bool wasFull = IsFullBodyBankMode(state.activeBankMode);
		if (state.mode == DriveMode::kActive) {
			if (wasFull && IsLowerBodyOnlyBankMode(next)) {
				if (m_ownArms) m_release.Start(state.displayedPose, 0.12f);
				else m_release.Reset();
			} else {
				auto shown = state.displayedPose;
				if (!m_ownArms && IsFullBodyBankMode(next)) {
					for (std::size_t i = 0; i < shown.size(); ++i) {
						if (!m_isLower[i]) shown[i] = StarfieldJoints()[i];
					}
				}
				state.inertializer.SeedDisplayed(shown);
				m_release.Reset();
			}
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

	// Blend between the arms of the clips and Starfield's while the bank poses the whole body.
	void PreviewPlayer::HandOverArms()
	{
		if (IsLowerBodyOnlyBankMode(m_body.Mode())) return;
		const auto& pose = m_body.Pose();
		if (m_yield.YieldsUpperBody()) {
			if (m_ownArms && !m_release.IsReleasing()) m_release.Start(pose, m_easeArms ? 0.25f : 0.09f);
			return;
		}
		if (m_release.IsReacquiring()) return;
		const float blendSec = m_easeArms ? 0.25f : 0.16f;
		if (m_release.IsReleasing()) {
			m_release.StartReacquire(pose, blendSec);
		} else if (!m_ownArms) {
			auto shown = pose;
			for (std::size_t i = 0; i < shown.size(); ++i) {
				if (!m_isLower[i]) shown[i] = StarfieldJoints()[i];
			}
			m_release.StartReacquire(shown, blendSec);
		}
	}

	GroundedPose PreviewPlayer::Place(const Input& in)
	{
		const auto selection = m_body.SelectionInput();
		auto& state = *m_body.selection;
		auto& pose = state.displayedPose;
		const auto& clip = m_body.Clip();
		const auto& sampled = m_body.sampled;
		if (WeaponDrawn()) {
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
			if (m_assets.hills.slopeRad != 0.0f) LeanWithSlope(in.dt);
			m_armClearance.UpdateAndApply(pose, m_armChain, false, in.dt, m_arms, m_body.query.actualSpeedXY);
		}

		// Starfield's armed upper body rides on our hips.
		const bool airborne = m_body.airStep.isAirbornePose;
		const bool carries = selection.lowerBodyOnly || m_yield.armsHeld;
		if (m_weapon && !airborne) {
			(void)ApplyCombatCrouchComHeightLift(pose, state.leftLegChain, state.rightLegChain,
				StarfieldJoints()[m_upperBody.com].pos[2], m_crouchLift.Update(carries && selection.isSneaking, sampled.entering, in.dt));
		}
		const auto ground = PlaceFeet(state, m_body.brake, selection, m_body.query, clip, sampled, false,
			m_assets.hills.slopeRad != 0.0f ? &m_body.footing : nullptr);
		if (m_weapon) {
			if (sampled.entering) m_hipBounce.Reset();
			const float offset = m_hipBounce.Update(pose[m_upperBody.com].pos[2], StarfieldJoints()[m_upperBody.com].pos[2],
				carries && !selection.isSneaking && !airborne && !m_body.airStep.isLandingPose, in.dt);
			if (offset < -1e-4f) MoveHipsOverFeet(pose, state.leftLegChain, state.rightLegChain, offset);
			PlaceArms(in.dt);
		}
		m_shown = pose;
		if (WeaponDrawn()) ShowStarfieldArms();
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
		m_ownArms = !IsLowerBodyOnlyBankMode(m_body.Mode()) && !m_yield.YieldsUpperBody();
		if (!m_ownArms) {
			m_pistolCarry.Reset();
			if (m_release.IsReacquiring()) m_release.Reset();
			ApplyUpperBodyPreservation(pose, StarfieldJoints(), m_waist, 0.30f);
			if (m_release.IsReleasing()) m_ownArms = m_release.UpdateAndBlend(StarfieldJoints(), m_upperJoints, m_waist, dt, pose);
		} else {
			if (WeaponDrawn() && m_weapon->Grip() == WeaponGrip::kPistol) {
				PistolCarry::Rotations starfield;
				for (std::size_t i = 0; i < m_gunArm.size(); ++i) std::copy_n(StarfieldJoints()[m_gunArm[i]].rot, 4, starfield[i].begin());
				m_pistolCarry.Apply(pose, m_gunArm, starfield, dt);
			}
			if (m_release.IsReacquiring()) {
				(void)m_release.UpdateReacquire(m_upperJoints, m_waist, dt, pose);
			} else if (m_release.IsReleasing()) {
				m_release.Reset();
			}
		}
		state.inertializer.RecordFinalDisplayedPose(pose, dt, m_ownArms ? &m_body.allJoints : &m_body.lowerJoints);
	}

	void PreviewPlayer::ShowStarfieldArms()
	{
		const auto& starfield = StarfieldJoints();
		for (std::size_t i = 0; i < m_shown.size(); ++i) {
			if (m_isLower[i]) continue;
			if (!m_ownArms || !m_isDriven[i]) m_shown[i] = starfield[i];
		}
		if (!m_ownArms || !CarriedAtSide()) return;
		for (const auto& [name, joint] : m_joints) {
			for (const std::string_view finger : { "r_thumb", "r_index", "r_middle", "r_ring", "r_pinky" }) {
				if (name.starts_with(finger)) m_shown[joint] = starfield[joint];
			}
		}
	}

	// Starfield hangs the weapon from the chest and animates the hand to meet it. One at the side follows our hand.
	PoseJoint PreviewPlayer::WeaponInHand() const
	{
		const auto& weapon = m_weapon->Pose().Weapon();
		if (!WeaponDrawn() || !m_ownArms || !CarriedAtSide()) return weapon;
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
				(WeaponDrawn() ? kWeaponShown : 0u) | (m_ownArms ? 0u : kStarfieldArms),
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
