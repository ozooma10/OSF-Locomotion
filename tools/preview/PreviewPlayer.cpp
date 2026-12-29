#include "PreviewPlayer.h"

#include "JointMath.h"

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
		constexpr float kTurnMostRadS = 8.0f;  // Of the body in the saber arena, outside of a slash.

		// Star Wars Genesis reports a cut only this long after its first frame. See SaberSwing.h.
		constexpr float kNoticedSec = 0.035f;

		[[nodiscard]] Config::FeelProfile SaberSettings()
		{
			Config::Preferences own{};
			own.options.preset = Config::FeelPreset::kNatural;
			own.options.speedProfile = Config::SpeedProfile::kFastSprint;
			return own.ResolveForSaber();
		}

		[[nodiscard]] Config::FeelProfile Settings(bool starfieldSpeeds)
		{
			Config::Preferences defaults{};
			if (starfieldSpeeds) defaults.options.speedProfile = Config::SpeedProfile::kVanilla;
			return defaults.Resolve();
		}
	}

	PreviewPlayer::PreviewPlayer(const PlayerAssets& assets)
		: m_assets(assets)
		, m_joints(JointsByName(assets.holstered.Clips()))
		, m_armChain(ArmChain(m_joints, assets.holstered.Clips()))
		, m_body(assets.holstered, Settings(assets.saber.Loaded()), 0.0f, 0.0f, 0.0f, assets.hasWeapon ? &assets.combat : nullptr)
	{
		m_body.footing.hills = assets.hills;
		m_body.jump.physics = assets.jump;
		m_body.gravityG = assets.gravityG;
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
		m_release.BindSkeleton(m_joints.size());
		m_weapon = std::make_unique<StarfieldWeapon>(assets.weapon, lower, assets.armedRun);
		if (!assets.saber.Loaded()) return;

		std::vector<std::uint8_t> isLeg(m_joints.size());
		for (const auto& [name, joint] : m_joints) isLeg[joint] = name == "root" || IsLowerBodyBoneName(name);
		auto& state = *m_body.selection;
		if (!SampleIdle(state, state.combatBank, false)) throw std::runtime_error("the pack has no stance for a weapon");
		m_saber = std::make_unique<Saber>(assets, SaberPose(assets.saber, std::move(isLeg), m_waist.com, { m_armChain.rClavicle, m_armChain.rBiceps, m_armChain.rForearm, m_armChain.rWrist }),
			SaberHips(state.leftLegChain, state.rightLegChain, m_waist), m_body.feel.mover,
			SaberLegs(assets.holstered.Clips().restPose, assets.holstered.Clips().skeleton->joint_parents(), state.leftLegChain, state.rightLegChain, m_armChain, state.targetPose));
		m_saber->intoFlight.Resize(m_joints.size());
		m_saber->feel = SaberSettings();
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
		if (m_saber && m_saber->mode) {
			if (const auto* strike = m_saber->fight.Current()) {
				body.crouch = false;
				if (strike->wholeBody) body.jump = m_jumpHeld = false;  // Its flight comes first. A held button jumps after it.
			}
		}
		const auto mode = m_weapon ? UseWeapon(in, body) : m_body.Mode();
		m_body.Move(body);
		if (m_saber) {
			const auto apart = m_saber->fight.KeepApart({ m_body.x, m_body.y });
			m_body.PushTo(apart.x, apart.y);
			if (m_saber->mode) m_saber->step.Choose({ { m_body.x, m_body.y }, { m_body.move.velX, m_body.move.velY }, m_body.heading }, m_saber->hands);
		}
		if (m_weapon) {
			const float target = m_body.move.targetSpeed;
			// The mod slows the swing of lowered arms to its own pace, except with a pistol.
			const bool matched = !body.strafing && m_weapon->Grip() != WeaponGrip::kPistol && target > 0.0f;
			const float facing = body.strafing ? Math::WrapPi(body.cameraYaw + std::atan2(body.moveX, body.moveY) - m_body.heading) : 0.0f;
			m_weapon->SetTravel(matched ? std::min(body.nativeSpeedMps, target) : body.nativeSpeedMps, facing, m_body.sprinting);
			const bool active = m_body.selection->mode == DriveMode::kActive;
			if (mode != m_body.Mode()) SwitchBank(mode);
			if (m_saber) ChooseLegs(in.dt);
			if (active) HandOverArms();
		}
		if (!m_body.Choose(m_weapon ? &m_starfieldFeet : nullptr)) throw std::runtime_error("clip selection gave no pose");
		Append(in, Place(in), out);
		if (m_saber) PlanLegs(in.dt);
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
		if (m_saber) {
			const auto style = static_cast<SaberStyle>(in.flags & (kSteered | kFreeform | kAdaptive | kDynamic | kDuelist | kInGame));
			const bool paced = Aims() && hasInput && m_saber->fight.SecToHit() > 0.0f;
			if (!paced) m_saber->tempo.Reset();
			m_saber->aim.Watch(in.cameraYaw, in.dt);
			m_saber->fight.Update({
				.nowSec = m_timeSec,
				.dt = in.dt,
				.light = (in.flags & kLightStrike) != 0,
				.heavy = (in.flags & kHeavyStrike) != 0,
				.mayStrike = m_weapon->State() == kWeaponDrawn && !body.crouch && !body.jump && !m_body.jump.inAir,
				.velocity = { m_body.move.velX, m_body.move.velY },
				.heading = m_body.heading,
				.sprinting = m_body.sprinting,
				.dummiesMove = (in.flags & kDummiesMove) != 0,
				.dummiesGiveWay = (in.flags & kDummiesGiveWay) != 0,
				.pace = paced ? m_saber->tempo.Pace(state, m_saber->fight.Current()->hitSec - m_saber->fight.Sec(), in.dt) : 1.0f,
				.pick = style == kDuelist ? [&] { return m_saber->aim.Pick(LookAhead(body), m_saber->shown); } : std::function<SaberFight::Cut()>{},
			});
			// Finish the swing under the rules it started with, including its contact window.
			if (!m_saber->fight.Current() || m_saber->fight.Started()) {
				if (style != m_saber->mode) {
					if (m_saber->legs.Active() || m_saber->flies) TakeLegsBack();
					m_saber->legs.Release();
					m_saber->flies = false;
					if ((style == kInGame) != (m_saber->mode == kInGame)) std::swap(m_saber->feel, m_body.feel);
					m_saber->mode = style;
					m_saber->assist.Reset();
					m_saber->steersCut = false;
				}
				m_saber->tuned = m_gameFeel;
				m_saber->assist.Tune(m_gameFeel.assist);
			}
			constexpr float kStyleFadeSec = 0.15f;
			auto& duels = m_saber->duels;
			duels = std::clamp(duels + (m_saber->mode == kDuelist ? in.dt : -in.dt) / kStyleFadeSec, 0.0f, 1.0f);
			if (duels <= 0.0f) m_saber->aim.Rest();
			m_saber->pose.Update(m_weapon->Pose().Joints(), m_weapon->Pose().Weapon(), m_saber->fight.Layers(), duels);
		}
		const bool ownLegs = m_saber && (m_saber->legs.Active() || m_saber->flies);
		m_starfieldFeet.Update(ownLegs ? m_body.Pose() : StarfieldJoints(), state.leftLegChain, state.rightLegChain, in.dt);

		const auto weaponState = m_weapon->State();
		const bool inGame = m_saber && m_saber->mode == kInGame;
		const auto* swing = m_saber ? m_saber->fight.Current() : nullptr;
		const auto lowered = m_lowered360.Update({
			.nowSec = m_timeSec,
			.featureEnabled = feel.enableDirectional && feel.enableLoweredWeapon360,
			.inThirdPerson = true,
			.weaponState = weaponState,
			.isWeaponLowered = m_weapon->Lowered(),
			.freeWhileRaised = inGame && !body.crouch && !(swing && swing->wholeBody),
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
		if (m_saber && m_saber->mode) Steer(body, weaponState == kWeaponDrawn && !m_weapon->Lowered() && !m_weapon->Aimed());
		body.nativeSpeedMps = m_weapon->SpeedMps(body.moveX, body.moveY, body.walk, body.sprint, body.crouch);

		const auto grip = m_weapon->Grip();
		const bool freeArms = m_weapon->Drawn() && (grip == WeaponGrip::kFists || (grip == WeaponGrip::kMelee && lowered.active && (m_weapon->Lowered() || !inGame)));
		const bool armsBusy = weaponState != kWeaponDrawn || m_weapon->Aimed();
		m_easeArms = freeArms && !armsBusy;
		m_yield = m_yieldGuard.Update({
			.nowSec = m_timeSec,
			.freeArms = freeArms,
			.armsBusy = armsBusy,
			.armsSwinging = !body.crouch && (hasInput || state.trajectory.SmoothedSpeedXY() >= 0.25f),
		});
		body.armsHeld = m_yield.armsHeld;

		const auto gate = EvaluateBankGate({
			.driverEnabled = true,
			.enableMotionMatching = feel.enableMotionMatching,
			.enableCombatLocomotion = feel.enableCombatLocomotion,
			.directionalEnabled = feel.enableDirectional,
			.loweredWeapon360Active = lowered.active && !(inGame && m_saber->steersCut),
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
		if (body.strafing) body.sprint = body.sprint && m_weapon->MaySprint(body.moveX, body.moveY);
		return gate.targetBankMode;
	}

	bool PreviewPlayer::Aims() const noexcept
	{
		const auto* strike = m_saber->fight.Current();
		return m_saber->mode == kDuelist && strike && !strike->wholeBody;
	}

	SaberAim::Look PreviewPlayer::LookAhead(const BodyInput& body) const
	{
		const Vec2 stick = Turned(Vec2{ body.moveX, body.moveY }, body.cameraYaw);
		return {
			.dt = body.dt,
			.way = m_saber->step.Foresee(stick, m_weapon->SpeedMps(body.moveX, body.moveY, body.walk, body.sprint, body.crouch), body.dt),
			.stick = stick,
			.velocity = { m_body.move.velX, m_body.move.velY },
			.heading = m_body.heading,
			.cameraYaw = body.cameraYaw,
			.hips = m_saber->hipsAt,
		};
	}

	// Moves the body through a slash. Without one it can turn into its travel, so that the legs of a fight run ahead
	// whichever way the stick points.
	void PreviewPlayer::Steer(BodyInput& body, bool facesTravel)
	{
		body.turnsHipsItself = true;
		auto& step = m_saber->step;
		const auto* strike = m_saber->fight.Current();
		const bool power = strike && strike->wholeBody;
		const float size = std::hypot(body.moveX, body.moveY);
		m_saber->hands = {
			.dt = body.dt,
			.stick = Turned(Vec2{ body.moveX, body.moveY }, body.cameraYaw),
			.cameraYaw = body.cameraYaw,
			.runMps = m_weapon->SpeedMps(0.0f, size, body.walk, body.sprint, body.crouch),
			.inAir = body.jump || m_body.jump.inAir,
			.style = power ? kSteered : m_saber->mode == kInGame ? kFreeform : m_saber->mode,
		};
		auto drive = step.Move(m_saber->hands);
		if (m_saber->mode == kInGame) {
			SteerInGame(body, facesTravel);
			if (!power) return;
		}
		const bool aims = facesTravel && Aims();
		if (m_saber->mode == kDuelist) {
			const auto look = LookAhead(body);
			if (!aims) m_saber->aim.Release();
			m_saber->aim.Follow(look);
			if (aims) drive = { .heading = m_saber->aim.Turned(look), .offset = m_saber->aim.StepBy() };
		}
		if (drive.velocity) body.velocity = { drive.velocity->x, drive.velocity->y };
		else if (!facesTravel) return;

		const Vec2 stick = step.Stick();
		if (drive.heading) {
			body.heading = drive.heading;
			// Apply the small step separately so no assist velocity carries over into a reversal.
			m_body.x += drive.offset.x;
			m_body.y += drive.offset.y;
		} else if (!Movement::HasActiveMoveInput(size)) {
			body.heading = m_body.heading;
		} else {
			constexpr float kHalfLifeSec = 0.08f;
			const float toward = facesTravel ? stick.Heading() : body.cameraYaw;
			const float turn = Math::WrapPi(toward - m_body.heading) * Math::ExpAlpha(body.dt, kHalfLifeSec);
			body.heading = Math::Wrap2Pi(m_body.heading + std::clamp(turn, -kTurnMostRadS * body.dt, kTurnMostRadS * body.dt));
		}
		if (facesTravel && !aims && Movement::HasActiveMoveInput(size) && !(drive.heading && drive.velocity)) {
			body.cameraYaw = Math::Wrap2Pi(stick.Heading());
			body.moveX = 0.0f;
			body.moveY = size;
			body.viewFollowsStick = true;
			return;
		}
		body.cameraYaw = *body.heading;
		const Vec2 local = Turned(stick, -*body.heading);
		body.moveX = local.x;
		body.moveY = local.y;
	}

	void PreviewPlayer::SteerInGame(BodyInput& body, bool raised)
	{
		using Movement::SaberAssist;
		auto& saber = *m_saber;
		const auto& fight = saber.fight;
		const auto* strike = fight.Current();
		const bool light = strike && !strike->wholeBody;
		saber.steersCut = false;
		if (fight.Started()) saber.begins = light && saber.tuned.steers ? &Movement::kSaberCuts[static_cast<std::size_t>(strike - fight.Lights().data())] : nullptr;
		if (!raised || (strike && !light) || body.crouch || body.jump || m_body.jump.inAir) {
			saber.begins = nullptr;
			saber.assist.Stop();
			return;
		}
		body.turnsHipsItself = false;
		if (saber.begins && fight.Sec() >= kNoticedSec) {
			saber.assist.Start(*std::exchange(saber.begins, nullptr), fight.Sec());
		}

		std::array<SaberAssist::Enemy, SaberFight::kDummies> enemies;
		std::size_t near = 0;
		const Vec2 at{ m_body.x, m_body.y };
		for (std::uint32_t id = 1; const auto& dummy : fight.Dummies()) {
			if ((dummy.at - at).Length() <= SaberAssist::kSeesM) enemies[near++] = { id, dummy.at, dummy.speed };
			++id;
		}
		const auto& mover = m_body.feel.mover;
		const auto drive = saber.assist.Step({
			.dt = body.dt,
			.at = at,
			.velocity = { m_body.move.velX, m_body.move.velY },
			.heading = m_body.heading,
			.stick = Turned(Vec2{ body.moveX, body.moveY }, body.cameraYaw),
			.cameraYaw = body.cameraYaw,
			.runMps = body.walk ? mover.walkSpeedMps : body.sprint ? mover.sprintSpeedMps : mover.jogSpeedMps,
			.enemies = std::span(enemies).first(near),
		}, mover);
		if (!drive) return;

		saber.steersCut = true;
		const auto legs = SaberAssist::LegsFor(drive->velocity, drive->heading, drive->walks);
		body.velocity = { drive->velocity.x, drive->velocity.y };
		body.heading = Movement::Wrap2Pi(drive->heading);
		body.cameraYaw = *body.heading;
		body.moveX = legs.stick.x;
		body.moveY = legs.stick.y;
		body.walk = legs.walk;
		body.sprint = body.loweredWeapon = body.hasNativeSpeed = false;
	}

	// As SaberBody in the driver.
	SaberFootwork::Body PreviewPlayer::BodyNow(float dt) const
	{
		return {
			.at = { m_body.x, m_body.y },
			.heading = m_body.heading,
			.speedMps = m_body.move.speed,
			.dt = dt,
			.canStep = !m_body.jump.inAir && !m_body.input.jump && IsLowerBodyOnlyBankMode(m_body.Mode()),
		};
	}

	// As TakeLegsBack in the driver.
	void PreviewPlayer::TakeLegsBack()
	{
		auto& state = *m_body.selection;
		const auto& legs = m_saber->legs;
		legs.Level(state.displayedPose, legs.SunkM());
		state.inertializer.ChangeDisplayed([&](auto& pose) { legs.Level(pose, legs.SunkM()); });
		state.footLock.Restart(legs.SunkM());
		SwitchBank(m_body.Mode());
	}

	// A slash that is struck from the ground gets its own steps and a heavy move the legs of its clip. The mod's legs go on
	// unseen and take over from the pose on screen.
	void PreviewPlayer::ChooseLegs(float dt)
	{
		auto& saber = *m_saber;
		const auto body = BodyNow(dt);
		const bool onGround = body.canStep;
		const auto* strike = saber.mode && onGround ? saber.fight.Current() : nullptr;
		const float sec = saber.fight.Sec();
		if (strike && saber.fight.Started() && strike->wholeBody) {
			saber.legs.Release();
			saber.flies = true;
			saber.intoFlight.TriggerTransition(m_body.Pose(), strike->blendSec);
		}
		if (saber.mode == kInGame && !saber.flies) {
			const auto steps = saber.tuned.plansSteps ? saber.assist.Steps() : std::nullopt;
			if (saber.footwork.HandBack(body, steps ? &*steps : nullptr) != SaberFootwork::End::kNone) TakeLegsBack();
			return;
		}
		const bool goesOn = onGround && (saber.flies ? strike != nullptr : !saber.legs.Done());
		if ((saber.flies || saber.legs.Active()) && !goesOn) {
			saber.flies = false;
			saber.legs.Release();
			TakeLegsBack();
		} else if (saber.legs.Active() && !saber.legs.Leaves() && strike && !saber.fight.Started() && !saber.step.Finds() && sec <= strike->hitSec) {
			saber.legs.Follow(saber.step.WayAhead().to, saber.step.FacingAtHit());
		} else if (saber.legs.Leaves()) {
			const auto on = saber.step.Onward(saber.legs.LeftSec());
			saber.legs.Follow(on.to, on.velocity.Length() > 0.1f ? on.velocity.Heading() : m_body.heading);
		}
	}

	void PreviewPlayer::PoseLegs(float dt)
	{
		auto& saber = *m_saber;
		auto& pose = m_body.Pose();
		const auto& ground = m_body.selection->footLock;
		saber.legs.StandOn(ground.Terrain(0), ground.Terrain(1));
		if (saber.legs.Active()) {
			saber.legs.Apply(pose, StarfieldJoints(), { m_body.x, m_body.y }, m_body.heading, dt);
		} else if (saber.flies) {
			saber.intoFlight.Update(StarfieldJoints(), dt, saber.flight, false);
			for (std::size_t i = 0; i < pose.size(); ++i) {
				if (m_isLower[i]) pose[i] = saber.flight[i];
			}
			saber.legs.KeepOnFloor(pose);
		}
	}

	void PreviewPlayer::PlanLegs(float dt)
	{
		constexpr float kShortestSec = 0.10f, kMovesMps = 0.5f, kStepOutSec = 0.28f;
		auto& saber = *m_saber;
		auto& legs = saber.legs;
		const auto body = BodyNow(dt);
		saber.intoFlight.RecordFinalDisplayedPose(m_body.Pose(), dt);
		if (saber.mode == kInGame && !saber.flies) {
			const auto steps = saber.tuned.plansSteps ? saber.assist.Steps() : std::nullopt;
			(void)saber.footwork.Plan(m_body.Pose(), body, steps ? &*steps : nullptr);
			return;
		}
		legs.Watch(m_body.Pose(), body.at, body.heading, dt);
		if (!saber.mode || m_body.jump.inAir || !IsLowerBodyOnlyBankMode(m_body.Mode())) return;

		const auto* strike = saber.fight.Current();
		const float sec = saber.fight.Sec(), left = strike ? strike->hitSec - sec : -1.0f;
		const bool  owned = legs.Active() && !legs.Leaves(), moves = m_body.move.speed > kMovesMps;
		const bool plants = saber.mode != kInGame && saber.step.Plants();
		if (left >= 0.0f && !strike->wholeBody && plants) {
			const bool begins = saber.fight.Started() || saber.step.Finds();
			if (!begins && (owned || left < kShortestSec)) return;
			saber.flies = false;
			legs.Start(saber.step.WayAhead(), saber.step.FacingAtHit(), left, strike->nextSec - sec, strike->DurationSec() - sec);
		} else if (saber.flies ? !strike || !strike->wholeBody || (moves && sec >= strike->freeSec) : owned && ((moves && !plants) || left >= 0.0f)) {
			saber.flies = false;
			legs.Leave(saber.step.Onward(kStepOutSec));
		}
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
			} else if (next != state.activeBankMode) {  // Else TakeLegsBack has seen to the pose already.
				auto shown = state.displayedPose;
				if (m_saber && !wasFull && IsLowerBodyOnlyBankMode(next)) {
					const auto& legs = m_saber->legs;
					legs.Level(shown, legs.Active() ? legs.SunkM() : state.footLock.HipsM());
				}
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
		if (m_saber && m_saber->legs.Active()) m_body.footing.ownFeet = { m_saber->legs.FootAt(0), m_saber->legs.FootAt(1) };
		else m_body.footing.ownFeet.reset();
		const auto ground = PlaceFeet(state, m_body.brake, selection, m_body.query, clip, sampled, false,
			m_assets.hills.slopeRad != 0.0f ? &m_body.footing : nullptr);
		if (m_weapon) {
			if (sampled.entering) m_hipBounce.Reset();
			const float offset = m_hipBounce.Update(pose[m_upperBody.com].pos[2], StarfieldJoints()[m_upperBody.com].pos[2],
				carries && !selection.isSneaking && !airborne && !m_body.airStep.isLandingPose, in.dt);
			if (offset < -1e-4f) MoveHipsOverFeet(pose, state.leftLegChain, state.rightLegChain, offset);
			if (m_saber) PoseLegs(in.dt);
			PlaceArms(in.dt);
		}
		m_shown = pose;
		// Only for the screen. The choice of clips goes on from legs without the slash.
		if (m_saber) {
			auto& saber = *m_saber;
			saber.lean = {};
			if (saber.duels > 0.0f && !m_ownArms) {
				saber.lean = saber.hips.Apply(m_shown, saber.pose, m_body.move.speed, saber.aim.Yaw(), saber.aim.Lean()) * saber.duels;
				if (saber.duels < 1.0f) {
					for (std::size_t i = 0; i < pose.size(); ++i) Blend(m_shown[i], pose[i], 1.0f - saber.duels);
				}
			}
		}
		if (WeaponDrawn()) ShowStarfieldArms();
		// Distribute the turn in actor space after the waist bridge. The chest,
		// arms and blade inherit it together, including for contact tests.
		if (m_saber && m_saber->mode && m_saber->step.TorsoYaw() != 0.0f) {
			float yaw[4];
			Math::QuatYawZ(-0.25f * m_saber->step.TorsoYaw(), yaw);
			auto parent = m_shown[m_waist.com];
			for (const int index : m_armChain.spine) {
				auto& joint = m_shown[index];
				auto actor = Compose(parent, joint);
				Math::QuatMul(yaw, actor.rot, actor.rot);
				joint = Relative(parent, actor);
				parent = actor;
			}
		}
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
		constexpr float kMostRad = 0.84f;
		const float hipsCw = ComputeClipHipsYawDeltaCw(state.displayedPose[m_waist.com].rot, state.displayedPose[m_waist.hips].rot,
			m_body.input.crouch ? bank.crouchIdleHipsActorRef : bank.standIdleHipsActorRef);
		auto limited = state.offsetRoot;
		(void)limited.ClampCombatPelvisTwist(m_body.heading, m_body.input.loweredWeapon ? m_body.heading : m_body.input.cameraYaw, hipsCw, kMostRad);
		if (m_body.input.turnsHipsItself) {
			// The hips come round no faster than the body turns. Asks the limit for exactly that much.
			const float before = state.offsetRoot.VisualYawOffsetCw(), most = kTurnMostRadS * m_body.input.dt;
			const float pull = std::clamp(Math::WrapPi(limited.VisualYawOffsetCw() - before), -most, most);
			limited = state.offsetRoot;
			(void)limited.ClampCombatPelvisTwist(m_body.heading, m_body.heading + before + pull + std::copysign(kMostRad, pull), 0.0f, kMostRad);
		}
		state.offsetRoot = limited;
	}

	void PreviewPlayer::PlaceArms(float dt)
	{
		auto& state = *m_body.selection;
		auto& pose = state.displayedPose;
		m_ownArms = !IsLowerBodyOnlyBankMode(m_body.Mode()) && !m_yield.YieldsUpperBody();
		if (!m_ownArms) {
			if (m_release.IsReacquiring()) m_release.Reset();
			ApplyUpperBodyPreservation(pose, StarfieldJoints(), m_waist, 0.30f);
			if (m_release.IsReleasing()) m_ownArms = m_release.UpdateAndBlend(StarfieldJoints(), m_upperJoints, m_waist, dt, pose);
		} else if (m_release.IsReacquiring()) {
			(void)m_release.UpdateReacquire(m_upperJoints, m_waist, dt, pose);
		} else if (m_release.IsReleasing()) {
			m_release.Reset();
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
		if (!m_ownArms || m_weapon->Grip() != WeaponGrip::kMelee) return;
		for (const auto& [name, joint] : m_joints) {
			for (const std::string_view finger : { "r_thumb", "r_index", "r_middle", "r_ring", "r_pinky" }) {
				if (name.starts_with(finger)) m_shown[joint] = starfield[joint];
			}
		}
	}

	// Starfield hangs the weapon from the chest and animates the hand to meet it. A blade follows the hand that swings.
	PoseJoint PreviewPlayer::WeaponInHand() const
	{
		const auto& weapon = m_saber ? m_saber->pose.Saber() : m_weapon->Pose().Weapon();
		if (!WeaponDrawn() || !m_ownArms || m_weapon->Grip() != WeaponGrip::kMelee) return weapon;
		PoseJoint starfieldHand, shownHand;
		for (const int joint : { m_armChain.rClavicle, m_armChain.rBiceps, m_armChain.rForearm, m_armChain.rWrist }) {
			starfieldHand = Compose(starfieldHand, StarfieldJoints()[joint]);
			shownHand = Compose(shownHand, m_shown[joint]);
		}
		return Compose(shownHand, Relative(starfieldHand, weapon));
	}

	void PreviewPlayer::Append(const Input& in, const GroundedPose& ground, std::vector<char>& out)
	{
		const auto& state = *m_body.selection;
		const auto& sampled = m_body.sampled;
		const bool combat = IsStrafeBankMode(m_body.Mode());
		std::array contact{ sampled.contactL, sampled.contactR }, lock{ ground.ik.lockWeightL, ground.ik.lockWeightR };
		if (m_saber && m_saber->flies) {
			contact = lock = {};
		} else if (m_saber && m_saber->legs.Active()) {
			for (std::size_t foot = 0; foot < contact.size(); ++foot) contact[foot] = lock[foot] = m_saber->legs.Stands(foot) ? 1.0f : 0.0f;
		}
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
			.contactL = contact[0],
			.contactR = contact[1],
			.lockL = lock[0],
			.lockR = lock[1],
			.clip = state.currentClip + (combat ? static_cast<std::int32_t>(m_assets.holstered.Bindings().size()) : 0),
			.reason = static_cast<std::uint32_t>(sampled.switchReason),
			.flags = (sampled.SwitchedClip() ? kSwitchedClip : 0u) | (m_body.airStep.isAirbornePose ? kAirborne : 0u) |
				(WeaponDrawn() ? kWeaponShown : 0u) | (m_ownArms ? 0u : kStarfieldArms) | (m_saber ? m_saber->mode : 0u),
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
		if (m_saber) {
			const auto& hips = actor[static_cast<std::size_t>(m_waist.com)].pos;
			m_saber->hipsAt = { hips[0] - m_saber->lean.x, hips[1] - m_saber->lean.y, hips[2] };
			const auto arena = Fight(in, actor.back());
			append(&arena, sizeof(arena));
		}
	}

	ArenaFrame PreviewPlayer::Fight(const Input& in, const PoseJoint& saber)
	{
		auto& fight = m_saber->fight;
		constexpr float kBlade[3]{ 0.0f, 0.0f, SaberFight::kBladeM };
		auto& [hilt, tip] = m_saber->shown;
		std::copy_n(saber.pos, 3, hilt.begin());
		Math::QuatRotVec(saber.rot, kBlade, tip.data());
		for (std::size_t axis = 0; axis < 3; ++axis) tip[axis] += hilt[axis];
		PoseJoint body{ .pos = { m_body.x, m_body.y, m_body.jump.height } };
		Math::QuatYawZ(-m_body.heading, body.rot);
		fight.Land(Compose(body, saber), { m_body.x, m_body.y }, m_body.heading);

		const auto strikes = m_assets.saber.Strikes();
		ArenaFrame out{
			.strike = fight.Current() ? static_cast<std::int32_t>(fight.Current() - strikes.data()) : -1,
			.strikeSec = fight.Sec(),
			.touched = fight.Touched(),
			.counted = fight.Counted(),
			.cameraYaw = in.cameraYaw,
			.cameraPitch = in.cameraPitch,
			.target = !m_saber->mode || !fight.Current() ? -1 : m_saber->mode == kInGame && !fight.Current()->wholeBody ? static_cast<std::int32_t>(m_saber->assist.Target()) - 1 : m_saber->mode == kDuelist && !fight.Current()->wholeBody ? m_saber->aim.Target() : m_saber->step.Target(),
		};
		std::ranges::transform(fight.Dummies(), out.dummies, [](const Dummy& dummy) {
			return std::remove_reference_t<decltype(out.dummies[0])>{ dummy.at.x, dummy.at.y, dummy.sinceHitSec, dummy.blowHeading };
		});
		return out;
	}
}
