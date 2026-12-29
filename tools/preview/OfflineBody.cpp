#include "OfflineBody.h"

#include "Animation/AnimPacks.h"
#include "Animation/FootGround.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/StopFootLock.h"
#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace OSF::Locomotion::Offline
{
	using namespace Animation;
	using namespace Matching;

	namespace
	{
		constexpr float kStarfieldTurnRadS = 3.14f;  // From its movement types.

		void UseBank(LocomotionBank& into, const ResolvedBank& bank)
		{
			into.SelectVariant(&bank);
			into.BindRoles(bank.Database());
			into.loaded = true;
		}

		// Which way the hips point in the idle clips, as the driver finds it when it loads the combat bank.
		void FindIdleHips(ClipSelectionState& state)
		{
			auto& bank = state.combatBank;
			const auto joints = JointsByName(bank.Motion().Clips());
			const auto find = [&](bool crouch, float (&into)[4]) {
				if (!SampleIdle(state, bank, crouch)) return false;
				Math::QuatMul(state.targetPose[joints.at("com")].rot, state.targetPose[joints.at("c_hips")].rot, into);
				Math::QuatNormalize(into);
				return true;
			};
			bank.hasIdleHipsRef = find(false, bank.standIdleHipsActorRef);
			if (!find(true, bank.crouchIdleHipsActorRef)) std::ranges::copy(bank.standIdleHipsActorRef, bank.crouchIdleHipsActorRef);
		}

		[[nodiscard]] PoseHistoryJoints Bound(const std::vector<std::uint16_t>& joints)
		{
			PoseHistoryJoints history;
			history.Bind(joints);
			return history;
		}

		[[nodiscard]] GroundContactInput ContactFor(const ClipSelectionInput& in, bool suited, float travelSlopeRad = 0.0f) noexcept
		{
			return {
				.feelCfg = in.feelCfg,
				.airStep = in.airStep,
				.capsulePos = in.capsulePos,
				.headingRad = in.headingRad,
				.deltaTime = in.deltaTime,
				.travelSlopeRad = travelSlopeRad,
				.isSneaking = in.isSneaking,
				.combatMode = in.combatMode,
				.lowerBodyOnly = in.lowerBodyOnly,
				.wearingSpacesuit = suited,
			};
		}
	}

	void JumpArc::Step(bool jump, float floor, float dt) noexcept
	{
		if (jump && !inAir) {
			inAir = true;
			velocity = physics.launch;
		}
		if (!inAir) return;
		velocity -= (velocity > 0.0f ? physics.rise : physics.fall) * dt;
		height += velocity * dt;
		if (velocity < 0.0f && height <= floor) *this = { .physics = physics, .height = floor };
	}

	float Hills::HeightAt(float y) const noexcept
	{
		constexpr float kPeriod = 2.0f * (kLevelM + kSlopeM);
		const float along = y - kPeriod * std::floor(y / kPeriod);
		return std::tan(slopeRad) * (std::clamp(along - kLevelM, 0.0f, kSlopeM) - std::clamp(along - 2.0f * kLevelM - kSlopeM, 0.0f, kSlopeM));
	}

	TerrainProbeHit Hills::Probe(float y) const noexcept
	{
		const float height = HeightAt(y);
		if (stepM > 0.0f) return { .valid = true, .groundWorldZ = stepM * std::round(height / stepM) };
		constexpr float kReachM = 1e-3f;
		return { .valid = true, .groundWorldZ = height,
			.normalWorld = RigMath::Normalize({ 0.0f, HeightAt(y - kReachM) - HeightAt(y + kReachM), 2.0f * kReachM }, { 0.0f, 0.0f, 1.0f }) };
	}

	std::unordered_map<std::string, int> JointsByName(const ClipLibrary& clips)
	{
		std::unordered_map<std::string, int> joints;
		const auto names = clips.skeleton->joint_names();
		for (int i = 0; i < clips.NumJoints(); ++i) joints[Math::ToLower(names[i])] = i;
		return joints;
	}

	bool SampleIdle(ClipSelectionState& state, const LocomotionBank& bank, bool crouch)
	{
		const auto& clips = bank.Motion().Clips();
		const auto& entries = bank.Motion().Database().clips;
		const auto idle = std::ranges::find_if(entries, [crouch](const auto& clip) {
			return clip.gait == ClipGait::kIdle && clip.isLoop && clip.isCrouch == crouch;
		});
		if (idle == entries.end()) return false;
		ozz::animation::SamplingJob job;
		job.animation = clips.animations[static_cast<std::size_t>(idle - entries.begin())].get();
		job.context = &state.samplingCtxs[0];
		job.output = ozz::make_span(state.slotSoa[0]);
		if (!job.Run()) return false;
		UnpackSoaToAoS(state.slotSoa[0], clips.NumJoints(), state.targetPose);
		return true;
	}

	std::unique_ptr<ClipSelectionState> StartSelection(const ResolvedBank& bank)
	{
		auto state = std::make_unique<ClipSelectionState>();
		UseBank(state->holsteredBank, bank);
		state->activeBankMode = BankMode::kHolsteredFullBody;
		state->BindSkeleton(bank.Clips());
		state->idleBreak.Configure(bank.Database());
		return state;
	}

	TrajectoryPredictor::Config TrajectoryFor(const Config::FeelProfile& feel, const ResolvedBank& bank)
	{
		auto cfg = feel.trajectory;
		cfg.walkClipSpeedMps = bank.ClipSpeeds().walk;
		cfg.jogClipSpeedMps = bank.ClipSpeeds().jog;
		cfg.sprintClipSpeedMps = bank.ClipSpeeds().sprint;
		cfg.walkStrideScale *= bank.ClipSpeeds().walkStride;
		cfg.forwardClips = bank.ForwardClips();
		return cfg;
	}

	PoseHistoryJoints AllJoints(const ClipLibrary& clips)
	{
		std::vector<std::uint16_t> joints(static_cast<std::size_t>(clips.NumJoints()));
		std::iota(joints.begin(), joints.end(), std::uint16_t{ 0 });
		return Bound(joints);
	}

	std::vector<std::uint16_t> LowerJoints(const ClipLibrary& clips)
	{
		std::vector<std::uint16_t> joints;
		const auto names = clips.skeleton->joint_names();
		for (int i = 0; i < clips.NumJoints(); ++i) {
			const auto name = Math::ToLower(names[i]);
			if (IsLowerBodyBoneName(name) || IsWaistBridgeBoneName(name)) joints.push_back(static_cast<std::uint16_t>(i));
		}
		return joints;
	}

	ArmClearanceChainIndices ArmChain(const std::unordered_map<std::string, int>& joints, const ClipLibrary& clips)
	{
		const auto find = [&](const char* name) {
			const auto it = joints.find(name);
			return it == joints.end() ? -1 : it->second;
		};
		ArmClearanceChainIndices chain{
			.com = find("com"),
			.spine = { find("c_spine"), find("c_spine1"), find("c_spine2"), find("c_chest") },
			.lClavicle = find("l_clavicle"), .lBiceps = find("l_biceps"), .lForearm = find("l_forearm"), .lWrist = find("l_wrist"),
			.rClavicle = find("r_clavicle"), .rBiceps = find("r_biceps"), .rForearm = find("r_forearm"), .rWrist = find("r_wrist"),
		};
		if (!chain.Valid()) return chain;
		std::copy_n(clips.restPose[chain.com].rot, 4, chain.chestBindW);
		for (const int joint : chain.spine) {
			if (joint < 0) continue;
			float turned[4];
			Math::QuatMul(chain.chestBindW, clips.restPose[joint].rot, turned);
			std::ranges::copy(turned, chain.chestBindW);
		}
		return chain;
	}

	bool ApplyAddon(const std::filesystem::path& path, ResolvedBank& bank, bool& female, std::string& error)
	{
		AnimPack addon;
		if (!addon.Load(path, error)) return false;
		std::vector<ResolvedBank::Override> items;
		for (const auto& set : addon.sets) {
			female |= set.rule.audience == Audience::Female;
			for (const auto i : set.indices) {
				if (bank.FindSlot(addon.slots[i])) items.push_back(addon.Item(i));
			}
		}
		if (items.empty()) return true;  // It is for the other bank.
		ResolvedBank resolved;
		if (!bank.ApplyOverrides(items, resolved, error)) return false;
		bank = std::move(resolved);
		return true;
	}

	float PlaceRoot(ClipSelectionState& state, const ClipSelectionInput& in, const QueryFeatures& query, const ClipEntry& clip,
		const SampledFrame& sampled, bool suited)
	{
		state.offsetRoot.ApplyToPose(state.displayedPose, state.comOzzIndex);
		return ApplyRootTranslation(state, ContactFor(in, suited), query, clip, sampled);
	}

	GroundedPose PlaceFeet(ClipSelectionState& state, BrakeTracker& brake, const ClipSelectionInput& in,
		const QueryFeatures& query, const ClipEntry& clip, const SampledFrame& sampled, bool suited, Footing* footing)
	{
		const float slopeRad = footing ? footing->estimator.SmoothedSlopeRad() : 0.0f;
		const auto contact = ContactFor(in, suited, slopeRad);
		auto& pose = state.displayedPose;
		GroundedPose out;
		// row0 is the actor's right and row1 its forward, in Starfield's row-vector convention.
		const float c = std::cos(in.headingRad), s = std::sin(in.headingRad);
		out.actorWorld.row0 = { c, -s, 0.0f };
		out.actorWorld.row1 = { s, c, 0.0f };
		out.actorWorld.row2 = { 0.0f, 0.0f, 1.0f };
		out.actorWorld.pos = in.capsulePos;
		out.footLock = MakeFootLockConfig(state, contact, query, clip, sampled);
		if (in.airStep.isAirbornePose) {
			brake.Reset();
			state.footLock.ApplyAirborneRelease(pose, state.leftLegChain, state.rightLegChain, out.actorWorld, in.deltaTime);
			return out;
		}
		const auto stride = StrideDirection(state, in.headingRad, query, sampled.offsetRootCw);
		TerrainInput terrain{};
		if (footing) {
			const auto [left, right] = ComputeLegPairFk(pose, state.leftLegChain, state.rightLegChain);
			const auto found = FindFootGround(state.footLock, {
				.actorWorld = out.actorWorld,
				.left = left,
				.right = right,
				.strideDirLocal = stride,
				.contactL = sampled.contactL,
				.contactR = sampled.contactR,
				.speedMps = query.actualSpeedXY,
				.travelSlopeRad = slopeRad,
				.isGrounded = !in.airStep.isLandingPose,
				.ownFeet = footing->ownFeet ? &*footing->ownFeet : nullptr,
			}, [&](const FootRay& ray) { return footing->hills.Probe(ray.from.y); });
			terrain = found.terrain;
			footing->normal = found.normalWorld;
			footing->hasNormal = found.hasNormal;
		}
		brake.Update(query.actualSpeedXY, in.deltaTime);
		const auto pelvis = MakePelvisInput(contact, query, clip, sampled, brake.DecelMps2());
		out.ik = state.footLock.Apply(pose, state.leftLegChain, state.rightLegChain, out.actorWorld, {
			.contactL = sampled.contactL,
			.contactR = sampled.contactR,
			.actualSpeedMps = query.actualSpeedXY,
			.effectiveClipSpeedMps = sampled.effectiveRootSpeed,
			.deltaTime = in.deltaTime,
			.cfg = &out.footLock,
			.strideDirLocal = stride,
			.terrain = footing ? &terrain : nullptr,
			.dyn = &pelvis,
		});
		return out;
	}

	GroundedPose PlaceOnGround(ClipSelectionState& state, BrakeTracker& brake, const ClipSelectionInput& in,
		const QueryFeatures& query, const ClipEntry& clip, const SampledFrame& sampled, bool suited)
	{
		const float offsetM = PlaceRoot(state, in, query, clip, sampled, suited);
		auto out = PlaceFeet(state, brake, in, query, clip, sampled, suited);
		out.offsetM = offsetM;
		return out;
	}

	Body::Body(const ResolvedBank& holstered, const Config::FeelProfile& feel, float x, float y, float heading, const ResolvedBank* combat)
		: feel(feel)
		, allJoints(AllJoints(holstered.Clips()))
		, lowerJoints(Bound(LowerJoints(holstered.Clips())))
		, selection(StartSelection(holstered))
		, x(x)
		, y(y)
		, heading(heading)
	{
		if (combat) {
			UseBank(selection->combatBank, *combat);
			FindIdleHips(*selection);
		}
		m_mover.SyncFromActual(x, y, 0.0f, 0.0f);
	}

	bool Body::Select(const BodyInput& in)
	{
		Move(in);
		return Choose();
	}

	void Body::Move(const BodyInput& in)
	{
		const float mag = std::hypot(in.moveX, in.moveY);
		if (m_started && (std::abs(in.moveX - input.moveX) > 0.05f || std::abs(in.moveY - input.moveY) > 0.05f))
			m_inputChangeNs = static_cast<std::uint64_t>((in.timeSec + 1.0) * 1e9);
		m_started = true;
		input = in;
		const float dt = in.dt;

		walking = in.walk && mag > 0.08f;
		sprinting = !walking && !in.crouch && in.sprint && mag > 0.08f;
		move = {};
		if (in.velocity) {
			move.velX = (*in.velocity)[0];
			move.velY = (*in.velocity)[1];
			move.speed = std::hypot(move.velX, move.velY);
			move.yawVelRadS = Math::WrapPi(*in.heading - heading) / dt;
			previousHeading = heading;
			heading = Movement::Wrap2Pi(*in.heading);
			x += move.velX * dt;
			y += move.velY * dt;
			m_mover.SyncFromActual(x, y, move.velX, move.velY);
			return;
		}
		if (in.strafing) {
			Strafe(mag);
			return;
		}
		if (airStep.isAirbornePose) {
			// Starfield carries the body through the air while the mod only turns it.
			move.velX = m_mover.VelX();
			move.velY = m_mover.VelY();
			move.speed = std::hypot(move.velX, move.velY);
			move.yawVelRadS = m_airTurn.Step(in.moveX, in.moveY, sprinting, in.cameraYaw, heading, move.velX, move.velY, dt).deltaHeadingRad / dt;
			m_mover.SyncFromActual(x + move.velX * dt, y + move.velY * dt, move.velX, move.velY);
		} else {
			m_airTurn.Reset();
			move = m_mover.Step(in.moveX, in.moveY, sprinting, walking, in.cameraYaw, heading, dt, feel.mover, in.crouch, sampled.rootMotion);
		}
		previousHeading = heading;
		float commitYaw = move.stopHeading.Active() ? 0.0f : move.yawVelRadS * dt;
		float localX = 0.0f, localY = 0.0f;
		move.stopHeading.Commit(heading, dt, mag, commitYaw, false, localX, localY);
		heading = Movement::Wrap2Pi(heading + commitYaw);
		x += move.velX * dt;
		y += move.velY * dt;
	}

	void Body::PushTo(float toX, float toY)
	{
		const float awayX = toX - x, awayY = toY - y, away = std::hypot(awayX, awayY);
		if (away < 1e-5f) return;
		const float into = std::min(0.0f, (move.velX * awayX + move.velY * awayY) / away);
		move.velX -= into * awayX / away;
		move.velY -= into * awayY / away;
		move.speed = std::hypot(move.velX, move.velY);
		x = toX;
		y = toY;
		m_mover.SyncFromActual(x, y, move.velX, move.velY);
	}

	void Body::Strafe(float mag)
	{
		const auto& in = input;
		const float dt = in.dt;
		const auto gait = m_drawnGait.Resolve({
			.inputMag = mag,
			.usingGamepadStick = mag < 0.99f,
			.sprinting = sprinting,
			.sneaking = in.crouch,
			.holstered = false,
			.vanillaOutSpeed = in.nativeSpeedMps,
			.walkSpeedMps = feel.mover.walkSpeedMps,
			.crouchSpeedMps = feel.mover.crouchSpeedMps,
			.crouchWalkSpeedMps = feel.mover.crouchWalkSpeedMps,
			.jogSpeedMps = feel.mover.jogSpeedMps,
			.sprintSpeedMps = feel.mover.sprintSpeedMps,
		});
		walking = gait.walkMode;
		sprinting = gait.sprinting;
		if (airStep.isAirbornePose) {
			move.velX = m_mover.VelX();
			move.velY = m_mover.VelY();
			move.speed = std::hypot(move.velX, move.velY);
			m_mover.SyncFromActual(x + move.velX * dt, y + move.velY * dt, move.velX, move.velY);
		} else {
			// The stops that turn the body belong to 360 travel.
			auto drive = sampled.rootMotion;
			if (drive.mode == Movement::RootMotionMode::kStopFacing || drive.mode == Movement::RootMotionMode::kCrouchStopFacing) drive = {};
			move = m_mover.StepStrafe(in.moveX, in.moveY, in.drawCarry ? std::min(in.nativeSpeedMps, gait.targetSpeedMps) : in.nativeSpeedMps,
				in.cameraYaw, dt, feel.mover, in.crouch, drive);
		}
		// Starfield turns a moving player with the view and leaves a standing one behind.
		const bool follows = mag > 0.08f || move.speed >= 1.25f;
		const float behind = Math::WrapPi(in.cameraYaw - heading);
		const float vanilla = follows ? std::clamp(behind / dt, -kStarfieldTurnRadS, kStarfieldTurnRadS) : 0.0f;
		move.yawVelRadS = in.heading ? Math::WrapPi(*in.heading - heading) / dt :
			Movement::ComputeCombatStationaryAimAngVel(in.cameraYaw, heading, vanilla, dt, true, false, mag, move.speed,
				in.snapAlign, in.snapAlign ? 12.0f : 8.0f);
		previousHeading = heading;
		heading = Movement::Wrap2Pi(heading + move.yawVelRadS * dt);
		x += move.velX * dt;
		y += move.velY * dt;
	}

	bool Body::Choose(const FootPoseHistory* starfieldFeet)
	{
		const auto& in = input;
		auto& state = *selection;
		auto& bank = state.ActiveBank();
		const auto& db = bank.Motion().Database();
		auto       trajectory = TrajectoryFor(feel, bank.Motion());
		if (in.viewFollowsStick) trajectory.startTapDebounceSec = 0.0f;
		const bool combat = IsStrafeBankMode(state.activeBankMode);
		const bool active = state.mode == DriveMode::kActive;
		const float mag = std::hypot(in.moveX, in.moveY);
		const float dt = in.dt;

		const bool standing = active && !Movement::HasActiveMoveInput(mag) && state.trajectory.SmoothedSpeedXY() < 0.30f;
		previousVisualHeading = !active ? heading : !combat ? state.offsetRoot.VisualWorldHeading(heading) :
			Math::Wrap2Pi(heading + (standing ? state.offsetRoot.AbsorbedYawOffsetCw(heading) : state.offsetRoot.VisualYawOffsetCw()));
		const auto movement = m_mover.CapturePredictionState();
		query = {};
		if (combat) {
			state.trajectory.UpdateHistoryStrafe({
				.timeSec = in.timeSec,
				.capX = x,
				.capY = y,
				.headingRad = heading,
				.camYawRad = in.cameraYaw,
				.moveX = in.moveX,
				.moveY = in.moveY,
				.sprintHeld = sprinting,
				.walkMode = walking,
				.isCrouching = in.crouch,
				.hasNativeSpeed = in.hasNativeSpeed,
				.nativeSpeedMps = in.nativeSpeedMps,
				.offsetRootYawCw = state.StrafeQueryOffsetCw(heading, false, standing),
				.hasAuthVel = true,
				.authVelX = move.velX,
				.authVelY = move.velY,
				.simDtSec = dt,
			}, query, trajectory);
		} else {
			state.trajectory.UpdateHistory({
				.timeSec = in.timeSec,
				.capX = x,
				.capY = y,
				.headingRad = previousVisualHeading,
				.camYawRad = in.cameraYaw,
				.moveX = in.moveX,
				.moveY = in.moveY,
				.sprintHeld = sprinting,
				.walkMode = walking,
				.inReversalHint = move.inReversalPivot,
				.isCrouching = in.crouch,
				.committedTurnSign = move.committedTurnSign,
				.hasAuthVel = true,
				.authVelX = move.velX,
				.authVelY = move.velY,
				.capsuleTurnSign = move.activeTurnSign,
				.simDtSec = dt,
				.moverState = &movement,
				.outgoing = db.FindPlayableClip(state.currentClip),
			}, query, trajectory);
			CarryWalkSupport(query, state.footLock);
		}
		const bool liveFeet = state.CopyFootPoseFeatures(query);
		if (!liveFeet && starfieldFeet && m_posed) starfieldFeet->CopyTo(query);

		previousClip = state.currentClip;
		previousClipTime = state.localTimeSec + dt * state.playRate;
		const bool  hilly = footing.hills.slopeRad != 0.0f;
		const float floor = in.floor + footing.hills.HeightAt(y);
		if (hilly && !jump.inAir) jump.height = floor;
		jump.Step(in.jump, floor, dt);
		AirborneInput air{
			.nowSec = in.timeSec,
			.dt = dt,
			.capsuleZ = jump.height,
			.actualSpeedXY = query.actualSpeedXY,
			.desiredSpeedXY = query.desiredSpeedXY,
			.hasMoveIntent = query.isMoving,
			.walkMode = combat ? query.walkMode : walking,
			.sprintHeld = combat ? query.sprintHeld : sprinting,
			.isSneaking = in.crouch,
			.jumpPressed = in.jump,
			.inReversal = combat ? query.strafeReversal : move.inReversalPivot || query.inReversal,
			.travel = {
				.enabled = !in.crouch && state.activeBankMode == BankMode::kHolsteredFullBody,
				.visualHeading = previousVisualHeading,
				.velX = state.trajectory.SmoothedVelX(),
				.velY = state.trajectory.SmoothedVelY(),
				.cameraYaw = in.cameraYaw,
				.moveX = in.moveX,
				.moveY = in.moveY,
			},
			.inJumpState = jump.inAir,
			.hasSyncJumpState = true,
			.syncJumpState = !jump.inAir ? 0 : jump.velocity > 0.0f ? 1 : 2,
			.hasIsTouchingGround = true,
			.isTouchingGround = !jump.inAir,
			.isInAir = jump.inAir,
			.hasGravityScale = true,
			.nativeGravityScale = gravityG,
			.hasGroundDistance = true,
			.groundDistanceM = jump.height - floor,
			.liveLFootY = query.lFootLocal[1],
			.liveRFootY = query.rFootLocal[1],
			.hasLiveFeet3D = liveFeet,
		};
		std::copy_n(query.lFootLocal, 3, air.liveLFootLocal);
		std::copy_n(query.rFootLocal, 3, air.liveRFootLocal);
		airStep = bank.airborne.Update(db, air, previousClip, previousClipTime, {}, &m_handoff);
		if (hilly) {
			footing.estimator.PushSample(in.timeSec, jump.height);
			const auto grade = footing.estimator.Update(in.timeSec, jump.height, state.trajectory.SmoothedVelX(), state.trajectory.SmoothedVelY(),
				footing.hasNormal, footing.normal, dt, airStep.isAirbornePose || airStep.isLandingPose);
			if (!combat) query.slopeState = grade;
		}
		const auto* clip = SelectAndSampleClips(state, SelectionInput(), query, sampled);
		m_posed = clip != nullptr;
		return m_posed;
	}

	ClipSelectionInput Body::SelectionInput() const noexcept
	{
		const auto mode = selection->activeBankMode;
		const bool combat = IsStrafeBankMode(mode);
		const bool lowerBody = IsLowerBodyOnlyBankMode(mode);
		float view = input.cameraYaw;
		if (input.turnsHipsItself && !query.isMoving) {
			constexpr float kMostRad = 1.25f;  // UpdateCombatStationary allows 1.31.
			const float hips = heading + selection->offsetRoot.AbsorbedYawOffsetCw(heading);
			view = Math::Wrap2Pi(hips + std::clamp(Math::WrapPi(view - hips), -kMostRad, kMostRad));
		}
		return {
			.feelCfg = feel,
			.airStep = airStep,
			.nowSec = input.timeSec,
			.deltaTime = input.dt,
			.capsulePos = { x, y, footing.hills.HeightAt(y) },
			.headingRad = heading,
			.preVisualHeading = previousVisualHeading,
			.cameraYawRad = view,
			.moveX = input.moveX,
			.moveY = input.moveY,
			.moveMag = std::hypot(input.moveX, input.moveY),
			.lastInputChangeNs = m_inputChangeNs,
			.isSneaking = input.crouch,
			.effectiveSprint = sprinting,
			.walkMode = walking,
			.inReversalPivot = !combat && move.inReversalPivot,
			.combatMode = combat,
			.lowerBodyOnly = lowerBody,
			.loweredWeapon = input.loweredWeapon,
			.armsHeld = input.armsHeld,
			.combatSnapAlign = input.snapAlign,
			.entryBlendSec = m_posed ? std::nullopt : std::optional(0.0f),
			.recordJoints = lowerBody ? &lowerJoints : &allJoints,
		};
	}
}
