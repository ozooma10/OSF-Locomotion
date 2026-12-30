// Drives the shipped clip-selection code (Animation/ClipSelection.cpp) with scripted input
// on the real banks and compares what it plays with tests/traces/clip_selection.txt.
//
//   (no arguments)   check invariants and compare with the recorded trace
//   --record         rewrite the recorded trace after an intended behavior change
//   --dump <file>    write every frame at full precision, plus random play, for comparing two builds

#include "Animation/ClipSelection.h"
#include "Animation/ClipLoader.h"
#include "Animation/StopFootLock.h"
#include "Math/LocomotionMath.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <numbers>
#include <random>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace
{
	using namespace OSF::Locomotion;
	using namespace OSF::Locomotion::Animation;
	using Config::FeelPreset;
	using Matching::QueryFeatures;
	using Matching::TrajectoryPredictor;

	constexpr float kDt = 1.0f / 60.0f;
	constexpr const char* kTracePath = "tests/traces/clip_selection.txt";
	constexpr float kPi = std::numbers::pi_v<float>;

	int g_failures = 0;

	void Fail(const std::string& message)
	{
		std::fprintf(stderr, "FAIL: %s\n", message.c_str());
		++g_failures;
	}

	struct Bank
	{
		Matching::MotionDatabase db;
		ClipLibrary              clips;

		[[nodiscard]] bool Load(const char* path)
		{
			std::string error;
			std::vector<std::string> files;
			if (db.LoadFromFile(path, error)) {
				for (const auto& clip : db.clips) files.push_back(clip.glbRelPath);
				if (LoadClipLibrary(db.rootDir, files, clips, error)) return true;
			}
			Fail(std::string("load ") + path + ": " + error);
			return false;
		}
	};

	struct Banks
	{
		Bank         holstered;
		Bank         combat;
		ResolvedBank firstPerson;

		[[nodiscard]] bool Load()
		{
			if (!holstered.Load("assets/gasp_holstered/holstered.mmdb") || !combat.Load("assets/gasp_combat/combat.mmdb")) return false;
			ResolvedBank forward, strafe;
			forward.BindBase(BankKind::Holstered, Matching::MotionDatabase(holstered.db), ClipLibrary(holstered.clips));
			strafe.BindBase(BankKind::Combat, Matching::MotionDatabase(combat.db), ClipLibrary(combat.clips));
			std::string error;
			if (strafe.BuildFirstPerson(forward, firstPerson, error)) return true;
			Fail("first-person bank: " + error);
			return false;
		}
	};

	// What the player and the game do on one frame.
	struct Frame
	{
		float moveX = 0.0f;
		float moveY = 0.0f;
		float camYaw = 0.0f;
		bool  sprint = false;
		bool  walk = false;
		bool  crouch = false;
		bool  airborne = false;
		bool  wallBlocked = false;
		bool  handsOnWall = false;
		bool  loweredWeapon = false;
		bool  freeOrbit = false;
		bool  release = false;  // Start handing the pose back, then take over again.
	};

	struct Scenario
	{
		const char*                 name;
		float                       seconds;
		bool                        combat;
		std::function<Frame(float)> at;
		bool                        firstPerson = false;  // With a strafe scenario.
	};

	const std::vector<Scenario>& Scenarios()
	{
		static const std::vector<Scenario> list{
			{ "jog_stop", 4.0f, false, [](float t) { return Frame{ .moveY = t > 0.4f && t < 2.4f ? 1.0f : 0.0f }; } },
			{ "jog_tap", 1.6f, false, [](float t) { return Frame{ .moveY = t > 0.4f && t < 0.55f ? 1.0f : 0.0f }; } },
			{ "walk_stop", 4.0f, false, [](float t) { return Frame{ .moveY = t > 0.4f && t < 2.4f ? 1.0f : 0.0f, .walk = true }; } },
			{ "jog_reversal", 5.0f, false, [](float t) {
				return Frame{ .moveY = t < 0.4f || t > 3.8f ? 0.0f : t < 2.0f ? 1.0f : -1.0f };
			} },
			{ "jog_cuts", 5.0f, false, [](float t) {
				Frame f{};
				if (t > 0.4f && t < 4.2f) (static_cast<int>(t / 0.9f) % 2 ? f.moveX : f.moveY) = 1.0f;
				return f;
			} },
			{ "camera_arc", 5.0f, false, [](float t) {
				return Frame{ .moveY = t > 0.4f && t < 4.2f ? 1.0f : 0.0f, .camYaw = t > 1.5f ? (t - 1.5f) * 1.1f : 0.0f };
			} },
			{ "sprint_reversal", 5.5f, false, [](float t) {
				return Frame{ .moveY = t < 0.4f || t > 4.4f ? 0.0f : t < 2.6f ? 1.0f : -1.0f, .sprint = t > 0.8f };
			} },
			{ "crouch", 6.0f, false, [](float t) {
				return Frame{ .moveY = t > 2.2f && t < 3.8f ? 1.0f : 0.0f, .crouch = t > 0.6f && t < 5.0f };
			} },
			{ "jog_jump", 4.5f, false, [](float t) {
				return Frame{ .moveY = t > 0.4f && t < 3.4f ? 1.0f : 0.0f, .airborne = t > 1.8f && t < 2.5f };
			} },
			{ "wall", 3.5f, false, [](float t) {
				return Frame{ .moveY = t > 0.4f && t < 2.8f ? 1.0f : 0.0f, .wallBlocked = t > 1.6f && t < 2.8f };
			} },
			{ "idle_break", 40.0f, false, [](float) { return Frame{}; } },
			{ "crouch_reversal", 5.0f, false, [](float t) {
				return Frame{ .moveY = t < 0.4f || t > 3.4f ? 0.0f : t < 2.0f ? 1.0f : -1.0f, .crouch = t < 4.2f };
			} },
			{ "crouch_pivot", 5.0f, false, [](float t) {
				Frame f{ .crouch = t < 4.2f };
				if (t > 0.8f && t < 0.95f) f.moveY = -1.0f;
				if (t > 2.4f && t < 2.55f) f.moveX = 1.0f;
				return f;
			} },
			{ "steered_reversal", 5.5f, false, [](float t) {
				return Frame{ .moveY = t < 0.4f || t > 4.4f ? 0.0f : t < 2.4f ? 1.0f : -1.0f,
					.camYaw = t > 2.4f ? std::min(t - 2.4f, 1.0f) * 0.9f : 0.0f, .sprint = true };
			} },
			{ "idle_jump", 3.5f, false, [](float t) { return Frame{ .airborne = t > 0.6f && t < 1.3f }; } },
			{ "short_taps", 5.0f, false, [](float t) {
				Frame f{ .walk = t < 2.0f };
				if (t > 0.4f && t < 0.45f) f.moveY = 1.0f;
				if (t > 2.4f && t < 2.45f) f.moveX = 1.0f;
				return f;
			} },
			{ "mashing", 5.0f, false, [](float t) {
				static constexpr float x[] = { 0, 1, 0, -1, 1, 0, 0, -1 };
				static constexpr float y[] = { 1, 0, -1, 0, 1, 0, 1, -1 };
				const int i = static_cast<int>(t / 0.19f) % 8;
				return t > 0.4f && t < 3.8f ? Frame{ .moveX = x[i], .moveY = y[i], .sprint = t > 2.0f } : Frame{};
			} },
			{ "strafe_jump", 4.5f, true, [](float t) {
				return Frame{ .moveX = t > 0.4f && t < 3.2f ? 1.0f : 0.0f, .airborne = t > 1.6f && t < 2.3f };
			} },
			{ "strafe_mashing", 5.0f, true, [](float t) {
				const int i = static_cast<int>(t / 0.27f) % 4;
				return t > 0.4f && t < 3.8f ? Frame{ .moveX = i == 0 ? 1.0f : i == 2 ? -1.0f : 0.0f,
					.moveY = i == 1 ? 1.0f : i == 3 ? -1.0f : 0.0f, .camYaw = t * 0.5f } : Frame{ .camYaw = t < 1 ? t * 0.5f : 1.9f };
			} },
			{ "crouch_turn_release", 5.0f, false, [](float t) {
				return Frame{ .moveY = t < 0.4f || t > 2.3f ? 0.0f : t < 2.0f ? 1.0f : -1.0f, .crouch = t < 4.2f };
			} },
			{ "early_sprint_reversal", 5.0f, false, [](float t) {
				return Frame{ .moveY = t < 0.4f || t > 3.8f ? 0.0f : t < 1.0f || t > 2.6f ? 1.0f : -1.0f, .sprint = true };
			} },
			{ "sprint_side_cut", 5.0f, false, [](float t) {
				Frame f{ .sprint = true };
				if (t > 0.4f && t < 2.0f) f.moveY = 1.0f;
				if (t >= 2.0f && t < 3.8f) { f.moveX = 1.0f; f.moveY = -1.0f; }
				return f;
			} },
			{ "strafe", 6.0f, true, [](float t) {
				Frame f{};
				if (t > 0.4f && t < 1.6f) f.moveY = 1.0f;
				else if (t >= 1.6f && t < 2.8f) f.moveX = -1.0f;
				else if (t >= 2.8f && t < 4.0f) f.moveX = 1.0f;
				return f;
			} },
			{ "strafe_turn", 4.0f, true, [](float t) { return Frame{ .camYaw = t > 0.8f ? kPi * 0.6f : 0.0f }; } },
			{ "strafe_crouch", 5.0f, true, [](float t) {
				return Frame{ .moveY = t > 1.8f && t < 3.4f ? -1.0f : 0.0f, .crouch = t > 0.6f && t < 4.2f };
			} },
			{ "first_person", 9.0f, true, [](float t) {
				Frame f{ .sprint = t > 1.6f && t < 2.6f, .walk = t > 6.4f, .crouch = t > 5.2f && t < 6.4f };
				if (t > 0.4f && t < 8.0f) f.moveY = t < 3.6f || t >= 5.2f ? 1.0f : t < 4.4f ? 0.0f : -1.0f;
				if (t > 2.6f && t < 4.4f) f.moveX = 1.0f;
				if (f.moveX != 0.0f && f.moveY != 0.0f) f.moveX = f.moveY = 0.7071f;
				return f;
			}, true },
		};
		return list;
	}

	// Presses keys at random, from single-frame taps to long holds. Reaches states the scripts
	// miss, such as a full blend stack. The same seed always gives the same play.
	[[nodiscard]] Scenario RandomPlay(std::uint32_t seed)
	{
		constexpr int kFrames = 1500;
		constexpr float kHoldSec[] = { 0.02f, 0.05f, 0.12f, 0.3f, 0.8f, 2.0f };
		std::minstd_rand random(seed + 1);
		const auto oneIn = [&](std::uint32_t n) { return random() % n == 0; };
		const bool lookAround = seed % 5 == 4;  // Combat, mostly standing and turning the camera.
		const bool combat = lookAround || seed % 3 == 2;
		std::vector<Frame> frames;
		while (frames.size() < kFrames) {
			Frame f{};
			if (!frames.empty()) f = frames.back();
			f.release = false;
			f.moveX = static_cast<float>(random() % 3) - 1.0f;
			f.moveY = static_cast<float>(random() % 3) - 1.0f;
			if (lookAround ? !oneIn(6) : oneIn(3)) f.moveX = f.moveY = 0.0f;
			if (lookAround || oneIn(4)) f.camYaw = static_cast<float>(random() % 628) * 0.01f;
			if (oneIn(4)) f.sprint = !f.sprint;
			if (oneIn(6)) f.walk = !f.walk;
			if (oneIn(lookAround ? 12 : 3)) f.crouch = !f.crouch;
			f.airborne = oneIn(lookAround ? 30 : 8);
			f.wallBlocked = oneIn(12);
			f.handsOnWall = f.wallBlocked && oneIn(2);
			f.loweredWeapon = combat && oneIn(8);
			f.freeOrbit = combat && oneIn(8);
			// Runs of short holds are what stack up blends.
			const auto shortest = seed % 2 ? 3u : 6u;
			const int hold = std::max(1, static_cast<int>(kHoldSec[random() % shortest] / kDt));
			frames.insert(frames.end(), static_cast<std::size_t>(hold), f);
			if (oneIn(40)) frames.back().release = true;
		}
		return { "random", static_cast<float>(kFrames) * kDt, combat, [frames = std::move(frames)](float t) {
			const auto i = static_cast<std::size_t>(std::lround(t / kDt));
			return i < kFrames ? frames[i] : Frame{ .camYaw = frames[kFrames - 1].camYaw };
		} };
	}

	// Stands in for the game: moves a capsule with the shipped SmoothMover and feeds each
	// frame to the shipped trajectory, airborne and clip-selection code.
	class Player
	{
	public:
		Player(const Banks& banks, FeelPreset preset, bool combat, bool firstPerson = false) :
			m_feel(Config::FeelProfile::MakePreset(preset)),
			m_combat(combat),
			m_firstPerson(firstPerson)
		{
			auto holsteredDb = banks.holstered.db;
			auto holsteredClips = banks.holstered.clips;
			auto combatDb = banks.combat.db;
			auto combatClips = banks.combat.clips;
			state.holsteredBank.BindBase(BankKind::Holstered, std::move(holsteredDb), std::move(holsteredClips));
			state.combatBank.BindBase(BankKind::Combat, std::move(combatDb), std::move(combatClips));
			state.holsteredBank.loaded = state.combatBank.loaded = true;
			const auto& clips = state.holsteredBank.Motion().Clips();
			state.BindSkeleton(clips);
			state.idleBreak.Configure(state.holsteredBank.Motion().Database());
			state.activeBankMode = firstPerson ? BankMode::kHolsteredStrafeFullBody :
				combat ? BankMode::kCombatLowerBody : BankMode::kHolsteredFullBody;
			if (firstPerson) (void)state.combatBank.SelectVariant(&banks.firstPerson);

			std::vector<std::uint16_t> indices;
			const auto names = clips.skeleton->joint_names();
			for (std::size_t i = 0; i < static_cast<std::size_t>(clips.NumJoints()); ++i) {
				const auto& rest = clips.restPose[i];
				auto& joint = m_vanillaPose.emplace_back();
				std::memcpy(joint.pos, rest.pos, sizeof(joint.pos));
				std::memcpy(joint.rot, rest.rot, sizeof(joint.rot));
				if (!combat || firstPerson || BlendTier(Math::ToLower(names[i])) < 2) {
					indices.push_back(static_cast<std::uint16_t>(i));
				}
			}
			m_recordJoints.Bind(indices);
		}

		const Matching::PoseHistory*       entryHistory = nullptr;
		const Matching::PoseHistoryJoints* entryJoints = nullptr;

		[[nodiscard]] const Matching::ClipEntry* Step(const Frame& in)
		{
			m_nowSec += kDt;
			if (in.moveX != m_last.moveX || in.moveY != m_last.moveY) {
				m_inputChangeNs = static_cast<std::uint64_t>(m_nowSec * 1e9);
			}
			m_last = in;
			if (in.release && state.mode == DriveMode::kActive) state.mode = DriveMode::kReleasing;

			const float visualHeading = Move(in);
			QueryFeatures query{};
			UpdateTrajectory(in, visualHeading, query);
			query.loopsOnly = m_firstPerson;

			auto& bank = state.ActiveBank();
			const auto& db = bank.Motion().Database();
			const float nextTime = state.localTimeSec + kDt * state.playRate;
			const AirborneStepResult air = bank.airborne.Update(db, AirInput(in, query), state.currentClip, nextTime);
			return Select(in, visualHeading, air, query);
		}

		ClipSelectionState state;
		SampledFrame       sampled{};
		float              capX = 0.0f;
		float              capY = 0.0f;
		float              heading = 0.0f;

	private:
		// Starfield moves the player in first person.
		[[nodiscard]] float StrafeSpeed(const Frame& in) const
		{
			if (!m_firstPerson) return in.walk ? 1.8f : 3.75f;
			return in.crouch ? 2.0f : in.walk ? Movement::kWalkSpeedMps :
				in.sprint && in.moveY > 0.0f ? Movement::kSprintSpeedMps : Movement::kJogSpeedMps;
		}

		[[nodiscard]] float Move(const Frame& in)
		{
			const bool active = state.mode == DriveMode::kActive;
			if (m_combat) {
				m_move = m_mover.StepStrafe(in.moveX, in.moveY, in.crouch ? 2.0f : StrafeSpeed(in), in.camYaw, kDt, m_feel.mover,
					in.crouch, sampled.rootMotion);
				heading = in.camYaw;
			} else {
				m_move = m_mover.Step(in.moveX, in.moveY, in.sprint, in.walk, in.camYaw, heading, kDt, m_feel.mover,
					in.crouch, sampled.rootMotion);
				float yaw = m_move.yawVelRadS * kDt;
				(void)m_move.stopHeading.Resolve(heading, kDt, std::hypot(in.moveX, in.moveY), yaw);
				heading = Math::Wrap2Pi(heading + yaw);
			}
			if (in.wallBlocked) m_move.velX = m_move.velY = 0.0f;
			capX += m_move.velX * kDt;
			capY += m_move.velY * kDt;
			m_mover.ObserveCapsulePosition(capX, capY, kDt, false);
			m_offsetCw = active ? state.offsetRoot.VisualYawOffsetCw() : 0.0f;
			if (m_firstPerson) state.travelFacing.Update(in.moveX, in.moveY, state.ActiveBank().airborne.Phase());
			if (!active) return heading;
			return m_combat ? Math::Wrap2Pi(heading + m_offsetCw) : state.offsetRoot.VisualWorldHeading(heading);
		}

		void UpdateTrajectory(const Frame& in, float visualHeading, QueryFeatures& query)
		{
			const auto speeds = state.ActiveBank().Motion().ClipSpeeds();
			auto cfg = m_feel.trajectory;
			cfg.walkClipSpeedMps = speeds.walk;
			cfg.jogClipSpeedMps = speeds.jog;
			cfg.sprintClipSpeedMps = speeds.sprint;
			cfg.forwardClips = state.ActiveBank().Motion().ForwardClips();
			if (m_combat) {
				const bool standing = !Movement::HasActiveMoveInput(std::hypot(in.moveX, in.moveY)) && state.trajectory.SmoothedSpeedXY() < 0.30f;
				state.trajectory.UpdateHistoryStrafe(TrajectoryPredictor::StrafeHistoryInput{
					.timeSec = m_nowSec,
					.capX = capX,
					.capY = capY,
					.headingRad = heading,
					.camYawRad = in.camYaw,
					.moveX = in.moveX,
					.moveY = in.moveY,
					.sprintHeld = in.sprint,
					.walkMode = in.walk,
					.isCrouching = in.crouch,
					.hasNativeSpeed = true,
					.nativeSpeedMps = StrafeSpeed(in),
					.offsetRootYawCw = m_firstPerson ? state.StrafeQueryOffsetCw(heading, true, standing) : m_offsetCw,
					.hasAuthVel = true,
					.authVelX = m_move.velX,
					.authVelY = m_move.velY,
					.simDtSec = kDt,
				}, query, cfg);
				return;
			}
			const auto prediction = m_mover.CapturePredictionState();
			state.trajectory.UpdateHistory(TrajectoryPredictor::HistoryInput{
				.timeSec = m_nowSec,
				.capX = capX,
				.capY = capY,
				.headingRad = visualHeading,
				.camYawRad = in.camYaw,
				.moveX = in.wallBlocked ? 0.0f : in.moveX,
				.moveY = in.wallBlocked ? 0.0f : in.moveY,
				.sprintHeld = in.sprint && !in.crouch,
				.walkMode = in.walk,
				.inReversalHint = m_move.inReversalPivot,
				.isCrouching = in.crouch,
				.committedTurnSign = m_move.committedTurnSign,
				.hasAuthVel = true,
				.authVelX = m_move.velX,
				.authVelY = m_move.velY,
				.desiredPhysSpeedMps = m_move.targetSpeed,
				.capsuleTurnSign = m_move.activeTurnSign,
				.simDtSec = kDt,
				.moverState = in.wallBlocked ? nullptr : &prediction,
				.outgoing = state.ActiveBank().Motion().Database().FindPlayableClip(state.currentClip),
			}, query, cfg);
			CarryWalkSupport(query, state.footLock);
		}

		template <class T>
		void SetFeet(T& out) const
		{
			const auto& feet = state.poseHistory;
			out.hasLiveFeet3D = feet.valid;
			if (!feet.valid) return;
			out.liveLFootY = feet.lFoot.y;
			out.liveRFootY = feet.rFoot.y;
			const float left[3]{ feet.lFoot.x, feet.lFoot.y, feet.lFoot.z };
			const float right[3]{ feet.rFoot.x, feet.rFoot.y, feet.rFoot.z };
			std::memcpy(out.liveLFootLocal, left, sizeof(left));
			std::memcpy(out.liveRFootLocal, right, sizeof(right));
		}

		[[nodiscard]] AirborneInput AirInput(const Frame& in, const QueryFeatures& query)
		{
			// A 0.7 s hop: up and down along a parabola.
			m_airSec = in.airborne ? m_airSec + kDt : 0.0f;
			AirborneInput out{};
			out.nowSec = m_nowSec;
			out.dt = kDt;
			out.capsuleZ = std::max(0.0f, m_airSec * (0.7f - m_airSec) * 4.9f);
			out.actualSpeedXY = query.actualSpeedXY;
			out.desiredSpeedXY = query.desiredSpeedXY;
			out.hasMoveIntent = query.isMoving;
			out.walkMode = in.walk;
			out.sprintHeld = in.sprint;
			out.isSneaking = in.crouch;
			out.jumpPressed = in.airborne && m_airSec < 0.1f;
			out.inReversal = m_combat ? query.strafeReversal : (m_move.inReversalPivot || query.inReversal);
			out.enteringFromYield = state.mode != DriveMode::kActive;
			out.firstPersonPose = m_firstPerson;
			out.inJumpState = in.airborne;
			out.hasSyncJumpState = true;
			out.syncJumpState = !in.airborne ? 0 : m_airSec < 0.2f ? 1 : 2;
			out.hasIsTouchingGround = true;
			out.isTouchingGround = !in.airborne;
			out.isInAir = in.airborne;
			out.hasGroundDistance = in.airborne;
			out.groundDistanceM = out.capsuleZ;
			SetFeet(out);
			return out;
		}

		[[nodiscard]] const Matching::ClipEntry* Select(
			const Frame&              in,
			float                     visualHeading,
			const AirborneStepResult& air,
			QueryFeatures&            query)
		{
			(void)state.CopyFootPoseFeatures(query);
			const float moveX = in.wallBlocked ? 0.0f : in.moveX;
			const float moveY = in.wallBlocked ? 0.0f : in.moveY;
			const ClipSelectionInput input{
				.feelCfg = m_feel,
				.airStep = air,
				.nowSec = m_nowSec,
				.deltaTime = kDt,
				.capsulePos = { capX, capY, 0.0f },
				.headingRad = heading,
				.preVisualHeading = visualHeading,
				.cameraYawRad = in.camYaw,
				.moveX = moveX,
				.moveY = moveY,
				.moveMag = std::hypot(moveX, moveY),
				.lastInputChangeNs = m_inputChangeNs,
				.isSneaking = in.crouch,
				.effectiveSprint = in.sprint && !in.crouch && std::hypot(moveX, moveY) > 0.08f,
				.walkMode = in.walk,
				.inReversalPivot = !m_combat && m_move.inReversalPivot,
				.combatMode = m_combat,
				.lowerBodyOnly = m_combat && !m_firstPerson,
				.loweredWeapon = in.loweredWeapon,
				.cameraFreeOrbiting = in.freeOrbit,
				.wallBlocked = in.wallBlocked,
				.wallPlanted = in.handsOnWall,
				.firstPersonPose = m_firstPerson,
				.entryPose = &m_vanillaPose,
				.entryHistory = entryHistory,
				.entryJoints = entryJoints,
				.recordJoints = &m_recordJoints,
			};
			return SelectAndSampleClips(state, input, query, sampled);
		}

		Config::FeelProfile                      m_feel;
		bool                                     m_combat;
		bool                                     m_firstPerson;
		Movement::SmoothMover                    m_mover;
		Movement::SmoothMover::StepOutput        m_move{};
		std::vector<Matching::InertialPoseJoint> m_vanillaPose;
		Matching::PoseHistoryJoints              m_recordJoints;
		Frame                                    m_last{};
		double                                   m_nowSec = 0.0;
		std::uint64_t                            m_inputChangeNs = 1;
		float                                    m_offsetCw = 0.0f;
		float                                    m_airSec = 0.0f;
	};

	struct Traces
	{
		std::ostringstream summary;  // Clip switches and a sample every quarter second.
		std::ostringstream full;     // Every frame, exact.
	};

	[[nodiscard]] std::uint64_t PoseHash(const std::vector<Matching::InertialPoseJoint>& pose)
	{
		std::uint64_t hash = 14695981039346656037ull;
		const auto add = [&](const float* values, int count) {
			for (int i = 0; i < count; ++i) {
				std::uint32_t bits = 0;
				std::memcpy(&bits, values + i, sizeof(bits));
				hash = (hash ^ bits) * 1099511628211ull;
			}
		};
		for (const auto& joint : pose) {
			add(joint.pos, 3);
			add(joint.rot, 4);
		}
		return hash;
	}

	void Run(const Banks& banks, const Scenario& scenario, FeelPreset preset, const char* presetName, bool full, Traces& out)
	{
		const std::string label = std::string(scenario.name) + "/" + presetName;
		out.summary << "# " << label << '\n';
		if (full) out.full << "# " << label << '\n';
		Player player(banks, preset, scenario.combat, scenario.firstPerson);
		const auto& state = player.state;
		std::int32_t previous = -1;
		const int scripted = static_cast<int>(std::lround(scenario.seconds / kDt));
		const auto idling = [&] {
			const auto* clip = state.ActiveBank().Motion().Database().FindPlayableClip(state.currentClip);
			return clip && clip->gait == Matching::ClipGait::kIdle && clip->isLoop;
		};
		// Every script ends standing still. Let the last stop or stance change play out.
		int i = 0;
		for (; i < scripted || (!idling() && i < scripted + 360); ++i) {
			const auto* clip = player.Step(scenario.at(static_cast<float>(i) * kDt));
			if (!clip) return Fail(label + ": no clip on frame " + std::to_string(i));
			const auto* primary = state.blendStack.PrimarySlot();
			if (!primary || primary->clipIndex != state.currentClip) {
				return Fail(label + ": blend stack and current clip disagree on frame " + std::to_string(i));
			}
			for (const auto& joint : state.displayedPose) {
				const float length = joint.rot[0] * joint.rot[0] + joint.rot[1] * joint.rot[1] +
					joint.rot[2] * joint.rot[2] + joint.rot[3] * joint.rot[3];
				if (!(std::abs(length - 1.0f) < 0.01f) || !std::isfinite(joint.pos[0] + joint.pos[1] + joint.pos[2])) {
					return Fail(label + ": invalid pose on frame " + std::to_string(i));
				}
			}
			const auto& s = player.sampled;
			const auto& rm = s.rootMotion;
			const bool switched = state.currentClip != previous || s.SwitchedClip();
			previous = state.currentClip;
			char line[512];
			if (switched || i % 15 == 0) {
				std::snprintf(line, sizeof(line), "%d %s %.3f %.3f %.3f %.3f %.3f %d %s\n", i, clip->name.c_str(),
					state.localTimeSec, state.playRate, s.effectiveRootSpeed, s.offsetRootCw, s.orientWarpCw,
					static_cast<int>(rm.mode), ToString(s.switchReason));
				out.summary << line;
			}
			if (full) {
				std::snprintf(line, sizeof(line),
					"%d %s %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %d %.9g %d %.9g %d %.9g %.9g %.9g %.9g %.9g %.9g %zu %d %016llx %s\n",
					i, clip->name.c_str(), state.localTimeSec, state.playRate, s.clipRootSpeed, s.effectiveRootSpeed,
					s.effectiveYawRateCcw, s.contactL, s.contactR, s.offsetRootCw, s.orientWarpCw,
					static_cast<int>(rm.mode), rm.speedMps, rm.postApex, rm.yawRateCw, rm.hasYawRate, rm.stopHeadingRad,
					player.capX, player.capY, player.heading, state.lastSwitchSec, state.idleBreak.NextIntervalSec(),
					state.blendStack.ActiveCount(), state.stackInertializer.IsActive(),
					static_cast<unsigned long long>(PoseHash(state.displayedPose)), ToString(s.switchReason));
				out.full << line;
			}
		}
		if (!idling()) Fail(label + ": did not settle to idle");
	}

	// Turning clips carry the body along their own path. That must stop when the camera
	// makes the turn, or the body slides across the screen while the view swings.
	// After a change of bank the legs leave the pose they had before it met the ground, with the speed it had. The other
	// joints show the new clip at once, because ArmHandOver blends them.
	void TestEntryFromAnotherHistory(const Banks& banks)
	{
		constexpr float kLiftM = 0.10f, kStepM = 0.01f;
		Player player(banks, FeelPreset::kNatural, /*combat=*/false);
		auto& state = player.state;
		for (int i = 0; i < 90; ++i) {
			if (!player.Step({ .moveY = 1.0f })) return Fail("entry history: no clip");
		}
		constexpr std::array<std::uint16_t, 3> kLegs{ 1, 2, 3 };
		Matching::PoseHistoryJoints legs;
		legs.Bind(kLegs);
		Matching::PoseHistory ground;
		ground.Resize(state.displayedPose.size());
		auto pose = state.displayedPose;
		for (auto& joint : pose) joint.pos[2] += kLiftM - kStepM;
		ground.Record(pose, kDt);
		for (auto& joint : pose) joint.pos[2] += kStepM;
		ground.Record(pose, kDt);

		player.entryHistory = &ground;
		player.entryJoints = &legs;
		if (!player.Step({ .moveY = 1.0f, .release = true })) return Fail("entry history: no clip after the change");
		const auto off = [&](std::size_t joint) { return state.displayedPose[joint].pos[2] - pose[joint].pos[2]; };
		for (const auto joint : kLegs) {
			// A frame of the speed, less a little that the new clip already takes.
			if (off(joint) < 0.5f * kStepM || off(joint) > 1.1f * kStepM) {
				return Fail("entry history: leg joint " + std::to_string(joint) + " moved " + std::to_string(off(joint) * 100.0f) + " cm");
			}
		}
		for (std::size_t i = 4; i < state.displayedPose.size(); ++i) {
			if (std::memcmp(&state.displayedPose[i], &state.targetPose[i], sizeof(state.displayedPose[i])) != 0) {
				return Fail("entry history: joint " + std::to_string(i) + " is not in the new clip");
			}
		}
		for (int i = 0; i < 30; ++i) (void)player.Step({ .moveY = 1.0f });
		if (state.inertializer.IsActive()) Fail("entry history: the blend never ends");
	}

	void TestTurnTravelStaysOffCameraTurns(const Banks& banks)
	{
		constexpr float kTurnSec = 1.7f;
		for (const bool sprint : { false, true }) {
			for (const float side : { -1.0f, 1.0f }) {
				for (const bool camera : { false, true }) {
					Player player(banks, FeelPreset::kNatural, false);
					bool turned = false;
					float travel = 0.0f;
					for (int i = 0; i < 180; ++i) {
						const float t = static_cast<float>(i) * kDt;
						Frame in{ .moveY = t > 0.4f ? 1.0f : 0.0f, .sprint = sprint };
						if (camera) in.camYaw = side * 2.2f * std::clamp((t - kTurnSec) / 0.25f, 0.0f, 1.0f);
						else if (t > kTurnSec) in = { .moveX = side, .sprint = sprint };
						const auto* clip = player.Step(in);
						turned |= clip && clip->isTurn;
						travel = std::max(travel, player.sampled.turnTravel.weight);
					}
					const std::string label = std::string(sprint ? "sprint " : "jog ") + (side < 0.0f ? "left " : "right ") +
						(camera ? "camera turn" : "key turn");
					if (!turned) Fail(label + " never played a turning clip");
					if (camera ? travel > 0.0f : travel < 0.5f)
						Fail(label + ": turn travel weight " + std::to_string(travel));
				}
			}
		}
	}

	// A fast sweep past the cut used to pick the opposite 90-degree clip for a few frames.
	void TestCameraCutsTurnTheRightWay(const Banks& banks)
	{
		for (const float side : { -1.0f, 1.0f }) {
			for (const float degrees : { 130.0f, 140.0f }) {
				for (const float sweepSec : { 0.2f, 0.3f }) {
					for (int phase = 0; phase < 4; ++phase) {
						Player player(banks, FeelPreset::kNatural, false);
						const float turnSec = 1.5f + 0.11f * static_cast<float>(phase);
						bool turned = false, wrongWay = false;
						for (int i = 0; i < 180; ++i) {
							const float t = static_cast<float>(i) * kDt;
							const float k = std::clamp((t - turnSec) / sweepSec, 0.0f, 1.0f);
							const auto* clip = player.Step({ .moveY = t > 0.4f ? 1.0f : 0.0f,
								.camYaw = side * degrees * kPi / 180.0f * k * k * (3.0f - 2.0f * k), .sprint = true });
							if (!clip || !clip->isTurn) continue;
							turned = true;
							wrongWay |= clip->turnDir * side < 0.0f;
						}
						const std::string label = std::string(side < 0.0f ? "left " : "right ") + std::to_string(static_cast<int>(degrees)) +
							" degree sweep over " + std::to_string(static_cast<int>(sweepSec * 1000.0f)) + " ms, phase " + std::to_string(phase);
						if (!turned) Fail(label + " never played a turning clip");
						if (wrongWay) Fail(label + " played a clip for the other side");
					}
				}
			}
		}
	}

	// In first person the body turns into its travel and goes ahead with the clips of third person. Only backing away
	// keeps it facing the view, with the strafe clips. It keeps the pace of the player without ever playing a start,
	// stop or cut, and no sidestep shows on the way.
	void TestFirstPersonDirections(const Banks& banks)
	{
		struct Gait
		{
			const char* name;
			const char* ahead;
			const char* strafe;
			Frame       keys;
			float       speed;
		};
		const Gait gaits[]{
			{ "walk", "M_Relaxed_Walk_Loop_F", "M_Neutral_Walk_Loop_", { .walk = true }, Movement::kWalkSpeedMps },
			{ "jog", "M_Relaxed_Run_Loop_F", "M_Neutral_Run_Loop_", {}, Movement::kJogSpeedMps },
			{ "sprint", "M_Relaxed_Sprint_Loop_F", "M_Neutral_Sprint_Loop_", { .sprint = true }, Movement::kSprintSpeedMps },
			{ "crouch", "M_Relaxed_Crouch_Loop_F", "M_Neutral_Crouch_Loop_", { .crouch = true }, 2.0f },
		};
		struct Direction
		{
			const char* name;
			float       x, y;
		};
		constexpr float kDiagonal = 0.7071f;
		constexpr Direction directions[]{ { "F", 0, 1 }, { "FL", -kDiagonal, kDiagonal }, { "FR", kDiagonal, kDiagonal }, { "LL", -1, 0 },
			{ "RL", 1, 0 }, { "B", 0, -1 }, { "BL", -kDiagonal, -kDiagonal }, { "BR", kDiagonal, -kDiagonal } };
		for (const auto& gait : gaits) {
			for (const auto& direction : directions) {
				if (gait.keys.sprint && direction.y <= 0) continue;
				// Ahead, to the side and ahead again, so that both ways between the two kinds of clip are played.
				Player player(banks, FeelPreset::kNatural, true, true);
				const std::string label = std::string("first person ") + gait.name + ' ' + direction.name;
				const bool backing = direction.y < 0;
				const float turnCw = backing ? 0.0f : std::atan2(direction.x, direction.y);
				for (int i = 0; i < 360; ++i) {
					const float t = static_cast<float>(i) * kDt;
					const bool aside = t >= 2.4f && t < 4.2f;
					Frame in = gait.keys;
					if (t > 0.4f) {
						in.moveX = aside ? direction.x : 0.0f;
						in.moveY = aside ? direction.y : 1.0f;
					}
					const auto* clip = player.Step(in);
					if (!clip || !clip->isLoop || (!backing && clip->name.starts_with(gait.strafe))) {
						Fail(label + " left the loops ahead for " + (clip ? clip->name : "nothing"));
						break;
					}
					if (t < 1.4f || (t >= 2.4f && t < 3.2f) || (t >= 4.2f && t < 5.4f)) continue;
					const auto expected = aside && backing ? std::string(gait.strafe) + direction.name : std::string(gait.ahead);
					if (const float turned = player.sampled.offsetRootCw; std::abs(turned - (aside ? turnCw : 0.0f)) > 0.03f) {
						Fail(label + " after " + std::to_string(t) + " s: turned " + std::to_string(turned * 180.0f / kPi) + " degrees");
						break;
					}
					// The mover slows the player down off the straight line, so measure the pace straight ahead only.
					const float pace = player.state.playRate * player.sampled.clipRootSpeed;
					if (clip->name != expected || (!aside && std::abs(pace / gait.speed - 1.0f) > 0.06f)) {
						Fail(label + " after " + std::to_string(t) + " s: " + clip->name + " at " + std::to_string(pace) + " m/s");
						break;
					}
				}
			}
		}
		for (std::uint32_t seed = 0; seed < 15; ++seed) {
			const auto play = RandomPlay(seed);
			Player player(banks, FeelPreset::kNatural, true, true);
			for (int i = 0; i < 1500; ++i) {
				const auto* clip = player.Step(play.at(static_cast<float>(i) * kDt));
				if (clip && clip->PlaysInFirstPerson() && clip->frameCount) continue;
				Fail("first person, random play " + std::to_string(seed) + ": " + (clip ? clip->name : "no clip"));
				break;
			}
		}
	}

	// The body swings from one side to the other past the view, holds its turn in the air, and faces the view again once it
	// stands. It does all of that without a jump, and without stepping around as it does when the view turns.
	void TestFirstPersonTurns(const Banks& banks)
	{
		constexpr float kSide = kPi / 2.0f;
		Player player(banks, FeelPreset::kNatural, true, true);
		float before = 0.0f;
		for (int i = 0; i < 480; ++i) {
			const float t = static_cast<float>(i) * kDt;
			Frame in{ .airborne = t >= 3.4f && t < 4.1f };
			if (t > 0.4f && t < 5.4f) in.moveX = t < 2.0f || t >= 4.1f ? 1.0f : -1.0f;
			if (t >= 3.5f && t < 4.1f) in.moveX = 1.0f;
			const auto* clip = player.Step(in);
			const float turned = player.sampled.offsetRootCw;
			const std::string label = "first person, side to side after " + std::to_string(t) + " s: ";
			if (!clip) return Fail(label + "no clip");
			if (clip->isStandTurn) return Fail(label + "stepped around with " + clip->name);
			if (std::abs(turned) > kSide + 0.01f || std::abs(turned - before) > 0.35f) {
				return Fail(label + "went from " + std::to_string(before) + " to " + std::to_string(turned));
			}
			before = turned;
			const bool settled = (t > 1.2f && t < 2.0f) || (t > 2.9f && t < 4.0f) || (t > 5.1f && t < 5.4f) || t > 6.2f;
			const float expected = t > 5.4f ? 0.0f : t < 2.0f || t > 4.1f ? kSide : -kSide;
			if (settled && std::abs(turned - expected) > 0.05f) return Fail(label + "turned " + std::to_string(turned));
		}
		// A stick on its way back from the side, and from backing away.
		TravelFacing stick;
		const auto turn = [&](float degrees) {
			stick.Update(std::sin(degrees * kPi / 180.0f), std::cos(degrees * kPi / 180.0f), AirbornePhase::kGrounded);
			return stick.OffsetCw() * 180.0f / kPi;
		};
		if (std::abs(turn(105.0f) - 105.0f) > 0.1f || turn(120.0f) != 0.0f || turn(105.0f) != 0.0f || std::abs(turn(95.0f) - 95.0f) > 0.1f) {
			Fail("a stick between sideways and backward makes the body swing around");
		}
	}

	// How far the line between the thighs is turned from the capsule, in degrees.
	[[nodiscard]] float HipTurn(const Player& player)
	{
		const auto& skeleton = *player.state.ActiveBank().Motion().Clips().skeleton;
		const auto position = [&](std::string_view name) {
			int joint = 0;
			while (Math::ToLower(skeleton.joint_names()[joint]) != name) ++joint;
			RigMath::Vec3 point{};
			for (; joint >= 0; joint = skeleton.joint_parents()[joint]) {
				const auto& bone = player.state.displayedPose[joint];
				point = RigMath::QuatRotate(bone.rot, point) + RigMath::Vec3{ bone.pos[0], bone.pos[1], bone.pos[2] };
			}
			return point;
		};
		const auto hips = position("r_thigh") - position("l_thigh");
		return Math::WrapPi(player.sampled.offsetRootCw + std::atan2(-hips.y, hips.x)) * 180.0f / kPi;
	}

	// Straightening out of a diagonal walk with a raised weapon used to throw the hips 120 degrees sideways.
	void TestStrafesStraightenOut(const Banks& banks)
	{
		for (const float side : { -1.0f, 1.0f }) {
			float most = 0.0f;
			for (int phase = 0; phase < 24; ++phase) {
				Player player(banks, FeelPreset::kNatural, true);
				const int change = 120 + 3 * phase;
				for (int i = 0; i < change + 60; ++i) {
					Frame in{ .walk = true };
					if (i >= 24) in.moveY = i < change ? 0.707f : 1.0f;
					if (i >= 24 && i < change) in.moveX = 0.707f * side;
					if (!player.Step(in)) return Fail("diagonal walk: no clip on frame " + std::to_string(i));
					if (i >= change) most = std::max(most, std::abs(HipTurn(player)));
				}
			}
			if (!(most < 50.0f)) {
				Fail(std::string(side < 0.0f ? "left" : "right") + " diagonal to forward walk turned the hips " +
					std::to_string(static_cast<int>(most)) + " degrees");
			}
		}
	}

	// Side foot changes start with the hips turned left. They keep the legs apart while the hips
	// still are, but used to swing them back by up to 60 degrees once they had turned right.
	void TestSideStepsKeepTheHipsTurning(const Banks& banks)
	{
		struct Step { const char* name; float x, y; bool walk, helps; };
		constexpr Step steps[] = {
			{ "walk forward right to right", 1, 1, true, false }, { "jog forward right to right", 1, 1, false, false },
			{ "walk back left to left", -1, -1, true, false }, { "jog back left to left", -1, -1, false, false },
			{ "walk forward left to left", -1, 1, true, true }, { "jog back right to right", 1, -1, false, true },
		};
		for (const auto& step : steps) {
			float back = 0.0f;
			bool played = false;
			for (int phase = 0; phase < 24; ++phase) {
				Player player(banks, FeelPreset::kNatural, true);
				const int change = 120 + 3 * phase;
				float strides = 180.0f, during = 180.0f;
				for (int i = 0; i < change + 75; ++i) {
					Frame in{ .walk = step.walk };
					if (i >= 24) in.moveX = i < change ? 0.707f * step.x : step.x;
					if (i >= 24 && i < change) in.moveY = 0.707f * step.y;
					const auto* clip = player.Step(in);
					if (!clip) return Fail(std::string(step.name) + ": no clip on frame " + std::to_string(i));
					if (i < change - 40) continue;
					auto& low = i < change || i >= change + 50 ? strides : during;
					low = std::min(low, HipTurn(player));
					played |= i >= change && clip->footChange == Matching::FootChangeKind::kSide;
				}
				back = std::max(back, strides - during);
			}
			if (step.helps && !played) Fail(std::string(step.name) + " never changed feet");
			if (!(back < 20.0f)) Fail(std::string(step.name) + " turned the hips back " + std::to_string(static_cast<int>(back)) + " degrees");
		}
	}

	[[nodiscard]] bool SameLine(const std::string& expected, const std::string& actual)
	{
		// Columns: frame, clip, clip time, then the rest.
		constexpr int kClipColumn = 1;
		constexpr int kTimeColumn = 2;
		constexpr float kRounding = 0.0021f;
		// Nearby idle frames match almost equally well, so rounding in a rebuilt bank can
		// change where an idle loop starts. Everything else about the switch must still agree.
		constexpr float kIdlePhaseSec = 0.25f;
		std::istringstream a(expected), b(actual);
		std::string x, y;
		bool idleLoop = false;
		for (int column = 0;; ++column) {
			const bool hasA = static_cast<bool>(a >> x);
			const bool hasB = static_cast<bool>(b >> y);
			if (hasA != hasB) return false;
			if (!hasA) return true;
			if (column == kClipColumn) idleLoop = x.ends_with("_Idle_Loop");
			if (x == y) continue;
			char* endX = nullptr;
			char* endY = nullptr;
			const float fx = std::strtof(x.c_str(), &endX);
			const float fy = std::strtof(y.c_str(), &endY);
			// Integers and names must match exactly. Allow last-digit rounding in the rest.
			const float tolerance = idleLoop && column == kTimeColumn ? kIdlePhaseSec : kRounding;
			if (*endX || *endY || x.find('.') == std::string::npos || !(std::abs(fx - fy) <= tolerance)) return false;
		}
	}

	void Compare(const std::string& actual)
	{
		std::ifstream file(kTracePath);
		if (!file) return Fail(std::string("missing ") + kTracePath + " (create it with --record)");
		std::istringstream lines(actual);
		std::string want, got, section;
		int differences = 0;
		std::string failedSection;
		while (true) {
			const bool hasWant = static_cast<bool>(std::getline(file, want));
			const bool hasGot = static_cast<bool>(std::getline(lines, got));
			if (!hasWant && !hasGot) break;
			if (hasWant && want.starts_with("banks ") && want != got) {
				return Fail("the motion banks differ from the recorded ones (" + want + " vs " + got +
					"). Check the change, then use --record");
			}
			if (hasWant && want.starts_with("#")) section = want;
			if (hasWant && hasGot && SameLine(want, got)) continue;
			if (section != failedSection) {
				failedSection = section;
				if (++differences <= 8) {
					std::fprintf(stderr, "%s\n  recorded: %s\n  now:      %s\n", section.c_str(),
						hasWant ? want.c_str() : "<end>", hasGot ? got.c_str() : "<end>");
				}
			}
			if (hasWant != hasGot) break;
		}
		if (differences) Fail(std::to_string(differences) + " traces changed. If intended, use --record");
	}
}

int main(int argc, char** argv)
{
	const std::string_view command = argc > 1 ? argv[1] : "";
	const bool dump = command == "--dump" && argc == 3;
	if (argc > 1 && !dump && !(command == "--record" && argc == 2)) {
		std::fprintf(stderr, "Usage: [--record | --dump <file>]\n");
		return 2;
	}

	Banks banks;
	if (!banks.Load()) return 1;
	Traces traces;
	traces.summary << "banks " << banks.holstered.db.clips.size() << ' ' << banks.holstered.db.frames.size() << ' '
	               << banks.combat.db.clips.size() << ' ' << banks.combat.db.frames.size() << '\n';
	const std::pair<FeelPreset, const char*> presets[] = {
		{ FeelPreset::kNatural, "natural" }, { FeelPreset::kWeighted, "weighted" }, { FeelPreset::kSnappy, "snappy" }
	};
	for (const auto& scenario : Scenarios()) {
		for (const auto& [preset, name] : presets) Run(banks, scenario, preset, name, dump, traces);
	}

	TestEntryFromAnotherHistory(banks);
	TestTurnTravelStaysOffCameraTurns(banks);
	TestCameraCutsTurnTheRightWay(banks);
	TestStrafesStraightenOut(banks);
	TestFirstPersonTurns(banks);
	TestSideStepsKeepTheHipsTurning(banks);
	TestFirstPersonDirections(banks);

	if (dump) {
		for (std::uint32_t seed = 0; seed < 120; ++seed) {
			const auto& [preset, name] = presets[seed % 3];
			Run(banks, RandomPlay(seed), preset, (std::to_string(seed) + "/" + name).c_str(), true, traces);
		}
		std::ofstream(argv[2], std::ios::binary) << traces.full.str();
	} else if (command == "--record") {
		if (g_failures == 0) std::ofstream(kTracePath, std::ios::binary) << traces.summary.str();
	} else {
		Compare(traces.summary.str());
	}
	if (g_failures == 0) std::printf("osf-locomotion-clip-selection-test: PASS\n");
	return g_failures ? 1 : 0;
}
