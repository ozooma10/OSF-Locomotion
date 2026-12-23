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
#include <numeric>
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
		Bank holstered;
		Bank combat;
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
		Player(const Banks& banks, FeelPreset preset, bool combat) :
			m_feel(Config::FeelProfile::MakePreset(preset)),
			m_combat(combat),
			m_lowerBodyOnly(combat)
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
			state.activeBankMode = combat ? BankMode::kCombatLowerBody : BankMode::kHolsteredFullBody;

			const auto names = clips.skeleton->joint_names();
			for (std::size_t i = 0; i < static_cast<std::size_t>(clips.NumJoints()); ++i) {
				const auto& rest = clips.restPose[i];
				auto& joint = vanillaPose.emplace_back();
				std::memcpy(joint.pos, rest.pos, sizeof(joint.pos));
				std::memcpy(joint.rot, rest.rot, sizeof(joint.rot));
				if (!combat || BlendTier(Math::ToLower(names[i])) < 2) {
					m_recordJoints.push_back(static_cast<std::uint16_t>(i));
				}
			}
		}

		// Strafing with the weapon holstered: the combat bank, driving the whole body.
		void HolsterStrafe()
		{
			m_lowerBodyOnly = false;
			state.activeBankMode = BankMode::kHolsteredStrafeFullBody;
			m_recordJoints.resize(vanillaPose.size());
			std::iota(m_recordJoints.begin(), m_recordJoints.end(), std::uint16_t{ 0 });
		}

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
		bool               vanillaIdle = false;
		std::vector<Matching::InertialPoseJoint> vanillaPose;  // What the game animates underneath.

	private:
		[[nodiscard]] float Move(const Frame& in)
		{
			const bool active = state.mode == DriveMode::kActive;
			if (m_combat) {
				m_move = m_mover.StepStrafe(in.moveX, in.moveY, in.crouch ? 2.0f : 3.75f, in.camYaw, kDt, m_feel.mover,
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
			if (m_combat) {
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
					.nativeSpeedMps = 3.75f,
					.offsetRootYawCw = m_offsetCw,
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
				.lowerBodyOnly = m_lowerBodyOnly,
				.loweredWeapon = in.loweredWeapon,
				.cameraFreeOrbiting = in.freeOrbit,
				.wallBlocked = in.wallBlocked,
				.wallPlanted = in.handsOnWall,
				.entryPose = &vanillaPose,
				.vanillaIdle = vanillaIdle,
				.vanillaPose = &vanillaPose,
				.recordJoints = m_recordJoints,
			};
			return SelectAndSampleClips(state, input, query, sampled);
		}

		Config::FeelProfile                      m_feel;
		bool                                     m_combat;
		bool                                     m_lowerBodyOnly;
		Movement::SmoothMover                    m_mover;
		Movement::SmoothMover::StepOutput        m_move{};
		std::vector<std::uint16_t>               m_recordJoints;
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
		Player player(banks, preset, scenario.combat);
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

	using Pose = std::vector<Matching::InertialPoseJoint>;

	// Compares poses by joint name.
	class PoseProbe
	{
	public:
		explicit PoseProbe(const ClipLibrary& clips)
		{
			for (const char* name : clips.skeleton->joint_names()) m_names.push_back(Math::ToLower(name));
		}

		[[nodiscard]] std::size_t Find(std::string_view name) const
		{
			const auto it = std::ranges::find(m_names, name);
			if (it == m_names.end()) Fail("skeleton has no " + std::string(name));
			return it == m_names.end() ? 0u : static_cast<std::size_t>(it - m_names.begin());
		}

		[[nodiscard]] static float DegBetween(const float a[4], const float b[4])
		{
			float inverse[4], delta[4], turn[3];
			Math::QuatConj(a, inverse);
			Math::QuatMul(inverse, b, delta);
			Math::QuatToScaledAngleAxis(delta, turn);
			return std::hypot(turn[0], turn[1], turn[2]) * Math::kRadToDeg;
		}

		// Largest difference in the legs and hips, or in everything above them.
		[[nodiscard]] float Difference(const Pose& a, const Pose& b, bool upper) const
		{
			float worst = 0.0f;
			for (std::size_t i = 0; i < m_names.size(); ++i) {
				if ((BlendTier(m_names[i]) != 0) == upper) worst = std::max(worst, DegBetween(a[i].rot, b[i].rot));
			}
			return worst;
		}

		// How far the chest or head aims from the same bone of another pose, seen from outside the body.
		[[nodiscard]] float Aim(const Pose& a, const Pose& b, bool head) const
		{
			const auto aim = [&](const Pose& pose, float out[4]) {
				std::ranges::copy(pose[Find("com")].rot, out);
				for (const char* bone : { "c_spine", "c_spine1", "c_spine2", "c_chest", "c_neck", "c_neck1", "c_head" }) {
					if (!head && std::string_view(bone) == "c_neck") break;
					Math::QuatMul(out, pose[Find(bone)].rot, out);
				}
			};
			float qa[4], qb[4];
			aim(a, qa);
			aim(b, qb);
			return DegBetween(qa, qb);
		}

		// Tilt of the chest from upright in degrees, whichever way it goes.
		[[nodiscard]] float Lean(const Pose& pose) const
		{
			float chest[4];
			std::ranges::copy(pose[Find("com")].rot, chest);
			for (const char* bone : { "c_spine", "c_spine1", "c_spine2", "c_chest" }) Math::QuatMul(chest, pose[Find(bone)].rot, chest);
			const auto& neck = pose[Find("c_neck")].pos;
			const auto up = RigMath::QuatRotate(chest, { neck[0], neck[1], neck[2] });
			return std::acos(std::clamp(up.z / RigMath::Length(up), -1.0f, 1.0f)) * Math::kRadToDeg;
		}

		[[nodiscard]] float Arms(const Pose& a, const Pose& b) const
		{
			float worst = 0.0f;
			for (const char* bone : { "l_clavicle", "l_biceps", "l_forearm", "l_wrist", "r_clavicle", "r_biceps", "r_forearm", "r_wrist" }) {
				worst = std::max(worst, DegBetween(a[Find(bone)].rot, b[Find(bone)].rot));
			}
			return worst;
		}

		void Turn(Pose& pose, std::string_view bone, const std::array<float, 3>& axis, float degrees) const
		{
			auto& rot = pose[Find(bone)].rot;
			float turn[4];
			Math::QuatAxisAngle(axis.data(), degrees * Math::kDegToRad, turn);
			Math::QuatMul(turn, rot, rot);
		}

	private:
		std::vector<std::string> m_names;
	};

	// Coming to rest hands the torso and arms to Starfield's idle. The legs, the gaze and the clips stay ours.
	void TestVanillaIdle(const Banks& banks)
	{
		const PoseProbe probe(banks.holstered.clips);
		// An upright stance, side on, with the feet and arms elsewhere and the head turned to track something.
		const auto stance = [&](float facing) {
			Player player(banks, FeelPreset::kNatural, false);
			for (int i = 0; i < 90; ++i) (void)player.Step({});
			auto pose = player.state.displayedPose;
			probe.Turn(pose, "com", { 0.0f, 0.0f, 1.0f }, facing);
			probe.Turn(pose, "l_thigh", { 1.0f, 0.0f, 0.0f }, 15.0f);
			probe.Turn(pose, "c_spine1", { 1.0f, 0.0f, 0.0f }, 9.0f);
			probe.Turn(pose, "c_neck", { 0.0f, 0.0f, 1.0f }, 20.0f);
			probe.Turn(pose, "c_head", { 0.0f, 0.0f, 1.0f }, 40.0f);
			for (const char* bone : { "l_clavicle", "r_clavicle", "l_forearm", "r_wrist" }) probe.Turn(pose, bone, { 0.0f, 1.0f, 0.0f }, 9.0f);
			for (const char* bone : { "l_biceps", "r_biceps" }) probe.Turn(pose, bone, { 1.0f, 0.0f, 0.0f }, 12.0f);
			return pose;
		};
		const auto vanilla = stance(-25.0f);
		const float upright = probe.Lean(vanilla);
		// Its chest, turned to face the way our hips do.
		const auto chestOff = [&](const Pose& pose) {
			const auto hips = [&](const Pose& of, float out[4]) { Math::QuatMul(of[probe.Find("com")].rot, of[probe.Find("c_hips")].rot, out); };
			float ours[4], theirs[4];
			hips(pose, ours);
			hips(vanilla, theirs);
			auto faced = vanilla;
			probe.Turn(faced, "com", { 0.0f, 0.0f, 1.0f }, SignedTwistZRad(ours, theirs) * Math::kRadToDeg);
			return probe.Aim(pose, faced, false);
		};
		const auto standsLikeVanilla = [&](const Player& player, const Player& own, const std::string& label) {
			const auto& pose = player.state.displayedPose;
			const float arms = probe.Arms(pose, vanilla);
			const float chest = chestOff(pose);
			const float gaze = probe.Aim(pose, own.state.displayedPose, true);
			const float legs = probe.Difference(pose, own.state.displayedPose, false);
			if (arms > 0.1f || chest > 0.1f || gaze > 0.2f || legs > 0.01f || player.sampled.vanillaIdle != 1.0f) {
				Fail(label + ": arms " + std::to_string(arms) + ", chest " + std::to_string(chest) + ", gaze " + std::to_string(gaze) +
					", legs " + std::to_string(legs) + " deg off at weight " + std::to_string(player.sampled.vanillaIdle));
			}
		};

		struct Case { const char* name; bool strafe; float sprintSec; bool walk; };
		for (const auto& [name, strafe, sprintSec, walk] : { Case{ "jog", false, 9.0f, false }, Case{ "walk", false, 9.0f, true },
				Case{ "sprint", false, 0.8f, false }, Case{ "strafe", true, 9.0f, false } }) {
			const std::string label = std::string("vanilla idle after a ") + name;
			Player own(banks, FeelPreset::kNatural, strafe), blended(banks, FeelPreset::kNatural, strafe);
			blended.vanillaIdle = true;
			for (auto* player : { &own, &blended }) {
				player->vanillaPose = vanilla;
				if (strafe) player->HolsterStrafe();
			}
			// How far each joint gets from our own pose, and how much faster than ours it ever turns in one frame.
			std::vector<float> widest(vanilla.size()), extra(vanilla.size());
			Pose lastOwn, last;
			int rest = 0;                      // When the body stopped,
			int ownLean = 0, blendedLean = 0;  // and the last frame each leaned more than 4 degrees off Starfield's stance.
			float lowest = 180.0f, dip = 0.0f, fastest = 0.0f, lastLean = 0.0f;  // How evenly the chest came up.
			// Stand, move, stop and stand for under 3 s, before our own idle would play a gesture. Then move off again.
			for (int i = 0; i < 432; ++i) {
				const float t = static_cast<float>(i) * kDt;
				const Frame in{ .moveY = (t > 0.6f && t < 2.6f) || t > 6.2f ? 1.0f : 0.0f, .sprint = t > sprintSec, .walk = walk };
				const auto* ownClip = own.Step(in);
				const auto* clip = blended.Step(in);
				if (!clip || clip != &blended.state.ActiveBank().Motion().Database().clips[own.state.currentClip] || clip->name != ownClip->name) {
					return Fail(label + " changed the clip on frame " + std::to_string(i));
				}
				const auto& pose = blended.state.displayedPose;
				if (probe.Difference(pose, own.state.displayedPose, false) > 0.01f) return Fail(label + " moved the legs on frame " + std::to_string(i));
				const auto& ownPose = own.state.displayedPose;
				for (std::size_t joint = 0; joint < pose.size(); ++joint) {
					widest[joint] = std::max(widest[joint], PoseProbe::DegBetween(pose[joint].rot, ownPose[joint].rot));
					if (i > 0) {
						extra[joint] = std::max(extra[joint], PoseProbe::DegBetween(pose[joint].rot, last[joint].rot) -
							PoseProbe::DegBetween(ownPose[joint].rot, lastOwn[joint].rot));
					}
				}
				lastOwn = ownPose;
				last = pose;
				if ((i == 150 || i == 431) &&
				    (blended.sampled.vanillaIdle != 0.0f || probe.Difference(pose, own.state.displayedPose, true) > 0.01f)) {
					Fail(label + ": moving still shows it on frame " + std::to_string(i));
				}
				if (i == 34 || i == 370) standsLikeVanilla(blended, own, label);
				if (i > 156 && i < 370) {
					if (blended.sampled.effectiveRootSpeed > 0.05f) rest = i;
					if (std::abs(probe.Lean(own.state.displayedPose) - upright) > 4.0f) ownLean = i;
					const float lean = probe.Lean(pose);
					if (std::abs(lean - upright) > 4.0f) blendedLean = i;
					lowest = std::min(lowest, lean);
					dip = std::max(dip, lean - lowest);
					if (rest > 0 && rest < i) fastest = std::max(fastest, (lastLean - lean) / kDt);
					lastLean = lean;
				}
			}
			float largest = 0.0f;
			for (std::size_t joint = 0; joint < widest.size(); ++joint) {
				if (widest[joint] > 2.0f) largest = std::max(largest, extra[joint] / widest[joint]);
			}
			std::printf("  %s: upright %.2f s after coming to rest (our own idle: %.2f s), adding at most %.0f%% of the way in one frame\n",
				label.c_str(), static_cast<float>(blendedLean - rest) * kDt, static_cast<float>(ownLean - rest) * kDt, 100.0f * largest);
			std::printf("    the chest leans back in by %.1f degrees and straightens at up to %.0f degrees/s once still\n", dip, fastest);
			if (rest == 0 || blendedLean - rest > 18) Fail(label + " stays hunched");
			if (dip > 6.0f || fastest > 55.0f) Fail(label + " snaps upright");
			if (largest > 0.3f) Fail(label + " pops");
		}

		// Every clip that leads into the standing idle knows when it gets there, and no other clip does.
		for (const auto* source : { &banks.holstered, &banks.combat }) {
			ResolvedBank bank;
			Matching::MotionDatabase db = source->db;
			ClipLibrary clips = source->clips;
			bank.BindBase(source == &banks.holstered ? BankKind::Holstered : BankKind::Combat, std::move(db), std::move(clips));
			int settling = 0;
			for (std::size_t i = 0; i < bank.Database().clips.size(); ++i) {
				const auto& clip = bank.Database().clips[i];
				const float rest = bank.RestSec(static_cast<std::int32_t>(i));
				const bool ends = !clip.isCrouch && (clip.isStop || clip.isStanceTransition || clip.name.contains("_Land_Stand_"));
				const bool stands = !clip.isCrouch && (clip.isStandTurn || clip.isMicroStep || (clip.gait == Matching::ClipGait::kIdle && clip.isLoop));
				const bool right = ends ? rest > 0.0f && VanillaIdle::Settled(clip.DurationSec(), rest) == 1.0f && VanillaIdle::Settled(0.0f, rest) < 0.5f
					: stands ? VanillaIdle::Settled(0.0f, rest) == 1.0f : VanillaIdle::Settled(clip.DurationSec(), rest) == 0.0f;
				if (!right) Fail(clip.name + " settles at " + std::to_string(rest) + " of " + std::to_string(clip.DurationSec()) + " s");
				settling += ends;
			}
			if (settling == 0) Fail("no clip settles into the standing idle");
		}

		// Changing the setting while standing eases across.
		{
			Player own(banks, FeelPreset::kNatural, false), blended(banks, FeelPreset::kNatural, false);
			own.vanillaPose = blended.vanillaPose = vanilla;
			for (int i = 0; i < 150; ++i) {
				blended.vanillaIdle = i >= 30 && i < 90;
				const auto last = blended.state.displayedPose;
				(void)own.Step({});
				(void)blended.Step({});
				if (i >= 30 && probe.Difference(blended.state.displayedPose, last, true) > 3.0f) {
					Fail("changing the standing idle pops on frame " + std::to_string(i) + ": " + std::to_string(probe.Difference(blended.state.displayedPose, last, true)) + " deg");
				}
				if (i == 89) standsLikeVanilla(blended, own, "switching to vanilla's idle");
			}
			if (probe.Difference(blended.state.displayedPose, own.state.displayedPose, true) > 0.1f) Fail("switching back leaves vanilla's idle behind");
		}

		// Our gestures would bring our own stance back. Crouching and packs with their own idle keep theirs.
		for (const bool pack : { false, true }) {
			for (const bool crouch : { false, true }) {
				Player player(banks, FeelPreset::kNatural, false);
				player.vanillaPose = vanilla;
				player.vanillaIdle = true;
				ResolvedBank replaced;
				if (pack) {
					const auto& base = player.state.holsteredBank.Motion();
					const ResolvedBank::Override idle[]{ { "pack", "idle.standing", base.Database(), base.Clips(), base.FindSlot("idle.standing").value() } };
					std::string error;
					if (!base.ApplyOverrides(idle, replaced, error) || !player.state.holsteredBank.SelectVariant(&replaced)) return Fail("replace the idle: " + error);
				}
				bool gestured = false;
				float shown = 0.0f;
				for (int i = 0; i < 1200; ++i) {
					const auto* clip = player.Step({ .crouch = crouch });
					gestured |= clip && clip->isIdleBreak;
					if (i > 120) shown = std::max(shown, player.sampled.vanillaIdle);
				}
				const bool vanillaStance = !pack && !crouch;
				if (gestured == vanillaStance || (shown > 0.0f) != vanillaStance) {
					Fail(std::string(pack ? "pack" : "built-in") + (crouch ? " crouch" : " standing") + " idle: gestures " +
						(gestured ? "played" : "missing") + ", vanilla weight " + std::to_string(shown));
				}
			}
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
	if (!banks.holstered.Load("assets/gasp_holstered/holstered.mmdb") ||
	    !banks.combat.Load("assets/gasp_combat/combat.mmdb")) {
		return 1;
	}
	Traces traces;
	traces.summary << "banks " << banks.holstered.db.clips.size() << ' ' << banks.holstered.db.frames.size() << ' '
	               << banks.combat.db.clips.size() << ' ' << banks.combat.db.frames.size() << '\n';
	const std::pair<FeelPreset, const char*> presets[] = {
		{ FeelPreset::kNatural, "natural" }, { FeelPreset::kWeighted, "weighted" }, { FeelPreset::kSnappy, "snappy" }
	};
	for (const auto& scenario : Scenarios()) {
		for (const auto& [preset, name] : presets) Run(banks, scenario, preset, name, dump, traces);
	}

	TestTurnTravelStaysOffCameraTurns(banks);
	TestCameraCutsTurnTheRightWay(banks);
	TestVanillaIdle(banks);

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
