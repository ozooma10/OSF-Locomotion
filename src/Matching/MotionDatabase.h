#pragma once

// Engine-free binary v1/v2/v3 Motion-Matching Database (.mmdb) reader.
// Matches OSF Locomotion/tools/retarget_gasp/retarget_starfield.py byte-for-byte.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

namespace OSF::Locomotion::Matching
{
	inline constexpr char          kMmdbMagic[4] = { 'M', 'M', 'D', 'B' };
	inline constexpr std::uint32_t kMmdbVersionV1 = 1;
	inline constexpr std::uint32_t kMmdbVersionV2 = 2;
	inline constexpr std::uint32_t kMmdbVersion = 3;
	inline constexpr std::uint32_t kMmdbFrameStrideV1 = 140;
	inline constexpr std::uint32_t kMmdbFrameStrideV2 = 148;
	inline constexpr std::uint32_t kMmdbTrajSamples = 5;  // (-0.2, +0.2, +0.4, +0.6, +1.0)s

	struct MmdbHeader
	{
		char          magic[4]{};
		std::uint32_t version = 0;
		std::uint32_t clipCount = 0;
		std::uint32_t totalFrameCount = 0;
		std::uint32_t frameStrideBytes = 0;
		std::uint32_t reserved = 0;
	};
	static_assert(sizeof(MmdbHeader) == 24);

	struct MmdbClipDisk
	{
		char          name[64]{};
		char          glbRelPath[64]{};
		float         fps = 30.0f;
		std::uint32_t frameCount = 0;
		std::uint32_t startFrameIndex = 0;
		std::uint32_t flags = 0;  // bit 0=isLoop, bit 1=hasBakedEntryWindow, bits 8..19=entryStart, 20..31=entryEnd

		[[nodiscard]] bool ValidFor(std::uint32_t totalFrames) const noexcept
		{
			// frameLocalIndex stores zero-based uint16_t indices. Avoid wrapping start + count.
			return std::isfinite(fps) && fps > 0.0f && frameCount > 0 && frameCount <= 65536u &&
			       startFrameIndex < totalFrames && frameCount <= totalFrames - startFrameIndex;
		}
	};
	static_assert(sizeof(MmdbClipDisk) == 144);

	struct MmdbFrame
	{
		float lFootLocal[3]{};
		float rFootLocal[3]{};
		float lFootVel[3]{};
		float rFootVel[3]{};
		float hipsVel[3]{};
		float trajPosXY[kMmdbTrajSamples][2]{};
		float trajDirXY[kMmdbTrajSamples][2]{};
		float rootSpeedXY = 0.0f;
		float rootYawRate = 0.0f;
		float contactL = 0.0f;
		float contactR = 0.0f;
		// UE 5.8 authored per-frame curves (mmdb v2/v3; default 1.0 / 0.0 when loading legacy v1):
		float enableWarping = 1.0f;
		float disableAdditiveLeans = 0.0f;
	};
	static_assert(sizeof(MmdbFrame) == 164);

	// Cache-friendly 3-tier 4-wide SSE2 AoSoA blocks built once at load time for MotionMatcher.
	// Hot trajectory/speed block is scanned first so rejected 4-frame blocks never touch the
	// direction or foot/hips pose cache lines.
	struct alignas(16) SoaTrajBlock4
	{
		float trajPosX[kMmdbTrajSamples][4]{};
		float trajPosY[kMmdbTrajSamples][4]{};
		float futDispX[4]{};
		float futDispY[4]{};
		float rootSpeedXY[4]{};
		float remStopDistM[4]{};
	};
	static_assert(sizeof(SoaTrajBlock4) == 224 && alignof(SoaTrajBlock4) == 16);

	struct alignas(16) SoaDirBlock4
	{
		float trajDirX[kMmdbTrajSamples][4]{};
		float trajDirY[kMmdbTrajSamples][4]{};
	};
	static_assert(sizeof(SoaDirBlock4) == 160 && alignof(SoaDirBlock4) == 16);

	struct alignas(16) SoaPoseBlock4
	{
		float lFootX[4]{};
		float lFootY[4]{};
		float lFootZ[4]{};
		float rFootX[4]{};
		float rFootY[4]{};
		float rFootZ[4]{};
		float lFootVelX[4]{};
		float lFootVelY[4]{};
		float lFootVelZ[4]{};
		float rFootVelX[4]{};
		float rFootVelY[4]{};
		float rFootVelZ[4]{};
		float hipsVelX[4]{};
		float hipsVelY[4]{};
		float hipsVelZ[4]{};
	};
	static_assert(sizeof(SoaPoseBlock4) == 240 && alignof(SoaPoseBlock4) == 16);

	enum class ClipGait : std::uint8_t
	{
		kIdle = 0,
		kStandTurn,
		kWalk,
		kRunLoop,
		kRunStart,
		kRunStop,
		kRunTurn,
		kSprint,
		kTransition,
		kCrouch,
		kJump,
		kSlide,
	};

	enum class JumpClipKind : std::uint8_t
	{
		kNone = 0,
		kStart,
		kStepOff,
		kFallLoop,
		kLandLight,
		kLandHeavy,
	};

	enum class SlideClipKind : std::uint8_t
	{
		kNone = 0,
		kIntoRun,
		kIntoSprint,
		kLoop,
		kOutStandIdle,
		kOutCrouchIdle,
		kOutWalk,
		kOutCrouch,
		kOutRun,
		kOutSprint,
	};

	// A sideways step preserves facing. A reface starts forward and turns during the plant.
	enum class StopStyle : std::uint8_t
	{
		kForward, kLeft, kRight, kBack, kLeft90, kRight90, kLeft180, kRight180
	};

	enum class ClipKind : std::uint8_t
	{
		kLoop = 0,
		kIdle,
		kIdleBreak,
		kStart,
		kStop,
		kMicroStep,
		kTurn,
		kStandTurn,
		kPivot,
		kBoxCut,
		kGaitTransition,
		kStanceTransition,
		kJump,
		kSlide,
	};

	enum class JumpDirection : std::uint8_t { kForward, kBack, kLeft, kRight };
	enum class FootChangeKind : std::uint8_t { kNone, kForward, kSide };

	// Slot semantics are independent of the provider's filename, clip length and pose.
	struct ClipRole
	{
		bool          isLoop = false;
		bool          isTurn = false;
		bool          isTurn180 = false;
		bool          isStandTurn = false;
		bool          isPivot = false;
		bool          isBoxCut = false;
		bool          isStart = false;
		bool          isStop = false;
		StopStyle     stopStyle = StopStyle::kForward;
		[[nodiscard]] bool RefacingStop() const noexcept { return stopStyle >= StopStyle::kLeft90; }
		bool          isMicroStep = false;
		bool          isTransition = false;
		bool          isStanceTransition = false;
		bool          isIdleBreak = false;
		bool          isCrouch = false;
		bool          isJump = false;
		bool          isSlide = false;
		bool          isArcLoop = false;
		// Steering and foot transfers require live history and explicit entry frames.
		// These belong to the destination slot even when a pack supplies the pose.
		std::int8_t    sprintTrack = -1;
		FootChangeKind footChange = FootChangeKind::kNone;
		[[nodiscard]] bool RequiresGroundSelector() const noexcept
		{
			return sprintTrack >= 0 || footChange != FootChangeKind::kNone;
		}
		JumpDirection jumpDirection = JumpDirection::kForward;
		JumpClipKind  jumpKind = JumpClipKind::kNone;
		// Target gait for Jump Start/Off/Land clips: 0=Stand, 1=Walk, 2=Run, 3=Sprint.
		std::uint8_t  jumpTargetGait = 0;
		// Lead foot side for Jump Start/Off/Land clips: -1=Lfoot, +1=Rfoot, 0=Any.
		std::int8_t   jumpFootSide = 0;
		SlideClipKind slideKind = SlideClipKind::kNone;
		// Lead foot side for Slide Into clips: -1=Lfoot, +1=Rfoot, 0=Any.
		std::int8_t   slideFootSide = 0;
		// Gait IDs for Transition_* clips: 1 = Walk, 2 = Run, 3 = Sprint (0 = non-transition).
		std::uint8_t  transFromGait = 0;
		std::uint8_t  transToGait = 0;
		// Slope loop direction: +1 = uphill (_Slope_up_), -1 = downhill (_Slope_down_), 0 = flat.
		std::int8_t   slopeDir = 0;
		// Turn direction for moving Turn clips: -1 = left (_L_), +1 = right (_R_), 0 = non-turn.
		std::int8_t   turnDir = 0;
		// Curved-arc loop direction (_Arc_*_L / _R): -1 = left, +1 = right, 0 = straight.
		std::int8_t   arcDir = 0;
		ClipGait      gait = ClipGait::kRunLoop;

		// Primary behavioral category derived from the role flags (kStanceTransition takes
		// precedence over isTransition since Stand_to_Crouch / Crouch_to_Stand set both).
		[[nodiscard]] ClipKind Kind() const noexcept
		{
			if (isJump) return ClipKind::kJump;
			if (isSlide) return ClipKind::kSlide;
			if (isStanceTransition) return ClipKind::kStanceTransition;
			if (isIdleBreak) return ClipKind::kIdleBreak;
			if (isTransition) return ClipKind::kGaitTransition;
			if (isStandTurn || gait == ClipGait::kStandTurn) return ClipKind::kStandTurn;
			if (isPivot) return ClipKind::kPivot;
			if (isBoxCut) return ClipKind::kBoxCut;
			if (isTurn) return ClipKind::kTurn;
			if (isMicroStep) return ClipKind::kMicroStep;
			if (isStop) return ClipKind::kStop;
			if (isStart) return ClipKind::kStart;
			if (gait == ClipGait::kIdle) return ClipKind::kIdle;
			return ClipKind::kLoop;
		}
		[[nodiscard]] bool IsTurn180() const noexcept { return isTurn && isTurn180; }
		[[nodiscard]] bool IsTurn90() const noexcept { return isTurn && !isTurn180; }
		[[nodiscard]] bool IsStrafePivotOrCut() const noexcept { return isPivot || isBoxCut; }
		[[nodiscard]] bool IsStopOrMicroStep() const noexcept { return isStop || isMicroStep; }
		[[nodiscard]] bool IsExcludedFromGroundedSearch() const noexcept
		{
			return RequiresGroundSelector() || isIdleBreak || isStanceTransition || isJump || isSlide;
		}
		[[nodiscard]] std::uint8_t LoopGaitId() const noexcept
		{
			if (!isLoop) return 0u;
			if (gait == ClipGait::kWalk) return 1u;
			if (gait == ClipGait::kRunLoop) return 2u;
			if (gait == ClipGait::kSprint) return 3u;
			return 0u;
		}

		[[nodiscard]] static ClipRole FromLegacyName(const std::string& name, bool loop) noexcept
		{
			ClipRole e;
			e.isLoop = loop;
			e.isJump = (name.find("_Jump_") != std::string::npos);
			if (e.isJump) {
				if (name.contains("_Jump_B_")) e.jumpDirection = JumpDirection::kBack;
				// Standing left landings use LR, while moving landings and starts use LL.
				else if (name.contains("_Jump_LL_") || name.contains("_Jump_LR_")) e.jumpDirection = JumpDirection::kLeft;
				else if (name.contains("_Jump_RL_")) e.jumpDirection = JumpDirection::kRight;
			} else if (name.starts_with("M_Neutral_Sprint_")) {
				static constexpr std::array<std::string_view, 6> kSteering{
					"M_Neutral_Sprint_Loop_F_L_20", "M_Neutral_Sprint_Loop_F_R_20",
					"M_Neutral_Sprint_Diamond_FL_FR_Lfoot", "M_Neutral_Sprint_Diamond_FL_FR_Rfoot",
					"M_Neutral_Sprint_Diamond_FR_FL_Lfoot", "M_Neutral_Sprint_Diamond_FR_FL_Rfoot"
				};
				const auto track = std::ranges::find(kSteering, name);
				if (track != kSteering.end()) e.sprintTrack = static_cast<std::int8_t>(track - kSteering.begin());
			} else if (name.starts_with("M_Neutral_Run_Shuffle_") || name.starts_with("M_Neutral_Walk_Shuffle_") ||
			           name.starts_with("M_Relaxed_Run_Switch_") || name.starts_with("M_Relaxed_Walk_Switch_")) {
				e.footChange = name.contains("_Shuffle_F_") ? FootChangeKind::kForward : FootChangeKind::kSide;
			}
			e.isSlide = !e.isJump && (name.find("_Slide_") != std::string::npos);
			const bool isSpecial = e.isJump || e.isSlide;
			e.isTransition = !isSpecial && (name.find("Transition_") != std::string::npos);
			e.isStanceTransition =
				!isSpecial &&
				((name.find("Stand_to_Crouch") != std::string::npos) ||
				 (name.find("Crouch_to_Stand") != std::string::npos));
			e.isStandTurn = !isSpecial && !e.isTransition &&
			                ((name.find("Stand_Turn") != std::string::npos) ||
			                 (name.find("Idle_Turn") != std::string::npos));
			e.isPivot = !isSpecial && !e.isTransition &&
			            (name.find("_Pivot_") != std::string::npos);
			e.isBoxCut = !isSpecial && !e.isTransition &&
			             (name.find("_Box_") != std::string::npos);
			e.isTurn = !isSpecial && !e.isTransition && !e.isStandTurn &&
			           (name.find("_Turn_") != std::string::npos);
			e.isTurn180 = !isSpecial && (name.find("_180") != std::string::npos);
			e.isStart = !isSpecial && (name.find("_Start") != std::string::npos);
			e.isStop = !isSpecial && (name.find("_Stop") != std::string::npos);
			if (e.isStop && name.starts_with("M_Relaxed_")) {
				if (name.contains("_Reface_Stop_090_L_")) e.stopStyle = StopStyle::kLeft90;
				else if (name.contains("_Reface_Stop_090_R_")) e.stopStyle = StopStyle::kRight90;
				else if (name.contains("_Reface_Stop_180_L_")) e.stopStyle = StopStyle::kLeft180;
				else if (name.contains("_Reface_Stop_180_R_")) e.stopStyle = StopStyle::kRight180;
				else if (name.contains("_Stop_LL_")) e.stopStyle = StopStyle::kLeft;
				else if (name.contains("_Stop_RL_")) e.stopStyle = StopStyle::kRight;
				else if (name.contains("_Stop_B_")) e.stopStyle = StopStyle::kBack;
				e.isTurn180 = false;  // Never enter reversal logic for a stop.
			}
			e.isMicroStep = !isSpecial && (name.find("avoid_idle_move_") != std::string::npos);
			e.isIdleBreak = !isSpecial && (name.find("Idle_Break") != std::string::npos);
			e.isCrouch = !isSpecial &&
			             (name.find("Crouch") != std::string::npos) &&
			             (name.find("Crouch_to_Stand") == std::string::npos);
			if (name.find("_Slope_up_") != std::string::npos) {
				e.slopeDir = 1;
			} else if (name.find("_Slope_down_") != std::string::npos) {
				e.slopeDir = -1;
			}
			e.isArcLoop = !isSpecial && (name.find("_Arc_") != std::string::npos);
			if (e.isArcLoop) {
				if (name.size() >= 2 && name.compare(name.size() - 2, 2, "_L") == 0) {
					e.arcDir = -1;
				} else if (name.size() >= 2 && name.compare(name.size() - 2, 2, "_R") == 0) {
					e.arcDir = 1;
				}
			}
			if (e.isTurn || e.isStandTurn || e.isStart) {
				if (name.find("_L_") != std::string::npos ||
				    (name.size() >= 2 && name.compare(name.size() - 2, 2, "_L") == 0)) {
					e.turnDir = -1;
				} else if (name.find("_R_") != std::string::npos ||
				           (name.size() >= 2 && name.compare(name.size() - 2, 2, "_R") == 0)) {
					e.turnDir = 1;
				}
			}
			e.gait = ClassifyName(name, e.isLoop);
			ParseTransitionGaits(name, e.transFromGait, e.transToGait);
			ParseJumpMeta(name, e.jumpKind, e.jumpTargetGait, e.jumpFootSide);
			ParseSlideMeta(name, e.slideKind, e.slideFootSide);
			return e;
		}

	private:
		[[nodiscard]] static ClipGait ClassifyName(const std::string& name, bool isLoop) noexcept
		{
			if (name.find("_Jump_") != std::string::npos) return ClipGait::kJump;
			if (name.find("_Slide_") != std::string::npos) return ClipGait::kSlide;
			if (name.find("Transition_") != std::string::npos) return ClipGait::kTransition;
			if (name.find("Stand_Turn") != std::string::npos || name.find("Idle_Turn") != std::string::npos) {
				return ClipGait::kStandTurn;
			}
			if (name.find("avoid_idle_move_") != std::string::npos) return ClipGait::kWalk;
			if (name.find("Idle") != std::string::npos) return ClipGait::kIdle;
			if (name.find("Crouch") != std::string::npos) return ClipGait::kCrouch;
			if (name.find("Sprint") != std::string::npos) return ClipGait::kSprint;
			if (name.find("Walk") != std::string::npos) return ClipGait::kWalk;
			if (name.find("Run_Turn") != std::string::npos ||
			    name.find("Run_Pivot") != std::string::npos ||
			    name.find("Run_Box") != std::string::npos) {
				return ClipGait::kRunTurn;
			}
			if (name.find("Run_Stop") != std::string::npos || name.find("Run_Reface_Stop") != std::string::npos) return ClipGait::kRunStop;
			if (name.find("Run_Start") != std::string::npos || name.find("Run_Reface_Start") != std::string::npos) return ClipGait::kRunStart;
			return isLoop ? ClipGait::kRunLoop : ClipGait::kRunStart;
		}

		static void ParseJumpMeta(
			const std::string& name,
			JumpClipKind&      kind,
			std::uint8_t&      targetGait,
			std::int8_t&       footSide) noexcept
		{
			kind = JumpClipKind::kNone;
			targetGait = 0;
			footSide = 0;
			if (name.find("_Jump_") == std::string::npos) {
				return;
			}
			if (name.find("Loop_Fall") != std::string::npos) {
				kind = JumpClipKind::kFallLoop;
			} else if (name.find("_Start_") != std::string::npos) {
				kind = JumpClipKind::kStart;
			} else if (name.find("_Off_") != std::string::npos) {
				kind = JumpClipKind::kStepOff;
			} else if (name.find("_Land_") != std::string::npos) {
				kind = (name.find("_Heavy") != std::string::npos)
					? JumpClipKind::kLandHeavy
					: JumpClipKind::kLandLight;
			}

			if (name.find("_Sprint") != std::string::npos) targetGait = 3;
			else if (name.find("_Run") != std::string::npos) targetGait = 2;
			else if (name.find("_Walk") != std::string::npos) targetGait = 1;
			else targetGait = 0;

			if (name.find("_Lfoot") != std::string::npos) footSide = -1;
			else if (name.find("_Rfoot") != std::string::npos) footSide = 1;
		}

		static void ParseSlideMeta(
			const std::string& name,
			SlideClipKind&     kind,
			std::int8_t&       footSide) noexcept
		{
			kind = SlideClipKind::kNone;
			footSide = 0;
			if (name.find("_Slide_") == std::string::npos) {
				return;
			}
			if (name.find("_Loop") != std::string::npos) {
				kind = SlideClipKind::kLoop;
			} else if (name.find("_Into_Sprint") != std::string::npos) {
				kind = SlideClipKind::kIntoSprint;
			} else if (name.find("_Into_") != std::string::npos) {
				kind = SlideClipKind::kIntoRun;
			} else if (name.find("_Out_Idle_Stand") != std::string::npos) {
				kind = SlideClipKind::kOutStandIdle;
			} else if (name.find("_Out_Idle_Crouch") != std::string::npos) {
				kind = SlideClipKind::kOutCrouchIdle;
			} else if (name.find("_Out_Moving_Walk") != std::string::npos) {
				kind = SlideClipKind::kOutWalk;
			} else if (name.find("_Out_Moving_Crouch") != std::string::npos) {
				kind = SlideClipKind::kOutCrouch;
			} else if (name.find("_Out_Moving_Sprint") != std::string::npos) {
				kind = SlideClipKind::kOutSprint;
			} else if (name.find("_Out_Moving_Run") != std::string::npos) {
				kind = SlideClipKind::kOutRun;
			}

			if (name.find("_Lfoot") != std::string::npos) footSide = -1;
			else if (name.find("_Rfoot") != std::string::npos) footSide = 1;
		}

		static void ParseTransitionGaits(const std::string& name, std::uint8_t& from, std::uint8_t& to) noexcept
		{
			from = 0;
			to = 0;
			if (name.find("Transition_") == std::string::npos) return;
			if (name.find("Walk_to_") != std::string::npos) from = 1;
			else if (name.find("Run_to_") != std::string::npos) from = 2;
			else if (name.find("Sprint_to_") != std::string::npos) from = 3;

			if (name.find("_to_Walk") != std::string::npos) to = 1;
			else if (name.find("_to_Run") != std::string::npos) to = 2;
			else if (name.find("_to_Sprint") != std::string::npos) to = 3;
		}
	};

	struct ClipEntry : ClipRole
	{
		std::string   name;
		std::string   glbRelPath;
		float         fps = 30.0f;
		std::uint32_t frameCount = 0;
		std::uint32_t startFrameIndex = 0;
		// Precomputed braking-apex local frame (minimum rootSpeedXY in central plant window).
		std::uint32_t apexFrame = 0;
		bool turnsAfterPlant = false;
		std::int8_t stopFoot = 0; // -1 left, +1 right, 0 for untagged brakes
		// Precomputed Turn-In-Place settle frame (first double-foot replant after root yaw finishes).
		std::uint16_t standTurnSettleFrame = 0;
		// Precomputed standing Stop settle frame (first solid double-foot plant after rootSpeedXY hits 0).
		std::uint16_t stopSettleFrame = 0;
		std::uint16_t walkGatherFrame = 0; // first double support, before the lead foot steps back
		std::uint16_t walkLiftFrame = 0;   // first release of the braking foot after double support
		int           walkSupport = -1;   // 0 left, 1 right, -1 no single braking plant
		std::uint16_t stopRecoveryFrame = 0; // first stable double plant after the braking foot steps back
		// Precomputed Stop zero-speed frame (first frame after entryStart where rootSpeedXY < 0.05 m/s;
		// computed for both standing and crouching Stops for distance-matched cursor warping).
		std::uint16_t stopZeroSpeedFrame = 0;
		// Precomputed Avoidance 0.6m micro-step settle frame (first solid double-foot plant after
		// root travel reaches 0 m/s), zero-speed transition frame (end of 0.6m forward stride),
		// and unit actor-local travel direction (X right, Y forward) from frame 0 -> rest.
		std::uint16_t microStepSettleFrame = 0;
		std::uint16_t microStepZeroSpeedFrame = 0;
		float         microStepDirX = 0.0f;
		float         microStepDirY = 0.0f;
		// Authored UE 5.8 PoseSearchExcludeFromDatabase + PoseSearchBlockTransition valid entry range [start, end).
		bool          hasBakedEntryWindow = false;
		std::uint32_t entryStartFrame = 0;
		std::uint32_t entryEndFrame = 0;
		// First 4-frame AoSoA block index in MotionDatabase::soa*Blocks (built by BuildSearchIndex).
		std::uint32_t soaBlockStart = 0;

		[[nodiscard]] float DurationSec() const noexcept
		{
			return frameCount > 1 && fps > 0.0f ? static_cast<float>(frameCount - 1) / fps : 0.0f;
		}
	};

	// Pivot pose channels use foot_l relative to foot_r and a shared
	// velocity scale for both feet. Store inverse squared mean distances
	// so the search needs neither division nor a per-frame bank scan.
	struct TurnNormalization
	{
		float separation = 1.0f;
		float velocity = 1.0f;
	};

	struct MotionDatabase
	{
		std::filesystem::path   rootDir;
		std::vector<ClipEntry>  clips;
		std::vector<MmdbFrame>  frames;
		std::array<TurnNormalization, 4> turnNormalization{};

		[[nodiscard]] static constexpr unsigned TurnGroup(ClipGait gait) noexcept
		{
			if (gait == ClipGait::kCrouch) return 0;
			if (gait == ClipGait::kWalk) return 1;
			return gait == ClipGait::kSprint ? 3u : 2u;
		}

		[[nodiscard]] const TurnNormalization* TurnChannels(const ClipEntry& clip) const noexcept
		{
			if (!clip.isTurn && !(clip.isStart && clip.turnDir != 0)) return nullptr;
			return &turnNormalization[TurnGroup(clip.gait)];
		}

		// Reverse lookup from global frame index -> (clipIndex, localFrameIndex).
		std::vector<std::uint16_t> frameClipIndex;
		std::vector<std::uint16_t> frameLocalIndex;
		// Precomputed O(1) suffix sum of remaining authored CCW yaw (rad) from frame f to clip end.
		std::vector<float>         frameRemainingYawCcw;
		// One standing turn per angle and side. Optional in older banks.
		std::array<std::int32_t, 4> standingTurns{ -1, -1, -1, -1 };
		static constexpr unsigned StandingTurnSlot(bool halfTurn, bool right) noexcept
		{
			return (halfTurn ? 2u : 0u) + (right ? 1u : 0u);
		}
		// Precomputed O(1) suffix integral of remaining authored root travel distance (m) from frame f
		// to stopZeroSpeedFrame for every Stop clip (monotonically non-increasing to 0.0 m; 0.0 elsewhere).
		std::vector<float>         frameRemainingStopDistM;
		// 3-tier 4-wide SIMD AoSoA feature blocks (indexed by clip.soaBlockStart + (localFrame >> 2)).
		std::vector<SoaTrajBlock4> soaTrajBlocks;
		std::vector<SoaDirBlock4>  soaDirBlocks;
		std::vector<SoaPoseBlock4> soaPoseBlocks;
		// Pre-bucketed clip index lists for O(bucket) filtering in MotionMatcher::Search / SearchStrafe.
		std::vector<std::uint16_t> holsteredStandClips;
		std::vector<std::uint16_t> holsteredStandMovingClips;
		std::vector<std::uint16_t> holsteredCrouchClips;
		std::vector<std::uint16_t> holsteredCrouchMovingClips;
		std::vector<std::uint16_t> strafeStandIdleStopClips;
		std::vector<std::uint16_t> strafeStandMovingByGait[4];  // [1]=Walk, [2]=Run, [3]=Sprint
		std::vector<std::uint16_t> strafeCrouchIdleStopClips;
		std::vector<std::uint16_t> strafeCrouchMovingClips;
		bool                       hasPrecomputedMeta = false;
		bool                       hasSearchIndex = false;
		bool                       hasMicroStepClips = false;
		bool                       hasDirectionalStops = false;
		std::array<bool, 2>         hasWalkStop{};  // forward gather available for each braking foot
		bool                       hasStrafeBoxCutByGait[4]{}; // [0]=Crouch, [1]=Walk, [2]=Run, [3]=Sprint
		bool                       hasStrafePivotByGait[4]{};  // [0]=Crouch, [1]=Walk, [2]=Run, [3]=Sprint

		void RefreshStrafeCapabilities() noexcept
		{
			for (int i = 0; i < 4; ++i) {
				hasStrafeBoxCutByGait[i] = false;
				hasStrafePivotByGait[i] = false;
			}
			for (const auto& e : clips) {
				if (e.isIdleBreak || e.isStanceTransition || e.isJump || e.isSlide || e.isArcLoop || e.isTurn ||
				    e.isTransition || e.isStop || e.isMicroStep || e.isStandTurn || e.gait == ClipGait::kIdle) {
					continue;
				}
				std::size_t bucket = 4u;
				if (e.isCrouch) {
					bucket = 0u;
				} else if (e.gait == ClipGait::kWalk) {
					bucket = 1u;
				} else if (e.gait == ClipGait::kRunLoop || e.gait == ClipGait::kRunStart || e.gait == ClipGait::kRunTurn) {
					bucket = 2u;
				} else if (e.gait == ClipGait::kSprint) {
					bucket = 3u;
				}
				if (bucket < 4u) {
					if (e.isBoxCut) hasStrafeBoxCutByGait[bucket] = true;
					if (e.isPivot)  hasStrafePivotByGait[bucket] = true;
				}
			}
		}

		void BuildTurnNormalization() noexcept
		{
			struct Channel
			{
				float mean[3]{};
				float sum = 0.0f;
				unsigned count = 0;

				void Sample(const float* v, const float* origin, bool centered) noexcept
				{
					float lengthSq = 0.0f;
					if (!centered) ++count;
					for (unsigned j = 0; j < 3; ++j) {
						const float delta = v[j] - (origin ? origin[j] : 0.0f) - mean[j];
						if (centered) lengthSq += delta * delta;
						else mean[j] += delta / count;
					}
					if (centered) sum += std::sqrt(lengthSq);
				}

				[[nodiscard]] float Scale(float reference = 1.0f) const noexcept
				{
					// Degenerate or missing channels retain unit weight.
					if (sum <= 0.001f * count) return 1.0f;
					const float inverse = reference * count / sum;
					return inverse * inverse;
				}
			};
			std::array<Channel, 4> position{}, velocity{};
			for (bool centered : { false, true }) {
				for (const auto& clip : clips) {
					if (!clip.isTurn || clip.startFrameIndex >= frames.size() ||
					    clip.frameCount > frames.size() - clip.startFrameIndex) continue;
					const auto group = TurnGroup(clip.gait);
					const auto first = clip.hasBakedEntryWindow ? clip.entryStartFrame : 0u;
					const auto end = clip.hasBakedEntryWindow ? std::min(clip.entryEndFrame, clip.frameCount) : clip.frameCount;
					for (auto i = first; i < end; ++i) {
						const auto& frame = frames[clip.startFrameIndex + i];
						position[group].Sample(frame.lFootLocal, frame.rFootLocal, centered);
						velocity[group].Sample(frame.lFootVel, nullptr, centered);
						velocity[group].Sample(frame.rFootVel, nullptr, centered);
					}
				}
			}
			for (unsigned i = 0; i < turnNormalization.size(); ++i) {
				// Existing velocity weights already assume a 3.5 m/s deviation.
				turnNormalization[i] = { position[i].Scale(), velocity[i].Scale(3.5f) };
			}
		}

		void BuildSearchIndex()
		{
			BuildTurnNormalization();
			soaTrajBlocks.clear();
			soaDirBlocks.clear();
			soaPoseBlocks.clear();
			holsteredStandClips.clear();
			holsteredStandMovingClips.clear();
			holsteredCrouchClips.clear();
			holsteredCrouchMovingClips.clear();
			strafeStandIdleStopClips.clear();
			for (auto& bucket : strafeStandMovingByGait) {
				bucket.clear();
			}
			strafeCrouchIdleStopClips.clear();
			strafeCrouchMovingClips.clear();
			hasSearchIndex = false;
			RefreshStrafeCapabilities();

			if (clips.empty() || frames.empty()) {
				return;
			}

			std::size_t totalBlocks = 0;
			for (const auto& c : clips) {
				totalBlocks += static_cast<std::size_t>((c.frameCount + 3u) >> 2u);
			}
			soaTrajBlocks.resize(totalBlocks);
			soaDirBlocks.resize(totalBlocks);
			soaPoseBlocks.resize(totalBlocks);

			const bool hasRemStop = (frameRemainingStopDistM.size() == frames.size());
			std::uint32_t blockCursor = 0;

			for (std::size_t ci = 0; ci < clips.size(); ++ci) {
				auto& e = clips[ci];
				e.soaBlockStart = blockCursor;
				const std::uint32_t clipBlocks = (e.frameCount + 3u) >> 2u;
				const std::uint32_t baseG = e.startFrameIndex;

				for (std::uint32_t b = 0; b < clipBlocks; ++b) {
					auto& tb = soaTrajBlocks[blockCursor + b];
					auto& db = soaDirBlocks[blockCursor + b];
					auto& pb = soaPoseBlocks[blockCursor + b];
					const std::uint32_t fBase = b << 2u;
					for (std::uint32_t lane = 0; lane < 4u; ++lane) {
						const std::uint32_t lf = fBase + lane;
						if (lf < e.frameCount && (baseG + lf) < frames.size()) {
							const MmdbFrame& src = frames[baseG + lf];
							for (std::uint32_t s = 0; s < kMmdbTrajSamples; ++s) {
								tb.trajPosX[s][lane] = src.trajPosXY[s][0];
								tb.trajPosY[s][lane] = src.trajPosXY[s][1];
								db.trajDirX[s][lane] = src.trajDirXY[s][0];
								db.trajDirY[s][lane] = src.trajDirXY[s][1];
							}
							tb.futDispX[lane] = src.trajPosXY[3][0] - src.trajPosXY[2][0];
							tb.futDispY[lane] = src.trajPosXY[3][1] - src.trajPosXY[2][1];
							tb.rootSpeedXY[lane] = src.rootSpeedXY;
							tb.remStopDistM[lane] = hasRemStop ? frameRemainingStopDistM[baseG + lf] : 0.0f;

							pb.lFootX[lane] = src.lFootLocal[0];
							pb.lFootY[lane] = src.lFootLocal[1];
							pb.lFootZ[lane] = src.lFootLocal[2];
							pb.rFootX[lane] = src.rFootLocal[0];
							pb.rFootY[lane] = src.rFootLocal[1];
							pb.rFootZ[lane] = src.rFootLocal[2];
							pb.lFootVelX[lane] = src.lFootVel[0];
							pb.lFootVelY[lane] = src.lFootVel[1];
							pb.lFootVelZ[lane] = src.lFootVel[2];
							pb.rFootVelX[lane] = src.rFootVel[0];
							pb.rFootVelY[lane] = src.rFootVel[1];
							pb.rFootVelZ[lane] = src.rFootVel[2];
							pb.hipsVelX[lane] = src.hipsVel[0];
							pb.hipsVelY[lane] = src.hipsVel[1];
							pb.hipsVelZ[lane] = src.hipsVel[2];
						}
					}
				}
				blockCursor += clipBlocks;

				// Dedicated sprint and foot-transfer selectors still need the clip and
				// its frame data. Neither general search accepts these candidates.
				if (e.RequiresGroundSelector()) continue;

				const auto idx16 = static_cast<std::uint16_t>(ci);
				// Holstered buckets (exact mirror of unconditional exclusions in IsClipAllowedForQueryCtx).
				if (!e.isIdleBreak && !e.isStanceTransition && !e.isJump && !e.isSlide && e.gait != ClipGait::kStandTurn) {
					if (e.isCrouch) {
						holsteredCrouchClips.push_back(idx16);
						if (!e.isTransition && e.gait != ClipGait::kIdle && !e.isMicroStep && !e.isStop) {
							holsteredCrouchMovingClips.push_back(idx16);
						} else if (e.isTransition) {
							holsteredCrouchMovingClips.push_back(idx16);
						}
					} else {
						holsteredStandClips.push_back(idx16);
						if (e.isTransition || (e.gait != ClipGait::kIdle && !e.isMicroStep && !e.isStop)) {
							holsteredStandMovingClips.push_back(idx16);
						}
					}
				}

				// Combat / Strafe buckets (1-to-1 mirror of IsClipAllowedForStrafe branches).
				if (!e.isIdleBreak && !e.isStanceTransition && !e.isJump && !e.isSlide && !e.isArcLoop && !e.isTurn) {
					if (e.isStandTurn || e.gait == ClipGait::kIdle) {
						(e.isCrouch ? strafeCrouchIdleStopClips : strafeStandIdleStopClips).push_back(idx16);
					} else if (e.isTransition) {
						if (!e.isCrouch && e.transToGait >= 1u && e.transToGait <= 3u) {
							strafeStandMovingByGait[e.transToGait].push_back(idx16);
						}
					} else if (e.isMicroStep) {
						if (!e.isCrouch) {
							strafeStandIdleStopClips.push_back(idx16);
						}
					} else if (e.isStop) {
						(e.isCrouch ? strafeCrouchIdleStopClips : strafeStandIdleStopClips).push_back(idx16);
					} else if (e.isCrouch) {
						strafeCrouchMovingClips.push_back(idx16);
					} else {
						if (e.gait == ClipGait::kWalk) {
							strafeStandMovingByGait[1].push_back(idx16);
						} else if (e.gait == ClipGait::kRunLoop || e.gait == ClipGait::kRunStart || e.gait == ClipGait::kRunTurn) {
							strafeStandMovingByGait[2].push_back(idx16);
						} else if (e.gait == ClipGait::kSprint) {
							strafeStandMovingByGait[3].push_back(idx16);
						}
					}
				}
			}

			hasSearchIndex = true;
		}

		[[nodiscard]] bool Empty() const noexcept { return clips.empty() || frames.empty(); }

		// Live clip IDs can be absent during a handoff or left over from a larger bank.
		[[nodiscard]] const ClipEntry* FindPlayableClip(std::int32_t index) const noexcept
		{
			if (static_cast<std::size_t>(index) >= clips.size()) return nullptr;
			const auto& clip = clips[index];
			if (!clip.frameCount || clip.startFrameIndex >= frames.size() ||
			    clip.frameCount > frames.size() - clip.startFrameIndex) return nullptr;
			return &clip;
		}

		// Returns linearly interpolated remaining authored stopping distance (m) at localTimeSec.
		[[nodiscard]] float SampleRemainingStopDistM(const ClipEntry& clip, float localTimeSec) const noexcept
		{
			if (!clip.isStop || clip.isMicroStep || clip.stopZeroSpeedFrame == 0u ||
			    clip.frameCount == 0u || clip.fps <= 0.0f ||
			    frameRemainingStopDistM.size() < clip.startFrameIndex + clip.frameCount) {
				return 0.0f;
			}
			const float maxF = static_cast<float>(std::min<std::uint32_t>(clip.stopZeroSpeedFrame, clip.frameCount - 1u));
			const float fFloat = std::clamp(localTimeSec * clip.fps, 0.0f, maxF);
			const std::uint32_t f0 = static_cast<std::uint32_t>(std::floor(fFloat));
			const std::uint32_t f1 = std::min<std::uint32_t>(f0 + 1u, static_cast<std::uint32_t>(maxF));
			const float frac = fFloat - static_cast<float>(f0);
			const float d0 = frameRemainingStopDistM[clip.startFrameIndex + f0];
			const float d1 = frameRemainingStopDistM[clip.startFrameIndex + f1];
			return d0 + (d1 - d0) * frac;
		}

		// Inverse distance-matching lookup: finds the exact linearly-interpolated local time (s) in
		// [minTimeSec, stopZeroSpeedFrame / fps] where remaining clip travel distance matches targetDistM.
		// Because frameRemainingStopDistM is monotonically non-increasing over [0, stopZeroSpeedFrame],
		// binary search runs in O(log N) (~6 iterations) with zero runtime scanning.
		[[nodiscard]] float FindStopTimeForRemainingDist(
			const ClipEntry& clip,
			float            targetDistM,
			float            minTimeSec = 0.0f) const noexcept
		{
			if (!clip.isStop || clip.isMicroStep || clip.stopZeroSpeedFrame == 0u ||
			    clip.frameCount == 0u || clip.fps <= 0.0f ||
			    frameRemainingStopDistM.size() < clip.startFrameIndex + clip.frameCount) {
				return std::max(0.0f, minTimeSec);
			}
			const std::uint32_t zeroF = std::min<std::uint32_t>(clip.stopZeroSpeedFrame, clip.frameCount - 1u);
			const float invFps = 1.0f / clip.fps;
			const float zeroTimeSec = static_cast<float>(zeroF) * invFps;
			const float minTime = std::clamp(minTimeSec, 0.0f, zeroTimeSec);
			if (!std::isfinite(targetDistM) || targetDistM <= 1e-4f) {
				return zeroTimeSec;
			}
			const float* const rem = frameRemainingStopDistM.data() + clip.startFrameIndex;
			if (targetDistM >= rem[0]) {
				return minTime;
			}
			// Binary search for largest lo in [0, zeroF - 1] such that rem[lo] >= targetDistM > rem[lo + 1].
			std::uint32_t lo = 0u;
			std::uint32_t hi = zeroF;
			while (lo + 1u < hi) {
				const std::uint32_t mid = lo + ((hi - lo) >> 1u);
				if (rem[mid] >= targetDistM) {
					lo = mid;
				} else {
					hi = mid;
				}
			}
			const float dLo = rem[lo];
			const float dHi = rem[lo + 1u];
			const float span = dLo - dHi;
			const float frac = (span > 1e-6f) ? std::clamp((dLo - targetDistM) / span, 0.0f, 1.0f) : 0.0f;
			const float matchedTime = (static_cast<float>(lo) + frac) * invFps;
			return std::clamp(matchedTime, minTime, zeroTimeSec);
		}

		bool LoadFromFile(const std::filesystem::path& mmdbPath, std::string& outError)
		{
			std::ifstream in(mmdbPath, std::ios::binary);
			return LoadFromStream(in, outError, mmdbPath.parent_path());
		}

		bool LoadFromStream(std::istream& in, std::string& outError, const std::filesystem::path& root = {})
		{
			clips.clear();
			frames.clear();
			frameClipIndex.clear();
			frameLocalIndex.clear();
			frameRemainingYawCcw.clear();
			standingTurns.fill(-1);
			frameRemainingStopDistM.clear();
			soaTrajBlocks.clear();
			soaDirBlocks.clear();
			soaPoseBlocks.clear();
			holsteredStandClips.clear();
			holsteredStandMovingClips.clear();
			holsteredCrouchClips.clear();
			holsteredCrouchMovingClips.clear();
			strafeStandIdleStopClips.clear();
			for (auto& bucket : strafeStandMovingByGait) {
				bucket.clear();
			}
			strafeCrouchIdleStopClips.clear();
			strafeCrouchMovingClips.clear();
			hasPrecomputedMeta = false;
			hasSearchIndex = false;
			hasMicroStepClips = false;
			hasDirectionalStops = false;
			hasWalkStop = {};
			rootDir = root;
			if (!in) {
				outError = "cannot open mmdb file";
				return false;
			}

			MmdbHeader hdr{};
			if (!in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr))) {
				outError = "truncated mmdb header";
				return false;
			}
			const bool isV1 = (hdr.version == kMmdbVersionV1);
			const bool isV2 = (hdr.version == kMmdbVersionV2);
			const bool isV3 = (hdr.version == kMmdbVersion);
			if (std::memcmp(hdr.magic, kMmdbMagic, 4) != 0 || (!isV1 && !isV2 && !isV3)) {
				outError = "invalid mmdb magic or version";
				return false;
			}
			const std::uint32_t expectedStride = isV3
				? static_cast<std::uint32_t>(sizeof(MmdbFrame))
				: (isV2 ? kMmdbFrameStrideV2 : kMmdbFrameStrideV1);
			if (hdr.frameStrideBytes != expectedStride) {
				outError = "unexpected mmdb frame stride";
				return false;
			}
			if (hdr.clipCount == 0 || hdr.clipCount > 4096 || hdr.totalFrameCount == 0 || hdr.totalFrameCount > 1'000'000) {
				outError = "mmdb counts out of bounds";
				return false;
			}

			std::vector<MmdbClipDisk> diskClips(hdr.clipCount);
			if (!in.read(reinterpret_cast<char*>(diskClips.data()),
					static_cast<std::streamsize>(diskClips.size() * sizeof(MmdbClipDisk)))) {
				outError = "truncated mmdb clip table";
				return false;
			}

			for (const auto& clip : diskClips) {
				if (!clip.ValidFor(hdr.totalFrameCount)) {
					outError = "invalid mmdb clip frame range or fps";
					return false;
				}
			}

			frames.resize(hdr.totalFrameCount);
			if (isV3) {
				if (!in.read(reinterpret_cast<char*>(frames.data()),
						static_cast<std::streamsize>(frames.size() * sizeof(MmdbFrame)))) {
					outError = "truncated mmdb v3 frame table";
					return false;
				}
			} else {
				struct MmdbFrameLegacy
				{
					float lFootLocal[3]{};
					float rFootLocal[3]{};
					float lFootVel[3]{};
					float rFootVel[3]{};
					float hipsVel[3]{};
					float trajPosXY[4][2]{};
					float trajDirXY[4][2]{};
					float rootSpeedXY = 0.0f;
					float rootYawRate = 0.0f;
					float contactL = 0.0f;
					float contactR = 0.0f;
					float enableWarping = 1.0f;
					float disableAdditiveLeans = 0.0f;
				};
				static_assert(sizeof(MmdbFrameLegacy) == kMmdbFrameStrideV2);
				for (std::uint32_t f = 0; f < hdr.totalFrameCount; ++f) {
					MmdbFrameLegacy leg{};
					if (!in.read(reinterpret_cast<char*>(&leg), expectedStride)) {
						outError = "truncated legacy mmdb frame table";
						return false;
					}
					auto& dst = frames[f];
					std::memcpy(dst.lFootLocal, leg.lFootLocal, sizeof(leg.lFootLocal));
					std::memcpy(dst.rFootLocal, leg.rFootLocal, sizeof(leg.rFootLocal));
					std::memcpy(dst.lFootVel, leg.lFootVel, sizeof(leg.lFootVel));
					std::memcpy(dst.rFootVel, leg.rFootVel, sizeof(leg.rFootVel));
					std::memcpy(dst.hipsVel, leg.hipsVel, sizeof(leg.hipsVel));
					std::memcpy(dst.trajPosXY, leg.trajPosXY, sizeof(leg.trajPosXY));
					std::memcpy(dst.trajDirXY, leg.trajDirXY, sizeof(leg.trajDirXY));
					// Extrapolate +1.0s sample from (+0.4s -> +0.6s) when loading legacy v1/v2 databases.
					dst.trajPosXY[4][0] = leg.trajPosXY[3][0] + 2.0f * (leg.trajPosXY[3][0] - leg.trajPosXY[2][0]);
					dst.trajPosXY[4][1] = leg.trajPosXY[3][1] + 2.0f * (leg.trajPosXY[3][1] - leg.trajPosXY[2][1]);
					dst.trajDirXY[4][0] = leg.trajDirXY[3][0];
					dst.trajDirXY[4][1] = leg.trajDirXY[3][1];
					dst.rootSpeedXY = leg.rootSpeedXY;
					dst.rootYawRate = leg.rootYawRate;
					dst.contactL = leg.contactL;
					dst.contactR = leg.contactR;
					dst.enableWarping = isV2 ? leg.enableWarping : 1.0f;
					dst.disableAdditiveLeans = isV2 ? leg.disableAdditiveLeans : 0.0f;
				}
			}

			clips.reserve(hdr.clipCount);
			for (std::uint32_t c = 0; c < hdr.clipCount; ++c) {
				const auto& dc = diskClips[c];
				ClipEntry e;
				e.name = std::string(dc.name, strnlen(dc.name, sizeof(dc.name)));
				e.glbRelPath = std::string(dc.glbRelPath, strnlen(dc.glbRelPath, sizeof(dc.glbRelPath)));
				e.fps = dc.fps;
				e.frameCount = dc.frameCount;
				e.startFrameIndex = dc.startFrameIndex;
				static_cast<ClipRole&>(e) = ClipRole::FromLegacyName(e.name, (dc.flags & 1u) != 0u);
				e.hasBakedEntryWindow = (dc.flags & 0x02u) != 0u;
				if (e.hasBakedEntryWindow) {
					e.entryStartFrame = std::min<std::uint32_t>((dc.flags >> 8) & 0xFFFu, e.frameCount - 1u);
					e.entryEndFrame = std::clamp<std::uint32_t>((dc.flags >> 20) & 0xFFFu, e.entryStartFrame + 1u, e.frameCount);
				}
				clips.push_back(std::move(e));
			}
			BuildFrameMetadata();
			return true;
		}

		// Once per freshly assembled table. Recompute all frame-dependent values
		// before publishing indices to the matcher and direct clip selectors.
		void BuildFrameMetadata()
		{
			frameClipIndex.assign(frames.size(), 0);
			frameLocalIndex.assign(frames.size(), 0);
			frameRemainingYawCcw.assign(frames.size(), 0.0f);
			frameRemainingStopDistM.assign(frames.size(), 0.0f);
			standingTurns.fill(-1);
			hasMicroStepClips = false;
			hasDirectionalStops = false;
			hasWalkStop = {};
			for (std::size_t c = 0; c < clips.size(); ++c) {
				auto& e = clips[c];
				if (e.stopStyle != StopStyle::kForward) hasDirectionalStops = true;

				// Precompute braking apex frame (central plant window min rootSpeedXY) for O(1) lookup.
				if (e.frameCount >= 4u) {
					const std::uint32_t lo = std::min<std::uint32_t>(10u, e.frameCount - 1u);
					const std::uint32_t hi = (e.frameCount > 20u) ? (e.frameCount - 10u) : e.frameCount;
					std::uint32_t bestF = lo;
					float bestSpd = 1e9f;
					for (std::uint32_t f = lo; f < hi; ++f) {
						const float s = frames[e.startFrameIndex + f].rootSpeedXY;
						if (s < bestSpd) {
							bestSpd = s;
							bestF = f;
						}
					}
					e.apexFrame = bestF;
				}

				if (e.isStandTurn && e.frameCount >= 4u) {
					// Scan the ENTIRE clip for both root rotation AND both foot-lift steps
					// (GASP Stand_Turn finishes rootYawRate around f=9..15 on Foot 1, pauses briefly
					// in double-contact, then lifts Foot 2 around f=15..28 to square up the stance).
					std::uint32_t lastActive = 0u;
					for (std::uint32_t f = 0u; f < e.frameCount; ++f) {
						const auto& fr = frames[e.startFrameIndex + f];
						if (std::abs(fr.rootYawRate) > 0.175f || fr.contactL < 0.5f || fr.contactR < 0.5f) {
							lastActive = f;
						}
					}
					const std::uint32_t endCap = (e.frameCount > 4u) ? (e.frameCount - 4u) : e.frameCount;
					const std::uint32_t settle = std::min<std::uint32_t>(endCap, lastActive + 5u);
					e.standTurnSettleFrame = static_cast<std::uint16_t>(std::max<std::uint32_t>(16u, settle));
				}

				if (e.isMicroStep && e.frameCount >= 4u) {
					// Find peak root travel speed, then:
					//   1) microStepZeroSpeedFrame: first frame after peak where root travel finishes (< 0.35 m/s)
					//   2) microStepSettleFrame: FIRST solid double-foot plant after root hits < 0.12 m/s
					//      (avoids committing through late 0.4-1.0s stationary combat-stance rear-foot shuffles).
					std::uint32_t peakF = 0u;
					float peakSpd = -1.0f;
					for (std::uint32_t f = 0u; f < e.frameCount; ++f) {
						const float s = frames[e.startFrameIndex + f].rootSpeedXY;
						if (s > peakSpd) {
							peakSpd = s;
							peakF = f;
						}
					}
					const std::uint32_t endCap = (e.frameCount > 4u) ? (e.frameCount - 4u) : e.frameCount;
					std::uint32_t decelF = endCap;
					std::uint32_t zeroF = endCap;
					for (std::uint32_t f = peakF; f < e.frameCount; ++f) {
						const float s = frames[e.startFrameIndex + f].rootSpeedXY;
						if (decelF == endCap && s < 0.35f) {
							decelF = f;
						}
						if (s < 0.12f) {
							zeroF = f;
							break;
						}
					}
					std::uint32_t settle = endCap;
					for (std::uint32_t f = zeroF; f < endCap; ++f) {
						const auto& fr = frames[e.startFrameIndex + f];
						if (fr.contactL >= 0.75f && fr.contactR >= 0.75f) {
							settle = std::min<std::uint32_t>(endCap, f + 1u);
							break;
						}
					}
					e.microStepZeroSpeedFrame = static_cast<std::uint16_t>(std::min<std::uint32_t>(decelF, endCap));
					e.microStepSettleFrame = static_cast<std::uint16_t>(std::max<std::uint32_t>(16u, settle));
					const auto& f0 = frames[e.startFrameIndex];
					const float dx = f0.trajPosXY[4][0];
					const float dy = f0.trajPosXY[4][1];
					const float dl = std::sqrt(dx * dx + dy * dy);
					if (dl > 0.05f) {
						e.microStepDirX = dx / dl;
						e.microStepDirY = dy / dl;
					}
					hasMicroStepClips = true;
				}

				const float invFps = 1.0f / e.fps;
				if (e.isStop && !e.isMicroStep && e.frameCount >= 4u) {
					// Precompute stopZeroSpeedFrame (both standing and crouching Stops) + O(1) suffix
					// integral of remaining authored travel distance to 0 m/s for Distance-Matched Stops,
					// plus first solid double-foot-plant settle frame for standing Stops.
					const std::uint32_t startScan = e.hasBakedEntryWindow
						? std::min<std::uint32_t>(e.entryStartFrame, e.frameCount - 1u)
						: std::min<std::uint32_t>(10u, e.frameCount - 1u);
					std::uint32_t zeroF = e.frameCount;
					std::uint32_t minSpdF = startScan;
					float minSpd = frames[e.startFrameIndex + startScan].rootSpeedXY;
					for (std::uint32_t f = startScan; f < e.frameCount; ++f) {
						const float spd = frames[e.startFrameIndex + f].rootSpeedXY;
						if (spd < minSpd) {
							minSpd = spd;
							minSpdF = f;
						}
						if (spd < 0.05f) {
							zeroF = f;
							break;
						}
					}
					const std::uint32_t clampedZeroF = (zeroF < e.frameCount) ? zeroF : minSpdF;
					e.stopZeroSpeedFrame = static_cast<std::uint16_t>(clampedZeroF);
					float remDistM = 0.0f;
					frameRemainingStopDistM[e.startFrameIndex + clampedZeroF] = 0.0f;
					for (std::uint32_t f = clampedZeroF; f-- > 0u;) {
						const float v0 = std::max(0.0f, frames[e.startFrameIndex + f].rootSpeedXY);
						const float v1 = std::max(0.0f, frames[e.startFrameIndex + f + 1u].rootSpeedXY);
						remDistM += 0.5f * (v0 + v1) * invFps;
						frameRemainingStopDistM[e.startFrameIndex + f] = remDistM;
					}
					if (!e.isCrouch && zeroF < e.frameCount) {
						// GASP standing Stop clips settle in two stages after reaching 0 m/s:
						// first the trailing foot plants next to the forward braking foot, then the
						// braking foot lifts cleanly and steps back into exact Stand_Idle_Loop stance.
						// Wait until AFTER the final post-zero foot lift finishes planting & coming to
						// horizontal rest so Stop -> Idle never cuts mid-stance 14..25 cm off Idle.
						const std::uint32_t endCap = (e.frameCount > 4u) ? (e.frameCount - 4u) : e.frameCount;
						// A running stop may include a second, cosmetic shuffle. Find
						// the first stable return of the original braking foot as well.
						const auto& plant = frames[e.startFrameIndex + zeroF];
						const bool leftSupport = plant.contactL > plant.contactR;
						bool returning = false;
						std::uint32_t lastLiftF = zeroF;
						bool sawPostZeroLift = false;
						for (std::uint32_t f = zeroF; f < endCap; ++f) {
							const auto& fr = frames[e.startFrameIndex + f];
							if (!returning && (leftSupport ? fr.contactL : fr.contactR) < 0.42f) {
								if (e.walkGatherFrame) e.walkLiftFrame = static_cast<std::uint16_t>(f);
								returning = true;
							}
							if (!returning && !e.walkGatherFrame && e.gait == ClipGait::kWalk &&
							    e.stopStyle == StopStyle::kForward && !e.isMicroStep &&
							    std::min(plant.contactL, plant.contactR) < 0.42f &&
							    fr.contactL >= 0.75f && fr.contactR >= 0.75f) {
								e.walkGatherFrame = static_cast<std::uint16_t>(f + 1u);
								e.walkSupport = leftSupport ? 0 : 1;
								if (!e.isCrouch) hasWalkStop[e.walkSupport] = true;
							}
							if (returning && !e.stopRecoveryFrame && fr.contactL >= 0.75f && fr.contactR >= 0.75f &&
							    fr.lFootLocal[2] <= 0.19f && fr.rFootLocal[2] <= 0.19f &&
							    std::hypot(fr.lFootVel[0], fr.lFootVel[1]) <= 0.20f &&
							    std::hypot(fr.rFootVel[0], fr.rFootVel[1]) <= 0.20f) {
								e.stopRecoveryFrame = static_cast<std::uint16_t>(f + 1u);
							}
							if (fr.contactL < 0.65f || fr.contactR < 0.65f) {
								lastLiftF = f;
								sawPostZeroLift = true;
							}
						}
						const std::uint32_t settleScanStart = sawPostZeroLift
							? std::min<std::uint32_t>(endCap, lastLiftF + 1u)
							: zeroF;
						for (std::uint32_t f = settleScanStart; f < endCap; ++f) {
							const auto& fr = frames[e.startFrameIndex + f];
							const float vL = std::hypot(fr.lFootVel[0], fr.lFootVel[1]);
							const float vR = std::hypot(fr.rFootVel[0], fr.rFootVel[1]);
							if (fr.contactL >= 0.75f && fr.contactR >= 0.75f &&
							    fr.lFootLocal[2] <= 0.19f && fr.rFootLocal[2] <= 0.19f &&
							    vL <= 0.20f && vR <= 0.20f) {
								e.stopSettleFrame = static_cast<std::uint16_t>(std::min<std::uint32_t>(endCap, f + 1u));
								break;
							}
						}
						if (e.stopSettleFrame == 0u) {
							for (std::uint32_t f = settleScanStart; f < endCap; ++f) {
								const auto& fr = frames[e.startFrameIndex + f];
								if (fr.contactL >= 0.75f && fr.contactR >= 0.75f &&
								    fr.lFootLocal[2] <= 0.19f && fr.rFootLocal[2] <= 0.19f) {
									e.stopSettleFrame = static_cast<std::uint16_t>(std::min<std::uint32_t>(endCap, f + 1u));
									break;
								}
							}
						}
					}
				}

				// Precompute O(1) suffix sum of remaining authored CCW yaw (rad) to clip end.
				float yawSum = 0.0f;
				frameRemainingYawCcw[e.startFrameIndex + e.frameCount - 1u] = 0.0f;
				for (std::uint32_t f = e.frameCount - 1u; f-- > 0u;) {
					yawSum += frames[e.startFrameIndex + f].rootYawRate * invFps;
					frameRemainingYawCcw[e.startFrameIndex + f] = yawSum;
				}
				// In one sprint variant the root keeps facing forward through
				// the braking stride. Identify it from motion even in mirrored banks.
				e.turnsAfterPlant = e.isTurn && e.isTurn180 && e.gait == ClipGait::kSprint &&
					e.apexFrame < e.frameCount && std::abs(frameRemainingYawCcw[e.startFrameIndex + e.apexFrame]) > 2.35f;
				if (e.RefacingStop())
					e.stopFoot = e.name.ends_with("_Lfoot") ? -1 : e.name.ends_with("_Rfoot") ? 1 : 0;
				if (e.stopStyle != StopStyle::kForward && e.frameCount >= 5u) {
					// A pivot may still be turning after the first double plant.
					// Some backward stops also drop a contact flag late in idle.
					// Find a quiet double plant near the final stance in either case.
					const auto* pose = frames.data() + e.startFrameIndex;
					const auto& end = pose[e.frameCount - 1u];
					const auto quiet = [](const float* foot, const float* vel, const float* goal) {
						return foot[2] < 0.19f && std::hypot(vel[0], vel[1]) < 0.12f &&
							std::hypot(foot[0] - goal[0], foot[1] - goal[1]) < 0.025f;
					};
					for (std::uint32_t f = e.stopSettleFrame ? e.stopSettleFrame : e.stopZeroSpeedFrame;
					     f + 4u < e.frameCount; ++f) {
						const auto& fr = pose[f];
						if (std::abs(frameRemainingYawCcw[e.startFrameIndex + f]) < 0.01f &&
						    fr.contactL >= 0.75f && fr.contactR >= 0.75f &&
						    quiet(fr.lFootLocal, fr.lFootVel, end.lFootLocal) &&
						    quiet(fr.rFootLocal, fr.rFootVel, end.rFootLocal)) {
							e.stopSettleFrame = static_cast<std::uint16_t>(f);
							break;
						}
					}
				}

				if (e.isStandTurn && !e.isCrouch && e.turnDir && e.standTurnSettleFrame &&
				    -yawSum * e.turnDir > 0.5f)
					standingTurns[StandingTurnSlot(e.isTurn180, e.turnDir > 0)] = static_cast<std::int32_t>(c);
				for (std::uint32_t f = 0; f < e.frameCount; ++f) {
					frameClipIndex[e.startFrameIndex + f] = static_cast<std::uint16_t>(c);
					frameLocalIndex[e.startFrameIndex + f] = static_cast<std::uint16_t>(f);
				}
			}

			hasPrecomputedMeta = true;
			BuildSearchIndex();
		}
	};
}
