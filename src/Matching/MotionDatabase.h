#pragma once

// Engine-free binary v1/v2/v3 Motion-Matching Database (.mmdb) reader.
// Matches OSF Locomotion/tools/retarget_gasp/retarget_starfield.py byte-for-byte.

#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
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
		kLandRoll,
		kLandStumble,
	};

	enum class SlideClipKind : std::uint8_t
	{
		kNone = 0,
		kIntoRun,
		kIntoSprint,
		kLoop,
		kOutIdleStand,
		kOutIdleCrouch,
		kOutMovingCrouch,
		kOutMovingWalk,
		kOutMovingRun,
		kOutMovingSprint,
	};

	struct ClipEntry
	{
		std::string   name;
		std::string   glbRelPath;
		float         fps = 30.0f;
		std::uint32_t frameCount = 0;
		std::uint32_t startFrameIndex = 0;
		bool          isLoop = false;
		bool          isTurn = false;
		bool          isTurn180 = false;
		bool          isStandTurn = false;
		bool          isPivot = false;
		bool          isBoxCut = false;
		bool          isStart = false;
		bool          isStop = false;
		bool          isMicroStep = false;
		bool          isTransition = false;
		bool          isStanceTransition = false;
		bool          isIdleBreak = false;
		bool          isCrouch = false;
		bool          isJump = false;
		bool          isSlide = false;
		bool          isArcLoop = false;
		JumpClipKind  jumpKind = JumpClipKind::kNone;
		SlideClipKind slideKind = SlideClipKind::kNone;
		// Target gait for Jump Start/Off/Land clips: 0=Stand, 1=Walk, 2=Run, 3=Sprint.
		std::uint8_t  jumpTargetGait = 0;
		// Lead foot side for Jump Start/Off/Land clips: -1=Lfoot, +1=Rfoot, 0=Any.
		std::int8_t   jumpFootSide = 0;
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
		// Precomputed braking-apex local frame (minimum rootSpeedXY in central plant window).
		std::uint32_t apexFrame = 0;
		// Precomputed Turn-In-Place settle frame (first double-foot replant after root yaw finishes).
		std::uint16_t standTurnSettleFrame = 0;
		// Precomputed Avoidance 0.6m micro-step settle frame (final stance replant into Neutral Idle)
		// and unit actor-local travel direction (X right, Y forward) from frame 0 -> rest.
		std::uint16_t microStepSettleFrame = 0;
		float         microStepDirX = 0.0f;
		float         microStepDirY = 0.0f;
		// Authored UE 5.8 PoseSearchExcludeFromDatabase + PoseSearchBlockTransition valid entry range [start, end).
		bool          hasBakedEntryWindow = false;
		std::uint32_t entryStartFrame = 0;
		std::uint32_t entryEndFrame = 0;

		[[nodiscard]] float DurationSec() const noexcept
		{
			return frameCount > 1 && fps > 0.0f ? static_cast<float>(frameCount - 1) / fps : 0.0f;
		}

		[[nodiscard]] static ClipGait ClassifyName(const std::string& a_name, bool a_isLoop) noexcept
		{
			if (a_name.find("_Jump_") != std::string::npos) return ClipGait::kJump;
			if (a_name.find("_Slide_") != std::string::npos) return ClipGait::kSlide;
			if (a_name.find("Transition_") != std::string::npos) return ClipGait::kTransition;
			if (a_name.find("Stand_Turn") != std::string::npos || a_name.find("Idle_Turn") != std::string::npos) {
				return ClipGait::kStandTurn;
			}
			if (a_name.find("avoid_idle_move_") != std::string::npos) return ClipGait::kWalk;
			if (a_name.find("Idle") != std::string::npos) return ClipGait::kIdle;
			if (a_name.find("Crouch") != std::string::npos) return ClipGait::kCrouch;
			if (a_name.find("Sprint") != std::string::npos) return ClipGait::kSprint;
			if (a_name.find("Walk") != std::string::npos) return ClipGait::kWalk;
			if (a_name.find("Run_Turn") != std::string::npos ||
			    a_name.find("Run_Pivot") != std::string::npos ||
			    a_name.find("Run_Box") != std::string::npos) {
				return ClipGait::kRunTurn;
			}
			if (a_name.find("Run_Stop") != std::string::npos) return ClipGait::kRunStop;
			if (a_name.find("Run_Start") != std::string::npos || a_name.find("Run_Reface_Start") != std::string::npos) return ClipGait::kRunStart;
			return a_isLoop ? ClipGait::kRunLoop : ClipGait::kRunStart;
		}

		static void ParseJumpMeta(
			const std::string& a_name,
			JumpClipKind&      a_kind,
			std::uint8_t&      a_targetGait,
			std::int8_t&       a_footSide) noexcept
		{
			a_kind = JumpClipKind::kNone;
			a_targetGait = 0;
			a_footSide = 0;
			if (a_name.find("_Jump_") == std::string::npos) {
				return;
			}
			if (a_name.find("Loop_Fall") != std::string::npos) {
				a_kind = JumpClipKind::kFallLoop;
			} else if (a_name.find("_Start_") != std::string::npos) {
				a_kind = JumpClipKind::kStart;
			} else if (a_name.find("_Off_") != std::string::npos) {
				a_kind = JumpClipKind::kStepOff;
			} else if (a_name.find("_Land_") != std::string::npos) {
				if (a_name.find("_Roll") != std::string::npos) {
					a_kind = JumpClipKind::kLandRoll;
				} else if (a_name.find("_Stumble") != std::string::npos) {
					a_kind = JumpClipKind::kLandStumble;
				} else if (a_name.find("_Heavy") != std::string::npos) {
					a_kind = JumpClipKind::kLandHeavy;
				} else {
					a_kind = JumpClipKind::kLandLight;
				}
			}

			if (a_kind == JumpClipKind::kLandRoll) a_targetGait = 3;
			else if (a_kind == JumpClipKind::kLandStumble) a_targetGait = 2;
			else if (a_name.find("_Sprint") != std::string::npos) a_targetGait = 3;
			else if (a_name.find("_Run") != std::string::npos) a_targetGait = 2;
			else if (a_name.find("_Walk") != std::string::npos) a_targetGait = 1;
			else a_targetGait = 0;

			if (a_name.find("_Lfoot") != std::string::npos) a_footSide = -1;
			else if (a_name.find("_Rfoot") != std::string::npos) a_footSide = 1;
		}

		static void ParseSlideMeta(
			const std::string& a_name,
			SlideClipKind&     a_kind,
			std::int8_t&       a_footSide) noexcept
		{
			a_kind = SlideClipKind::kNone;
			a_footSide = 0;
			if (a_name.find("_Slide_") == std::string::npos) {
				return;
			}
			if (a_name.find("_Into_Sprint") != std::string::npos) {
				a_kind = SlideClipKind::kIntoSprint;
			} else if (a_name.find("_Into_") != std::string::npos) {
				a_kind = SlideClipKind::kIntoRun;
			} else if (a_name.find("_Loop") != std::string::npos) {
				a_kind = SlideClipKind::kLoop;
			} else if (a_name.find("_Out_Idle_Stand") != std::string::npos) {
				a_kind = SlideClipKind::kOutIdleStand;
			} else if (a_name.find("_Out_Idle_Crouch") != std::string::npos) {
				a_kind = SlideClipKind::kOutIdleCrouch;
			} else if (a_name.find("_Out_Moving_Crouch") != std::string::npos) {
				a_kind = SlideClipKind::kOutMovingCrouch;
			} else if (a_name.find("_Out_Moving_Walk") != std::string::npos) {
				a_kind = SlideClipKind::kOutMovingWalk;
			} else if (a_name.find("_Out_Moving_Run") != std::string::npos) {
				a_kind = SlideClipKind::kOutMovingRun;
			} else if (a_name.find("_Out_Moving_Sprint") != std::string::npos) {
				a_kind = SlideClipKind::kOutMovingSprint;
			}

			if (a_name.find("_Lfoot") != std::string::npos) a_footSide = -1;
			else if (a_name.find("_Rfoot") != std::string::npos) a_footSide = 1;
		}

		static void ParseTransitionGaits(const std::string& a_name, std::uint8_t& a_from, std::uint8_t& a_to) noexcept
		{
			a_from = 0;
			a_to = 0;
			if (a_name.find("Transition_") == std::string::npos) return;
			if (a_name.find("Walk_to_") != std::string::npos) a_from = 1;
			else if (a_name.find("Run_to_") != std::string::npos) a_from = 2;
			else if (a_name.find("Sprint_to_") != std::string::npos) a_from = 3;

			if (a_name.find("_to_Walk") != std::string::npos) a_to = 1;
			else if (a_name.find("_to_Run") != std::string::npos) a_to = 2;
			else if (a_name.find("_to_Sprint") != std::string::npos) a_to = 3;
		}
	};

	struct MotionDatabase
	{
		std::filesystem::path   rootDir;
		std::vector<ClipEntry>  clips;
		std::vector<MmdbFrame>  frames;
		// Reverse lookup from global frame index -> (clipIndex, localFrameIndex).
		std::vector<std::uint16_t> frameClipIndex;
		std::vector<std::uint16_t> frameLocalIndex;
		// Precomputed O(1) suffix sum of remaining authored CCW yaw (rad) from frame f to clip end.
		std::vector<float>         frameRemainingYawCcw;
		bool                       hasPrecomputedMeta = false;
		bool                       hasMicroStepClips = false;

		[[nodiscard]] bool Empty() const noexcept { return clips.empty() || frames.empty(); }

		bool LoadFromFile(const std::filesystem::path& a_mmdbPath, std::string& a_outError)
		{
			clips.clear();
			frames.clear();
			frameClipIndex.clear();
			frameLocalIndex.clear();
			frameRemainingYawCcw.clear();
			hasPrecomputedMeta = false;
			hasMicroStepClips = false;
			rootDir = a_mmdbPath.parent_path();

			std::ifstream in(a_mmdbPath, std::ios::binary);
			if (!in) {
				a_outError = "cannot open mmdb file";
				return false;
			}

			MmdbHeader hdr{};
			if (!in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr))) {
				a_outError = "truncated mmdb header";
				return false;
			}
			const bool isV1 = (hdr.version == kMmdbVersionV1);
			const bool isV2 = (hdr.version == kMmdbVersionV2);
			const bool isV3 = (hdr.version == kMmdbVersion);
			if (std::memcmp(hdr.magic, kMmdbMagic, 4) != 0 || (!isV1 && !isV2 && !isV3)) {
				a_outError = "invalid mmdb magic or version";
				return false;
			}
			const std::uint32_t expectedStride = isV3
				? static_cast<std::uint32_t>(sizeof(MmdbFrame))
				: (isV2 ? kMmdbFrameStrideV2 : kMmdbFrameStrideV1);
			if (hdr.frameStrideBytes != expectedStride) {
				a_outError = "unexpected mmdb frame stride";
				return false;
			}
			if (hdr.clipCount == 0 || hdr.clipCount > 4096 || hdr.totalFrameCount == 0 || hdr.totalFrameCount > 1'000'000) {
				a_outError = "mmdb counts out of bounds";
				return false;
			}

			std::vector<MmdbClipDisk> diskClips(hdr.clipCount);
			if (!in.read(reinterpret_cast<char*>(diskClips.data()),
					static_cast<std::streamsize>(diskClips.size() * sizeof(MmdbClipDisk)))) {
				a_outError = "truncated mmdb clip table";
				return false;
			}

			frames.resize(hdr.totalFrameCount);
			if (isV3) {
				if (!in.read(reinterpret_cast<char*>(frames.data()),
						static_cast<std::streamsize>(frames.size() * sizeof(MmdbFrame)))) {
					a_outError = "truncated mmdb v3 frame table";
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
						a_outError = "truncated legacy mmdb frame table";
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
			frameClipIndex.assign(hdr.totalFrameCount, 0);
			frameLocalIndex.assign(hdr.totalFrameCount, 0);
			frameRemainingYawCcw.assign(hdr.totalFrameCount, 0.0f);

			for (std::uint32_t c = 0; c < hdr.clipCount; ++c) {
				const auto& dc = diskClips[c];
				if (dc.frameCount == 0 || dc.startFrameIndex + dc.frameCount > hdr.totalFrameCount) {
					a_outError = "mmdb clip frame range out of bounds";
					return false;
				}
				ClipEntry e;
				e.name = std::string(dc.name, strnlen(dc.name, sizeof(dc.name)));
				e.glbRelPath = std::string(dc.glbRelPath, strnlen(dc.glbRelPath, sizeof(dc.glbRelPath)));
				e.fps = dc.fps > 0.0f ? dc.fps : 30.0f;
				e.frameCount = dc.frameCount;
				e.startFrameIndex = dc.startFrameIndex;
				e.isLoop = (dc.flags & 1u) != 0u;
				e.hasBakedEntryWindow = (dc.flags & 0x02u) != 0u;
				if (e.hasBakedEntryWindow) {
					e.entryStartFrame = std::min<std::uint32_t>((dc.flags >> 8) & 0xFFFu, e.frameCount - 1u);
					e.entryEndFrame = std::clamp<std::uint32_t>((dc.flags >> 20) & 0xFFFu, e.entryStartFrame + 1u, e.frameCount);
				}
				e.isJump = (e.name.find("_Jump_") != std::string::npos);
				e.isSlide = !e.isJump && (e.name.find("_Slide_") != std::string::npos);
				const bool isSpecialState = e.isJump || e.isSlide;
				e.isTransition = !isSpecialState && (e.name.find("Transition_") != std::string::npos);
				e.isStanceTransition =
					!isSpecialState &&
					((e.name.find("Stand_to_Crouch") != std::string::npos) ||
					 (e.name.find("Crouch_to_Stand") != std::string::npos));
				e.isStandTurn = !isSpecialState && !e.isTransition &&
				                ((e.name.find("Stand_Turn") != std::string::npos) ||
				                 (e.name.find("Idle_Turn") != std::string::npos));
				e.isPivot = !isSpecialState && !e.isTransition &&
				            (e.name.find("_Pivot_") != std::string::npos);
				e.isBoxCut = !isSpecialState && !e.isTransition &&
				             (e.name.find("_Box_") != std::string::npos);
				e.isTurn = !isSpecialState && !e.isTransition && !e.isStandTurn &&
				           (e.name.find("_Turn_") != std::string::npos);
				e.isTurn180 = !isSpecialState && (e.name.find("_180") != std::string::npos);
				e.isStart = !isSpecialState && (e.name.find("_Start") != std::string::npos);
				e.isStop = !isSpecialState && (e.name.find("_Stop") != std::string::npos);
				e.isMicroStep = !isSpecialState && (e.name.find("avoid_idle_move_") != std::string::npos);
				e.isIdleBreak = !isSpecialState && (e.name.find("Idle_Break") != std::string::npos);
				e.isCrouch = !isSpecialState &&
				             (e.name.find("Crouch") != std::string::npos) &&
				             (e.name.find("Crouch_to_Stand") == std::string::npos);
				if (e.name.find("_Slope_up_") != std::string::npos) {
					e.slopeDir = 1;
				} else if (e.name.find("_Slope_down_") != std::string::npos) {
					e.slopeDir = -1;
				}
				e.isArcLoop = !isSpecialState && (e.name.find("_Arc_") != std::string::npos);
				if (e.isArcLoop) {
					if (e.name.size() >= 2 && e.name.compare(e.name.size() - 2, 2, "_L") == 0) {
						e.arcDir = -1;
					} else if (e.name.size() >= 2 && e.name.compare(e.name.size() - 2, 2, "_R") == 0) {
						e.arcDir = 1;
					}
				}
				if (e.isTurn || e.isStandTurn) {
					if (e.name.find("_L_") != std::string::npos ||
					    (e.name.size() >= 2 && e.name.compare(e.name.size() - 2, 2, "_L") == 0)) {
						e.turnDir = -1;
					} else if (e.name.find("_R_") != std::string::npos ||
					           (e.name.size() >= 2 && e.name.compare(e.name.size() - 2, 2, "_R") == 0)) {
						e.turnDir = 1;
					}
				}
				e.gait = ClipEntry::ClassifyName(e.name, e.isLoop);
				ClipEntry::ParseTransitionGaits(e.name, e.transFromGait, e.transToGait);
				ClipEntry::ParseJumpMeta(e.name, e.jumpKind, e.jumpTargetGait, e.jumpFootSide);
				ClipEntry::ParseSlideMeta(e.name, e.slideKind, e.slideFootSide);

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
					// in double-contact, then lifts Foot 2 around f=15..28 to square up the stance!).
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
					// Scan full clip for both initial 0.6m step velocity AND final combat-stance foot replant
					// so handing off back to Stand_Idle_Loop aligns both feet cleanly with zero pop.
					std::uint32_t lastActive = 0u;
					for (std::uint32_t f = 0u; f < e.frameCount; ++f) {
						const auto& fr = frames[e.startFrameIndex + f];
						if (fr.rootSpeedXY > 0.12f || fr.contactL < 0.5f || fr.contactR < 0.5f) {
							lastActive = f;
						}
					}
					const std::uint32_t endCap = (e.frameCount > 4u) ? (e.frameCount - 4u) : e.frameCount;
					const std::uint32_t settle = std::min<std::uint32_t>(endCap, lastActive + 4u);
					e.microStepSettleFrame = static_cast<std::uint16_t>(std::max<std::uint32_t>(20u, settle));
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

				// Precompute O(1) suffix sum of remaining authored CCW yaw (rad) to clip end.
				const float invFps = 1.0f / e.fps;
				float yawSum = 0.0f;
				frameRemainingYawCcw[e.startFrameIndex + e.frameCount - 1u] = 0.0f;
				for (std::uint32_t f = e.frameCount - 1u; f-- > 0u;) {
					yawSum += frames[e.startFrameIndex + f].rootYawRate * invFps;
					frameRemainingYawCcw[e.startFrameIndex + f] = yawSum;
				}

				clips.push_back(std::move(e));

				for (std::uint32_t f = 0; f < dc.frameCount; ++f) {
					frameClipIndex[dc.startFrameIndex + f] = static_cast<std::uint16_t>(c);
					frameLocalIndex[dc.startFrameIndex + f] = static_cast<std::uint16_t>(f);
				}
			}

			hasPrecomputedMeta = true;
			return true;
		}
	};
}
