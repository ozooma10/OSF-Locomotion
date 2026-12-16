#pragma once

// Engine-free per-frame bone transform recorder for dev/workbench pose-snap diagnosis.
// Records 24 key anatomical bones across 4 pipeline stages (PostBlend, PostWarp, PostIK,
// FinalWorld) plus timing, root-offset, stride-warp, and foot-lock diagnostics into a
// compact binary stream (.bin) flushed on F7 stop (zero disk I/O during gameplay).
// Compiled only into OSF_LOCOMOTION_DEV_TELEMETRY builds and offline unit tests.

#include "Math/LocomotionMath.h"
#include "Telemetry/RigMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace OSF::Locomotion::Telemetry
{
	inline constexpr char          kBoneTraceMagic[4] = { 'O', 'S', 'F', 'B' };
	inline constexpr std::uint32_t kBoneTraceVersion = 1u;
	inline constexpr std::size_t   kBoneTraceBoneCount = 24u;
	inline constexpr std::size_t   kBoneTraceStageCount = 4u;

	inline constexpr std::array<std::string_view, kBoneTraceBoneCount> kBoneTraceNames = {
		"com",
		"c_hips",
		"c_spine",
		"c_spine1",
		"c_spine2",
		"c_chest",
		"c_neck",
		"c_head",
		"l_thigh",
		"l_calf",
		"l_foot",
		"l_toe",
		"r_thigh",
		"r_calf",
		"r_foot",
		"r_toe",
		"l_clavicle",
		"l_biceps",
		"l_forearm",
		"l_wrist",
		"r_clavicle",
		"r_biceps",
		"r_forearm",
		"r_wrist",
	};

	enum class BoneTraceStage : std::uint8_t
	{
		kPostBlend = 0u,  // Actor-space FK after BlendStack + per-slot OrientWarp + Inertializer
		kPostWarp = 1u,   // Actor-space FK after OffsetRootBone (rot+XY) + LeanAndLook + BodyDynamics + ArmClearance
		kPostIK = 2u,     // Actor-space FK after FootLockIK + HandbackFootIK + UpperBodyPreservation (stamped pose)
		kFinalWorld = 3u, // World-space rig->world after BGSModelNode::Update compose & PreComposeFinal callbacks
	};

	inline constexpr std::array<std::string_view, kBoneTraceStageCount> kBoneTraceStageNames = {
		"PostBlend",
		"PostWarp",
		"PostIK",
		"FinalWorld",
	};

	namespace BoneTraceFlags
	{
		inline constexpr std::uint32_t kNone                   = 0u;
		inline constexpr std::uint32_t kMmActive               = 1u << 0;
		inline constexpr std::uint32_t kSwitchedClip           = 1u << 1;
		inline constexpr std::uint32_t kEntering               = 1u << 2;
		inline constexpr std::uint32_t kReleasing              = 1u << 3;
		inline constexpr std::uint32_t kInertializerActive     = 1u << 4;
		inline constexpr std::uint32_t kStackInertializerActive = 1u << 5;
		inline constexpr std::uint32_t kFootLockedL            = 1u << 6;
		inline constexpr std::uint32_t kFootLockedR            = 1u << 7;
		inline constexpr std::uint32_t kCombatMode             = 1u << 8;
		inline constexpr std::uint32_t kLowerBodyOnly          = 1u << 9;
		inline constexpr std::uint32_t kAirbornePose           = 1u << 10;
		inline constexpr std::uint32_t kLandingPose            = 1u << 11;
		inline constexpr std::uint32_t kHasStage0              = 1u << 12;
		inline constexpr std::uint32_t kHasStage1              = 1u << 13;
		inline constexpr std::uint32_t kHasStage2              = 1u << 14;
		inline constexpr std::uint32_t kHasStage3              = 1u << 15;
	}

	struct BonePose
	{
		float pos[3]{ 0.0f, 0.0f, 0.0f };
		float rot[4]{ 0.0f, 0.0f, 0.0f, 1.0f };  // unit quaternion (x, y, z, w)
	};
	static_assert(sizeof(BonePose) == 28);
	static_assert(std::is_trivially_copyable_v<BonePose>);

	struct BoneTraceHeader
	{
		char          magic[4]{ 'O', 'S', 'F', 'B' };
		std::uint32_t version = kBoneTraceVersion;
		std::uint32_t boneCount = static_cast<std::uint32_t>(kBoneTraceBoneCount);
		std::uint32_t stageCount = static_cast<std::uint32_t>(kBoneTraceStageCount);
		std::uint32_t frameCount = 0u;
		std::uint32_t frameBytes = 0u;
		std::uint32_t flags = 0u;
		std::uint32_t reserved = 0u;
		char          boneNames[kBoneTraceBoneCount][24]{};
		char          stageNames[kBoneTraceStageCount][16]{};
	};
	static_assert(sizeof(BoneTraceHeader) == 32 + kBoneTraceBoneCount * 24 + kBoneTraceStageCount * 16);
	static_assert(std::is_trivially_copyable_v<BoneTraceHeader>);

	// Zero-padding binary record (2,864 bytes/frame) aligned 1:1 with locomotion_*.csv rows.
	struct BoneTraceFrame
	{
		double        timeSec = 0.0;
		std::uint32_t frameIndex = 0u;
		std::uint32_t marker = 0u;
		std::uint32_t flags = 0u;
		std::int32_t  clipIndex = -1;
		float         wallDtSec = 0.0f;
		float         simDtSec = 0.0f;
		float         filterDtSec = 0.0f;
		float         localFrame = 0.0f;
		float         playRate = 1.0f;
		float         clipRootSpeed = 0.0f;
		float         effectiveRootSpeed = 0.0f;
		float         speedXY = 0.0f;
		float         cmdSpeedXY = 0.0f;
		float         actorHeadingRad = 0.0f;
		float         visualHeadingRad = 0.0f;
		float         cameraYawRad = 0.0f;
		float         offsetRootYawCw = 0.0f;
		float         offsetRootPosX = 0.0f;
		float         offsetRootPosY = 0.0f;
		float         orientWarpCw = 0.0f;
		float         strideScale = 1.0f;
		float         lockWeightL = 0.0f;
		float         lockWeightR = 0.0f;
		float         terrainOffL = 0.0f;
		float         terrainOffR = 0.0f;
		float         pelvisDrop = 0.0f;
		float         pelvisDynZ = 0.0f;
		float         actorRootScale = 1.0f;
		BonePose      actorRoot{};
		std::uint32_t validBoneMask[kBoneTraceStageCount]{};
		std::uint8_t  activeBlendSlots = 0u;
		std::uint8_t  primarySlotWeight255 = 0u;
		std::uint8_t  bankMode = 0u;
		std::uint8_t  gait = 0u;
		std::uint32_t engineFrameStamp = 0u;
		std::uint32_t replayCountSincePrev = 0u;
		BonePose      stages[kBoneTraceStageCount][kBoneTraceBoneCount]{};
	};
	static_assert(sizeof(BoneTraceFrame) == 176 + kBoneTraceStageCount * kBoneTraceBoneCount * sizeof(BonePose));
	static_assert(std::is_trivially_copyable_v<BoneTraceFrame>);

	[[nodiscard]] inline std::int32_t FindTrackedBoneIndex(std::string_view a_lowerName) noexcept
	{
		for (std::size_t i = 0; i < kBoneTraceBoneCount; ++i) {
			if (kBoneTraceNames[i] == a_lowerName) {
				return static_cast<std::int32_t>(i);
			}
		}
		return -1;
	}

	[[nodiscard]] inline BoneTraceHeader MakeBoneTraceHeader(std::uint32_t a_frameCount) noexcept
	{
		BoneTraceHeader hdr{};
		hdr.frameCount = a_frameCount;
		hdr.frameBytes = static_cast<std::uint32_t>(sizeof(BoneTraceFrame));
		for (std::size_t i = 0; i < kBoneTraceBoneCount; ++i) {
			const auto n = std::min<std::size_t>(kBoneTraceNames[i].size(), sizeof(hdr.boneNames[i]) - 1);
			std::memcpy(hdr.boneNames[i], kBoneTraceNames[i].data(), n);
			hdr.boneNames[i][n] = '\0';
		}
		for (std::size_t s = 0; s < kBoneTraceStageCount; ++s) {
			const auto n = std::min<std::size_t>(kBoneTraceStageNames[s].size(), sizeof(hdr.stageNames[s]) - 1);
			std::memcpy(hdr.stageNames[s], kBoneTraceStageNames[s].data(), n);
			hdr.stageNames[s][n] = '\0';
		}
		return hdr;
	}

	// Evaluates actor-space FK across a topological parent-first joint array (such as ozz skeleton
	// order where parents[i] < i) and extracts the 24 tracked anatomical bones without heap allocations.
	inline void CaptureActorSpacePose(
		const Math::PoseJoint*                              a_pose,
		const std::int16_t*                                 a_parents,
		std::size_t                                         a_jointCount,
		const std::array<std::int16_t, kBoneTraceBoneCount>& a_trackedJoints,
		BonePose                                            a_out[kBoneTraceBoneCount],
		std::uint32_t&                                      a_outValidMask) noexcept
	{
		a_outValidMask = 0u;
		if (!a_pose || !a_parents || a_jointCount == 0u) {
			return;
		}
		constexpr std::size_t kMaxScratchJoints = 256u;
		const std::size_t n = std::min(a_jointCount, kMaxScratchJoints);
		BonePose modelSpace[kMaxScratchJoints]{};

		for (std::size_t i = 0; i < n; ++i) {
			const std::int16_t p = a_parents[i];
			const auto& local = a_pose[i];
			if (p < 0 || static_cast<std::size_t>(p) >= i) {
				modelSpace[i].pos[0] = local.pos[0];
				modelSpace[i].pos[1] = local.pos[1];
				modelSpace[i].pos[2] = local.pos[2];
				modelSpace[i].rot[0] = local.rot[0];
				modelSpace[i].rot[1] = local.rot[1];
				modelSpace[i].rot[2] = local.rot[2];
				modelSpace[i].rot[3] = local.rot[3];
			} else {
				const auto& parent = modelSpace[static_cast<std::size_t>(p)];
				float rotPos[3]{};
				Math::QuatRotVec(parent.rot, local.pos, rotPos);
				modelSpace[i].pos[0] = parent.pos[0] + rotPos[0];
				modelSpace[i].pos[1] = parent.pos[1] + rotPos[1];
				modelSpace[i].pos[2] = parent.pos[2] + rotPos[2];
				Math::QuatMul(parent.rot, local.rot, modelSpace[i].rot);
			}
			Math::QuatNormalize(modelSpace[i].rot);
		}

		for (std::size_t b = 0; b < kBoneTraceBoneCount; ++b) {
			const std::int16_t j = a_trackedJoints[b];
			if (j < 0 || static_cast<std::size_t>(j) >= n) {
				a_out[b] = {};
				continue;
			}
			a_out[b] = modelSpace[static_cast<std::size_t>(j)];
			a_outValidMask |= (1u << static_cast<std::uint32_t>(b));
		}
	}

	inline void FillPoseFromNiMatrix16(const float* a_slot16, BonePose& a_out) noexcept
	{
		if (!a_slot16) {
			a_out = {};
			return;
		}
		a_out.pos[0] = a_slot16[12];
		a_out.pos[1] = a_slot16[13];
		a_out.pos[2] = a_slot16[14];
		RigMath::MatrixToUnitQuat(a_slot16, a_out.rot);
	}

	inline bool WriteBoneTraceFile(
		const std::filesystem::path&       a_path,
		const std::vector<BoneTraceFrame>& a_frames)
	{
		std::ofstream out(a_path, std::ios::binary | std::ios::trunc);
		if (!out) {
			return false;
		}
		const auto hdr = MakeBoneTraceHeader(static_cast<std::uint32_t>(a_frames.size()));
		out.write(reinterpret_cast<const char*>(&hdr), static_cast<std::streamsize>(sizeof(hdr)));
		if (!a_frames.empty()) {
			out.write(
				reinterpret_cast<const char*>(a_frames.data()),
				static_cast<std::streamsize>(a_frames.size() * sizeof(BoneTraceFrame)));
		}
		out.flush();
		return static_cast<bool>(out);
	}

	inline bool ReadBoneTraceFile(
		const std::filesystem::path& a_path,
		BoneTraceHeader&             a_outHeader,
		std::vector<BoneTraceFrame>& a_outFrames,
		std::string&                 a_outError)
	{
		a_outHeader = {};
		a_outFrames.clear();
		std::ifstream in(a_path, std::ios::binary);
		if (!in) {
			a_outError = "failed to open " + a_path.string();
			return false;
		}
		in.read(reinterpret_cast<char*>(&a_outHeader), static_cast<std::streamsize>(sizeof(a_outHeader)));
		if (!in || std::memcmp(a_outHeader.magic, kBoneTraceMagic, 4) != 0) {
			a_outError = "invalid OSFB magic";
			return false;
		}
		if (a_outHeader.version != kBoneTraceVersion) {
			a_outError = "unsupported OSFB version";
			return false;
		}
		if (a_outHeader.boneCount != kBoneTraceBoneCount ||
		    a_outHeader.stageCount != kBoneTraceStageCount ||
		    a_outHeader.frameBytes != sizeof(BoneTraceFrame)) {
			a_outError = "unexpected OSFB layout dimensions";
			return false;
		}
		if (a_outHeader.frameCount > 200000u) {
			a_outError = "OSFB frameCount exceeds safety limit";
			return false;
		}
		a_outFrames.resize(a_outHeader.frameCount);
		if (a_outHeader.frameCount > 0u) {
			in.read(
				reinterpret_cast<char*>(a_outFrames.data()),
				static_cast<std::streamsize>(a_outFrames.size() * sizeof(BoneTraceFrame)));
			if (!in) {
				a_outFrames.clear();
				a_outError = "truncated OSFB frame payload";
				return false;
			}
		}
		return true;
	}
}
