#include "Animation/LocomotionDriver.h"

#include "Animation/BlendStack.h"
#include "Animation/ClipLoader.h"
#include "Animation/FootLockIK.h"
#include "Animation/PoseWarping.h"
#include "Animation/TerrainProbe.h"
#include "Audio/FootstepAudioBridge.h"
#include "Audio/FootstepController.h"
#include "Config/LocomotionConfig.h"
#include "Matching/IdleBreakScheduler.h"
#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Matching/TurnPhaseMatcher.h"
#include "Movement/DirectionalController.h"

#include "ozz/animation/runtime/blending_job.h"

#include "RE/B/BGSModelNode.h"
#include "RE/P/PlayerCamera.h"

#include <Windows.h>
#ifdef ERROR
#undef ERROR
#endif
#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		// Exact Starfield human rig locomotion bones driven by GASP retargeting.
		// Includes C_Neck / C_Neck1 / C_Head so GASP's counter-pitch & horizon leveling keep
		// the head looking forward over the leaning chest instead of staring down at the floor.
		// Everything NOT in this allowlist (Root, face, eyes, hair, cloth, weapons, IK targets) stays engine-driven!
		constexpr std::string_view kDrivenBones[] = {
			"com",
			"c_hips", "c_waist", "c_spine", "c_spine1", "c_spine2", "c_chest",
			"c_neck", "c_neck_twist", "c_neck1", "c_head",
			"l_thigh", "l_thigh_twist", "l_thigh_twist1", "l_calf", "l_foot", "l_toe",
			"r_thigh", "r_thigh_twist", "r_thigh_twist1", "r_calf", "r_foot", "r_toe",
			"l_clavicle", "l_biceps", "l_biceps_twist", "l_biceps_twist1",
			"l_forearm", "l_wrist_twist", "l_wrist_twist1", "l_wrist_twist2", "l_wrist",
			"r_clavicle", "r_biceps", "r_biceps_twist", "r_biceps_twist1",
			"r_forearm", "r_wrist_twist", "r_wrist_twist1", "r_wrist_twist2", "r_wrist",
			"l_thumb", "l_thumb1", "l_thumb2",
			"l_index", "l_index1", "l_index2",
			"l_middle", "l_middle1", "l_middle2",
			"l_ring", "l_ring1", "l_ring2",
			"l_pinky", "l_pinky1", "l_pinky2",
			"r_thumb", "r_thumb1", "r_thumb2",
			"r_index", "r_index1", "r_index2",
			"r_middle", "r_middle1", "r_middle2",
			"r_ring", "r_ring1", "r_ring2",
			"r_pinky", "r_pinky1", "r_pinky2",
		};

		bool IsDrivenBoneName(const std::string& a_lower) noexcept
		{
			for (const auto& name : kDrivenBones) {
				if (a_lower == name) return true;
			}
			return false;
		}

		std::filesystem::path GetPluginDirectory()
		{
			HMODULE mod = nullptr;
			if (!GetModuleHandleExW(
					GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
					reinterpret_cast<LPCWSTR>(&GetPluginDirectory),
					&mod) ||
				!mod) {
				return {};
			}
			wchar_t buf[MAX_PATH * 2]{};
			const DWORD len = GetModuleFileNameW(mod, buf, static_cast<DWORD>(std::size(buf)));
			if (len == 0 || len >= std::size(buf)) {
				return {};
			}
			return std::filesystem::path(buf, buf + len).parent_path();
		}

		enum class DriveMode : std::uint8_t
		{
			kInactive = 0,
			kActive = 1,
			kReleasing = 2,
		};

		struct BoundBone
		{
			std::uint32_t nodeIndex = 0;  // index in BGSModelNode::nodes for safe NiAVObject::local mirroring
			std::uint16_t rigIndex = 0;
			std::uint16_t ozzIndex = 0;
			bool          writeTranslation = false;  // true only for COM
		};

		struct RigBinding
		{
			const RE::BGSModelNode*      modelNode = nullptr;
			const RE::BGSModelNode::Rig* rig = nullptr;
			const void*                  localData = nullptr;
			const void*                  nodesData = nullptr;
			std::uint32_t                nodeCount = 0;
			std::uint32_t                hipsNodeIndex = UINT32_MAX;
			std::uint16_t                rigBoneCount = 0;
			std::uint16_t                lFootRig = UINT16_MAX;
			std::uint16_t                rFootRig = UINT16_MAX;
			std::uint16_t                hipsRig = UINT16_MAX;
			std::vector<BoundBone>       bones;
			std::vector<std::uint16_t>   drivenOzzIndices;

			void Invalidate() noexcept
			{
				modelNode = nullptr;
				rig = nullptr;
				localData = nullptr;
				nodesData = nullptr;
				nodeCount = 0;
				hipsNodeIndex = UINT32_MAX;
				rigBoneCount = 0;
				lFootRig = UINT16_MAX;
				rFootRig = UINT16_MAX;
				hipsRig = UINT16_MAX;
				bones.clear();
				drivenOzzIndices.clear();
			}
		};
	}

	struct LocomotionDriver::Impl
	{
		std::mutex lock;

		// Loaded asset state (atomic for lock-free fast-reject on non-player NPC composes!)
		std::atomic_bool               loaded{ false };
		std::atomic_bool               enabled{ true };
		Matching::MotionDatabase       db;
		ClipLibrary                    clips;
		std::unordered_map<std::string, std::uint16_t> ozzJointByLower;
		std::uint16_t                  comOzzIndex = UINT16_MAX;

		// Per-slot ozz sampling contexts & SoA scratch (prevents keyframe cursor cache thrashing during crossfades
		// and blends active BlendStack slots directly in SIMD SoA before a single AoS unpack!).
		std::array<ozz::animation::SamplingJob::Context, BlendStack::kMaxSlots>      samplingCtxs;
		std::array<std::vector<ozz::math::SoaTransform>, BlendStack::kMaxSlots>      slotSoa;
		std::vector<ozz::math::SoaTransform>                                         blendedSoa;
		std::vector<Matching::InertialPoseJoint>                                     livePose;
		std::vector<Matching::InertialPoseJoint>                                     targetPose;
		std::vector<Matching::InertialPoseJoint>                                     displayedPose;

		// Matching, BlendStack, Dead Blending (vanilla handoff), GASP Pose Warping, & Foot-Lock IK state
		Matching::TrajectoryPredictor  trajectory;
		Matching::TurnPhaseMatcher     turnPhase;
		Matching::IdleBreakScheduler   idleBreak;
		BlendStack                     blendStack;
		Matching::Inertializer         inertializer;
		OffsetRootBoneController       offsetRoot;
		AdditiveLeanLibrary            leanLib;
		AdditiveLeanAndLookController  leanAndLook;
		ArmClearanceController         armClearance;
		FootLockController             footLock;
		Audio::FootstepController      footstepCtrl;
		LegChainIndices                leftLegChain{};
		LegChainIndices                rightLegChain{};
		SpineChainIndices              spineChain{};
		UpperBodyChainIndices          upperBodyChain{};
		ArmClearanceChainIndices       armClearanceChain{};
		RigBinding                     binding;
		DriveMode                      mode = DriveMode::kInactive;

		std::int32_t  currentClip = -1;
		std::int32_t  standToCrouchClip = -1;
		std::int32_t  crouchToStandClip = -1;
		float         localTimeSec = 0.0f;
		float         playRate = 1.0f;
		double        lastFrameSec = -1.0;
		double        lastSearchSec = -1.0;
		double        lastSwitchSec = -1.0;
		std::uint64_t lastInputChangeNs = 0;

		// 4-frame simulation-dt smoother (eliminates 16.5ms / 8.2ms wall-clock pacing chatter).
		Math::RollingDtSmoother<4> dtSmoother;

		// 45ms stop-debounce bridges quick W<->S key swaps without eating the visible Stop braking plant.
		double        zeroInputSinceSec = -1.0;
		bool          stopDebouncePending = false;
		bool          prevEffectiveSprint = false;
		bool          prevWalkMode = false;
		bool          prevIsSneaking = false;
		bool          prevSustainedCut90 = false;
		bool          prevEffectiveReversal = false;
		bool          prevIsMoving = false;

		// Live engine pose tracking (for smooth entry & terrain-safe sustained fall guard)
		struct ZSample
		{
			double t = 0.0;
			float  z = 0.0f;
		};
		std::array<ZSample, 32> zHistory{};
		std::size_t             zHistHead = 0;
		std::size_t             zHistCount = 0;
		double                  airborneUntilSec = -1.0;
		std::uint32_t           lastEngineFrameStamp = 0;
		bool                    hasEngineFrameStamp = false;
		bool                    hasPrevLiveFk = false;
		RigMath::Vec3           prevLiveLFoot{};
		RigMath::Vec3           prevLiveRFoot{};
		RigMath::Vec3           prevLiveHips{};
		std::uint32_t           yieldLogCount = 0;
		std::uint32_t           stanceLogCount = 0;
		std::uint32_t           rebindLogCount = 0;
		bool                    wasActiveLastFrame = false;

		bool          loggedInitialBind = false;
		bool          loggedLegCalib = false;
		bool          loggedIdleDiag = false;
		bool          loggedRunDiag = false;
		bool          loggedTerrainDiag = false;
		float         smoothedSlopeRad = 0.0f;
		std::int8_t   slopeState = 0;
		RigMath::Vec3 lastGroundNormalWorld{ 0.0f, 0.0f, 1.0f };
		bool          hasLastGroundNormal = false;
		float         liveHeightScale = 1.0f;
		float         restLegSpan = 0.0f;
		bool          heightScaleComputed = false;
		std::string   lowerScratch;
		std::uint32_t cachedFeelVersion = 0;
		Config::FeelProfile cachedFeel = Config::FeelProfile::MakePreset(Config::FeelPreset::kSmooth);

		static float MeasureLegSpan(
			const std::vector<Matching::InertialPoseJoint>& a_pose,
			const LegChainIndices&                          a_chain) noexcept
		{
			if (!a_chain.Valid()) return 0.0f;
			auto len3 = [](const float p[3]) noexcept {
				return std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
			};
			// Sum of |C_Hips->Thigh| + |Thigh->Calf| + |Calf->Foot| local bone lengths.
			const auto& jThigh = a_pose[static_cast<std::size_t>(a_chain.thigh)];
			const auto& jCalf = a_pose[static_cast<std::size_t>(a_chain.calf)];
			const auto& jFoot = a_pose[static_cast<std::size_t>(a_chain.foot)];
			return std::abs(jThigh.pos[0]) + len3(jCalf.pos) + len3(jFoot.pos);
		}

		void LogPoseSnapshot(const char* a_tag, const float* a_localBuf, const RE::BGSModelNode* a_model) const
		{
			if (!a_localBuf || !a_model) return;
			constexpr std::string_view kInspect[] = {
				"root", "com", "c_hips", "c_waist", "c_spine", "c_chest", "c_neck", "c_head",
				"l_thigh", "l_calf", "l_foot", "r_thigh", "r_calf", "r_foot",
				"l_clavicle", "l_biceps", "l_forearm", "l_wrist"
			};
			REX::INFO("[PoseDiag] === {} (clip={}, frame={:.1f}, rate={:.2f}, heightScale={:.4f}) ===",
				a_tag, currentClip,
				(currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size())
					? localTimeSec * db.clips[static_cast<std::size_t>(currentClip)].fps : -1.0f,
				playRate, liveHeightScale);
			for (const auto& entry : a_model->nodes) {
				if (!entry.node || entry.rigIndex >= a_model->rigBoneCount) continue;
				const char* rawName = entry.node->name.c_str();
				if (!rawName) continue;
				const auto lower = Math::ToLower(rawName);
				bool match = false;
				for (const auto& k : kInspect) {
					if (lower == k) { match = true; break; }
				}
				if (!match) continue;
				const float* s = a_localBuf + static_cast<std::size_t>(entry.rigIndex) * 16;
				float q[4]{};
				RigMath::MatrixToUnitQuat(s, q);
				const auto ozzIt = ozzJointByLower.find(lower);
				if (ozzIt != ozzJointByLower.end() && ozzIt->second < displayedPose.size()) {
					const auto& d = displayedPose[ozzIt->second];
					const auto& lv = livePose[ozzIt->second];
					const float dot = std::clamp(std::abs(lv.rot[0] * d.rot[0] + lv.rot[1] * d.rot[1] +
					                                      lv.rot[2] * d.rot[2] + lv.rot[3] * d.rot[3]), 0.0f, 1.0f);
					const float deg = 2.0f * std::acos(dot) * (180.0f / 3.14159265f);
					REX::INFO("[PoseDiag]   {:12s} rig={:3d} sc={:.3f} | livePos=({:+.3f},{:+.3f},{:+.3f}) dispPos=({:+.3f},{:+.3f},{:+.3f}) | dRot={:5.1f}d",
						rawName, entry.rigIndex, s[15],
						lv.pos[0], lv.pos[1], lv.pos[2],
						d.pos[0], d.pos[1], d.pos[2], deg);
				} else {
					REX::INFO("[PoseDiag]   {:12s} rig={:3d} sc={:.3f} | slotPos=({:+.3f},{:+.3f},{:+.3f}) q=({:+.2f},{:+.2f},{:+.2f},{:+.2f})",
						rawName, entry.rigIndex, s[15], s[12], s[13], s[14], q[0], q[1], q[2], q[3]);
				}
			}
		}

		bool EnsureBound(const RE::BGSModelNode* a_model)
		{
			if (!a_model || !a_model->rig || !a_model->rig->local || !a_model->rig->local->data) {
				binding.Invalidate();
				return false;
			}
			const auto* rig = a_model->rig;
			const void* localData = rig->local->data;
			const void* nodesData = a_model->nodes.data();
			const std::uint32_t nodeCount = a_model->nodes.size();
			const bool hipsSlotValid = (binding.hipsNodeIndex < nodeCount) &&
			                           (a_model->nodes[binding.hipsNodeIndex].rigIndex == binding.hipsRig);
			if (binding.modelNode == a_model &&
				binding.rig == rig &&
				binding.localData == localData &&
				binding.nodesData == nodesData &&
				binding.nodeCount == nodeCount &&
				binding.rigBoneCount == a_model->rigBoneCount &&
				hipsSlotValid) {
				return !binding.bones.empty();
			}

			binding.Invalidate();
			binding.modelNode = a_model;
			binding.rig = rig;
			binding.localData = localData;
			binding.nodesData = nodesData;
			binding.nodeCount = nodeCount;
			binding.rigBoneCount = a_model->rigBoneCount;

			for (std::uint32_t idx = 0; idx < nodeCount; ++idx) {
				const auto& entry = a_model->nodes[idx];
				if (!entry.node || entry.rigIndex >= a_model->rigBoneCount) {
					continue;
				}
				const char* rawName = entry.node->name.c_str();
				if (!rawName) continue;
				Math::ToLowerInto(rawName, lowerScratch);
				if (lowerScratch == "l_foot") binding.lFootRig = entry.rigIndex;
				else if (lowerScratch == "r_foot") binding.rFootRig = entry.rigIndex;
				else if (lowerScratch == "c_hips") {
					binding.hipsRig = entry.rigIndex;
					binding.hipsNodeIndex = idx;
				}

				if (!IsDrivenBoneName(lowerScratch)) {
					continue;
				}
				const auto it = ozzJointByLower.find(lowerScratch);
				if (it == ozzJointByLower.end()) {
					continue;
				}
				binding.bones.push_back({
					.nodeIndex = idx,
					.rigIndex = entry.rigIndex,
					.ozzIndex = it->second,
					.writeTranslation = (it->second == comOzzIndex),
				});
				binding.drivenOzzIndices.push_back(it->second);
			}

			if (!loggedInitialBind) {
				loggedInitialBind = true;
				std::string missing;
				for (const auto& name : kDrivenBones) {
					bool found = false;
					const auto ozzIt = ozzJointByLower.find(std::string(name));
					if (ozzIt != ozzJointByLower.end()) {
						for (const auto& b : binding.bones) {
							if (b.ozzIndex == ozzIt->second) {
								found = true;
								break;
							}
						}
					}
					if (!found) {
						if (!missing.empty()) missing += ", ";
						missing += name;
					}
				}
				REX::INFO("[Locomotion] Bound player rig ({} driven bones, rigBones={}, L_Foot={}, R_Foot={}, C_Hips={}, missing=[{}])",
					binding.bones.size(), binding.rigBoneCount, binding.lFootRig, binding.rFootRig, binding.hipsRig, missing);
			} else if (rebindLogCount < 20) {
				++rebindLogCount;
				REX::INFO("[Locomotion] Rebound player rig #{} ({} driven bones, nodes={}, rigBones={}, L_Foot={}, R_Foot={}, C_Hips={})",
					rebindLogCount, binding.bones.size(), binding.nodeCount, binding.rigBoneCount, binding.lFootRig, binding.rFootRig, binding.hipsRig);
			}
			heightScaleComputed = false;
			return !binding.bones.empty();
		}

		void CaptureLivePose(const float* a_localBuf) noexcept
		{
			const int n = clips.NumJoints();
			if (static_cast<int>(livePose.size()) != n) {
				livePose.resize(static_cast<std::size_t>(n));
			}
			for (int i = 0; i < n; ++i) {
				const auto& r = clips.restPose[static_cast<std::size_t>(i)];
				livePose[static_cast<std::size_t>(i)] = {
					.pos = { r.pos[0], r.pos[1], r.pos[2] },
					.rot = { r.rot[0], r.rot[1], r.rot[2], r.rot[3] },
				};
			}
			for (const auto& b : binding.bones) {
				const float* slot = a_localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
				auto& dst = livePose[b.ozzIndex];
				dst.pos[0] = slot[12];
				dst.pos[1] = slot[13];
				dst.pos[2] = slot[14];
				RigMath::MatrixToUnitQuat(slot, dst.rot);
			}
		}

		bool SampleClipIntoSoa(
			std::size_t                           a_slotIdx,
			std::int32_t                          a_clipIdx,
			float                                 a_timeSec,
			std::vector<ozz::math::SoaTransform>& a_outSoa) noexcept
		{
			if (a_slotIdx >= BlendStack::kMaxSlots ||
				a_clipIdx < 0 || static_cast<std::size_t>(a_clipIdx) >= clips.animations.size()) {
				return false;
			}
			const auto& anim = *clips.animations[static_cast<std::size_t>(a_clipIdx)];
			const float dur = anim.duration();
			const float ratio = dur > 1e-5f ? std::clamp(a_timeSec / dur, 0.0f, 1.0f) : 0.0f;

			ozz::animation::SamplingJob job;
			job.animation = &anim;
			job.context = &samplingCtxs[a_slotIdx];
			job.ratio = ratio;
			job.output = ozz::make_span(a_outSoa);
			return job.Run();
		}

		void StampDisplayedPose(const RE::BGSModelNode* a_model, float* a_localBuf) const noexcept
		{
			if (!a_model || !a_localBuf || displayedPose.size() != static_cast<std::size_t>(clips.NumJoints())) {
				return;
			}
			const std::uint32_t nodeCount = a_model->nodes.size();
			for (const auto& b : binding.bones) {
				const auto& src = displayedPose[b.ozzIndex];
				float* slot = a_localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
				RigMath::QuatToMatrix3x3(src.rot, slot);
				slot[3] = 0.0f;
				slot[7] = 0.0f;
				slot[11] = 0.0f;
				if (b.writeTranslation) {
					slot[12] = src.pos[0];
					slot[13] = src.pos[1];
					slot[14] = src.pos[2];
				}
				// Mirror rotation (and COM translation) into NiAVObject::local (+0x40) so fallback
				// BSFadeNode::Update (0x142419b00 when NiUpdateData bit 4 == 0 on VFX/prop attach)
				// and slot-1 rig rebuilds (0x14064e6b0) compose our exact GASP pose instead of
				// flashing back to the stale vanilla/rest pose for 1 frame!
				if (b.nodeIndex < nodeCount) {
					if (auto* node = a_model->nodes[b.nodeIndex].node) {
						float* nodeLocal = reinterpret_cast<float*>(&node->local);
						std::memcpy(nodeLocal, slot, 12 * sizeof(float));
						if (b.writeTranslation) {
							nodeLocal[12] = slot[12];
							nodeLocal[13] = slot[13];
							nodeLocal[14] = slot[14];
						}
					}
				}
				// Preserve live scale in slot[15] and nodeLocal[15] so character scaling/morphs stay intact.
			}
		}

		bool ComputeLiveFootFeatures(
			const RE::BGSModelNode* a_model,
			const FrameContext&     a_ctx,
			float                   a_dt,
			Matching::QueryFeatures& a_ioQuery) noexcept
		{
			if (!a_ctx.hasPreRoot || !a_model->rig || !a_model->rig->local || !a_model->rig->local->data || !a_model->rig->parents) {
				return false;
			}
			const std::uint32_t rootCount = static_cast<std::uint32_t>(a_model->rootGroupA) + a_model->rootGroupB;
			if (rootCount == 0 ||
				binding.lFootRig >= a_model->rigBoneCount ||
				binding.rFootRig >= a_model->rigBoneCount ||
				binding.hipsRig >= a_model->rigBoneCount) {
				return false;
			}
			const float* locals = reinterpret_cast<const float*>(a_model->rig->local->data);
			const auto lfW = RigMath::ComposeBoneWorld(locals, a_model->rig->parents, a_model->rig->order,
				rootCount, a_model->rigBoneCount, binding.lFootRig, a_ctx.preRoot);
			const auto rfW = RigMath::ComposeBoneWorld(locals, a_model->rig->parents, a_model->rig->order,
				rootCount, a_model->rigBoneCount, binding.rFootRig, a_ctx.preRoot);
			const auto hpW = RigMath::ComposeBoneWorld(locals, a_model->rig->parents, a_model->rig->order,
				rootCount, a_model->rigBoneCount, binding.hipsRig, a_ctx.preRoot);
			if (!lfW || !rfW || !hpW) {
				return false;
			}

			const auto lf = RigMath::InversePoint(a_ctx.preRoot, lfW->pos);
			const auto rf = RigMath::InversePoint(a_ctx.preRoot, rfW->pos);
			const auto hp = RigMath::InversePoint(a_ctx.preRoot, hpW->pos);

			a_ioQuery.lFootLocal[0] = lf.x; a_ioQuery.lFootLocal[1] = lf.y; a_ioQuery.lFootLocal[2] = lf.z;
			a_ioQuery.rFootLocal[0] = rf.x; a_ioQuery.rFootLocal[1] = rf.y; a_ioQuery.rFootLocal[2] = rf.z;

			if (hasPrevLiveFk && a_dt > 1e-3f && a_dt < 0.25f) {
				a_ioQuery.lFootVel[0] = std::clamp((lf.x - prevLiveLFoot.x) / a_dt, -8.0f, 8.0f);
				a_ioQuery.lFootVel[1] = std::clamp((lf.y - prevLiveLFoot.y) / a_dt, -8.0f, 8.0f);
				a_ioQuery.lFootVel[2] = std::clamp((lf.z - prevLiveLFoot.z) / a_dt, -8.0f, 8.0f);
				a_ioQuery.rFootVel[0] = std::clamp((rf.x - prevLiveRFoot.x) / a_dt, -8.0f, 8.0f);
				a_ioQuery.rFootVel[1] = std::clamp((rf.y - prevLiveRFoot.y) / a_dt, -8.0f, 8.0f);
				a_ioQuery.rFootVel[2] = std::clamp((rf.z - prevLiveRFoot.z) / a_dt, -8.0f, 8.0f);
				a_ioQuery.hipsVel[0] = std::clamp((hp.x - prevLiveHips.x) / a_dt, -8.0f, 8.0f);
				a_ioQuery.hipsVel[1] = std::clamp((hp.y - prevLiveHips.y) / a_dt, -8.0f, 8.0f);
				a_ioQuery.hipsVel[2] = std::clamp((hp.z - prevLiveHips.z) / a_dt, -8.0f, 8.0f);
			}
			prevLiveLFoot = lf;
			prevLiveRFoot = rf;
			prevLiveHips = hp;
			hasPrevLiveFk = true;
			return true;
		}

		struct SampledFrame
		{
			float                            clipRootSpeed = 0.0f;       // unscaled weighted mocap root speed
			float                            effectiveRootSpeed = 0.0f;  // per-slot rate-scaled weighted root speed
			float                            effectiveYawRateCcw = 0.0f; // per-slot rate & TurnPhase-scaled yaw rate
			float                            contactL = 0.0f;
			float                            contactR = 0.0f;
			float                            enableWarping = 0.0f;
			float                            disableAdditiveLeans = 0.0f;
			float                            offsetRootCw = 0.0f;
			float                            postVisualHeading = 0.0f;
			float                            orientWarpCw = 0.0f;
			float                            desiredWorldYaw = 0.0f;
			bool                             effectiveReversal = false;
			bool                             hasMoveInput = false;
			Matching::TurnPhaseMatcher::Output turnMatch{};
		};

		void RestampCached(const RE::BGSModelNode* a_modelNode, float* a_localBuf, DriverStatus& a_status) const noexcept
		{
			if (mode != DriveMode::kInactive) {
				StampDisplayedPose(a_modelNode, a_localBuf);
				a_status.active = true;
				a_status.clipIndex = static_cast<std::int16_t>(currentClip);
				if (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size()) {
					a_status.localFrame = localTimeSec * db.clips[static_cast<std::size_t>(currentClip)].fps;
				}
				a_status.playRate = playRate;
			}
		}

		// Returns false if this compose is a duplicate same-frame shadow/reflection pass or out-of-order timestamp.
		bool AdvanceClockAndAirborne(
			const FrameContext& a_ctx,
			float&              a_outDt,
			bool&               a_outSustainedFallOrBoost,
			bool&               a_outAirborne) noexcept
		{
			const bool sameEngineFrame =
				a_ctx.hasEngineFrameStamp && hasEngineFrameStamp &&
				(a_ctx.engineFrameStamp == lastEngineFrameStamp);
			const bool tooSoonOrOutOfOrder =
				(lastFrameSec >= 0.0) && ((a_ctx.nowSec - lastFrameSec) < 0.002);
			if (sameEngineFrame || tooSoonOrOutOfOrder) {
				return false;
			}

			const float dt = (lastFrameSec >= 0.0) ? static_cast<float>(a_ctx.nowSec - lastFrameSec) : 0.0f;
			const float rawDt = (dt > 0.0f && dt < 0.25f) ? dt : (1.0f / 60.0f);
			lastFrameSec = a_ctx.nowSec;
			if (a_ctx.hasEngineFrameStamp) {
				lastEngineFrameStamp = a_ctx.engineFrameStamp;
				hasEngineFrameStamp = true;
			}
			a_outDt = dtSmoother.Smooth(rawDt);

			// Terrain-safe airborne / falling detector:
			//   1. Native Starfield `bInJumpState` graph variable (jumps & Havok falling states).
			//   2. Sustained 140ms rolling elevation change (> 40 cm drop or > 55 cm boostpack launch) —
			//      NEVER false-triggers on 2-25 cm stairs, curbs, rocks, or 35-deg ramps at 120 FPS!
			bool sustainedFallOrBoost = false;
			if (zHistCount > 0) {
				const std::size_t prevIdx = (zHistHead + zHistory.size() - 1) % zHistory.size();
				const auto& prevS = zHistory[prevIdx];
				if ((a_ctx.nowSec - prevS.t) > 0.5 || std::abs(a_ctx.capsulePos.z - prevS.z) > 2.5f) {
					zHistCount = 0;
				}
			}
			zHistory[zHistHead] = { a_ctx.nowSec, a_ctx.capsulePos.z };
			zHistHead = (zHistHead + 1) % zHistory.size();
			if (zHistCount < zHistory.size()) ++zHistCount;

			const double targetT = a_ctx.nowSec - 0.14;
			for (std::size_t age = 1; age < zHistCount; ++age) {
				const std::size_t idx = (zHistHead + zHistory.size() - 1 - age) % zHistory.size();
				const auto& oldS = zHistory[idx];
				if (oldS.t <= targetT) {
					const float dz = a_ctx.capsulePos.z - oldS.z;
					if (dz < -0.40f || dz > 0.55f) {
						sustainedFallOrBoost = true;
					}
					break;
				}
			}
			if (a_ctx.inJumpState || sustainedFallOrBoost) {
				airborneUntilSec = a_ctx.nowSec + 0.14;
			}
			a_outSustainedFallOrBoost = sustainedFallOrBoost;
			a_outAirborne = a_ctx.inJumpState || sustainedFallOrBoost || (a_ctx.nowSec < airborneUntilSec);
			return true;
		}

		// Computes Schmitt-trigger filtered travel slope grade (+1 uphill, -1 downhill, 0 flat)
		// from native CastFootIKRay ground normal AND capsule elevation velocity (catches flat-tread stairs).
		std::int8_t UpdateSlopeGrade(const FrameContext& a_ctx, float a_dt, bool a_airborne) noexcept
		{
			const float vx = trajectory.SmoothedVelX();
			const float vy = trajectory.SmoothedVelY();
			const float spd = Math::FastHypot(vx, vy);
			float rawSlopeRad = 0.0f;
			if (spd > 0.65f && !a_airborne) {
				const float dx = vx / spd;
				const float dy = vy / spd;
				float normalSlope = 0.0f;
				if (hasLastGroundNormal && lastGroundNormalWorld.z > 0.45f) {
					normalSlope = std::atan2(
						-(dx * lastGroundNormalWorld.x + dy * lastGroundNormalWorld.y),
						std::max(0.25f, lastGroundNormalWorld.z));
				}
				float capSlope = 0.0f;
				if (zHistCount >= 4) {
					const double targetT = a_ctx.nowSec - 0.22;
					for (std::size_t age = 1; age < zHistCount; ++age) {
						const std::size_t idx = (zHistHead + zHistory.size() - 1 - age) % zHistory.size();
						const auto& oldS = zHistory[idx];
						if (oldS.t <= targetT) {
							const float elDt = static_cast<float>(a_ctx.nowSec - oldS.t);
							if (elDt > 0.10f && elDt < 0.60f) {
								const float vz = (a_ctx.capsulePos.z - oldS.z) / elDt;
								capSlope = std::atan2(vz, spd);
							}
							break;
						}
					}
				}
				rawSlopeRad = (std::abs(capSlope) > std::abs(normalSlope) && std::abs(capSlope) > 0.16f)
					? capSlope
					: normalSlope;
				rawSlopeRad = std::clamp(rawSlopeRad, -0.70f, 0.70f);
			}
			smoothedSlopeRad += (rawSlopeRad - smoothedSlopeRad) * Math::ExpAlpha(a_dt, 0.18f);
			if (slopeState == 0) {
				if (smoothedSlopeRad >= 0.19f) slopeState = 1;
				else if (smoothedSlopeRad <= -0.19f) slopeState = -1;
			} else if (slopeState > 0) {
				if (smoothedSlopeRad <= 0.11f) slopeState = 0;
			} else {
				if (smoothedSlopeRad >= -0.11f) slopeState = 0;
			}
			return slopeState;
		}

		void HandleYieldAndRelease(
			const RE::BGSModelNode*  a_modelNode,
			float*                   a_localBuf,
			const FrameContext&      a_ctx,
			float                    a_dt,
			bool                     a_sustainedFallOrBoost,
			Matching::QueryFeatures& a_query,
			DriverStatus&            a_status) noexcept
		{
			Movement::DirectionalController::GetSingleton().ClearRootMotionDrive();
			Audio::FootstepAudioBridge::GetSingleton().SetLocomotionActive(false);
			footstepCtrl.Reset();
			if (wasActiveLastFrame && yieldLogCount < 40) {
				++yieldLogCount;
				const char* reason =
					!a_status.enabled ? "disabled(F6)" :
					(a_ctx.cameraState != RE::CameraState::kThirdPerson) ? "cameraState" :
					a_ctx.isFirstPerson ? "firstPerson" :
					(a_ctx.weaponState != 0) ? "weaponDrawn" :
					a_ctx.isSittingOrSleeping ? "sitting" :
					a_ctx.input.drawHeld ? "drawKey" :
					a_ctx.input.jumpHeld ? "jumpKey" :
					a_ctx.input.activateHeld ? "activateKey" :
					a_ctx.osfBlocksLocomotion ? "osfScene" :
					a_ctx.inJumpState ? "bInJumpState" :
					a_sustainedFallOrBoost ? "sustainedFall" : "airborneCooldown";
				REX::INFO("[Locomotion] Yield -> vanilla (reason={}, cam={}, ws={}, capZ={:.2f})",
					reason, a_ctx.cameraState, a_ctx.weaponState, a_ctx.capsulePos.z);
			}
			wasActiveLastFrame = false;
			prevIsSneaking = a_ctx.isSneaking;
			prevSustainedCut90 = false;
			prevEffectiveReversal = false;
			prevIsMoving = false;
			ComputeLiveFootFeatures(a_modelNode, a_ctx, a_dt, a_query);
			offsetRoot.SyncCapsuleHeading(a_ctx.headingRad);
			offsetRoot.SyncCapsulePosition(a_ctx.capsulePos.x, a_ctx.capsulePos.y);

			if (mode == DriveMode::kActive) {
				// Pop-free Dead Blending release back to vanilla Starfield pose (~140ms).
				CaptureLivePose(a_localBuf);
				inertializer.TriggerTransition(livePose, 0.14f);
				blendStack.Reset();
				offsetRoot.Reset();
				offsetRoot.SyncCapsuleHeading(a_ctx.headingRad);
				offsetRoot.SyncCapsulePosition(a_ctx.capsulePos.x, a_ctx.capsulePos.y);
				leanAndLook.Reset();
				footLock.Reset();
				turnPhase.Reset();
				idleBreak.Reset();
				mode = DriveMode::kReleasing;
				currentClip = -1;
			} else if (mode == DriveMode::kReleasing) {
				CaptureLivePose(a_localBuf);
			}
			if (mode == DriveMode::kReleasing) {
				inertializer.Update(livePose, a_dt, displayedPose);
				StampDisplayedPose(a_modelNode, a_localBuf);
				if (!inertializer.IsActive()) {
					mode = DriveMode::kInactive;
					inertializer.Reset();
				} else {
					a_status.active = true;
				}
			}
		}

		// Advances BlendStack, evaluates interrupts & motion-matching search, samples per-slot SoA poses,
		// runs TurnPhaseMatcher + RootMotionDrive publication, and produces pre-warp displayedPose.
		bool SelectAndSampleClips(
			const RE::BGSModelNode*    a_modelNode,
			float*                     a_localBuf,
			const FrameContext&        a_ctx,
			float                      a_dt,
			float                      a_moveMag,
			bool                       a_effectiveSprint,
			bool                       a_walkMode,
			bool                       a_inReversalPivot,
			float                      a_preVisualHeading,
			const Config::FeelProfile& a_feelCfg,
			Matching::QueryFeatures&   a_query,
			SampledFrame&              a_out) noexcept
		{
			// 1. Populate foot/hips pose features for the motion matcher.
			if (mode == DriveMode::kActive && currentClip >= 0) {
				const auto& curClip = db.clips[static_cast<std::size_t>(currentClip)];
				const std::uint32_t curF = static_cast<std::uint32_t>(std::clamp<int>(
					static_cast<int>(std::lround(localTimeSec * curClip.fps)),
					0, static_cast<int>(curClip.frameCount) - 1));
				const auto& mf = db.frames[curClip.startFrameIndex + curF];
				std::memcpy(a_query.lFootLocal, mf.lFootLocal, sizeof(a_query.lFootLocal));
				std::memcpy(a_query.rFootLocal, mf.rFootLocal, sizeof(a_query.rFootLocal));
				std::memcpy(a_query.lFootVel, mf.lFootVel, sizeof(a_query.lFootVel));
				std::memcpy(a_query.rFootVel, mf.rFootVel, sizeof(a_query.rFootVel));
				std::memcpy(a_query.hipsVel, mf.hipsVel, sizeof(a_query.hipsVel));
				hasPrevLiveFk = false;
			} else {
				ComputeLiveFootFeatures(a_modelNode, a_ctx, a_dt, a_query);
			}

			// 2. Advance all live BlendStack slots using each slot's own independent playRate.
			bool nearClipEnd = false;
			std::int32_t curLocalFrame = 0;
			if (mode == DriveMode::kActive && !blendStack.Empty()) {
				blendStack.AdvanceSlots(a_dt);
				if (const auto* primary = blendStack.PrimarySlot()) {
					currentClip = primary->clipIndex;
					localTimeSec = primary->localTimeSec;
					playRate = primary->playRate;
					const auto& curClip = db.clips[static_cast<std::size_t>(currentClip)];
					curLocalFrame = std::clamp<std::int32_t>(
						static_cast<std::int32_t>(std::lround(localTimeSec * curClip.fps)),
						0, static_cast<std::int32_t>(curClip.frameCount) - 1);
					if (!curClip.isLoop &&
					    (localTimeSec >= curClip.DurationSec() ||
					     curLocalFrame + 4 >= static_cast<std::int32_t>(curClip.frameCount))) {
						nearClipEnd = true;
					}
				}
			}

			// 3. Stop-debounce (65ms), IsMoving micro-tap rising edge, gait/stance change detection.
			const bool inputChanged = (a_ctx.input.lastChangeNs != lastInputChangeNs);
			lastInputChangeNs = a_ctx.input.lastChangeNs;
			const bool hasMoveIntent = a_query.isMoving;
			const bool isMovingRisingEdge = hasMoveIntent && !prevIsMoving;
			prevIsMoving = hasMoveIntent;

			bool stopReady = false;
			if (!hasMoveIntent && a_moveMag <= 0.08f) {
				if (zeroInputSinceSec < 0.0) {
					zeroInputSinceSec = a_ctx.nowSec;
					if (a_query.actualSpeedXY > 0.85f) {
						stopDebouncePending = true;
					}
				}
				if (stopDebouncePending && (a_ctx.nowSec - zeroInputSinceSec) >= 0.065) {
					stopReady = true;
					stopDebouncePending = false;
				}
			} else if (hasMoveIntent) {
				zeroInputSinceSec = -1.0;
				stopDebouncePending = false;
			}

			bool gaitChanged = false;
			if (hasMoveIntent) {
				gaitChanged = (a_effectiveSprint != prevEffectiveSprint) || (a_walkMode != prevWalkMode);
				prevEffectiveSprint = a_effectiveSprint;
				prevWalkMode = a_walkMode;
			} else if (!stopDebouncePending) {
				prevEffectiveSprint = false;
				prevWalkMode = false;
			}

			const bool curValid = (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size());
			const Matching::ClipEntry* curClipPtr = curValid ? &db.clips[static_cast<std::size_t>(currentClip)] : nullptr;
			const bool curIsStandIdleLoop = curClipPtr && !curClipPtr->isCrouch &&
			                                (curClipPtr->gait == Matching::ClipGait::kIdle) &&
			                                curClipPtr->isLoop && !curClipPtr->isIdleBreak;
			const bool curIsIdleBreak = curClipPtr && curClipPtr->isIdleBreak;
			const bool curIsStanceTrans = curClipPtr && curClipPtr->isStanceTransition;
			const bool curIsIdleOrStand = curClipPtr &&
				(curClipPtr->gait == Matching::ClipGait::kIdle ||
				 curClipPtr->gait == Matching::ClipGait::kStandTurn ||
				 curIsStanceTrans);
			const bool curIsTurn180 = curClipPtr && curClipPtr->isTurn && curClipPtr->isTurn180;

			std::uint32_t curTurn180LockEnd = 0u;
			if (curIsTurn180) {
				std::uint32_t lockStartUnused = 0u;
				Matching::MotionMatcher::Turn180LockWindow(*curClipPtr, a_query, lockStartUnused, curTurn180LockEnd);
			}
			bool futurePredicted = false;
			if (curIsTurn180 && hasMoveIntent) {
				trajectory.PredictFuture(a_query);
				futurePredicted = true;
			}
			const bool turn180Cancelled = curIsTurn180 && hasMoveIntent &&
				Matching::MotionMatcher::IsTurn180Cancelled(
					*curClipPtr, a_query, static_cast<std::uint32_t>(std::max(0, curLocalFrame)));
			const bool curCommittedTurn180 = curIsTurn180 && hasMoveIntent &&
				(curLocalFrame <= static_cast<std::int32_t>(curTurn180LockEnd)) && !turn180Cancelled;

			const bool inputMoveChanged = inputChanged && hasMoveIntent;
			const bool effectiveReversal = a_inReversalPivot || a_query.inReversal;
			const bool reversalTriggered = effectiveReversal && !prevEffectiveReversal;
			prevEffectiveReversal = effectiveReversal;
			const bool cut90Triggered = a_query.sustainedCut90 && !prevSustainedCut90;
			prevSustainedCut90 = a_query.sustainedCut90;

			const bool entering = (mode != DriveMode::kActive);
			const bool stanceChanged = !entering && (a_ctx.isSneaking != prevIsSneaking);
			prevIsSneaking = a_ctx.isSneaking;

			const std::int32_t stanceExitFrame = (curIsStanceTrans && curClipPtr->isCrouch) ? 32 : 34;
			const bool stanceTransDone = curIsStanceTrans && (curLocalFrame >= stanceExitFrame);
			const bool cancelIdleBreak = curIsIdleBreak && (hasMoveIntent || a_query.actualSpeedXY >= 0.25f || stanceChanged);
			const bool cancelStanceTrans = curIsStanceTrans && (hasMoveIntent || a_query.actualSpeedXY >= 0.30f || stanceChanged);

			// 4. Stationary Stand <-> Crouch transition trigger, MotionMatcher::Search, and IdleBreak timer.
			bool switchedClip = false;
			if (stanceChanged && !hasMoveIntent && a_query.actualSpeedXY < 0.35f) {
				const std::int32_t transIdx = a_ctx.isSneaking ? standToCrouchClip : crouchToStandClip;
				if (transIdx >= 0 && static_cast<std::size_t>(transIdx) < db.clips.size()) {
					currentClip = transIdx;
					localTimeSec = 0.0f;
					lastSwitchSec = a_ctx.nowSec;
					switchedClip = true;
					const auto& nextClip = db.clips[static_cast<std::size_t>(transIdx)];
					blendStack.PushClip(currentClip, 0.0f, false, nextClip.DurationSec(), 1.0f, 0.14f);
					footLock.SoftReleasePins();
					idleBreak.Reset();
				}
			}

			const bool forceImmediateSwitch =
				entering || nearClipEnd || stopReady || stanceChanged || stanceTransDone ||
				cancelIdleBreak || cancelStanceTrans || turn180Cancelled ||
				(!curCommittedTurn180 && (gaitChanged || reversalTriggered)) ||
				(isMovingRisingEdge && curIsIdleOrStand) ||
				(inputMoveChanged && (curIsIdleOrStand || (effectiveReversal && !curCommittedTurn180)));
			const bool cooldownClear = (lastSwitchSec < 0.0) || ((a_ctx.nowSec - lastSwitchSec) >= 0.18);
			const bool holdSpecialClip = (curIsIdleBreak || curIsStanceTrans) && !forceImmediateSwitch && !inputMoveChanged && !cut90Triggered;
			const bool searchDue = !switchedClip && !holdSpecialClip && (
				forceImmediateSwitch || inputMoveChanged || cut90Triggered ||
				(!stopDebouncePending && cooldownClear &&
				 (lastSearchSec < 0.0 || (a_ctx.nowSec - lastSearchSec) >= 0.08)));

			if (searchDue) {
				if (!futurePredicted) {
					trajectory.PredictFuture(a_query);
					futurePredicted = true;
				}
				lastSearchSec = a_ctx.nowSec;
				const auto match = Matching::MotionMatcher::Search(
					db,
					a_query,
					entering ? -1 : currentClip,
					entering ? 0 : curLocalFrame,
					/*a_forceImmediateSwitch=*/forceImmediateSwitch);

				if (entering || match.switched) {
					const bool wasIdle = !entering && curIsIdleOrStand;
					const bool wasIdleBreak = !entering && curIsIdleBreak;
					const bool wasStanceTrans = !entering && curIsStanceTrans;
					currentClip = static_cast<std::int32_t>(match.clipIndex);
					const auto& nextClip = db.clips[match.clipIndex];
					localTimeSec = static_cast<float>(match.localFrame) / std::max(nextClip.fps, 1.0f);
					lastSwitchSec = a_ctx.nowSec;
					switchedClip = true;

					float blendDur = 0.27f;
					if (entering) {
						blendDur = 0.05f;
					} else if (wasIdleBreak && a_moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
						blendDur = 0.45f;
					} else if (wasStanceTrans && a_moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
						blendDur = 0.32f;
					} else if (stanceChanged) {
						blendDur = 0.28f;
					} else if (nextClip.isTurn && nextClip.isTurn180) {
						blendDur = 0.17f;
					} else if (nextClip.isStop || nextClip.isTurn) {
						blendDur = 0.14f;
					} else if (nextClip.isTransition || (wasIdle && nextClip.isStart)) {
						blendDur = 0.16f;
					} else if (forceImmediateSwitch) {
						blendDur = 0.20f;
					}
					if (!entering && !wasIdleBreak) {
						const float maxBlend = (nextClip.isTurn && nextClip.isTurn180) ? 0.21f : 0.45f;
						blendDur = std::clamp(blendDur * a_feelCfg.blendScale, 0.08f, maxBlend);
					}
					const auto& entryMf = db.frames[nextClip.startFrameIndex + match.localFrame];
					const float initRate = (nextClip.isTurn && nextClip.isTurn180)
						? 1.0f
						: Matching::MotionMatcher::ComputePlayRate(a_query.actualSpeedXY, entryMf.rootSpeedXY);
					const float initOrientWeight = (nextClip.isTurn && nextClip.isTurn180)
						? 0.0f
						: std::clamp(entryMf.enableWarping, 0.0f, 1.0f);
					const float initOrientWarpCw = entering
						? 0.0f
						: OrientationWarper::ComputeTargetWarpCw(
							trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
							a_preVisualHeading,
							entryMf.trajPosXY[1][0], entryMf.trajPosXY[1][1],
							initOrientWeight);
					playRate = initRate;
					blendStack.PushClip(
						currentClip, localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
						initRate, blendDur, initOrientWarpCw);
				}
			}

			if (stanceChanged && stanceLogCount < 12) {
				++stanceLogCount;
				const char* clipName = (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size())
					? db.clips[static_cast<std::size_t>(currentClip)].name.c_str()
					: "<none>";
				const float clipFrame = (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size())
					? (localTimeSec * db.clips[static_cast<std::size_t>(currentClip)].fps)
					: 0.0f;
				REX::INFO("[Locomotion] Stance -> {} (spd={:.2f} m/s, clip='{}', f={:.1f})",
					a_ctx.isSneaking ? "CROUCH" : "STAND",
					a_query.actualSpeedXY,
					clipName,
					clipFrame);
			}

			if (!entering && !switchedClip) {
				std::int32_t breakClip = -1;
				if (idleBreak.Tick(curIsStandIdleLoop, hasMoveIntent, a_query.actualSpeedXY, a_dt, breakClip)) {
					currentClip = breakClip;
					localTimeSec = 0.0f;
					lastSwitchSec = a_ctx.nowSec;
					switchedClip = true;
					const auto& nextClip = db.clips[static_cast<std::size_t>(breakClip)];
					blendStack.PushClip(currentClip, 0.0f, false, nextClip.DurationSec(), 1.0f, 0.48f);
					footLock.SoftReleasePins();
				}
			}

			if (currentClip < 0 || blendStack.Empty()) {
				return false;
			}

			// 5. Sample active BlendStack slots into per-slot SoA buffers and extract per-slot mocap features.
			const auto& activeClip = db.clips[static_cast<std::size_t>(currentClip)];
			ozz::animation::BlendingJob::Layer blendLayers[BlendStack::kMaxSlots]{};
			std::size_t singleSlotIdx = 0;
			std::size_t sampledCount = 0;

			struct SlotFeatures
			{
				bool  sampled = false;
				float rootSpeed = 0.0f;
				float yawRateCcw = 0.0f;
				float dispX = 0.0f;
				float dispY = 0.0f;
				float enableWarping = 0.0f;
			};
			SlotFeatures slotFeat[BlendStack::kMaxSlots]{};

			a_out = {};
			float featureWeightSum = 0.0f;

			auto& slots = blendStack.MutableSlots();
			for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
				const auto& slot = slots[slotIdx];
				if (!slot.active || slot.weight <= 1e-4f) continue;
				if (!SampleClipIntoSoa(slotIdx, slot.clipIndex, slot.localTimeSec, slotSoa[slotIdx])) {
					continue;
				}
				blendLayers[sampledCount].transform = ozz::make_span(slotSoa[slotIdx]);
				blendLayers[sampledCount].weight = slot.weight;
				singleSlotIdx = slotIdx;
				++sampledCount;

				const auto& sc = db.clips[static_cast<std::size_t>(slot.clipIndex)];
				const float ef = slot.localTimeSec * sc.fps;
				const auto  sf0 = static_cast<std::uint32_t>(
					std::clamp<int>(static_cast<int>(std::floor(ef)), 0, static_cast<int>(sc.frameCount) - 1));
				const std::uint32_t sf1 = sc.isLoop
					? ((sf0 + 1u) % sc.frameCount)
					: std::min<std::uint32_t>(sf0 + 1u, sc.frameCount - 1u);
				const float sfrac = std::clamp(ef - static_cast<float>(sf0), 0.0f, 1.0f);
				const auto& m0 = db.frames[sc.startFrameIndex + sf0];
				const auto& m1 = db.frames[sc.startFrameIndex + sf1];

				auto& sf = slotFeat[slotIdx];
				sf.sampled = true;
				sf.rootSpeed = m0.rootSpeedXY + (m1.rootSpeedXY - m0.rootSpeedXY) * sfrac;
				sf.yawRateCcw = m0.rootYawRate + (m1.rootYawRate - m0.rootYawRate) * sfrac;
				sf.dispX = m0.trajPosXY[1][0] + (m1.trajPosXY[1][0] - m0.trajPosXY[1][0]) * sfrac;
				sf.dispY = m0.trajPosXY[1][1] + (m1.trajPosXY[1][1] - m0.trajPosXY[1][1]) * sfrac;
				sf.enableWarping = m0.enableWarping + (m1.enableWarping - m0.enableWarping) * sfrac;

				const float w = slot.weight;
				a_out.clipRootSpeed += sf.rootSpeed * w;
				a_out.contactL += (m0.contactL + (m1.contactL - m0.contactL) * sfrac) * w;
				a_out.contactR += (m0.contactR + (m1.contactR - m0.contactR) * sfrac) * w;
				a_out.enableWarping += sf.enableWarping * w;
				a_out.disableAdditiveLeans += (m0.disableAdditiveLeans + (m1.disableAdditiveLeans - m0.disableAdditiveLeans) * sfrac) * w;
				featureWeightSum += w;
			}
			if (sampledCount == 0) {
				return false;
			}

			// 6. TurnPhaseMatcher + Per-Slot Dynamic PlayRate + SmoothMover root-motion publication.
			const bool hasMoveInput = hasMoveIntent;
			const float desiredWorldYaw = hasMoveInput
				? Math::Wrap2Pi(a_ctx.cameraYawRad + std::atan2(a_ctx.input.moveX, a_ctx.input.moveY))
				: a_preVisualHeading;
			a_out.hasMoveInput = hasMoveInput;
			a_out.desiredWorldYaw = desiredWorldYaw;
			a_out.effectiveReversal = effectiveReversal;

			if (entering) {
				turnPhase.Reset();
			}
			const std::uint32_t turnExitFrame = activeClip.isTurn
				? Matching::MotionMatcher::TurnExitFrame(activeClip, a_query)
				: 44u;
			const float trajVx = trajectory.SmoothedVelX();
			const float trajVy = trajectory.SmoothedVelY();
			const float trajSpd = Math::FastHypot(trajVx, trajVy);
			const float velDotDesired = (trajSpd > 0.25f && hasMoveInput)
				? std::clamp((trajVx * std::sin(desiredWorldYaw) + trajVy * std::cos(desiredWorldYaw)) / trajSpd, -1.0f, 1.0f)
				: 1.0f;
			const float remDesiredTurnCw = Math::WrapPi(desiredWorldYaw - a_preVisualHeading);

			Matching::TurnPhaseMatcher::Config turnCfg{};
			turnCfg.minRate = 0.90f;
			turnCfg.maxRate = 1.30f;
			a_out.turnMatch = turnPhase.Update(
				db, currentClip, activeClip, localTimeSec, turnExitFrame,
				a_query.smoothedSpeedXY, velDotDesired, remDesiredTurnCw, a_dt, turnCfg);

			const bool phaseMatchActive = a_out.turnMatch.active && activeClip.isTurn180;
			for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
				if (!slotFeat[slotIdx].sampled) continue;
				const bool useTurnRate = slots[slotIdx].isPrimary && phaseMatchActive;
				const float slotTargetRate = useTurnRate
					? a_out.turnMatch.playRate
					: Matching::MotionMatcher::ComputePlayRate(a_query.actualSpeedXY, slotFeat[slotIdx].rootSpeed);
				blendStack.UpdateSlotPlayRate(slotIdx, slotTargetRate, a_dt, useTurnRate ? 0.045f : 0.080f);
				if (slots[slotIdx].isPrimary) {
					playRate = slots[slotIdx].playRate;
				}
				const float w = slots[slotIdx].weight;
				const float yawScale = (slots[slotIdx].isPrimary && activeClip.isTurn) ? a_out.turnMatch.yawScale : 1.0f;
				a_out.effectiveRootSpeed += slotFeat[slotIdx].rootSpeed * slots[slotIdx].playRate * w;
				a_out.effectiveYawRateCcw += slotFeat[slotIdx].yawRateCcw * yawScale * slots[slotIdx].playRate * w;
			}
			if (featureWeightSum > 1e-4f) {
				const float invW = 1.0f / featureWeightSum;
				a_out.clipRootSpeed *= invW;
				a_out.effectiveRootSpeed *= invW;
				a_out.effectiveYawRateCcw *= invW;
				a_out.contactL *= invW;
				a_out.contactR *= invW;
				a_out.enableWarping *= invW;
				a_out.disableAdditiveLeans *= invW;
			}

			auto& dirCtrl = Movement::DirectionalController::GetSingleton();
			if (phaseMatchActive) {
				const float curClipF = localTimeSec * activeClip.fps;
				const bool clipPostApex = curClipF >= static_cast<float>(turnPhase.CachedApexFrame());
				const float scaledClipYawCw = -a_out.effectiveYawRateCcw;
				dirCtrl.UpdateRootMotionDrive(
					Movement::RootMotionMode::kTurn180,
					a_out.effectiveRootSpeed,
					clipPostApex,
					scaledClipYawCw,
					a_out.turnMatch.remainingClipYawRad >= 0.08f);
			} else if (activeClip.isStop && !hasMoveInput) {
				dirCtrl.UpdateRootMotionDrive(Movement::RootMotionMode::kStop, a_out.effectiveRootSpeed, false);
			} else {
				dirCtrl.ClearRootMotionDrive();
			}

			// 6b. Update OffsetRootBone rotation angle first so per-slot OrientationWarping runs BEFORE
			//     ozz::BlendingJob using each slot's own `enable_warping` curve & authored displacement
			//     (Z-axis COM yaw commutes identically with OffsetRootBone::ApplyToPose applied post-blend).
			if (entering) {
				offsetRoot.Reset();
				offsetRoot.SyncCapsuleHeading(a_ctx.headingRad);
				offsetRoot.SyncCapsulePosition(a_ctx.capsulePos.x, a_ctx.capsulePos.y);
				a_out.offsetRootCw = 0.0f;
			} else {
				const bool isIdleOrStopping = (activeClip.gait == Matching::ClipGait::kIdle) || activeClip.isStop;
				const bool accumulateOffset =
					effectiveReversal || activeClip.isTurn || activeClip.isStanceTransition ||
					activeClip.gait == Matching::ClipGait::kStandTurn || activeClip.isStart;
				const bool allowWideOffset =
					effectiveReversal || (activeClip.isTurn && activeClip.isTurn180) || activeClip.isStart;
				a_out.offsetRootCw = offsetRoot.Update(
					a_ctx.headingRad,
					a_out.effectiveYawRateCcw,
					1.0f,  // already scaled by each slot's independent playRate
					accumulateOffset ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
					allowWideOffset,
					a_dt,
					a_feelCfg.offsetRoot,
					isIdleOrStopping);
			}
			a_out.postVisualHeading = offsetRoot.VisualWorldHeading(a_ctx.headingRad);

			const int numJoints = clips.NumJoints();
			for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
				if (!slotFeat[slotIdx].sampled) continue;
				const auto& sc = db.clips[static_cast<std::size_t>(slots[slotIdx].clipIndex)];
				const float slotOrientWeight = (sc.isTurn && sc.isTurn180)
					? 0.0f
					: std::clamp(slotFeat[slotIdx].enableWarping, 0.0f, 1.0f);
				const float slotWarpCw = OrientationWarper::StepWarpAngle(
					slots[slotIdx].orientWarpCw,
					trajVx, trajVy,
					a_out.postVisualHeading,
					slotFeat[slotIdx].dispX, slotFeat[slotIdx].dispY,
					slotOrientWeight, a_dt);
				if (std::abs(slotWarpCw) >= 1e-4f) {
					ApplyOrientationWarpToSoa(slotSoa[slotIdx], numJoints, spineChain, slotWarpCw);
				}
				a_out.orientWarpCw += slotWarpCw * slots[slotIdx].weight;
			}
			if (featureWeightSum > 1e-4f) {
				a_out.orientWarpCw /= featureWeightSum;
			}

			// 7. SIMD SoA blend of pre-warped slots + single AoS unpack + Dead Blending entry transition.
			auto unpackBlendedInto = [&](std::vector<Matching::InertialPoseJoint>& a_dst) noexcept {
				if (sampledCount == 1) {
					UnpackSoaToAoS(slotSoa[singleSlotIdx], numJoints, a_dst);
					return;
				}
				ozz::animation::BlendingJob blendJob;
				blendJob.threshold = 0.01f;
				blendJob.layers = ozz::span<const ozz::animation::BlendingJob::Layer>(blendLayers, sampledCount);
				blendJob.rest_pose = clips.skeleton->joint_rest_poses();
				blendJob.output = ozz::make_span(blendedSoa);
				if (blendJob.Run()) {
					UnpackSoaToAoS(blendedSoa, numJoints, a_dst);
				} else {
					UnpackSoaToAoS(slotSoa[singleSlotIdx], numJoints, a_dst);
				}
			};

			if (entering) {
				unpackBlendedInto(targetPose);
				if (mode == DriveMode::kInactive) {
					CaptureLivePose(a_localBuf);
					inertializer.SeedDisplayed(livePose);
				}
				leanAndLook.Reset();
				idleBreak.Reset();
				footstepCtrl.Reset();
				inertializer.TriggerTransition(targetPose, 0.22f);
				mode = DriveMode::kActive;
				inertializer.Update(targetPose, a_dt, displayedPose, /*a_recordHistory=*/false);
			} else {
				if (switchedClip && (forceImmediateSwitch || activeClip.isTurn)) {
					footLock.SoftReleasePins();
				}
				if (inertializer.IsActive()) {
					unpackBlendedInto(targetPose);
					inertializer.Update(targetPose, a_dt, displayedPose, /*a_recordHistory=*/false);
				} else {
					unpackBlendedInto(displayedPose);
				}
			}
			return true;
		}

		// Applies live bone-length calibration, UE 5.8 GASP Pose Warping (OffsetRootBone rot+XY,
		// OrientationWarper, AdditiveLeanAndLook, ArmClearance), native Starfield TerrainProbe +
		// FootLockIK, post-warp history recording, rig->local stamping, and returns any pending
		// GASP contact-edge footstep to dispatch after releasing _impl->lock.
		[[nodiscard]] Audio::FootstepKind ApplyPoseWarpingAndIK(
			const RE::BGSModelNode*        a_modelNode,
			float*                         a_localBuf,
			const FrameContext&            a_ctx,
			float                          a_dt,
			const Config::FeelProfile&     a_feelCfg,
			const Matching::QueryFeatures& a_query,
			const SampledFrame&            a_sampled) noexcept
		{
			const auto& activeClip = db.clips[static_cast<std::size_t>(currentClip)];

			// Sync non-COM bone local translations directly from rig->local (skips 66x MatrixToUnitQuat).
			for (const auto& b : binding.bones) {
				if (!b.writeTranslation && b.ozzIndex < displayedPose.size()) {
					const float* slot = a_localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
					auto& dst = displayedPose[b.ozzIndex];
					dst.pos[0] = slot[12];
					dst.pos[1] = slot[13];
					dst.pos[2] = slot[14];
				}
			}

			// One-time per-rig leg-length scale calibration around Starfield ankle height.
			if (!heightScaleComputed && leftLegChain.Valid() && comOzzIndex < displayedPose.size()) {
				const float liveSpan = MeasureLegSpan(displayedPose, leftLegChain);
				if (restLegSpan > 0.2f && liveSpan > 0.2f) {
					liveHeightScale = std::clamp(liveSpan / restLegSpan, 0.85f, 1.15f);
					heightScaleComputed = true;
					if (!loggedLegCalib) {
						loggedLegCalib = true;
						REX::INFO("[PoseDiag] Leg span calibration: live={:.4f}m rest={:.4f}m -> heightScale={:.4f}",
							liveSpan, restLegSpan, liveHeightScale);
					}
				}
			}
			if (comOzzIndex < displayedPose.size() && std::abs(liveHeightScale - 1.0f) > 0.002f) {
				constexpr float kSfAnkleZ = 0.1154f;
				auto& com = displayedPose[comOzzIndex];
				com.pos[0] *= liveHeightScale;
				com.pos[1] *= liveHeightScale;
				com.pos[2] = kSfAnkleZ + (com.pos[2] - kSfAnkleZ) * liveHeightScale;
			}

			// Stage 1: Apply OffsetRootBone Rotation Decoupling (updated before per-slot OrientationWarping
			// in SelectAndSampleClips; commutes identically with Z-axis per-slot orientation warp).
			const bool isIdleClip = (activeClip.gait == Matching::ClipGait::kIdle);
			const bool isIdleOrStopping = isIdleClip || activeClip.isStop;
			const float offsetRootCw = a_sampled.offsetRootCw;
			const float postVisualHeading = a_sampled.postVisualHeading;
			const float orientWarpCw = a_sampled.orientWarpCw;
			if (comOzzIndex < displayedPose.size()) {
				offsetRoot.ApplyToPose(displayedPose, static_cast<int>(comOzzIndex));
			}

			// Stage 2a: OffsetRootBone XY Translation Decoupling (UE 5.8 Get_OffsetRootTranslationHalfLife).
			// Accumulate during active Stop braking (>= 0.20 m/s) to absorb braking speed mismatch, then
			// switch to kInterpolate with crisp idle/stop half-life so stops settle dead-center on capsule.
			const float speedGapMps = std::abs(a_query.actualSpeedXY - a_sampled.effectiveRootSpeed);
			const bool isTurn180 = activeClip.isTurn && activeClip.isTurn180;
			const bool activeStopBrake = activeClip.isStop && a_query.actualSpeedXY >= 0.20f;
			const bool accumulatePosOffset = !isTurn180 && (
				a_sampled.effectiveReversal || activeClip.isTurn || activeClip.isStart ||
				activeStopBrake || activeClip.isTransition ||
				(speedGapMps > 0.35f && a_query.actualSpeedXY > 0.25f));
			const bool allowWidePosOffset = !isTurn180 && (
				a_sampled.effectiveReversal || activeClip.isTurn || activeClip.isStart || activeStopBrake);
			const float offsetRootPosM = offsetRoot.UpdateTranslation(
				a_ctx.capsulePos.x, a_ctx.capsulePos.y,
				a_sampled.effectiveRootSpeed, 1.0f,  // already per-slot rate-scaled
				accumulatePosOffset ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
				allowWidePosOffset, a_dt, a_feelCfg.offsetRoot,
				isIdleOrStopping);
			if (comOzzIndex < displayedPose.size()) {
				offsetRoot.ApplyTranslationToPose(displayedPose, static_cast<int>(comOzzIndex), a_ctx.headingRad);
			}

			// Stage 2b: Additive Banking/Acceleration Leans + Head/Chest Look-Ahead.
			// Masked by UE 5.8's baked `disable_additiveleans` curve + turn-apex damping when `enable_warping == 0`
			// so sharp Turn_090/Turn_180 clips never double-lean on top of their authored torso tilt.
			auto leanCfg = a_feelCfg.leanAndLook;
			if (a_ctx.isSneaking) {
				constexpr float kCrouchLeanScale = 0.25f;
				leanCfg.maxBankRollRad *= kCrouchLeanScale;
				leanCfg.maxAccelPitchRad *= kCrouchLeanScale;
				leanCfg.maxBrakePitchRad *= kCrouchLeanScale;
				leanCfg.mocapLatBaseGain *= kCrouchLeanScale;
				leanCfg.mocapLatSpeedGain *= kCrouchLeanScale;
				leanCfg.mocapLonAccelGain *= kCrouchLeanScale;
			}
			float leanWeight = std::clamp(1.0f - a_sampled.disableAdditiveLeans, 0.0f, 1.0f);
			if (activeClip.isTurn) {
				const float turnFloor = activeClip.isTurn180 ? 0.15f : 0.25f;
				const float turnCap = turnFloor + (1.0f - turnFloor) * std::clamp(a_sampled.enableWarping, 0.0f, 1.0f);
				leanWeight = std::min(leanWeight, turnCap);
			}
			const float postDesiredWorldYaw = a_sampled.hasMoveInput ? a_sampled.desiredWorldYaw : postVisualHeading;
			leanAndLook.UpdateAndApply(
				displayedPose, upperBodyChain, postVisualHeading,
				trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
				a_ctx.cameraYawRad, a_ctx.cameraPitchRad, postDesiredWorldYaw,
				a_sampled.hasMoveInput, a_dt, leanCfg,
				leanLib.IsReady() ? &leanLib : nullptr,
				leanWeight);

			// Stage 2c: Adaptive Spacesuit Arm Clearance.
			armClearance.UpdateAndApply(displayedPose, armClearanceChain, a_ctx.isWearingSpacesuit, a_dt);

			// Stage 3: Unified Stride Warping + World-Space Foot-Lock IK + Native Starfield TerrainProbe.
			FootLockController::DebugState ikDbg{};
			if (a_ctx.hasPreRoot && leftLegChain.Valid() && rightLegChain.Valid()) {
				FootLockController::Config ikCfg{};
				ikCfg.isSlopeClip = (activeClip.slopeDir != 0);
				if (isTurn180) {
					ikCfg.minStrideScale = 1.0f;
					ikCfg.maxStrideScale = 1.0f;
				} else if (activeClip.isStop || activeClip.isStanceTransition ||
				           activeClip.gait == Matching::ClipGait::kIdle ||
				           activeClip.gait == Matching::ClipGait::kStandTurn) {
					ikCfg.maxStrideScale = 1.0f;
				}
				if (activeClip.isIdleBreak || activeClip.isStanceTransition) {
					ikCfg.lockStrength = 0.0f;
				} else if ((activeClip.isStop || activeClip.isTurn) && a_query.actualSpeedXY > 1.40f) {
					ikCfg.lockStrength = std::clamp((2.80f - a_query.actualSpeedXY) / 1.40f, 0.0f, 1.0f);
				}

				const LegFkSnapshot preL = ComputeLegFk(displayedPose, leftLegChain);
				const LegFkSnapshot preR = ComputeLegFk(displayedPose, rightLegChain);

				TerrainInput terrain{};
				if (a_ctx.terrainProbeAllowed && a_ctx.player) {
					if (void* physWorld = StarfieldTerrainProbe::ResolvePhysicsWorld(a_ctx.player)) {
						const RigMath::Vec3 footWL = RigMath::TransformPoint(a_ctx.preRoot, preL.footPos);
						const RigMath::Vec3 footWR = RigMath::TransformPoint(a_ctx.preRoot, preR.footPos);
						const RigMath::Vec3 probeL{ footWL.x, footWL.y, a_ctx.preRoot.pos.z };
						const RigMath::Vec3 probeR{ footWR.x, footWR.y, a_ctx.preRoot.pos.z };
						const TerrainProbeHit hitL = StarfieldTerrainProbe::CastFootRay(a_ctx.player, physWorld, probeL);
						const TerrainProbeHit hitR = StarfieldTerrainProbe::CastFootRay(a_ctx.player, physWorld, probeR);

						auto toLocalSample = [&](const RigMath::Vec3& a_probeW, const TerrainProbeHit& a_hit) noexcept {
							TerrainFootSample s{};
							if (!a_hit.valid) return s;
							const RigMath::Vec3 hitLocal = RigMath::InversePoint(
								a_ctx.preRoot, { a_probeW.x, a_probeW.y, a_hit.groundWorldZ });
							s.valid = true;
							s.groundLocalZ = hitLocal.z;
							s.normalLocal = ik_detail::Normalize({
								RigMath::Dot(a_hit.normalWorld, a_ctx.preRoot.row0),
								RigMath::Dot(a_hit.normalWorld, a_ctx.preRoot.row1),
								RigMath::Dot(a_hit.normalWorld, a_ctx.preRoot.row2),
							}, { 0.0f, 0.0f, 1.0f });
							return s;
						};
						terrain.left = toLocalSample(probeL, hitL);
						terrain.right = toLocalSample(probeR, hitR);

						if (hitL.valid && hitR.valid) {
							lastGroundNormalWorld = ik_detail::Normalize(hitL.normalWorld + hitR.normalWorld, { 0.0f, 0.0f, 1.0f });
							hasLastGroundNormal = true;
						} else if (hitL.valid) {
							lastGroundNormalWorld = hitL.normalWorld;
							hasLastGroundNormal = true;
						} else if (hitR.valid) {
							lastGroundNormalWorld = hitR.normalWorld;
							hasLastGroundNormal = true;
						}

						if (!loggedTerrainDiag && (hitL.valid || hitR.valid)) {
							loggedTerrainDiag = true;
							REX::INFO("[TerrainIK] Native Starfield CastFootIKRay active (L={:.3f}m nZ={:.2f}, R={:.3f}m nZ={:.2f})",
								terrain.left.valid ? terrain.left.groundLocalZ : 0.0f,
								terrain.left.valid ? terrain.left.normalLocal.z : 1.0f,
								terrain.right.valid ? terrain.right.groundLocalZ : 0.0f,
								terrain.right.valid ? terrain.right.normalLocal.z : 1.0f);
						}
					}
				}

				RigMath::Vec3 strideDirLocal{ std::sin(offsetRootCw), std::cos(offsetRootCw), 0.0f };
				if (a_query.actualSpeedXY > 0.35f) {
					Math::WorldDeltaToActorLocal(
						trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
						a_ctx.headingRad, strideDirLocal.x, strideDirLocal.y);
				}

				ikDbg = footLock.Apply(
					displayedPose, leftLegChain, rightLegChain, a_ctx.preRoot,
					a_sampled.contactL, a_sampled.contactR,
					a_query.actualSpeedXY, a_sampled.effectiveRootSpeed,
					a_dt, ikCfg, strideDirLocal, terrain, &preL, &preR);
			}

			if (!loggedIdleDiag && a_query.actualSpeedXY < 0.15f && !inertializer.IsActive()) {
				loggedIdleDiag = true;
				CaptureLivePose(a_localBuf);
				LogPoseSnapshot("FirstSteadyIdle", a_localBuf, a_modelNode);
			} else if (!loggedRunDiag && a_query.actualSpeedXY > 3.2f) {
				loggedRunDiag = true;
				CaptureLivePose(a_localBuf);
				LogPoseSnapshot("FirstSteadyRun", a_localBuf, a_modelNode);
				REX::INFO("[PoseDiag]   GASP Warp: offsetRoot={:+.1f}d offPos={:.1f}cm orientWarp={:+.1f}d mocapLean=({:+.2f},{:+.2f}) lookYaw={:+.1f}d lookPitch={:+.1f}d stride={:.2f}x | FootLock: wL={:.2f}({}) wR={:.2f}({})",
					offsetRootCw * Math::kRadToDeg,
					offsetRootPosM * 100.0f,
					orientWarpCw * Math::kRadToDeg,
					leanAndLook.MocapLeanX(),
					leanAndLook.MocapLeanY(),
					leanAndLook.LookYawCwRad() * Math::kRadToDeg,
					leanAndLook.LookPitchRad() * Math::kRadToDeg,
					ikDbg.strideScale,
					ikDbg.lockWeightL, ikDbg.lockedL ? "L" : "U",
					ikDbg.lockWeightR, ikDbg.lockedR ? "L" : "U");
			}

			inertializer.RecordFinalDisplayedPose(
				displayedPose, a_dt, binding.drivenOzzIndices.data(), binding.drivenOzzIndices.size());
			wasActiveLastFrame = true;
			StampDisplayedPose(a_modelNode, a_localBuf);

			// Stage 4: GASP-synced contact-edge footstep detection (emitted after releasing _impl->lock).
			auto& footAudio = Audio::FootstepAudioBridge::GetSingleton();
			footAudio.SetLocomotionActive(true);
			if (footAudio.IsEnabled() && a_ctx.player) {
				const bool isSprintStep = (activeClip.gait == Matching::ClipGait::kSprint);
				const bool isActionStep = activeClip.isStart || activeClip.isStop || activeClip.isTurn;
				const bool isIdleSpecial = (activeClip.gait == Matching::ClipGait::kIdle) ||
				                           activeClip.isIdleBreak || activeClip.isStanceTransition;
				return footstepCtrl.Update(
					a_sampled.contactL, a_sampled.contactR, a_query.actualSpeedXY, a_dt,
					a_ctx.isSneaking, isSprintStep, isActionStep, isIdleSpecial);
			}
			return Audio::FootstepKind::kNone;
		}
	};

	LocomotionDriver::LocomotionDriver() :
		_impl(std::make_unique<Impl>())
	{}

	LocomotionDriver::~LocomotionDriver() = default;

	LocomotionDriver& LocomotionDriver::GetSingleton()
	{
		static LocomotionDriver instance;
		return instance;
	}

	bool LocomotionDriver::LoadDefaultDatabase()
	{
		const auto pluginDir = GetPluginDirectory();
		if (pluginDir.empty()) {
			REX::ERROR("[Locomotion] Could not resolve plugin DLL directory");
			return false;
		}
		const auto mmdbPath = pluginDir / "OSF" / "Locomotion" / "gasp_holstered" / "holstered.mmdb";
		return LoadDatabaseFrom(mmdbPath);
	}

	bool LocomotionDriver::LoadDatabaseFrom(const std::filesystem::path& a_mmdbPath)
	{
		std::scoped_lock l{ _impl->lock };
		_impl->loaded.store(false, std::memory_order_release);

		std::string err;
		Matching::MotionDatabase newDb;
		if (!newDb.LoadFromFile(a_mmdbPath, err)) {
			REX::ERROR("[Locomotion] Failed to load '{}': {}", a_mmdbPath.string(), err);
			return false;
		}

		std::vector<std::string> relPaths;
		relPaths.reserve(newDb.clips.size());
		for (const auto& c : newDb.clips) {
			relPaths.push_back(c.glbRelPath);
		}

		ClipLibrary newClips;
		if (!LoadClipLibrary(newDb.rootDir, relPaths, newClips, err)) {
			REX::ERROR("[Locomotion] Failed to load GLB clip library from '{}': {}", newDb.rootDir.string(), err);
			return false;
		}

		_impl->db = std::move(newDb);
		_impl->clips = std::move(newClips);

		const int numJoints = _impl->clips.NumJoints();
		const auto numSoaJoints = static_cast<std::size_t>(_impl->clips.skeleton->num_soa_joints());
		for (auto& ctx : _impl->samplingCtxs) ctx.Resize(numJoints);
		for (auto& soa : _impl->slotSoa) soa.resize(numSoaJoints);
		_impl->blendedSoa.resize(numSoaJoints);
		_impl->livePose.resize(static_cast<std::size_t>(numJoints));
		_impl->targetPose.resize(static_cast<std::size_t>(numJoints));
		_impl->displayedPose.resize(static_cast<std::size_t>(numJoints));
		_impl->blendStack.Reset();
		_impl->inertializer.Resize(static_cast<std::size_t>(numJoints));

		_impl->ozzJointByLower.clear();
		_impl->comOzzIndex = UINT16_MAX;
		const auto names = _impl->clips.skeleton->joint_names();
		for (int i = 0; i < numJoints; ++i) {
			const auto lower = Math::ToLower(names[i]);
			_impl->ozzJointByLower[lower] = static_cast<std::uint16_t>(i);
			if (lower == "com") {
				_impl->comOzzIndex = static_cast<std::uint16_t>(i);
			}
		}

		auto findJoint = [&](const char* a_name) -> int {
			const auto it = _impl->ozzJointByLower.find(a_name);
			return it != _impl->ozzJointByLower.end() ? static_cast<int>(it->second) : -1;
		};
		_impl->leftLegChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.thigh = findJoint("l_thigh"),
			.calf = findJoint("l_calf"),
			.foot = findJoint("l_foot"),
		};
		_impl->rightLegChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.thigh = findJoint("r_thigh"),
			.calf = findJoint("r_calf"),
			.foot = findJoint("r_foot"),
		};
		_impl->spineChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.spine = {
				findJoint("c_spine"),
				findJoint("c_spine1"),
				findJoint("c_spine2"),
				findJoint("c_chest"),
			},
		};
		_impl->upperBodyChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.spine = _impl->spineChain.spine,
			.head = {
				findJoint("c_neck"),
				findJoint("c_neck1"),
				findJoint("c_head"),
			},
		};
		_impl->armClearanceChain = {
			.com = findJoint("com"),
			.spine = _impl->spineChain.spine,
			.lClavicle = findJoint("l_clavicle"),
			.lBiceps = findJoint("l_biceps"),
			.lForearm = findJoint("l_forearm"),
			.rClavicle = findJoint("r_clavicle"),
			.rBiceps = findJoint("r_biceps"),
			.rForearm = findJoint("r_forearm"),
		};
		if (_impl->armClearanceChain.Valid()) {
			float bindW[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
			const auto comIdx = static_cast<std::size_t>(_impl->armClearanceChain.com);
			if (comIdx < _impl->clips.restPose.size()) {
				for (int k = 0; k < 4; ++k) bindW[k] = _impl->clips.restPose[comIdx].rot[k];
			}
			for (int idx : _impl->armClearanceChain.spine) {
				if (idx >= 0 && static_cast<std::size_t>(idx) < _impl->clips.restPose.size()) {
					float nextW[4];
					Matching::detail::QuatMul(bindW, _impl->clips.restPose[static_cast<std::size_t>(idx)].rot, nextW);
					for (int k = 0; k < 4; ++k) bindW[k] = nextW[k];
				}
			}
			for (int k = 0; k < 4; ++k) _impl->armClearanceChain.chestBindW[k] = bindW[k];
		}
		_impl->restLegSpan = 0.0f;
		if (_impl->leftLegChain.Valid()) {
			std::vector<Matching::InertialPoseJoint> restJoints(_impl->clips.restPose.size());
			for (std::size_t i = 0; i < _impl->clips.restPose.size(); ++i) {
				for (int k = 0; k < 3; ++k) restJoints[i].pos[k] = _impl->clips.restPose[i].pos[k];
				for (int k = 0; k < 4; ++k) restJoints[i].rot[k] = _impl->clips.restPose[i].rot[k];
			}
			_impl->restLegSpan = Impl::MeasureLegSpan(restJoints, _impl->leftLegChain);
		}
		_impl->offsetRoot.Reset();
		_impl->leanLib.Clear();
		{
			const auto leansPath = a_mmdbPath.parent_path() / "holstered_leans.mmlp";
			std::string leanErr;
			if (_impl->leanLib.LoadFromFile(leansPath, leanErr)) {
				std::vector<std::string> ozzNames;
				ozzNames.reserve(static_cast<std::size_t>(numJoints));
				for (int i = 0; i < numJoints; ++i) {
					ozzNames.emplace_back(names[i]);
				}
				const auto bound = _impl->leanLib.BindSkeleton(ozzNames);
				REX::INFO("[Locomotion] Loaded additive leans '{}' ({} poses, {}/{} upper-body bones bound)",
					leansPath.filename().string(), AdditiveLeanLibrary::kPoseCount, bound, _impl->leanLib.BoneCount());
			} else {
				REX::INFO("[Locomotion] Additive lean poses '{}' not loaded ({}); using procedural banking fallback",
					leansPath.filename().string(), leanErr);
			}
		}
		_impl->leanAndLook.Reset();
		_impl->armClearance.Reset();
		_impl->footLock.Reset();
		_impl->footstepCtrl.Reset();
		_impl->turnPhase.Reset();
		_impl->idleBreak.Configure(_impl->db, static_cast<std::uint32_t>(GetTickCount64() ^ 0x5A17E3C1u));
		_impl->standToCrouchClip = -1;
		_impl->crouchToStandClip = -1;
		for (std::size_t i = 0; i < _impl->db.clips.size(); ++i) {
			const auto& c = _impl->db.clips[i];
			if (c.isStanceTransition) {
				if (c.isCrouch) _impl->standToCrouchClip = static_cast<std::int32_t>(i);
				else _impl->crouchToStandClip = static_cast<std::int32_t>(i);
			}
		}

		_impl->binding.Invalidate();
		_impl->mode = DriveMode::kInactive;
		_impl->currentClip = -1;
		_impl->loaded.store(true, std::memory_order_release);

		REX::INFO("[Locomotion] Loaded '{}' ({} clips [{} idle breaks], {} frames, {} joints)",
			a_mmdbPath.string(), _impl->db.clips.size(), _impl->idleBreak.BreakClipCount(), _impl->db.frames.size(), numJoints);
		return true;
	}

	void LocomotionDriver::SetEnabled(bool a_enabled) noexcept
	{
		_impl->enabled.store(a_enabled, std::memory_order_relaxed);
	}

	bool LocomotionDriver::IsEnabled() const noexcept
	{
		return _impl->enabled.load(std::memory_order_relaxed);
	}

	bool LocomotionDriver::IsLoaded() const noexcept
	{
		return _impl->loaded.load(std::memory_order_acquire);
	}

	void LocomotionDriver::OnWorldReset()
	{
		std::scoped_lock l{ _impl->lock };
		Movement::DirectionalController::GetSingleton().SetSmoothMoverAllowed(false);
		_impl->binding.Invalidate();
		_impl->trajectory.Reset();
		_impl->turnPhase.Reset();
		_impl->blendStack.Reset();
		_impl->inertializer.Reset();
		_impl->offsetRoot.Reset();
		_impl->leanAndLook.Reset();
		_impl->armClearance.Reset();
		_impl->footLock.Reset();
		_impl->footstepCtrl.Reset();
		_impl->idleBreak.Reset();
		_impl->mode = DriveMode::kInactive;
		_impl->currentClip = -1;
		_impl->localTimeSec = 0.0f;
		_impl->playRate = 1.0f;
		_impl->lastFrameSec = -1.0;
		_impl->lastSearchSec = -1.0;
		_impl->lastSwitchSec = -1.0;
		_impl->lastInputChangeNs = 0;
		_impl->dtSmoother.Reset();
		_impl->zeroInputSinceSec = -1.0;
		_impl->stopDebouncePending = false;
		_impl->prevEffectiveSprint = false;
		_impl->prevWalkMode = false;
		_impl->prevIsSneaking = false;
		_impl->prevSustainedCut90 = false;
		_impl->prevEffectiveReversal = false;
		_impl->prevIsMoving = false;
		_impl->zHistCount = 0;
		_impl->zHistHead = 0;
		_impl->airborneUntilSec = -1.0;
		_impl->hasEngineFrameStamp = false;
		_impl->hasPrevLiveFk = false;
		_impl->wasActiveLastFrame = false;
		_impl->yieldLogCount = 0;
		_impl->rebindLogCount = 0;
		_impl->loggedIdleDiag = false;
		_impl->loggedRunDiag = false;
		_impl->loggedTerrainDiag = false;
		_impl->smoothedSlopeRad = 0.0f;
		_impl->slopeState = 0;
		_impl->lastGroundNormalWorld = { 0.0f, 0.0f, 1.0f };
		_impl->hasLastGroundNormal = false;
		_impl->heightScaleComputed = false;
		_impl->liveHeightScale = 1.0f;
	}

	DriverStatus LocomotionDriver::PreComposeUpdate(RE::BGSModelNode* a_modelNode, const FrameContext& a_ctx)
	{
		DriverStatus status{};
		Audio::FootstepKind pendingFootstep = Audio::FootstepKind::kNone;
		{
			std::scoped_lock l{ _impl->lock };
			status.loaded = _impl->loaded.load(std::memory_order_relaxed);
			status.enabled = _impl->enabled.load(std::memory_order_relaxed);
			if (!status.loaded || !a_modelNode || !_impl->EnsureBound(a_modelNode)) {
				Movement::DirectionalController::GetSingleton().SetSmoothMoverAllowed(false);
				Audio::FootstepAudioBridge::GetSingleton().SetLocomotionActive(false);
				return status;
			}

			float* localBuf = reinterpret_cast<float*>(a_modelNode->rig->local->data);
			if (a_ctx.isPaused) {
				_impl->RestampCached(a_modelNode, localBuf, status);
				return status;
			}

			float clampedDt = 1.0f / 60.0f;
			bool sustainedFallOrBoost = false;
			bool airborne = false;
			if (!_impl->AdvanceClockAndAirborne(a_ctx, clampedDt, sustainedFallOrBoost, airborne)) {
				_impl->RestampCached(a_modelNode, localBuf, status);
				return status;
			}

			auto& dirCtrl = Movement::DirectionalController::GetSingleton();
			const bool inReversalPivot = dirCtrl.InReversalPivot();
			const float committedTurnSign = dirCtrl.CommittedTurnSign();
			const bool walkMode = dirCtrl.IsWalkMode();
			const float rawMoveMag = Math::FastHypot(a_ctx.input.moveX, a_ctx.input.moveY);
			const bool effectiveSprint = !a_ctx.isSneaking && (rawMoveMag > 0.08f) &&
			                             (a_ctx.isSprinting || a_ctx.input.sprintHeld || dirCtrl.IsSprinting());
			const float preVisualHeading = (_impl->mode == DriveMode::kActive)
				? _impl->offsetRoot.VisualWorldHeading(a_ctx.headingRad)
				: a_ctx.headingRad;

			Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(_impl->cachedFeelVersion, _impl->cachedFeel);
			const auto& feelCfg = _impl->cachedFeel;

			Matching::QueryFeatures query{};
			_impl->trajectory.UpdateHistory(
				a_ctx.nowSec, a_ctx.capsulePos.x, a_ctx.capsulePos.y,
				preVisualHeading, a_ctx.cameraYawRad, a_ctx.input.moveX, a_ctx.input.moveY,
				effectiveSprint, walkMode, query, feelCfg.trajectory,
				inReversalPivot, a_ctx.isSneaking, committedTurnSign);
			dirCtrl.UpdateCapsuleVelocity(_impl->trajectory.SmoothedVelX(), _impl->trajectory.SmoothedVelY());
			query.slopeState = _impl->UpdateSlopeGrade(a_ctx, clampedDt, airborne);

			const bool wantsActive =
				status.enabled &&
				a_ctx.cameraState == RE::CameraState::kThirdPerson &&
				!a_ctx.isFirstPerson &&
				a_ctx.weaponState == 0 &&
				!a_ctx.isSittingOrSleeping &&
				!a_ctx.input.drawHeld &&
				!a_ctx.input.jumpHeld &&
				!a_ctx.input.activateHeld &&
				!a_ctx.osfBlocksLocomotion &&
				!airborne;
			dirCtrl.SetSneaking(a_ctx.isSneaking);
			dirCtrl.SetSmoothMoverAllowed(wantsActive);

			if (!wantsActive) {
				_impl->HandleYieldAndRelease(a_modelNode, localBuf, a_ctx, clampedDt, sustainedFallOrBoost, query, status);
				return status;
			}

			Impl::SampledFrame sampled{};
			if (!_impl->SelectAndSampleClips(
					a_modelNode, localBuf, a_ctx, clampedDt, rawMoveMag,
					effectiveSprint, walkMode, inReversalPivot, preVisualHeading,
					feelCfg, query, sampled)) {
				return status;
			}

			pendingFootstep = _impl->ApplyPoseWarpingAndIK(
				a_modelNode, localBuf, a_ctx, clampedDt, feelCfg, query, sampled);

			status.active = true;
			status.clipIndex = static_cast<std::int16_t>(_impl->currentClip);
			status.localFrame = _impl->localTimeSec * _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].fps;
			status.playRate = _impl->playRate;
		}

		// Dispatch native BGSFootstepManager event outside _impl->lock so our mutex is never held
		// across Starfield's audio/decal systems or at risk of lock-order inversion.
		if (pendingFootstep != Audio::FootstepKind::kNone && a_ctx.player) {
			Audio::FootstepAudioBridge::GetSingleton().EmitFootstep(a_ctx.player, pendingFootstep);
		}
		return status;
	}
}
