#include "Animation/LocomotionDriver.h"

#include "Animation/BlendStack.h"
#include "Animation/ClipLoader.h"
#include "Animation/FootLockIK.h"
#include "Animation/PoseWarping.h"
#include "Animation/TerrainProbe.h"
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

		std::string ToLower(std::string_view a_s)
		{
			std::string out{ a_s };
			for (auto& c : out) {
				if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
			}
			return out;
		}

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
		OrientationWarper              orientWarper;
		AdditiveLeanLibrary            leanLib;
		AdditiveLeanAndLookController  leanAndLook;
		ArmClearanceController         armClearance;
		FootLockController             footLock;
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
		std::array<float, 4> dtRing{ 1.0f / 60.0f, 1.0f / 60.0f, 1.0f / 60.0f, 1.0f / 60.0f };
		std::size_t          dtRingCount = 0;
		std::size_t          dtRingHead = 0;

		// 45ms stop-debounce bridges quick W<->S key swaps without eating the visible Stop braking plant.
		double        zeroInputSinceSec = -1.0;
		bool          stopDebouncePending = false;
		bool          prevEffectiveSprint = false;
		bool          prevWalkMode = false;
		bool          prevIsSneaking = false;
		bool          prevSustainedCut90 = false;
		bool          prevEffectiveReversal = false;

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
				const auto lower = ToLower(rawName);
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
				lowerScratch.assign(rawName);
				for (auto& ch : lowerScratch) {
					if (ch >= 'A' && ch <= 'Z') ch = static_cast<char>(ch - 'A' + 'a');
				}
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
			const auto lower = ToLower(names[i]);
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
		_impl->orientWarper.Reset();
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
		_impl->orientWarper.Reset();
		_impl->leanAndLook.Reset();
		_impl->armClearance.Reset();
		_impl->footLock.Reset();
		_impl->idleBreak.Reset();
		_impl->mode = DriveMode::kInactive;
		_impl->currentClip = -1;
		_impl->localTimeSec = 0.0f;
		_impl->playRate = 1.0f;
		_impl->lastFrameSec = -1.0;
		_impl->lastSearchSec = -1.0;
		_impl->lastSwitchSec = -1.0;
		_impl->lastInputChangeNs = 0;
		_impl->dtRingCount = 0;
		_impl->dtRingHead = 0;
		_impl->zeroInputSinceSec = -1.0;
		_impl->stopDebouncePending = false;
		_impl->prevEffectiveSprint = false;
		_impl->prevWalkMode = false;
		_impl->prevIsSneaking = false;
		_impl->prevSustainedCut90 = false;
		_impl->prevEffectiveReversal = false;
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
		std::scoped_lock l{ _impl->lock };
		DriverStatus status{};
		status.loaded = _impl->loaded.load(std::memory_order_relaxed);
		status.enabled = _impl->enabled.load(std::memory_order_relaxed);
		if (!status.loaded || !a_modelNode || !_impl->EnsureBound(a_modelNode)) {
			Movement::DirectionalController::GetSingleton().SetSmoothMoverAllowed(false);
			return status;
		}

		float* localBuf = reinterpret_cast<float*>(a_modelNode->rig->local->data);

		auto restampCached = [&]() noexcept {
			if (_impl->mode != DriveMode::kInactive) {
				_impl->StampDisplayedPose(a_modelNode, localBuf);
				status.active = true;
				status.clipIndex = static_cast<std::int16_t>(_impl->currentClip);
				if (_impl->currentClip >= 0 && static_cast<std::size_t>(_impl->currentClip) < _impl->db.clips.size()) {
					status.localFrame = _impl->localTimeSec * _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].fps;
				}
				status.playRate = _impl->playRate;
			}
		};

		// Paused menus/overlays: re-stamp cached displayed pose without advancing clocks (zero vanilla flash!).
		if (a_ctx.isPaused) {
			restampCached();
			return status;
		}

		// Exact engine frameStamp dedup (proven at BGSModelNode compose 0x142be9460) + wall-clock guard:
		// prevents duplicate same-frame shadow/reflection passes OR out-of-order worker thread timestamps
		// from double-advancing animation or overwriting livePose with our own stamped output!
		const bool sameEngineFrame =
			a_ctx.hasEngineFrameStamp && _impl->hasEngineFrameStamp &&
			(a_ctx.engineFrameStamp == _impl->lastEngineFrameStamp);
		const bool tooSoonOrOutOfOrder =
			(_impl->lastFrameSec >= 0.0) && ((a_ctx.nowSec - _impl->lastFrameSec) < 0.002);
		if (sameEngineFrame || tooSoonOrOutOfOrder) {
			restampCached();
			return status;
		}

		const float dt = (_impl->lastFrameSec >= 0.0) ? static_cast<float>(a_ctx.nowSec - _impl->lastFrameSec) : 0.0f;
		const float rawDt = (dt > 0.0f && dt < 0.25f) ? dt : (1.0f / 60.0f);
		_impl->lastFrameSec = a_ctx.nowSec;
		if (a_ctx.hasEngineFrameStamp) {
			_impl->lastEngineFrameStamp = a_ctx.engineFrameStamp;
			_impl->hasEngineFrameStamp = true;
		}

		// Smooth alternating wall-clock pacing jitter to match Starfield's uniform frame step.
		float simDt = rawDt;
		if (rawDt >= 0.002f && rawDt <= 0.10f) {
			_impl->dtRing[_impl->dtRingHead] = rawDt;
			_impl->dtRingHead = (_impl->dtRingHead + 1) % _impl->dtRing.size();
			if (_impl->dtRingCount < _impl->dtRing.size()) ++_impl->dtRingCount;
			float sum = 0.0f;
			for (std::size_t i = 0; i < _impl->dtRingCount; ++i) sum += _impl->dtRing[i];
			simDt = sum / static_cast<float>(_impl->dtRingCount);
		}
		const float clampedDt = simDt;

		// Terrain-safe airborne / falling detector:
		//   1. Native Starfield `bInJumpState` graph variable (jumps & Havok falling states).
		//   2. Sustained 140ms rolling elevation change (> 40 cm drop or > 55 cm boostpack launch) —
		//      NEVER false-triggers on 2-25 cm stairs, curbs, rocks, or 35-deg ramps at 120 FPS!
		bool sustainedFallOrBoost = false;
		{
			if (_impl->zHistCount > 0) {
				const std::size_t prevIdx = (_impl->zHistHead + _impl->zHistory.size() - 1) % _impl->zHistory.size();
				const auto& prevS = _impl->zHistory[prevIdx];
				if ((a_ctx.nowSec - prevS.t) > 0.5 || std::abs(a_ctx.capsulePos.z - prevS.z) > 2.5f) {
					_impl->zHistCount = 0;
				}
			}
			_impl->zHistory[_impl->zHistHead] = { a_ctx.nowSec, a_ctx.capsulePos.z };
			_impl->zHistHead = (_impl->zHistHead + 1) % _impl->zHistory.size();
			if (_impl->zHistCount < _impl->zHistory.size()) ++_impl->zHistCount;

			const double targetT = a_ctx.nowSec - 0.14;
			for (std::size_t age = 1; age < _impl->zHistCount; ++age) {
				const std::size_t idx = (_impl->zHistHead + _impl->zHistory.size() - 1 - age) % _impl->zHistory.size();
				const auto& oldS = _impl->zHistory[idx];
				if (oldS.t <= targetT) {
					const float dz = a_ctx.capsulePos.z - oldS.z;
					if (dz < -0.40f || dz > 0.55f) {
						sustainedFallOrBoost = true;
					}
					break;
				}
			}
		}
		if (a_ctx.inJumpState || sustainedFallOrBoost) {
			_impl->airborneUntilSec = a_ctx.nowSec + 0.14;
		}
		const bool airborne = a_ctx.inJumpState || sustainedFallOrBoost || (a_ctx.nowSec < _impl->airborneUntilSec);

		// Always update capsule trajectory history in visual root (OffsetRootBone) space
		// matching UE 5.8 GASP's GetOffsetRootTransform() PoseSearch query convention.
		// Future 36-substep rollout is deferred until a Turn_180 cancel check or MotionMatcher::Search needs it!
		auto& dirCtrl = Movement::DirectionalController::GetSingleton();
		const bool inReversalPivot = dirCtrl.InReversalPivot();
		const float committedTurnSign = dirCtrl.CommittedTurnSign();
		const bool walkMode = dirCtrl.IsWalkMode();
		const float rawMoveMag = warp_detail::FastHypot(a_ctx.input.moveX, a_ctx.input.moveY);
		const bool effectiveSprint = !a_ctx.isSneaking && (rawMoveMag > 0.08f) &&
		                             (a_ctx.isSprinting || a_ctx.input.sprintHeld || dirCtrl.IsSprinting());
		const float preVisualHeading = (_impl->mode == DriveMode::kActive)
			? _impl->offsetRoot.VisualWorldHeading(a_ctx.headingRad)
			: a_ctx.headingRad;

		// Lock-free version-checked config refresh (zero mutex, zero copy on steady frames).
		Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(_impl->cachedFeelVersion, _impl->cachedFeel);
		const auto& feelCfg = _impl->cachedFeel;

		Matching::QueryFeatures query{};
		_impl->trajectory.UpdateHistory(
			a_ctx.nowSec,
			a_ctx.capsulePos.x,
			a_ctx.capsulePos.y,
			preVisualHeading,
			a_ctx.cameraYawRad,
			a_ctx.input.moveX,
			a_ctx.input.moveY,
			effectiveSprint,
			walkMode,
			query,
			feelCfg.trajectory,
			inReversalPivot,
			a_ctx.isSneaking,
			committedTurnSign);
		dirCtrl.UpdateCapsuleVelocity(
			_impl->trajectory.SmoothedVelX(), _impl->trajectory.SmoothedVelY());

		// Compute smooth signed travel slope grade (+ uphill, - downhill) from native Starfield
		// CastFootIKRay ground normal AND capsule elevation velocity (catches flat-tread staircases!).
		{
			const float vx = _impl->trajectory.SmoothedVelX();
			const float vy = _impl->trajectory.SmoothedVelY();
			const float spd = warp_detail::FastHypot(vx, vy);
			float rawSlopeRad = 0.0f;
			if (spd > 0.65f && !airborne) {
				const float dx = vx / spd;
				const float dy = vy / spd;
				float normalSlope = 0.0f;
				if (_impl->hasLastGroundNormal && _impl->lastGroundNormalWorld.z > 0.45f) {
					normalSlope = std::atan2(
						-(dx * _impl->lastGroundNormalWorld.x + dy * _impl->lastGroundNormalWorld.y),
						std::max(0.25f, _impl->lastGroundNormalWorld.z));
				}
				float capSlope = 0.0f;
				if (_impl->zHistCount >= 4) {
					const double targetT = a_ctx.nowSec - 0.22;
					for (std::size_t age = 1; age < _impl->zHistCount; ++age) {
						const std::size_t idx = (_impl->zHistHead + _impl->zHistory.size() - 1 - age) % _impl->zHistory.size();
						const auto& oldS = _impl->zHistory[idx];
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
				// Prefer exact surface normal on ramps; allow staircase elevation grade when treads are flat.
				rawSlopeRad = (std::abs(capSlope) > std::abs(normalSlope) && std::abs(capSlope) > 0.16f)
					? capSlope
					: normalSlope;
				rawSlopeRad = std::clamp(rawSlopeRad, -0.70f, 0.70f);
			}
			const float slopeAlpha = 1.0f - std::exp(-0.69314718f * clampedDt / 0.18f);
			_impl->smoothedSlopeRad += (rawSlopeRad - _impl->smoothedSlopeRad) * slopeAlpha;
			// Schmitt-trigger hysteresis (+-11 deg enter, +-6.3 deg exit) prevents slope flicker on bumps.
			if (_impl->slopeState == 0) {
				if (_impl->smoothedSlopeRad >= 0.19f) _impl->slopeState = 1;
				else if (_impl->smoothedSlopeRad <= -0.19f) _impl->slopeState = -1;
			} else if (_impl->slopeState > 0) {
				if (_impl->smoothedSlopeRad <= 0.11f) _impl->slopeState = 0;
			} else {
				if (_impl->smoothedSlopeRad >= -0.11f) _impl->slopeState = 0;
			}
			query.slopeState = _impl->slopeState;
		}

		// Strict gameplay yield gate (grounded holstered standing + crouching 3P).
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
			dirCtrl.ClearRootMotionDrive();
			if (_impl->wasActiveLastFrame && _impl->yieldLogCount < 40) {
				++_impl->yieldLogCount;
				const char* reason =
					!status.enabled ? "disabled(F6)" :
					(a_ctx.cameraState != RE::CameraState::kThirdPerson) ? "cameraState" :
					a_ctx.isFirstPerson ? "firstPerson" :
					(a_ctx.weaponState != 0) ? "weaponDrawn" :
					a_ctx.isSittingOrSleeping ? "sitting" :
					a_ctx.input.drawHeld ? "drawKey" :
					a_ctx.input.jumpHeld ? "jumpKey" :
					a_ctx.input.activateHeld ? "activateKey" :
					a_ctx.osfBlocksLocomotion ? "osfScene" :
					a_ctx.inJumpState ? "bInJumpState" :
					sustainedFallOrBoost ? "sustainedFall" : "airborneCooldown";
				REX::INFO("[Locomotion] Yield -> vanilla (reason={}, cam={}, ws={}, capZ={:.2f})",
					reason, a_ctx.cameraState, a_ctx.weaponState, a_ctx.capsulePos.z);
			}
			_impl->wasActiveLastFrame = false;
			_impl->prevIsSneaking = a_ctx.isSneaking;
			_impl->prevSustainedCut90 = false;
			_impl->prevEffectiveReversal = false;
			// Track live foot FK while inactive so future entry matches foot phase accurately.
			_impl->ComputeLiveFootFeatures(a_modelNode, a_ctx, clampedDt, query);
			_impl->offsetRoot.SyncCapsuleHeading(a_ctx.headingRad);
			_impl->offsetRoot.SyncCapsulePosition(a_ctx.capsulePos.x, a_ctx.capsulePos.y);

			if (_impl->mode == DriveMode::kActive) {
				// Pop-free Dead Blending release back to vanilla Starfield pose (~140ms) starting from
				// the exact last post-warped rendered pose recorded in inertializer!
				_impl->CaptureLivePose(localBuf);
				_impl->inertializer.TriggerTransition(_impl->livePose, 0.14f);
				_impl->blendStack.Reset();
				_impl->offsetRoot.Reset();
				_impl->offsetRoot.SyncCapsuleHeading(a_ctx.headingRad);
				_impl->offsetRoot.SyncCapsulePosition(a_ctx.capsulePos.x, a_ctx.capsulePos.y);
				_impl->orientWarper.Reset();
				_impl->leanAndLook.Reset();
				_impl->footLock.Reset();
				_impl->turnPhase.Reset();
				_impl->idleBreak.Reset();
				_impl->mode = DriveMode::kReleasing;
				_impl->currentClip = -1;
			} else if (_impl->mode == DriveMode::kReleasing) {
				_impl->CaptureLivePose(localBuf);
			}
			if (_impl->mode == DriveMode::kReleasing) {
				_impl->inertializer.Update(_impl->livePose, clampedDt, _impl->displayedPose);
				_impl->StampDisplayedPose(a_modelNode, localBuf);
				if (!_impl->inertializer.IsActive()) {
					_impl->mode = DriveMode::kInactive;
					_impl->inertializer.Reset();
				} else {
					status.active = true;
				}
			}
			return status;
		}

		// Populate foot/hips pose features for the motion matcher.
		if (_impl->mode == DriveMode::kActive && _impl->currentClip >= 0) {
			const auto& curClip = _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)];
			const std::uint32_t curF = static_cast<std::uint32_t>(std::clamp<int>(
				static_cast<int>(std::lround(_impl->localTimeSec * curClip.fps)),
				0, static_cast<int>(curClip.frameCount) - 1));
			const auto& mf = _impl->db.frames[curClip.startFrameIndex + curF];
			std::memcpy(query.lFootLocal, mf.lFootLocal, sizeof(query.lFootLocal));
			std::memcpy(query.rFootLocal, mf.rFootLocal, sizeof(query.rFootLocal));
			std::memcpy(query.lFootVel, mf.lFootVel, sizeof(query.lFootVel));
			std::memcpy(query.rFootVel, mf.rFootVel, sizeof(query.rFootVel));
			std::memcpy(query.hipsVel, mf.hipsVel, sizeof(query.hipsVel));
			_impl->hasPrevLiveFk = false;
		} else {
			_impl->ComputeLiveFootFeatures(a_modelNode, a_ctx, clampedDt, query);
		}

		// Advance all live BlendStack slots (primary + fading clips continue playing forward!).
		bool nearClipEnd = false;
		std::int32_t curLocalFrame = 0;
		if (_impl->mode == DriveMode::kActive && !_impl->blendStack.Empty()) {
			_impl->blendStack.Advance(clampedDt, _impl->playRate);
			if (const auto* primary = _impl->blendStack.PrimarySlot()) {
				_impl->currentClip = primary->clipIndex;
				_impl->localTimeSec = primary->localTimeSec;
				const auto& curClip = _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)];
				curLocalFrame = std::clamp<std::int32_t>(
					static_cast<std::int32_t>(std::lround(_impl->localTimeSec * curClip.fps)),
					0, static_cast<std::int32_t>(curClip.frameCount) - 1);
				if (!curClip.isLoop &&
				    (_impl->localTimeSec >= curClip.DurationSec() ||
				     curLocalFrame + 4 >= static_cast<std::int32_t>(curClip.frameCount))) {
					nearClipEnd = true;
				}
			}
		}

		const bool inputChanged = (a_ctx.input.lastChangeNs != _impl->lastInputChangeNs);
		_impl->lastInputChangeNs = a_ctx.input.lastChangeNs;

		// 65ms stop-debounce: bridges normal human W<->S finger-swap gaps (40-65ms) so we never
		// double-switch Loop -> Stop -> Turn_180, while SmoothMover already brakes at 0.0ms!
		const float moveMag = rawMoveMag;
		bool stopReady = false;
		if (moveMag <= 0.08f) {
			if (_impl->zeroInputSinceSec < 0.0) {
				_impl->zeroInputSinceSec = a_ctx.nowSec;
				if (query.actualSpeedXY > 0.85f) {
					_impl->stopDebouncePending = true;
				}
			}
			if (_impl->stopDebouncePending && (a_ctx.nowSec - _impl->zeroInputSinceSec) >= 0.065) {
				stopReady = true;
				_impl->stopDebouncePending = false;
			}
		} else {
			_impl->zeroInputSinceSec = -1.0;
			_impl->stopDebouncePending = false;
		}
		bool gaitChanged = false;
		if (moveMag > 0.08f) {
			gaitChanged = (effectiveSprint != _impl->prevEffectiveSprint) ||
			              (walkMode != _impl->prevWalkMode);
			_impl->prevEffectiveSprint = effectiveSprint;
			_impl->prevWalkMode = walkMode;
		} else if (!_impl->stopDebouncePending) {
			// Preserve remembered gait across brief < 45ms W -> (gap) -> D key-swap frames so
			// releasing W one frame before pressing D never triggers a false gaitChanged lockout.
			_impl->prevEffectiveSprint = false;
			_impl->prevWalkMode = false;
		}

		const bool curValid = (_impl->currentClip >= 0 && static_cast<std::size_t>(_impl->currentClip) < _impl->db.clips.size());
		const bool curIsStandIdleLoop = curValid &&
		                                !_impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].isCrouch &&
		                                (_impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].gait == Matching::ClipGait::kIdle) &&
		                                _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].isLoop &&
		                                !_impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].isIdleBreak;
		const bool curIsIdleBreak = curValid &&
		                            _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].isIdleBreak;
		const bool curIsStanceTrans = curValid &&
		                              _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].isStanceTransition;
		const bool curIsIdleOrStand = curValid &&
		    (_impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].gait == Matching::ClipGait::kIdle ||
		     _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].gait == Matching::ClipGait::kStandTurn ||
		     curIsStanceTrans);
		const bool curIsTurn180 = curValid &&
		                          _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].isTurn &&
		                          _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].isTurn180;
		std::uint32_t curTurn180LockEnd = 0u;
		if (curIsTurn180) {
			std::uint32_t lockStartUnused = 0u;
			Matching::MotionMatcher::Turn180LockWindow(
				_impl->db.clips[static_cast<std::size_t>(_impl->currentClip)],
				query,
				lockStartUnused,
				curTurn180LockEnd);
		}
		bool futurePredicted = false;
		if (curIsTurn180 && (moveMag > 0.08f)) {
			_impl->trajectory.PredictFuture(query);
			futurePredicted = true;
		}
		const bool turn180Cancelled = curIsTurn180 && (moveMag > 0.08f) &&
		                              Matching::MotionMatcher::IsTurn180Cancelled(
		                                  _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)],
		                                  query,
		                                  static_cast<std::uint32_t>(std::max(0, curLocalFrame)));
		const bool curCommittedTurn180 = curIsTurn180 && (moveMag > 0.08f) &&
		                                 (curLocalFrame <= static_cast<std::int32_t>(curTurn180LockEnd)) &&
		                                 !turn180Cancelled;
		const bool inputMoveChanged = inputChanged && (moveMag > 0.08f);
		const bool effectiveReversal = inReversalPivot || query.inReversal;
		const bool reversalTriggered = effectiveReversal && !_impl->prevEffectiveReversal;
		_impl->prevEffectiveReversal = effectiveReversal;
		const bool cut90Triggered = query.sustainedCut90 && !_impl->prevSustainedCut90;
		_impl->prevSustainedCut90 = query.sustainedCut90;

		const bool entering = (_impl->mode != DriveMode::kActive);
		const bool stanceChanged = !entering && (a_ctx.isSneaking != _impl->prevIsSneaking);
		_impl->prevIsSneaking = a_ctx.isSneaking;

		// Stationary Stand<->Crouch transition exit frame (Stand_to_Crouch settles pelZ=0.43m @ f=30;
		// Crouch_to_Stand settles pelZ=0.92m @ f=34) -> hand off smoothly to Crouch/Stand Idle_Loop!
		const std::int32_t stanceExitFrame = (curIsStanceTrans && _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].isCrouch) ? 32 : 34;
		const bool stanceTransDone = curIsStanceTrans && (curLocalFrame >= stanceExitFrame);
		const bool cancelIdleBreak = curIsIdleBreak && (moveMag > 0.08f || query.actualSpeedXY >= 0.25f || stanceChanged);
		const bool cancelStanceTrans = curIsStanceTrans && (moveMag > 0.08f || query.actualSpeedXY >= 0.30f || stanceChanged);

		bool switchedClip = false;
		// Stationary Stand <-> Crouch toggle: play the authored 1.0s Stand_to_Crouch / Crouch_to_Stand
		// transition clip directly from frame 0 (frame-0 interruptible by movement or re-toggle!).
		if (stanceChanged && moveMag <= 0.08f && query.actualSpeedXY < 0.35f) {
			const std::int32_t transIdx = a_ctx.isSneaking ? _impl->standToCrouchClip : _impl->crouchToStandClip;
			if (transIdx >= 0 && static_cast<std::size_t>(transIdx) < _impl->db.clips.size()) {
				_impl->currentClip = transIdx;
				_impl->localTimeSec = 0.0f;
				_impl->lastSwitchSec = a_ctx.nowSec;
				switchedClip = true;
				const auto& nextClip = _impl->db.clips[static_cast<std::size_t>(transIdx)];
				_impl->blendStack.PushClip(
					_impl->currentClip,
					0.0f,
					false,
					nextClip.DurationSec(),
					1.0f,
					0.14f);
				_impl->footLock.SoftReleasePins();
				_impl->idleBreak.Reset();
			}
		}

		// UE 5.8 Motion Matching Interrupt Mode:
		//   - True interrupts (enter, clip end, idle->start launch, stop release, 180-deg reversal,
		//     Walk/Run/Sprint gait toggle, Stand<->Crouch stance change, idle-break/stance cancel)
		//     force immediate switch (bypass continuation bonus).
		//   - While committed inside an active Turn_180 pivot, ignore mid-pivot gaitChanged (e.g.
		//     Starfield clearing IsSprinting near 0 m/s apex) and minor WASD overlaps so we never
		//     snap mid-plant into another Turn_180 variant; stop/stance/clip-end still interrupt!
		//   - Mid-run WASD steering adjustments (W <-> W+D <-> D) and sustained 90-deg cut latches
		//     search immediately while keeping continuation hysteresis so gentle adjustments glide!
		const bool forceImmediateSwitch =
			entering || nearClipEnd || stopReady || stanceChanged || stanceTransDone ||
			cancelIdleBreak || cancelStanceTrans || turn180Cancelled ||
			(!curCommittedTurn180 && (gaitChanged || reversalTriggered)) ||
			(inputMoveChanged && (curIsIdleOrStand || (effectiveReversal && !curCommittedTurn180)));
		const bool cooldownClear = (_impl->lastSwitchSec < 0.0) || ((a_ctx.nowSec - _impl->lastSwitchSec) >= 0.18);
		// While an Idle_Break or stationary Stand<->Crouch transition is playing undisturbed,
		// let it finish cleanly without periodic searches kicking it back to Idle_Loop.
		const bool holdSpecialClip = (curIsIdleBreak || curIsStanceTrans) && !forceImmediateSwitch && !inputMoveChanged && !cut90Triggered;
		const bool searchDue = !switchedClip && !holdSpecialClip && (
		                       forceImmediateSwitch || inputMoveChanged || cut90Triggered ||
		                       (!_impl->stopDebouncePending && cooldownClear &&
		                        (_impl->lastSearchSec < 0.0 || (a_ctx.nowSec - _impl->lastSearchSec) >= 0.08)));

		if (searchDue) {
			if (!futurePredicted) {
				_impl->trajectory.PredictFuture(query);
				futurePredicted = true;
			}
			_impl->lastSearchSec = a_ctx.nowSec;
			const auto match = Matching::MotionMatcher::Search(
				_impl->db,
				query,
				entering ? -1 : _impl->currentClip,
				entering ? 0 : curLocalFrame,
				/*a_forceImmediateSwitch=*/forceImmediateSwitch);

			if (entering || match.switched) {
				const bool wasIdle = !entering && curIsIdleOrStand;
				const bool wasIdleBreak = !entering && curIsIdleBreak;
				const bool wasStanceTrans = !entering && curIsStanceTrans;
				_impl->currentClip = static_cast<std::int32_t>(match.clipIndex);
				const auto& nextClip = _impl->db.clips[match.clipIndex];
				_impl->localTimeSec = static_cast<float>(match.localFrame) / std::max(nextClip.fps, 1.0f);
				_impl->lastSwitchSec = a_ctx.nowSec;
				switchedClip = true;

				// Fluid 170ms blend on 180-deg reversals (lands cleanly before the 240ms plant apex without
				// snapping high-speed sprint legs), 140ms on Stop / 90-deg cuts, 160ms on Start / Gait
				// Transition, 280ms smooth moving Stand<->Crouch crossfade, 320ms settle from Stand<->Crouch
				// into Idle_Loop, 450ms silky return from Idle_Break.
				float blendDur = 0.27f;
				if (entering) {
					blendDur = 0.05f;
				} else if (wasIdleBreak && moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
					blendDur = 0.45f;
				} else if (wasStanceTrans && moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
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
					blendDur = std::clamp(blendDur * feelCfg.blendScale, 0.08f, maxBlend);
				}
				if (!(nextClip.isTurn && nextClip.isTurn180)) {
					_impl->playRate = std::clamp(_impl->playRate, 0.84f, 1.18f);
				}
				_impl->blendStack.PushClip(
					_impl->currentClip,
					_impl->localTimeSec,
					nextClip.isLoop,
					nextClip.DurationSec(),
					_impl->playRate,
					blendDur);
			}
		}

		if (stanceChanged && _impl->stanceLogCount < 12) {
			++_impl->stanceLogCount;
			const char* clipName = (_impl->currentClip >= 0 && static_cast<std::size_t>(_impl->currentClip) < _impl->db.clips.size())
				? _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].name.c_str()
				: "<none>";
			const float clipFrame = (_impl->currentClip >= 0 && static_cast<std::size_t>(_impl->currentClip) < _impl->db.clips.size())
				? (_impl->localTimeSec * _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].fps)
				: 0.0f;
			REX::INFO("[Locomotion] Stance -> {} (spd={:.2f} m/s, clip='{}', f={:.1f})",
				a_ctx.isSneaking ? "CROUCH" : "STAND",
				query.actualSpeedXY,
				clipName,
				clipFrame);
		}

		// UE 5.8 GASP Idle Break timer: while steadily standing in Stand_Idle_Loop, trigger subtle
		// non-repeating weight-shift / glance variations with a smooth 480ms crossfade.
		if (!entering && !switchedClip) {
			std::int32_t breakClip = -1;
			if (_impl->idleBreak.Tick(curIsStandIdleLoop, moveMag > 0.08f, query.actualSpeedXY, clampedDt, breakClip)) {
				_impl->currentClip = breakClip;
				_impl->localTimeSec = 0.0f;
				_impl->lastSwitchSec = a_ctx.nowSec;
				switchedClip = true;
				const auto& nextClip = _impl->db.clips[static_cast<std::size_t>(breakClip)];
				_impl->blendStack.PushClip(
					_impl->currentClip,
					0.0f,
					false,
					nextClip.DurationSec(),
					1.0f,
					0.48f);
				_impl->footLock.SoftReleasePins();
			}
		}

		if (_impl->currentClip < 0 || _impl->blendStack.Empty()) {
			return status;
		}

		// Sample all active BlendStack slots concurrently into per-slot SoA buffers (preserving each slot's
		// ozz keyframe cursor cache!), blend features with identical C2 quintic weights, and SIMD-blend
		// multi-slot poses via ozz::animation::BlendingJob before unpacking ONCE to AoS!
		const auto& activeClip = _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)];
		ozz::animation::BlendingJob::Layer blendLayers[BlendStack::kMaxSlots]{};
		std::size_t singleSlotIdx = 0;
		std::size_t sampledCount = 0;

		float clipRootSpeed = 0.0f;
		float clipYawRateCcw = 0.0f;
		float clipDispX = 0.0f;
		float clipDispY = 0.0f;
		float contactL = 0.0f;
		float contactR = 0.0f;
		float featureWeightSum = 0.0f;

		const auto& slots = _impl->blendStack.Slots();
		for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
			const auto& slot = slots[slotIdx];
			if (!slot.active || slot.weight <= 1e-4f) continue;
			if (!_impl->SampleClipIntoSoa(slotIdx, slot.clipIndex, slot.localTimeSec, _impl->slotSoa[slotIdx])) {
				continue;
			}
			blendLayers[sampledCount].transform = ozz::make_span(_impl->slotSoa[slotIdx]);
			blendLayers[sampledCount].weight = slot.weight;
			singleSlotIdx = slotIdx;
			++sampledCount;

			const auto& sc = _impl->db.clips[static_cast<std::size_t>(slot.clipIndex)];
			const float ef = slot.localTimeSec * sc.fps;
			const auto  sf0 = static_cast<std::uint32_t>(
				std::clamp<int>(static_cast<int>(std::floor(ef)), 0, static_cast<int>(sc.frameCount) - 1));
			const std::uint32_t sf1 = sc.isLoop
				? ((sf0 + 1u) % sc.frameCount)
				: std::min<std::uint32_t>(sf0 + 1u, sc.frameCount - 1u);
			const float sfrac = std::clamp(ef - static_cast<float>(sf0), 0.0f, 1.0f);
			const auto& m0 = _impl->db.frames[sc.startFrameIndex + sf0];
			const auto& m1 = _impl->db.frames[sc.startFrameIndex + sf1];

			const float w = slot.weight;
			clipRootSpeed += (m0.rootSpeedXY + (m1.rootSpeedXY - m0.rootSpeedXY) * sfrac) * w;
			clipYawRateCcw += (m0.rootYawRate + (m1.rootYawRate - m0.rootYawRate) * sfrac) * w;
			clipDispX += (m0.trajPosXY[1][0] + (m1.trajPosXY[1][0] - m0.trajPosXY[1][0]) * sfrac) * w;
			clipDispY += (m0.trajPosXY[1][1] + (m1.trajPosXY[1][1] - m0.trajPosXY[1][1]) * sfrac) * w;
			contactL += (m0.contactL + (m1.contactL - m0.contactL) * sfrac) * w;
			contactR += (m0.contactR + (m1.contactR - m0.contactR) * sfrac) * w;
			featureWeightSum += w;
		}
		if (sampledCount == 0) {
			return status;
		}
		if (featureWeightSum > 1e-4f) {
			const float invW = 1.0f / featureWeightSum;
			clipRootSpeed *= invW;
			clipYawRateCcw *= invW;
			clipDispX *= invW;
			clipDispY *= invW;
			contactL *= invW;
			contactR *= invW;
		}

		const bool hasMoveInput = moveMag > 0.08f;
		const float desiredWorldYaw = hasMoveInput
			? warp_detail::Wrap2Pi(a_ctx.cameraYawRad + std::atan2(a_ctx.input.moveX, a_ctx.input.moveY))
			: preVisualHeading;

		// Distance/phase matching + remaining-yaw scaling for moving Turn clips (prevents diagonal
		// 120-150 deg mouselook turns from lagging behind the capsule apex or over-rotating a full 180 deg).
		if (entering) {
			_impl->turnPhase.Reset();
		}
		const std::uint32_t turnExitFrame = activeClip.isTurn
			? Matching::MotionMatcher::TurnExitFrame(activeClip, query)
			: 44u;
		const float trajVx = _impl->trajectory.SmoothedVelX();
		const float trajVy = _impl->trajectory.SmoothedVelY();
		const float trajSpd = warp_detail::FastHypot(trajVx, trajVy);
		const float velDotDesired = (trajSpd > 0.25f && hasMoveInput)
			? std::clamp((trajVx * std::sin(desiredWorldYaw) + trajVy * std::cos(desiredWorldYaw)) / trajSpd, -1.0f, 1.0f)
			: 1.0f;
		const float remDesiredTurnCw = warp_detail::WrapPi(desiredWorldYaw - preVisualHeading);
		// Natural-tempo phase nudge + remaining-yaw scaling for moving Turn clips.
		// Because SmoothMover is root-motion-coupled to Turn_180's rootSpeedXY below, keep playRate
		// near natural 1.0x ([0.90, 1.30]) while still scaling authored 180-deg yaw cleanly to 120-150 deg turns.
		Matching::TurnPhaseMatcher::Config turnCfg{};
		turnCfg.minRate = 0.90f;
		turnCfg.maxRate = 1.30f;
		const auto turnMatch = _impl->turnPhase.Update(
			_impl->db,
			_impl->currentClip,
			activeClip,
			_impl->localTimeSec,
			turnExitFrame,
			query.smoothedSpeedXY,
			velDotDesired,
			remDesiredTurnCw,
			clampedDt,
			turnCfg);

		// Smooth stride-matched playback speed (or natural-tempo phase nudge during Turn_180).
		const bool phaseMatchActive = turnMatch.active && activeClip.isTurn180;
		const float targetRate = phaseMatchActive
			? turnMatch.playRate
			: Matching::MotionMatcher::ComputePlayRate(query.actualSpeedXY, clipRootSpeed);
		const float rateHalfLife = phaseMatchActive ? 0.045f : 0.080f;
		const float rateAlpha = 1.0f - std::exp(-0.69314718f * clampedDt / rateHalfLife);
		_impl->playRate += (targetRate - _impl->playRate) * rateAlpha;

		// Publish live clip root-motion speed, apex state, and TurnPhaseMatcher-scaled CW yaw rate
		// to SmoothMover for 1:1 Turn_180 & Stop coupling (eliminating capsule-vs-clip yaw timing
		// divergence on late-whip clips like Sprint_Turn_180_L_Lfoot and Run_Turn_L_180_Lfoot!).
		if (phaseMatchActive) {
			const float curClipF = _impl->localTimeSec * activeClip.fps;
			const bool clipPostApex = curClipF >= static_cast<float>(_impl->turnPhase.CachedApexFrame());
			const float scaledClipYawCw = -(clipYawRateCcw * turnMatch.yawScale) * _impl->playRate;
			dirCtrl.UpdateRootMotionDrive(
				Movement::RootMotionMode::kTurn180,
				clipRootSpeed * _impl->playRate,
				clipPostApex,
				scaledClipYawCw,
				turnMatch.remainingClipYawRad >= 0.08f);
		} else if (activeClip.isStop && !hasMoveInput) {
			dirCtrl.UpdateRootMotionDrive(
				Movement::RootMotionMode::kStop,
				clipRootSpeed * _impl->playRate,
				false);
		} else {
			dirCtrl.ClearRootMotionDrive();
		}

		// Produce final blended AoS pose directly via SIMD BlendingJob (single unpack per frame!).
		auto unpackBlendedInto = [&](std::vector<Matching::InertialPoseJoint>& a_dst) noexcept {
			const int numJoints = _impl->clips.NumJoints();
			if (sampledCount == 1) {
				UnpackSoaToAoS(_impl->slotSoa[singleSlotIdx], numJoints, a_dst);
				return;
			}
			ozz::animation::BlendingJob blendJob;
			blendJob.threshold = 0.01f;
			blendJob.layers = ozz::span<const ozz::animation::BlendingJob::Layer>(blendLayers, sampledCount);
			blendJob.rest_pose = _impl->clips.skeleton->joint_rest_poses();
			blendJob.output = ozz::make_span(_impl->blendedSoa);
			if (blendJob.Run()) {
				UnpackSoaToAoS(_impl->blendedSoa, numJoints, a_dst);
			} else {
				UnpackSoaToAoS(_impl->slotSoa[singleSlotIdx], numJoints, a_dst);
			}
		};

		if (entering) {
			unpackBlendedInto(_impl->targetPose);
			if (_impl->mode == DriveMode::kInactive) {
				_impl->CaptureLivePose(localBuf);
				_impl->inertializer.SeedDisplayed(_impl->livePose);
			}
			_impl->offsetRoot.Reset();
			_impl->offsetRoot.SyncCapsuleHeading(a_ctx.headingRad);
			_impl->offsetRoot.SyncCapsulePosition(a_ctx.capsulePos.x, a_ctx.capsulePos.y);
			_impl->orientWarper.Reset();
			_impl->leanAndLook.Reset();
			_impl->idleBreak.Reset();
			_impl->inertializer.TriggerTransition(_impl->targetPose, 0.22f);
			_impl->mode = DriveMode::kActive;
			_impl->inertializer.Update(_impl->targetPose, clampedDt, _impl->displayedPose, /*a_recordHistory=*/false);
		} else {
			if (switchedClip && (forceImmediateSwitch || activeClip.isTurn)) {
				// Soft-release old foot pins on major interrupt switches (idle->start, stop, 90/180 turns).
				_impl->footLock.SoftReleasePins();
			}
			if (_impl->inertializer.IsActive()) {
				unpackBlendedInto(_impl->targetPose);
				_impl->inertializer.Update(_impl->targetPose, clampedDt, _impl->displayedPose, /*a_recordHistory=*/false);
			} else {
				// Steady active frame: unpack SIMD-blended pose directly into displayedPose (zero copy!).
				unpackBlendedInto(_impl->displayedPose);
			}
		}

		// Sync the player's actual live skeleton bone local translations (non-COM bones like C_Hips,
		// Thigh, Calf, Foot) directly from rig->local BEFORE Foot-Lock IK (skips 66x MatrixToUnitQuat!).
		for (const auto& b : _impl->binding.bones) {
			if (!b.writeTranslation && b.ozzIndex < _impl->displayedPose.size()) {
				const float* slot = localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
				auto& dst = _impl->displayedPose[b.ozzIndex];
				dst.pos[0] = slot[12];
				dst.pos[1] = slot[13];
				dst.pos[2] = slot[14];
			}
		}

		// Compute live character leg-length scale vs skeleton_female.rig template ONCE per rig bind
		// and scale COM position around ankle height so male/female/tall/short actors never float
		// or get hyper-extended legs.
		if (!_impl->heightScaleComputed && _impl->leftLegChain.Valid() && _impl->comOzzIndex < _impl->displayedPose.size()) {
			const float restSpan = _impl->restLegSpan;
			const float liveSpan = Impl::MeasureLegSpan(_impl->displayedPose, _impl->leftLegChain);
			if (restSpan > 0.2f && liveSpan > 0.2f) {
				_impl->liveHeightScale = std::clamp(liveSpan / restSpan, 0.85f, 1.15f);
				_impl->heightScaleComputed = true;
				if (!_impl->loggedLegCalib) {
					_impl->loggedLegCalib = true;
					REX::INFO("[PoseDiag] Leg span calibration: live={:.4f}m rest={:.4f}m -> heightScale={:.4f}",
						liveSpan, restSpan, _impl->liveHeightScale);
				}
			}
		}
		if (_impl->comOzzIndex < _impl->displayedPose.size() && std::abs(_impl->liveHeightScale - 1.0f) > 0.002f) {
			constexpr float kSfAnkleZ = 0.1154f;
			auto& com = _impl->displayedPose[_impl->comOzzIndex];
			com.pos[0] *= _impl->liveHeightScale;
			com.pos[1] *= _impl->liveHeightScale;
			com.pos[2] = kSfAnkleZ + (com.pos[2] - kSfAnkleZ) * _impl->liveHeightScale;
		}

		// UE 5.8 GASP Stage 1: OffsetRootBone Rotation Decoupling
		// (decouples visual yaw during turns/pivots/starts with zero steady-state COM translation lag!).
		const bool accumulateOffset =
			effectiveReversal ||
			activeClip.isTurn ||
			activeClip.isStanceTransition ||
			activeClip.gait == Matching::ClipGait::kStandTurn ||
			activeClip.isStart ||
			activeClip.gait == Matching::ClipGait::kIdle;
		const bool allowWideOffset =
			effectiveReversal ||
			(activeClip.isTurn && activeClip.isTurn180) ||
			activeClip.isStart;
		const float effectiveClipYawRateCcw = activeClip.isTurn
			? (clipYawRateCcw * turnMatch.yawScale)
			: clipYawRateCcw;
		const float offsetRootCw = _impl->offsetRoot.Update(
			a_ctx.headingRad,
			effectiveClipYawRateCcw,
			_impl->playRate,
			accumulateOffset ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
			allowWideOffset,
			clampedDt,
			feelCfg.offsetRoot);
		if (_impl->comOzzIndex < _impl->displayedPose.size()) {
			_impl->offsetRoot.ApplyToPose(_impl->displayedPose, static_cast<int>(_impl->comOzzIndex));
		}
		const float postVisualHeading = _impl->offsetRoot.VisualWorldHeading(a_ctx.headingRad);

		// UE 5.8 GASP Stage 2: OrientationWarping (aligns lower body toward actual capsule velocity
		// relative to blended clip's authored root displacement, counter-rotating spine in actor-space +Z).
		// Disabled during straight-line 180-deg pivots so velocity zero-crossing never twists the planted foot.
		const float orientWeight = (activeClip.isTurn && activeClip.isTurn180) ? 0.0f : (activeClip.isTurn ? 0.55f : 1.0f);
		const float orientWarpCw = _impl->orientWarper.UpdateAndApply(
			_impl->displayedPose,
			_impl->spineChain,
			_impl->trajectory.SmoothedVelX(),
			_impl->trajectory.SmoothedVelY(),
			postVisualHeading,
			clipDispX,
			clipDispY,
			orientWeight,
			clampedDt);

		// UE 5.8 GASP Stage 2a: OffsetRootBone XY Translation Decoupling
		// Applied after OrientationWarper (so lower-body yaw warp pivots cleanly around pelvis center)
		// and before TerrainProbe & FootLockIK (so terrain rays & foot pins track the exact visual feet).
		// During root-motion-coupled Turn_180 pivots, switch XY translation to kInterpolate so braking
		// lag never swings sideways across the 180-deg rotation or consumes FootLockIK's tether budget.
		const float speedGapMps = std::abs(query.actualSpeedXY - clipRootSpeed * _impl->playRate);
		const bool isTurn180 = activeClip.isTurn && activeClip.isTurn180;
		const bool accumulatePosOffset =
			!isTurn180 && (
				effectiveReversal ||
				activeClip.isTurn ||
				activeClip.isStart ||
				activeClip.isStop ||
				activeClip.isTransition ||
				(speedGapMps > 0.35f && query.actualSpeedXY > 0.25f));
		const bool allowWidePosOffset =
			!isTurn180 && (
				effectiveReversal ||
				activeClip.isTurn ||
				activeClip.isStart ||
				activeClip.isStop);
		const float offsetRootPosM = _impl->offsetRoot.UpdateTranslation(
			a_ctx.capsulePos.x,
			a_ctx.capsulePos.y,
			clipRootSpeed,
			_impl->playRate,
			accumulatePosOffset ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
			allowWidePosOffset,
			clampedDt,
			feelCfg.offsetRoot);
		if (_impl->comOzzIndex < _impl->displayedPose.size()) {
			_impl->offsetRoot.ApplyTranslationToPose(
				_impl->displayedPose, static_cast<int>(_impl->comOzzIndex), a_ctx.headingRad);
		}

		// UE 5.8 GASP Stage 2b: Additive Banking/Acceleration Leans + Head/Chest Look-Ahead
		// (real M_Relaxed_{Walk,Run}_Pose_Lean_{L,R,F,B} mesh-space additive poses + 2D AimOffset look-ahead).
		// Attenuate standing Walk/Run lean poses while crouched so crouched arms/shoulders stay clean
		// while preserving full 2D camera look-ahead & pitch tracking (decays smoothly with zero pop).
		auto leanCfg = feelCfg.leanAndLook;
		if (a_ctx.isSneaking) {
			constexpr float kCrouchLeanScale = 0.25f;
			leanCfg.maxBankRollRad *= kCrouchLeanScale;
			leanCfg.maxAccelPitchRad *= kCrouchLeanScale;
			leanCfg.maxBrakePitchRad *= kCrouchLeanScale;
			leanCfg.mocapLatBaseGain *= kCrouchLeanScale;
			leanCfg.mocapLatSpeedGain *= kCrouchLeanScale;
			leanCfg.mocapLonAccelGain *= kCrouchLeanScale;
		}
		const float postDesiredWorldYaw = hasMoveInput
			? desiredWorldYaw
			: postVisualHeading;
		_impl->leanAndLook.UpdateAndApply(
			_impl->displayedPose,
			_impl->upperBodyChain,
			postVisualHeading,
			_impl->trajectory.SmoothedVelX(),
			_impl->trajectory.SmoothedVelY(),
			a_ctx.cameraYawRad,
			a_ctx.cameraPitchRad,
			postDesiredWorldYaw,
			hasMoveInput,
			clampedDt,
			leanCfg,
			_impl->leanLib.IsReady() ? &_impl->leanLib : nullptr);

		// Stage 2c: Adaptive Spacesuit Arm Clearance (leaves clothing 100% at the natural +2.0 deg
		// baseline while smoothly adding +4.5 deg tapered shoulder abduction + subtle pauldron lift
		// whenever a spacesuit is visibly worn).
		_impl->armClearance.UpdateAndApply(
			_impl->displayedPose,
			_impl->armClearanceChain,
			a_ctx.isWearingSpacesuit,
			clampedDt);

		// UE 5.8 GASP Stage 3: Unified Stride Warping + World-Space Foot-Lock IK + Native Starfield
		// Terrain Foot Placement (CastFootIKRay ID 104441: stairs, rocks, ramps, ship decks, ankle tilt!).
		// Never stretch strides > 1.0x during Stop / Idle / StandTurn (prevents stop-leg lunge!),
		// and smoothly fade hard world-pinning down during high-speed skid braking (> 2.8 m/s)
		// in Sprint_Stop / Run_Turn so skidding feet never pin-snap against the 22cm tether!
		FootLockController::DebugState ikDbg{};
		if (a_ctx.hasPreRoot && _impl->leftLegChain.Valid() && _impl->rightLegChain.Valid()) {
			FootLockController::Config ikCfg{};
			ikCfg.isSlopeClip = (activeClip.slopeDir != 0);
			if (activeClip.isTurn && activeClip.isTurn180) {
				// Preserve authored 180-deg brake/pivot foot placement cleanly across the 0 m/s apex
				// without stride-warp compression/extension pulling planted feet as speed crosses zero.
				ikCfg.minStrideScale = 1.0f;
				ikCfg.maxStrideScale = 1.0f;
			} else if (activeClip.isStop ||
			    activeClip.isStanceTransition ||
			    activeClip.gait == Matching::ClipGait::kIdle ||
			    activeClip.gait == Matching::ClipGait::kStandTurn) {
				ikCfg.maxStrideScale = 1.0f;
			}
			if (activeClip.isIdleBreak || activeClip.isStanceTransition) {
				// Let intentional idle-break / Stand<->Crouch foot shifts move freely in XY while
				// keeping live terrain Z placement & ankle slope alignment active on stairs and ramps!
				ikCfg.lockStrength = 0.0f;
			} else if ((activeClip.isStop || activeClip.isTurn) &&
			    query.actualSpeedXY > 1.40f) {
				ikCfg.lockStrength = std::clamp((2.80f - query.actualSpeedXY) / 1.40f, 0.0f, 1.0f);
			}

			// Compute pre-IK leg FK once and share it between TerrainProbe and FootLockController!
			const LegFkSnapshot preL = ComputeLegFk(_impl->displayedPose, _impl->leftLegChain);
			const LegFkSnapshot preR = ComputeLegFk(_impl->displayedPose, _impl->rightLegChain);

			// Probe live Starfield terrain directly under GASP's current L_Foot and R_Foot world XY positions.
			TerrainInput terrain{};
			if (a_ctx.terrainProbeAllowed && a_ctx.player) {
				if (void* physWorld = StarfieldTerrainProbe::ResolvePhysicsWorld(a_ctx.player)) {
					const RigMath::Vec3 footWL = RigMath::TransformPoint(a_ctx.preRoot, preL.footPos);
					const RigMath::Vec3 footWR = RigMath::TransformPoint(a_ctx.preRoot, preR.footPos);

					// Cast from actor root Z reference so stair treads above/below capsule are caught cleanly.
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
						_impl->lastGroundNormalWorld = ik_detail::Normalize(
							hitL.normalWorld + hitR.normalWorld, { 0.0f, 0.0f, 1.0f });
						_impl->hasLastGroundNormal = true;
					} else if (hitL.valid) {
						_impl->lastGroundNormalWorld = hitL.normalWorld;
						_impl->hasLastGroundNormal = true;
					} else if (hitR.valid) {
						_impl->lastGroundNormalWorld = hitR.normalWorld;
						_impl->hasLastGroundNormal = true;
					}

					if (!_impl->loggedTerrainDiag && (hitL.valid || hitR.valid)) {
						_impl->loggedTerrainDiag = true;
						REX::INFO("[TerrainIK] Native Starfield CastFootIKRay active (L={:.3f}m nZ={:.2f}, R={:.3f}m nZ={:.2f})",
							terrain.left.valid ? terrain.left.groundLocalZ : 0.0f,
							terrain.left.valid ? terrain.left.normalLocal.z : 1.0f,
							terrain.right.valid ? terrain.right.groundLocalZ : 0.0f,
							terrain.right.valid ? terrain.right.normalLocal.z : 1.0f);
					}
				}
			}

			// Actual capsule travel direction expressed in capsule actor-local XY for Stride Warping.
			RigMath::Vec3 strideDirLocal{ std::sin(offsetRootCw), std::cos(offsetRootCw), 0.0f };
			if (query.actualSpeedXY > 0.35f) {
				const float cosH = std::cos(a_ctx.headingRad);
				const float sinH = std::sin(a_ctx.headingRad);
				const float vx = _impl->trajectory.SmoothedVelX();
				const float vy = _impl->trajectory.SmoothedVelY();
				strideDirLocal.x = vx * cosH - vy * sinH;
				strideDirLocal.y = vx * sinH + vy * cosH;
			}

			ikDbg = _impl->footLock.Apply(
				_impl->displayedPose,
				_impl->leftLegChain,
				_impl->rightLegChain,
				a_ctx.preRoot,
				contactL,
				contactR,
				query.actualSpeedXY,
				clipRootSpeed * _impl->playRate,
				clampedDt,
				ikCfg,
				strideDirLocal,
				terrain,
				&preL,
				&preR);
		}

		if (!_impl->loggedIdleDiag && query.actualSpeedXY < 0.15f && !_impl->inertializer.IsActive()) {
			_impl->loggedIdleDiag = true;
			_impl->CaptureLivePose(localBuf);
			_impl->LogPoseSnapshot("FirstSteadyIdle", localBuf, a_modelNode);
		} else if (!_impl->loggedRunDiag && query.actualSpeedXY > 3.2f) {
			_impl->loggedRunDiag = true;
			_impl->CaptureLivePose(localBuf);
			_impl->LogPoseSnapshot("FirstSteadyRun", localBuf, a_modelNode);
			REX::INFO("[PoseDiag]   GASP Warp: offsetRoot={:+.1f}d offPos={:.1f}cm orientWarp={:+.1f}d mocapLean=({:+.2f},{:+.2f}) lookYaw={:+.1f}d lookPitch={:+.1f}d stride={:.2f}x | FootLock: wL={:.2f}({}) wR={:.2f}({})",
				offsetRootCw * 57.29578f,
				offsetRootPosM * 100.0f,
				orientWarpCw * 57.29578f,
				_impl->leanAndLook.MocapLeanX(),
				_impl->leanAndLook.MocapLeanY(),
				_impl->leanAndLook.LookYawCwRad() * 57.29578f,
				_impl->leanAndLook.LookPitchRad() * 57.29578f,
				ikDbg.strideScale,
				ikDbg.lockWeightL, ikDbg.lockedL ? "L" : "U",
				ikDbg.lockWeightR, ikDbg.lockedR ? "L" : "U");
		}

		// Snapshot the FINAL post-warped rendered pose (driven bones only) so any future yield/release
		// blends out with exact frame-to-frame velocity and ZERO snap!
		_impl->inertializer.RecordFinalDisplayedPose(
			_impl->displayedPose,
			clampedDt,
			_impl->binding.drivenOzzIndices.data(),
			_impl->binding.drivenOzzIndices.size());
		_impl->wasActiveLastFrame = true;

		_impl->StampDisplayedPose(a_modelNode, localBuf);

		status.active = true;
		status.clipIndex = static_cast<std::int16_t>(_impl->currentClip);
		status.localFrame = _impl->localTimeSec * activeClip.fps;
		status.playRate = _impl->playRate;
		return status;
	}
}
