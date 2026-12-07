#include "Animation/LocomotionDriver.h"

#include "Animation/ClipLoader.h"
#include "Animation/FootLockIK.h"
#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Movement/DirectionalController.h"
#include "State/InterOp.h"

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
		// Everything NOT in this allowlist (Root, C_Neck, C_Neck1, C_Head, face, eyes, hair,
		// cloth, weapons, IK targets, twist helpers) stays engine-driven!
		constexpr std::string_view kDrivenBones[] = {
			"com",
			"c_hips", "c_waist", "c_spine", "c_spine1", "c_spine2", "c_chest",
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
			std::uint16_t rigIndex = 0;
			std::uint16_t ozzIndex = 0;
			bool          writeTranslation = false;  // true only for COM
		};

		struct RigBinding
		{
			const RE::BGSModelNode*      modelNode = nullptr;
			const RE::BGSModelNode::Rig* rig = nullptr;
			const void*                  localData = nullptr;
			std::uint32_t                nodeCount = 0;
			std::uint16_t                rigBoneCount = 0;
			std::uint16_t                lFootRig = UINT16_MAX;
			std::uint16_t                rFootRig = UINT16_MAX;
			std::uint16_t                hipsRig = UINT16_MAX;
			std::vector<BoundBone>       bones;

			void Invalidate() noexcept
			{
				modelNode = nullptr;
				rig = nullptr;
				localData = nullptr;
				nodeCount = 0;
				rigBoneCount = 0;
				lFootRig = UINT16_MAX;
				rFootRig = UINT16_MAX;
				hipsRig = UINT16_MAX;
				bones.clear();
			}
		};
	}

	struct LocomotionDriver::Impl
	{
		std::mutex lock;

		// Loaded asset state
		bool                           loaded = false;
		std::atomic_bool               enabled{ true };
		Matching::MotionDatabase       db;
		ClipLibrary                    clips;
		std::unordered_map<std::string, std::uint16_t> ozzJointByLower;
		std::uint16_t                  comOzzIndex = UINT16_MAX;

		// ozz sampling scratch
		ozz::animation::SamplingJob::Context       samplingCtx;
		std::vector<ozz::math::SoaTransform>       soaScratch;
		std::vector<JointTrs>                      sampledTrs;
		std::vector<Matching::InertialPoseJoint>   livePose;
		std::vector<Matching::InertialPoseJoint>   targetPose;
		std::vector<Matching::InertialPoseJoint>   displayedPose;

		// Matching, inertialization, & Phase 2 Foot-Lock IK state
		Matching::TrajectoryPredictor  trajectory;
		Matching::Inertializer         inertializer;
		FootLockController             footLock;
		LegChainIndices                leftLegChain{};
		LegChainIndices                rightLegChain{};
		RigBinding                     binding;
		DriveMode                      mode = DriveMode::kInactive;

		std::int32_t  currentClip = -1;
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

		// 45ms stop-debounce to prevent spurious 2-frame Stop triggers during W->S keyboard reversals.
		double        zeroInputSinceSec = -1.0;
		bool          stopDebouncePending = false;

		// Live engine pose tracking (for smooth entry & airborne guard)
		bool          hasPrevCapsule = false;
		float         prevCapsuleZ = 0.0f;
		double        airborneUntilSec = -1.0;
		bool          hasPrevLiveFk = false;
		RigMath::Vec3 prevLiveLFoot{};
		RigMath::Vec3 prevLiveRFoot{};
		RigMath::Vec3 prevLiveHips{};

		bool          loggedInitialBind = false;

		bool EnsureBound(const RE::BGSModelNode* a_model)
		{
			if (!a_model || !a_model->rig || !a_model->rig->local || !a_model->rig->local->data) {
				binding.Invalidate();
				return false;
			}
			const auto* rig = a_model->rig;
			const void* localData = rig->local->data;
			if (binding.modelNode == a_model &&
				binding.rig == rig &&
				binding.localData == localData &&
				binding.nodeCount == a_model->nodes.size() &&
				binding.rigBoneCount == a_model->rigBoneCount) {
				return !binding.bones.empty();
			}

			binding.Invalidate();
			binding.modelNode = a_model;
			binding.rig = rig;
			binding.localData = localData;
			binding.nodeCount = a_model->nodes.size();
			binding.rigBoneCount = a_model->rigBoneCount;

			for (const auto& entry : a_model->nodes) {
				if (!entry.node || entry.rigIndex >= a_model->rigBoneCount) {
					continue;
				}
				const char* rawName = entry.node->name.c_str();
				if (!rawName) continue;
				const auto lower = ToLower(rawName);
				if (lower == "l_foot") binding.lFootRig = entry.rigIndex;
				else if (lower == "r_foot") binding.rFootRig = entry.rigIndex;
				else if (lower == "c_hips") binding.hipsRig = entry.rigIndex;

				if (!IsDrivenBoneName(lower)) {
					continue;
				}
				const auto it = ozzJointByLower.find(lower);
				if (it == ozzJointByLower.end()) {
					continue;
				}
				binding.bones.push_back({
					.rigIndex = entry.rigIndex,
					.ozzIndex = it->second,
					.writeTranslation = (it->second == comOzzIndex),
				});
			}

			if (!loggedInitialBind) {
				loggedInitialBind = true;
				REX::INFO("[Locomotion] Bound player rig ({} driven bones, rigBones={}, L_Foot={}, R_Foot={}, C_Hips={})",
					binding.bones.size(), binding.rigBoneCount, binding.lFootRig, binding.rFootRig, binding.hipsRig);
			} else {
				REX::DEBUG("[Locomotion] Rebound player rig ({} driven bones, rigBones={}, L_Foot={}, R_Foot={}, C_Hips={})",
					binding.bones.size(), binding.rigBoneCount, binding.lFootRig, binding.rFootRig, binding.hipsRig);
			}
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

		bool SampleClipToTarget(std::int32_t a_clipIdx, float a_timeSec) noexcept
		{
			if (a_clipIdx < 0 || static_cast<std::size_t>(a_clipIdx) >= clips.animations.size()) {
				return false;
			}
			const auto& anim = *clips.animations[static_cast<std::size_t>(a_clipIdx)];
			const float dur = anim.duration();
			const float ratio = dur > 1e-5f ? std::clamp(a_timeSec / dur, 0.0f, 1.0f) : 0.0f;

			ozz::animation::SamplingJob job;
			job.animation = &anim;
			job.context = &samplingCtx;
			job.ratio = ratio;
			job.output = ozz::make_span(soaScratch);
			if (!job.Run()) {
				return false;
			}

			const int n = clips.NumJoints();
			UnpackSoaToTrs(soaScratch, n, sampledTrs);
			targetPose.resize(static_cast<std::size_t>(n));
			for (int i = 0; i < n; ++i) {
				const auto& s = sampledTrs[static_cast<std::size_t>(i)];
				targetPose[static_cast<std::size_t>(i)] = {
					.pos = { s.pos[0], s.pos[1], s.pos[2] },
					.rot = { s.rot[0], s.rot[1], s.rot[2], s.rot[3] },
				};
			}
			return true;
		}

		void StampDisplayedPose(float* a_localBuf) const noexcept
		{
			if (displayedPose.size() != static_cast<std::size_t>(clips.NumJoints())) {
				return;
			}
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
				// Preserve live scale in slot[15] so character scaling/morphs stay intact.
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
		_impl->loaded = false;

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
		_impl->samplingCtx.Resize(numJoints);
		_impl->soaScratch.resize(static_cast<std::size_t>(_impl->clips.skeleton->num_soa_joints()));
		_impl->sampledTrs.resize(static_cast<std::size_t>(numJoints));
		_impl->livePose.resize(static_cast<std::size_t>(numJoints));
		_impl->targetPose.resize(static_cast<std::size_t>(numJoints));
		_impl->displayedPose.resize(static_cast<std::size_t>(numJoints));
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
		_impl->footLock.Reset();

		_impl->binding.Invalidate();
		_impl->mode = DriveMode::kInactive;
		_impl->currentClip = -1;
		_impl->loaded = true;

		REX::INFO("[Locomotion] Loaded '{}' ({} clips, {} frames, {} joints)",
			a_mmdbPath.string(), _impl->db.clips.size(), _impl->db.frames.size(), numJoints);
		return true;
	}

	bool LocomotionDriver::ToggleEnabled()
	{
		const bool next = !_impl->enabled.load(std::memory_order_relaxed);
		_impl->enabled.store(next, std::memory_order_relaxed);
		REX::INFO("[Locomotion] Motion Matching {}", next ? "ENABLED" : "DISABLED");
		State::InterOp::ShowHudNotice(next ? "OSF Locomotion: Motion Matching ON (F6)" : "OSF Locomotion: Motion Matching OFF (F6)");
		return next;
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
		std::scoped_lock l{ _impl->lock };
		return _impl->loaded;
	}

	void LocomotionDriver::OnWorldReset()
	{
		std::scoped_lock l{ _impl->lock };
		_impl->binding.Invalidate();
		_impl->trajectory.Reset();
		_impl->inertializer.Reset();
		_impl->footLock.Reset();
		_impl->mode = DriveMode::kInactive;
		_impl->currentClip = -1;
		_impl->localTimeSec = 0.0f;
		_impl->playRate = 1.0f;
		_impl->lastFrameSec = -1.0;
		_impl->lastSearchSec = -1.0;
		_impl->lastSwitchSec = -1.0;
		_impl->dtRingCount = 0;
		_impl->dtRingHead = 0;
		_impl->zeroInputSinceSec = -1.0;
		_impl->stopDebouncePending = false;
		_impl->hasPrevCapsule = false;
		_impl->airborneUntilSec = -1.0;
		_impl->hasPrevLiveFk = false;
	}

	DriverStatus LocomotionDriver::PreComposeUpdate(RE::BGSModelNode* a_modelNode, const FrameContext& a_ctx)
	{
		std::scoped_lock l{ _impl->lock };
		DriverStatus status{};
		status.loaded = _impl->loaded;
		status.enabled = _impl->enabled.load(std::memory_order_relaxed);
		if (!_impl->loaded || !a_modelNode || !_impl->EnsureBound(a_modelNode)) {
			return status;
		}

		float* localBuf = reinterpret_cast<float*>(a_modelNode->rig->local->data);

		// Compute real frame dt; guard against duplicate same-frame compose passes (e.g. shadows).
		float dt = 0.0f;
		if (_impl->lastFrameSec >= 0.0 && a_ctx.nowSec >= _impl->lastFrameSec) {
			dt = static_cast<float>(a_ctx.nowSec - _impl->lastFrameSec);
			if (dt < 0.0005f) {
				// Duplicate pass on the same frame: re-stamp cached pose without advancing state.
				if (_impl->mode != DriveMode::kInactive) {
					_impl->StampDisplayedPose(localBuf);
					status.active = true;
					status.clipIndex = static_cast<std::int16_t>(_impl->currentClip);
					if (_impl->currentClip >= 0) {
						status.localFrame = _impl->localTimeSec * _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)].fps;
					}
					status.playRate = _impl->playRate;
				}
				return status;
			}
		}
		const float rawDt = (dt > 0.0f && dt < 0.25f) ? dt : (1.0f / 60.0f);
		_impl->lastFrameSec = a_ctx.nowSec;

		// Smooth alternating wall-clock pacing jitter (e.g. 16.5ms / 8.2ms) to match Starfield's uniform sim tick.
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

		// Airborne / ladder / vertical impulse guard (with 250ms landing settle cooldown).
		if (_impl->hasPrevCapsule && clampedDt > 1e-3f) {
			const float vz = std::abs(a_ctx.capsulePos.z - _impl->prevCapsuleZ) / clampedDt;
			if (vz > 1.9f && vz < 40.0f) {
				_impl->airborneUntilSec = a_ctx.nowSec + 0.25;
			}
		}
		_impl->prevCapsuleZ = a_ctx.capsulePos.z;
		_impl->hasPrevCapsule = true;
		const bool airborne = a_ctx.nowSec < _impl->airborneUntilSec;

		// Always capture Starfield's live engine pose BEFORE we overwrite rig->local.
		_impl->CaptureLivePose(localBuf);

		// Always update capsule trajectory history so entry into MM has warm -0.2s history.
		Matching::QueryFeatures query{};
		_impl->trajectory.UpdateAndPredict(
			a_ctx.nowSec,
			a_ctx.capsulePos.x,
			a_ctx.capsulePos.y,
			a_ctx.headingRad,
			a_ctx.cameraYawRad,
			a_ctx.input.moveX,
			a_ctx.input.moveY,
			a_ctx.input.sprintHeld,
			/*a_walkMode=*/false,
			query);
		Movement::DirectionalController::GetSingleton().UpdateCapsuleVelocity(
			_impl->trajectory.SmoothedVelX(), _impl->trajectory.SmoothedVelY());

		// Strict gameplay yield gate (Phase 1 = grounded holstered 3P only).
		const bool wantsActive =
			status.enabled &&
			a_ctx.cameraState == RE::CameraState::kThirdPerson &&
			!a_ctx.isFirstPerson &&
			a_ctx.weaponState == 0 &&
			!a_ctx.input.drawHeld &&
			!a_ctx.input.jumpHeld &&
			!a_ctx.input.crouchHeld &&
			!a_ctx.input.activateHeld &&
			!a_ctx.osfSceneActive &&
			!airborne;

		if (!wantsActive) {
			// Track live foot FK while inactive so future entry matches foot phase accurately.
			_impl->ComputeLiveFootFeatures(a_modelNode, a_ctx, clampedDt, query);

			if (_impl->mode == DriveMode::kActive) {
				// Fast pop-free spring release back to vanilla Starfield pose (~80ms).
				_impl->inertializer.TriggerTransition(_impl->livePose, 0.04f);
				_impl->footLock.Reset();
				_impl->mode = DriveMode::kReleasing;
				_impl->currentClip = -1;
			}
			if (_impl->mode == DriveMode::kReleasing) {
				_impl->inertializer.Update(_impl->livePose, clampedDt, _impl->displayedPose);
				_impl->StampDisplayedPose(localBuf);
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

		// Advance currently playing clip time if already active.
		bool nearClipEnd = false;
		std::int32_t curLocalFrame = 0;
		if (_impl->mode == DriveMode::kActive && _impl->currentClip >= 0) {
			const auto& curClip = _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)];
			const float dur = curClip.DurationSec();
			_impl->localTimeSec += clampedDt * _impl->playRate;
			if (curClip.isLoop) {
				if (dur > 1e-4f) {
					_impl->localTimeSec = std::fmod(_impl->localTimeSec, dur);
					if (_impl->localTimeSec < 0.0f) _impl->localTimeSec += dur;
				}
			} else if (_impl->localTimeSec >= dur) {
				_impl->localTimeSec = dur;
				nearClipEnd = true;
			}
			curLocalFrame = std::clamp<std::int32_t>(
				static_cast<std::int32_t>(std::lround(_impl->localTimeSec * curClip.fps)),
				0, static_cast<std::int32_t>(curClip.frameCount) - 1);
			if (!curClip.isLoop && curLocalFrame + 4 >= static_cast<std::int32_t>(curClip.frameCount)) {
				nearClipEnd = true;
			}
		}

		const bool inputChanged = (a_ctx.input.lastChangeNs != _impl->lastInputChangeNs);
		_impl->lastInputChangeNs = a_ctx.input.lastChangeNs;

		// 45ms stop-debounce: prevents a 2-frame W->S keyboard gap from flickering into Run_Stop
		// before S arrives, while keeping direction presses 0ms instant and real stops crisp.
		const float moveMag = std::hypot(a_ctx.input.moveX, a_ctx.input.moveY);
		bool stopReady = false;
		if (moveMag <= 0.08f) {
			if (_impl->zeroInputSinceSec < 0.0) {
				_impl->zeroInputSinceSec = a_ctx.nowSec;
				if (query.smoothedSpeedXY > 1.0f) {
					_impl->stopDebouncePending = true;
				}
			}
			if (_impl->stopDebouncePending && (a_ctx.nowSec - _impl->zeroInputSinceSec) >= 0.045) {
				stopReady = true;
				_impl->stopDebouncePending = false;
			}
		} else {
			_impl->zeroInputSinceSec = -1.0;
			_impl->stopDebouncePending = false;
		}
		const bool effectiveInputUrgent = (inputChanged && moveMag > 0.08f) || stopReady;

		const bool entering = (_impl->mode != DriveMode::kActive);
		const bool urgentSearch = entering || effectiveInputUrgent || nearClipEnd;
		const bool cooldownClear = (_impl->lastSwitchSec < 0.0) || ((a_ctx.nowSec - _impl->lastSwitchSec) >= 0.18);
		const bool searchDue = urgentSearch ||
		                       (!_impl->stopDebouncePending && cooldownClear &&
		                        (_impl->lastSearchSec < 0.0 || (a_ctx.nowSec - _impl->lastSearchSec) >= 0.08));

		bool switchedClip = false;
		if (searchDue) {
			_impl->lastSearchSec = a_ctx.nowSec;
			const auto match = Matching::MotionMatcher::Search(
				_impl->db,
				query,
				entering ? -1 : _impl->currentClip,
				entering ? 0 : curLocalFrame,
				/*a_forceImmediateSwitch=*/urgentSearch);

			if (entering || match.switched) {
				_impl->currentClip = static_cast<std::int32_t>(match.clipIndex);
				const auto& nextClip = _impl->db.clips[match.clipIndex];
				_impl->localTimeSec = static_cast<float>(match.localFrame) / std::max(nextClip.fps, 1.0f);
				_impl->lastSwitchSec = a_ctx.nowSec;
				switchedClip = true;
			}
		}

		if (_impl->currentClip < 0) {
			return status;
		}

		// Update stride-matched playback speed from current clip frame's root speed.
		const auto& activeClip = _impl->db.clips[static_cast<std::size_t>(_impl->currentClip)];
		const std::uint32_t activeF = static_cast<std::uint32_t>(std::clamp<int>(
			static_cast<int>(std::lround(_impl->localTimeSec * activeClip.fps)),
			0, static_cast<int>(activeClip.frameCount) - 1));
		const float clipRootSpeed = _impl->db.frames[activeClip.startFrameIndex + activeF].rootSpeedXY;
		const float targetRate = Matching::MotionMatcher::ComputePlayRate(query.smoothedSpeedXY, clipRootSpeed);
		_impl->playRate += (targetRate - _impl->playRate) * std::min(1.0f, clampedDt * 12.0f);

		if (!_impl->SampleClipToTarget(_impl->currentClip, _impl->localTimeSec)) {
			return status;
		}

		if (entering) {
			if (_impl->mode == DriveMode::kInactive) {
				_impl->inertializer.SeedDisplayed(_impl->livePose);
			}
			_impl->inertializer.TriggerTransition(_impl->targetPose, 0.08f);
			_impl->mode = DriveMode::kActive;
		} else if (switchedClip) {
			_impl->inertializer.TriggerTransition(_impl->targetPose, 0.09f);
		}

		_impl->inertializer.Update(_impl->targetPose, clampedDt, _impl->displayedPose);

		// Phase 2: World-space analytical 2-bone Foot-Lock IK + Stride Warping using interpolated
		// Epic GASP contact_l/contact_r curves.
		if (a_ctx.hasPreRoot && _impl->leftLegChain.Valid() && _impl->rightLegChain.Valid()) {
			const float exactFrame = _impl->localTimeSec * activeClip.fps;
			const auto  f0 = static_cast<std::uint32_t>(
				std::clamp<int>(static_cast<int>(std::floor(exactFrame)), 0, static_cast<int>(activeClip.frameCount) - 1));
			const std::uint32_t f1 = activeClip.isLoop
				? ((f0 + 1u) % activeClip.frameCount)
				: std::min<std::uint32_t>(f0 + 1u, activeClip.frameCount - 1u);
			const float frac = std::clamp(exactFrame - static_cast<float>(f0), 0.0f, 1.0f);
			const auto& mf0 = _impl->db.frames[activeClip.startFrameIndex + f0];
			const auto& mf1 = _impl->db.frames[activeClip.startFrameIndex + f1];
			const float contactL = mf0.contactL + (mf1.contactL - mf0.contactL) * frac;
			const float contactR = mf0.contactR + (mf1.contactR - mf0.contactR) * frac;

			_impl->footLock.Apply(
				_impl->displayedPose,
				_impl->leftLegChain,
				_impl->rightLegChain,
				a_ctx.preRoot,
				contactL,
				contactR,
				query.smoothedSpeedXY,
				clipRootSpeed * _impl->playRate,
				clampedDt);
		}

		_impl->StampDisplayedPose(localBuf);

		status.active = true;
		status.clipIndex = static_cast<std::int16_t>(_impl->currentClip);
		status.localFrame = _impl->localTimeSec * activeClip.fps;
		status.playRate = _impl->playRate;
		return status;
	}
}
