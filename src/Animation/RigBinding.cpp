#include "Animation/LocomotionDriverInternal.h"

#include "Animation/PoseStamp.h"
#include "Movement/DirectionalController.h"
#include "State/InterOp.h"
#include "Telemetry/RuntimeProfiler.h"

#include <immintrin.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>

namespace OSF::Locomotion::Animation
{
	float LocomotionDriver::Impl::MeasureLegSpan(
		const std::vector<Matching::InertialPoseJoint>& pose,
		const LegChainIndices&                          chain) noexcept
	{
		if (!chain.Valid()) return 0.0f;
		auto len3 = [](const float p[3]) noexcept {
			return std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
		};
		// Sum of |C_Hips->Thigh| + |Thigh->Calf| + |Calf->Foot| local bone lengths.
		const auto& jThigh = pose[static_cast<std::size_t>(chain.thigh)];
		const auto& jCalf = pose[static_cast<std::size_t>(chain.calf)];
		const auto& jFoot = pose[static_cast<std::size_t>(chain.foot)];
		return std::abs(jThigh.pos[0]) + len3(jCalf.pos) + len3(jFoot.pos);
	}

#if OSF_LOCOMOTION_DEV_TELEMETRY
	void LocomotionDriver::Impl::LogPoseSnapshot(
		const char*             tag,
		const float*            localBuf,
		const RE::BGSModelNode* model) const
	{
		if (!localBuf || !model) return;
		constexpr std::string_view kInspect[] = {
			"root", "com", "c_hips", "c_waist", "c_spine", "c_chest", "c_neck", "c_head",
			"l_thigh", "l_calf", "l_foot", "r_thigh", "r_calf", "r_foot",
			"l_clavicle", "l_biceps", "l_forearm", "l_wrist"
		};
		const auto& activeDb = ActiveBank().Motion().Database();
		REX::INFO("[PoseDiag] === {} (clip={}, frame={:.1f}, rate={:.2f}, heightScale={:.4f}) ===",
			tag, currentClip,
			(currentClip >= 0 && static_cast<std::size_t>(currentClip) < activeDb.clips.size())
				? localTimeSec * activeDb.clips[static_cast<std::size_t>(currentClip)].fps : -1.0f,
			playRate, liveHeightScale);
		for (const auto& entry : model->nodes) {
			if (!entry.node || entry.rigIndex >= model->rigBoneCount) continue;
			const char* rawName = entry.node->name.c_str();
			if (!rawName) continue;
			const auto lower = Math::ToLower(rawName);
			bool match = false;
			for (const auto& k : kInspect) {
				if (lower == k) { match = true; break; }
			}
			if (!match) continue;
			const float* s = localBuf + static_cast<std::size_t>(entry.rigIndex) * 16;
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

	void LocomotionDriver::Impl::CaptureBoneTraceStage(
		Telemetry::BoneTraceFrame* trace,
		Telemetry::BoneTraceStage  stage) const noexcept
	{
		if (!trace) return;
		const auto& clips = ActiveBank().Motion().Clips();
		if (!clips.skeleton) return;
		const auto parents = clips.skeleton->joint_parents();
		const std::size_t s = static_cast<std::size_t>(stage);
		if (s >= Telemetry::kBoneTraceStageCount) return;
		const std::size_t n = std::min<std::size_t>(displayedPose.size(), parents.size());
		Telemetry::CaptureActorSpacePose(
			displayedPose.data(),
			parents.data(),
			n,
			traceOzzJoints,
			trace->stages[s],
			trace->validBoneMask[s]);
		trace->flags |= (Telemetry::BoneTraceFlags::kHasStage0 << static_cast<std::uint32_t>(s));
	}
#endif

	bool LocomotionDriver::Impl::EnsureBound(const RE::BGSModelNode* model, bool allowIncompatibleNotice)
	{
		OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverEnsureBound);
		if (!model || !model->rig || !model->rig->local || !model->rig->local->data) {
			binding.Invalidate();
			failedRig = {};
			return false;
		}
		const auto* rig = model->rig;
		const void* nodesData = model->nodes.data();
		const std::uint32_t nodeCount = model->nodes.size();
		// A new pose buffer can still signal that an incomplete skeleton is ready to retry.
		const RigMath::RigIdentity identity{ model, rig, rig->local->data, nodesData, model->rigBoneCount, nodeCount };
		if ((warnedIncompatibleRig || !allowIncompatibleNotice || model->rigBoneCount < 20u) &&
		    failedRig.ShouldSkip(identity)) {
			if (allowIncompatibleNotice && model->rigBoneCount >= 20u) {
				rigIncompatible = true;
			}
			return false;
		}
		const bool sameSkeleton = binding.MatchesSkeleton(model);
		if (sameSkeleton && binding.nodeCount == nodeCount) {
			return !binding.bones.empty();
		}
		if (binding.MatchesRigGeometry(model) &&
		    binding.hipsNodeIndex < nodeCount &&
		    model->nodes[binding.hipsNodeIndex].rigIndex == binding.hipsRig) {
			// Transient dust/muzzle/VFX node attachments can grow or reallocate model->nodes
			// without changing the underlying rig indices. Verify bound slots in-place to avoid
			// full node-table scans, heap reallocations, and sampleCache invalidation.
			const auto* const nodesPtr = model->nodes.data();
			bool allIntact = !binding.CanHoldWeapon() ||
				(binding.weaponNodeIndex < nodeCount && nodesPtr[binding.weaponNodeIndex].rigIndex == binding.weaponRig);
			for (const auto& b : binding.bones) {
				if (b.nodeIndex >= nodeCount || nodesPtr[b.nodeIndex].rigIndex != b.rigIndex) {
					allIntact = false;
					break;
				}
			}
			if (allIntact) {
				binding.nodesData = nodesData;
				binding.nodeCount = nodeCount;
				return true;
			}
		}

		if (binding.modelNode != model || binding.rig != rig || binding.rigBoneCount != model->rigBoneCount) {
			// The contact plane belongs to the player, not the rig buffers.
			// Attachment changes can rebuild the rig several times during a hold.
			if (binding.modelNode != model) {
				Movement::Directional::ResetSettingsPose();
				wall.Reset();
				wallReach.Reset();
				wallStep.Reset();
			}
			heightScaleComputed = false;
			hasPrevLiveFk = false;
			poseHistory.valid = false;
			handback.Invalidate();
		}
#if OSF_LOCOMOTION_DEV_TELEMETRY
		const RE::BGSModelNode* prevModelNode = binding.modelNode;
		const std::uint16_t prevHipsRig = binding.hipsRig;
		const std::size_t prevBoneCount = binding.bones.size();
#endif
		binding.Invalidate();
		constexpr std::size_t kExpectedDriven = std::size(kDrivenLocomotionBones);
		if (binding.bones.capacity() < kExpectedDriven) {
			binding.bones.reserve(kExpectedDriven);
			binding.drivenOzzIndices.reserve(kExpectedDriven);
			binding.lowerAndWaistOzzIndices.reserve(24u);
			binding.upperOnlyOzzIndices.reserve(kExpectedDriven);
		}
		sampleCache.Clear();
		binding.modelNode = model;
		binding.rig = rig;
		binding.nodesData = nodesData;
		binding.nodeCount = nodeCount;
		binding.rigBoneCount = model->rigBoneCount;

		bool hasLThigh = false;
		bool hasLCalf = false;
		bool hasRThigh = false;
		bool hasRCalf = false;
		for (std::uint32_t idx = 0; idx < nodeCount; ++idx) {
			const auto& entry = model->nodes[idx];
			if (!entry.node || entry.rigIndex >= model->rigBoneCount) {
				continue;
			}
			const char* rawName = entry.node->name.c_str();
			if (!rawName) continue;
			Math::ToLowerInto(rawName, lowerScratch);
			if (lowerScratch == "l_foot") binding.lFootRig = entry.rigIndex;
			else if (lowerScratch == "r_foot") binding.rFootRig = entry.rigIndex;
			else if (lowerScratch == "l_thigh") hasLThigh = true;
			else if (lowerScratch == "l_calf") hasLCalf = true;
			else if (lowerScratch == "r_thigh") hasRThigh = true;
			else if (lowerScratch == "r_calf") hasRCalf = true;
			else if (lowerScratch == "c_hips") {
				binding.hipsRig = entry.rigIndex;
				binding.hipsNodeIndex = idx;
			} else if (lowerScratch == "com") {
				binding.comRig = entry.rigIndex;
			} else if (lowerScratch == "c_waist") {
				binding.waistRig = entry.rigIndex;
			} else if (lowerScratch == "c_spine") {
				binding.spine0Rig = entry.rigIndex;
			} else if (lowerScratch == "c_spine1") {
				binding.spine1Rig = entry.rigIndex;
			} else if (lowerScratch == "c_spine2") {
				binding.spine2Rig = entry.rigIndex;
			} else if (lowerScratch == "c_chest") {
				binding.chestRig = entry.rigIndex;
			}

			if (!IsDrivenLocomotionBoneName(lowerScratch)) {
				continue;
			}
			const auto it = ozzJointByLower.find(lowerScratch);
			if (it == ozzJointByLower.end()) {
				continue;
			}
			constexpr std::array<std::string_view, 4> kWeaponArm{ "r_wrist", "r_forearm", "r_biceps", "r_clavicle" };
			for (std::size_t i = 0; i < kWeaponArm.size(); ++i) {
				if (lowerScratch == kWeaponArm[i]) binding.weaponArm[i] = { entry.rigIndex, it->second };
			}
			const BoneRegion region = ClassifyDrivenBoneRegion(lowerScratch);
			binding.bones.push_back({
				.nodeIndex = idx,
				.rigIndex = entry.rigIndex,
				.ozzIndex = it->second,
				.writeTranslation = (it->second == comOzzIndex),
				.isHeadNeck = IsHeadNeckBoneName(lowerScratch),
				.isWeaponFinger = IsWeaponFingerBoneName(lowerScratch),
				.region = region,
			});
			binding.drivenOzzIndices.push_back(it->second);
			if (region == BoneRegion::kLowerBody || region == BoneRegion::kWaistBridge) {
				binding.lowerAndWaistOzzIndices.push_back(it->second);
			} else {
				binding.upperOnlyOzzIndices.push_back(it->second);
			}
		}

		// Ozz order coalesces history copies, independent of the rig write order.
		std::ranges::sort(binding.drivenOzzIndices);
		std::ranges::sort(binding.lowerAndWaistOzzIndices);
		binding.fullHistory.Bind(binding.drivenOzzIndices);
		binding.lowerHistory.Bind(binding.lowerAndWaistOzzIndices);

		// Partition bound bones into [lower+waist | upper non-head | head+neck] ordered by rigIndex
		// so StampDisplayedPose runs a single branchless prefix loop with linear rig->local access.
		auto boneTier = [](const BoundBone& b) noexcept -> std::uint8_t {
			if (b.region != BoneRegion::kUpperBody) return 0u;
			return b.isHeadNeck ? 2u : 1u;
		};
		std::sort(binding.bones.begin(), binding.bones.end(), [&](const BoundBone& lhs, const BoundBone& rhs) {
			const std::uint8_t tl = boneTier(lhs);
			const std::uint8_t tr = boneTier(rhs);
			if (tl != tr) return tl < tr;
			return lhs.rigIndex < rhs.rigIndex;
		});
		binding.lowerWaistEnd = 0;
		binding.bodyUpperEnd = 0;
		for (const auto& b : binding.bones) {
			const std::uint8_t t = boneTier(b);
			if (t == 0u) ++binding.lowerWaistEnd;
			if (t <= 1u) ++binding.bodyUpperEnd;
		}

		// The weapon can follow the hand only while both hang from the same bone.
		// An equipped weapon can bring a bone of the same name, so the parent decides.
		const auto* parents = rig->parents;
		bool armIntact = parents != nullptr;
		for (std::size_t i = 0; armIntact && i < binding.weaponArm.size(); ++i) {
			const auto bone = binding.weaponArm[i].rigIndex;
			armIntact = bone < binding.rigBoneCount &&
				(i == 0u || parents[binding.weaponArm[i - 1u].rigIndex] == bone);
		}
		if (armIntact) {
			const auto shoulder = parents[binding.weaponArm.back().rigIndex];
			for (std::uint32_t idx = 0; idx < nodeCount && !binding.CanHoldWeapon(); ++idx) {
				const auto& entry = model->nodes[idx];
				if (!entry.node || entry.rigIndex >= binding.rigBoneCount || parents[entry.rigIndex] != shoulder) continue;
				const char* name = entry.node->name.c_str();
				if (!name) continue;
				Math::ToLowerInto(name, lowerScratch);
				if (lowerScratch != "weapon") continue;
				binding.weaponRig = entry.rigIndex;
				binding.weaponNodeIndex = idx;
			}
		}

		// Skip the pose update if a required bone is missing.
		const bool hasCoreRig =
			binding.comRig != UINT16_MAX &&
			binding.hipsRig != UINT16_MAX &&
			binding.lFootRig != UINT16_MAX &&
			binding.rFootRig != UINT16_MAX &&
			hasLThigh && hasLCalf && hasRThigh && hasRCalf;
		if (!hasCoreRig) {
			std::string missingCore;
			auto addMiss = [&](const char* n, bool ok) {
				if (!ok) {
					if (!missingCore.empty()) missingCore += ", ";
					missingCore += n;
				}
			};
			addMiss("COM", binding.comRig != UINT16_MAX);
			addMiss("C_Hips", binding.hipsRig != UINT16_MAX);
			addMiss("L_Thigh", hasLThigh);
			addMiss("L_Calf", hasLCalf);
			addMiss("L_Foot", binding.lFootRig != UINT16_MAX);
			addMiss("R_Thigh", hasRThigh);
			addMiss("R_Calf", hasRCalf);
			addMiss("R_Foot", binding.rFootRig != UINT16_MAX);
			binding.Invalidate();
			failedRig.Remember(identity);
			if (allowIncompatibleNotice && model->rigBoneCount >= 20u) {
				rigIncompatible = true;
				if (!warnedIncompatibleRig) {
					warnedIncompatibleRig = true;
					REX::ERROR("[Locomotion] Incomplete player skeleton (rigBones={}, missing core=[{}]) — reverting to vanilla",
						model->rigBoneCount, missingCore);
					State::InterOp::QueueHudNotice("OSF Locomotion: Incompatible player skeleton — reverted to vanilla");
				}
			}
			return false;
		}
		failedRig = {};
		rigIncompatible = false;

		if (!loggedInitialBind) {
			loggedInitialBind = true;
			std::string missing;
			for (const auto& name : kDrivenLocomotionBones) {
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
			REX::INFO("[Locomotion] Bound player rig ({} driven bones, rigBones={}, L_Foot={}, R_Foot={}, C_Hips={}, Weapon={}, missing=[{}])",
				binding.bones.size(), binding.rigBoneCount, binding.lFootRig, binding.rFootRig, binding.hipsRig, binding.weaponRig, missing);
#if OSF_LOCOMOTION_DEV_TELEMETRY
		} else if (diag.rebindCount < 20 &&
		           (prevModelNode != model || binding.hipsRig != prevHipsRig || binding.bones.size() != prevBoneCount)) {
			++diag.rebindCount;
			REX::INFO("[Locomotion] Rebound player rig #{} ({} driven bones, nodes={}, rigBones={}, L_Foot={}, R_Foot={}, C_Hips={})",
				diag.rebindCount, binding.bones.size(), binding.nodeCount, binding.rigBoneCount, binding.lFootRig, binding.rFootRig, binding.hipsRig);
#endif
		}
		return !binding.bones.empty();
	}

	void LocomotionDriver::Impl::KeepDisplayedLowerBody() noexcept
	{
		for (const auto index : binding.lowerAndWaistOzzIndices) {
			if (index < livePose.size() && index < displayedPose.size()) livePose[index] = displayedPose[index];
		}
	}

	void LocomotionDriver::Impl::CaptureLivePose(const float* localBuf) noexcept
	{
		const auto& refClips = holsteredBank.Motion().Clips();
		const int n = refClips.NumJoints();
		if (static_cast<int>(livePose.size()) != n) {
			livePose.resize(static_cast<std::size_t>(n));
		}
		for (int i = 0; i < n; ++i) {
			const auto& r = refClips.restPose[static_cast<std::size_t>(i)];
			livePose[static_cast<std::size_t>(i)] = {
				.pos = { r.pos[0], r.pos[1], r.pos[2] },
				.rot = { r.rot[0], r.rot[1], r.rot[2], r.rot[3] },
			};
		}
		for (const auto& b : binding.bones) {
			const float* slot = localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
			auto& dst = livePose[b.ozzIndex];
			dst.pos[0] = slot[12];
			dst.pos[1] = slot[13];
			dst.pos[2] = slot[14];
			RigMath::MatrixToUnitQuat(slot, dst.rot);
		}
	}

	void LocomotionDriver::Impl::CaptureExternalHandbackSnapshot(
		const float* localBuf,
		double       nowSec,
		float        deltaTime) noexcept
	{
		if (!localBuf || !holsteredBank.loaded || binding.bones.empty() || nowSec <= handback.timestampSec) {
			return;
		}
		CaptureLivePose(localBuf);
		handback.pose = livePose;
		const double prevAge = (handback.timestampSec >= 0.0) ? (nowSec - handback.timestampSec) : -1.0;
		const float velDt = (prevAge > 1e-3 && prevAge < 0.15)
			? static_cast<float>(prevAge)
			: ((deltaTime > 1e-3f && deltaTime < 0.25f) ? deltaTime : 0.0f);
		if (prevAge >= 0.15) {
			handback.feet.valid = false;
		}
		handback.feet.Update(handback.pose, leftLegChain, rightLegChain, velDt);
		handback.timestampSec = nowSec;
		handback.hasPose = true;
	}

	void LocomotionDriver::Impl::CaptureWaistLivePose(const float* localBuf) noexcept
	{
		const std::size_t n = livePose.size();
		auto readOne = [&](int ozzIdx, std::uint16_t rigIdx) noexcept {
			if (ozzIdx < 0 || static_cast<std::size_t>(ozzIdx) >= n || rigIdx >= binding.rigBoneCount) {
				return;
			}
			const float* slot = localBuf + static_cast<std::size_t>(rigIdx) * 16;
			auto& dst = livePose[static_cast<std::size_t>(ozzIdx)];
			dst.pos[0] = slot[12];
			dst.pos[1] = slot[13];
			dst.pos[2] = slot[14];
			RigMath::MatrixToUnitQuat(slot, dst.rot);
		};
		readOne(waistBridge.com, binding.comRig);
		readOne(waistBridge.hips, binding.hipsRig);
		readOne(waistBridge.waist, binding.waistRig);
		readOne(waistBridge.spine0, binding.spine0Rig);
		readOne(waistBridge.spine1, binding.spine1Rig);
		readOne(waistBridge.spine2, binding.spine2Rig);
		readOne(waistBridge.chest, binding.chestRig);
	}

	// The engine parents Weapon to the chest. Solve it from the displayed arm using
	// the clip's animated wrist grip, or retain the live grip and fingers during travel.
	void LocomotionDriver::Impl::HoldWeapon(const FrameContext& ctx, const float* localBuf, bool stampUpperBody,
		const RigMath::Transform* grip) noexcept
	{
		heldWeapon.reset();
		if (!stampUpperBody || ctx.weaponState == 0u || (!grip && !primaryWeapon.category.swings) || !binding.CanHoldWeapon()) return;
		for (std::size_t i = binding.lowerWaistEnd; !grip && i < binding.bodyUpperEnd; ++i) {
			const auto& b = binding.bones[i];
			if (!b.isWeaponFinger || b.ozzIndex >= displayedPose.size()) continue;
			RigMath::MatrixToUnitQuat(localBuf + static_cast<std::size_t>(b.rigIndex) * 16u, displayedPose[b.ozzIndex].rot);
		}

		const auto readLocal = [localBuf](std::uint16_t rigIndex) noexcept {
			return RigMath::ReadNiTransform(localBuf + static_cast<std::size_t>(rigIndex) * 16u);
		};
		RigMath::Transform nativeHand;
		RigMath::Transform shownHand;
		for (const auto& bone : binding.weaponArm) {
			const auto native = readLocal(bone.rigIndex);
			if (!native || bone.ozzIndex >= displayedPose.size()) return;
			auto shown = *native;
			float rows[12];
			RigMath::QuatToMatrix3x3(displayedPose[bone.ozzIndex].rot, rows);
			shown.row0 = { rows[0], rows[1], rows[2] };
			shown.row1 = { rows[4], rows[5], rows[6] };
			shown.row2 = { rows[8], rows[9], rows[10] };
			nativeHand = RigMath::Compose(*native, nativeHand);
			shownHand = RigMath::Compose(shown, shownHand);
		}
		if (grip) {
			heldWeapon = RigMath::Compose(shownHand, *grip);
		} else if (const auto weapon = readLocal(binding.weaponRig)) {
			heldWeapon = RigMath::Compose(shownHand, RigMath::Relative(nativeHand, *weapon));
		}
	}

	bool LocomotionDriver::Impl::StampAttack(const RE::BGSModelNode* model, float* localBuf, const FrameContext& ctx,
		MeleeSample& sample, float deltaTime) noexcept
	{
		const auto& clip = *sample.clip;
		const auto frame = static_cast<unsigned>(sample.frame);
		const float t = sample.frame - frame;
		const auto& a = clip.frames[frame];
		const auto& b = clip.frames[frame + 1];
		// Ease the last few frames back into the live follow-through. The
		// regular bank inertializes from these legs when free movement resumes.
		const float release = Math::Smoothstep(static_cast<float>(clip.free - std::min(clip.free - clip.hit, 4u)),
			static_cast<float>(clip.free), sample.frame);
		CaptureLivePose(localBuf);
		targetPose = livePose;
		for (std::size_t i = 0; i < meleeJoints.size(); ++i) {
			const auto index = meleeJoints[i];
			if (index < 0) continue;
			auto& joint = targetPose[index];
			Math::QuatSlerp(a.rotations[i], b.rotations[i], t, joint.rot);
			if (release > 0.0f) Math::QuatSlerp(joint.rot, livePose[index].rot, release, joint.rot);
			if (index == comOzzIndex) {
				for (unsigned j = 0; j < 3; ++j) {
					joint.pos[j] = std::lerp(std::lerp(a.com[j], b.com[j], t), livePose[index].pos[j], release);
				}
			}
		}
		if (sample.entering) {
			meleePlant = {};
			if (mode != DriveMode::kMelee) {
				// The graph may already be airborne in its own sprint slash.
				// Start on the feet we showed, retaining native arms only when
				// the outgoing locomotion pass did not own them.
				const bool showing = mode == DriveMode::kActive || mode == DriveMode::kReleasing;
				if (showing && !lastStampedUpperBody) KeepDisplayedLowerBody();
				inertializer.SeedDisplayed(showing && lastStampedUpperBody ? displayedPose : livePose);
				ResetTransientBankState(ctx.headingRad, ctx.capsulePos, true);
			} else if (leftLegChain.Valid() && rightLegChain.Valid()) {
				meleePlant.Begin(ComputeFootPositions(displayedPose, leftLegChain, rightLegChain),
					ComputeFootPositions(targetPose, leftLegChain, rightLegChain));
			}
			inertializer.TriggerTransition(targetPose, MeleePlant::kBlendSec);
		}
		meleePlant.Apply(sample, deltaTime);
		inertializer.Update(targetPose, deltaTime, displayedPose);
		const auto grip = sample.Grip();
		HoldWeapon(ctx, localBuf, true, &grip);
		if (!heldWeapon || !StampDisplayedPose(model, localBuf, true, true)) return false;
		lastStampedUpperBody = true;
		lastStampedHeadNeck = true;
		mode = DriveMode::kMelee;
		wasActiveLastFrame = false;
		poseHistory.valid = false;
		offsetRoot.SyncCapsuleHeading(ctx.headingRad);
		offsetRoot.SyncCapsulePosition(ctx.capsulePos.x, ctx.capsulePos.y);
		return true;
	}

	bool LocomotionDriver::Impl::StampDisplayedPose(
		const RE::BGSModelNode*          model,
		float*                           localBuf,
		bool                             stampUpperBody,
		bool                             stampHeadNeck,
		const OSFLocomotionBlackboardV1* replay) const noexcept
	{
		if (!model || !localBuf || displayedPose.size() != static_cast<std::size_t>(holsteredBank.Motion().Clips().NumJoints())) {
			return false;
		}
		const auto stampEnd = PoseStampCount(binding.lowerWaistEnd, binding.bodyUpperEnd,
			binding.bones.size(), stampUpperBody, stampHeadNeck, replay, lastStampedFirstPerson);
		if (stampEnd == 0u) return false;
		const std::uint32_t nodeCount = model->nodes.size();
		const auto* const nodesPtr = model->nodes.data();
		const auto* const bonesPtr = binding.bones.data();
		const auto* const posePtr = displayedPose.data();
		constexpr std::size_t kPrefetchAhead = 4u;
		for (std::size_t p = 0u; p < kPrefetchAhead && p < stampEnd; ++p) {
			const std::uint32_t ni = bonesPtr[p].nodeIndex;
			if (ni < nodeCount) {
				if (const auto* n = nodesPtr[ni].node) {
					_mm_prefetch(reinterpret_cast<const char*>(&n->local), _MM_HINT_T0);
				}
			}
		}
		for (std::size_t i = 0u; i < stampEnd; ++i) {
			if (i + kPrefetchAhead < stampEnd) {
				const std::uint32_t ni = bonesPtr[i + kPrefetchAhead].nodeIndex;
				if (ni < nodeCount) {
					if (const auto* n = nodesPtr[ni].node) {
						_mm_prefetch(reinterpret_cast<const char*>(&n->local), _MM_HINT_T0);
					}
				}
			}
			const auto& b = bonesPtr[i];
			const auto& src = posePtr[b.ozzIndex];
			float* slot = localBuf + static_cast<std::size_t>(b.rigIndex) * 16u;
			// Build the 3x4 rotation rows in local stack storage once and write both rig->local
			// and NiAVObject::local without reading back from rig->local (avoids store-forwarding stalls).
			alignas(16) float mat[12];
			RigMath::QuatToMatrix3x3(src.rot, mat);
			std::memcpy(slot, mat, sizeof(mat));
			if (b.writeTranslation) {
				slot[12] = src.pos[0];
				slot[13] = src.pos[1];
				slot[14] = src.pos[2];
			}
			// Mirror rotation and COM translation to NiAVObject::local (+0x40).
			// BSFadeNode::Update (0x142419b00, NiUpdateData bit 4 clear on prop or
			// VFX attach) and slot-1 rebuilds (0x14064e6b0) can reuse that pose.
			if (b.nodeIndex < nodeCount) {
				if (auto* node = nodesPtr[b.nodeIndex].node) {
					float* nodeLocal = reinterpret_cast<float*>(&node->local);
					std::memcpy(nodeLocal, mat, sizeof(mat));
					if (b.writeTranslation) {
						nodeLocal[12] = src.pos[0];
						nodeLocal[13] = src.pos[1];
						nodeLocal[14] = src.pos[2];
					}
				}
			}
			// Preserve live scale in slot[15] and nodeLocal[15] so character scaling/morphs stay intact.
		}
		if (heldWeapon && stampEnd > binding.lowerWaistEnd) {
			const auto& w = *heldWeapon;
			const float mat[15]{
				w.row0.x, w.row0.y, w.row0.z, 0.0f,
				w.row1.x, w.row1.y, w.row1.z, 0.0f,
				w.row2.x, w.row2.y, w.row2.z, 0.0f,
				w.pos.x, w.pos.y, w.pos.z
			};
			std::memcpy(localBuf + static_cast<std::size_t>(binding.weaponRig) * 16u, mat, sizeof(mat));
			if (binding.weaponNodeIndex < nodeCount) {
				if (auto* node = nodesPtr[binding.weaponNodeIndex].node) std::memcpy(&node->local, mat, sizeof(mat));
			}
		}
		return true;
	}

	bool LocomotionDriver::Impl::HoldFurniturePose(const RE::BGSModelNode* model, float* localBuf, std::uint32_t leaseMask) noexcept
	{
		if (furniturePose.empty()) return false;
		displayedPose = furniturePose;
		heldWeapon.reset();
		lastStampedUpperBody = !YieldsUpperBody(leaseMask);
		lastStampedHeadNeck = (leaseMask & kOSFLease_YieldHeadNeck) == 0u;
		if (!StampDisplayedPose(model, localBuf, lastStampedUpperBody, lastStampedHeadNeck)) return false;
		mode = DriveMode::kHoldingFurniturePose;
		return true;
	}

	void LocomotionDriver::Impl::ApplyAdditiveAerialOverlayToLiveRig(
		const RE::BGSModelNode*     model,
		float*                      localBuf,
		const AerialDynamicsOutput& out,
		bool                        yieldHeadNeck) noexcept
	{
		if (!model || !localBuf || !out.IsNonZero() || !aerialChain.HasSpine()) {
			return;
		}
		const int n = holsteredBank.Motion().Clips().NumJoints();
		if (static_cast<int>(livePose.size()) != n) {
			livePose.resize(static_cast<std::size_t>(n));
		}

		auto isAerialAdditiveOzz = [&](std::uint16_t ozzIdx) noexcept -> bool {
			const int idx = static_cast<int>(ozzIdx);
			if (idx == aerialChain.com) return true;
			for (int s : aerialChain.spine) {
				if (s >= 0 && idx == s) return true;
			}
			if (!yieldHeadNeck) {
				for (int h : aerialChain.head) {
					if (h >= 0 && idx == h) return true;
				}
			}
			return false;
		};

		for (const auto& b : binding.bones) {
			if (!isAerialAdditiveOzz(b.ozzIndex) || b.rigIndex >= binding.rigBoneCount) {
				continue;
			}
			const float* slot = localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
			auto& dst = livePose[b.ozzIndex];
			dst.pos[0] = slot[12];
			dst.pos[1] = slot[13];
			dst.pos[2] = slot[14];
			RigMath::MatrixToUnitQuat(slot, dst.rot);
		}

		AerialBodyDynamicsController::ApplyToPose(
			livePose, aerialChain, out,
			/*combatLowerOnly=*/false,
			yieldHeadNeck,
			/*applyLegTrail=*/false,
			/*applyAdditiveGaze=*/true);

		const std::uint32_t nodeCount = model->nodes.size();
		for (const auto& b : binding.bones) {
			if (!isAerialAdditiveOzz(b.ozzIndex) || b.rigIndex >= binding.rigBoneCount) {
				continue;
			}
			const auto& src = livePose[b.ozzIndex];
			float* slot = localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
			RigMath::QuatToMatrix3x3(src.rot, slot);
			if (b.nodeIndex < nodeCount) {
				if (auto* node = model->nodes[b.nodeIndex].node) {
					float* nodeLocal = reinterpret_cast<float*>(&node->local);
					std::memcpy(nodeLocal, slot, 12 * sizeof(float));
				}
			}
		}
	}

	bool LocomotionDriver::Impl::ComputeLiveFootFeatures(
		const RE::BGSModelNode*  model,
		const FrameContext&      ctx,
		float                    deltaTime,
		Matching::QueryFeatures& ioQuery) noexcept
	{
		if (!ctx.hasPreRoot || !model->rig || !model->rig->local || !model->rig->local->data || !model->rig->parents) {
			return false;
		}
		const std::uint32_t rootCount = static_cast<std::uint32_t>(model->rootGroupA) + model->rootGroupB;
		if (rootCount == 0 ||
			binding.lFootRig >= model->rigBoneCount ||
			binding.rFootRig >= model->rigBoneCount ||
			binding.hipsRig >= model->rigBoneCount) {
			return false;
		}
		const float* locals = reinterpret_cast<const float*>(model->rig->local->data);
		const auto lfW = RigMath::ComposeBoneWorld(locals, model->rig->parents, model->rig->order,
			rootCount, model->rigBoneCount, binding.lFootRig, ctx.preRoot);
		const auto rfW = RigMath::ComposeBoneWorld(locals, model->rig->parents, model->rig->order,
			rootCount, model->rigBoneCount, binding.rFootRig, ctx.preRoot);
		const auto hpW = RigMath::ComposeBoneWorld(locals, model->rig->parents, model->rig->order,
			rootCount, model->rigBoneCount, binding.hipsRig, ctx.preRoot);
		if (!lfW || !rfW || !hpW) {
			return false;
		}

		const auto lf = RigMath::InversePoint(ctx.preRoot, lfW->pos);
		const auto rf = RigMath::InversePoint(ctx.preRoot, rfW->pos);
		const auto hp = RigMath::InversePoint(ctx.preRoot, hpW->pos);

		ioQuery.lFootLocal[0] = lf.x; ioQuery.lFootLocal[1] = lf.y; ioQuery.lFootLocal[2] = lf.z;
		ioQuery.rFootLocal[0] = rf.x; ioQuery.rFootLocal[1] = rf.y; ioQuery.rFootLocal[2] = rf.z;

		if (hasPrevLiveFk && deltaTime > 1e-3f && deltaTime < 0.25f) {
			ioQuery.lFootVel[0] = std::clamp((lf.x - prevLiveLFoot.x) / deltaTime, -8.0f, 8.0f);
			ioQuery.lFootVel[1] = std::clamp((lf.y - prevLiveLFoot.y) / deltaTime, -8.0f, 8.0f);
			ioQuery.lFootVel[2] = std::clamp((lf.z - prevLiveLFoot.z) / deltaTime, -8.0f, 8.0f);
			ioQuery.rFootVel[0] = std::clamp((rf.x - prevLiveRFoot.x) / deltaTime, -8.0f, 8.0f);
			ioQuery.rFootVel[1] = std::clamp((rf.y - prevLiveRFoot.y) / deltaTime, -8.0f, 8.0f);
			ioQuery.rFootVel[2] = std::clamp((rf.z - prevLiveRFoot.z) / deltaTime, -8.0f, 8.0f);
			ioQuery.hipsVel[0] = std::clamp((hp.x - prevLiveHips.x) / deltaTime, -8.0f, 8.0f);
			ioQuery.hipsVel[1] = std::clamp((hp.y - prevLiveHips.y) / deltaTime, -8.0f, 8.0f);
			ioQuery.hipsVel[2] = std::clamp((hp.z - prevLiveHips.z) / deltaTime, -8.0f, 8.0f);
		}
		prevLiveLFoot = lf;
		prevLiveRFoot = rf;
		prevLiveHips = hp;
		hasPrevLiveFk = true;
		return true;
	}
}
