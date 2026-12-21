#include "Animation/LocomotionDriverInternal.h"

#if !OSF_LOCOMOTION_PACKED
#	include "Animation/ClipLoader.h"
#endif
#include "Animation/LocomotionPack.h"
#include "Telemetry/RuntimeProfiler.h"

#include "ozz/animation/runtime/sampling_job.h"

#include <Windows.h>
#include <ShlObj.h>
#ifdef ERROR
#	undef ERROR
#endif

#include <chrono>
#include <cstring>
#include <exception>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace OSF::Locomotion::Animation
{
	namespace
	{
#if !OSF_LOCOMOTION_PACKED
		// Store compiled `.ozzcache` packs under %LOCALAPPDATA%\OSF Locomotion\cache\ so MO2
		// Overwrite stays clean and OneDrive Documents sync cannot lock cache files.
		std::filesystem::path ResolveOzzCachePath(const std::filesystem::path& mmdbPath)
		{
			const auto stem = mmdbPath.stem();
			if (!stem.empty()) {
				PWSTR localAppData = nullptr;
				const HRESULT hr = SHGetKnownFolderPath(FOLDERID_LocalAppData, 0, nullptr, &localAppData);
				if (SUCCEEDED(hr) && localAppData) {
					std::filesystem::path cachePath(localAppData);
					CoTaskMemFree(localAppData);
					cachePath /= L"OSF Locomotion";
					cachePath /= L"cache";
					cachePath /= stem;
					cachePath += L".ozzcache";
					return cachePath;
				}
				if (localAppData) {
					CoTaskMemFree(localAppData);
				}
			}
			auto fallback = mmdbPath;
			fallback.replace_extension(".ozzcache");
			return fallback;
		}

		bool LoadLooseBank(
			const std::filesystem::path& path,
			Matching::MotionDatabase&    db,
			ClipLibrary&                 clips,
			Telemetry::BootStage         dbStage,
			Telemetry::BootStage         clipsStage,
			bool&                        cacheHit)
		{
			std::string error;
			const auto dbStart = OSF_PERF_NOW_TICKS();
			if (!db.LoadFromFile(path, error)) {
				REX::ERROR("[Locomotion] Failed to load '{}': {}", path.string(), error);
				return false;
			}
			OSF_PERF_RECORD_BOOT_SINCE(dbStage, dbStart);
			std::vector<std::string> paths;
			paths.reserve(db.clips.size());
			for (const auto& clip : db.clips) paths.push_back(clip.glbRelPath);
			const auto start = OSF_PERF_NOW_TICKS();
			if (!LoadClipLibrary(db.rootDir, paths, clips, error, ResolveOzzCachePath(path), &cacheHit)) {
				REX::ERROR("[Locomotion] Failed to load clips from '{}': {}", db.rootDir.string(), error);
				return false;
			}
			OSF_PERF_RECORD_BOOT_SINCE(clipsStage, start);
			return true;
		}
#endif
	}

	bool LocomotionDriver::LoadDefaultDatabase(const std::filesystem::path& pluginDir)
	{
		const auto root = pluginDir / "OSF" / "Locomotion";
		std::scoped_lock l{ m_impl->lock };
		m_impl->loaded.store(false, std::memory_order_release);
		m_impl->holsteredBank.loaded = false;
		m_impl->combatBank.loaded = false;
		m_impl->holsteredBank.SelectVariant(nullptr);
		m_impl->combatBank.SelectVariant(nullptr);
		m_impl->selectByState = false;
		m_impl->packs = {};
		LocomotionPack assets;
		std::string error;
#if OSF_LOCOMOTION_PACKED
		const auto path = root / "Locomotion.ozzpack";
		const auto start = std::chrono::steady_clock::now();
		if (!assets.Load(path, error)) {
			REX::ERROR("[Locomotion] Cannot load '{}': {}", path.string(), error);
			return false;
		}
		const auto ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
		REX::INFO("[Locomotion] Verified Locomotion.ozzpack checksum={:016x} load={:.2f}ms", assets.checksum, ms);
		InstallHolstered(path, assets, pluginDir);
		if (!InstallCombat(path, assets)) return false;
#else
		using enum Telemetry::BootStage;
		const auto holsteredPath = root / "gasp_holstered" / "holstered.mmdb";
		bool hCacheHit = false;
		if (!LoadLooseBank(holsteredPath, assets.holsteredDb, assets.holsteredClips,
			kHolsteredMmdb, kHolsteredGlbs, hCacheHit)) return false;

		const auto tAdd0 = OSF_PERF_NOW_TICKS();
		if (!assets.leans.LoadFromFile(holsteredPath.parent_path() / "holstered_leans.mmlp", error)) {
			REX::INFO("[Locomotion] Additive leans unavailable ({}), using procedural fallback", error);
		}
		if (!assets.aimOffset.LoadFromFile(holsteredPath.parent_path() / "holstered_aimoffset.mmao", error)) {
			REX::INFO("[Locomotion] AimOffset unavailable ({}), using procedural fallback", error);
		}
		const auto names = assets.holsteredClips.skeleton->joint_names();
		const std::vector<std::string> jointNames(names.begin(), names.end());
		assets.leans.BindSkeleton(jointNames);
		assets.aimOffset.BindSkeleton(jointNames);
		OSF_PERF_RECORD_BOOT_SINCE(kAdditiveTables, tAdd0);
		InstallHolstered(holsteredPath, assets, pluginDir);

		const auto combatPath = root / "gasp_combat" / "combat.mmdb";
		bool cCacheHit = false;
		if (!std::filesystem::is_regular_file(combatPath)) {
			REX::INFO("[Locomotion] Optional combat database '{}' not found", combatPath.string());
		} else if (LoadLooseBank(combatPath, assets.combatDb, assets.combatClips,
			kCombatMmdb, kCombatGlbs, cCacheHit)) {
			(void)InstallCombat(combatPath, assets);
#if OSF_LOCOMOTION_PROFILING
			const auto& prof = Telemetry::RuntimeProfiler::GetSingleton();
			REX::INFO("[PerfBoot] holstered.mmdb={:.1f}ms holstered_clips={:.1f}ms({}) additive={:.1f}ms combat.mmdb={:.1f}ms combat_clips={:.1f}ms({})",
				prof.BootMs(kHolsteredMmdb), prof.BootMs(kHolsteredGlbs), hCacheHit ? "ozzcache" : "cold_glb",
				prof.BootMs(kAdditiveTables), prof.BootMs(kCombatMmdb), prof.BootMs(kCombatGlbs),
				cCacheHit ? "ozzcache" : "cold_glb");
#endif
		}
#endif
		// Optional providers never gate the base install. Resolve before the
		// first compose, including the unknown-sex (universal) fallback.
		try {
			const ResolvedBank empty;
			const auto report = m_impl->packs.Load(root / "Packs", m_impl->holsteredBank.Base(),
				m_impl->combatBank.loaded ? m_impl->combatBank.Base() : empty, PackEquipment::Resolve);
			for (const auto& message : report.warnings)
				REX::WARN("[Locomotion] Animation packs: {}", message);
			for (const auto& id : report.loaded)
				REX::INFO("[Locomotion] Loaded animation pack '{}'", id);
			m_impl->selectByState = m_impl->packs.HasSexOverrides() || m_impl->packs.HasConditions();
			if (m_impl->packs.NeedsEquipment() && !PackEquipment::Available())
				REX::WARN("[Locomotion] Primary equipment unavailable, ignoring equippedWeapon and weaponType conditions");
			m_impl->weaponTypes = nullptr;
			if (m_impl->packs.NeedsWeaponType() && PackEquipment::Available()) {
				// Immutable session IDs only. Queued reads may outlive the current world.
				static const auto types = []() -> std::optional<PackEquipment::TypeKeywords> {
					PackEquipment::TypeKeywords keys;
					if (!keys.Bind(PackEquipment::Resolve)) return {};
					return keys;
				}();
				if (types) m_impl->weaponTypes = &*types;
				else REX::WARN("[Locomotion] Missing base category keywords, ignoring weaponType conditions");
			}
			PackEquipment::Reset();
			if (!m_impl->packs.HasConditions()) {
				const auto initial = m_impl->packs.Select({});
				m_impl->holsteredBank.SelectVariant(initial.holstered);
				m_impl->combatBank.SelectVariant(initial.combat);
				if (initial.combat) RefreshCombatIdle();
			}
		} catch (const std::exception& ex) {
			m_impl->holsteredBank.SelectVariant(nullptr);
			m_impl->combatBank.SelectVariant(nullptr);
			m_impl->selectByState = false;
			m_impl->packs = {};
			REX::WARN("[Locomotion] Using built-in animations after pack error: {}", ex.what());
		}
		m_impl->loaded.store(true, std::memory_order_release);
		return true;
	}

	void LocomotionDriver::InstallHolstered(
		const std::filesystem::path&                  source,
		LocomotionPack&                               assets,
		[[maybe_unused]] const std::filesystem::path& pluginDir)
	{
		m_impl->holsteredBank.BindBase(BankKind::Holstered, std::move(assets.holsteredDb), std::move(assets.holsteredClips));
		const auto& hDb = m_impl->holsteredBank.Motion().Database();
		const auto& hClips = m_impl->holsteredBank.Motion().Clips();
		const int numJoints = hClips.NumJoints();
		const auto numSoaJoints = static_cast<std::size_t>(hClips.skeleton->num_soa_joints());
		for (auto& ctx : m_impl->samplingCtxs) ctx.Resize(numJoints);
		m_impl->sampleCache.Resize(numSoaJoints);
		for (auto& soa : m_impl->slotSoa) soa.resize(numSoaJoints);
		for (auto& jw : m_impl->slotJointWeights) jw.assign(numSoaJoints, ozz::math::simd_float4::one());
		m_impl->ozzJointBlendTier.assign(static_cast<std::size_t>(numJoints), 0u);
		m_impl->blendedSoa.resize(numSoaJoints);
		m_impl->livePose.resize(static_cast<std::size_t>(numJoints));
		m_impl->targetPose.resize(static_cast<std::size_t>(numJoints));
		m_impl->displayedPose.resize(static_cast<std::size_t>(numJoints));
		m_impl->blendStack.Reset();
		m_impl->inertializer.Resize(static_cast<std::size_t>(numJoints));
		m_impl->stackInertializer.Resize(static_cast<std::size_t>(numJoints));
		m_impl->upperBodyRelease.Reset();

		m_impl->ozzJointByLower.clear();
		m_impl->comOzzIndex = UINT16_MAX;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		m_impl->traceOzzJoints.fill(-1);
#endif
		const auto names = hClips.skeleton->joint_names();
		for (int i = 0; i < numJoints; ++i) {
			const auto lower = Math::ToLower(names[i]);
			m_impl->ozzJointByLower[lower] = static_cast<std::uint16_t>(i);
			if (lower == "com") {
				m_impl->comOzzIndex = static_cast<std::uint16_t>(i);
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			const auto tb = Telemetry::FindTrackedBoneIndex(lower);
			if (tb >= 0) {
				m_impl->traceOzzJoints[static_cast<std::size_t>(tb)] = static_cast<std::int16_t>(i);
			}
#endif
			m_impl->ozzJointBlendTier[static_cast<std::size_t>(i)] = BlendTier(lower);
		}
		BuildBlendTierFactors(m_impl->ozzJointBlendTier, numSoaJoints, m_impl->ozzBlendTierFactor);

		auto findJoint = [&](const char* name) -> int {
			const auto it = m_impl->ozzJointByLower.find(name);
			return it != m_impl->ozzJointByLower.end() ? static_cast<int>(it->second) : -1;
		};
		m_impl->leftLegChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.thigh = findJoint("l_thigh"),
			.calf = findJoint("l_calf"),
			.foot = findJoint("l_foot"),
			.toe = findJoint("l_toe"),
		};
		m_impl->rightLegChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.thigh = findJoint("r_thigh"),
			.calf = findJoint("r_calf"),
			.foot = findJoint("r_foot"),
			.toe = findJoint("r_toe"),
		};
		m_impl->spineChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.spine = {
				findJoint("c_spine"),
				findJoint("c_spine1"),
				findJoint("c_spine2"),
				findJoint("c_chest"),
			},
		};
		m_impl->waistBridge = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.waist = findJoint("c_waist"),
			.spine0 = findJoint("c_spine"),
			.spine1 = findJoint("c_spine1"),
			.spine2 = findJoint("c_spine2"),
			.chest = findJoint("c_chest"),
		};
		m_impl->upperBodyChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.spine = m_impl->spineChain.spine,
			.head = {
				findJoint("c_neck"),
				findJoint("c_neck1"),
				findJoint("c_head"),
			},
		};
		m_impl->aerialChain = {
			.com = m_impl->upperBodyChain.com,
			.hips = m_impl->upperBodyChain.hips,
			.spine = m_impl->upperBodyChain.spine,
			.head = m_impl->upperBodyChain.head,
			.lThigh = m_impl->leftLegChain.thigh,
			.rThigh = m_impl->rightLegChain.thigh,
		};
		m_impl->armClearanceChain = {
			.com = findJoint("com"),
			.spine = m_impl->spineChain.spine,
			.lClavicle = findJoint("l_clavicle"),
			.lBiceps = findJoint("l_biceps"),
			.lForearm = findJoint("l_forearm"),
			.lWrist = findJoint("l_wrist"),
			.rClavicle = findJoint("r_clavicle"),
			.rBiceps = findJoint("r_biceps"),
			.rForearm = findJoint("r_forearm"),
			.rWrist = findJoint("r_wrist"),
		};

		m_impl->wallReach.Bind(findJoint);
		if (m_impl->armClearanceChain.Valid()) {
			float bindW[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
			const auto comIdx = static_cast<std::size_t>(m_impl->armClearanceChain.com);
			if (comIdx < hClips.restPose.size()) {
				for (int k = 0; k < 4; ++k) bindW[k] = hClips.restPose[comIdx].rot[k];
			}
			for (int idx : m_impl->armClearanceChain.spine) {
				if (idx >= 0 && static_cast<std::size_t>(idx) < hClips.restPose.size()) {
					float nextW[4];
					Math::QuatMul(bindW, hClips.restPose[static_cast<std::size_t>(idx)].rot, nextW);
					for (int k = 0; k < 4; ++k) bindW[k] = nextW[k];
				}
			}
			for (int k = 0; k < 4; ++k) m_impl->armClearanceChain.chestBindW[k] = bindW[k];
		}
		m_impl->groundedBodyChain = {
			.com = m_impl->upperBodyChain.com,
			.spine = m_impl->upperBodyChain.spine,
			.head = m_impl->upperBodyChain.head,
		};
		m_impl->restLegSpan = 0.0f;
		if (m_impl->leftLegChain.Valid()) {
			std::vector<Matching::InertialPoseJoint> restJoints(hClips.restPose.size());
			for (std::size_t i = 0; i < hClips.restPose.size(); ++i) {
				for (int k = 0; k < 3; ++k) restJoints[i].pos[k] = hClips.restPose[i].pos[k];
				for (int k = 0; k < 4; ++k) restJoints[i].rot[k] = hClips.restPose[i].rot[k];
			}
			m_impl->restLegSpan = Impl::MeasureLegSpan(restJoints, m_impl->leftLegChain);
		}
		m_impl->offsetRoot.Reset();
		m_impl->combatTurnGate.Reset();
		m_impl->leanLib = std::move(assets.leans);
		m_impl->aimOffsetLib = std::move(assets.aimOffset);
		if (m_impl->leanLib.IsLoaded()) {
			REX::INFO("[Locomotion] Loaded additive leans ({} poses, {}/{} upper-body bones bound)",
				AdditiveLeanLibrary::kPoseCount, m_impl->leanLib.BoundBoneCount(), m_impl->leanLib.BoneCount());
		}
		if (m_impl->aimOffsetLib.IsLoaded()) {
			REX::INFO("[Locomotion] Loaded 2D AimOffset ({} poses, {}/{} upper-body bones bound)",
				m_impl->aimOffsetLib.PoseCount(), m_impl->aimOffsetLib.BoundBoneCount(), m_impl->aimOffsetLib.BoneCount());
		}
		m_impl->leanAndLook.Reset();
		m_impl->groundedDynamics.Reset();
		m_impl->aerialDynamics.Reset();
		m_impl->armClearance.Reset();
		m_impl->footLock.Reset();
		m_impl->hasPrevGroundedSpeed = false;
		m_impl->smoothedForwardDecelMps2 = 0.0f;
		m_impl->combatCrouchLiftAlpha = 0.0f;
		m_impl->footstepCtrl.Reset();
		m_impl->turnPhase.Reset();
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::error_code noBreakEc;
		if (!std::filesystem::exists(pluginDir / ".no-idle-breaks", noBreakEc)) {
			m_impl->idleBreak.Configure(hDb, static_cast<std::uint32_t>(GetTickCount64() ^ 0x5A17E3C1u));
		} else {
			REX::INFO("[Locomotion] Dev marker '.no-idle-breaks' present — idle breaks disabled for steady-pose audit");
		}
#else
		m_impl->idleBreak.Configure(hDb, static_cast<std::uint32_t>(GetTickCount64() ^ 0x5A17E3C1u));
#endif
		m_impl->holsteredBank.standToCrouchClip = -1;
		m_impl->holsteredBank.crouchToStandClip = -1;
		for (std::size_t i = 0; i < hDb.clips.size(); ++i) {
			const auto& c = hDb.clips[i];
			if (c.isStanceTransition) {
				if (c.isCrouch) m_impl->holsteredBank.standToCrouchClip = static_cast<std::int32_t>(i);
				else m_impl->holsteredBank.crouchToStandClip = static_cast<std::int32_t>(i);
			}
		}

		m_impl->holsteredBank.loaded = true;
		m_impl->binding.Invalidate();
		m_impl->mode = DriveMode::kInactive;
		m_impl->activeBankMode = BankMode::kNone;
		m_impl->releaseBankMode = BankMode::kNone;
		m_impl->currentClip = -1;

		std::size_t arcLoopCount = 0;
		for (const auto& c : hDb.clips) {
			if (c.isArcLoop) ++arcLoopCount;
		}
		REX::INFO("[Locomotion] Loaded holstered bank '{}' ({} clips [{} idle breaks ({} stand + {} crouch), {} jump/fall/land, {} slide, {} curved arcs], {} frames, {} joints)",
			source.string(), hDb.clips.size(), m_impl->idleBreak.BreakClipCount(),
			m_impl->idleBreak.StandBreakClipCount(), m_impl->idleBreak.CrouchBreakClipCount(),
			m_impl->holsteredBank.airborne.JumpClipCount(),
			m_impl->holsteredBank.slide.SlideClipCount(),
			arcLoopCount, hDb.frames.size(), numJoints);
	}

	bool LocomotionDriver::InstallCombat(const std::filesystem::path& source, LocomotionPack& assets)
	{
		auto& newClips = assets.combatClips;
		// Verify skeleton compatibility with holstered bank so shared ozz joint indices stay exact.
		const int expectedJoints = m_impl->holsteredBank.Motion().Clips().NumJoints();
		if (newClips.NumJoints() != expectedJoints) {
			REX::ERROR("[Locomotion] Combat skeleton joint count mismatch ({} vs expected {})",
				newClips.NumJoints(), expectedJoints);
			return false;
		}
		const auto hNames = m_impl->holsteredBank.Motion().Clips().skeleton->joint_names();
		const auto cNames = newClips.skeleton->joint_names();
		for (int i = 0; i < expectedJoints; ++i) {
			if (Math::ToLower(hNames[i]) != Math::ToLower(cNames[i])) {
				REX::ERROR("[Locomotion] Combat skeleton joint #{} mismatch ('{}' vs '{}')",
					i, cNames[i], hNames[i]);
				return false;
			}
		}

		m_impl->combatBank.BindBase(BankKind::Combat, std::move(assets.combatDb), std::move(newClips));
		const auto& cDb = m_impl->combatBank.Motion().Database();
		m_impl->combatBank.standToCrouchClip = -1;
		m_impl->combatBank.crouchToStandClip = -1;
		auto& standIdleClip = m_impl->combatBank.standIdle;
		auto& crouchIdleClip = m_impl->combatBank.crouchIdle;
		standIdleClip = crouchIdleClip = -1;
		std::size_t pivotCount = 0;
		std::size_t boxCount = 0;
		std::size_t standTurnCount = 0;
		for (std::size_t i = 0; i < cDb.clips.size(); ++i) {
			const auto& c = cDb.clips[i];
			if (c.isStanceTransition) {
				if (c.isCrouch) m_impl->combatBank.standToCrouchClip = static_cast<std::int32_t>(i);
				else m_impl->combatBank.crouchToStandClip = static_cast<std::int32_t>(i);
			}
			if (c.gait == Matching::ClipGait::kIdle && c.isLoop) {
				if (c.isCrouch && crouchIdleClip < 0) crouchIdleClip = static_cast<std::int32_t>(i);
				else if (!c.isCrouch && standIdleClip < 0) standIdleClip = static_cast<std::int32_t>(i);
			}
			if (c.isPivot) ++pivotCount;
			if (c.isBoxCut) ++boxCount;
			if (c.isStandTurn) ++standTurnCount;
		}
		RefreshCombatIdle();
		m_impl->combatBank.loaded = true;

		REX::INFO("[Locomotion] Loaded combat bank '{}' ({} clips [{} pivots, {} boxCuts, {} standTurns, {} jump/fall/land, {} slide], {} frames)",
			source.string(), cDb.clips.size(), pivotCount, boxCount, standTurnCount,
			m_impl->combatBank.airborne.JumpClipCount(),
			m_impl->combatBank.slide.SlideClipCount(), cDb.frames.size());
		return true;
	}

	void LocomotionDriver::RefreshCombatIdle()
	{
		const auto& cClips = m_impl->combatBank.Motion().Clips();
		const int expectedJoints = cClips.NumJoints();
		m_impl->combatBank.hasIdleHipsRef = false;
		if (m_impl->waistBridge.com >= 0 && m_impl->waistBridge.hips >= 0) {
			auto captureIdleHipsRef = [&](std::int32_t clipIdx, float outRef[4]) -> bool {
				if (clipIdx < 0 || static_cast<std::size_t>(clipIdx) >= cClips.animations.size()) {
					return false;
				}
				ozz::animation::SamplingJob job;
				job.animation = cClips.animations[static_cast<std::size_t>(clipIdx)].get();
				job.context = &m_impl->samplingCtxs[0];
				job.ratio = 0.0f;
				job.output = ozz::make_span(m_impl->slotSoa[0]);
				if (!job.Run()) {
					return false;
				}
				UnpackSoaToAoS(m_impl->slotSoa[0], expectedJoints, m_impl->targetPose);
				const auto comI = static_cast<std::size_t>(m_impl->waistBridge.com);
				const auto hipsI = static_cast<std::size_t>(m_impl->waistBridge.hips);
				Math::QuatMul(m_impl->targetPose[comI].rot, m_impl->targetPose[hipsI].rot, outRef);
				Math::QuatNormalize(outRef);
				return true;
			};
			const bool okStand = captureIdleHipsRef(m_impl->combatBank.standIdle, m_impl->combatBank.standIdleHipsActorRef);
			const bool okCrouch = captureIdleHipsRef(m_impl->combatBank.crouchIdle, m_impl->combatBank.crouchIdleHipsActorRef);
			if (okStand && !okCrouch) {
				std::memcpy(m_impl->combatBank.crouchIdleHipsActorRef, m_impl->combatBank.standIdleHipsActorRef, sizeof(m_impl->combatBank.standIdleHipsActorRef));
			}
			m_impl->combatBank.hasIdleHipsRef = okStand;
		}
	}

	bool LocomotionDriver::SelectPlayerPacks(const FrameContext& ctx, bool combat, std::string_view surface)
	{
		PackState state;
		if (m_impl->packs.HasSexOverrides() && ctx.player) {
			const auto base = ctx.player->GetBaseObject();
			const auto* npc = base ? base->As<RE::TESNPC>() : nullptr;
			if (npc) {
				const auto sex = npc->GetSex();
				if (sex == RE::SEX::kFemale) state.player = Audience::Female;
				else if (sex == RE::SEX::kMale) state.player = Audience::Male;
			}
		}
		state.spacesuit = ctx.isWearingSpacesuit;
		state.weaponDrawn = ctx.weaponState != 0;
		state.lowGravity = PackState::LowGravity(ctx.hasGravityScale, ctx.nativeGravityScale, ctx.isZeroG);
		if (m_impl->packs.NeedsEquipment()) {
			const auto primary = PackEquipment::Sample(ctx.nowSec, m_impl->weaponTypes);
			state.weapon = primary.id;
			state.weaponType = primary.type;
		}
		state.surface = surface;
		const auto selected = m_impl->packs.Select(state);
		auto& bank = combat ? m_impl->combatBank : m_impl->holsteredBank;
		const auto* next = combat ? selected.combat : selected.holstered;
		if (!bank.SelectVariant(next)) return false;
		for (auto& cursor : m_impl->samplingCtxs) cursor.Invalidate();
		m_impl->sampleCache.Clear();
		if (combat) RefreshCombatIdle();
		REX::DEBUG("[Locomotion] Animation pack transition (bank={}, sex={}, suit={}, drawn={}, lowG={}, surface={}, primary={:08X}, type={})",
			combat ? "combat" : "holstered", static_cast<unsigned>(state.player), state.spacesuit, state.weaponDrawn,
			state.lowGravity ? int(*state.lowGravity) : -1, state.surface, state.weapon, kWeaponTypes[static_cast<unsigned>(state.weaponType)]);
		return true;
	}
}
