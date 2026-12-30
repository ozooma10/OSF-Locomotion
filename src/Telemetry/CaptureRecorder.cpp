#include "Telemetry/CaptureRecorder.h"

#if OSF_LOCOMOTION_DEV_TELEMETRY

#include "Animation/LocomotionDriver.h"
#include "Audio/FootstepAudioBridge.h"
#include "Input/InputObserver.h"
#include "Math/LocomotionMath.h"
#include "State/InterOp.h"
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
#	include "Telemetry/ControllerTrace.h"
#endif
#include "Telemetry/PlayerStateProbe.h"
#include "Telemetry/ProfilerHost.h"
#include "Telemetry/RecentCapture.h"
#include "Telemetry/RuntimeProfiler.h"

#include <ShlObj.h>
#ifdef ERROR
#undef ERROR
#endif

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

namespace OSF::Locomotion::Telemetry::CaptureRecorder
{
	namespace
	{
		constexpr std::size_t kInitialRowReserve = 16384;
		// Allow five minutes at up to 240 Hz while keeping the 16K initial allocation.
		constexpr std::size_t kMaxRecordedRows = 72000;
		constexpr std::size_t kInitialBoneReserve = 4096;
		constexpr std::size_t kMaxBoneFrames = 24000;

		std::atomic_bool           g_recording{ false };
		std::atomic_bool           g_historyEnabled{ false };
		std::atomic_bool           g_savingRecent{ false };
		std::atomic_bool           g_autosaving{ false };
		std::atomic_uint64_t       g_captureWorld{ 0 };
		std::atomic<std::uint32_t> g_pendingReplayCount{ 0u };

		struct BoneCache
		{
			const RE::BGSModelNode*      modelNode = nullptr;
			const RE::BGSModelNode::Rig* rig = nullptr;
			const void*                  localData = nullptr;
			std::uint32_t                nodeCount = 0;
			std::uint16_t                rigBoneCount = 0;
			std::uint16_t                lFoot = UINT16_MAX;
			std::uint16_t                rFoot = UINT16_MAX;
			std::uint16_t                cHips = UINT16_MAX;
			std::array<std::uint16_t, kBoneTraceBoneCount> trackedRig{};
		};

		struct CaptureSession
		{
			std::mutex                         lock;
			BoneCache                          bones{};
			std::optional<RecentCapture>       history;
			std::vector<RigMath::TelemetryRow> rows;
			std::vector<BoneTraceFrame>        boneFrames;
			std::size_t                        autosavedRows = 0;
			RigMath::FootSlipTracker           slipTracker{};
			std::uint64_t                      startNs = 0;
			std::uint64_t                      prevFrameNs = 0;
			bool                               hasPrev = false;
			RigMath::Vec3                      prevCapsulePos{};
			RigMath::Vec3                      prevLFootWorld{};
			RigMath::Vec3                      prevRFootWorld{};
		};

		CaptureSession g_session;

		std::filesystem::path ResolveCaptureDirectory()
		{
			PWSTR docsPath = nullptr;
			std::filesystem::path dir;
			if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Documents, 0, nullptr, &docsPath)) && docsPath) {
				dir = std::filesystem::path(docsPath) / "My Games" / "Starfield" / "SFSE" / "Logs" / "OSF Locomotion";
				CoTaskMemFree(docsPath);
			}
			if (dir.empty()) {
				dir = std::filesystem::current_path() / "OSF Locomotion Telemetry";
			}
			std::error_code ec;
			std::filesystem::create_directories(dir, ec);
			return dir;
		}

		std::string Timestamp()
		{
			const auto now = std::chrono::system_clock::now();
			const std::time_t tt = std::chrono::system_clock::to_time_t(now);
			std::tm localTm{};
			localtime_s(&localTm, &tt);
			char buf[64];
			std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d",
				localTm.tm_year + 1900, localTm.tm_mon + 1, localTm.tm_mday,
				localTm.tm_hour, localTm.tm_min, localTm.tm_sec);
			return std::string(buf);
		}

		struct RecentWrite
		{
			CaptureFrames frames;
			std::uint64_t triggerNs;
			std::uint64_t world;
		};

		void CALLBACK WriteRecent(PTP_CALLBACK_INSTANCE, void* context) noexcept
		{
			const std::unique_ptr<RecentWrite> job{ static_cast<RecentWrite*>(context) };
			bool saved = false;
			try {
				const auto directory = ResolveCaptureDirectory();
				const auto suffix = Timestamp() + "_recent_" + std::to_string(job->triggerNs);
				const auto csv = directory / ("locomotion_" + suffix + ".csv");
				const auto bones = directory / ("bones_" + suffix + ".bin");
				saved = WriteCaptureCsv(csv, job->frames.rows) && WriteBoneTraceFile(bones, job->frames.bones);
				if (saved) {
					REX::INFO("[Telemetry] Recent capture saved: {} frames ({:.2f}s) -> '{}' and '{}'",
						job->frames.rows.size(), job->frames.rows.back().timeSec, csv.string(), bones.string());
				} else {
					REX::ERROR("[Telemetry] Incomplete recent capture: '{}' and '{}'", csv.string(), bones.string());
				}
			} catch (const std::exception& e) {
				REX::ERROR("[Telemetry] Recent capture write failed: {}", e.what());
			}
			if (job->world == g_captureWorld.load()) {
				State::InterOp::QueueHudNotice(saved ? "OSF Locomotion: Recent capture saved" :
					"OSF Locomotion: Capture failed, check log");
			}
			g_savingRecent.store(false);
		}

		std::filesystem::path AutosavePath() { return ResolveCaptureDirectory() / "autosave.csv"; }

		void CALLBACK WriteAutosave(PTP_CALLBACK_INSTANCE, void* context) noexcept
		{
			const std::unique_ptr<std::vector<RigMath::TelemetryRow>> rows{ static_cast<std::vector<RigMath::TelemetryRow>*>(context) };
			try {
				if (!WriteCaptureCsv(AutosavePath(), *rows)) REX::WARN("[Telemetry] Could not autosave the recording");
			} catch (const std::exception& e) {
				REX::WARN("[Telemetry] Could not autosave the recording: {}", e.what());
			}
			g_autosaving.store(false);
			g_autosaving.notify_all();
		}

		// The game can close without telling us, so a recording also goes to disk once a second. Needs the session lock.
		void AutosaveLocked()
		{
			const auto first = g_session.rows.begin() + static_cast<std::ptrdiff_t>(g_session.autosavedRows);
			if (first == g_session.rows.end() || g_session.rows.back().timeSec - first->timeSec < 1.0 || g_autosaving.exchange(true)) return;
			auto rows = std::make_unique<std::vector<RigMath::TelemetryRow>>(first, g_session.rows.end());
			if (!TrySubmitThreadpoolCallback(WriteAutosave, rows.get(), nullptr)) {
				g_autosaving.store(false);
				return;
			}
			(void)rows.release();
			g_session.autosavedRows = g_session.rows.size();
		}

		void EnsureBonesBound(BoneCache& cache, const RE::BGSModelNode* model) noexcept
		{
			const auto* rig = model ? model->rig : nullptr;
			const void* localData = (rig && rig->local) ? rig->local->data : nullptr;
			if (cache.modelNode == model && cache.rig == rig &&
				cache.localData == localData &&
				cache.nodeCount == model->nodes.size() &&
				cache.rigBoneCount == model->rigBoneCount) {
				return;
			}
			cache = {};
			cache.trackedRig.fill(UINT16_MAX);
			cache.modelNode = model;
			cache.rig = rig;
			cache.localData = localData;
			cache.nodeCount = model->nodes.size();
			cache.rigBoneCount = model->rigBoneCount;

			std::string lowerBuf;
			for (const auto& entry : model->nodes) {
				if (!entry.node || entry.rigIndex >= model->rigBoneCount) {
					continue;
				}
				const char* name = entry.node->name.c_str();
				if (!name) {
					continue;
				}
				Math::ToLowerInto(name, lowerBuf);
				const auto tb = FindTrackedBoneIndex(lowerBuf);
				if (tb >= 0) {
					cache.trackedRig[static_cast<std::size_t>(tb)] = entry.rigIndex;
				}
				if (lowerBuf == "l_foot") {
					cache.lFoot = entry.rigIndex;
				} else if (lowerBuf == "r_foot") {
					cache.rFoot = entry.rigIndex;
				} else if (lowerBuf == "c_hips") {
					cache.cHips = entry.rigIndex;
				}
			}
			REX::DEBUG("[Telemetry] bound player rig (nodes={}, rigBones={}, L_Foot={}, R_Foot={}, C_Hips={})",
				cache.nodeCount, cache.rigBoneCount, cache.lFoot, cache.rFoot, cache.cHips);
		}
	}

	bool IsRecording() noexcept
	{
		return g_recording.load(std::memory_order_relaxed);
	}

	bool IsCapturing() noexcept
	{
		return g_historyEnabled.load(std::memory_order_relaxed) || IsRecording();
	}

	void EnableHistory() noexcept
	{
		try {
			std::scoped_lock lock{ g_session.lock };
			g_session.history.emplace();
			g_historyEnabled.store(true);
		} catch (const std::bad_alloc&) {
			REX::ERROR("[Telemetry] Insufficient memory for recent capture history");
			return;
		}
		REX::INFO("[Telemetry] Rolling three-second movement and pose history enabled");
	}

	void SaveRecent() noexcept
	{
		if (g_savingRecent.exchange(true)) {
			State::InterOp::QueueHudNotice("OSF Locomotion: Previous capture still saving, try again");
			return;
		}
		const auto triggerNs = Math::NowSteadyNs();
		try {
			auto job = std::make_unique<RecentWrite>();
			job->triggerNs = triggerNs;
			job->frames.rows.reserve(RecentCapture::kCapacity);
			job->frames.bones.reserve(RecentCapture::kCapacity);
			{
				std::scoped_lock lock{ g_session.lock };
				job->world = g_captureWorld.load();
				if (g_session.history) g_session.history->CopyWindow(triggerNs, job->frames);
			}
			if (job->frames.rows.empty()) {
				State::InterOp::QueueHudNotice("OSF Locomotion: No recent gameplay frames");
				g_savingRecent.store(false);
				return;
			}
			auto* context = job.release();
			if (::TrySubmitThreadpoolCallback(WriteRecent, context, nullptr)) return;
			const auto error = ::GetLastError();
			job.reset(context);
			REX::ERROR("[Telemetry] Cannot queue recent capture: {}", error);
		} catch (const std::bad_alloc&) {
			REX::ERROR("[Telemetry] Insufficient memory to copy recent capture");
		}
		g_savingRecent.store(false);
		State::InterOp::QueueHudNotice("OSF Locomotion: Could not save recent capture");
	}

	void OnWorldReset() noexcept
	{
		std::scoped_lock lock{ g_session.lock };
		++g_captureWorld;
		if (g_session.history) g_session.history->Clear();
		g_session.hasPrev = false;
		g_session.bones = {};
		g_pendingReplayCount.store(0u);
	}

	void NoteReplayFrame() noexcept
	{
		g_pendingReplayCount.fetch_add(1u, std::memory_order_relaxed);
	}

	std::uint64_t CurrentWorld() noexcept
	{
		return g_captureWorld.load();
	}

	void PrepareBones(const RE::BGSModelNode* model, FrameScratch& scratch) noexcept
	{
		scratch.trackedRigIdx.fill(UINT16_MAX);
		std::scoped_lock l{ g_session.lock };
		EnsureBonesBound(g_session.bones, model);
		scratch.lFootIdx = g_session.bones.lFoot;
		scratch.rFootIdx = g_session.bones.rFoot;
		scratch.hipsIdx = g_session.bones.cHips;
		scratch.trackedRigIdx = g_session.bones.trackedRig;
	}

	void SamplePreComposeFeet(
		const RE::BGSModelNode* model,
		const float*            actorRootPtr,
		FrameScratch&           scratch) noexcept
	{
		if (!actorRootPtr || !model || !model->rig || !model->rig->local ||
			!model->rig->local->data || !model->rig->parents) {
			return;
		}
		const auto finalRoot = RigMath::ReadNiTransform(actorRootPtr);
		if (!finalRoot) {
			return;
		}
		const std::uint32_t rootCount = static_cast<std::uint32_t>(model->rootGroupA) + model->rootGroupB;
		if (rootCount == 0u) {
			return;
		}
		const float* locals = reinterpret_cast<const float*>(model->rig->local->data);
		if (scratch.lFootIdx < model->rigBoneCount) {
			scratch.preLFootFk = RigMath::ComposeBoneWorld(locals, model->rig->parents, model->rig->order,
				rootCount, model->rigBoneCount, scratch.lFootIdx, *finalRoot);
		}
		if (scratch.rFootIdx < model->rigBoneCount) {
			scratch.preRFootFk = RigMath::ComposeBoneWorld(locals, model->rig->parents, model->rig->order,
				rootCount, model->rigBoneCount, scratch.rFootIdx, *finalRoot);
		}
	}

	void FinishAndStoreFrame(
		const RE::PlayerCharacter*     player,
		const RE::BSFadeNode*          rootNode,
		const RE::BGSModelNode*        model,
		std::uint64_t                  nowNs,
		bool                           hasEngineFrameStamp,
		std::uint32_t                  engineFrameStamp,
		const PlayerFrameSample&       sample,
		const Animation::DriverStatus& mmStatus,
		FrameScratch&                  scratch)
	{
		if (!IsCapturing()) {
			return;
		}
		OSF_PERF_SCOPE(PerfStage::kComposeTelemetryCapture);

		RigMath::TelemetryRow row{};
		row.marker = sample.input.markerId;
		row.moveX = sample.input.moveX;
		row.moveY = sample.input.moveY;
		row.sprintHeld = sample.input.IsHeld(Input::Action::kSprint) ? 1u : 0u;
		row.jumpHeld = sample.input.IsHeld(Input::Action::kJump) ? 1u : 0u;
		row.crouchHeld = sample.input.IsHeld(Input::Action::kSneak) ? 1u : 0u;
		row.activateHeld = sample.input.IsHeld(Input::Action::kActivate) ? 1u : 0u;
		row.drawHeld = sample.input.IsHeld(Input::Action::kDraw) ? 1u : 0u;
		if (sample.input.lastChangeNs > 0 && nowNs >= sample.input.lastChangeNs) {
			row.msSinceInputChange = static_cast<float>(nowNs - sample.input.lastChangeNs) * 1e-6f;
		}

		row.cameraState = sample.camState;
		row.cameraYawRad = sample.camYaw;
		row.weaponState = sample.weaponState;
		row.osfSceneActive = sample.osfSceneActive ? 1u : 0u;
		row.gvIsFirstPerson = sample.gvIsFirstPerson;

		row.mmActive = mmStatus.active ? 1u : 0u;
		row.mmClip = mmStatus.clipIndex;
		row.mmFrame = mmStatus.localFrame;
		row.mmRate = mmStatus.playRate;
		row.speedScale = mmStatus.speedScale;
		row.mmLowerOwner = mmStatus.lowerOwner;
		row.mmUpperOwner = mmStatus.upperOwner;
		row.mmYieldReason = mmStatus.yieldReason;

		row.gravityG = mmStatus.effectiveGravityG;
		row.landImpactMps = mmStatus.landingImpactSpeedMps;
		row.pelvisDynMm = mmStatus.secondary.pelvisDynMm;
		row.toeBendDegL = mmStatus.secondary.toeBendDegL;
		row.toeBendDegR = mmStatus.secondary.toeBendDegR;
		row.posturePitchDeg = mmStatus.secondary.posturePitchDeg;
		row.slopeRollDeg = mmStatus.secondary.slopeRollDeg;
		row.mmMicroStep = mmStatus.secondary.isMicroStep ? 1u : 0u;
		row.wallBrace = mmStatus.secondary.wallBrace;
		row.wallBlocked = mmStatus.secondary.wallBlocked;
		row.wallStudy = mmStatus.secondary.wallStudy;
		row.steps = Audio::Footsteps::ReadStepCounts();
		row.movement = sample.movement.motion.trace;
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
		{
			std::scoped_lock lock{ controllerTraceLock };
			row.controller = lastControllerTrace;
		}
#endif

		row.capsulePos = { rootNode->world.translate.x, rootNode->world.translate.y, rootNode->world.translate.z };
		row.logicalPos = { player->data.location.x, player->data.location.y, player->data.location.z };
		row.headingRad = player->data.angle.z;

		ReadDevLocomotionGraphVars(static_cast<const RE::IAnimationGraphManagerHolder*>(player), row);

		const auto actorWorld = RigMath::ReadNiTransform(reinterpret_cast<const float*>(&rootNode->world));
		if (model->rig && model->rig->world && model->rig->world->data) {
			const auto* worldBuf = model->rig->world->data;
			if (scratch.lFootIdx < model->rigBoneCount) {
				const auto& t = worldBuf[scratch.lFootIdx].translate;
				row.lFootWorld = { t.x, t.y, t.z };
				if (actorWorld) row.lFootLocal = RigMath::InversePoint(*actorWorld, row.lFootWorld);
				if (scratch.preLFootFk) row.preFkErrL = RigMath::Length(scratch.preLFootFk->pos - row.lFootWorld);
			}
			if (scratch.rFootIdx < model->rigBoneCount) {
				const auto& t = worldBuf[scratch.rFootIdx].translate;
				row.rFootWorld = { t.x, t.y, t.z };
				if (actorWorld) row.rFootLocal = RigMath::InversePoint(*actorWorld, row.rFootWorld);
				if (scratch.preRFootFk) row.preFkErrR = RigMath::Length(scratch.preRFootFk->pos - row.rFootWorld);
			}
			if (scratch.hipsIdx < model->rigBoneCount && actorWorld) {
				const auto& t = worldBuf[scratch.hipsIdx].translate;
				row.hipsLocal = RigMath::InversePoint(*actorWorld, { t.x, t.y, t.z });
			}
			if (scratch.boneTrace) {
				constexpr auto s3 = static_cast<std::size_t>(BoneTraceStage::kFinalWorld);
				std::uint32_t mask3 = 0u;
				for (std::size_t b = 0; b < kBoneTraceBoneCount; ++b) {
					const std::uint16_t rIdx = scratch.trackedRigIdx[b];
					if (rIdx < model->rigBoneCount) {
						FillPoseFromNiMatrix16(reinterpret_cast<const float*>(&worldBuf[rIdx]), scratch.boneTrace->stages[s3][b]);
						mask3 |= (1u << static_cast<std::uint32_t>(b));
					}
				}
				scratch.boneTrace->validBoneMask[s3] = mask3;
				if (mask3 != 0u) {
					scratch.boneTrace->flags |= BoneTraceFlags::kHasStage3;
				}
			}
		}

		bool autoStop = false;
		{
			std::scoped_lock l{ g_session.lock };
			if (scratch.captureWorld != g_captureWorld.load()) return;
			const bool recording = IsRecording();
			if (!recording && !g_session.history) return;
			if (g_session.hasPrev) {
				if (nowNs <= g_session.prevFrameNs) return;
				row.dt = static_cast<float>(nowNs - g_session.prevFrameNs) * 1e-9f;
				if (row.dt > 1e-4f && row.dt < 0.25f) {
					row.velX = (row.capsulePos.x - g_session.prevCapsulePos.x) / row.dt;
					row.velY = (row.capsulePos.y - g_session.prevCapsulePos.y) / row.dt;
					row.speedXY = std::hypot(row.velX, row.velY);
					row.lFootSpeedXY = RigMath::LengthXY(row.lFootWorld - g_session.prevLFootWorld) / row.dt;
					row.rFootSpeedXY = RigMath::LengthXY(row.rFootWorld - g_session.prevRFootWorld) / row.dt;
				}
			}
			g_session.prevFrameNs = nowNs;
			g_session.prevCapsulePos = row.capsulePos;
			g_session.prevLFootWorld = row.lFootWorld;
			g_session.prevRFootWorld = row.rFootWorld;
			g_session.hasPrev = true;

			if (recording) {
				if (g_session.rows.empty()) g_session.startNs = nowNs;
				row.frame = static_cast<std::uint32_t>(g_session.rows.size());
				row.timeSec = static_cast<double>(nowNs - g_session.startNs) * 1e-9;
				g_session.slipTracker.Update(
					row.dt, row.speedXY, row.capsulePos.z,
					row.lFootWorld, row.rFootWorld, row.preFkErrL, row.preFkErrR);
				g_session.rows.push_back(row);
				AutosaveLocked();
				autoStop = g_session.rows.size() >= kMaxRecordedRows;
			}
			if (scratch.boneTrace) {
				auto& bt = *scratch.boneTrace;
				bt.timeSec = row.timeSec;
				bt.frameIndex = row.frame;
				bt.marker = row.marker;
				if (row.mmActive != 0u) bt.flags |= BoneTraceFlags::kMmActive;
				bt.clipIndex = row.mmClip;
				bt.wallDtSec = row.dt;
				bt.filterDtSec = sample.movement.motion.hasSimDt ? sample.movement.motion.simDt : 0.0f;
				bt.localFrame = row.mmFrame;
				bt.playRate = row.mmRate;
				bt.speedXY = row.speedXY;
				bt.cmdSpeedXY = std::hypot(row.movement.cmdVelX, row.movement.cmdVelY);
				bt.actorHeadingRad = row.headingRad;
				bt.cameraYawRad = row.cameraYawRad;
				FillPoseFromNiMatrix16(reinterpret_cast<const float*>(&rootNode->world), bt.actorRoot);
				bt.actorRootScale = rootNode->world.scale;
				bt.bankMode = mmStatus.bankMode;
				bt.gait = mmStatus.gait;
				bt.engineFrameStamp = hasEngineFrameStamp ? engineFrameStamp : 0u;
				bt.replayCountSincePrev = g_pendingReplayCount.exchange(0u, std::memory_order_relaxed);
				if (g_session.history) g_session.history->Push(nowNs, row, bt);
				if (recording && g_session.boneFrames.size() < kMaxBoneFrames) {
					g_session.boneFrames.push_back(bt);
				}
			}
		}

		if (autoStop) {
			StopAndFlush("max-row-cap");
		}
	}

	void ToggleRecording()
	{
		if (g_recording.load(std::memory_order_relaxed)) {
			StopAndFlush("hotkey");
			return;
		}
		{
			std::scoped_lock l{ g_session.lock };
			g_session.rows.clear();
			g_session.rows.reserve(kInitialRowReserve);
			g_session.boneFrames.clear();
			g_session.boneFrames.reserve(kInitialBoneReserve);
			g_session.autosavedRows = 0;
			g_session.slipTracker.Reset();
			g_session.hasPrev = false;
			g_pendingReplayCount.store(0u, std::memory_order_relaxed);
		}
		Input::ResetState();
		if (!ProfilerHost::IsIpcManagedSession()) {
			RuntimeProfiler::GetSingleton().StartSession(ProfilerMode::kStats, "f7-session");
		}
		g_recording.store(true, std::memory_order_release);
		REX::INFO("[Telemetry] Recording + RuntimePerfProfiler STARTED (Stride={}, OSFAnimation={})",
			State::InterOp::IsStridePresent() ? "yes" : "no",
			State::InterOp::IsOSFAnimationPresent() ? "yes" : "no");
		State::InterOp::ShowHudNotice("OSF Locomotion: Recording + PerfAudit started (F4 stop, F8 marker)");
	}

	void StopAndFlush(const char* reason)
	{
		if (!g_recording.exchange(false, std::memory_order_acq_rel)) {
			return;
		}
		const PerfSnapshot perfSnap = ProfilerHost::IsIpcManagedSession()
			? RuntimeProfiler::GetSingleton().Snapshot(/*stopSession=*/false, reason ? reason : "f7-stop")
			: RuntimeProfiler::GetSingleton().StopAndSnapshot(reason ? reason : "f7-stop");

		std::vector<RigMath::TelemetryRow> captured;
		std::vector<BoneTraceFrame>        capturedBones;
		RigMath::FootSlipTracker           stats;
		{
			std::scoped_lock l{ g_session.lock };
			captured.swap(g_session.rows);
			capturedBones.swap(g_session.boneFrames);
			stats = g_session.slipTracker;
		}

		if (captured.empty()) {
			REX::INFO("[Telemetry] Recording stopped ({}): 0 frames captured", reason ? reason : "?");
			State::InterOp::ShowHudNotice("OSF Locomotion: Recording stopped (0 frames)");
			return;
		}

		const auto path = ResolveCaptureDirectory() / ("locomotion_" + Timestamp() + ".csv");
		if (!WriteCaptureCsv(path, captured)) {
			REX::ERROR("[Telemetry] Capture write failed for '{}'", path.string());
			return;
		}
		g_autosaving.wait(true);
		std::error_code ignored;
		std::filesystem::remove(AutosavePath(), ignored);

		if (!capturedBones.empty()) {
			auto bonesPath = path;
			std::string stem = bonesPath.stem().string();
			if (stem.starts_with("locomotion_")) {
				stem = "bones_" + stem.substr(11);
			} else {
				stem += "_bones";
			}
			bonesPath.replace_filename(stem + ".bin");
			if (WriteBoneTraceFile(bonesPath, capturedBones)) {
				const double sizeMb = static_cast<double>(sizeof(BoneTraceHeader) + capturedBones.size() * sizeof(BoneTraceFrame)) / (1024.0 * 1024.0);
				REX::INFO("[Telemetry] Saved per-frame bone trace ({} frames, {:.2f} MB) -> '{}'",
					capturedBones.size(), sizeMb, bonesPath.string());
			} else {
				REX::ERROR("[Telemetry] Failed to write bone trace to '{}'", bonesPath.string());
			}
		}

		if (perfSnap.playerFrames > 0u || !perfSnap.stages.empty()) {
			auto perfPath = path;
			std::string stem = perfPath.stem().string();
			if (stem.starts_with("locomotion_")) {
				stem = "perf_" + stem.substr(11);
			} else {
				stem += "_perf";
			}
			perfPath.replace_filename(stem + ".json");
			if (RuntimeProfiler::WriteJson(perfSnap, perfPath)) {
				REX::INFO("[PerfAudit] Saved runtime profile -> '{}'", perfPath.string());
			}
			const std::string summary = RuntimeProfiler::FormatLogSummary(perfSnap);
			std::istringstream iss(summary);
			std::string line;
			while (std::getline(iss, line)) {
				if (!line.empty()) {
					REX::INFO("{}", line);
				}
			}
		}

		const auto left = stats.Left();
		const auto right = stats.Right();
		REX::INFO(
			"[Telemetry] Recording SAVED ({}): {} frames ({:.2f}s) -> '{}' | "
			"peakSpeed={:.2f} m/s | maxPreFkErr={:.4f} m | "
			"L_Foot planted={} win={} maxWinDrift={:.1f} cm peakSlip={:.2f} m/s | "
			"R_Foot planted={} win={} maxWinDrift={:.1f} cm peakSlip={:.2f} m/s",
			reason ? reason : "?",
			captured.size(), captured.back().timeSec, path.string(),
			stats.PeakCapsuleSpeedMps(), stats.MaxPreFkErrM(),
			left.plantedFrames, left.contactWindows, left.maxWindowDriftM * 100.0f, left.peakSlipSpeedMps,
			right.plantedFrames, right.contactWindows, right.maxWindowDriftM * 100.0f, right.peakSlipSpeedMps);

		State::InterOp::ShowHudNotice("OSF Locomotion: Capture saved");
	}
}

#else

namespace OSF::Locomotion::Telemetry::CaptureRecorder
{
	bool IsRecording() noexcept { return false; }
	void ToggleRecording() {}
	void StopAndFlush(const char*) {}
}

#endif
