#include "Suites.h"
#include "Animation/LocomotionPack.h"

#include <stdexcept>

#include "Config/LocomotionConfig.h"
#include "Input/InputBindings.h"
#include "Matching/IdleBreakScheduler.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Matching/StopDistanceMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Matching/TurnPhaseMatcher.h"
#include "Math/LocomotionMath.h"
#include "Movement/DirectionalMath.h"
#include "Movement/SmoothMover.h"
#include "Telemetry/RigMath.h"

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace OSF::Locomotion::Bench
{
	using namespace OSF::Locomotion::Animation;
	using namespace OSF::Locomotion::Config;
	using namespace OSF::Locomotion::Input;
	using namespace OSF::Locomotion::Matching;
	using namespace OSF::Locomotion::Movement;
	using namespace OSF::Locomotion::RigMath;

	// =========================================================================
	// Suite 1: Startup / Asset Load & Indexing
	// =========================================================================
	void RunSuiteStartup(BenchRunner& a_runner, const BenchFixture& a_fx)
	{
		if (!a_runner.ShouldRunSuite("startup")) return;
		a_runner.BeginSuite("startup", "Database, GLB ClipLibrary, Additive Tables, Indexing & Config Load");

		const std::filesystem::path hMmdbPath = "assets/gasp_holstered/holstered.mmdb";
		const std::filesystem::path cMmdbPath = "assets/gasp_combat/combat.mmdb";
		const std::filesystem::path leanPath = "assets/gasp_holstered/holstered_leans.mmlp";
		const std::filesystem::path aoPath = "assets/gasp_holstered/holstered_aimoffset.mmao";
		const std::filesystem::path iniPath = "assets/OSF Locomotion.ini";

		a_runner.MeasurePerCall(
			"startup", "MotionDatabase::LoadFromFile(holstered)",
			[&]() {
				MotionDatabase db;
				std::string err;
				const bool ok = db.LoadFromFile(hMmdbPath, err);
				DoNotOptimize(ok);
				DoNotOptimize(db.frames.size());
			},
			1, 5,
			static_cast<double>(a_fx.holsteredDb.frames.size()), "frame",
			std::to_string(a_fx.holsteredDb.clips.size()) + " clips, " + std::to_string(a_fx.holsteredDb.frames.size()) + " frames",
			/*a_isStartup=*/true);

		a_runner.MeasurePerCall(
			"startup", "MotionDatabase::LoadFromFile(combat)",
			[&]() {
				MotionDatabase db;
				std::string err;
				const bool ok = db.LoadFromFile(cMmdbPath, err);
				DoNotOptimize(ok);
				DoNotOptimize(db.frames.size());
			},
			1, 5,
			static_cast<double>(a_fx.combatDb.frames.size()), "frame",
			std::to_string(a_fx.combatDb.clips.size()) + " clips, " + std::to_string(a_fx.combatDb.frames.size()) + " frames",
			/*a_isStartup=*/true);

		// GLB clip loading: single clip, 16-clip subset, and (optionally) full banks
		std::vector<std::string> oneClip{ a_fx.holsteredDb.clips[0].glbRelPath };
		a_runner.MeasurePerCall(
			"startup", "ClipLoader::LoadClipLibrary(1_glb)",
			[&]() {
				ClipLibrary lib;
				std::string err;
				const bool ok = LoadClipLibrary(a_fx.holsteredDb.rootDir, oneClip, lib, err);
				DoNotOptimize(ok);
				DoNotOptimize(lib.NumJoints());
			},
			1, 5, 1.0, "clip", "skeleton + 1 GLB", true);

		std::vector<std::string> sub16;
		const std::size_t subCount = std::min<std::size_t>(16u, a_fx.holsteredDb.clips.size());
		sub16.reserve(subCount);
		for (std::size_t i = 0; i < subCount; ++i) sub16.push_back(a_fx.holsteredDb.clips[i].glbRelPath);
		a_runner.MeasurePerCall(
			"startup", "ClipLoader::LoadClipLibrary(16_glbs_mt)",
			[&]() {
				ClipLibrary lib;
				std::string err;
				const bool ok = LoadClipLibrary(a_fx.holsteredDb.rootDir, sub16, lib, err);
				DoNotOptimize(ok);
				DoNotOptimize(lib.animations.size());
			},
			1, 3, static_cast<double>(subCount), "clip", "multi-threaded 16 GLBs", true);

		if (a_runner.Options().includeFullStartup || !a_runner.Options().suites.empty()) {
			std::vector<std::string> allH;
			allH.reserve(a_fx.holsteredDb.clips.size());
			for (const auto& c : a_fx.holsteredDb.clips) allH.push_back(c.glbRelPath);
			a_runner.MeasurePerCall(
				"startup", "ClipLoader::LoadClipLibrary(holstered_all)",
				[&]() {
					ClipLibrary lib;
					std::string err;
					const bool ok = LoadClipLibrary(a_fx.holsteredDb.rootDir, allH, lib, err);
					DoNotOptimize(ok);
					DoNotOptimize(lib.animations.size());
				},
				0, 2, static_cast<double>(allH.size()), "clip",
				std::to_string(allH.size()) + " holstered GLBs", true);

			std::vector<std::string> allC;
			allC.reserve(a_fx.combatDb.clips.size());
			for (const auto& c : a_fx.combatDb.clips) allC.push_back(c.glbRelPath);
			a_runner.MeasurePerCall(
				"startup", "ClipLoader::LoadClipLibrary(combat_all)",
				[&]() {
					ClipLibrary lib;
					std::string err;
					const bool ok = LoadClipLibrary(a_fx.combatDb.rootDir, allC, lib, err);
					DoNotOptimize(ok);
					DoNotOptimize(lib.animations.size());
				},
				0, 2, static_cast<double>(allC.size()), "clip",
				std::to_string(allC.size()) + " combat GLBs", true);

			// Warm `.ozzcache` pack loads (written to system temp dir and cleaned up afterwards)
			const auto tmpDir = std::filesystem::temp_directory_path();
			const auto hCache = tmpDir / "osf_bench_holstered.ozzcache";
			const auto cCache = tmpDir / "osf_bench_combat.ozzcache";
			{
				ClipLibrary primeH, primeC;
				std::string err;
				(void)LoadClipLibrary(a_fx.holsteredDb.rootDir, allH, primeH, err, hCache);
				(void)LoadClipLibrary(a_fx.combatDb.rootDir, allC, primeC, err, cCache);
			}
			a_runner.MeasurePerCall(
				"startup", "ClipLoader::LoadClipLibrary(holstered_ozzcache)",
				[&]() {
					ClipLibrary lib;
					std::string err;
					const bool ok = LoadClipLibrary(a_fx.holsteredDb.rootDir, allH, lib, err, hCache);
					DoNotOptimize(ok);
					DoNotOptimize(lib.animations.size());
				},
				1, 5, static_cast<double>(allH.size()), "clip",
				std::to_string(allH.size()) + " clips warm .ozzcache", true);

			a_runner.MeasurePerCall(
				"startup", "ClipLoader::LoadClipLibrary(combat_ozzcache)",
				[&]() {
					ClipLibrary lib;
					std::string err;
					const bool ok = LoadClipLibrary(a_fx.combatDb.rootDir, allC, lib, err, cCache);
					DoNotOptimize(ok);
					DoNotOptimize(lib.animations.size());
				},
				1, 5, static_cast<double>(allC.size()), "clip",
				std::to_string(allC.size()) + " clips warm .ozzcache", true);

			// Compare complete asset loads, including table parsing, search indices
			// and additive binding. Only benchmark a pack when one has been staged.
			const auto packPath = std::filesystem::path("build/release/dist/SFSE/Plugins/OSF/Locomotion/Locomotion.ozzpack");
			if (std::filesystem::is_regular_file(packPath)) {
				const auto clips = static_cast<double>(allH.size() + allC.size());
				auto loadLoose = [&](bool cached) {
					LocomotionPack assets;
					std::string error;
					bool hitH = false, hitC = false;
					if (!assets.holsteredDb.LoadFromFile(hMmdbPath, error) ||
					    !assets.combatDb.LoadFromFile(cMmdbPath, error) ||
					    !LoadClipLibrary(assets.holsteredDb.rootDir, allH, assets.holsteredClips, error,
					        cached ? hCache : std::filesystem::path{}, &hitH) ||
					    !LoadClipLibrary(assets.combatDb.rootDir, allC, assets.combatClips, error,
					        cached ? cCache : std::filesystem::path{}, &hitC) ||
					    hitH != cached || hitC != cached ||
					    !assets.leans.LoadFromFile(leanPath, error) || !assets.aimOffset.LoadFromFile(aoPath, error)) {
						throw std::runtime_error("Cannot benchmark loose assets or cache state: " + error);
					}
					assets.leans.BindSkeleton(a_fx.ozzNames);
					assets.aimOffset.BindSkeleton(a_fx.ozzNames);
					DoNotOptimize(assets.holsteredClips.NumJoints());
				};
				a_runner.MeasurePerCall("startup", "AllAssets(GLB)", [&] { loadLoose(false); },
					1, 7, clips, "clip", "loose, no cache write", true);
				a_runner.MeasurePerCall("startup", "AllAssets(ozzcache)", [&] { loadLoose(true); },
					1, 7, clips, "clip", "loose, both caches hit", true);
				a_runner.MeasurePerCall("startup", "AllAssets(ozzpack)", [&] {
					LocomotionPack pack;
					std::string error;
					if (!pack.Load(packPath, error) || pack.holsteredDb.clips.size() != allH.size() ||
					    pack.combatDb.clips.size() != allC.size()) {
						throw std::runtime_error("Cannot benchmark staged pack: " + error);
					}
					DoNotOptimize(pack.checksum);
				}, 1, 7, clips, "clip", "staged release, checksum included", true);
			}

			std::error_code rmEc;
			std::filesystem::remove(hCache, rmEc);
			std::filesystem::remove(cCache, rmEc);
		}

		a_runner.MeasurePerCall(
			"startup", "AdditiveLeanLibrary::Load+Bind",
			[&]() {
				AdditiveLeanLibrary lib;
				std::string err;
				const bool ok = lib.LoadFromFile(leanPath, err);
				const auto bound = ok ? lib.BindSkeleton(a_fx.ozzNames) : 0u;
				DoNotOptimize(bound);
			},
			2, 15, static_cast<double>(a_fx.leanLib.BoneCount()), "bone", ".mmlp file + bind", true);

		a_runner.MeasurePerCall(
			"startup", "AdditiveAimOffsetLibrary::Load+Bind",
			[&]() {
				AdditiveAimOffsetLibrary lib;
				std::string err;
				const bool ok = lib.LoadFromFile(aoPath, err);
				const auto bound = ok ? lib.BindSkeleton(a_fx.ozzNames) : 0u;
				DoNotOptimize(bound);
			},
			2, 15, static_cast<double>(a_fx.aimOffsetLib.BoneCount()), "bone", ".mmao file + bind", true);

		a_runner.Measure(
			"startup", "AirborneController::Configure(holstered)",
			[&]() {
				AirborneController ctrl;
				ctrl.Configure(a_fx.holsteredDb);
				DoNotOptimize(ctrl.JumpClipCount());
			},
			static_cast<double>(a_fx.holsteredDb.clips.size()), "clip", "index jump catalog", true);

		a_runner.Measure(
			"startup", "IdleBreakScheduler::Configure(holstered)",
			[&]() {
				IdleBreakScheduler sched;
				sched.Configure(a_fx.holsteredDb, 0x5A17E3C1u);
				DoNotOptimize(sched.BreakClipCount());
			},
			static_cast<double>(a_fx.holsteredDb.clips.size()), "clip", "index idle breaks", true);

		a_runner.MeasurePerCall(
			"startup", "Config::LoadFromFile(release_ini)",
			[&]() {
				FeelProfile prof{};
				const bool ok = LoadFromFile(iniPath, prof);
				DoNotOptimize(ok);
				DoNotOptimize(prof.walkSpeedMps);
			},
			2, 20, 1.0, "file", "INI parse + sync", true);
	}

	// =========================================================================
	// Suite 2: Math, RigMath & InputBindings Primitives
	// =========================================================================
	void RunSuiteMathAndRig(BenchRunner& a_runner, const BenchFixture& a_fx)
	{
		if (!a_runner.ShouldRunSuite("math_rig")) return;
		a_runner.BeginSuite("math_rig", "LocomotionMath, RigMath FK/Quat/Matrix, FootSlipTracker & InputBindings");

		float qa[4]{ 0.18f, -0.35f, 0.55f, 0.736f };
		float qb[4]{ -0.22f, 0.41f, -0.30f, 0.833f };
		Math::QuatNormalize(qa);
		Math::QuatNormalize(qb);
		float qOut[4]{};
		float vIn[3]{ 0.3f, 0.8f, -0.45f };
		float vOut[3]{};

		a_runner.Measure("math_rig", "Math::QuatMul(66_bones)", [&]() {
			float acc[4]{ qa[0], qa[1], qa[2], qa[3] };
			for (int i = 0; i < 66; ++i) {
				Math::QuatMul(acc, qb, qOut);
				acc[0] = qOut[0]; acc[1] = qOut[1]; acc[2] = qOut[2]; acc[3] = qOut[3];
			}
			DoNotOptimize(acc[0]);
		}, 66.0, "quat", "66 driven bones equiv");

		a_runner.Measure("math_rig", "Math::QuatSlerp(66_bones)", [&]() {
			float sum = 0.0f;
			for (int i = 0; i < 66; ++i) {
				const float t = 0.15f + 0.01f * static_cast<float>(i);
				Math::QuatSlerp(qa, qb, t, qOut);
				sum += qOut[3];
			}
			DoNotOptimize(sum);
		}, 66.0, "slerp", "66 driven bones equiv");

		a_runner.Measure("math_rig", "Math::QuatLog+Exp(66_bones)", [&]() {
			float sum = 0.0f;
			for (int i = 0; i < 66; ++i) {
				Math::QuatToScaledAngleAxis(qa, vOut);
				Math::ScaledAngleAxisToQuat(vOut, qOut);
				sum += qOut[3];
			}
			DoNotOptimize(sum);
		}, 66.0, "joint", "Inertializer log/exp pair");

		a_runner.Measure("math_rig", "Math::QuatRotVec(66_bones)", [&]() {
			float sum = 0.0f;
			for (int i = 0; i < 66; ++i) {
				Math::QuatRotVec(qa, vIn, vOut);
				sum += vOut[1];
			}
			DoNotOptimize(sum);
		}, 66.0, "vec", "66 vec rotations");

		a_runner.Measure("math_rig", "Math::ExpAlpha+CritDamp(64x)", [&]() {
			float x = 0.42f, v = -1.2f, sum = 0.0f;
			for (int i = 0; i < 64; ++i) {
				const float a = Math::ExpAlpha(1.0f / 60.0f, 0.065f);
				Math::ApproachCriticallyDamped(x, v, 0.1f, 0.045f, 1.0f / 60.0f);
				sum += a + x;
			}
			DoNotOptimize(sum);
		}, 64.0, "spring", "smoothing & springs");

		// RigMath matrix/quat conversion (exact CaptureLivePose / StampDisplayedPose kernels)
		std::vector<float> rigBuf = a_fx.rigLocalBuf;
		const std::size_t drivenCount = a_fx.drivenOzzIndices.size();

		a_runner.Measure("math_rig", "RigMath::MatrixToUnitQuat(driven_bones)", [&]() {
			float sum = 0.0f;
			for (std::uint16_t idx : a_fx.drivenOzzIndices) {
				float q[4]{};
				MatrixToUnitQuat(rigBuf.data() + static_cast<std::size_t>(idx) * 16u, q);
				sum += q[3];
			}
			DoNotOptimize(sum);
		}, static_cast<double>(drivenCount), "bone", "CaptureLivePose kernel");

		a_runner.Measure("math_rig", "RigMath::QuatToMatrix3x3(driven_bones)", [&]() {
			for (std::uint16_t idx : a_fx.drivenOzzIndices) {
				QuatToMatrix3x3(
					a_fx.poseRunA[idx].rot,
					rigBuf.data() + static_cast<std::size_t>(idx) * 16u);
			}
			DoNotOptimize(rigBuf[0]);
		}, static_cast<double>(drivenCount), "bone", "StampDisplayedPose kernel");

		const Transform actorWorld{};
		a_runner.Measure("math_rig", "RigMath::ComposeBoneWorld(L+R_feet)", [&]() {
			const auto fl = ComposeBoneWorld(
				rigBuf.data(), a_fx.rigParents.data(), a_fx.rigOrder.data(),
				a_fx.rigRootCount, static_cast<std::uint16_t>(a_fx.numJoints), a_fx.rigLFootIdx, actorWorld);
			const auto fr = ComposeBoneWorld(
				rigBuf.data(), a_fx.rigParents.data(), a_fx.rigOrder.data(),
				a_fx.rigRootCount, static_cast<std::uint16_t>(a_fx.numJoints), a_fx.rigRFootIdx, actorWorld);
			DoNotOptimize(fl.has_value() ? fl->pos.z : 0.0f);
			DoNotOptimize(fr.has_value() ? fr->pos.z : 0.0f);
		}, 2.0, "foot", "pre-compose FK verify");

		FootSlipTracker slip;
		TelemetryRow sampleRow{};
		sampleRow.frame = 1234;
		sampleRow.timeSec = 20.567;
		sampleRow.dt = 0.01667f;
		sampleRow.speedXY = 4.25f;
		sampleRow.mmActive = 1;
		sampleRow.mmClip = static_cast<std::int16_t>(a_fx.idxRunLoop);
		sampleRow.mmLowerOwner = "holstered";
		sampleRow.mmUpperOwner = "holstered";
		sampleRow.mmYieldReason = "none";

		a_runner.Measure("math_rig", "RigMath::FootSlipTracker::Update", [&]() {
			slip.Update(1.0f / 60.0f, 4.25f, 0.0f, { -0.1f, 0.2f, 0.11f }, { 0.1f, -0.2f, 0.25f }, 0.001f, 0.001f);
			DoNotOptimize(slip.Frames());
		}, 1.0, "frame", "dev telemetry tracker");

		a_runner.Measure("math_rig", "RigMath::FormatCsvRow(dev_flush)", [&]() {
			const std::string line = FormatCsvRow(sampleRow);
			DoNotOptimize(line.size());
		}, 1.0, "row", "CSV row serialization");

		// InputBindings
		const ActionBindingTable bindings = ActionBindingTable::MakeDefaults();
		HeldActionTracker held;
		bool toggle = false;
		a_runner.Measure("math_rig", "Input::MatchButton+HeldUpdate", [&]() {
			toggle = !toggle;
			const auto mask = bindings.MatchButton(BindingDevice::kKeyboard, 0x11u, "Forward");
			const bool changed = held.Update(BindingDevice::kKeyboard, 0x11u, mask, toggle);
			DoNotOptimize(changed);
		}, 1.0, "event", "per button event");
	}

	// =========================================================================
	// Suite 3: Motion Matching Core (ScoreFrame, Search, SearchStrafe, Stop/Turn)
	// =========================================================================
	void RunSuiteMatching(BenchRunner& a_runner, const BenchFixture& a_fx)
	{
		if (!a_runner.ShouldRunSuite("matching")) return;
		a_runner.BeginSuite("matching", "MotionMatcher Search (198 holstered / 296 combat), Scoring, StopDist & TurnPhase");

		const MatchWeights w{};
		const auto& hDb = a_fx.holsteredDb;
		const auto& cDb = a_fx.combatDb;
		const auto& runClip = hDb.clips[static_cast<std::size_t>(a_fx.idxRunLoop)];
		const auto& stopClip = hDb.clips[static_cast<std::size_t>(a_fx.idxRunStop)];
		const auto& turnClip = hDb.clips[static_cast<std::size_t>(a_fx.idxRunTurn180)];
		const auto& runFrame = hDb.frames[runClip.startFrameIndex + 10u];

		// Hot inner kernel: ScoreFrame across 1000 frames (nanoseconds per scored frame)
		a_runner.Measure("matching", "MotionMatcher::ScoreFrame(1000_frames_loop)", [&]() {
			float sum = 0.0f;
			const std::size_t limit = std::min<std::size_t>(1000u, hDb.frames.size());
			for (std::size_t i = 0; i < limit; ++i) {
				sum += MotionMatcher::ScoreFrame(hDb.frames[i], a_fx.qRun, w, true);
			}
			DoNotOptimize(sum);
		}, 1000.0, "frame", "hot loop scalar cost");

		a_runner.Measure("matching", "MotionMatcher::ScoreFrame(1000_frames_turn180)", [&]() {
			float sum = 0.0f;
			const std::size_t limit = std::min<std::size_t>(1000u, hDb.frames.size());
			for (std::size_t i = 0; i < limit; ++i) {
				sum += MotionMatcher::ScoreFrame(hDb.frames[i], a_fx.qTurn180, w, false, true, 1);
			}
			DoNotOptimize(sum);
		}, 1000.0, "frame", "hot pivot entry cost");

		// Helper to count how many candidate frames each query evaluates for accurate ns/frame reporting
		auto countAllowedHolstered = [&](const QueryFeatures& a_q, std::int32_t a_curClip) -> double {
			std::size_t n = 0;
			for (std::size_t ci = 0; ci < hDb.clips.size(); ++ci) {
				const auto& c = hDb.clips[ci];
				if (!MotionMatcher::IsClipAllowedForQuery(c, a_q, static_cast<std::int32_t>(ci) == a_curClip, 10u)) continue;
				std::uint32_t s = 0, e = 0;
				MotionMatcher::EntryFrameWindow(c, static_cast<std::int32_t>(ci) == a_curClip, w, s, e, a_q.crispStops);
				if (e > s) n += (e - s);
			}
			return static_cast<double>(std::max<std::size_t>(1u, n));
		};

		// Full MotionMatcher::Search on real holstered.mmdb (198 clips)
		auto benchSearch = [&](const char* a_name, const QueryFeatures& a_q, std::int32_t a_curClip, std::int32_t a_curF, bool a_force) {
			const double candFrames = countAllowedHolstered(a_q, a_curClip);
			char det[64]{};
			std::snprintf(det, sizeof(det), "%.0f cand frames / %zu total", candFrames, hDb.frames.size());
			a_runner.Measure("matching", a_name, [&]() {
				const auto r = MotionMatcher::Search(hDb, a_q, a_curClip, a_curF, a_force, w);
				DoNotOptimize(r.globalFrame);
				DoNotOptimize(r.cost);
			}, candFrames, "cand", det);
		};

		benchSearch("Search_Holstered(Idle)", a_fx.qIdle, a_fx.idxIdle, 10, false);
		benchSearch("Search_Holstered(Walk)", a_fx.qWalk, a_fx.idxWalkLoop, 10, false);
		benchSearch("Search_Holstered(Run_Steady)", a_fx.qRun, a_fx.idxRunLoop, 10, false);
		benchSearch("Search_Holstered(Sprint_Steady)", a_fx.qSprint, a_fx.idxSprintLoop, 10, false);
		benchSearch("Search_Holstered(Start_From_Idle_Force)", a_fx.qStartFromIdle, a_fx.idxIdle, 10, true);
		benchSearch("Search_Holstered(Turn180_Reversal_Force)", a_fx.qTurn180, a_fx.idxRunLoop, 10, true);
		benchSearch("Search_Holstered(Cut90_Force)", a_fx.qCut90, a_fx.idxRunLoop, 10, true);
		benchSearch("Search_Holstered(Stop_Entry_Force)", a_fx.qStopEntry, a_fx.idxRunLoop, 10, true);
		benchSearch("Search_Holstered(Crouch_Walk)", a_fx.qCrouchWalk, a_fx.idxCrouchLoop, 10, false);
		benchSearch("Search_Holstered(Uphill_Slope)", a_fx.qSlopeUp, a_fx.idxRunLoop, 10, false);

		// Full MotionMatcher::SearchStrafe on real combat.mmdb (296 clips!)
		auto benchStrafe = [&](const char* a_name, const QueryFeatures& a_q, std::int32_t a_curClip, std::int32_t a_curF, bool a_force) {
			char det[64]{};
			std::snprintf(det, sizeof(det), "%zu clips / %zu frames", cDb.clips.size(), cDb.frames.size());
			a_runner.Measure("matching", a_name, [&]() {
				const auto r = MotionMatcher::SearchStrafe(cDb, a_q, a_curClip, a_curF, a_force, w);
				DoNotOptimize(r.globalFrame);
				DoNotOptimize(r.cost);
			}, static_cast<double>(cDb.frames.size()), "db_f", det);
		};

		benchStrafe("SearchStrafe_Combat(Idle)", a_fx.qCombatIdle, a_fx.idxCombatIdle, 10, false);
		benchStrafe("SearchStrafe_Combat(StandTurn_Force)", a_fx.qCombatStandTurn, a_fx.idxCombatIdle, 10, true);
		benchStrafe("SearchStrafe_Combat(Run_Fwd)", a_fx.qCombatStrafeF, a_fx.idxCombatRunF, 10, false);
		benchStrafe("SearchStrafe_Combat(Run_Left)", a_fx.qCombatStrafeL, a_fx.idxCombatRunL, 10, false);
		benchStrafe("SearchStrafe_Combat(Reversal_Force)", a_fx.qCombatStrafeRev, a_fx.idxCombatRunL, 10, true);
		benchStrafe("SearchStrafe_Combat(BoxCut90_Force)", a_fx.qCombatBoxCut, a_fx.idxCombatRunF, 10, true);
		benchStrafe("SearchStrafe_Combat(Stop_Entry_Force)", a_fx.qCombatStop, a_fx.idxCombatRunF, 10, true);
		benchStrafe("SearchStrafe_Combat(Crouch_Strafe)", a_fx.qCombatCrouch, a_fx.idxCombatRunL, 10, false);

		// PlayRate, StopDistanceMatcher, TurnPhaseMatcher, IdleBreakScheduler
		a_runner.Measure("matching", "MotionMatcher::ComputeGroundedPlayRate", [&]() {
			const float r = MotionMatcher::ComputeGroundedPlayRate(
				4.25f, runFrame.rootSpeedXY, 1.0f, false, false, true, true, 0.95f, false, false, false, false);
			DoNotOptimize(r);
		}, 1.0, "call");

		StopBrakingParams stopParams{};
		stopParams.speedMps = 4.25f;
		stopParams.stopDragRate = a_fx.feelProfile.mover.stopDragRate;
		stopParams.stopLinearDecelMps2 = a_fx.feelProfile.mover.stopLinearDecelMps2;

		a_runner.Measure("matching", "StopDistanceMatcher::PredictDist+Time", [&]() {
			const float d = StopDistanceMatcher::PredictRemainingStopDistM(stopParams);
			const float t = StopDistanceMatcher::PredictRemainingStopTimeSec(stopParams);
			DoNotOptimize(d + t);
		}, 1.0, "call", "closed-form braking integral");

		a_runner.Measure("matching", "StopDistanceMatcher::ComputeCursorPlayRate", [&]() {
			const auto out = StopDistanceMatcher::ComputeCursorPlayRate(
				hDb, stopClip, 0.25f, 1.0f / 60.0f, 2.8f, 0.45f, 1.0f, false, false, 0.28f);
			DoNotOptimize(out.playRate);
		}, 1.0, "call", "binary search + cursor warp");

		a_runner.Measure("matching", "MotionDatabase::FindStopTimeForRemainingDist", [&]() {
			const float t = hDb.FindStopTimeForRemainingDist(stopClip, 0.45f, 0.10f);
			DoNotOptimize(t);
		}, 1.0, "lookup", "O(log N) suffix lookup");

		TurnPhaseMatcher turnMatcher;
		TurnPhaseMatcher::Config turnCfg{};
		float turnT = 0.2f;
		a_runner.Measure("matching", "TurnPhaseMatcher::Update(Turn180)", [&]() {
			turnT += 1.0f / 60.0f;
			if (turnT > 1.2f) turnT = 0.15f;
			const auto out = turnMatcher.Update(
				hDb, a_fx.idxRunTurn180, turnClip, turnT, 54u, 2.4f, -0.3f, 2.1f, 1.0f / 60.0f, turnCfg);
			DoNotOptimize(out.playRate + out.yawScale);
		}, 1.0, "frame", "180 pivot phase tracking");

		IdleBreakScheduler idleSched = a_fx.idleBreak;
		a_runner.Measure("matching", "IdleBreakScheduler::Tick", [&]() {
			std::int32_t outClip = -1;
			const bool fire = idleSched.Tick(true, false, 0.0f, 1.0f / 60.0f, outClip, {}, false);
			DoNotOptimize(fire);
			DoNotOptimize(outClip);
		}, 1.0, "frame");
	}

	// =========================================================================
	// Suite 4: Trajectory Predictor & SmoothMover / DirectionalMath Physics
	// =========================================================================
	void RunSuiteMovement(BenchRunner& a_runner, const BenchFixture& a_fx)
	{
		if (!a_runner.ShouldRunSuite("movement")) return;
		a_runner.BeginSuite("movement", "TrajectoryPredictor (History + 36-Step Rollout), SmoothMover & DirectionalMath");

		const float dt = 1.0f / 60.0f;

		// TrajectoryPredictor holstered
		TrajectoryPredictor predH;
		QueryFeatures q{};
		double simT = 0.0;
		float capX = 0.0f, capY = 0.0f;
		for (int i = 0; i < 16; ++i) {
			simT += dt;
			capY += 4.25f * dt;
			predH.UpdateHistory(
				simT, capX, capY, 0.0f, 0.0f, 0.0f, 1.0f, false, false, q,
				a_fx.feelProfile.trajectory, false, false, 0.0f, true, 0.0f, 4.25f, 1.0f, -1.0f, 0.0f, dt);
		}

		a_runner.Measure("movement", "TrajectoryPredictor::UpdateHistory(Holstered)", [&]() {
			simT += dt;
			capY += 4.25f * dt;
			predH.UpdateHistory(
				simT, capX, capY, 0.0f, 0.25f, 0.2f, 0.98f, false, false, q,
				a_fx.feelProfile.trajectory, false, false, 0.0f, true, 0.8f, 4.15f, 1.0f, -1.0f, 0.0f, dt);
			DoNotOptimize(q.smoothedSpeedXY);
		}, 1.0, "frame", "every-frame history update");

		a_runner.Measure("movement", "TrajectoryPredictor::PredictFuture(Run_36step)", [&]() {
			predH.PredictFuture(q);
			DoNotOptimize(q.trajPosXY[4][1]);
		}, 36.0, "substep", "search-frame rollout");

		// Reversal rollout (heaviest branch inside PredictFuture)
		TrajectoryPredictor predRev;
		QueryFeatures qRev{};
		double revT = 0.0;
		for (int i = 0; i < 16; ++i) {
			revT += dt;
			predRev.UpdateHistory(
				revT, 0.0f, static_cast<float>(i) * 4.25f * dt, 0.0f, 0.0f, 0.0f, -1.0f, false, false, qRev,
				a_fx.feelProfile.trajectory, true, false, 1.0f, true, 0.0f, 4.25f, 1.0f, -1.0f, 1.0f, dt);
		}
		a_runner.Measure("movement", "TrajectoryPredictor::PredictFuture(Reversal)", [&]() {
			predRev.PredictFuture(qRev);
			DoNotOptimize(qRev.trajPosXY[4][1]);
		}, 36.0, "substep", "180 brake+pivot rollout");

		// TrajectoryPredictor strafe
		TrajectoryPredictor predS;
		QueryFeatures qS{};
		double sT = 0.0;
		float sx = 0.0f, sy = 0.0f;
		for (int i = 0; i < 16; ++i) {
			sT += dt;
			sx -= 3.5f * dt;
			predS.UpdateHistoryStrafe(
				sT, sx, sy, 0.0f, 0.1f, -1.0f, 0.0f, false, false, qS,
				a_fx.feelProfile.trajectory, false, true, 3.75f, 0.0f, true, -3.5f, 0.0f, dt);
		}

		a_runner.Measure("movement", "TrajectoryPredictor::UpdateHistoryStrafe", [&]() {
			sT += dt;
			sx -= 3.5f * dt;
			predS.UpdateHistoryStrafe(
				sT, sx, sy, 0.0f, 0.1f, -1.0f, 0.2f, false, false, qS,
				a_fx.feelProfile.trajectory, false, true, 3.75f, 0.0f, true, -3.5f, 0.5f, dt);
			DoNotOptimize(qS.moveLocalX);
		}, 1.0, "frame");

		a_runner.Measure("movement", "TrajectoryPredictor::PredictFutureStrafe", [&]() {
			predS.PredictFutureStrafe(qS);
			DoNotOptimize(qS.trajPosXY[4][0]);
		}, 36.0, "substep", "combat 8-way rollout");

		// SmoothMover
		SmoothMover mover;
		mover.SeedVelocity(0.0f, 4.25f);
		float heading = 0.0f;
		float mCapX = 0.0f, mCapY = 0.0f;
		a_runner.Measure("movement", "SmoothMover::Step(Holstered_Curve)", [&]() {
			const auto out = mover.Step(
				0.35f, 0.93f, false, false, 0.4f, heading, dt, a_fx.feelProfile.mover, false, {}, 1.0f);
			heading = Wrap2Pi(heading + out.yawVelRadS * dt);
			DoNotOptimize(out.speed + out.yawVelRadS);
		}, 1.0, "frame", "360 facing + traction");

		SmoothMover revMover;
		a_runner.Measure("movement", "SmoothMover::Step(180_Reversal_Brake)", [&]() {
			revMover.SeedVelocity(0.0f, 4.25f);
			const auto out = revMover.Step(
				0.0f, -1.0f, false, false, 0.0f, 0.0f, dt, a_fx.feelProfile.mover, false, {}, 1.0f);
			DoNotOptimize(out.speed + out.yawVelRadS);
		}, 1.0, "frame", "reversal brake branch");

		a_runner.Measure("movement", "SmoothMover::ObserveCapsulePosition", [&]() {
			mCapY += 0.07f;
			mover.ObserveCapsulePosition(mCapX, mCapY, dt, false);
			DoNotOptimize(mover.Speed());
		}, 1.0, "frame", "wall-bleed observer");

		SmoothMover strafeMover;
		strafeMover.SeedVelocity(0.0f, 3.75f);
		a_runner.Measure("movement", "SmoothMover::StepStrafe(BoxCut_90)", [&]() {
			const auto out = strafeMover.StepStrafe(
				1.0f, 0.0f, 3.75f, 0.0f, dt, a_fx.feelProfile.mover, false, {});
			DoNotOptimize(out.velX + out.velY);
		}, 1.0, "frame", "combat 8-way strafe");

		// DirectionalMath & policy/guards
		DirectionalMath dirMath;
		a_runner.Measure("movement", "DirectionalMath::Step", [&]() {
			const auto out = dirMath.Step(0.5f, 0.86f, false, 0.3f, 0.0f, 1.2f, 3.8f, dt);
			DoNotOptimize(out.newHeadingRad);
		}, 1.0, "frame");

		GaitSpeedResolver gaitRes;
		GaitSpeedResolver::Input gIn{};
		gIn.inputMag = 0.72f;
		gIn.usingGamepadStick = true;
		gIn.vanillaOutSpeed = 4.25f;
		gIn.speedScale = 1.15f;
		gIn.holstered = true;
		a_runner.Measure("movement", "GaitSpeedResolver::Resolve(Gamepad)", [&]() {
			const auto out = gaitRes.Resolve(gIn);
			DoNotOptimize(out.targetSpeedMps);
		}, 1.0, "frame");

		LoweredWeapon360Controller low360;
		LoweredWeapon360Controller::Input l360In{};
		l360In.featureEnabled = true;
		l360In.inThirdPerson = true;
		l360In.weaponState = 2;
		l360In.isWeaponLowered = true;
		double l360T = 0.0;
		a_runner.Measure("movement", "LoweredWeapon360Controller::Update", [&]() {
			l360T += dt;
			l360In.nowSec = l360T;
			const auto out = low360.Update(l360In);
			DoNotOptimize(out.active);
		}, 1.0, "frame");

		InteractionYieldGuard yieldGuard;
		double ygT = 0.0;
		a_runner.Measure("movement", "InteractionYieldGuard::Update", [&]() {
			ygT += dt;
			const auto out = yieldGuard.Update({ .nowSec = ygT, .animObjActive = false, .powerCastActive = false });
			DoNotOptimize(out.fullBodyActionHeld);
		}, 1.0, "frame");

		CombatStationaryTurnGate turnGate;
		turnGate.SyncHeading(0.0f);
		a_runner.Measure("movement", "CombatStationaryTurnGate::Update", [&]() {
			const bool sup = turnGate.UpdateSuppressTwist(0.0f, dt, false, true, true, false);
			DoNotOptimize(sup);
		}, 1.0, "frame");
	}
}
