#include "Telemetry/RecentCapture.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace
{
	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			++g_failures;
			std::fprintf(stderr, "FAIL: %s\n", msg);
		}
	}

	bool Near(float a, float b, float eps = 1e-4f) noexcept
	{
		return std::abs(a - b) <= eps;
	}

	void TestTrackedBoneLookupAndHeader()
	{
		using namespace OSF::Locomotion::Telemetry;
		Check(FindTrackedBoneIndex("com") == 0, "COM is tracked index 0");
		Check(FindTrackedBoneIndex("c_hips") == 1, "C_Hips is tracked index 1");
		Check(FindTrackedBoneIndex("l_foot") == 10, "L_Foot is tracked index 10");
		Check(FindTrackedBoneIndex("r_wrist") == 23, "R_Wrist is tracked index 23");
		Check(FindTrackedBoneIndex("nonexistent_bone") == -1, "Unknown bone returns -1");

		const auto hdr = MakeBoneTraceHeader(42u);
		Check(hdr.frameCount == 42u && hdr.frameBytes == sizeof(BoneTraceFrame), "Header carries frame count and frame byte size");
		Check(std::string_view{ hdr.boneNames[0] } == "com", "Header boneNames[0] is com");
		Check(std::string_view{ hdr.stageNames[2] } == "PostIK", "Header stageNames[2] is PostIK");
		Check(std::string_view{ hdr.stageNames[3] } == "FinalWorld", "Header stageNames[3] is FinalWorld");
	}

	void TestActorSpaceFkComposition()
	{
		using namespace OSF::Locomotion::Telemetry;
		using OSF::Locomotion::Math::PoseJoint;

		// 3-joint chain: 0=COM (rotated +90 deg CCW around Z, pos=(0, 1, 1)), 1=C_Hips (local y=+0.5), 2=L_Foot (local z=-0.8)
		const float halfPi = 3.14159265f * 0.5f;
		const float s = std::sin(halfPi * 0.5f);
		const float c = std::cos(halfPi * 0.5f);
		std::vector<PoseJoint> pose(3);
		pose[0] = { .pos = { 0.0f, 1.0f, 1.0f }, .rot = { 0.0f, 0.0f, s, c } };
		pose[1] = { .pos = { 0.0f, 0.5f, 0.0f }, .rot = { 0.0f, 0.0f, 0.0f, 1.0f } };
		pose[2] = { .pos = { 0.0f, 0.0f, -0.8f }, .rot = { 0.0f, 0.0f, 0.0f, 1.0f } };
		const std::int16_t parents[3] = { -1, 0, 1 };

		std::array<std::int16_t, kBoneTraceBoneCount> tracked{};
		tracked.fill(-1);
		tracked[0] = 0;   // com
		tracked[1] = 1;   // c_hips
		tracked[10] = 2;  // l_foot

		BonePose out[kBoneTraceBoneCount]{};
		std::uint32_t mask = 0u;
		CaptureActorSpacePose(pose.data(), parents, pose.size(), tracked, out, mask);

		Check((mask & (1u << 0)) != 0u && (mask & (1u << 1)) != 0u && (mask & (1u << 10)) != 0u,
			"Valid mask marks all mapped tracked bones");
		Check((mask & (1u << 2)) == 0u, "Unmapped bones stay cleared in valid mask");
		// +90 deg CCW rotates +Y -> -X, so C_Hips lands at (-0.5, 1.0, 1.0) and L_Foot at (-0.5, 1.0, 0.2).
		Check(Near(out[1].pos[0], -0.5f) && Near(out[1].pos[1], 1.0f) && Near(out[1].pos[2], 1.0f),
			"Actor-space FK rotates child offset by parent quaternion");
		Check(Near(out[10].pos[0], -0.5f) && Near(out[10].pos[1], 1.0f) && Near(out[10].pos[2], 0.2f),
			"Actor-space FK chains multi-level translations accurately");
	}

	void TestRecentCapture()
	{
		using namespace OSF::Locomotion::Telemetry;
		RecentCapture history;
		CaptureFrames saved;
		constexpr std::uint64_t second = 1'000'000'000;
		for (const auto hz : { 30u, 60u, 165u, 240u }) {
			history.Clear();
			for (unsigned i = 0; i <= 10 * hz; ++i) {
				OSF::Locomotion::RigMath::TelemetryRow row{};
				row.frame = i;
				row.dt = i == 8 * hz ? 0.0f : 1.0f / hz;
				row.mmClip = i % 50;
				row.marker = i / hz;
				BoneTraceFrame pose{};
				pose.clipIndex = row.mmClip;
				pose.marker = row.marker;
				pose.engineFrameStamp = i;
				pose.wallDtSec = row.dt;
				pose.stages[3][0].pos[0] = static_cast<float>(i);
				history.Push(i * second / hz, row, pose);
			}
			history.CopyWindow(10 * second, saved);
			Check(saved.rows.size() == 3 * hz + 1 && saved.bones.size() == saved.rows.size(),
				"Window tracks wall time across frame rates and ring wrap");
			if (saved.rows.size() != 3 * hz + 1 || saved.bones.size() != saved.rows.size()) return;
			Check(saved.rows.front().dt == 0 && saved.bones.front().wallDtSec == 0 &&
				saved.rows.front().timeSec == 0 && saved.rows.back().timeSec == 3.0, "Rebased endpoints");
			for (unsigned i = 0; i < saved.rows.size(); ++i) {
				const auto& row = saved.rows[i];
				const auto& pose = saved.bones[i];
				Check(row.frame == i && pose.frameIndex == i && row.timeSec == pose.timeSec &&
					row.marker == pose.marker && row.mmClip == pose.clipIndex && row.dt == pose.wallDtSec &&
					Near(row.dt, i ? 1.0f / hz : 0.0f) &&
					pose.engineFrameStamp == 7 * hz + i && pose.stages[3][0].pos[0] == static_cast<float>(7 * hz + i),
					"Paired movement and bone frames remain in order");
			}
		}

		CaptureFrames again;
		history.CopyWindow(9 * second, again);
		Check(again.rows.size() == 721 && again.rows.back().marker == 9, "A second request excludes future frames");
		history.CopyWindow(14 * second, again);
		Check(again.rows.empty() && again.bones.empty(), "No stale data after a long gap");
		history.Clear();
		history.CopyWindow(10 * second, again);
		Check(again.rows.empty() && again.bones.empty(), "World reset clears both streams");
		history.Push(10 * second, {}, {});
		history.CopyWindow(10 * second, again);
		Check(again.rows.size() == 1 && saved.rows.size() == 721, "Partial history and independent saved copy");

		const auto csv = std::filesystem::temp_directory_path() / "osf_locomotion_recent_test.csv";
		const auto bin = std::filesystem::temp_directory_path() / "osf_locomotion_recent_test.bin";
		Check(WriteCaptureCsv(csv, saved.rows) && WriteBoneTraceFile(bin, saved.bones), "Write recent capture pair");
		{
			std::ifstream in(csv);
			std::string line;
			std::getline(in, line);
			unsigned count = 0;
			while (std::getline(in, line)) {
				Check(line.starts_with(std::to_string(count) + ","), "CSV frame numbers");
				++count;
			}
			BoneTraceHeader header{};
			std::string error;
			Check(count == 721 && ReadBoneTraceFile(bin, header, again.bones, error) &&
				again.bones.size() == count && again.bones.back().frameIndex == count - 1, "Matching files on disk");
		}
		std::filesystem::remove(csv);
		std::filesystem::remove(bin);
	}

	void TestBinaryRoundTrip()
	{
		using namespace OSF::Locomotion::Telemetry;
		std::vector<BoneTraceFrame> frames(3);
		for (std::uint32_t i = 0; i < 3; ++i) {
			frames[i].frameIndex = i;
			frames[i].timeSec = i * (1.0 / 60.0);
			frames[i].wallDtSec = 1.0f / 60.0f;
			frames[i].simDtSec = 1.0f / 60.0f;
			frames[i].clipIndex = 38;
			frames[i].playRate = 1.0f;
			frames[i].strideScale = 1.0f;
			frames[i].flags = BoneTraceFlags::kMmActive | BoneTraceFlags::kHasStage2;
			frames[i].validBoneMask[2] = 0x3u;
			frames[i].stages[2][0].pos[2] = 0.95f + 0.01f * static_cast<float>(i);
			frames[i].stages[2][1].pos[1] = -0.05f * static_cast<float>(i);
		}

		const auto tmpPath = std::filesystem::temp_directory_path() / "osf_locomotion_bonetrace_test.bin";
		Check(WriteBoneTraceFile(tmpPath, frames), "Writes OSFB binary file cleanly");

		BoneTraceHeader hdr{};
		std::vector<BoneTraceFrame> readBack;
		std::string err;
		Check(ReadBoneTraceFile(tmpPath, hdr, readBack, err), "Reads OSFB binary file back cleanly");
		std::error_code ec;
		std::filesystem::remove(tmpPath, ec);

		Check(hdr.frameCount == 3u && readBack.size() == 3u, "Round-trip preserves exact frame count");
		if (readBack.size() == 3u) {
			Check(readBack[2].frameIndex == 2u && readBack[2].clipIndex == 38, "Round-trip preserves frame metadata");
			Check(Near(readBack[2].stages[2][0].pos[2], 0.97f), "Round-trip preserves stage bone coordinates");
			Check(Near(readBack[2].stages[2][1].pos[1], -0.10f), "Round-trip preserves child bone coordinates");
		}
	}
}

int main()
{
	TestTrackedBoneLookupAndHeader();
	TestActorSpaceFkComposition();
	TestBinaryRoundTrip();
	TestRecentCapture();
	if (g_failures == 0) {
		std::printf("BoneTraceTest: ALL PASSED\n");
	}
	return g_failures;
}
