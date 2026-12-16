#include "Telemetry/BoneTrace.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace
{
	int g_failures = 0;

	void Check(bool a_cond, const char* a_msg)
	{
		if (!a_cond) {
			++g_failures;
			std::fprintf(stderr, "FAIL: %s\n", a_msg);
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
	if (g_failures == 0) {
		std::printf("BoneTraceTest: ALL PASSED\n");
	}
	return g_failures;
}
