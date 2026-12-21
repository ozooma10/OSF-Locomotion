#pragma once

#include "BuildConfig.h"

#if OSF_LOCOMOTION_DEV_TELEMETRY
#include "Telemetry/BoneTrace.h"
#include "Telemetry/RigMath.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#endif

namespace RE
{
	class BGSModelNode;
	class BSFadeNode;
	class PlayerCharacter;
}

namespace OSF::Locomotion::Animation
{
	struct DriverStatus;
}

namespace OSF::Locomotion::Telemetry
{
	struct PlayerFrameSample;

	namespace CaptureRecorder
	{
		[[nodiscard]] bool IsRecording() noexcept;
		void ToggleRecording();
		void StopAndFlush(const char* reason);

#if OSF_LOCOMOTION_DEV_TELEMETRY
		struct FrameScratch
		{
			std::uint64_t                                 captureWorld = 0u;
			std::optional<RigMath::Transform>             preLFootFk;
			std::optional<RigMath::Transform>             preRFootFk;
			std::uint16_t                                 lFootIdx = UINT16_MAX;
			std::uint16_t                                 rFootIdx = UINT16_MAX;
			std::uint16_t                                 hipsIdx = UINT16_MAX;
			std::array<std::uint16_t, kBoneTraceBoneCount> trackedRigIdx{};
			alignas(BoneTraceFrame) std::byte             boneTraceStorage[sizeof(BoneTraceFrame)];
			BoneTraceFrame*                               boneTrace = nullptr;

			void InitBoneTrace() noexcept
			{
				boneTrace = new (boneTraceStorage) BoneTraceFrame{};
			}
		};

		[[nodiscard]] bool IsCapturing() noexcept;
		void EnableHistory() noexcept;
		void SaveRecent() noexcept;
		void OnWorldReset() noexcept;
		void NoteReplayFrame() noexcept;
		[[nodiscard]] std::uint64_t CurrentWorld() noexcept;

		void PrepareBones(const RE::BGSModelNode* model, FrameScratch& scratch) noexcept;
		void SamplePreComposeFeet(
			const RE::BGSModelNode* model,
			const float*            actorRootPtr,
			FrameScratch&           scratch) noexcept;
		void FinishAndStoreFrame(
			const RE::PlayerCharacter*     player,
			const RE::BSFadeNode*          rootNode,
			const RE::BGSModelNode*        model,
			std::uint64_t                  nowNs,
			bool                           hasEngineFrameStamp,
			std::uint32_t                  engineFrameStamp,
			const PlayerFrameSample&       sample,
			const Animation::DriverStatus& mmStatus,
			FrameScratch&                  scratch);
#endif
	}
}
