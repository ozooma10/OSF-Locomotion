#include "Preview/DollPose.h"

#include "Animation/ClipLoader.h"
#include "Animation/LocomotionDriver.h"
#include "Math/LocomotionMath.h"
#include "Preview/PosePreview.h"

#include <exception>

namespace OSF::Locomotion::Preview::DollPose
{
	namespace
	{
		using Clock = std::chrono::steady_clock;

		struct Bone
		{
			std::uint32_t node;
			std::uint16_t rig;
			std::uint16_t joint;
		};

		// A model update can repeat within a frame. Only a later one advances time.
		constexpr std::chrono::milliseconds kSameFrame{ 2 };

		std::atomic<const RE::BGSModelNode*> g_model{ nullptr };
		std::atomic_bool                     g_moving{ false };

		std::mutex                 g_lock;  // guards everything below
		Look                       g_look;
		RigMath::RigIdentity       g_rig{};
		std::vector<Bone>          g_bones;
		std::vector<BoneOffset>    g_offsets;
		PosePreview::Pose          g_vanilla;
		std::uint16_t              g_hipsRig = 0;
		std::array<float, 12>      g_writtenHips{};
		const PosePreview::Pose*   g_pose = nullptr;
		Clock::time_point          g_updated{};

		// ozz's allocator is destroyed at exit before this file's globals, and the preview frees through it.
		// Creating the preview on first use makes it go first.
		[[nodiscard]] PosePreview& GetPreview()
		{
			static PosePreview preview;
			return preview;
		}

		[[nodiscard]] float* Slot(const RE::BGSModelNode& model, std::uint16_t rig) noexcept
		{
			return reinterpret_cast<float*>(model.rig->local->data) + static_cast<std::size_t>(rig) * 16;
		}

		// The skeleton can be rebuilt while clothes load, so an incomplete one is tried again next time.
		[[nodiscard]] bool Bind(const RE::BGSModelNode& model)
		{
			const RigMath::RigIdentity rig{ &model, model.rig, model.rig->local->data, model.nodes.data(),
				model.rigBoneCount, model.nodes.size() };
			const auto& preview = GetPreview();
			if (rig == g_rig && g_vanilla.size() == preview.JointCount()) return true;
			g_rig = {};
			g_bones.clear();
			g_offsets.clear();
			g_vanilla.assign(preview.JointCount(), {});

			std::vector<bool> found(preview.JointCount());
			for (std::uint32_t i = 0; i < model.nodes.size(); ++i) {
				const auto& entry = model.nodes[i];
				const char* name = entry.node ? entry.node->name.c_str() : nullptr;
				if (!name || entry.rigIndex >= model.rigBoneCount) continue;
				const auto lower = Math::ToLower(name);
				const int joint = preview.FindJoint(lower);
				if (joint < 0 || found[joint] || !Animation::IsDrivenLocomotionBoneName(lower)) continue;
				found[joint] = true;
				g_bones.push_back({ i, entry.rigIndex, static_cast<std::uint16_t>(joint) });
				if (lower == "c_hips") g_hipsRig = entry.rigIndex;
			}
			for (const char* name : { "com", "c_hips", "l_thigh", "l_calf", "l_foot", "r_thigh", "r_calf", "r_foot" }) {
				const int joint = preview.FindJoint(name);
				if (joint < 0 || !found[joint]) return false;
			}
			g_offsets.reserve(g_bones.size());
			g_writtenHips = {};
			g_rig = rig;
			return true;
		}

		// Starfield's own pose for this frame, unless the buffer still holds the last one written here.
		void ReadVanilla(const RE::BGSModelNode& model)
		{
			if (std::memcmp(Slot(model, g_hipsRig), g_writtenHips.data(), sizeof(g_writtenHips)) == 0) return;
			g_offsets.clear();
			for (const auto& bone : g_bones) {
				const float* slot = Slot(model, bone.rig);
				auto& joint = g_vanilla[bone.joint];
				std::copy_n(slot + 12, 3, joint.pos);
				RigMath::MatrixToUnitQuat(slot, joint.rot);
				g_offsets.push_back({ bone.joint, { slot[12], slot[13], slot[14] } });
			}
		}

		void Write(RE::BGSModelNode& model)
		{
			const int rootJoint = GetPreview().RootJoint();
			for (const auto& bone : g_bones) {
				const auto& joint = (*g_pose)[bone.joint];
				float* slot = Slot(model, bone.rig);
				alignas(16) float rotation[12]{};
				RigMath::QuatToMatrix3x3(joint.rot, rotation);
				rotation[3] = rotation[7] = rotation[11] = 0.0f;
				std::memcpy(slot, rotation, sizeof(rotation));
				// Slot 15 is the bone's scale, which stays the character's own.
				const bool root = bone.joint == rootJoint;
				if (root) std::copy_n(joint.pos, 3, slot + 12);
				if (auto* node = model.nodes[bone.node].node) {
					std::memcpy(&node->local.rotate, rotation, sizeof(rotation));
					if (root) node->local.translate = { joint.pos[0], joint.pos[1], joint.pos[2] };
				}
			}
			std::copy_n(Slot(model, g_hipsRig), g_writtenHips.size(), g_writtenHips.begin());
		}
	}

	void Show(RE::BGSModelNode* model, const Look& look)
	{
		if (!model) return Stop();
		std::scoped_lock lock{ g_lock };
		g_look = look;
		if (g_model.load() == model) return;
		if (!g_model.load()) GetPreview().Restart();
		g_rig = {};
		g_pose = nullptr;
		g_model.store(model);
	}

	void Stop() noexcept
	{
		g_model.store(nullptr);
		std::scoped_lock lock{ g_lock };
		g_moving.store(false);
		g_rig = {};
		g_pose = nullptr;
	}

	bool Moving() noexcept
	{
		return g_moving.load();
	}

	bool IsDoll(const RE::BGSModelNode* model) noexcept
	{
		return model && g_model.load() == model;
	}

	void Pose(RE::BGSModelNode* model) noexcept
	{
		try {
			std::scoped_lock lock{ g_lock };
			if (!IsDoll(model) || !model->rig || !model->rig->local || !model->rig->local->data) return;
			const auto set = Animation::LocomotionDriver::GetSingleton().PreviewMotions(g_look.female, g_look.spacesuit);
			auto& preview = GetPreview();
			if (!preview.Use(set) || !Bind(*model)) return;

			ReadVanilla(*model);
			const auto now = Clock::now();
			if (!g_pose || now - g_updated >= kSameFrame) {
				const float dt = g_pose ? std::chrono::duration<float>(now - g_updated).count() : 0.0f;
				g_pose = &preview.Update(g_look.motion, g_look.feel, {
					.female = g_look.female,
					.spacesuit = g_look.spacesuit,
					.bulk = g_look.bulk,
					.skeleton = g_offsets,
					.vanillaPose = &g_vanilla,
				}, dt);
				g_updated = now;
			}
			Write(*model);
			g_moving.store(true);
		} catch (const std::exception& error) {
			g_model.store(nullptr);
			REX::ERROR("[Preview] Could not pose the preview character: {}", error.what());
		}
	}
}
