#include "Animation/FirstPersonBody.h"

#include "Animation/BodyPlacement.h"
#include "BuildConfig.h"
#include "Math/LocomotionMath.h"
#include "Telemetry/RigMath.h"

#include <Windows.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <mutex>
#include <string_view>
#include <utility>

namespace OSF::Locomotion::Animation::FirstPersonBody
{
	namespace
	{
		constexpr std::uint64_t kAppCulled = 1;       // NiAVObject::flags bit 0
		constexpr std::uint16_t kNoBone = 0xFFFF;
		constexpr float         kHiddenScale = 1e-4f;  // Nonzero keeps inverse transforms finite.

		struct Bones
		{
			RigMath::RigIdentity         identity{};
			std::uint16_t                com = kNoBone;
			std::uint16_t                neck = kNoBone;
			std::uint16_t                head = kNoBone;
			std::array<std::uint16_t, 2> arms{ kNoBone, kNoBone };

			[[nodiscard]] bool Complete() const noexcept
			{
				return com != kNoBone && neck != kNoBone && head != kNoBone && arms[0] != kNoBone && arms[1] != kNoBone;
			}
		};

		struct View
		{
			BodyPlacement::Vec3 eye{};  // Camera relative to the actor root, world axes.
			float               yaw = 0.0f;
			bool                valid = false;
		};

		std::atomic_bool g_inFirstPerson{ false };
		std::atomic_bool g_driverActive{ false };
		std::atomic_bool g_hideArms{ false };
		std::atomic_bool g_airborne{ false };
#if OSF_LOCOMOTION_DEV_TELEMETRY
		// F13 compares following the sampled camera with standing on the actor root. Live runner only.
		std::atomic_bool g_followEye{ true };
#else
		constexpr bool   g_followEye = true;
#endif

		std::mutex    g_lock;  // Guards everything below. Never held across an engine call.
		View          g_view{};
		Bones         g_bones{};
		BodyPlacement g_placement{};
		std::uint64_t g_lastUpdateNs = 0;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::uint64_t g_lastReportNs = 0;
#endif

		// NiAVObject slot 61, declared as Unk61() without its argument in the current pin. The
		// player's own view switch (ID 102739) calls it on both roots from the main thread.
		void SetAppCulled(RE::NiAVObject* root, bool culled)
		{
			static const REL::Relocation<void (*)(RE::NiAVObject*, bool)> setAppCulled{ REL::ID(147242) };
			setAppCulled(root, culled);
		}

		[[nodiscard]] RE::NiPointer<RE::NiAVObject> BodyRoot(const RE::PlayerCharacter& player)
		{
			const auto loaded = player.loadedData.LockRead();
			return *loaded ? (*loaded)->data3D : nullptr;
		}

		[[nodiscard]] Bones Bind(const RE::BGSModelNode& model, const RigMath::RigIdentity& identity)
		{
			Bones bones{ .identity = identity };
			const std::array<std::pair<std::string_view, std::uint16_t*>, 5> wanted{ {
				{ "COM", &bones.com },
				{ "C_Neck", &bones.neck },
				{ "C_Head", &bones.head },
				{ "L_Biceps", &bones.arms[0] },
				{ "R_Biceps", &bones.arms[1] },
			} };
			for (const auto& entry : model.nodes) {
				if (!entry.node || entry.rigIndex >= model.rigBoneCount) continue;
				const char* name = entry.node->name.c_str();
				if (!name) continue;
				for (const auto& [bone, index] : wanted) {
					if (bone == name) *index = entry.rigIndex;
				}
			}
			if (!bones.Complete()) {
				REX::WARN("[FirstPersonBody] Player rig lacks a required bone (com={}, neck={}, head={}, arms={}/{})",
					bones.com, bones.neck, bones.head, bones.arms[0], bones.arms[1]);
			}
			return bones;
		}

		[[nodiscard]] float* Slot(float* transforms, std::uint16_t bone) noexcept
		{
			return transforms + static_cast<std::size_t>(bone) * 16u;
		}
	}

	void SyncVisibility() noexcept
	{
		const auto* camera = RE::PlayerCamera::GetSingleton();
		const auto* player = RE::PlayerCharacter::GetSingleton();
		const bool  firstPerson = camera && player && camera->IsInFirstPerson();
		if (!firstPerson) {
			// Starfield shows the body itself on the way out.
			if (g_inFirstPerson.exchange(false)) {
				std::scoped_lock lock{ g_lock };
				g_view = {};
				g_placement.Reset();
			}
			return;
		}

		const auto root = BodyRoot(*player);
		if (!root || !camera->cameraRoot) return;
		{
			const auto& eye = camera->cameraRoot->world.translate;
			const auto& feet = root->world.translate;
			std::scoped_lock lock{ g_lock };
			g_view = { .eye = { eye.x - feet.x, eye.y - feet.y, eye.z - feet.z }, .yaw = player->data.angle.z, .valid = true };
		}
		g_inFirstPerson = true;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		static bool wasDown = false;
		const bool  down = (::GetAsyncKeyState(VK_F13) & 0x8000) != 0;
		if (down && !wasDown) {
			g_followEye = !g_followEye.load();
			REX::INFO("[FirstPersonBody] Placement follows the {}", g_followEye.load() ? "camera" : "actor root");
		}
		wasDown = down;
#endif

		const bool hide = !g_driverActive.load();
		if (((root->flags & kAppCulled) != 0) != hide) {
			SetAppCulled(root.get(), hide);
			REX::DEBUG("[FirstPersonBody] {}", hide ? "Hidden, no pose" : "Shown");
		}
	}

	void ReportDriver(bool active, bool hideArms, bool airborne) noexcept
	{
		g_airborne = airborne;
		g_driverActive = active;
		g_hideArms = hideArms;
	}

	ComposeEdits::ComposeEdits(RE::BGSModelNode* model, const float* root) noexcept
	{
		if (!g_inFirstPerson.load() || !g_driverActive.load() || !root || !model || !model->rig ||
		    !model->rig->local || !model->rig->local->data || !model->rig->world || !model->rig->world->data) {
			return;
		}
		const auto* rig = model->rig;
		const RigMath::RigIdentity identity{ model, rig, rig->local->data, model->nodes.data(), model->rigBoneCount, model->nodes.size() };

		std::scoped_lock lock{ g_lock };
		if (g_bones.identity != identity) g_bones = Bind(*model, identity);
		if (!g_bones.Complete() || !g_view.valid) return;

		m_model = model;
		m_root = root;
		m_locals = reinterpret_cast<float*>(rig->local->data);
		m_hidArms = g_hideArms.load();

		m_headScale = std::exchange(Slot(m_locals, g_bones.head)[15], kHiddenScale);
		if (m_hidArms) {
			for (std::size_t i = 0; i < g_bones.arms.size(); ++i) {
				m_armScales[i] = std::exchange(Slot(m_locals, g_bones.arms[i])[15], kHiddenScale);
			}
		}

		// Express the world offset in the COM's parent space. The parent's world transform is from
		// the previous compose, one frame of turn behind at most.
		const auto offset = g_placement.Offset(g_view.yaw);
		m_shift[0] = offset.x;
		m_shift[1] = offset.y;
		m_shift[2] = offset.z;
		const std::uint16_t parentBone = rig->parents ? rig->parents[g_bones.com] : kNoBone;
		const float* parent = parentBone < model->rigBoneCount
			? Slot(reinterpret_cast<float*>(rig->world->data), parentBone) : root;
		const float scale = std::abs(parent[15]) > 1e-3f ? parent[15] : 1.0f;
		float* com = Slot(m_locals, g_bones.com);
		for (std::size_t axis = 0; axis < 3; ++axis) {
			const float* row = parent + axis * 4u;
			m_comTranslation[axis] = com[12 + axis];
			com[12 + axis] += (offset.x * row[0] + offset.y * row[1] + offset.z * row[2]) / scale;
		}
	}

	ComposeEdits::~ComposeEdits()
	{
		if (!m_model) return;
		std::scoped_lock lock{ g_lock };
		const auto* rig = m_model->rig;
		if (!rig || !rig->local || reinterpret_cast<float*>(rig->local->data) != m_locals) return;  // Rebuilt mid-compose.

		float* com = Slot(m_locals, g_bones.com);
		for (std::size_t axis = 0; axis < 3; ++axis) com[12 + axis] = m_comTranslation[axis];
		Slot(m_locals, g_bones.head)[15] = m_headScale;
		if (m_hidArms) {
			for (std::size_t i = 0; i < g_bones.arms.size(); ++i) Slot(m_locals, g_bones.arms[i])[15] = m_armScales[i];
		}

		if (!g_view.valid || !rig->world || !rig->world->data) return;
		const float* neck = Slot(reinterpret_cast<float*>(rig->world->data), g_bones.neck);
		const BodyPlacement::Vec3 neckFromRoot{ neck[12] - m_root[12] - m_shift[0], neck[13] - m_root[13] - m_shift[1],
			neck[14] - m_root[14] - m_shift[2] };
		auto eye = g_view.eye;
		if (!g_followEye) eye.x = eye.y = 0.0f;  // At rest the camera stands on the actor root.
		const auto  nowNs = Math::NowSteadyNs();
		const float deltaTime = std::min(static_cast<float>(nowNs - g_lastUpdateNs) * 1e-9f, 0.1f);
		g_lastUpdateNs = nowNs;
		g_placement.Update(eye, neckFromRoot, g_view.yaw, g_airborne.load(), deltaTime);
#if OSF_LOCOMOTION_DEV_TELEMETRY
		if (nowNs - g_lastReportNs > 200'000'000ull) {
			g_lastReportNs = nowNs;
			// The camera again, against this compose's root, to expose any lag in the main-thread sample.
			BodyPlacement::Vec3 now{};
			if (const auto* camera = RE::PlayerCamera::GetSingleton(); camera && camera->cameraRoot) {
				const auto& at = camera->cameraRoot->world.translate;
				now = { at.x - m_root[12], at.y - m_root[13], at.z - m_root[14] };
			}
			const float s = std::sin(g_view.yaw);
			const float c = std::cos(g_view.yaw);
			// Forward, right, up in the view frame.
			REX::INFO("[FirstPersonBody] shift=({:.3f}, {:.3f}, {:.3f}) eye=({:.3f}, {:.3f}, {:.3f}) eyeAtCompose=({:.3f}, {:.3f}, {:.3f}) "
				"neck=({:.3f}, {:.3f}, {:.3f}) root=({:.2f}, {:.2f}, {:.2f}) follow={} air={} arms={}",
				m_shift[0] * s + m_shift[1] * c, m_shift[0] * c - m_shift[1] * s, m_shift[2],
				g_view.eye.x * s + g_view.eye.y * c, g_view.eye.x * c - g_view.eye.y * s, g_view.eye.z,
				now.x * s + now.y * c, now.x * c - now.y * s, now.z,
				neckFromRoot.x * s + neckFromRoot.y * c, neckFromRoot.x * c - neckFromRoot.y * s, neckFromRoot.z,
				m_root[12], m_root[13], m_root[14], g_followEye ? "camera" : "root", g_airborne.load(), m_hidArms ? "hidden" : "shown");
		}
#endif
	}
}
