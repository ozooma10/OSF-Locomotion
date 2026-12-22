#include "Animation/FirstPersonBody.h"

#include "BuildConfig.h"
#include "Math/LocomotionMath.h"
#include "Telemetry/RigMath.h"

#include <algorithm>
#include <atomic>
#include <cmath>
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
			std::uint16_t                spine = kNoBone;
			std::uint16_t                head = kNoBone;
			// The weapon bones hang from the chest, so hiding the arms leaves the weapon in view.
			std::array<std::uint16_t, 4> armsAndWeapons{ kNoBone, kNoBone, kNoBone, kNoBone };

			[[nodiscard]] bool Complete() const noexcept
			{
				return com != kNoBone && neck != kNoBone && spine != kNoBone && head != kNoBone &&
					std::ranges::find(armsAndWeapons, kNoBone) == armsAndWeapons.end();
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

		std::mutex    g_lock;  // Guards everything below. Never held across an engine call.
		View          g_view{};
		Bones         g_bones{};
		BodyPlacement g_placement{};
		std::uint64_t g_lastComposeNs = 0;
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
			const std::array<std::pair<std::string_view, std::uint16_t*>, 8> wanted{ {
				{ "COM", &bones.com },
				{ "C_Neck", &bones.neck },
				{ "C_Spine", &bones.spine },
				{ "C_Head", &bones.head },
				{ "L_Biceps", &bones.armsAndWeapons[0] },
				{ "R_Biceps", &bones.armsAndWeapons[1] },
				{ "Weapon", &bones.armsAndWeapons[2] },
				{ "WeaponLeft", &bones.armsAndWeapons[3] },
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
				for (const auto& [bone, index] : wanted) {
					if (*index == kNoBone) REX::WARN("[FirstPersonBody] Player rig has no {} bone", bone);
				}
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
		const auto nowNs = Math::NowSteadyNs();
		m_deltaTime = std::min(static_cast<float>(nowNs - std::exchange(g_lastComposeNs, nowNs)) * 1e-9f, 0.1f);

		Set(Slot(m_locals, g_bones.head)[15], kHiddenScale);
		if (m_hidArms) {
			for (const auto bone : g_bones.armsAndWeapons) Set(Slot(m_locals, bone)[15], kHiddenScale);
		}
		m_offset = g_placement.Place(g_view.eye, g_view.yaw, g_airborne.load(), m_deltaTime);
		Move(g_bones.com, m_offset.body);
		Move(g_bones.spine, { .z = m_offset.spineLift });
		m_straightenRad = g_placement.StraightenRad();
		if (m_straightenRad > 0.0f) PitchBack(g_bones.spine, g_view.yaw, m_straightenRad);
	}

	void ComposeEdits::Set(float& slot, float value) noexcept
	{
		m_edits[m_editCount++] = { &slot, std::exchange(slot, value) };
	}

	// From the previous compose, one frame of turn behind at most.
	const float* ComposeEdits::ParentWorld(std::uint16_t bone) const noexcept
	{
		const auto* rig = m_model->rig;
		const std::uint16_t parent = rig->parents ? rig->parents[bone] : kNoBone;
		return parent < m_model->rigBoneCount ? Slot(reinterpret_cast<float*>(rig->world->data), parent) : m_root;
	}

	void ComposeEdits::Move(std::uint16_t bone, const BodyPlacement::Vec3& offset) noexcept
	{
		const float* parent = ParentWorld(bone);
		const float scale = std::abs(parent[15]) > 1e-3f ? parent[15] : 1.0f;
		float* local = Slot(m_locals, bone);
		for (std::size_t axis = 0; axis < 3; ++axis) {
			const float* row = parent + axis * 4u;
			Set(local[12 + axis], local[12 + axis] + (offset.x * row[0] + offset.y * row[1] + offset.z * row[2]) / scale);
		}
	}

	void ComposeEdits::PitchBack(std::uint16_t bone, float yawRad, float angleRad) noexcept
	{
		// Rotation rows are the bone's axes in its parent's frame.
		const float* parent = ParentWorld(bone);
		float* local = Slot(m_locals, bone);
		for (std::size_t axis = 0; axis < 3; ++axis) {
			float* row = local + axis * 4u;
			const auto turned = BodyPlacement::PitchBack({
				row[0] * parent[0] + row[1] * parent[4] + row[2] * parent[8],
				row[0] * parent[1] + row[1] * parent[5] + row[2] * parent[9],
				row[0] * parent[2] + row[1] * parent[6] + row[2] * parent[10] }, yawRad, angleRad);
			for (std::size_t i = 0; i < 3; ++i) {
				const float* parentRow = parent + i * 4u;
				Set(row[i], turned.x * parentRow[0] + turned.y * parentRow[1] + turned.z * parentRow[2]);
			}
		}
	}

	ComposeEdits::~ComposeEdits()
	{
		if (!m_model) return;
		std::scoped_lock lock{ g_lock };
		const auto* rig = m_model->rig;
		if (!rig || !rig->local || reinterpret_cast<float*>(rig->local->data) != m_locals) return;  // Rebuilt mid-compose.

		while (m_editCount > 0) {
			const auto& edit = m_edits[--m_editCount];
			*edit.slot = edit.original;
		}

		if (!g_view.valid || !rig->world || !rig->world->data) return;
		const float* neck = Slot(reinterpret_cast<float*>(rig->world->data), g_bones.neck);
		const BodyPlacement::Vec3 placed{ neck[12] - m_root[12], neck[13] - m_root[13], neck[14] - m_root[14] };
		const auto& body = m_offset.body;
		g_placement.ObserveNeck({ placed.x - body.x, placed.y - body.y, placed.z - body.z - m_offset.spineLift }, g_view.yaw, m_deltaTime);
		const float* spine = Slot(reinterpret_cast<float*>(rig->world->data), g_bones.spine);
		g_placement.ObserveLean({ neck[12] - spine[12], neck[13] - spine[13], neck[14] - spine[14] }, m_straightenRad, g_view.yaw, m_deltaTime);
#if OSF_LOCOMOTION_DEV_TELEMETRY
		if (const auto nowNs = Math::NowSteadyNs(); nowNs - g_lastReportNs > 100'000'000ull) {
			g_lastReportNs = nowNs;
			const auto eye = BodyPlacement::ToView(g_view.eye, g_view.yaw);
			const auto at = BodyPlacement::ToView(placed, g_view.yaw);
			// The live runner scores this line.
			REX::INFO("[FirstPersonBody] behind={:.3f} right={:.3f} below={:.3f} bodyLift={:.3f} spineLift={:.3f} straighten={:.3f} "
				"eye=({:.3f}, {:.3f}, {:.3f}) root=({:.2f}, {:.2f}, {:.2f}) air={} arms={}",
				eye.y - at.y, at.x - eye.x, eye.z - at.z, body.z, m_offset.spineLift, m_straightenRad, eye.x, eye.y, eye.z,
				m_root[12], m_root[13], m_root[14], g_airborne.load(), m_hidArms ? "hidden" : "shown");
		}
#endif
	}
}
