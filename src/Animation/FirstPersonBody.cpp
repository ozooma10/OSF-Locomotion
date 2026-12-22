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
			std::uint16_t                leftClavicle = kNoBone;
			std::uint16_t                rightClavicle = kNoBone;
			// The weapon bones hang from the chest, so hiding the arms alone would leave the weapon in view.
			std::array<std::uint16_t, 5> hidden{ kNoBone, kNoBone, kNoBone, kNoBone, kNoBone };

			[[nodiscard]] bool Complete() const noexcept
			{
				return com != kNoBone && neck != kNoBone && spine != kNoBone && leftClavicle != kNoBone &&
					rightClavicle != kNoBone && std::ranges::find(hidden, kNoBone) == hidden.end();
			}
		};

		struct View
		{
			RigMath::Vec3 eye{};  // Camera relative to the actor root, world axes.
			float         yaw = 0.0f;
			bool          valid = false;
		};

		std::atomic_bool g_inFirstPerson{ false };
		std::atomic_bool g_driverActive{ false };
		std::atomic_bool g_airborne{ false };

		std::mutex    g_lock;  // Guards everything below. Never held across an engine call.
		View          g_view{};
		RigMath::Vec3 g_sampledEye{};
		Bones         g_bones{};
		BodyPlacement g_placement{};
		std::uint64_t g_lastComposeNs = 0;

#if OSF_LOCOMOTION_DEV_TELEMETRY
		// How the drawn chest moves against the view, next to the unedited pose. The live runner scores the line.
		struct MotionReport
		{
			struct Track
			{
				RigMath::Vec3 neck{};    // Metres from the eye, view frame.
				RigMath::Vec3 angles{};  // Degrees.
				float         peakSpeed = 0.0f;
				float         peakTurn = 0.0f;

				void Add(const BodyPlacement::Pose& pose, const View& view, float deltaTime) noexcept
				{
					const auto lastNeck = std::exchange(neck, BodyPlacement::ToView(pose.neck - view.eye, view.yaw));
					const auto lastAngles = std::exchange(angles, BodyPlacement::ChestAngles(pose, view.yaw) * Math::kRadToDeg);
					if (deltaTime <= 0.0f) return;
					peakSpeed = std::max(peakSpeed, RigMath::Length(neck - lastNeck) / deltaTime);
					peakTurn = std::max(peakTurn, RigMath::Length(angles - lastAngles) / deltaTime);
				}
			};

			void Add(const BodyPlacement::Pose& rawPose, const BodyPlacement::Pose& drawnPose, const BodyPlacement::Edit& edit,
				const View& view, const RigMath::Vec3& root) noexcept
			{
				const auto  nowNs = Math::NowSteadyNs();
				const float elapsed = static_cast<float>(nowNs - lastSampleNs) * 1e-9f;
				if (elapsed < 0.006f) return;  // A frame can compose more than once.
				lastSampleNs = nowNs;
				const float deltaTime = elapsed < 0.1f ? elapsed : 0.0f;
				raw.Add(rawPose, view, deltaTime);
				drawn.Add(drawnPose, view, deltaTime);
				if (nowNs - lastReportNs < 100'000'000ull) return;
				lastReportNs = nowNs;
				const auto eye = BodyPlacement::ToView(view.eye, view.yaw);
				REX::INFO("[FirstPersonBody] behind={:.3f} right={:.3f} below={:.3f} bodyLift={:.3f} spine=({:.3f}, {:.3f}) "
					"chest=({:.1f}, {:.1f}, {:.1f}) raw=({:.1f}, {:.1f}, {:.1f}) neckPeak={:.2f}/{:.2f} turnPeak={:.0f}/{:.0f} "
					"eye=({:.3f}, {:.3f}, {:.3f}) root=({:.2f}, {:.2f}, {:.2f}) air={}",
					-drawn.neck.y, drawn.neck.x, -drawn.neck.z, edit.body.z, RigMath::LengthXY(edit.spine), edit.spine.z,
					drawn.angles.x, drawn.angles.y, drawn.angles.z, raw.angles.x, raw.angles.y, raw.angles.z,
					drawn.peakSpeed, raw.peakSpeed, drawn.peakTurn, raw.peakTurn,
					eye.x, eye.y, eye.z, root.x, root.y, root.z, g_airborne.load());
				raw.peakSpeed = raw.peakTurn = drawn.peakSpeed = drawn.peakTurn = 0.0f;
			}

			Track         raw{};
			Track         drawn{};
			std::uint64_t lastSampleNs = 0;
			std::uint64_t lastReportNs = 0;
		};
		MotionReport g_motion{};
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
			const std::array<std::pair<std::string_view, std::uint16_t*>, 10> wanted{ {
				{ "COM", &bones.com },
				{ "C_Neck", &bones.neck },
				{ "C_Spine", &bones.spine },
				{ "L_Clavicle", &bones.leftClavicle },
				{ "R_Clavicle", &bones.rightClavicle },
				{ "C_Head", &bones.hidden[0] },
				{ "L_Biceps", &bones.hidden[1] },
				{ "R_Biceps", &bones.hidden[2] },
				{ "Weapon", &bones.hidden[3] },
				{ "WeaponLeft", &bones.hidden[4] },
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
			const RigMath::Vec3 sampled{ eye.x - feet.x, eye.y - feet.y, eye.z - feet.z };
			const auto last = std::exchange(g_sampledEye, sampled);
			g_view = { .eye = g_view.valid ? BodyPlacement::LeadEye(last, sampled) : sampled, .yaw = player->data.angle.z, .valid = true };
		}
		g_inFirstPerson = true;

		const bool hide = !g_driverActive.load();
		if (((root->flags & kAppCulled) != 0) != hide) {
			SetAppCulled(root.get(), hide);
			REX::DEBUG("[FirstPersonBody] {}", hide ? "Hidden, no pose" : "Shown");
		}
	}

	void ReportDriver(bool active, bool airborne) noexcept
	{
		g_airborne = airborne;
		g_driverActive = active;
	}

	ComposeEdits::ComposeEdits(RE::BGSModelNode* model, const float* rootSlot) noexcept
	{
		if (!g_inFirstPerson.load() || !g_driverActive.load() || !model || !model->rig || !model->rig->parents ||
		    !model->rig->local || !model->rig->local->data) {
			return;
		}
		const auto  root = RigMath::ReadNiTransform(rootSlot);
		const auto* rig = model->rig;
		if (!root) return;
		const RigMath::RigIdentity identity{ model, rig, rig->local->data, model->nodes.data(), model->rigBoneCount, model->nodes.size() };

		std::scoped_lock lock{ g_lock };
		if (g_bones.identity != identity) g_bones = Bind(*model, identity);
		if (!g_bones.Complete() || !g_view.valid) return;

		auto* locals = reinterpret_cast<float*>(rig->local->data);
		const auto rootCount = static_cast<std::uint32_t>(model->rootGroupA) + model->rootGroupB;
		const auto world = [&](std::uint16_t bone) {
			return RigMath::ComposeBoneWorld(locals, rig->parents, rig->order, rootCount, model->rigBoneCount, bone, *root);
		};
		const std::uint16_t comParentBone = rig->parents[g_bones.com];
		const auto comParent = comParentBone < model->rigBoneCount ? world(comParentBone) : root;
		const auto com = world(g_bones.com);
		const auto spine = world(g_bones.spine);
		const auto neck = world(g_bones.neck);
		const auto left = world(g_bones.leftClavicle);
		const auto right = world(g_bones.rightClavicle);
		if (!comParent || !com || !spine || !neck || !left || !right) return;

		m_model = model;
		m_locals = locals;
		const auto nowNs = Math::NowSteadyNs();
		const float deltaTime = std::min(static_cast<float>(nowNs - std::exchange(g_lastComposeNs, nowNs)) * 1e-9f, 0.1f);

		// The clavicle joints overlap across the midline, so the left one lies to the right.
		const BodyPlacement::Pose pose{ .spine = spine->pos - root->pos, .neck = neck->pos - root->pos, .right = left->pos - right->pos };
		const auto edit = g_placement.Place(pose, g_view.eye, g_view.yaw, g_airborne.load(), deltaTime);
		for (const auto bone : g_bones.hidden) Set(Slot(m_locals, bone)[15], kHiddenScale);
		Move(g_bones.com, *comParent, edit.body);
		Move(g_bones.spine, *com, edit.spine);
		Turn(g_bones.spine, *com, edit.turn);
#if OSF_LOCOMOTION_DEV_TELEMETRY
		m_root = root->pos;
		m_pose = pose;
		m_edit = edit;
#endif
	}

	void ComposeEdits::Set(float& slot, float value) noexcept
	{
		m_edits[m_editCount++] = { &slot, std::exchange(slot, value) };
	}

	void ComposeEdits::Move(std::uint16_t bone, const RigMath::Transform& parent, const RigMath::Vec3& offset) noexcept
	{
		float* local = Slot(m_locals, bone);
		Set(local[12], local[12] + RigMath::Dot(offset, parent.row0) / parent.scale);
		Set(local[13], local[13] + RigMath::Dot(offset, parent.row1) / parent.scale);
		Set(local[14], local[14] + RigMath::Dot(offset, parent.row2) / parent.scale);
	}

	void ComposeEdits::Turn(std::uint16_t bone, const RigMath::Transform& parent, const std::array<float, 4>& turn) noexcept
	{
		// Rotation rows are the bone's axes in its parent's frame.
		float* local = Slot(m_locals, bone);
		for (float* row = local; row != local + 12; row += 4) {
			const auto turned = RigMath::QuatRotate(turn.data(), RigMath::RotateRowVec(parent, { row[0], row[1], row[2] }));
			Set(row[0], RigMath::Dot(turned, parent.row0));
			Set(row[1], RigMath::Dot(turned, parent.row1));
			Set(row[2], RigMath::Dot(turned, parent.row2));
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
#if OSF_LOCOMOTION_DEV_TELEMETRY
		if (g_view.valid && rig->world && rig->world->data) {
			const auto* world = reinterpret_cast<const float*>(rig->world->data);
			const auto at = [&](std::uint16_t bone) {
				const float* slot = world + static_cast<std::size_t>(bone) * 16u;
				return RigMath::Vec3{ slot[12], slot[13], slot[14] } - m_root;
			};
			g_motion.Add(m_pose, { .spine = at(g_bones.spine), .neck = at(g_bones.neck), .right = at(g_bones.leftClavicle) - at(g_bones.rightClavicle) },
				m_edit, g_view, m_root);
		}
#endif
	}
}
