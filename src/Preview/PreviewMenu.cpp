#include "Preview/PreviewMenu.h"

#include "Animation/ArmClearance.h"
#include "Config/SettingsBridge.h"
#include "Preview/DollPose.h"
#include "Preview/PreviewSession.h"

#include <exception>
#include <numbers>
#include <stdexcept>

#undef near

namespace OSF::Locomotion::Preview::Menu
{
	namespace
	{
		using Clock = std::chrono::steady_clock;
		using GFxValue = RE::Scaleform::GFx::Value;

		// Settings' launcher card names this menu, and its movie shares the name.
		constexpr auto kName = "OSFLocomotionBodyMenu";
		constexpr auto kSettingsMenu = "OSFSettingsMenu";

		// Bits of MenuActor's apparel mask.
		constexpr std::uint32_t kSuitVisible = 1u << 0;
		constexpr std::uint32_t kPackVisible = 1u << 2;

		constexpr unsigned kLoadFrames = 600;
		constexpr unsigned kSettledFrames = 12;
		constexpr unsigned kOutfitFrames = 60;
		constexpr unsigned kPoseFrames = 120;

		enum Function : std::uintptr_t
		{
			kUpdate = 1,
			kSelect,
			kStep,
			kDrag,
			kPress,
			kClose,
		};

		[[nodiscard]] bool HasCharacter()
		{
			const auto* ui = RE::UI::GetSingleton();
			const auto* player = RE::PlayerCharacter::GetSingleton();
			return ui && player && player->parentCell && !ui->IsMenuOpen("MainMenu") && !ui->IsMenuOpen("LoadingMenu");
		}

		void Queue(const char* menu, RE::UI_MESSAGE_TYPE message)
		{
			if (auto* queue = RE::UIMessageQueue::GetSingleton()) queue->AddMessage(menu, message);
		}

		// Follows the window in the movie: 920 by 824 around (1336, 528) on a 1920 by 1080 stage.
		void AimCamera(RE::BSMenu3D::Scene& scene, const RE::NiPoint3& hips, float azimuth, float zoom)
		{
			constexpr float kWindowWidth = 920.0f;
			constexpr float kWindowX = 1336.0f - 960.0f;
			constexpr float kWindowY = 528.0f - 540.0f;
			constexpr float kVisibleWidthM = 2.45f;  // fits a tall character in a sprint

			auto& camera = *scene.camera;
			const auto& view = camera.viewFrustum;
			const float unit = std::min((view.right - view.left) / 1920.0f, (view.top - view.bottom) / 1080.0f);
			if (!(unit > 0.0f)) throw std::runtime_error("the preview camera has no view");
			const float distance = std::clamp(kVisibleWidthM / (kWindowWidth * unit * zoom), 0.45f, 10.0f);

			const RE::NiPoint3 forward{ -std::cos(azimuth), -std::sin(azimuth), 0.0f };
			const RE::NiPoint3 up{ 0.0f, 0.0f, 1.0f };
			const RE::NiPoint3 right{ forward.y, -forward.x, 0.0f };
			// Zooming in rises from the hips to the chest, where most sliders act.
			auto focus = hips;
			focus.z += 0.38f * std::clamp(zoom - 1.0f, 0.0f, 1.0f);

			camera.viewFrustum.near = 0.05f;
			camera.local.rotate[0] = { forward.x, forward.y, forward.z, 0.0f };
			camera.local.rotate[1] = { up.x, up.y, up.z, 0.0f };
			camera.local.rotate[2] = { right.x, right.y, right.z, 0.0f };
			camera.local.translate = focus - (forward + right * (kWindowX * unit) - up * (kWindowY * unit)) * distance;
			camera.local.scale = 1.0f;
			RE::NiUpdateData update{};
			update.camera = &camera;
			update.flags = 1;
			camera.UpdateWorldData(&update);
			camera.Update(&update);
			scene.Refresh();
		}

		class BodyMenu final : public RE::GameMenuBase
		{
		public:
			SF_MENU_NAME(kName);

			BodyMenu()
			{
				menuName = MENU_NAME.data();
				SetFlags(kUsesMenuMode | kPausesGame | kBlocksLowerMenuInput | ShowCursor | kModal);
			}

			~BodyMenu() override { Release(); }

			const char* GetName() const override { return MENU_NAME.data(); }
			const char* GetRootPath() const override { return "root1"; }
			ScaleModeType GetViewScaleMode() override { return ScaleModeType::kShowAll; }

			// The movie imports SettingsPanel, which supplies the event backend this needs.
			bool UseEventDispatcher() override { return true; }

			RE::BSEventNotifyControl ProcessEvent(
				const RE::UpdateSceneRectEvent&, RE::BSTEventSource<RE::UpdateSceneRectEvent>*) override
			{
				return RE::BSEventNotifyControl::kContinue;
			}

			void PostCreate() override
			{
				depthPriority = 0x0B;
				AddInputContext(InputContextID::kBasicMenuNav);
				AddInputContext(InputContextID::kLeftThumbstick);
				AddInputContext(InputContextID::kRightThumbstick);
				AddInputContext(InputContextID::kVirtualController);
			}

			void MapCodeObjectFunctions() override
			{
				RegisterNativeFunction("update", kUpdate);
				RegisterNativeFunction("select", kSelect);
				RegisterNativeFunction("step", kStep);
				RegisterNativeFunction("drag", kDrag);
				RegisterNativeFunction("press", kPress);
				RegisterNativeFunction("close", kClose);
			}

			bool ShouldHandleEvent(const RE::InputEvent* event) override
			{
				if (event && NoteInput(*event)) return false;
				return RE::GameMenuBase::ShouldHandleEvent(event);
			}

			void Call(const RE::Scaleform::GFx::FunctionHandler::Params& params) override
			{
				try {
					Handle(params);
				} catch (const std::exception& error) {
					Fail(error.what());
				}
			}

			// Runs every frame.
			void Unk_0B() override
			{
				if (m_stopped) return;
				try {
					Advance();
				} catch (const std::exception& error) {
					Fail(error.what());
				}
			}

			void OnRemovedFromMenuStack() override
			{
				Release();
				RE::GameMenuBase::OnRemovedFromMenuStack();
			}

		private:
			// The right stick turns and zooms the view instead of reaching the movie.
			bool NoteInput(const RE::InputEvent& event)
			{
				using Device = RE::InputEvent::DeviceType;
				using Type = RE::InputEvent::EventType;
				constexpr float kDeadZone = 0.22f;
				constexpr std::int32_t kRightStick = 0x0C;

				std::scoped_lock lock{ m_lock };
				if (event.eventType == Type::kThumbstick) {
					const auto& stick = static_cast<const RE::ThumbstickEvent&>(event);
					const bool pushed = std::hypot(stick.x, stick.y) > kDeadZone;
					if (pushed) m_gamepad = true;
					if (stick.idCode != kRightStick) return false;
					m_stickX = pushed ? stick.x : 0.0f;
					m_stickY = pushed ? stick.y : 0.0f;
					return true;
				}
				if (event.eventType == Type::kButton) {
					const auto& button = static_cast<const RE::ButtonEvent&>(event);
					if (button.value > 0.15f && button.heldDownSecs <= 0.0f) m_gamepad = event.deviceType == Device::kGamepad;
				} else if (event.eventType == Type::kMouseMove) {
					const auto& mouse = static_cast<const RE::MouseMoveEvent&>(event);
					if (mouse.deltaX || mouse.deltaY) m_gamepad = false;
				}
				if (!m_gamepad) m_stickX = m_stickY = 0.0f;
				return false;
			}

			void Handle(const RE::Scaleform::GFx::FunctionHandler::Params& params)
			{
				const auto number = [&](std::uint32_t index) {
					if (index >= params.argCount) return 0.0;
					const auto& arg = params.args[index];
					const double value = arg.IsNumber() ? arg.GetNumber() :
						arg.IsInt() ? static_cast<double>(arg.GetInt()) :
						arg.IsUInt() ? static_cast<double>(arg.GetUInt()) : 0.0;
					return std::isfinite(value) ? std::clamp(value, -1.0e6, 1.0e6) : 0.0;
				};
				const auto row = static_cast<int>(number(0));

				std::scoped_lock lock{ m_lock };
				switch (reinterpret_cast<std::uintptr_t>(params.userData)) {
				case kUpdate:
					m_orbit = static_cast<float>(number(0));
					m_zoom = static_cast<float>(std::clamp(number(1), 0.5, 2.5));
					Report(params);
					break;
				case kSelect:
					m_session.Select(row);
					break;
				case kStep:
					m_session.Step(row, number(1) < 0.0 ? -1 : 1, Clock::now());
					break;
				case kDrag:
					m_session.Drag(row, number(1), Clock::now());
					break;
				case kPress:
					m_session.Press(row, Clock::now());
					break;
				case kClose:
					if (params.argCount && params.args[0].IsString()) {
						REX::ERROR("[Preview] The page's movie failed: {}", params.args[0].GetString());
					}
					Queue(kName, RE::UI_MESSAGE_TYPE::kHide);
					break;
				}
			}

			void Report(const RE::Scaleform::GFx::FunctionHandler::Params& params)
			{
				if (!params.ret || !params.movie || !params.movie->asMovieRoot) return;
				auto* movie = params.movie->asMovieRoot.get();
				movie->CreateObject(params.ret);
				auto& out = *params.ret;
				out.SetMember("ready", GFxValue(m_ready));
				out.SetMember("failed", GFxValue(m_failed));
				out.SetMember("gamepad", GFxValue(m_gamepad));
				out.SetMember("stickX", GFxValue(static_cast<double>(m_stickX)));
				out.SetMember("stickY", GFxValue(static_cast<double>(m_stickY)));

				const auto feel = m_session.Profile();
				out.SetMember("notice", GFxValue(
					Config::SettingsBridge::NumbersUnsaved() ? "Couldn't save your last change. See the log for details." :
					!feel.enabled || !feel.enableMotionMatching ? "Motion matching is off, so these settings have no effect in play." :
					"Changes save as you make them."));

				if (m_reported == m_session.Revision()) return;
				GFxValue rows;
				movie->CreateArray(&rows);
				for (int i = 0; i < PreviewSession::kRowCount; ++i) {
					const auto row = m_session.Describe(i);
					GFxValue item;
					movie->CreateObject(&item);
					// The strings last only as long as this row, so the movie keeps its own copies.
					const auto text = [&](const char* member, const std::string& value) {
						GFxValue copy;
						movie->CreateString(&copy, value.c_str());
						item.SetMember(member, copy);
					};
					text("heading", row.heading);
					text("label", row.label);
					text("hint", row.hint);
					text("text", row.text);
					item.SetMember("fraction", GFxValue(row.fraction));
					item.SetMember("origin", GFxValue(row.origin));
					item.SetMember("choice", GFxValue(row.choice));
					item.SetMember("enabled", GFxValue(row.enabled));
					rows.PushBack(item);
				}
				out.SetMember("rows", rows);
				m_reported = m_session.Revision();
			}

			void Advance()
			{
				if (!HasCharacter()) throw std::runtime_error("no character to show");
				auto* player = RE::PlayerCharacter::GetSingleton();
				const auto base = player->GetBaseObject();
				const auto* npc = base ? base->As<RE::TESNPC>() : nullptr;
				if (!npc) throw std::runtime_error("the player has no body");

				if (!m_doll) {
					RE::BSMenu3D::SceneDesc scene{};
					scene.name = kName;
					m_doll = RE::MenuPaperDoll::Create(
						RE::BGSDefaultObject::GetMenuContainerPaperDollRenderCell(), nullptr, scene);
					if (!m_doll) throw std::runtime_error("could not create the preview character");
				}
				m_doll->Update();

				float orbit, zoom;
				DollPose::Look look;
				Outfit outfit;
				std::vector<std::pair<const char*, double>> unsaved;
				{
					std::scoped_lock lock{ m_lock };
					orbit = m_orbit;
					zoom = m_zoom;
					look.motion = m_session.ShownMotion();
					look.feel = m_session.Profile();
					outfit = m_session.ShownOutfit();
					unsaved = m_session.TakeUnsaved(Clock::now(), false);
				}
				Config::SettingsBridge::SaveNumbers(unsaved);

				auto* actor = m_doll->menuActor;
				if (actor == static_cast<RE::Actor*>(player)) throw std::runtime_error("expected a separate preview character");
				RE::NiPointer<RE::NiAVObject> root;
				if (actor && m_doll->state >= 2) {
					if (const auto loaded = actor->loadedData.LockRead(); *loaded) root = (*loaded)->data3D;
				}
				auto* hips = root ? root->GetObjectByName("C_Hips") : nullptr;
				auto* scene = m_doll->scene.ptr;
				if (m_doll->state != 3 || !hips || !scene || !scene->camera) {
					if (++m_waited > kLoadFrames) throw std::runtime_error("the preview character did not load");
					// A reopened doll keeps its skeleton, so the engine's own wait for a new one never ends.
					const auto load = actor ? actor->actorState2 & 7u : 0u;
					const bool settled = hips && m_doll->state == 2 && (load == 1 || load == 2);
					m_settled = settled ? m_settled + 1 : 0;
					if (m_settled >= kSettledFrames) m_doll->state = 3;
					return;
				}

				actor->requestedApparelMask = outfit == Outfit::kClothes ? 0u :
					outfit == Outfit::kSpacesuit ? kSuitVisible | kPackVisible : player->ComputeApparelVisibilityMask();
				if (!m_attached) {
					if (actor->visibleApparelMask != actor->requestedApparelMask && ++m_dressing < kOutfitFrames) return;
					// Hold the view still while the hips move.
					m_hips = { hips->world.translate.x, hips->world.translate.y, hips->world.translate.z };
					m_front = std::atan2(-hips->world.rotate[1].y, -hips->world.rotate[1].x);
					PushScene(m_doll->scene);
					m_doll->UpdateClearColor();
					scene->compositeFlag = 1;
					m_attached = true;
				}
				constexpr float kThreeQuarterView = 0.8f;
				AimCamera(*scene, m_hips, m_front + kThreeQuarterView + orbit, zoom);

				look.female = npc->GetSex() == RE::SEX::kFemale;
				look.spacesuit = (actor->visibleApparelMask & kSuitVisible) != 0;
				look.bulk = Animation::ArmClearanceController::BodyBulk(npc->morphWeight.muscular, npc->morphWeight.fat);
				DollPose::Show(static_cast<RE::BSFadeNode*>(root.get())->bgsModelNode.get(), look);
				if (DollPose::Moving()) {
					m_posing = 0;
				} else if (++m_posing > kPoseFrames) {
					throw std::runtime_error("the preview character did not move");
				}
				if (!m_ready && DollPose::Moving()) {
					REX::INFO("[Preview] Showing the player after {} frames", m_waited);
					std::scoped_lock lock{ m_lock };
					m_ready = true;
				}
			}

			void Release()
			{
				m_stopped = true;
				std::vector<std::pair<const char*, double>> unsaved;
				{
					std::scoped_lock lock{ m_lock };
					m_ready = false;
					unsaved = m_session.TakeUnsaved(Clock::now(), true);
				}
				Config::SettingsBridge::SaveNumbers(unsaved);
				DollPose::Stop();
				if (!m_doll) return;
				if (m_attached) ClearScenes();
				m_doll->Destroy();
				m_doll = nullptr;
				m_attached = false;
			}

			// Leaves the page open to say so.
			void Fail(const char* reason) noexcept
			{
				REX::ERROR("[Preview] {} (state {})", reason, m_doll ? static_cast<int>(m_doll->state) : -1);
				Release();
				std::scoped_lock lock{ m_lock };
				m_failed = true;
			}

			// The movie, input and frame callbacks can run on different threads. The lock guards what they share.
			std::mutex     m_lock;
			PreviewSession m_session{ Config::RuntimeConfig::GetSingleton().CurrentPreferences() };
			float          m_orbit = 0.0f;
			float          m_zoom = 1.0f;
			float          m_stickX = 0.0f;
			float          m_stickY = 0.0f;
			unsigned       m_reported = 0;
			bool           m_gamepad = false;
			bool           m_ready = false;
			bool           m_failed = false;

			RE::MenuPaperDoll* m_doll = nullptr;
			RE::NiPoint3       m_hips{};
			float              m_front = 0.0f;
			unsigned           m_waited = 0;
			unsigned           m_settled = 0;
			unsigned           m_dressing = 0;
			unsigned           m_posing = 0;
			bool               m_attached = false;
			std::atomic_bool   m_stopped = false;
		};

		// Opens the page once Settings has closed for it.
		class SettingsWatcher final : public RE::BSTEventSink<RE::MenuOpenCloseEvent>
		{
			RE::BSEventNotifyControl ProcessEvent(
				const RE::MenuOpenCloseEvent& event, RE::BSTEventSource<RE::MenuOpenCloseEvent>*) override
			{
				if (event.menuName == kSettingsMenu) {
					const bool open = !event.opening && HasCharacter();
					if (Config::SettingsBridge::AnswerPreviewButton(open) && open) Queue(kName, RE::UI_MESSAGE_TYPE::kShow);
				}
				return RE::BSEventNotifyControl::kContinue;
			}
		};
	}

	void Register()
	{
		auto* ui = RE::UI::GetSingleton();
		if (!ui || ui->IsMenuRegistered(kName)) return;
		ui->RegisterMenu(kName, +[]() { return RE::Scaleform::Ptr<RE::IMenu>{ new BodyMenu() }; });
		static SettingsWatcher watcher;
		ui->RegisterSink<RE::MenuOpenCloseEvent>(&watcher);
		REX::INFO("[Preview] Body preview page registered");
	}

	bool LeaveSettings()
	{
		const auto* ui = RE::UI::GetSingleton();
		if (!HasCharacter() || !ui->IsMenuRegistered(kName) || !ui->IsMenuOpen(kSettingsMenu)) return false;
		if (ui->IsMenuOpen("PauseMenu")) Queue("PauseMenu", RE::UI_MESSAGE_TYPE::kHide);
		Queue(kSettingsMenu, RE::UI_MESSAGE_TYPE::kHide);
		return true;
	}
}
