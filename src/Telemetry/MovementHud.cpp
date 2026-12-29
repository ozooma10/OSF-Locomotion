#include "Telemetry/MovementOverlay.h"

#if OSF_LOCOMOTION_VISUALS
#include "RE/S/ScaleformGFxASMovieRootBase.h"
#include "State/EngineBindings.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <initializer_list>
#include <string>

namespace OSF::Locomotion::Telemetry::MovementView
{
	namespace
	{
		using Value = RE::Scaleform::GFx::Value;
		using Root = RE::Scaleform::GFx::ASMovieRootBase;
		constexpr char kLayer[] = "OSFLocomotionMovementView";
		constexpr unsigned kTrail = 0x73A5FF;
		constexpr unsigned kPrediction = 0x50EBFF;
		constexpr unsigned kInput = 0xFFDA60;
		constexpr unsigned kVelocity = 0x70FF96;
		constexpr unsigned kAcceleration = 0xFF835D;
		constexpr unsigned kFacing = 0xFFFFFF;
		constexpr unsigned kClip = 0xFA88EF;
		constexpr unsigned kCapsule = kInput;
		constexpr unsigned kRoot = kPrediction;

		// Main::WorldRoot is unbound in this pin. On Steam 1.16.244 the
		// renderer reads this SceneGraph's camera (OSF RE camera.gpu_view,
		// rendering.doorway_portals). PlayerCamera can use the viewmodel lens.
		RE::NiCamera* WorldCamera()
		{
			static const auto* graph = []() -> RE::SceneGraph* const* {
				constexpr REL::ID kWorldScene{ 936470 };
				if (!State::OptionalBinding::Rva(kWorldScene)) return nullptr;
				return REL::Relocation<RE::SceneGraph**>{ kWorldScene }.get();
			}();
			return graph && *graph ? (*graph)->camera.get() : nullptr;
		}

		double Number(const Value& object, const char* name)
		{
			Value v;
			if (!object.GetMember(name, &v)) return 0;
			if (v.IsInt()) return v.GetInt();
			if (v.IsUInt()) return v.GetUInt();
			return v.IsNumber() ? v.GetNumber() : 0;
		}

		struct Rect
		{
			double x, y, width, height;
		};

		Rect Viewport(Root& root, const Value& stage)
		{
			Value extensions, rect;
			if (root.GetVariable(&extensions, "scaleform.gfx.Extensions") && extensions.IsObject() &&
				extensions.GetMember("visibleRect", &rect) && rect.IsObject()) {
				const Rect bounds{ Number(rect, "x"), Number(rect, "y"), Number(rect, "width"), Number(rect, "height") };
				if (bounds.width > 0 && bounds.height > 0) return bounds;
			}
			return { 0, 0, Number(stage, "stageWidth"), Number(stage, "stageHeight") };
		}

		bool Call(Value& target, const char* name, std::initializer_list<Value> args)
		{
			return target.Invoke(name, nullptr, args.begin(), args.size());
		}

		bool CreateLayer(Root& root, Value& stage, Value& layer)
		{
			Value text;
			root.CreateObject(&layer, "flash.display.Sprite");
			root.CreateObject(&text, "flash.text.TextField");
			return layer.IsObject() && text.IsObject() && layer.SetMember("name", kLayer) &&
				layer.SetMember("mouseEnabled", false) && layer.SetMember("mouseChildren", false) &&
				text.SetMember("embedFonts", true) && text.SetMember("selectable", false) &&
				text.SetMember("multiline", true) && text.SetMember("width", 436) && text.SetMember("height", 166) &&
				Call(layer, "addChild", { text }) && Call(stage, "addChild", { layer });
		}

		// All geometry lives in authored HUD units. Project the frozen world
		// points again each frame so the camera can orbit the same snapshot.
		class Canvas
		{
		public:
			Canvas(Value& graphics, RE::NiCamera& camera, Rect viewport) :
				m_graphics(graphics), m_camera(camera), m_viewport(viewport)
			{}

			void Pen(unsigned color, double width = 3, double alpha = 1)
			{
				Call(m_graphics, "lineStyle", { width, color, alpha });
			}

			void Line(Vec3 a, Vec3 b)
			{
				const auto from = Project(a);
				const auto to = Project(b);
				if (!from || !to) return;
				Call(m_graphics, "moveTo", { from->x, from->y });
				Call(m_graphics, "lineTo", { to->x, to->y });
			}

			void Ring(Vec3 p, double radius)
			{
				if (const auto center = Project(p))
					Call(m_graphics, "drawCircle", { center->x, center->y, radius });
			}

			void Arrow(Vec3 origin, Vec3 vector, unsigned color, double width = 4)
			{
				const float length = RigMath::LengthXY(vector);
				if (length < 0.025f) return;
				const auto tip = origin + vector;
				const auto back = vector * std::min(0.40f, 0.16f / length);
				const Vec3 wing{ -back.y * 0.52f, back.x * 0.52f };
				Pen(color, width);
				Line(origin, tip);
				Line(tip - back + wing, tip);
				Line(tip - back - wing, tip);
			}

			void Trajectory(Vec3 origin, const Path& path, unsigned color, double width)
			{
				auto previous = origin;
				for (const auto& point : path) {
					const auto next = origin + point.offset;
					Pen(color, width, 0.9);
					Line(previous, next);
					Ring(next, 4);
					Arrow(next, point.facing * 0.24f, color, 2);
					previous = next;
				}
			}

			// Capsule forward is always up. Keep a fixed translation scale as
			// the spring limit contracts, so settling never looks like motion.
			void RootDial(const RootOffset& root, double x, double y, double scale)
			{
				const double radius = 70 * scale;
				const double units = 58 * scale / std::max({ 0.22f, root.limitM, RigMath::LengthXY(root.local) });
				const double dx = root.local.x * units;
				const double dy = -root.local.y * units;
				Pen(0x526781, 1.5 * scale);
				Call(m_graphics, "drawCircle", { x, y, radius });
				Call(m_graphics, "moveTo", { x - radius, y });
				Call(m_graphics, "lineTo", { x + radius, y });
				Call(m_graphics, "moveTo", { x, y });
				Call(m_graphics, "lineTo", { x, y + radius });
				if (root.limitM > 0) {
					Pen(kTrail, 2 * scale);
					Call(m_graphics, "drawCircle", { x, y, root.limitM * units });
				}
				// Leave the 3 cm combat limit (about 8 HUD units) visible.
				Pen(kCapsule, 2 * scale);
				Call(m_graphics, "moveTo", { x, y });
				Call(m_graphics, "lineTo", { x, y - radius - 6 * scale });
				Call(m_graphics, "drawCircle", { x, y, 5 * scale });

				// The arc measures rotation alone. The dot shows the translation.
				Pen(kRoot, 4 * scale);
				Call(m_graphics, "moveTo", { x, y - radius });
				const int steps = static_cast<int>(std::ceil(std::abs(root.yawCw) / (6 * Math::kDegToRad)));
				for (int i = 1; i <= steps; ++i) {
					const double angle = static_cast<double>(root.yawCw) * i / steps;
					Call(m_graphics, "lineTo", { x + radius * std::sin(angle), y - radius * std::cos(angle) });
				}
				Call(m_graphics, "drawCircle", { x + radius * std::sin(root.yawCw), y - radius * std::cos(root.yawCw), 3 * scale });
				Pen(kFacing, 2 * scale);
				Call(m_graphics, "moveTo", { x, y });
				Call(m_graphics, "lineTo", { x + dx, y + dy });
				Call(m_graphics, "lineStyle", {});
				Call(m_graphics, "beginFill", { kRoot });
				Call(m_graphics, "drawCircle", { x + dx, y + dy, 3.5 * scale });
				Call(m_graphics, "endFill", {});
			}

		private:
			struct XY { double x, y; };

			std::optional<XY> Project(Vec3 p) const
			{
				if (!p.IsFinite()) return {};
				const auto ndc = m_camera.WorldToScreenNormalized({ p.x, p.y, p.z });
				// Cull points behind the camera and bound geometry near the lens.
				if (!(ndc.z > 0 && ndc.x >= -0.5f && ndc.x <= 1.5f && ndc.y >= -0.5f && ndc.y <= 1.5f)) return {};
				return XY{ m_viewport.x + ndc.x * m_viewport.width, m_viewport.y + ndc.y * m_viewport.height };
			}

			Value& m_graphics;
			RE::NiCamera& m_camera;
			Rect m_viewport;
		};

		void DrawWorld(Canvas& canvas, Mode mode, const Snapshot& snapshot)
		{
			const auto& f = snapshot.frame;
			const Vec3 origin = f.player.position + Vec3{ 0, 0, 0.06f };
			if (mode == Mode::kOffsetRoot) {
				if (!f.root) return;
				const Vec3 shifted = origin + f.root->world;
				const Vec3 lift{ 0, 0, 0.45f };
				canvas.Pen(kFacing, 3);
				canvas.Line(origin, shifted);
				canvas.Pen(kCapsule, 3);
				canvas.Ring(origin, 10);
				canvas.Line(origin, origin + lift);
				canvas.Arrow(origin + lift, WorldVector(0, 1.05f, f.heading), kCapsule, 6);
				canvas.Pen(kRoot, 2);
				canvas.Ring(shifted, 5);
				canvas.Line(shifted, shifted + lift);
				canvas.Arrow(shifted + lift, WorldVector(0, 0.8f, f.visualHeading), kRoot, 3);
				return;
			}
			if (mode == Mode::kMovement) {
				canvas.Pen(kTrail, 3, 0.85);
				auto last = origin;
				for (const auto& point : snapshot.trail.Points()) {
					const auto next = point.position + Vec3{ 0, 0, 0.06f };
					if (RigMath::Length(next - last) < 0.015f) continue;
					canvas.Line(last, next);
					last = next;
				}
			} else if (f.clip) {
				canvas.Trajectory(origin, *f.clip, kClip, 6);
			}
			if (f.prediction) canvas.Trajectory(origin, *f.prediction, kPrediction, 3);
			if (mode == Mode::kMovement) {
				if (f.stopDistance > 0.01f && RigMath::LengthXY(f.player.velocity) > 0.01f) {
					canvas.Pen(kAcceleration, 4);
					canvas.Ring(origin + RigMath::Normalize(f.player.velocity) * f.stopDistance, 11);
				}
				const auto acceleration = snapshot.trail.Acceleration();
				canvas.Arrow(origin + Vec3{ 0, 0, 0.25f }, f.player.velocity * 0.30f, kVelocity);
				canvas.Arrow(origin + Vec3{ 0, 0, 0.50f }, acceleration *
					(1.2f / std::max(15.0f, RigMath::LengthXY(acceleration))), kAcceleration);
				canvas.Arrow(origin + Vec3{ 0, 0, 0.75f }, f.input * 1.25f, kInput);
			} else {
				canvas.Arrow(origin + Vec3{ 0, 0, 0.55f }, WorldVector(0, 0.9f, f.heading), kInput);
				for (const auto& leg : f.legs) {
					if (!leg) continue;
					canvas.Pen(kFacing, 2, 0.8);
					canvas.Line(leg->hip, leg->knee);
					canvas.Line(leg->knee, leg->ankle);
					canvas.Ring(leg->ankle, 4);
					if (leg->pin) {
						canvas.Pen(kVelocity, 3);
						canvas.Ring(*leg->pin, 10);
						canvas.Line(*leg->pin, leg->ankle);
					}
				}
			}
			canvas.Arrow(origin + Vec3{ 0, 0, 1.04f }, WorldVector(0, 0.8f, f.visualHeading), kFacing);
		}

		constexpr const char* kGaits[]{ "Idle", "Walk", "Run", "Sprint", "Crouch" };

		std::string PlayingLegend(const Frame& f, std::string_view font, std::string_view frozen)
		{
#if OSF_LOCOMOTION_DEV_TELEMETRY
			const auto set = Animation::LocomotionDriver::GetSingleton().CurrentCompareSet();
			const bool vanilla = set == Animation::CompareSet::kVanilla;
			constexpr const char* colors[]{ "#70FF96", "#FFDA60", "#FA88EF" };
			const auto index = static_cast<std::size_t>(set);
			const auto title = std::format("<font size='26' color='{}'>{}</font>   {} of 3, F7 for next",
				colors[index], Animation::ToString(set), index + 1);
#else
			constexpr bool vanilla = false;
			constexpr std::string_view title = "PLAYING";
#endif
			const std::string_view provider{ f.provider.data() };
			auto html = std::format("{}{}{}<br><font size='17'>{:.45}<br><font color='#B8C9DD'>", font, title, frozen, PlayingNow(f, vanilla));
			if (f.hasClip) html += std::format("{}, {}", kGaits[f.gait], provider.starts_with("base") ? "built-in clip" : provider);
			return html + "</font></font></font>";
		}

		std::string Legend(Mode mode, const Snapshot& snapshot)
		{
			const auto& f = snapshot.frame;
			constexpr auto font = "<font face='Consolas' size='20' color='#EDF3FF'>";
			const auto* frozen = snapshot.frozen ? "   FROZEN" : "";
			if (mode == Mode::kPlaying) return PlayingLegend(f, font, frozen);
			if (mode == Mode::kOffsetRoot) {
				auto html = std::format("{}OFFSET ROOT{}<br>", font, frozen);
				if (!f.root) {
					return html + std::format("No active root offset<br>{:.36}</font>", f.animation.data());
				}
				const auto& root = *f.root;
				html += std::format(
					"<font color='#FFDA60'>Capsule</font>    <font color='#50EBFF'>Root</font><br>"
					"Yaw     {:+.1f} deg<br>"
					"Shift   {:.1f} / <font color='#73A5FF'>{:.1f}</font> cm<br>"
					"R {:+.1f}   F {:+.1f} cm<br>"
					"<font size='17' color='#B8C9DD'>{:.27}</font></font>",
					root.yawCw * Math::kRadToDeg, RigMath::LengthXY(root.world) * 100, root.limitM * 100,
					root.local.x * 100, root.local.y * 100, f.animation.data());
				return html;
			}
			constexpr const char* air[]{ "Ground", "Jump", "Step off", "Falling", "Pre-land", "Landing" };
			const auto* state = f.blocked ? "Wall" : f.air ? air[f.air] : f.reversal ? "Reversal" :
				f.stopDistance > 0.01f ? "Braking" : f.strafe ? "Strafe" : "Ground";
			const bool movement = mode == Mode::kMovement;
			// fonts_en.swf exports $DebugTextFont. HTML uses the actual family.
			auto html = std::format(
				"{}<font color='#50EBFF'>{}</font>   {}   {}{}<br>"
				"{:.2f} m/s   Z {:+.2f} m/s   {:.1f} m/s^2<br>",
				font, movement ? "MOVEMENT" : "MATCHING", kGaits[f.gait], state, frozen,
				RigMath::LengthXY(f.player.velocity), f.verticalSpeed, RigMath::LengthXY(snapshot.trail.Acceleration()));
			if (movement) {
				html += "<font color='#FFDA60'>Input</font>    <font color='#70FF96'>Velocity</font>    "
					"<font color='#FF835D'>Accel</font>    Facing<br>"
					"<font color='#73A5FF'>Past 2 s</font>    ";
				html += f.prediction ? "<font color='#50EBFF'>Forecast 1 s</font><br>" : "No ground forecast<br>";
				if (f.stopDistance > 0.01f) {
					html += std::format("<font color='#FF835D'>Stop</font>    {:.2f} m    {:.2f} s", f.stopDistance, f.stopTime);
				} else {
					html += std::format("Input {:.0f}%    Body yaw {:+.0f} deg", 100 * RigMath::LengthXY(f.input),
						Math::WrapPi(f.visualHeading - f.heading) * Math::kRadToDeg);
				}
			} else {
				html += f.prediction ? "<font color='#50EBFF'>Query</font>    <font color='#FA88EF'>Clip</font>    " :
					"No forecast    ";
				html += "<font color='#FFDA60'>Capsule</font>    Facing<br>";
				const auto pin = [](const std::optional<Leg>& leg) {
					return !leg ? "-" : leg->pin ? "locked" : "free";
				};
				html += std::format("<font color='#70FF96'>L {}    R {}</font><br>", pin(f.legs[0]), pin(f.legs[1]));
				html += f.hasClip ? std::format("Frame {:.1f}    {:.2f}x", f.localFrame, f.playRate) : "No active match";
			}
			html += std::format("<br><font size='17' color='#B8C9DD'>{:.45}</font></font>", f.animation.data());
			return html;
		}
	}

	bool DrawHud(Mode mode, const Snapshot* snapshot)
	{
		const RE::BSFixedString hudName{ "HUDMenu" };
		auto* ui = RE::UI::GetSingleton();
		if (!ui || !ui->IsMenuOpen(hudName)) return true;
		const auto menu = ui->GetMenu(hudName);
		// IsMenuOpen includes pending loads. The worker publishes uiMovie before
		// setup finishes, so wait for HUDMenu to join the active menu stack.
		if (!menu || (menu->flags & RE::IMenu::kAdvancesMovie) == 0) return true;
		if (!menu->uiMovie || !menu->uiMovie->asMovieRoot) return true;
		auto& root = *menu->uiMovie->asMovieRoot;
		Value display, stage;
		if (menu->menuObj.IsDisplayObject()) display = menu->menuObj;
		else if (!root.GetVariable(&display, "root1") || !display.IsObject()) return true;
		if (!display.GetMember("stage", &stage) || !stage.IsObject()) return true;

		Value layer;
		const Value name{ kLayer };
		if (!stage.Invoke("getChildByName", &layer, &name, 1)) return false;
		if (!snapshot) return !layer.IsObject() || Call(stage, "removeChild", { layer });

		const auto bounds = Viewport(root, stage);
		const bool playing = mode == Mode::kPlaying;  // Text alone, so nothing to project.
		auto* camera = playing ? nullptr : WorldCamera();
		const bool ready = camera || playing;
		if (!ready || !(bounds.width > 0 && bounds.height > 0)) {
			if (layer.IsObject()) layer.SetMember("visible", false);
			return ready;
		}
		if (!layer.IsObject() && !CreateLayer(root, stage, layer)) return false;
		Value graphics, text;
		const Value index{ 0 };
		if (!layer.GetMember("graphics", &graphics) || !graphics.IsObject() ||
			!layer.Invoke("getChildAt", &text, &index, 1) || !text.IsObject() || !graphics.Invoke("clear")) return false;

		const double scale = bounds.height / 1080.0;
		const double x = bounds.x + 36 * scale;
		const double y = bounds.y + 66 * scale;
		layer.SetMember("visible", true);
		std::optional<Canvas> canvas;
		if (camera) DrawWorld(canvas.emplace(graphics, *camera, bounds), mode, *snapshot);
		graphics.Invoke("lineStyle");
		Call(graphics, "beginFill", { 0x071423, 0.86 });
		Call(graphics, "drawRect", { x, y, 468 * scale, (playing ? 104 : 180) * scale });
		graphics.Invoke("endFill");
		if (canvas && mode == Mode::kOffsetRoot && snapshot->frame.root)
			canvas->RootDial(*snapshot->frame.root, x + 378 * scale, y + 90 * scale, scale);
		text.SetMember("x", x + 16 * scale);
		text.SetMember("y", y + 10 * scale);
		text.SetMember("scaleX", scale);
		text.SetMember("scaleY", scale);
		const auto html = Legend(mode, *snapshot);
		return text.SetMember("htmlText", html.c_str());
	}
}
#endif
