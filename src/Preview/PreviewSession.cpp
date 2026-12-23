#include "Preview/PreviewSession.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <string_view>

namespace OSF::Locomotion::Preview
{
	namespace
	{
		using namespace std::chrono_literals;

		constexpr auto kSettle = 350ms;

		constexpr std::array<std::string_view, static_cast<std::size_t>(Motion::kCount)> kMotionNames{
			"Standing", "Looking around", "Walking", "Jogging", "Sprinting", "Turning", "Changing speed", "Hills"
		};
		constexpr std::array<std::string_view, static_cast<std::size_t>(Outfit::kCount)> kOutfitNames{
			"Current", "Clothes", "Spacesuit"
		};

		[[nodiscard]] int Wrap(int value, int count) noexcept
		{
			return ((value % count) + count) % count;
		}
	}

	PreviewSession::PreviewSession(const Config::Preferences& saved) :
		m_opened(saved), m_defaults(saved), m_draft(saved)
	{
		for (const auto& control : kBodyControls) control.Set(m_defaults, static_cast<float>(control.initial));
	}

	const BodyControl* PreviewSession::ControlAt(int row) noexcept
	{
		return row >= kFirstControlRow && row < kUndoRow ? &kBodyControls[static_cast<std::size_t>(row - kFirstControlRow)] : nullptr;
	}

	void PreviewSession::Select(int row) noexcept
	{
		if (row < 0 || row >= kRowCount || row == m_selected) return;
		m_selected = row;
		if (const auto* control = ControlAt(row)) m_followed = control->motion;
		++m_revision;
	}

	void PreviewSession::Set(std::size_t index, double value, Clock::time_point now)
	{
		const auto& control = kBodyControls[index];
		const double snapped = std::clamp(control.min + std::round((value - control.min) / control.step) * control.step,
			control.min, control.max);
		if (control.Get(m_draft) == static_cast<float>(snapped)) return;
		control.Set(m_draft, static_cast<float>(snapped));
		m_unsaved |= 1u << index;
		m_edited = now;
		++m_revision;
	}

	void PreviewSession::Step(int row, int direction, Clock::time_point now)
	{
		if (row == kMotionRow) {
			// The first choice follows the selected slider.
			constexpr int kChoices = static_cast<int>(Motion::kCount) + 1;
			const int next = Wrap((m_motion ? static_cast<int>(*m_motion) + 1 : 0) + direction, kChoices);
			m_motion = next ? std::optional{ static_cast<Motion>(next - 1) } : std::nullopt;
			++m_revision;
		} else if (row == kOutfitRow) {
			m_outfit = static_cast<Outfit>(Wrap(static_cast<int>(m_outfit) + direction, static_cast<int>(Outfit::kCount)));
			++m_revision;
		} else if (const auto* control = ControlAt(row)) {
			Set(static_cast<std::size_t>(row - kFirstControlRow), control->Get(m_draft) + direction * control->step, now);
		}
	}

	void PreviewSession::Drag(int row, double fraction, Clock::time_point now)
	{
		const auto* control = ControlAt(row);
		if (!control || !std::isfinite(fraction)) return;
		Set(static_cast<std::size_t>(row - kFirstControlRow),
			control->min + std::clamp(fraction, 0.0, 1.0) * (control->max - control->min), now);
	}

	void PreviewSession::Press(int row, Clock::time_point now)
	{
		if (row == kUndoRow) RestoreAll(m_opened, now);
		else if (row == kResetRow) RestoreAll(m_defaults, now);
		else if (row == kMotionRow || row == kOutfitRow) Step(row, 1, now);
	}

	void PreviewSession::RestoreAll(const Config::Preferences& source, Clock::time_point now)
	{
		for (std::size_t i = 0; i < kBodyControls.size(); ++i) {
			const float value = kBodyControls[i].Get(source);
			if (kBodyControls[i].Get(m_draft) == value) continue;
			// A value from the INI can sit between the slider's steps. Put back exactly what was there.
			kBodyControls[i].Set(m_draft, value);
			m_unsaved |= 1u << i;
			m_edited = now;
			++m_revision;
		}
	}

	bool PreviewSession::Differs(const Config::Preferences& other) const noexcept
	{
		return std::ranges::any_of(kBodyControls, [&](const auto& control) { return control.Get(m_draft) != control.Get(other); });
	}

	std::vector<std::pair<const char*, double>> PreviewSession::TakeUnsaved(Clock::time_point now, bool closing)
	{
		std::vector<std::pair<const char*, double>> values;
		if (!m_unsaved || (!closing && now - m_edited < kSettle)) return values;
		for (std::size_t i = 0; i < kBodyControls.size(); ++i) {
			if (m_unsaved & (1u << i)) values.emplace_back(kBodyControls[i].key, kBodyControls[i].Get(m_draft));
		}
		m_unsaved = 0;
		return values;
	}

	Motion PreviewSession::ShownMotion() const noexcept
	{
		return m_motion.value_or(m_followed);
	}

	Outfit PreviewSession::ShownOutfit() const noexcept
	{
		const auto* control = ControlAt(m_selected);
		return control && control->percentField == &Config::BodyPercentages::suitClearance ? Outfit::kSpacesuit : m_outfit;
	}

	PreviewSession::Row PreviewSession::Describe(int row) const
	{
		if (row == kMotionRow) {
			const auto name = kMotionNames[static_cast<std::size_t>(ShownMotion())];
			return { .label = "Motion", .hint = "Auto picks the motion that shows the selected slider best.",
				.text = m_motion ? std::string(name) : std::format("Auto: {}", name), .choice = true };
		}
		if (row == kOutfitRow) {
			return { .label = "Outfit", .hint = "Changes the preview only.",
				.text = std::string(kOutfitNames[static_cast<std::size_t>(ShownOutfit())]), .choice = true };
		}
		if (row == kUndoRow) {
			return { .label = "Undo changes", .hint = "Go back to the values you had when you opened this page.",
				.enabled = Differs(m_opened) };
		}
		if (row == kResetRow) {
			return { .label = "Reset to defaults", .hint = "Set every slider on this page to its default.",
				.enabled = Differs(m_defaults) };
		}
		const auto* control = ControlAt(row);
		if (!control) return {};
		const float value = control->Get(m_draft);
		const double range = control->max - control->min;
		const auto sign = value > 0.0f ? "+" : "";
		const bool standing = ShownMotion() == Motion::kStand || ShownMotion() == Motion::kLookAround;
		const bool faded = standing && control->FadesInVanillaIdle() &&
			m_draft.options.standingIdle == Config::StandingIdle::kVanilla;
		return {
			.heading = control->percentField == &Config::BodyPercentages::turnLean ? "Movement" :
				row == kFirstControlRow ? "Arms" : "",
			.label = control->label,
			.hint = faded ? std::string(control->hint) + " Fades out while you stand in Starfield's own idle." : control->hint,
			.text = control->percentField ? std::format("{:g}%", value) : std::format("{}{:g}\u00B0", sign, value),
			.fraction = std::clamp((value - control->min) / range, 0.0, 1.0),
			.origin = (control->initial - control->min) / range,
		};
	}
}
