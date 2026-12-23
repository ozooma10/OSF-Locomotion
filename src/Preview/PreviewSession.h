#pragma once

// What the body preview page shows and edits while it is open.

#include "Preview/BodyControls.h"

#include <chrono>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace OSF::Locomotion::Preview
{
	enum class Outfit : std::uint8_t
	{
		kCurrent,
		kClothes,
		kSpacesuit,
		kCount
	};

	class PreviewSession
	{
	public:
		using Clock = std::chrono::steady_clock;

		// The slider rows sit between the two choices and the two buttons.
		static constexpr int kMotionRow = 0;
		static constexpr int kOutfitRow = 1;
		static constexpr int kFirstControlRow = 2;
		static constexpr int kUndoRow = kFirstControlRow + static_cast<int>(kBodyControls.size());
		static constexpr int kResetRow = kUndoRow + 1;
		static constexpr int kRowCount = kResetRow + 1;

		struct Row
		{
			std::string heading;  // starts a section
			std::string label;
			std::string hint;
			std::string text;
			double      fraction = -1.0;  // slider position from 0 to 1, or negative for other rows
			double      origin = 0.0;     // where the default sits on the slider
			bool        choice = false;
			bool        enabled = true;
		};

		explicit PreviewSession(const Config::Preferences& saved);

		void Select(int row) noexcept;

		// Moves a slider or a choice by whole steps. Buttons ignore it.
		void Step(int row, int direction, Clock::time_point now);
		// Drags a slider to a position from 0 to 1.
		void Drag(int row, double fraction, Clock::time_point now);
		void Press(int row, Clock::time_point now);

		// Settings to save, as key and value. A drag waits until it settles unless the page is closing.
		[[nodiscard]] std::vector<std::pair<const char*, double>> TakeUnsaved(Clock::time_point now, bool closing);

		[[nodiscard]] Row Describe(int row) const;
		[[nodiscard]] Motion ShownMotion() const noexcept;
		// The spacesuit stays on while its clearance is adjusted.
		[[nodiscard]] Outfit ShownOutfit() const noexcept;
		[[nodiscard]] Config::FeelProfile Profile() const noexcept { return m_draft.Resolve(); }
		// Changes with every edit or selection that alters the character or the rows.
		[[nodiscard]] unsigned Revision() const noexcept { return m_revision; }

	private:
		[[nodiscard]] static const BodyControl* ControlAt(int row) noexcept;
		void Set(std::size_t index, double value, Clock::time_point now);
		void RestoreAll(const Config::Preferences& source, Clock::time_point now);
		[[nodiscard]] bool Differs(const Config::Preferences& other) const noexcept;

		Config::Preferences   m_opened;
		Config::Preferences   m_defaults;
		Config::Preferences   m_draft;
		std::optional<Motion> m_motion;  // empty follows the selected slider
		Motion                m_followed = Motion::kStand;
		Outfit                m_outfit = Outfit::kCurrent;
		int                   m_selected = kFirstControlRow;
		unsigned              m_unsaved = 0;  // one bit per control
		unsigned              m_revision = 1;
		Clock::time_point     m_edited{};
	};
}
