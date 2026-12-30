#pragma once

#include "Telemetry/BoneTrace.h"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <vector>

namespace OSF::Locomotion::Telemetry
{
	struct CaptureFrames
	{
		std::vector<RigMath::TelemetryRow> rows;
		std::vector<BoneTraceFrame> bones;
	};

	// One slot per accepted player compose, never per replay. The observer
	// serializes access. Only the copied window travels to the file writer.
	class RecentCapture
	{
	public:
		static constexpr std::size_t kCapacity = 1024; // Three seconds at up to 341 Hz.
		static constexpr std::uint64_t kWindowNs = 3'000'000'000ull;

		void Clear() noexcept { m_count = 0; }

		void Push(std::uint64_t nowNs, const RigMath::TelemetryRow& row, const BoneTraceFrame& bones) noexcept
		{
			if (m_count && nowNs <= m_slots[(m_next + kCapacity - 1) % kCapacity].stampNs) return;
			auto& slot = m_slots[m_next];
			slot.stampNs = nowNs;
			slot.row = row;
			slot.bones = bones;
			m_next = (m_next + 1) % kCapacity;
			if (m_count < kCapacity) ++m_count;
		}

		void CopyWindow(std::uint64_t triggerNs, CaptureFrames& out) const
		{
			out.rows.clear();
			out.bones.clear();
			std::uint64_t firstNs = 0;
			std::uint64_t previousNs = 0;
			for (std::size_t i = m_count; i > 0; --i) {
				const auto& slot = m_slots[(m_next + kCapacity - i) % kCapacity];
				if (slot.stampNs > triggerNs) break;
				if (triggerNs - slot.stampNs > kWindowNs) continue;
				if (out.rows.empty()) firstNs = slot.stampNs;
				auto& row = out.rows.emplace_back(slot.row);
				auto& bones = out.bones.emplace_back(slot.bones);
				row.frame = static_cast<std::uint32_t>(out.rows.size() - 1);
				row.timeSec = static_cast<double>(slot.stampNs - firstNs) * 1e-9;
				bones.frameIndex = row.frame;
				bones.timeSec = row.timeSec;
				// Manual recordings can start mid-window and reset their own dt.
				row.dt = row.frame ? static_cast<float>(slot.stampNs - previousNs) * 1e-9f : 0.0f;
				bones.wallDtSec = row.dt;
				previousNs = slot.stampNs;
			}
		}

	private:
		struct Slot
		{
			std::uint64_t stampNs;
			RigMath::TelemetryRow row;
			BoneTraceFrame bones;
		};
		std::vector<Slot> m_slots{ kCapacity };
		std::size_t m_next = 0;
		std::size_t m_count = 0;
	};

	// Rows from after the first frame continue the file.
	inline bool WriteCaptureCsv(const std::filesystem::path& path, const std::vector<RigMath::TelemetryRow>& rows)
	{
		const bool continues = !rows.empty() && rows.front().frame != 0u;
		std::ofstream out(path, std::ios::binary | (continues ? std::ios::app : std::ios::trunc));
		if (!out) return false;
		if (!continues) out << RigMath::kCsvHeader;
		RigMath::CsvRowBuffer buffer;
		for (const auto& row : rows) {
			const auto line = RigMath::FormatCsvRow(row, buffer);
			if (line.empty() || !(out << line)) return false;
		}
		out.close();
		return static_cast<bool>(out);
	}
}
