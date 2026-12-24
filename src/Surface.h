#pragma once

#include <algorithm>
#include <array>
#include <string_view>

namespace OSF::Locomotion
{
	// Shared by the bus, archive reader and offline compiler. Keep keys owned
	// across callbacks and normalize ASCII without locale or heap allocation.
	struct SurfaceKey
	{
		std::array<char, 64> bytes{};

		[[nodiscard]] std::string_view View() const noexcept { return bytes.data(); }

		bool Assign(std::string_view name) noexcept
		{
			if (name.empty() || name.size() >= bytes.size()) return false;
			SurfaceKey key;
			bool separator = false;
			for (std::size_t i = 0; i < name.size(); ++i) {
				char c = name[i];
				if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
				if (c == '.') {
					if (!i || name[i - 1] == '.' || i + 1 == name.size()) return false;
					separator = true;
				} else if (!(c >= 'a' && c <= 'z') && !(c >= '0' && c <= '9') && c != '_' && c != '-') {
					return false;
				}
				key.bytes[i] = c;
			}
			if (!separator) return false;
			*this = key;
			return true;
		}
	};
	static_assert(sizeof(SurfaceKey) == 64);

	struct SurfaceMotion
	{
		float walk = 1, jog = 1, sprint = 1;
		float accel = 1, turn = 1, brake = 1;

		void Merge(const SurfaceMotion& other) noexcept
		{
			walk = std::min(walk, other.walk);
			jog = std::min(jog, other.jog);
			sprint = std::min(sprint, other.sprint);
			accel = std::min(accel, other.accel);
			turn = std::min(turn, other.turn);
			brake = std::max(brake, other.brake);
		}

		// The physical mover and trajectory rollout use the same coefficients.
		template <class Config>
		void ApplyTo(Config& cfg) const noexcept
		{
			cfg.surface = *this;
			if (accel == 1.0f && turn == 1.0f && brake == 1.0f) return;
			cfg.walkAccelMps2 *= accel;
			cfg.maxStartAccelMps2 *= accel;
			cfg.sprintAccelMps2 *= accel;
			cfg.maxExitAccelMps2 *= accel;
			if (cfg.straightLaunch) {
				cfg.straightLaunch->walkAccel *= accel;
				cfg.straightLaunch->jogAccel *= accel;
			}
			cfg.lateralFrictionRate *= turn;
			cfg.sprintLateralFrictionRate *= turn;
			if (cfg.jogCurve) cfg.jogCurve->lateralFrictionRate *= turn;
			cfg.startTurnRateRadS *= turn;
			cfg.jogTurnRateRadS *= turn;
			cfg.sprintTurnRateRadS *= turn;
			cfg.brakeTurnRateRadS *= turn;
			cfg.exitTurnRateRadS *= turn;
			cfg.stopDragRate *= brake;
			cfg.stopLinearDecelMps2 *= brake;
		}
	};
}
