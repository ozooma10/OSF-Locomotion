#pragma once

#include "Animation/OffsetRootBone.h"
#include "Matching/TrajectoryPredictor.h"
#include "Telemetry/RigMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace OSF::Locomotion::Telemetry::MovementView
{
	using RigMath::Vec3;

	[[nodiscard]] inline Vec3 WorldVector(float right, float forward, float heading) noexcept
	{
		const float c = std::cos(heading);
		const float s = std::sin(heading);
		return { right * c + forward * s, forward * c - right * s, 0.0f };
	}

	struct Point
	{
		Vec3 offset;
		Vec3 facing;
	};
	using Path = std::array<Point, Matching::kMmdbTrajSamples - 1>;

	// Both the query and authored clip store local displacements at the
	// same four future times. Index zero is history, drawn from live poses.
	[[nodiscard]] inline Path WorldPath(const auto& features, Matching::TrajectoryPredictor::QuerySpace space) noexcept
	{
		Path path{};
		if (!std::isfinite(space.mocapScale) || space.mocapScale <= 0.0f) return path;
		for (std::size_t i = 1; i < Matching::kMmdbTrajSamples; ++i) {
			const auto& pos = features.trajPosXY[i];
			const auto& dir = features.trajDirXY[i];
			path[i - 1] = {
				WorldVector(pos[0], pos[1], space.headingRad) * (1.0f / space.mocapScale),
				WorldVector(dir[0], dir[1], space.headingRad)
			};
		}
		return path;
	}

	// Searches are throttled. Reuse the current predictor on a copy even
	// between searches, without advancing the mover or changing selection.
	[[nodiscard]] inline Path Predict(const Matching::TrajectoryPredictor& predictor, Matching::QueryFeatures query) noexcept
	{
		if (query.strafeMode) predictor.PredictFutureStrafe(query);
		else predictor.PredictFuture(query);
		return WorldPath(query, predictor.SpaceFor(query));
	}

	struct Sample
	{
		double time = 0;
		Vec3 position;
		Vec3 velocity;
	};

	class Trail
	{
	public:
		void Push(Sample sample) noexcept
		{
			if (!sample.position.IsFinite() || !sample.velocity.IsFinite() || !std::isfinite(sample.time)) {
				m_count = 0;
				return;
			}
			if (m_count && (sample.time < m_latest.time || sample.time - m_latest.time > 0.25 ||
				RigMath::Length(sample.position - m_latest.position) > 2.5f)) m_count = 0;

			m_latest = sample;
			while (m_count && sample.time - m_points[m_count - 1].time > 2.0) --m_count;
			if (m_count && sample.time - m_points[0].time < 1.0 / 30) return;
			m_count = std::min(m_points.size(), m_count + 1);
			std::move_backward(m_points.begin(), m_points.begin() + m_count - 1, m_points.begin() + m_count);
			m_points[0] = sample;
		}

		[[nodiscard]] std::span<const Sample> Points() const noexcept { return { m_points.data(), m_count }; }

		[[nodiscard]] Vec3 Acceleration() const noexcept
		{
			for (const auto& point : Points()) {
				const double dt = m_latest.time - point.time;
				if (dt >= 0.08) return (m_latest.velocity - point.velocity) * static_cast<float>(1.0 / dt);
			}
			return {};
		}

	private:
		Sample m_latest{};
		std::array<Sample, 61> m_points{};
		std::size_t m_count = 0;
	};

	enum class Mode { kOff, kPlaying, kMovement, kMatching, kOffsetRoot };

	struct RootOffset
	{
		Vec3 world;
		Vec3 local;
		float yawCw;
		float limitM;
	};

	// Sample after the combat pelvis clamp and translation spring. The offset
	// is already in world axes, independent of the clip's authored COM sway.
	[[nodiscard]] inline std::optional<RootOffset> ReadRootOffset(
		const Animation::OffsetRootBoneController& root, float heading) noexcept
	{
		const Vec3 world{ root.WorldPosOffsetX(), root.WorldPosOffsetY() };
		const float yaw = root.VisualYawOffsetCw();
		const float limit = root.ActivePosLimitM();
		if (!world.IsFinite() || !std::isfinite(heading) || !std::isfinite(yaw) || !std::isfinite(limit)) return {};
		Vec3 local{};
		Math::WorldDeltaToActorLocal(world.x, world.y, heading, local.x, local.y);
		return RootOffset{ world, local, yaw, limit };
	}

	struct Leg
	{
		Vec3 hip, knee, ankle;
		std::optional<Vec3> pin;
	};

	struct Frame
	{
		Sample player;
		Vec3 input;
		float heading = 0;
		float visualHeading = 0;
		float stopDistance = -1;
		float stopTime = -1;
		float localFrame = 0;
		float playRate = 1;
		float verticalSpeed = 0;
		bool strafe = false;
		bool reversal = false;
		bool blocked = false;
		bool hasClip = false;
		std::uint8_t gait = 0;
		std::uint8_t air = 0;
		std::array<char, 64> animation{};  // The clip, or why there is none.
		std::array<char, 40> provider{};   // The pack that the clip comes from.
		std::optional<RootOffset> root;
		std::optional<Path> prediction;
		std::optional<Path> clip;
		std::array<std::optional<Leg>, 2> legs;
	};

	// Names what moves the body on screen. A frame without any animation was never composed.
	[[nodiscard]] inline std::string PlayingNow(const Frame& frame, bool vanilla)
	{
		const std::string_view animation{ frame.animation.data() };
		if (frame.hasClip) return std::string(animation);
		if (vanilla) return "Starfield's own animations";
		if (animation == "disabled(F6)") return "OSF Locomotion is OFF. Press F6";
		if (animation.empty()) return "Your body is not on screen";
		return "Starfield's own: " + std::string(animation);
	}

	struct Snapshot
	{
		Frame frame;
		Trail trail;
		bool frozen = false;

		void Publish(const Frame& next) noexcept
		{
			if (frozen) return;
			frame = next;
			trail.Push(next.player);
		}

		[[nodiscard]] bool Visible(double now) const noexcept
		{
			return !trail.Points().empty() && (frozen || now - frame.player.time < 0.25);
		}

		void ToggleFreeze(double now) noexcept
		{
			if (frozen) *this = {};
			else frozen = Visible(now);
		}
	};
}
