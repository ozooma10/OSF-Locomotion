#include "Telemetry/MovementOverlay.h"

#if OSF_LOCOMOTION_VISUALS
#include "Animation/LocomotionDriverInternal.h"
#include "Math/LocomotionMath.h"
#include "State/InterOp.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <exception>
#include <mutex>
#include <string_view>

namespace OSF::Locomotion::Telemetry::MovementView
{
	namespace
	{
		// Only the input callback touches mode and HUD state. Compose never
		// waits for Scaleform and no engine-backed values leave the driver.
		Mode g_mode{};
		bool g_attached = false;
		bool g_reported = false;
		std::atomic_bool g_enabled{};
		std::mutex g_lock;
		Snapshot g_latest;

		double NowSec() noexcept { return static_cast<double>(Math::NowSteadyNs()) * 1e-9; }

		Leg SampleLeg(const Animation::LocomotionDriver::Impl& driver, const RigMath::Transform& root,
			const Animation::LegChainIndices& chain, std::size_t index) noexcept
		{
			const auto fk = Animation::ComputeLegFk(driver.displayedPose, chain);
			Leg leg{
				.hip = RigMath::TransformPoint(root, fk.thighPos),
				.knee = RigMath::TransformPoint(root, fk.calfPos),
				.ankle = RigMath::TransformPoint(root, fk.footPos)
			};
			Vec3 pin{};
			if (driver.footLock.TryGetLockedFootWorldXY(index, pin.x, pin.y)) {
				pin.z = leg.ankle.z;
				leg.pin = pin;
			}
			return leg;
		}

		void Label(Frame& frame, std::string_view text) noexcept
		{
			// Pack names are user data. Keep them out of the HUD's HTML markup.
			const auto size = std::min(text.size(), frame.animation.size() - 1);
			for (std::size_t i = 0; i < size; ++i) {
				const char c = text[i];
				frame.animation[i] = c >= ' ' && c < 127 && c != '<' && c != '>' && c != '&' ? c : '_';
			}
		}
	}

	void Capture(const Animation::LocomotionDriver::Impl& driver, const Animation::FrameContext& raw,
		const Animation::DriverStatus& status, const Matching::QueryFeatures& query,
		const Matching::ClipEntry* clip, const char* yieldReason) noexcept
	{
		if (!g_enabled.load()) return;
		Frame frame{
			.player = { raw.nowSec, raw.capsulePos, { status.smoothedVelX, status.smoothedVelY } },
			.input = WorldVector(raw.input.moveX, raw.input.moveY, raw.cameraYawRad),
			.heading = raw.headingRad,
			.visualHeading = status.visualHeadingRad,
			.localFrame = status.localFrame,
			.playRate = status.playRate,
			.verticalSpeed = status.verticalVelZ,
			.strafe = query.strafeMode,
			.reversal = query.inReversal || status.inReversalPivot,
			.blocked = driver.wall.Blocked(),
			.hasClip = clip != nullptr,
			.gait = status.gait,
			.air = status.airbornePhase
		};
		if (clip) {
			Label(frame, clip->name);
			if (driver.comOzzIndex < driver.displayedPose.size())
				frame.root = ReadRootOffset(driver.offsetRoot, frame.heading);
			if (frame.air == kOSFAir_Grounded && !frame.blocked && std::isfinite(status.localFrame)) {
				frame.prediction = Predict(driver.trajectory, query);
				frame.stopDistance = query.predictedStopDistM;
				frame.stopTime = query.predictedStopTimeSec;
				// SelectClip returns a validated, playable entry from this bank.
				const auto& db = driver.ActiveBank().Motion().Database();
				const auto index = static_cast<std::uint32_t>(std::clamp(
					std::round(status.localFrame), 0.0f, static_cast<float>(clip->frameCount - 1)));
				frame.clip = WorldPath(db.frames[clip->startFrameIndex + index],
					{ frame.visualHeading, driver.trajectory.SpaceFor(query).mocapScale });
			}
			if (raw.hasPreRoot && driver.leftLegChain.Valid() && driver.rightLegChain.Valid()) {
				frame.legs[0] = SampleLeg(driver, raw.preRoot, driver.leftLegChain, 0);
				frame.legs[1] = SampleLeg(driver, raw.preRoot, driver.rightLegChain, 1);
			}
		} else {
			Label(frame, yieldReason);
		}

		std::scoped_lock lock{ g_lock };
		if (g_enabled.load()) g_latest.Publish(frame);
	}

	void Reset() noexcept
	{
		std::scoped_lock lock{ g_lock };
		g_latest = {};
	}

	void Cycle()
	{
		switch (g_mode) {
		case Mode::kOff: g_mode = Mode::kMovement; break;
		case Mode::kMovement: g_mode = Mode::kMatching; break;
		case Mode::kMatching: g_mode = Mode::kOffsetRoot; break;
		case Mode::kOffsetRoot: g_mode = Mode::kOff; break;
		}
		g_enabled.store(g_mode != Mode::kOff);
		if (g_mode == Mode::kOff) Reset();
		g_reported = false;
		constexpr const char* names[]{ "Off", "Movement", "Matching", "Offset Root" };
		REX::INFO("[MovementView] {}", names[static_cast<std::size_t>(g_mode)]);
	}

	void Freeze()
	{
		std::scoped_lock lock{ g_lock };
		g_latest.ToggleFreeze(NowSec());
	}

	void Update(bool menuBlocked)
	{
		const bool show = g_mode != Mode::kOff && !menuBlocked;
		if (!show && !g_attached) return;

		std::optional<Snapshot> snapshot;
		if (show) {
			std::scoped_lock lock{ g_lock };
			if (g_latest.Visible(NowSec())) snapshot = g_latest;
		}
		if (!snapshot && !g_attached) return;
		g_attached = true; // A partially initialized layer must also be removed on Off.
		try {
			if (DrawHud(g_mode, snapshot ? &*snapshot : nullptr)) {
				g_attached = snapshot.has_value();
				return;
			}
		} catch (const std::exception& error) {
			if (!g_reported) REX::WARN("[MovementView] HUD update failed: {}", error.what());
		}
		if (!g_reported) {
			g_reported = true;
			REX::WARN("[MovementView] Could not draw the movement HUD");
			State::InterOp::ShowHudNotice("OSF Locomotion: Movement HUD unavailable");
		}
	}
}
#endif
