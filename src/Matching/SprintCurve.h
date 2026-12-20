#pragma once

#include "Matching/TrajectoryPredictor.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace OSF::Locomotion::Matching
{
	// Pose selection only. The mover remains authoritative for speed, direction and cancellation.
	class SprintCurve
	{
	public:
		struct Input
		{
			float rightMps = 0.f;       // measured travel relative to visual facing
			float forwardMps = 0.f;
			float inputX = 0.f;         // camera-relative stick / movement keys
			float inputY = 0.f;
			float turnRateRadSec = 0.f; // physical travel yaw, clockwise positive
			float dt = 0.f;
			bool eligible = false;
		};

		struct Pick
		{
			int clip = -1;
			int frame = 0;             // clip-local 30 Hz sample, only seek on entry
			float rate = 1.f;
			float yawCcw = 0.f;        // complete local pose correction if no orientation warper is used
		};

		void Bind(const MotionDatabase& db) noexcept
		{
			Reset();
			m_tracks = {};
			for (std::size_t i = 0; i < db.clips.size(); ++i) {
				const auto& clip = db.clips[i];
				const auto slot = static_cast<std::size_t>(clip.sprintTrack);
				if (slot >= m_tracks.size()) continue;
				Track track;
				if (clip.isLoop == (slot < 2) && track.Load(db, clip, kLengths[slot])) {
					track.clip = static_cast<int>(i);
					m_tracks[slot] = track;
				}
			}
		}

		void Reset() noexcept { m_history = {}; }

		[[nodiscard]] bool Owns(int clip) const noexcept { return Lookup(clip) != nullptr; }

		[[nodiscard]] bool Diamond(int clip) const noexcept
		{
			const auto* track = Lookup(clip);
			return track && track->count > 61;
		}

		// Per-slot displacement direction, also valid when a Diamond is fading out.
		[[nodiscard]] float HeadingCw(int clip, float localFrame) const noexcept
		{
			const auto* track = Lookup(clip);
			if (!track || !std::isfinite(localFrame)) return 0.f;
			const float frame = std::clamp(localFrame, 0.f, static_cast<float>(track->count - 1));
			const int i = static_cast<int>(frame);
			return std::lerp(track->heading[i], track->heading[std::min(i + 1, track->count - 1)],
				frame - static_cast<float>(i));
		}

		// Call once per advancing tick. A negative result returns control immediately to normal matching.
		[[nodiscard]] Pick Select(const MotionDatabase& db, const QueryFeatures& query, Input in,
			int currentClip, int localFrame) noexcept
		{
			const bool diamond = Diamond(currentClip);
			if (!in.eligible || !(in.dt > 0.f && in.dt <= .10f) || !query.isMoving ||
				!query.sprintHeld || query.inReversal || query.strafeMode || query.isCrouching ||
				query.walkMode || query.slopeState || query.brakingFromSprint ||
				!(in.forwardMps > std::abs(in.rightMps)) || !(std::abs(in.inputY) > .30f) ||
				!(query.speedScale > 0.f) || !(query.actualSpeedXY >= (Owns(currentClip) ? 2.5f : 3.8f) * query.speedScale) ||
				!std::isfinite(in.turnRateRadSec + in.inputX + in.inputY + in.forwardMps + query.actualSpeedXY)) {
				Reset();
				return {};
			}
			const int diagonal = in.inputY > .30f && std::abs(in.inputX) > .38f ? (in.inputX > 0.f ? 1 : -1) : 0;
			const bool cross = m_history.Crossed(diagonal, in.dt);
			const int bend = m_history.Bend(in.turnRateRadSec, in.dt);
			if (currentClip < 0 || static_cast<std::size_t>(currentClip) >= db.clips.size()) return {};
			const auto& current = db.clips[currentClip];
			if (!diamond && (!current.isLoop || (current.gait != ClipGait::kSprint && !current.isArcLoop)))
				return {};

			const float travel = std::atan2(in.rightMps, in.forwardMps);
			if (diamond) {
				const int dir = currentClip == m_tracks[2].clip || currentClip == m_tracks[3].clip ? 1 : -1;
				// The cut has already landed by frame 26. Discard the long straight diagonal tail.
				if (diagonal != dir || localFrame < 18 || localFrame >= 34 || in.turnRateRadSec * dir < -1.f)
					return {};
				return Sample(db, current.sprintTrack, currentClip, localFrame, query.actualSpeedXY, travel);
			}

			// The 120 ms heading history still contains the approach when the normal
			// 90 degree matcher commits. A sustained key crossover plus the measured
			// travel error identifies this cut even before the filtered yaw catches up.
			if (cross && !query.isCircling && (in.turnRateRadSec * diagonal > .30f ||
				(in.turnRateRadSec * diagonal > -.10f && query.turnAngleRad > 1.0f))) {
				const int pair = diagonal > 0 ? 2 : 4;
				return Enter(db, query, travel, pair, pair + 1, 18, 24);
			}

			// These are angled straight strides, not authored turning roots. Once travel
			// is aligned, L_20 banks the torso to the right and R_20 to the left.
			// Body heading can still be catching up with a fixed key chord.
			// Require a continuing camera or stick turn in the same direction.
			const float steering = std::max(bend * query.camYawRateCw, bend * query.steerYawRateCw);
			if (!bend || steering < .35f || query.turnAngleRad > .85f || query.sustainedCut90 ||
				(query.sustainedCurveDir && query.sustainedCurveDir != bend)) return {};
			const int slot = bend > 0 ? 0 : 1;
			if (currentClip == m_tracks[slot].clip)
				return Sample(db, slot, currentClip, localFrame, query.actualSpeedXY, travel);
			return Enter(db, query, travel, slot, slot, 0, 59);
		}

	private:
		static constexpr std::array<int, 6> kLengths{ 61, 61, 99, 99, 94, 97 };

		struct Track
		{
			int clip = -1;
			int count = 0;
			std::array<float, 99> heading{};

			[[nodiscard]] const ClipEntry* Resolve(const MotionDatabase& db, int slot) const noexcept
			{
				const auto* entry = db.FindPlayableClip(clip);
				if (!entry || entry->sprintTrack != slot || entry->isLoop != (slot < 2) ||
				    entry->fps != 30.f || entry->frameCount != static_cast<unsigned>(count)) return nullptr;
				return entry;
			}

			bool Load(const MotionDatabase& db, const ClipEntry& entry, int expected) noexcept
			{
				if (entry.fps != 30.f || entry.frameCount != static_cast<unsigned>(expected) ||
					entry.startFrameIndex > db.frames.size() ||
					entry.frameCount > db.frames.size() - entry.startFrameIndex) return false;
				count = expected;
				// The +200 ms chord leads the Diamond plant by up to three samples.
				// These six tracks have a constant first 200 ms and zero root yaw.
				// Reconstruct positions from the -200 ms offsets to recover the tangent.
				struct Point { float x, y; };
				std::array<Point, 99> p{};
				const auto* frames = db.frames.data() + entry.startFrameIndex;
				const auto& first = frames[0].trajPosXY[1];
				for (int i = 0; i < count; ++i) {
					const auto& frame = frames[i];
					if (!(std::abs(frame.rootYawRate) < .001f) ||
						!(frame.rootSpeedXY > 4.f && frame.rootSpeedXY < 8.f)) return false;
					const float fraction = static_cast<float>(i) / 6.f;
					p[i] = i < 6 ? Point{ first[0] * fraction, first[1] * fraction } :
						Point{ p[i - 6].x - frame.trajPosXY[0][0], p[i - 6].y - frame.trajPosXY[0][1] };
				}
				for (int i = 0; i < count; ++i) {
					const auto a = p[std::max(0, i - 1)];
					const auto b = p[std::min(count - 1, i + 1)];
					if (!(b.y > a.y) || !std::isfinite(b.x - a.x + b.y - a.y)) return false;
					heading[i] = std::atan2(b.x - a.x, b.y - a.y);
				}
				return true;
			}
		};

		struct History
		{
			int armed = 0, side = 0;
			float held = 0.f, gap = 0.f;
			float yaw = 0.f, turning = 0.f;
			int direction = 0;

			bool Crossed(int next, float dt) noexcept
			{
				// Rolling A to D with W held can leave W alone for several ticks,
				// including when both lateral keys overlap and cancel out.
				if (!next) {
					if ((gap += dt) > .16f) armed = 0;
					held = 0.f;
					return false;
				}
				gap = 0.f;
				if (side != next) held = 0.f;
				side = next;
				held += dt;
				const bool cross = armed == -next && held >= .045f;
				if (cross) armed = 0;
				if (held >= .08f) armed = next;
				return cross;
			}

			int Bend(float rate, float dt) noexcept
			{
				// Mouse events can arrive less often than pose updates.
				yaw += (std::clamp(rate, -4.f, 4.f) - yaw) * Math::ExpAlpha(dt, .050f);
				const int sign = yaw > 0.f ? 1 : -1;
				if (sign != direction || std::abs(yaw) < .35f) turning = 0.f;
				direction = sign;
				if (std::abs(yaw) >= .60f) turning += dt;
				return turning >= .14f ? sign : 0;
			}
		};

		const Track* Lookup(int clip) const noexcept
		{
			if (clip >= 0)
				for (const auto& track : m_tracks)
					if (track.clip == clip) return &track;
			return nullptr;
		}

		Pick Sample(const MotionDatabase& db, int slot, int clip, int frame, float speed, float travel) const noexcept
		{
			if (static_cast<std::size_t>(slot) >= m_tracks.size() || frame < 0) return {};
			const auto& track = m_tracks[slot];
			if (track.clip != clip || frame >= track.count) return {};
			const auto* entry = track.Resolve(db, slot);
			if (!entry) return {};
			const float source = db.frames[entry->startFrameIndex + frame].rootSpeedXY;
			if (!(source > 4.f && source < 8.f)) return {};
			return { clip, frame, std::clamp(speed / source, .55f, 2.f),
				HeadingCw(clip, static_cast<float>(frame)) - travel };
		}

		Pick Enter(const MotionDatabase& db, const QueryFeatures& query, float travel,
			int firstSlot, int lastSlot, int firstFrame, int lastFrame) const noexcept
		{
			float best = std::numeric_limits<float>::infinity();
			Pick pick;
			for (int slot = firstSlot; slot <= lastSlot; ++slot) {
				const auto& track = m_tracks[slot];
				const auto* clip = track.Resolve(db, slot);
				if (!clip || lastFrame >= track.count) continue;
				for (int i = firstFrame; i <= lastFrame; ++i) {
					const auto& f = db.frames[clip->startFrameIndex + i];
					if (!(f.rootSpeedXY > 4.f && f.rootSpeedXY < 8.f)) continue;
					const float yaw = track.heading[i] - travel;
					const float c = std::cos(yaw), s = std::sin(yaw);
					const auto error = [c, s](const float* pose, const float* target) {
						const float x = c * pose[0] - s * pose[1] - target[0];
						const float y = s * pose[0] + c * pose[1] - target[1];
						const float z = pose[2] - target[2];
						return x*x + y*y + 2.f*z*z;
					};
					// Compare both feet after aligning the source travel. A short velocity
					// prediction separates a descending boot from the same rising pose.
					const float cost = error(f.lFootLocal, query.lFootLocal) + error(f.rFootLocal, query.rFootLocal) +
						.0016f * (error(f.lFootVel, query.lFootVel) + error(f.rFootVel, query.rFootVel));
					if (cost < best) {
						best = cost;
						pick = {track.clip, i, std::clamp(query.actualSpeedXY / f.rootSpeedXY, .55f, 2.f), yaw};
					}
				}
			}
			return pick;
		}

		std::array<Track, 6> m_tracks{};
		History m_history{};
	};
}
