#pragma once

#include "Animation/BlendStack.h"
#include "Animation/FootLockIK.h"
#include "Matching/MotionMatcher.h"

namespace OSF::Locomotion::Animation
{
	// During a sprint crossover the blended boot can land just before
	// its contact curve. On exit, the two clips can also disagree for
	// a frame about the same plant. Only anticipate a low boot in IK.
	inline void ConfigureCrossoverContact(FootLockController::Config& cfg,
		const Matching::MotionDatabase& db, const Matching::ClipEntry& clip, float timeSec) noexcept
	{
		if (!clip.frameCount || !(timeSec >= 0.f && timeSec < clip.DurationSec())) return;
		const auto i = std::min(static_cast<unsigned>(timeSec * clip.fps + 2.f), clip.frameCount - 1);
		const auto& next = db.frames[clip.startFrameIndex + i];
		cfg.crossoverContact[0] = next.contactL;
		cfg.crossoverContact[1] = next.contactR;
		cfg.lockAcquireRate = 32.f;
		cfg.maxHorizontalDriftM = .35f;
	}

	// Match the incoming stride for movement timing. Inside-foot plants
	// cross the hips when steering leads the recorded turn. For the pose
	// and contacts, prefer a phase-compatible outside plant in this bank.
	// Choose once on entry so releasing sprint cannot swap legs mid-blend.
	[[nodiscard]] inline int SprintPivotPose(const Matching::MotionDatabase& db, int index,
		const Matching::QueryFeatures& q) noexcept
	{
		const auto* matched = db.FindPlayableClip(index);
		if (!matched) return -1;
		const auto& source = *matched;
		if (!q.steerSprint || q.slopeState || q.strafeMode || q.isCrouching || !source.isTurn ||
		    !source.isTurn180 || !source.turnDir || source.gait != Matching::ClipGait::kSprint ||
		    !source.apexFrame || source.apexFrame >= source.frameCount) return index;

		if (q.SprintPlant(source)) return index;

		const auto support = [&](const Matching::ClipEntry& clip) {
			const auto& plant = db.frames[clip.startFrameIndex + clip.apexFrame];
			return (plant.contactR - plant.contactL) * clip.turnDir;
		};
		if (support(source) < .5f) return index;
		for (std::size_t i = 0; i < db.clips.size(); ++i) {
			const auto& clip = db.clips[i];
			if (clip.isTurn && clip.isTurn180 && clip.gait == source.gait && clip.turnDir == source.turnDir &&
			    !clip.isCrouch && !clip.slopeDir && !clip.RequiresGroundSelector() && clip.fps == source.fps &&
			    clip.apexFrame == source.apexFrame && clip.frameCount > std::max(source.apexFrame, Matching::MotionMatcher::TurnExitFrame(source, q)) &&
			    db.FindPlayableClip(static_cast<int>(i)) && support(clip) <= -.5f)
				return static_cast<int>(i);
		}
		return index;
	}

	// The sprint loop can finish a second forward swing while the turn is
	// already braking. Slow only the fading stride, keeping its contacts
	// in phase with its pose and the incoming pivot on its original clock.
	inline void BrakeOutgoingSprint(BlendStack& stack, const Matching::MotionDatabase& db,
		const Matching::ClipEntry& next, const Matching::QueryFeatures& q) noexcept
	{
		if (!q.steerSprint || !next.isTurn || !next.isTurn180 || next.gait != Matching::ClipGait::kSprint ||
		    q.slopeState || q.strafeMode || q.isCrouching || !next.apexFrame || next.fps <= 0.f) return;
		const auto* incoming = stack.PrimarySlot();
		if (!incoming) return;
		// Early entries still need the outgoing leg to finish its swing.
		const float untilPlant = next.apexFrame / next.fps - incoming->localTimeSec;
		const float lateEntry = 1.f - Math::Smoothstep(.34f, .40f, untilPlant);
		for (auto& slot : stack.MutableSlots()) {
			if (!slot.active || slot.isPrimary || !slot.isLoop || slot.weight <= 0.f ||
			    static_cast<std::size_t>(slot.clipIndex) >= db.clips.size()) continue;
			const auto& from = db.clips[slot.clipIndex];
			if (from.gait != Matching::ClipGait::kSprint || from.RequiresGroundSelector() || from.slopeDir) continue;
			const float accelerated = Math::Smoothstep(1.f, 1.10f, slot.playRate);
			slot.fadeRateScale = std::lerp(1.f, .55f, lateEntry * accelerated);
		}
	}

	// While the outgoing sprint is still advancing, the two sampled poses
	// can put the incoming braking foot on the floor well before its plant.
	// Use the apex contact from this provider's clip, independent of turn side.
	inline void ConfigureSprintPivotClearance(FootLockController::Config& cfg, const Matching::MotionDatabase& db,
		const Matching::ClipEntry& drive, const Matching::QueryFeatures& q, const BlendStack& stack) noexcept
	{
		using Matching::ClipGait;
		const auto* primary = stack.PrimarySlot();
		if (!primary || primary->weight <= 0.f) return;
		const auto* pose = primary->poseIndex == -1 ? &drive : db.FindPlayableClip(primary->poseIndex);
		if (!pose) return;
		const auto& clip = *pose;
		if (!clip.isTurn || !clip.isTurn180 || q.slopeState || q.strafeMode || q.isCrouching ||
		    clip.apexFrame >= clip.frameCount) return;

		// Steering turns the body before the authored sprint has finished
		// braking. The planted ankle can then be across the capsule from
		// its rotated FK position. Allow that separation while the ordinary
		// hip reach and lift tests still bound the world pin.
		if (clip.gait == ClipGait::kSprint && q.steerSprint && clip.frameCount > 1 && clip.fps > 0.f) {
			cfg.maxHorizontalDriftM = .85f;
			// Land the returning toe before the sprint loop takes ownership.
			// Dropping the full swing clearance on the switch snaps the ankle down.
			const float untilExit = Matching::MotionMatcher::TurnExitFrame(clip, q) / clip.fps - primary->localTimeSec;
			cfg.pivotToeClearance = .05f * primary->weight * Math::Smoothstep(0.f, .22f, untilExit);
			const float sincePlant = primary->localTimeSec - clip.apexFrame / clip.fps;
			if (sincePlant > 0.f && !(primary->sprintPlant && clip.turnsAfterPlant)) {
				// Project the fore-aft stride onto the clip's next 200 ms
				// of travel. A late-turning clip still steps backwards here
				// even though the steered body already faces the exit.
				const float frame = std::min(primary->localTimeSec * clip.fps, static_cast<float>(clip.frameCount - 1));
				const auto i = static_cast<unsigned>(frame);
				const auto& a = db.frames[clip.startFrameIndex + i].trajPosXY[1];
				const auto& b = db.frames[clip.startFrameIndex + std::min(i + 1, clip.frameCount - 1)].trajPosXY[1];
				const float dx = std::lerp(a[0], b[0], frame - i);
				const float dy = std::lerp(a[1], b[1], frame - i);
				const float distance = std::sqrt(dx * dx + dy * dy);
				if (distance > .01f) {
					cfg.pivotProjection = Math::Smoothstep(0.f, .30f, sincePlant) * primary->weight * (1.f - dy / distance);
					cfg.lockStrength = std::max(cfg.lockStrength, Math::Smoothstep(.1f, .4f, cfg.pivotProjection));
				}
			}
		}
		if (primary->weight >= 1.f) return;
		const float weight = primary->weight;
		float outgoing = 1.f - weight;
		auto plant = clip.apexFrame;
		if (clip.gait == ClipGait::kRunTurn) {
			// Releasing sprint one tick before reversing can insert a stop
			// between the fading sprint and the new jog pivot. Account only
			// for the sprint pose still present in the lower-body blend.
			float sprintWeight = 0.f;
			for (const auto& slot : stack.Slots()) {
				if (slot.active && !slot.isPrimary && slot.weight > 0.f &&
				    static_cast<std::size_t>(slot.clipIndex) < db.clips.size() &&
				    db.clips[slot.clipIndex].gait == ClipGait::kSprint)
					sprintWeight += slot.weight;
			}
			if (sprintWeight <= 0.f) return;
			outgoing = std::min(outgoing, sprintWeight);
			// The jog can reach double support exactly at minimum speed.
			// Read the braking foot just before that second foot comes down.
			if (plant > 0) --plant;
		} else if (clip.gait != ClipGait::kSprint) {
			return;
		}
		const auto& contact = db.frames[clip.startFrameIndex + plant];
		if (std::abs(contact.contactL - contact.contactR) < 0.5f) return;
		// The quintic blend starts and ends flat. Ease through one swing arc
		// and give control back to the authored ankle as the blend completes.
		const float arc = 2.0f * std::sqrt(weight * outgoing);
		const int brakeFoot = contact.contactL > contact.contactR ? 0 : 1;
		// The shorter jog swing needs less lift before the next footfall.
		const float lift = clip.gait == ClipGait::kRunTurn ? .075f : .105f;
		cfg.pivotClearance[brakeFoot] = lift * arc;
		if (clip.gait == ClipGait::kSprint && q.steerSprint)
			cfg.pivotClearance[1 - brakeFoot] = .14f * arc;
		if (clip.gait == ClipGait::kRunTurn) {
			// Only the outgoing foot may keep support at sprint speed.
			// The incoming foot must still swing free until the pivot.
			cfg.pivotSupport[1 - brakeFoot] = Math::Smoothstep(0.f, .50f, outgoing);
		}
	}

	inline void ConfigurePivotFootLock(FootLockController::Config& cfg, const Matching::ClipEntry& clip,
		const Matching::QueryFeatures& q) noexcept
	{
		// The capsule accelerates out of a jog cut before toe-off. Keep
		// support through that push, subject to the normal reach limit.
		if (q.springStops && !q.slopeState && !q.strafeMode && !q.isCrouching &&
		    clip.isTurn && clip.gait == Matching::ClipGait::kRunTurn && !clip.isTurn180) {
			cfg.maxHorizontalDriftM = 0.33f;
		} else if (q.actualSpeedXY > 1.40f) {
			cfg.lockStrength = std::clamp((2.80f - q.actualSpeedXY) / 1.40f, 0.0f, 1.0f);
		}
	}

	// Preserve the outgoing pose and decay joint velocities with a 120 ms
	// half-life. Blend in pre-IK space so an interrupted
	// recovery cannot keep running the old backward step under the start.
	inline bool BeginStopBlend(BlendStack& stack, Matching::Inertializer& history,
		const Matching::ClipEntry* from, const Matching::ClipEntry& to, const Matching::QueryFeatures& q,
		int index, float time, float rate, float orientation, float duration) noexcept
	{
		if (!from || !history.HasHistory() || q.strafeMode || q.isCrouching || q.inReversal) return false;
		const bool forwardStart = to.isStart && to.turnDir == 0 &&
			(to.gait == Matching::ClipGait::kWalk || to.gait == Matching::ClipGait::kRunStart);
		const bool fromStop = Matching::MotionMatcher::FullForwardStop(*from, q);
		const bool fromIdle = from->gait == Matching::ClipGait::kIdle && !from->isIdleBreak;
		if (!((fromStop || fromIdle) && forwardStart) &&
		    !(fromStop && to.gait == Matching::ClipGait::kIdle && !to.isIdleBreak)) return false;
		stack.ReplaceWithSingleClip(index, time, to.isLoop, to.DurationSec(), rate, orientation);
		history.TriggerTransition({}, duration, { .extrapHalfLifeSec = 0.12f });
		return true;
	}

	// The native walk flag can clear with the key. Carry the last displayed
	// support through debounce, even when release occurs during Walk_Start.
	inline void CarryWalkSupport(Matching::QueryFeatures& q, const FootLockController& feet) noexcept
	{
		q.walkSupport = !q.isMoving && !q.isCrouching && !q.strafeMode && !q.brakingFromSprint &&
			q.stopFacing.style == Matching::StopStyle::kForward ? feet.WalkSupport() : -1;
	}

	inline void ConfigureWalkStop(FootLockController::Config& cfg, const Matching::MotionDatabase& db, const Matching::ClipEntry& clip,
		const Matching::QueryFeatures& q, float timeSec) noexcept
	{
		if (q.isCrouching || q.strafeMode || q.inReversal || clip.isIdleBreak || clip.isMicroStep) return;
		const bool stride = clip.gait == Matching::ClipGait::kWalk && (clip.isLoop || clip.isStart) &&
			!clip.isArcLoop && !clip.isTurn;
		cfg.walkStop.rollToe = q.crispStops && !q.springStops && !q.slopeState && !q.sprintHeld &&
			q.profileWalkSpeedMps < Movement::kWalkSpeedMps && clip.turnDir == 0 &&
			q.stopFacing.style == Matching::StopStyle::kForward &&
			(q.walkMode || q.walkSupport >= 0) && (stride || clip.walkSupport >= 0);
		if (q.isMoving) {
			// Native speed is still near zero on the first frame of a restart.
			// Exclude reface starts, even when they share the walk gait.
			cfg.walkStop.resume = q.walkMode && !q.sprintHeld && clip.turnDir == 0 &&
				(stride || clip.gait == Matching::ClipGait::kIdle || clip.walkSupport >= 0);
			if (!q.walkMode && q.springStops && !q.sprintHeld && clip.turnDir == 0 && !q.slopeState &&
			    !q.isCircling && q.turnAngleRad < 0.20f &&
			    (clip.gait == Matching::ClipGait::kRunStart || Matching::MotionMatcher::IsSpringRunStop(clip, q)))
				cfg.walkStop.resume = true;
			cfg.walkStop.track = stride && q.walkMode && q.actualSpeedXY >= 0.35f &&
				q.actualSpeedXY <= (q.profileWalkSpeedMps + 0.25f) * q.speedScale;
			return;
		}
		if (Matching::MotionMatcher::IsSpringRunStop(clip, q) && clip.stopStyle == Matching::StopStyle::kForward) {
			cfg.walkStop.jogRecovery = !q.slopeState && q.actualSpeedXY < 1.50f;
			return;
		}
		if (!q.walkMode && q.walkSupport < 0) return;
		cfg.walkStop.directBrake = !q.springStops;
		cfg.walkStop.longBrake = q.springStops && !q.crispStops;
		if (clip.gait == Matching::ClipGait::kIdle) {
			cfg.walkStop.framesLeft = 0.0f;
			cfg.walkStop.recovery = 1.0f;
		} else if (clip.walkSupport >= 0) {
			const float frame = timeSec * clip.fps;
			cfg.walkStop.pending = q.pendingWalkStart && !q.sprintHeld && clip.turnDir == 0;
			cfg.walkStop.framesLeft = std::max(0.0f, clip.walkGatherFrame - 1.0f - frame);
			// A walk can end mid-swing with no pin to carry. Track the incoming
			// heel on the clip's support side for every braking model.
			if (q.walkSupport < 0 && cfg.walkStop.framesLeft > 6.0f && !q.slopeState)
				cfg.walkStop.landingSide = clip.walkSupport;
			const bool holding = clip.walkSupport == q.walkSupport;
			if (!holding && !(cfg.walkStop.rollToe && cfg.walkStop.landingSide >= 0)) return;
			// The other foot lands in its final stance. Keep it there while
			// the braking foot lifts and returns, even during an interruption.
			const auto land = clip.stopRecoveryFrame ? clip.stopRecoveryFrame : clip.stopSettleFrame;
			if (clip.walkLiftFrame && land > clip.walkLiftFrame && land < clip.frameCount &&
			    clip.startFrameIndex + land < db.frames.size()) {
				const auto& stance = db.frames[clip.startFrameIndex + land];
				const auto* foot = clip.walkSupport == 0 ? stance.rFootLocal : stance.lFootLocal;
				const auto* lead = clip.walkSupport == 0 ? stance.lFootLocal : stance.rFootLocal;
				cfg.walkStop.landing = { foot[0], foot[1], foot[2] };
				if (!holding) return;  // toe roll needs the landing before heel strike
				cfg.walkStop.replant = { lead[0], lead[1], lead[2] };
				// A direct brake can leave almost half a metre to recover. Use
				// the entire interval through the sampled landing and shorter
				// ramps at the ends so the longer step stays below 1 m/s.
				const float span = land - clip.walkLiftFrame + (cfg.walkStop.directBrake ? 1.0f : 0.0f);
				const float u = std::clamp((frame + 1.0f - clip.walkLiftFrame) / span, 0.0f, 1.0f);
				const float ease = cfg.walkStop.directBrake ? 0.08f : 0.14f;
				const float t = std::min(u, 1.0f - u);
				const float d = (t < ease ? t * t / (2.0f * ease) : t - 0.5f * ease) / (1.0f - ease);
				cfg.walkStop.recovery = u < 0.5f ? d : 1.0f - d;
			}
		} else if (!stride) {
			return;
		} else if (cfg.walkStop.directBrake && q.walkSupport < 0 && !q.slopeState) {
			// The heel may land during debounce, before a stop clip has a side.
			cfg.walkStop.track = true;
		}
		if (q.walkSupport < 0) return;
		cfg.walkStop.hold = true;
		cfg.lockStrength = 0.0f;
		cfg.stopSupport = -1;
	}

	// Some clips add a small shuffle after the braking foot returns.
	// While the trailing foot is in the air, bring it straight to that final
	// stance. Keep the correction through the outgoing slot's fade into idle.
	inline void ConfigureStopRecovery(
		FootLockController::Config& cfg, const Matching::MotionDatabase& db,
		const BlendStack& stack, const Matching::QueryFeatures& query) noexcept
	{
		if (!query.springStops || query.isMoving || query.strafeMode) return;
		for (const auto& slot : stack.Slots()) {
			if (!slot.active || slot.weight <= 0.0f || static_cast<std::size_t>(slot.clipIndex) >= db.clips.size()) continue;
			const auto& clip = db.clips[slot.clipIndex];
			if (clip.stopStyle != Matching::StopStyle::kForward ||
			    !Matching::MotionMatcher::IsSpringRunStop(clip, query) ||
			    clip.stopRecoveryFrame <= clip.stopZeroSpeedFrame || clip.stopRecoveryFrame >= clip.stopSettleFrame ||
			    clip.stopSettleFrame >= clip.frameCount || clip.startFrameIndex + clip.frameCount > db.frames.size()) continue;
			const float phase = slot.localTimeSec * clip.fps;
			const float zero = static_cast<float>(clip.stopZeroSpeedFrame);
			if (phase < zero - 6.0f) continue;
			const auto* frames = db.frames.data() + clip.startFrameIndex;
			const auto& plant = frames[clip.stopZeroSpeedFrame];
			const bool left = plant.contactL < plant.contactR;
			const auto& end = frames[clip.stopSettleFrame - 1];
			const auto* goal = left ? end.lFootLocal : end.rFootLocal;
			const float f = std::min(phase, static_cast<float>(clip.stopSettleFrame - 1));
			const auto i = static_cast<std::uint32_t>(f);
			const auto* a = left ? frames[i].lFootLocal : frames[i].rFootLocal;
			const auto* b = left ? frames[i+1].lFootLocal : frames[i+1].rFootLocal;
			const RigMath::Vec3 delta{ goal[0] - std::lerp(a[0], b[0], f-i), goal[1] - std::lerp(a[1], b[1], f-i), 0 };
			const float w = Math::Smoothstep(zero - 6.0f, zero + 6.0f, phase);
			cfg.recoveryOffset[left ? 0 : 1] = delta * (slot.weight * w * std::min(1.0f, 0.14f / std::max(0.001f, RigMath::LengthXY(delta))));
		}
	}

	// Share the stop gates between playback and the full-body motion tests.
	inline void ConfigureStopFootLock(
		FootLockController::Config& cfg, const Matching::MotionDatabase& db,
		const Matching::ClipEntry& clip, const Matching::QueryFeatures& query,
		float timeSec, float primaryWeight, bool sprintBrake = false) noexcept
	{
		const float speed = query.actualSpeedXY;
		const float blend = Math::Smoothstep(0.65f, 0.95f, primaryWeight);
		const float speedGate = std::clamp((2.80f - speed) / 1.40f, 0.0f, 1.0f);
		cfg.lockStrength = blend * speedGate * Math::Smoothstep(0.03f, 0.14f, speed);
		cfg.stopSupport = -1;
		cfg.pinForefoot = false;
		if (clip.stopStyle != Matching::StopStyle::kForward) {
			// Side steps and pivots can exchange support after speed reaches zero.
			// Pin from each contact in world space, without projecting a straight
			// step forward or pulling the swing foot to the final idle pose.
			// Keep the free boot clear through the sprint crossfade. The
			// incoming brake takes support as its weight passes halfway.
			if (sprintBrake) cfg.pivotToeClearance = 0.05f * (1.f - Math::Smoothstep(0.f, .70f, primaryWeight));
			const float framesToIdle = static_cast<float>(clip.stopSettleFrame) - timeSec * clip.fps;
			const float remainingYaw = Matching::TurnPhaseMatcher::RemainingYawCcw(db, clip, timeSec);
			const float hold = std::abs(remainingYaw) > 0.08f ? 1.0f :
				Math::Smoothstep(0.0f, 0.30f, framesToIdle / clip.fps);
			cfg.lockStrength = Math::Smoothstep(0.50f, 0.80f, primaryWeight) * speedGate * hold;
			return;
		}

		// The upright and running brakes have one support foot at zero speed. Let the other
		// foot descend freely, and leave ordinary walks and combat stops unchanged.
		const bool running = Matching::MotionMatcher::IsSpringRunStop(clip, query);
		if ((!running && !Matching::MotionMatcher::IsUprightJogStop(clip, query)) || query.isMoving ||
		    clip.stopZeroSpeedFrame == 0 || clip.stopSettleFrame <= clip.stopZeroSpeedFrame ||
		    clip.stopSettleFrame >= clip.frameCount ||
		    static_cast<std::size_t>(clip.startFrameIndex) + clip.frameCount > db.frames.size()) return;
		// The upright stop already bends the knees. Taper the extra dip by
		// up to 20% above vanilla jog speed so a heavy suit settles by toe-off.
		if (!running && query.profileJogSpeedMps > Movement::kVanillaJogSpeedMps) {
			const float extraSpeed = query.profileJogSpeedMps - Movement::kVanillaJogSpeedMps;
			cfg.pelvisDynamicsScale *= std::max(0.80f, 1.0f - 0.50f * extraSpeed);
		}
		const auto* frames = db.frames.data() + clip.startFrameIndex;
		const auto& plant = frames[clip.stopZeroSpeedFrame];
		const bool left = plant.contactL > plant.contactR;
		if (std::max(plant.contactL, plant.contactR) < cfg.acquireThreshold ||
		    std::min(plant.contactL, plant.contactR) >= cfg.releaseThreshold) return;

		const float frame = timeSec * clip.fps;
		if (!(frame >= 0.0f && frame < clip.stopSettleFrame)) return;
		cfg.stopSupport = left ? 0 : 1;
		cfg.pinForefoot = running;
		// The incoming plant can take over as soon as its pose dominates and
		// the IK reach check passes, even while the other leg is blending.
		cfg.stopSupportStrength = Math::Smoothstep(0.50f, 0.75f, primaryWeight) * speedGate;
		const auto* anchor = left ? plant.lFootLocal : plant.rFootLocal;
		cfg.stopPlantLocal = { anchor[0], anchor[1] + std::max(0.0f, query.predictedStopDistM), 0.0f };

		// During the step back, remove the pin correction in proportion to
		// authored travel. A time-based decay can finish before the foot moves.
		const auto& end = frames[clip.stopSettleFrame - 1];
		const float* dest = left ? end.lFootLocal : end.rFootLocal;
		const float cursor = std::min(frame, static_cast<float>(clip.stopSettleFrame - 1));
		const auto i = static_cast<std::uint32_t>(cursor);
		const float* p0 = left ? frames[i].lFootLocal : frames[i].rFootLocal;
		const float* p1 = left ? frames[i + 1].lFootLocal : frames[i + 1].rFootLocal;
		cfg.stopReturnDistance = Math::FastHypot(
			std::lerp(p0[0], p1[0], cursor - i) - dest[0],
			std::lerp(p0[1], p1[1], cursor - i) - dest[1]);
	}
}
