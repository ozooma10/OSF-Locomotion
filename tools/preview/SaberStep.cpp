#include "SaberStep.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace OSF::Locomotion::Offline
{
	namespace
	{
		using Math::Smoothstep;
		using Math::WrapPi;

		constexpr float kDeg = Math::kDegToRad;
		constexpr float kTwist = 38.0f * kDeg;

		// What a step may do. Starfield's own lunges reach 5.7 m/s and 38 m/s^2.
		constexpr float kPullM = 1.6f;               // Away from where the stick alone leads.
		constexpr float kTopMps = 6.5f, kFasterMps = 0.5f;
		constexpr float kHardestMps2 = 45.0f;
		constexpr float kLongerM = 0.10f;            // The blade reaches this much further than the stop of a slash.
		constexpr float kCarries[]{ 0.0f, 1.25f, 2.5f, 3.75f };
		constexpr float kFreezeSec = 0.13f;          // From when the front foot stands until the hit, a planted step holds its goal.
		constexpr float kPlantedSec = 0.05f;         // After the moment the next slash may start.

		// The stick means the enemy if it leads closer to them than the first distance, and past them from the second on.
		constexpr float kIntoM = 0.45f, kNearM = 0.90f;
		constexpr float kLookPastHitSec = 0.40f;
		constexpr float kTurnsAwayM = 0.45f;         // For each rad/s of the stick.
		constexpr float kPlantBelow = 0.35f, kRunOnAbove = 0.65f;  // Of Past().
		constexpr float kStandsMps = 1.5f;           // Slower than this at the hit, nobody runs on.

		// Choice: 45 degrees off, 3 m away and out of reach count the same. The one before keeps half of that ahead.
		constexpr float kAngleRad = 45.0f * kDeg, kDistanceM = 3.0f, kStays = 0.5f;
		constexpr float kSeesBeyondM = 1.0f;
		constexpr float kLooksAwayRad = 20.0f * kDeg, kMeansRad = 75.0f * kDeg;  // Without the stick.

		constexpr float kTryM = 0.60f;               // The step toward somebody well out of reach.
		constexpr float kSoftMps2 = 30.0f;           // Braking before a body.
		constexpr float kTurnRadS = 14.0f, kTurnMostRadS = 18.0f, kAirTurnRadS = 90.0f * kDeg;
		constexpr float kFaceAfterHitSec = 5.0f / Strike::kFps;
		constexpr float kStickCircleRadS = 6.0f;     // A stick that turns faster has jumped.
		constexpr float kAroundSec = 0.45f;          // After a slash a circle is still held.

		[[nodiscard]] float Lerp(float from, float to, float share) noexcept { return std::lerp(from, to, share); }
		[[nodiscard]] Vec2  Lerp(Vec2 from, Vec2 to, float share) noexcept { return from + (to - from) * share; }

		// Which way from the enemy a speed may point without leading closer than `share` of the present distance.
		[[nodiscard]] Vec2 ClearOf(Vec2 velocity, Vec2 out, float share) noexcept
		{
			const float side = out.x * velocity.y - out.y * velocity.x >= 0.0f ? 1.0f : -1.0f;
			const Vec2  tangent{ -out.y * side, out.x * side };
			const float lean = std::atan2(-Dot(velocity, out), std::abs(Dot(velocity, tangent)));
			const float most = std::acos(std::clamp(share, 0.0f, 1.0f));
			return lean <= most ? velocity : (tangent * std::cos(most) - out * std::sin(most)) * velocity.Length();
		}
	}

	Path::State Path::After(float passed) const noexcept
	{
		if (passed >= sec) return { to + velocity * (passed - sec), velocity, {} };
		const float s = std::max(passed, 0.0f) / sec, t = sec;
		const Vec2 way = to - from.at, v = from.velocity, w = velocity, a = from.acceleration;
		const Vec2 c3 = way * 10.0f - (v * 6.0f + w * 4.0f) * t - a * (1.5f * t * t);
		const Vec2 c4 = way * -15.0f + (v * 8.0f + w * 7.0f) * t + a * (1.5f * t * t);
		const Vec2 c5 = way * 6.0f - (v + w) * (3.0f * t) - a * (0.5f * t * t);
		return {
			from.at + v * (t * s) + a * (0.5f * t * t * s * s) + (c3 + (c4 + c5 * s) * s) * (s * s * s),
			v + a * (t * s) + (c3 * 3.0f + (c4 * 4.0f + c5 * (5.0f * s)) * s) * (s * s / t),
			a + (c3 * 6.0f + (c4 * 12.0f + c5 * (20.0f * s)) * s) * (s / (t * t)),
		};
	}

	void SaberStep::TrackStick(const Hands& hands)
	{
		const auto before = std::exchange(m_ownStick, hands.stick);
		const bool wasPushed = before.Length() > kPushed, isPushed = m_ownStick.Length() > kPushed;
		const float turned = wasPushed && isPushed ? WrapPi(m_ownStick.Heading() - before.Heading()) / hands.dt : 0.0f;
		m_stickJumped = wasPushed != isPushed || std::abs(turned) >= kStickCircleRadS;
		m_runMps = hands.runMps;
		m_stickTurnRadS += ((m_stickJumped ? 0.0f : turned) - m_stickTurnRadS) * (1.0f - std::exp(-hands.dt / 0.08f));
		m_sinceSlashSec = m_fight.Current() ? 0.0f : m_sinceSlashSec + hands.dt;
		m_stick = hands.style == kSteered ? Around(m_ownStick) : m_ownStick;
	}

	// The stick of somebody who runs around an enemy leads a little inward, or a held key would carry them off.
	Vec2 SaberStep::Around(Vec2 stick) const
	{
		const int around = m_fight.Current() && m_target >= 0 ? m_target : m_choice;
		if (around < 0 || stick.Length() <= kPushed || m_sinceSlashSec > kAroundSec) return stick;
		const Vec2  way = m_fight.Dummies()[static_cast<std::size_t>(around)].at - m_body.at;
		const float beside = WrapPi(stick.Heading() - way.Heading()), distance = way.Length();
		const bool  circles = -m_stickTurnRadS * std::copysign(1.0f, beside) > 1.0f;
		// The camera trails a circle, so a key held sideways points up to 125 degrees off. Back and aside, 135, stays a retreat.
		if (!circles || distance > 2.6f || std::abs(beside) < 50.0f * kDeg || std::abs(beside) > 130.0f * kDeg) return stick;
		const float most = std::clamp(60.0f - 40.0f * (distance - 1.3f), 45.0f, 60.0f) * kDeg;
		return Ahead(way.Heading() + std::copysign(std::min(std::abs(beside), most), beside)) * stick.Length();
	}

	Vec2 SaberStep::Run(Movement::SmoothMover& mover, Vec2 stick, float dt) const
	{
		const auto moved = mover.StepStrafe(0.0f, std::min(stick.Length(), 1.0f), m_runMps, stick.Heading(), dt, m_mover);
		return { moved.velX, moved.velY };
	}

	void SaberStep::Haunt()
	{
		m_began = m_body.at;
		m_ghost = Ghost{ m_body.at, m_run };
		m_nearestM = 1e3f;
	}

	SaberStep::Way SaberStep::WayOfStick(Ghost ghost, float left) const
	{
		constexpr int kUntilHit = 8, kAfter = 6;
		Way  way{ .at = ghost.at, .velocity = { ghost.mover.VelX(), ghost.mover.VelY() } };
		Vec2 velocity = way.velocity, stick = m_stick;
		way.points[way.count++] = ghost.at;
		const auto advance = [&](float dt) {
			stick = Turned(stick, m_stickTurnRadS * dt);
			const Vec2 before = std::exchange(velocity, Run(ghost.mover, stick, dt));
			ghost.at = ghost.at + (before + velocity) * (0.5f * dt);
			way.points[way.count++] = ghost.at;
		};
		if (left > 1e-4f) {
			for (int i = 0; i < kUntilHit; ++i) advance(left / kUntilHit);
			way.at = ghost.at;
			way.velocity = velocity;
		}
		for (int i = 0; i < kAfter; ++i) advance(kLookPastHitSec / kAfter);
		return way;
	}

	Path SaberStep::Onward(float sec) const
	{
		const auto way = WayOfStick({ m_body.at, m_run }, sec);
		return { .from = m_body, .to = way.at, .velocity = way.velocity, .sec = sec };
	}

	Forecast SaberStep::Foresee(Vec2 stick, float runMps, float dt) const
	{
		Forecast way;
		auto     mover = m_run;
		Vec2     at = m_body.at;
		for (auto& point : way.at) {
			stick = Turned(stick, m_stickTurnRadS * dt);
			const auto moved = mover.StepStrafe(0.0f, std::min(stick.Length(), 1.0f), runMps, stick.Heading(), dt, m_mover);
			const Vec2 free = at + Vec2{ moved.velX, moved.velY } * dt;
			at = m_fight.KeepApart(free);
			if (const Vec2 pushed = at - free; pushed.Length() > 1e-5f) {
				Vec2 velocity{ moved.velX, moved.velY };
				velocity = velocity - pushed * (std::min(0.0f, Dot(velocity, pushed)) / Dot(pushed, pushed));
				mover.SyncFromActual(at.x, at.y, velocity.x, velocity.y);
			}
			point = at;
			dt = Forecast::kStepSec;
		}
		return way;
	}

	// 0: the stick leads into the enemy. 1: past them, or away.
	float SaberStep::Past(Vec2 enemy, const Way& way) const
	{
		if (!Pushed()) return 0.0f;
		float nearest = m_ghost ? m_nearestM : 1e3f;
		for (std::size_t i = 0; i < way.count; ++i) nearest = std::min(nearest, (way.points[i] - enemy).Length());
		// A slow stick gets there later, unless it turns away.
		if (const Vec2 ahead = enemy - way.points[way.count - 1]; Dot(m_stick, ahead) > 0.0f) {
			nearest = std::min(nearest, std::abs(Dot(ahead, RightOf(m_stick.Heading()))) + kTurnsAwayM * std::abs(m_stickTurnRadS));
		}
		const float free = Smoothstep(kIntoM, kNearM, nearest);
		const Vec2  since = m_ghost ? m_began : m_body.at;
		const Vec2  goes = way.at - since, to = enemy - since;
		if (goes.Length() <= 0.05f || to.Length() <= 1e-3f) return free;
		return std::max(free, 1.0f - Smoothstep(0.0f, 0.35f, Dot(goes, to) / goes.Length() / to.Length()));
	}

	Path SaberStep::PathTo(Vec2 goal, Vec2 velocity, float left) const
	{
		Path path{ .from = m_body, .to = goal, .velocity = velocity, .sec = left };
		if (velocity.Length() >= 0.1f) return path;
		path.velocity = {};
		// Too fast for a stop this close: it would swing back. Then the body stands there earlier.
		const Vec2  way = goal - m_body.at;
		const float distance = way.Length();
		if (distance <= 1e-4f) return path;
		const float fast = Dot(m_body.velocity, way) / distance, slows = Dot(m_body.acceleration, way) / distance;
		if (0.4f * fast * left + 0.05f * slows * left * left > distance * 1.001f) {
			const float root = std::sqrt(std::max(0.0f, 0.16f * fast * fast + 0.2f * slows * distance));
			path.sec = std::clamp(2.0f * distance / std::max(0.4f * fast + root, 1e-3f), 1e-3f, left);
		}
		return path;
	}

	// To the distance of the slash, or alongside the enemy as far as the stick leads past them.
	Path SaberStep::PathPast(Vec2 enemy, const Way& way, float past, float stopM, float carryMps, float left) const
	{
		const Vec2  off = (m_ghost ? m_began : m_body.at) - enemy;
		const float distance = std::max(off.Length(), 1e-3f);
		const float near = std::min(kNearM, distance), far = std::max(near, stopM);
		const Vec2  passes = way.at - enemy;
		const float from = Lerp(std::clamp(distance, near, far), std::clamp(passes.Length(), near, far), past);
		const Vec2  out = Turned(off * (1.0f / distance), WrapPi(passes.Heading() - off.Heading()) * past);
		const Vec2  goal = enemy + out * from, go = goal - m_body.at;
		const float length = go.Length();
		const float fast = length > 1e-4f ? Dot(m_body.velocity, go) / length : m_body.velocity.Length();
		Vec2 velocity = Pushed() ? ClearOf(way.velocity * past, out, near / from) : way.velocity * past;
		if (velocity.Length() < carryMps && length > 1e-4f) velocity = go * (carryMps / length);
		return PathTo(goal, velocity.Limited(std::max(0.0f, 2.0f * length / left - fast)), left);
	}

	// `angle` is how far the enemy is off what the player points at.
	SaberStep::Reach SaberStep::ReachOf(const Strike& strike, std::size_t dummy, const Way& way, float left, float angle, Path& path, float& carryMps) const
	{
		const Vec2  enemy = m_fight.Dummies()[dummy].at, toEnemy = enemy - m_body.at;
		const float pull = kPullM * (1.0f + std::cos(angle)) / 2.0f;
		// A slash on its way may be too late to turn that far.
		if (m_ghost && std::abs(WrapPi(toEnemy.Heading() - m_heading)) > (strike.wholeBody ? 45.0f * kDeg : kTurnRadS * left / 1.5f)) return Reach::kNone;
		carryMps = 0.0f;
		if (strike.wholeBody) {
			const float need = toEnemy.Length() - strike.stopM;
			const float flies = strike.TravelAt(strike.hitSec).y - strike.TravelAt(strike.hitSec - left).y;
			path = PathTo(m_body.at + toEnemy.Limited(std::max(need, 0.0f)), {}, left);
			return need <= flies + strike.stretchM * (1.0f + std::cos(angle)) / 2.0f && (angle < 90.0f * kDeg || need <= pull) ? Reach::kStep : Reach::kNone;
		}
		const float past = Past(enemy, way);
		const float top = std::max(kTopMps, (m_ghost ? m_topMps : m_body.velocity.Length() + kFasterMps)) + 0.05f;
		for (const float carry : kCarries) for (const float further : { 0.0f, kLongerM }) {
			path = PathPast(enemy, way, past, strike.stopM + further, carry, left);
			carryMps = carry;
			// A stop on the way of the stick costs nothing, but a run past somebody is not held back.
			const Vec2  own = way.at - m_body.at;
			const float length = own.Length();
			const float along = length <= 1e-6f ? 0.0f : past > kRunOnAbove ? 1.0f : std::clamp(Dot(path.to - m_body.at, own) / (length * length), 0.0f, 1.0f);
			if ((path.to - m_body.at - own * along).Length() > pull) continue;
			bool fits = true;
			constexpr int kTests = 10;
			for (int i = 1; fits && i <= kTests; ++i) {
				const auto state = path.After(path.sec * static_cast<float>(i) / kTests * 0.9999f);
				fits = state.velocity.Length() <= top && state.acceleration.Length() <= kHardestMps2 * 1.02f;
			}
			if (fits) return Reach::kStep;
		}
		return past < 1.0f && Pushed() && (way.at - enemy).Length() <= strike.stopM ? Reach::kRun : Reach::kNone;
	}

	// Carry the previous world angle through the cut as the feet turn.
	void SaberStep::CarryCut(float left, float turn, float aim, float dt)
	{
		const float cut = Smoothstep(-0.18f, -0.04f, left) * (1.0f - Smoothstep(0.08f, 0.20f, left));
		const float carry = m_twist - cut * turn;
		m_twist = std::clamp(Lerp(carry, aim, Math::ExpAlpha(dt, Lerp(0.055f, 0.22f, cut))), -kTwist, kTwist);
	}

	// The normal mover already took the step. Only the upper body can reach toward an opponent.
	void SaberStep::Adapt(const Strike& strike, const Hands& hands, float turn)
	{
		constexpr float kAim = 22.0f * kDeg;
		const float left = strike.hitSec - m_fight.Sec();
		if (m_fight.Started()) {
			float best = 1e3f;
			for (std::size_t i = 0; i < SaberFight::kDummies; ++i) {
				const auto to = m_fight.Dummies()[i].at - m_body.at;
				const float angle = Between(to, Pushed() ? m_stick : Ahead(m_heading));
				if (angle > 55.0f * kDeg || to.Length() > strike.stopM + 1.1f) continue;
				const float score = to.Length() + 1.5f * angle;
				if (score < best) {
					best = score;
					m_target = static_cast<int>(i);
				}
			}
			// Let the legs load up under a stationary cut, without translating the player.
			m_plants = !Movement::HasActiveMoveInput(m_stick.Length()) && m_body.velocity.Length() < 0.12f;
			m_path = PathTo(m_body.at, {}, left);
			m_facing = m_heading;
		}
		if (Movement::HasActiveMoveInput(m_stick.Length())) m_plants = false;
		float aim = 0.0f;
		if (m_target >= 0) {
			const auto to = m_fight.Dummies()[static_cast<std::size_t>(m_target)].at - m_body.at;
			if (left < -0.10f || to.Length() > strike.stopM + 1.1f || (Pushed() && Dot(to, m_stick) <= 0.0f)) {
				m_target = -1;
			} else {
				aim = std::clamp(WrapPi(to.Heading() + strike.noseRad - m_heading), -kAim, kAim);
			}
		}
		CarryCut(left, turn, aim, hands.dt);
	}

	// Aim at the encounter along the player's own run. A passing cut turns across the stride
	// at the hips and shoulders. A change of mind ends the assist for the rest of the swing.
	SaberStep::Drive SaberStep::Guide(const Strike& strike, float dt)
	{
		constexpr float kStepM = 0.18f, kHips = 76.0f * kDeg;
		constexpr float kStopStep = 12.0f * kDeg, kStopTurn = 35.0f * kDeg;
		const float left = strike.hitSec - m_fight.Sec();
		const bool moving = Movement::HasActiveMoveInput(m_stick.Length());
		const bool starts = m_fight.Started();
		if (starts) {
			m_points = moving ? m_stick : Ahead(m_heading);
			m_stepLeftM = Pushed() ? kStepM : 0.0f;
			m_plants = !moving && m_body.velocity.Length() < 0.12f;
			m_path = PathTo(m_body.at, {}, left);
			m_facing = m_heading;
		}
		if (moving) m_plants = false;
		const float redirect = moving ? Between(m_stick, m_points) : 0.0f;
		if (left < -0.08f || redirect > kStopTurn) m_target = -1;
		if (!starts && m_target < 0) return {};
		if (m_target >= 0 && m_fight.HasTouched(static_cast<std::size_t>(m_target))) return { .heading = m_heading };

		// Update both predictions during wind-up. Never chase the dummy's recoil.
		const float ahead = std::max(0.0f, left + dt);
		const auto way = WayOfStick({ m_body.at, m_run }, ahead);
		const auto predictGap = [&](const Dummy& dummy) {
			const Vec2 to = dummy.at - m_body.at;
			const Vec2 run = way.at - m_body.at - dummy.speed * std::min(ahead, 0.25f);
			// A straight run stops at the dummy. A projection through its centre would turn the player backwards.
			const float along = Dot(to, run) / std::max(Dot(run, run), 1e-6f);
			if (along <= 0.0f) return to - run;
			const float side = (to - run * along).Length();
			if (side >= SaberFight::kApartM) return to - run;
			const float before = std::sqrt(SaberFight::kApartM * SaberFight::kApartM - side * side);
			return to - run.Limited(std::max(0.0f, along * run.Length() - before));
		};
		if (starts) {
			float best = 1e3f;
			for (std::size_t i = 0; i < SaberFight::kDummies; ++i) {
				const auto& dummy = m_fight.Dummies()[i];
				const auto angle = Between(dummy.at - m_body.at, m_points);
				const auto gap = predictGap(dummy).Length();
				if (angle > 65.0f * kDeg || gap > strike.stopM + 0.85f) continue;
				const float score = angle + std::abs(gap - strike.stopM);
				if (score < best) {
					best = score;
					m_target = static_cast<int>(i);
				}
			}
			if (m_target < 0) return {};
		}

		const auto& dummy = m_fight.Dummies()[static_cast<std::size_t>(m_target)];
		const Vec2 to = dummy.at - m_body.at;
		const Vec2 atHit = predictGap(dummy);
		// Lead the turn by a fraction of a stride. Aim farther ahead as contact approaches.
		const Vec2 aim = Lerp(to, atHit, std::min(1.0f, 0.14f / std::max(ahead, dt)));
		const float axis = moving ? m_stick.Heading() : m_points.Heading();
		const float turn = WrapPi(aim.Heading() + strike.noseRad - axis);
		const float hips = std::clamp(0.70f * turn, -kHips, kHips);
		const float shoulders = std::clamp(turn - hips, -kTwist, kTwist);
		m_facing = Math::Wrap2Pi(axis + hips);
		const float rate = Math::ExpAlpha(dt, 0.045f);
		const float delta = std::clamp(WrapPi(m_facing - m_heading) * rate, -8.0f * dt, 8.0f * dt);
		m_twist = Lerp(m_twist, shoulders, rate);
		Drive drive{ .heading = Math::Wrap2Pi(m_heading + delta) };

		// Spend the allowance only on a predicted shortfall while already closing.
		// Releasing or redirecting the stick cancels all unused distance immediately.
		if (!Pushed() || redirect > kStopStep || Dot(m_stick, to) <= 0.0f) m_stepLeftM = 0.0f;
		if (m_stepLeftM > 0.0f && left > 0.0f && Dot(m_body.velocity, to) > 0.0f && Dot(m_stick, atHit) > 0.0f) {
			const float need = std::clamp(atHit.Length() - strike.stopM, 0.0f, m_stepLeftM);
			const float pace = std::min(0.8f, 0.25f * m_body.velocity.Length()) * Smoothstep(0.0f, 0.08f, m_fight.Sec());
			drive.offset = atHit.Limited(std::min(need, pace * dt));
			m_stepLeftM = std::max(0.0f, m_stepLeftM - drive.offset.Length());
		}
		return drive;
	}

	void SaberStep::Choose(const Body& body, const Hands& hands)
	{
		// It moved by itself, or ran into somebody.
		if (!m_drives || (body.at - m_body.at).Length() > 1e-3f) {
			m_body = { body.at, body.velocity, ((body.velocity - m_body.velocity) * (1.0f / hands.dt)).Limited(20.0f) };
			m_run.SyncFromActual(body.at.x, body.at.y, body.velocity.x, body.velocity.y);
		}
		const float turn = WrapPi(body.heading - m_heading);
		m_heading = body.heading;
		m_finds = false;

		const auto* strike = m_fight.Current();
		const float sec = m_fight.Sec();
		const bool  started = strike && m_fight.Started();
		if (hands.style == kDynamic && strike && !hands.inAir) {
			m_choice = -1;
			if (m_target < 0) CarryCut(strike->hitSec - sec, turn, 0.0f, hands.dt);
			return;  // Guide already chose before the ordinary mover ran.
		}
		if (!strike || started) {
			m_ghost.reset();
			m_target = -1;
			m_steps = m_plants = false;
		}
		if (hands.style != kSteered) {
			m_choice = -1;
			if (hands.style == kAdaptive && strike && !hands.inAir) {
				Adapt(*strike, hands, turn);
			} else {
				m_twist = 0.0f;
			}
			return;
		}
		m_twist = 0.0f;
		const bool lands = strike && sec < strike->hitSec - 1e-4f;
		const bool seeks = lands && !started && !hands.inAir && m_target < 0 && (!strike->wholeBody || sec < strike->takeoffSec);
		if (Pushed()) {
			m_points = m_stick;
			m_lookedYaw = hands.cameraYaw;
		} else if (std::abs(WrapPi(hands.cameraYaw - m_lookedYaw)) > kLooksAwayRad) {
			m_points = Ahead(hands.cameraYaw);
		}
		if (!lands || started || seeks) {
			const auto& of = lands ? *strike : m_fight.Next();
			const float left = lands ? of.hitSec - sec : of.hitSec;
			if (!lands) m_ghost.reset();
			const auto way = WayOfStick(m_ghost.value_or(Ghost{ m_body.at, m_run }), left);

			int   best = -1;
			Reach reach = Reach::kNone;
			Path  path{};
			float carry = 0.0f, lowest = 1e3f;
			for (std::size_t i = 0; i < SaberFight::kDummies; ++i) {
				const Vec2  to = m_fight.Dummies()[i].at - m_body.at;
				const bool  same = static_cast<int>(i) == m_choice;
				const float sees = of.stopM + kPullM + kSeesBeyondM + (of.wholeBody ? of.TravelAt(of.hitSec).y : 0.0f);
				if (to.Length() > sees) continue;
				// At rest whoever the camera is on counts as much as whoever the stick led to.
				const float angle = Pushed() ? Between(to, m_points) : std::min(Between(to, m_points), Between(to, Ahead(hands.cameraYaw)));
				if (!Pushed() && angle > kMeansRad) continue;
				Path        there{};
				float       with = 0.0f;
				const auto  gets = ReachOf(of, i, way, left, angle, there, with);
				// A heavy move is for somebody about as far away as it flies.
				const float off = of.wholeBody ? std::abs(to.Length() - of.stopM - of.TravelAt(of.hitSec).y) : to.Length();
				const float score = angle / kAngleRad + off / kDistanceM - (same ? kStays : 0.0f) + (gets == Reach::kNone ? 1.0f : 0.0f);
				if (score >= lowest) continue;
				lowest = score;
				best = static_cast<int>(i);
				reach = gets;
				path = there;
				carry = with;
			}
			// A slash into the air becomes a step as soon as one gets there, at the one it was meant for.
			const bool takes = reach != Reach::kNone && (started || (seeks && (m_choice < 0 || m_choice == best)));
			if (!lands || started || takes) m_choice = best;
			if (takes) {
				m_target = best;
				m_finds = !started;
				m_enemy = m_fight.Dummies()[static_cast<std::size_t>(best)].at;
				if (!Pushed()) {  // It stays with them when they walk.
					m_points = m_enemy - m_body.at;
					m_lookedYaw = hands.cameraYaw;
				}
				m_steps = reach == Reach::kStep;
				m_plants = m_steps && !strike->wholeBody && Past(m_enemy, way) < 0.5f;
				m_path = path;
				m_carryMps = carry;
				TurnTo(*strike, (m_enemy - (m_steps ? path.to : way.at)).Heading() + strike->noseRad);
			} else if (started) {
				Attempt(*strike);
			}
		}
		if (started) {
			m_topMps = std::max(kTopMps, m_body.velocity.Length() + kFasterMps);
			m_takeoffMps = m_body.velocity;
			m_flight = 1.0f;
			Haunt();
		} else if (lands && m_ghost) {
			if (m_stickJumped) {
				m_run.SyncFromActual(m_body.at.x, m_body.at.y, m_body.velocity.x, m_body.velocity.y);
				Haunt();
			}
			const Vec2 before{ m_ghost->mover.VelX(), m_ghost->mover.VelY() };
			m_ghost->at = m_ghost->at + (before + Run(m_ghost->mover, m_stick, hands.dt)) * (0.5f * hands.dt);
		}
		if (m_ghost && m_target >= 0) m_nearestM = std::min(m_nearestM, (m_ghost->at - m_enemy).Length());
	}

	// Nobody in reach. With the stick out the run goes on under the slash, else a short step says who was meant.
	void SaberStep::Attempt(const Strike& strike)
	{
		const bool pushed = Pushed();
		Vec2 way = m_points;
		float length = 0.0f;
		if (m_choice >= 0 && !pushed) {
			way = m_fight.Dummies()[static_cast<std::size_t>(m_choice)].at - m_body.at;
			const float need = std::max(way.Length() - strike.stopM, 0.0f);
			// As far as the limits allow, less and less so the further away they are.
			const float longest = std::min(kPullM, kHardestMps2 * strike.hitSec * strike.hitSec / 5.8f);
			const float shortest = std::min(kTryM, longest);
			length = std::min(need, Lerp(longest, shortest, std::clamp(need - longest, 0.0f, 1.0f)));
		}
		if (strike.wholeBody) length = strike.TravelAt(strike.hitSec).y;
		way = way * (1.0f / way.Length());
		TurnTo(strike, way.Heading() + strike.noseRad);
		// A stop from a run is a matter of the mover.
		m_steps = strike.wholeBody || (!pushed && (length > 0.0f || m_body.velocity.Length() < 1.0f));
		m_plants = m_steps && !strike.wholeBody;
		m_path = PathTo(m_body.at + way * length, {}, strike.hitSec);
	}

	void SaberStep::TurnTo(const Strike& strike, float facing)
	{
		m_facing = Math::Wrap2Pi(facing);
		m_owedRad = WrapPi(m_heading - m_facing);
		m_turnFromSec = m_fight.Sec();
		const float usual = std::min(0.75f * strike.hitSec, 0.30f), most = strike.wholeBody ? strike.takeoffSec : strike.hitSec;
		m_turnSec = std::min(std::clamp(1.5f * std::abs(m_owedRad) / kTurnRadS, usual, most), std::max(0.05f, strike.hitSec - m_fight.Sec()));
	}

	float SaberStep::Turn(const Strike& strike, Vec2 at, float dt)
	{
		const float sec = m_fight.Sec();
		if (m_target >= 0 && m_steps && sec < strike.hitSec) {
			// What is left of the turn takes up a change of the goal, so that the body does not twitch.
			const float before = std::exchange(m_facing, Math::Wrap2Pi((m_enemy - m_path.to).Heading() + strike.noseRad));
			m_owedRad -= WrapPi(m_facing - before);
		}
		// Toward where the enemy will be, and in the end toward where they are.
		const float now = m_target >= 0 ? (m_enemy - at).Heading() + strike.noseRad : m_facing;
		const float done = Smoothstep(0.0f, m_turnSec, sec - m_turnFromSec);
		const float wanted = m_facing + WrapPi(now - m_facing) * done + m_owedRad * (1.0f - done);
		const float most = (strike.wholeBody && sec > strike.takeoffSec ? kAirTurnRadS : kTurnMostRadS) * dt;
		return Math::Wrap2Pi(m_heading + std::clamp(WrapPi(wanted - m_heading), -most, most));
	}

	SaberStep::Drive SaberStep::Move(const Hands& hands)
	{
		// A new attack chooses its own path. Keep the previous choice for tie-breaking only.
		if (m_fight.Started()) {
			m_target = -1;
			m_steps = m_plants = false;
		}
		TrackStick(hands);
		const auto* strike = m_fight.Current();
		const float dt = hands.dt;
		m_drives = hands.style == kSteered && strike && !hands.inAir;  // Nobody steers a jump.
		if (!m_drives) {
			m_ghost.reset();
			if (hands.style == kDynamic && strike && !hands.inAir) return Guide(*strike, dt);
			if (hands.style != kAdaptive || !strike || hands.inAir) {
				m_target = -1;
				m_steps = m_plants = false;
			}
			return {};
		}
		const float sec = m_fight.Sec(), before = sec - dt;
		// A slash that starts in this frame is not on its way yet. Who stands planted waits for it.
		const bool starts = m_fight.Started();
		// A slash into the air holds nobody who wants to run.
		if (!starts && m_target < 0 && !strike->wholeBody && Pushed()) m_steps = m_plants = false;
		if (!starts && m_target >= 0 && !m_fight.HasTouched(static_cast<std::size_t>(m_target))) {
			const bool frozen = m_plants && strike->hitSec - before <= kFreezeSec;
			if (!frozen && before < strike->hitSec) m_enemy = m_fight.Dummies()[static_cast<std::size_t>(m_target)].at;
		}

		Path::State next = m_body;
		if (!starts && m_steps && strike->wholeBody && before < strike->freeSec - 1e-4f) {
			next = Fly(*strike, before, dt);
		} else if (!starts && m_steps && !strike->wholeBody && before < strike->hitSec - 1e-4f) {
			next = Step(*strike, strike->hitSec - before, dt);
		} else {
			if (m_plants && !starts) {
				const bool passes = m_target >= 0 && Past(m_enemy, WayOfStick({ m_body.at, m_run }, 0.0f)) > kRunOnAbove;
				m_plants = !passes && before < strike->nextSec + kPlantedSec;
			}
			Vec2 velocity = Run(m_run, m_stick, dt);
			if (m_plants) velocity = {};
			else if (!starts && m_target >= 0) velocity = KeepOff(velocity, dt);
			if (m_plants || m_target >= 0) velocity = m_body.velocity + (velocity - m_body.velocity).Limited(kHardestMps2 * dt);
			next = { m_body.at + velocity * dt, velocity, ((velocity - m_body.velocity) * (1.0f / dt)).Limited(20.0f) };
		}
		if (m_target >= 0 && before < strike->hitSec - 1e-4f) {
			const Vec2  off = next.at - m_enemy;
			const float distance = std::max(off.Length(), 1e-3f), closes = std::max(0.0f, -Dot(next.velocity, off) / distance);
			m_holdM = std::clamp(distance - closes * closes / (2.0f * kSoftMps2), std::min(kNearM, distance), std::max(strike->stopM, std::min(kNearM, distance)));
		}
		if ((next.velocity - Vec2{ m_run.VelX(), m_run.VelY() }).Length() > 1e-3f) {
			m_run.SyncFromActual(next.at.x, next.at.y, next.velocity.x, next.velocity.y);
		}
		Drive drive{ .velocity = (next.at - m_body.at) * (1.0f / dt) };
		m_body = next;
		if (starts) drive.heading = m_heading;
		else if (sec <= std::max(strike->hitSec + kFaceAfterHitSec, strike->wholeBody ? strike->freeSec : 0.0f)) drive.heading = Turn(*strike, next.at, dt);
		return drive;
	}

	Path::State SaberStep::Step(const Strike& strike, float left, float dt)
	{
		if (m_target < 0 || (m_plants && left <= kFreezeSec)) {
			m_path = PathTo(m_path.to, m_path.velocity, left);
		} else {
			const auto  way = WayOfStick(m_ghost.value_or(Ghost{ m_body.at, m_run }), left);
			const float past = Past(m_enemy, way);
			m_path = PathPast(m_enemy, way, past, strike.stopM, m_carryMps, left);
			// A step in the middle does not change its feet for a thumb that trembles.
			if (left > kFreezeSec) m_plants = m_plants ? past < kRunOnAbove || m_path.velocity.Length() < kStandsMps : past < kPlantBelow;
		}
		auto next = m_path.sec > dt ? m_path.After(dt) : Path::State{ m_path.to, m_path.velocity, {} };
		// The enemy moved, or somebody was in the way: no further and no faster than a body can.
		const Vec2 meant = m_body.at + (m_body.velocity + next.velocity) * (0.5f * dt);
		if ((next.velocity - m_body.velocity).Length() > kHardestMps2 * dt || next.velocity.Length() > m_topMps ||
			(next.at - meant).Length() > 0.6f * kHardestMps2 * dt * dt) {
			const Vec2 velocity = (m_body.velocity + (next.velocity - m_body.velocity).Limited(kHardestMps2 * dt)).Limited(m_topMps);
			next = { m_body.at + (m_body.velocity + velocity) * (0.5f * dt), velocity, (velocity - m_body.velocity) * (1.0f / dt) };
		}
		return next;
	}

	// A heavy move keeps the travel of its clip, made longer or shorter. The flight gives way first, the steps before it half as much.
	Path::State SaberStep::Fly(const Strike& strike, float before, float dt)
	{
		const auto gone = [&](float sec) { return strike.TravelAt(sec).y; };
		float own = (gone(before + dt) - gone(before)) / dt;
		const Vec2  way = m_target >= 0 ? m_enemy - m_body.at : m_path.to - m_body.at;
		const float need = std::max(0.0f, way.Length() - (m_target >= 0 ? strike.stopM : 0.0f));
		if (before < strike.hitSec - 1e-4f) {
			const bool  grounded = before < strike.takeoffSec - 1e-4f;
			const float steps = std::max(0.0f, gone(strike.takeoffSec) - gone(before));
			const float flies = std::max(1e-3f, gone(strike.hitSec) - gone(std::max(before, strike.takeoffSec)));
			float share = (need - steps) / flies;
			if (share < 0.5f) share = need / (2.0f * steps + flies);
			if (share <= 1.0f) own *= grounded ? std::min(1.0f, 2.0f * share) : share;
			else if (!grounded) own += std::min((need - steps - flies) / (strike.hitSec - before), strike.stretchM / (strike.hitSec - strike.takeoffSec));
			m_flight = std::min(1.0f, share);
			if (m_target >= 0) m_path.to = m_enemy - way.Limited(strike.stopM);
		} else {
			own *= m_flight;
		}
		const Vec2 clip = (way.Length() > 1e-3f && before < strike.hitSec ? way * (1.0f / way.Length()) : Ahead(m_heading)) * own;
		const Vec2 velocity = Lerp(m_takeoffMps, clip, Smoothstep(0.0f, strike.blendSec, before + dt));
		return { m_body.at + velocity * dt, velocity, (velocity - m_body.velocity) * (1.0f / dt) };
	}

	// Who pushes into the enemy leans on a spring instead of a wall. Who passes may come as near as anybody.
	Vec2 SaberStep::KeepOff(Vec2 velocity, float dt) const
	{
		const auto& enemy = m_fight.Dummies()[static_cast<std::size_t>(m_target)];
		const Vec2  off = m_body.at - enemy.at;
		const float distance = std::max(off.Length(), 1e-3f);
		const float into = Dot(enemy.speed - velocity, off) / distance;
		const float past = Past(enemy.at, WayOfStick({ m_body.at, m_run }, 0.0f));
		const float near = Lerp(m_holdM, std::min(m_holdM, kNearM), past);
		const float most = std::sqrt(2.0f * kSoftMps2 * std::max(0.0f, distance - near));
		return into > most ? m_body.velocity + (velocity + off * ((into - most) / distance) - m_body.velocity).Limited(kHardestMps2 * dt) : velocity;
	}
}
