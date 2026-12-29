#include "Movement/SaberAssist.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace OSF::Locomotion::Movement
{
	using namespace Math;

	namespace
	{
		constexpr float kDeg = kDegToRad;
		constexpr float kPushed = 0.25f;  // Of the stick.

		// What a step may do. Starfield's own lunges reach 5.7 m/s and 38 m/s^2.
		constexpr float kTopMps = 6.5f, kFasterMps = 0.5f;
		constexpr float kHardestMps2 = 45.0f;
		constexpr float kLongerM = 0.10f;  // The blade reaches this much further than the stop of a cut.
		constexpr float kCarries[]{ 0.0f, 1.25f, 2.5f, 3.75f };
		constexpr float kFollowsRate = 22.0f;  // How soon the run takes the way of the stick, in 1/s. Genesis turns in 0.1 to 0.2 s.
		constexpr float kFreezeSec = 0.13f;  // From when the front foot stands until the hit, a planted step holds its goal.
		constexpr float kPlantedSec = 0.05f; // After the moment the next cut may start.

		// The stick means the enemy if it leads closer to them than the first distance, and past them from the second on.
		// Movement keys only point in eight directions, so a run at somebody is rarely exact. It must not end there.
		constexpr float kIntoM = 0.15f, kPastM = 0.45f;
		constexpr float kNearerM = 0.10f;  // No step leads closer to an enemy than this much below the stop of the cut.
		constexpr float kBacksM = 0.50f;   // Who is closer already steps back this far at most. Bodies touch at about 0.65 m.
		constexpr float kBacksPushedM = 0.10f;  // With the stick into the enemy. More feels like a shove.
		constexpr float kReachesM = 1.40f;  // Who runs past may stay this far out. In play, nearly every steered cut still hit there.
		constexpr float kLookPastHitSec = 0.40f;
		constexpr float kTurnsAwayM = 0.45f;  // For each rad/s of the stick.
		constexpr float kPlantBelow = 0.35f, kRunOnAbove = 0.65f;  // Of Past().
		constexpr float kStandsMps = 1.5f;  // Slower than this at the hit, nobody runs on.
		constexpr float kStepsMps = 0.4f;   // Slower than this, the feet stay.

		// Choice: 45 degrees off, 3 m away and out of reach count the same. The one before keeps half of that ahead.
		constexpr float kAngleRad = 45.0f * kDeg, kDistanceM = 3.0f, kStays = 0.5f;
		constexpr float kSeesBeyondM = 1.0f;
		constexpr float kLooksAwayRad = 20.0f * kDeg, kMeansRad = 75.0f * kDeg;  // Without the stick.
		constexpr float kForgetSec = 1.0f;

		constexpr float kSoftMps2 = 30.0f;  // Braking before a body.
		constexpr float kTurnMost = 18.0f / 14.0f;  // Of Feel::turnRadS.
		constexpr float kLetsGoRad = 90.0f * kDeg, kLostRad = 150.0f * kDeg;  // Off the way of the body.
		constexpr float kStickCircleRadS = 6.0f;  // A stick that turns faster has jumped.
		constexpr float kAsksRadS = 1.0f;  // A slower turn is too small to tell whether the game follows.

		constexpr float kLagSec = 0.06f;      // How far the capsule may trail behind its commands.
		constexpr float kDriftSec = 0.05f;    // To take over a small difference.
		constexpr float kHeldBackM = 0.15f;   // A larger one means that something is in the way.
		constexpr float kHeldBackRate = 16.0f;

		// Where an enemy who walks will be. Few keep going for long, and nobody walks through the player.
		constexpr float kKeepsGoingSec = 0.25f, kTouchM = 0.70f;

		[[nodiscard]] float NearestM(const SaberCut& cut) noexcept { return cut.stopM - kNearerM; }

		[[nodiscard]] Vec2 Foreseen(const SaberAssist::Enemy& enemy, Vec2 player, float left) noexcept
		{
			const Vec2  way = enemy.velocity * (kKeepsGoingSec * (1.0f - std::exp(-std::max(left, 0.0f) / kKeepsGoingSec)));
			const Vec2  to = player - enemy.at;
			const float distance = std::max(to.Length(), 1e-3f);
			const float closes = Dot(way, to) / distance, most = std::max(0.0f, distance - kTouchM);
			return enemy.at + (closes > most ? way * (most / closes) : way);
		}

		// Which way from the enemy a speed may point without leading closer than `share` of the present distance.
		[[nodiscard]] Vec2 ClearOf(Vec2 velocity, Vec2 out, float share) noexcept
		{
			const float side = out.x * velocity.y - out.y * velocity.x >= 0.0f ? 1.0f : -1.0f;
			const Vec2  tangent{ -out.y * side, out.x * side };
			const float lean = std::atan2(-Dot(velocity, out), std::abs(Dot(velocity, tangent)));
			const float most = std::acos(std::clamp(share, 0.0f, 1.0f));
			return lean <= most ? velocity : (tangent * std::cos(most) - out * std::sin(most)) * velocity.Length();
		}

		[[nodiscard]] const SaberAssist::Enemy* Find(std::span<const SaberAssist::Enemy> enemies, std::uint32_t id) noexcept
		{
			const auto it = id ? std::ranges::find(enemies, id, &SaberAssist::Enemy::id) : enemies.end();
			return it != enemies.end() ? &*it : nullptr;
		}
	}

	// Outside of cuts a turn has weight. In a fight it would brake the run each time the player changes direction.
	SmoothMover::Config SaberAssist::InFight(SmoothMover::Config mover) noexcept
	{
		const auto& ground = mover.surface;
		mover.accelRate = kFollowsRate;
		mover.lateralFrictionRate = kFollowsRate * ground.turn;
		mover.maxStartAccelMps2 = mover.maxExitAccelMps2 = kHardestMps2 * ground.accel;
		mover.maxLateralDecelMps2 = mover.reversalBrakeDecelMps2 = kHardestMps2 * ground.turn;
		return mover;
	}

	SaberAssist::Legs SaberAssist::LegsFor(Vec2 velocity, float heading, bool walks) noexcept
	{
		constexpr float kWalksBelowMps = 2.4f;
		const float speed = velocity.Length();
		return {
			.stick = walks && speed > 0.0f ? Turned(velocity * (1.0f / speed), -heading) : Vec2{},
			.walk = speed < kWalksBelowMps,
		};
	}

	void SaberAssist::Start(const SaberCut& cut, float sec) noexcept
	{
		++m_cuts;
		m_cut = &cut;
		m_sec = sec;
		m_starts = true;
	}

	void SaberAssist::Stop() noexcept
	{
		m_cut = nullptr;
		m_target = 0;
		m_steps = m_plants = m_starts = false;
		m_ghost.reset();
		m_trail = {};
		m_restSec = 0.0f;
	}

	bool SaberAssist::Pushed() const noexcept { return m_stick.Length() > kPushed; }

	void SaberAssist::TrackStick(const Input& in)
	{
		const auto  before = std::exchange(m_ownStick, in.stick);
		const bool  wasPushed = before.Length() > kPushed, isPushed = m_ownStick.Length() > kPushed;
		const float turned = wasPushed && isPushed ? WrapPi(m_ownStick.Heading() - before.Heading()) / in.dt : 0.0f;
		m_stickJumped = wasPushed != isPushed || std::abs(turned) >= kStickCircleRadS;
		m_runMps = in.runMps;
		m_stickTurnRadS += ((m_stickJumped ? 0.0f : turned) - m_stickTurnRadS) * (1.0f - std::exp(-in.dt / 0.08f));
		m_stick = m_cut ? Around(m_ownStick, in.enemies) : m_ownStick;
		m_cameraYaw = in.cameraYaw;
		if (m_feel.byCamera) {
			m_pointsTo = Ahead(in.cameraYaw);
		} else if (Pushed()) {
			m_pointsTo = m_stick;
			m_lookedYaw = in.cameraYaw;
		} else if (!m_looked || std::abs(WrapPi(in.cameraYaw - m_lookedYaw)) > kLooksAwayRad) {
			m_pointsTo = Ahead(in.cameraYaw);
		}
		m_looked = true;
	}

	// The stick of somebody who runs around an enemy leads a little inward, or a held key would carry them off.
	Vec2 SaberAssist::Around(Vec2 stick, std::span<const Enemy> enemies) const
	{
		const auto* around = Find(enemies, m_target ? m_target : m_choice);
		if (!around || stick.Length() <= kPushed) return stick;
		const Vec2  way = around->at - m_body.at;
		const float beside = WrapPi(stick.Heading() - way.Heading()), distance = way.Length();
		const bool  circles = -m_stickTurnRadS * std::copysign(1.0f, beside) > 1.0f;
		// The camera trails a circle, so a key held sideways points up to 125 degrees off. Back and aside, 135, stays a retreat.
		if (!circles || distance > 2.6f || std::abs(beside) < 50.0f * kDeg || std::abs(beside) > 130.0f * kDeg) return stick;
		const float most = std::clamp(60.0f - 40.0f * (distance - 1.3f), 45.0f, 60.0f) * kDeg;
		return Ahead(way.Heading() + std::copysign(std::min(std::abs(beside), most), beside)) * stick.Length();
	}

	void SaberAssist::FollowCapsule(const Input& in)
	{
		auto& [points, count, sec] = m_trail;
		sec += in.dt;
		if (count == points.size() || (count > 3 && sec - points[0].sec > kLagSec)) {
			std::shift_left(points.begin(), points.begin() + count, 1);
			--count;
		}
		points[count++] = { m_body.at, in.at, sec };

		Vec2 off = in.at - points[0].meant;
		for (std::size_t i = 1; i < count; ++i) {
			const Vec2  from = points[i - 1].meant, way = points[i].meant - from;
			const float along = std::clamp(Dot(in.at - from, way) / std::max(Dot(way, way), 1e-9f), 0.0f, 1.0f);
			if (const Vec2 there = in.at - from - way * along; there.Length() < off.Length()) off = there;
		}
		const Vec2 shift = off * (1.0f - std::exp(-in.dt / kDriftSec));
		m_body.at = m_body.at + shift;
		for (std::size_t i = 0; i < count; ++i) points[i].meant = points[i].meant + shift;
		if (off.Length() <= kHeldBackM || count < 2) return;
		const Vec2 real = (in.at - points[0].real) * (1.0f / (sec - points[0].sec));
		m_body.velocity = m_body.velocity + (real - m_body.velocity) * std::min(1.0f, kHeldBackRate * in.dt);
		m_body.acceleration = {};
		m_run.SyncFromActual(m_body.at.x, m_body.at.y, m_body.velocity.x, m_body.velocity.y);
	}

	Vec2 SaberAssist::Run(SmoothMover& mover, Vec2 stick, float dt) const
	{
		const auto moved = mover.StepStrafe(0.0f, std::min(stick.Length(), 1.0f), m_runMps, stick.Heading(), dt, m_mover);
		return { moved.velX, moved.velY };
	}

	void SaberAssist::Haunt()
	{
		m_began = m_body.at;
		m_ghost = Ghost{ m_body.at, m_run };
		m_nearestM = 1e3f;
	}

	SaberAssist::Way SaberAssist::WayOfStick(Ghost ghost, float left) const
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

	// 0: the stick leads into the enemy. 1: past them, or away.
	float SaberAssist::Past(Vec2 enemy, const Way& way) const
	{
		if (!Pushed()) return 0.0f;
		float nearest = m_ghost ? m_nearestM : 1e3f;
		for (std::size_t i = 0; i < way.count; ++i) nearest = std::min(nearest, (way.points[i] - enemy).Length());
		// A slow stick gets there later, unless it turns away.
		if (const Vec2 ahead = enemy - way.points[way.count - 1]; Dot(m_stick, ahead) > 0.0f) {
			nearest = std::min(nearest, std::abs(Dot(ahead, RightOf(m_stick.Heading()))) + kTurnsAwayM * std::abs(m_stickTurnRadS));
		}
		const float free = Smoothstep(kIntoM, kPastM, nearest);
		const Vec2  since = m_ghost ? m_began : m_body.at;
		const Vec2  goes = way.at - since, to = enemy - since;
		if (goes.Length() <= 0.05f || to.Length() <= 1e-3f) return free;
		return std::max(free, 1.0f - Smoothstep(0.0f, 0.35f, Dot(goes, to) / goes.Length() / to.Length()));
	}

	StepPath SaberAssist::PathTo(Vec2 goal, Vec2 velocity, float left) const
	{
		StepPath path{ .from = m_body, .to = goal, .velocity = velocity, .sec = left };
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

	// To the distance of the cut, or alongside the enemy as far as the stick leads past them.
	StepPath SaberAssist::PathPast(Vec2 enemy, const Way& way, float past, float stopM, float carryMps, float left) const
	{
		const Vec2  off = (m_ghost ? m_began : m_body.at) - enemy;
		const float distance = std::max(off.Length(), 1e-3f);
		const float backs = Pushed() ? std::lerp(kBacksPushedM, kBacksM, past) : kBacksM;
		const float near = std::min(NearestM(*m_cut), distance + backs), far = std::max(near, stopM);
		const Vec2  passes = way.at - enemy;
		const float from = std::lerp(std::clamp(distance, near, far), std::clamp(passes.Length(), near, std::max(far, kReachesM)), past);
		const Vec2  out = Turned(off * (1.0f / distance), WrapPi(passes.Heading() - off.Heading()) * past);
		const Vec2  goal = enemy + out * from, go = goal - m_body.at;
		const float length = go.Length();
		const float fast = length > 1e-4f ? Dot(m_body.velocity, go) / length : m_body.velocity.Length();
		Vec2 velocity = Pushed() ? ClearOf(way.velocity * past, out, near / from) : way.velocity * past;
		if (velocity.Length() < carryMps && length > 1e-4f) velocity = go * (carryMps / length);
		return PathTo(goal, velocity.Limited(std::max(0.0f, 2.0f * length / left - fast)), left);
	}

	// `angle` is how far the enemy is off what the player points at.
	SaberAssist::Reach SaberAssist::ReachOf(Vec2 enemy, const Way& way, float left, float angle, StepPath& path, float& carryMps, float& shortM) const
	{
		shortM = 0.0f;
		// A cut on its way may be too late to turn that far.
		if (m_ghost && std::abs(WrapPi((enemy - m_body.at).Heading() - m_heading)) > m_feel.turnRadS * left / 1.5f && m_feel.facesM <= 0.0f) return Reach::kNone;
		if (m_feel.pullM <= 0.0f) return (way.at - enemy).Length() <= std::max(m_cut->stopM, m_feel.facesM) ? Reach::kRun : Reach::kNone;
		const float pull = m_feel.pullM * (1.0f + std::cos(angle)) / 2.0f;
		const float past = Past(enemy, way);
		const float top = std::max(kTopMps, m_ghost ? m_topMps : m_body.velocity.Length() + kFasterMps) + 0.05f;
		for (const float carry : kCarries) {
			for (const float further : { 0.0f, kLongerM }) {
				path = PathPast(enemy, way, past, m_cut->stopM + further, carry, left);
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
		}
		const float distance = (way.at - enemy).Length();
		if (distance > m_feel.facesM) return past < 1.0f && Pushed() && distance <= m_cut->stopM ? Reach::kRun : Reach::kNone;
		if (Pushed()) return Reach::kRun;
		// As close as the pull goes.
		shortM = std::max(0.0f, (m_body.at - enemy).Length() - m_cut->stopM - 0.98f * pull);
		carryMps = 0.0f;
		path = PathPast(enemy, way, past, m_cut->stopM + shortM, 0.0f, left);
		return Reach::kStep;
	}

	// Whom the cut is for. One that began into the air still finds somebody on its way.
	void SaberAssist::Choose(const Input& in)
	{
		const bool starts = std::exchange(m_starts, false);
		if (starts) {
			m_ghost.reset();
			m_target = 0;
			m_steps = m_plants = false;
		}
		const float left = m_cut->hitSec - m_sec;
		if (left <= 1e-4f || (!starts && m_target)) return;

		const auto way = WayOfStick(m_ghost.value_or(Ghost{ m_body.at, m_run }), left);
		std::uint32_t best = 0;
		Reach         reach = Reach::kNone;
		StepPath      path{};
		Vec2          at{};
		float         carry = 0.0f, ends = 0.0f, lowest = 1e3f;
		for (const auto& enemy : in.enemies) {
			const Vec2 to = enemy.at - m_body.at;
			if (to.Length() > m_cut->stopM + std::max(m_feel.pullM, m_feel.facesM - m_cut->stopM) + kSeesBeyondM) continue;
			// At rest whoever the camera is on counts as much as whoever the stick led to.
			const float angle = Pushed() ? Between(to, m_pointsTo) : std::min(Between(to, m_pointsTo), Between(to, Ahead(in.cameraYaw)));
			if (angle > (Pushed() ? m_feel.aimRad : std::min(kMeansRad, m_feel.aimRad))) continue;
			StepPath    there{};
			float       with = 0.0f, shorter = 0.0f;
			const Vec2  meets = Foreseen(enemy, m_body.at, left);
			const auto  gets = ReachOf(meets, way, left, angle, there, with, shorter);
			const float score = angle / kAngleRad + to.Length() / kDistanceM - (enemy.id == m_choice ? kStays : 0.0f) + (gets == Reach::kNone ? 1.0f : 0.0f);
			if (score >= lowest) continue;
			lowest = score;
			best = enemy.id;
			at = meets;
			reach = gets;
			path = there;
			carry = with;
			ends = shorter;
		}
		// On its way it only becomes a step at the one it was meant for.
		const bool takes = reach != Reach::kNone && (starts || !m_choice || m_choice == best);
		if (starts || takes) m_choice = best;
		if (takes) {
			m_target = best;
			m_enemy = at;
			m_takenSec = m_sec;
			m_turnedRad = m_heldSec = m_askedRad = 0.0f;
			if (!Pushed()) {  // It stays with them when they walk.
				m_pointsTo = m_enemy - m_body.at;
				m_lookedYaw = in.cameraYaw;
			}
			m_steps = reach == Reach::kStep;
			m_plants = m_steps && Past(m_enemy, way) < 0.5f;
			m_path = path;
			m_carryMps = carry;
			m_shortM = ends;
			TurnTo((m_enemy - (m_steps ? path.to : way.at)).Heading() + m_cut->noseRad);
		} else if (starts) {
			Attempt(in);
		}
		if (starts) {
			m_topMps = std::max(kTopMps, m_body.velocity.Length() + kFasterMps);
			Haunt();
		}
	}

	// Nobody in reach. With the stick out the run goes on under the cut, else a short step says who was meant.
	void SaberAssist::Attempt(const Input& in)
	{
		const bool pushed = Pushed();
		const float left = m_cut->hitSec - m_sec;
		Vec2  way = m_pointsTo;
		float length = 0.0f;
		if (const auto* meant = pushed ? nullptr : Find(in.enemies, m_choice)) {
			way = meant->at - m_body.at;
			const float need = std::max(way.Length() - m_cut->stopM, 0.0f);
			// As far as the limits allow, less and less so the further away they are.
			const float longest = std::min(m_feel.pullM, kHardestMps2 * left * left / 5.8f);
			const float shortest = std::min(m_feel.triesM, longest);
			length = std::min(need, std::lerp(longest, shortest, std::clamp(need - longest, 0.0f, 1.0f)));
		}
		way = way * (1.0f / std::max(way.Length(), 1e-3f));
		TurnTo(way.Heading() + m_cut->noseRad);
		// A stop from a run is a matter of the mover.
		m_steps = m_plants = !pushed && (length > 0.0f || m_body.velocity.Length() < 1.0f);
		m_path = PathTo(m_body.at + way * length, {}, left);
	}

	void SaberAssist::TurnTo(float facing)
	{
		m_facing = Wrap2Pi(facing);
		m_owedRad = WrapPi(m_heading - m_facing);
		m_turnFromSec = m_sec;
		const float usual = std::min(0.75f * m_cut->hitSec, 0.30f);
		m_turnSec = std::min(std::clamp(1.5f * std::abs(m_owedRad) / m_feel.turnRadS, usual, m_cut->hitSec), std::max(0.05f, m_cut->hitSec - m_sec));
	}

	float SaberAssist::Turn(const StepPath::State& to, float dt)
	{
		if (m_target && m_steps && m_sec < m_cut->hitSec) {
			// What is left of the turn takes up a change of the goal, so that the body does not twitch.
			const float before = std::exchange(m_facing, Wrap2Pi((m_enemy - m_path.to).Heading() + m_cut->noseRad));
			m_owedRad -= WrapPi(m_facing - before);
		} else if (!m_target && m_feel.byCamera) {
			const float before = std::exchange(m_facing, Wrap2Pi(m_cameraYaw + m_cut->noseRad));
			m_owedRad -= WrapPi(m_facing - before);
		}
		// Toward where the enemy will be, and in the end toward where they are.
		const float now = m_target ? (m_enemy - to.at).Heading() + m_cut->noseRad : m_facing;
		const float done = Smoothstep(0.0f, m_turnSec, m_sec - m_turnFromSec);
		float       wanted = m_facing + WrapPi(now - m_facing) * done + m_owedRad * (1.0f - done);
		if (Pushed() && !m_plants && !m_feel.byCamera && m_feel.twistRad < kPi) {
			// Whoever falls behind is let go, or the body would flip as they cross its back.
			const float way = to.velocity.Heading(), off = WrapPi(wanted - way);
			const float share = Smoothstep(0.0f, kStandsMps, to.velocity.Length());
			const float held = std::clamp(off, -m_feel.twistRad, m_feel.twistRad) * (1.0f - Smoothstep(kLetsGoRad, kLostRad, std::abs(off)));
			wanted = way + std::lerp(off, held, share);
		}
		const float most = kTurnMost * m_feel.turnRadS * dt;
		return Wrap2Pi(m_heading + std::clamp(WrapPi(wanted - m_heading), -most, most));
	}

	StepPath::State SaberAssist::TakeStep(float left, float dt)
	{
		if (!m_target || (m_plants && left <= kFreezeSec)) {
			m_path = PathTo(m_path.to, m_path.velocity, left);
		} else {
			const auto  way = WayOfStick(m_ghost.value_or(Ghost{ m_body.at, m_run }), left);
			const float past = Past(m_enemy, way);
			m_path = PathPast(m_enemy, way, past, m_cut->stopM + m_shortM, m_carryMps, left);
			// A step in the middle does not change its feet for a thumb that trembles.
			if (left > kFreezeSec) m_plants = m_plants ? past < kRunOnAbove || m_path.velocity.Length() < kStandsMps : past < kPlantBelow;
		}
		auto next = m_path.sec > dt ? m_path.After(dt) : StepPath::State{ m_path.to, m_path.velocity, {} };
		// The enemy moved, or somebody was in the way: no further and no faster than a body can.
		const Vec2 meant = m_body.at + (m_body.velocity + next.velocity) * (0.5f * dt);
		if ((next.velocity - m_body.velocity).Length() > kHardestMps2 * dt || next.velocity.Length() > m_topMps ||
			(next.at - meant).Length() > 0.6f * kHardestMps2 * dt * dt) {
			const Vec2 velocity = (m_body.velocity + (next.velocity - m_body.velocity).Limited(kHardestMps2 * dt)).Limited(m_topMps);
			next = { m_body.at + (m_body.velocity + velocity) * (0.5f * dt), velocity, (velocity - m_body.velocity) * (1.0f / dt) };
		}
		return next;
	}

	// Who pushes into the enemy leans on a spring instead of a wall. Who passes may come as near as a step.
	Vec2 SaberAssist::KeepOff(Vec2 velocity, const Enemy& enemy, float dt) const
	{
		const Vec2  off = m_body.at - enemy.at;
		const float distance = std::max(off.Length(), 1e-3f);
		const float into = Dot(enemy.velocity - velocity, off) / distance;
		const float past = Past(enemy.at, WayOfStick({ m_body.at, m_run }, 0.0f));
		const float near = std::lerp(m_holdM, std::min(m_holdM, NearestM(*m_cut)), past);
		const float most = std::sqrt(2.0f * kSoftMps2 * std::max(0.0f, distance - near));
		return into > most ? m_body.velocity + (velocity + off * ((into - most) / distance) - m_body.velocity).Limited(kHardestMps2 * dt) : velocity;
	}

	std::optional<CutSteps> SaberAssist::Steps() const
	{
		constexpr float kStrideSec = 0.28f;  // Out of the stance and into a run.
		if (!m_cut && m_restSec > kForgetSec) return std::nullopt;
		const auto way = WayOfStick({ m_body.at, m_run }, kStrideSec);
		CutSteps steps{
			.cut = m_cuts,
			.plants = m_plants,
			.way = m_path,
			.facing = m_facing,
			.onward = { .from = m_body, .to = way.at, .velocity = way.velocity, .sec = kStrideSec },
		};
		if (m_cut) {
			// The way begins where the latest tick did.
			const float sec = m_sec - m_tickSec;
			steps.hitSec = m_cut->hitSec - sec;
			steps.nextSec = m_cut->nextSec - sec;
			steps.endSec = SaberCut::kClipSec - sec;
		}
		return steps;
	}

	std::optional<SaberAssist::Drive> SaberAssist::Step(const Input& in, const SmoothMover::Config& mover)
	{
		if (!(in.dt > 1e-4f)) return std::nullopt;
		const float dt = in.dt;
		if (m_target) {
			const float turned = WrapPi(in.heading - m_heading);
			m_turnedRad += turned;
			if (std::abs(m_askedRad) > kAsksRadS * dt && turned * std::copysign(1.0f, m_askedRad) < 0.1f * std::abs(m_askedRad)) m_heldSec += dt;
		}
		m_heading = in.heading;
		TrackStick(in);
		if (!m_cut || !m_trail.count) {
			m_body = { in.at, in.velocity, ((in.velocity - m_body.velocity) * (1.0f / dt)).Limited(20.0f) };
		}
		m_mover = InFight(mover);
		if (!m_cut) {
			m_run.SyncFromActual(in.at.x, in.at.y, in.velocity.x, in.velocity.y);
			m_restSec += dt;
			if (m_restSec > kForgetSec) m_choice = 0;
			return std::nullopt;
		}

		if (!m_trail.count) m_run.SyncFromActual(in.at.x, in.at.y, in.velocity.x, in.velocity.y);
		FollowCapsule(in);
		if (m_stickJumped && m_ghost) {
			m_run.SyncFromActual(m_body.at.x, m_body.at.y, m_body.velocity.x, m_body.velocity.y);
			Haunt();
		}
		Choose(in);

		const float left = m_cut->hitSec - m_sec;
		const auto* target = Find(in.enemies, m_target);
		// A cut into the air holds nobody who wants to run.
		if (!m_target && Pushed()) m_steps = m_plants = false;
		if (left <= 0.0f && left > -dt) {
			m_hit = Hit{ .code = m_cut->code, .target = target ? m_target : 0, .stopM = m_cut->stopM };
			if (target) {
				const Vec2 to = target->at - in.at;
				m_hit->meters = to.Length();
				m_hit->offRad = WrapPi(in.heading - to.Heading() - m_cut->noseRad);
				m_hit->takenSec = m_takenSec;
				m_hit->turnedRad = m_turnedRad;
				m_hit->heldSec = m_heldSec;
			}
		}
		// After the hit nobody chases them as they reel.
		if (target && left > (m_plants ? kFreezeSec : 0.0f)) m_enemy = Foreseen(*target, m_body.at, left);

		StepPath::State next{};
		if (m_steps && left > 1e-4f) {
			next = TakeStep(left, dt);
		} else {
			// After the hit the stick has its say again. KeepOff holds whoever still pushes into the enemy.
			if (Pushed()) m_plants = false;
			Vec2 velocity = Run(m_run, m_stick, dt);
			if (m_plants) velocity = {};
			else if (m_target) velocity = KeepOff(velocity, target ? *target : Enemy{ .at = m_enemy }, dt);
			if (m_plants || m_target) velocity = m_body.velocity + (velocity - m_body.velocity).Limited(kHardestMps2 * dt);
			next = { m_body.at + velocity * dt, velocity, ((velocity - m_body.velocity) * (1.0f / dt)).Limited(20.0f) };
		}
		if (m_target && left > 1e-4f) {
			const Vec2  off = next.at - m_enemy;
			const float distance = std::max(off.Length(), 1e-3f), closes = std::max(0.0f, -Dot(next.velocity, off) / distance);
			const float near = std::min(NearestM(*m_cut), distance);
			m_holdM = std::clamp(distance - closes * closes / (2.0f * kSoftMps2), near, std::max(m_cut->stopM, near));
		}
		if ((next.velocity - Vec2{ m_run.VelX(), m_run.VelY() }).Length() > 1e-3f) {
			m_run.SyncFromActual(next.at.x, next.at.y, next.velocity.x, next.velocity.y);
		}
		if (m_ghost && left > 1e-4f) {
			const Vec2 before{ m_ghost->mover.VelX(), m_ghost->mover.VelY() };
			m_ghost->at = m_ghost->at + (before + Run(m_ghost->mover, m_stick, dt)) * (0.5f * dt);
			if (m_target) m_nearestM = std::min(m_nearestM, (m_ghost->at - m_enemy).Length());
		}

		const bool slows = next.velocity.Length() <= m_body.velocity.Length();
		const Vec2 velocity = (next.at - m_body.at) * (1.0f / dt);
		m_body = next;
		m_sec += dt;
		m_tickSec = dt;
		const Drive drive{ .velocity = velocity, .heading = Turn(next, dt), .walks = !(m_plants && slows) && velocity.Length() > kStepsMps };
		m_askedRad = WrapPi(drive.heading - m_heading);
		if (m_sec >= m_cut->nextSec + kPlantedSec) Stop();
		return drive;
	}
}
