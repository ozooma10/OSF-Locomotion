#include "Animation/SaberLegs.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <utility>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		using Quat = SaberLegs::Quat;
		using Vec2 = SaberLegs::Vec2;
		using Vec3 = SaberLegs::Vec3;
		using Math::Ahead;
		using Math::RightOf;
		using Math::Smoothstep;
		using Math::Turned;
		using Math::WrapPi;

		constexpr std::size_t kLeft = 0, kRight = 1;
		constexpr float kDeg = Math::kDegToRad;

		// Where the feet stand at the hit, around the place where the body stops.
		constexpr float kFrontM = 0.47f;
		constexpr std::array<float, 2> kFrontSideM{ -0.22f, 0.17f };
		constexpr float kRearM = -0.66f, kRearSideM = 0.22f;
		constexpr float kBehindM = -0.56f;         // Of one that comes down after a run.
		constexpr float kReachBackM = -0.82f;      // Further behind a leg cannot hold the ground until the hit.
		constexpr float kPassM = 0.22f;            // A foot passes the other one if that stays at least this far behind.
		constexpr float kReachAheadM = 0.24f;      // A gathering foot lands at most this far ahead of the body.

		constexpr float kLandSec = 0.105f;         // The front foot stands this long before the hit,
		constexpr float kLatestSec = 0.045f;       // and at least this long.
		constexpr float kWaitSec = 0.20f;          // For a next cut, before the feet go back into the stance.
		constexpr float kStayM = 0.15f, kStayRad = 35.0f * kDeg;  // Way and turn that need no step.
		constexpr float kTwoStepsM = 1.15f;
		constexpr float kRunMps = 1.5f;
		constexpr float kAheadM = 0.32f, kBesideM = 0.08f;  // Where a running foot lands, from the body.
		constexpr float kStrideSec = 0.26f;
		constexpr float kFootMps = 8.5f;           // The mean of a quick foot in the air,
		constexpr float kQuickestMps = 10.0f;      // and of one that would rather land late.
		constexpr float kInRad = 30.0f * kDeg, kOutRad = 50.0f * kDeg;  // How far a foot turns from the hips.
		constexpr float kTiptoeRad = 75.0f * kDeg;
		constexpr float kRoomM = 0.20f;            // Between two feet that pass.
		constexpr float kCarried = 0.35f;          // The share of the body's way that a lifted foot follows by itself.
		constexpr float kHeelM = 0.20f;            // From the ball back to the heel.
		constexpr float kStrainedSec = 0.05f;      // A leg may be too short for a frame or two.
		constexpr float kSinksM = 0.24f, kRisesM = 0.10f;  // At most, with the ground.

		// The length of a leg as a share: from where it resists, the same in the air, and what it never exceeds.
		constexpr float kEasy = 0.940f, kEasyInAir = 0.915f, kLongest = 0.968f;

		// The hips between the steps, in the actor's space.
		constexpr float kHipsM = 0.966f;
		constexpr float kChestAheadRad = 19.0f * kDeg;  // Of the stance with a saber.

		[[nodiscard]] Quat operator*(const Quat& a, const Quat& b) noexcept
		{
			Quat out;
			Math::QuatMul(a.data(), b.data(), out.data());
			return out;
		}
		[[nodiscard]] Quat Inverse(const Quat& q) noexcept { return { -q[0], -q[1], -q[2], q[3] }; }
		[[nodiscard]] Vec3 Rotate(const Quat& q, const Vec3& v) noexcept { return RigMath::QuatRotate(q.data(), v); }
		[[nodiscard]] Quat Share(const Quat& q, float share) noexcept
		{
			constexpr Quat kNone{ 0, 0, 0, 1 };
			Quat out;
			Math::QuatSlerp(kNone.data(), q.data(), share, out.data());
			return out;
		}
		[[nodiscard]] Quat About(const Vec3& axis, float angle) noexcept
		{
			const float s = std::sin(angle / 2.0f);
			return { axis.x * s, axis.y * s, axis.z * s, std::cos(angle / 2.0f) };
		}
		[[nodiscard]] Quat Yawed(float clockwise) noexcept { return About({ 0, 0, 1 }, -clockwise); }
		[[nodiscard]] Quat Leaned(float forward) noexcept { return About({ 1, 0, 0 }, -forward); }
		[[nodiscard]] Quat Rotation(const Math::PoseJoint& joint) noexcept { return { joint.rot[0], joint.rot[1], joint.rot[2], joint.rot[3] }; }
		[[nodiscard]] Vec3 Position(const Math::PoseJoint& joint) noexcept { return { joint.pos[0], joint.pos[1], joint.pos[2] }; }

		// The rotation that takes one direction and a second one square to it to another such pair.
		[[nodiscard]] Quat Aligned(const Vec3& from, const Vec3& fromHinge, const Vec3& to, const Vec3& toHinge) noexcept
		{
			Quat aim;
			RigMath::QuatFromVectors(from, to, aim.data());
			const Vec3 hinge = Rotate(aim, fromHinge);
			const float roll = std::atan2(RigMath::Dot(RigMath::Cross(hinge, toHinge), to), RigMath::Dot(hinge, toHinge));
			return About(to, roll) * aim;
		}

		[[nodiscard]] Vec2 Flat(const Vec3& v) noexcept { return { v.x, v.y }; }
		[[nodiscard]] Vec3 Over(Vec2 at, float z) noexcept { return { at.x, at.y, z }; }

		// The way across the ground of a direction that turns with the body.
		[[nodiscard]] Vec2 InWorld(Vec2 local, float heading) noexcept { return RightOf(heading) * local.x + Ahead(heading) * local.y; }
		[[nodiscard]] Vec2 InActor(Vec2 way, float heading) noexcept { return { Dot(way, RightOf(heading)), Dot(way, Ahead(heading)) }; }

		[[nodiscard]] float HeadingOf(const Quat& rotation, const Quat& bind) noexcept
		{
			const Vec3 right = Rotate(rotation * Inverse(bind), { 1, 0, 0 });
			return std::atan2(-right.y, right.x);
		}

		// The cubic between two values with their speeds. It holds the ends.
		struct Moving
		{
			float value, speed;
		};
		[[nodiscard]] Moving Hermite(float t, float t0, Moving from, float t1, Moving to) noexcept
		{
			const float span = std::max(t1 - t0, 1e-6f), s = (t - t0) / span;
			if (s <= 0.0f) return from;
			if (s >= 1.0f) return to;
			const float a = from.speed * span, b = to.speed * span;
			const float c2 = 3.0f * (to.value - from.value) - 2.0f * a - b, c3 = 2.0f * (from.value - to.value) + a + b;
			return { from.value + s * (a + s * (c2 + s * c3)), (a + s * (2.0f * c2 + 3.0f * c3 * s)) / span };
		}
	}

	SaberLegs::Sample SaberLegs::Track::At(float t) const noexcept
	{
		for (std::size_t i = 1; i < m_count; ++i) {
			const auto &a = m_keys[i - 1], &b = m_keys[i];
			if (t >= b.t) continue;
			const auto now = Hermite(t, a.t, { a.value, a.speed }, b.t, { b.value, b.speed });
			return { now.value, now.speed };
		}
		return { m_keys[m_count - 1].value, 0.0f };
	}

	SaberLegs::SaberLegs(std::span<const Math::PoseJoint> rest, std::span<const std::int16_t> parents, const LegChainIndices& left, const LegChainIndices& right,
		const ArmClearanceChainIndices& arms, const Pose& stance)
	{
		std::vector<Quat> rotation(rest.size());
		std::vector<Vec3> position(rest.size());
		for (std::size_t i = 0; i < rest.size(); ++i) {
			rotation[i] = Rotation(rest[i]);
			position[i] = Position(rest[i]);
			if (parents[i] < 0) continue;
			const auto parent = static_cast<std::size_t>(parents[i]);
			position[i] = position[parent] + Rotate(rotation[parent], position[i]);
			rotation[i] = rotation[parent] * rotation[i];
		}
		for (const auto& [leg, chain] : { std::pair{ kLeft, left }, std::pair{ kRight, right } }) {
			auto& limb = m_limbs[leg];
			const Vec3 lower = Rotate(Rotation(rest[chain.calf]), Position(rest[chain.foot]));
			limb.at = chain;
			limb.footBind = rotation[chain.foot];
			limb.toeBind = Rotation(rest[chain.toe]);
			limb.footYaw = Flat(position[chain.toe] - position[chain.foot]).Heading();
			limb.hinge = RigMath::Normalize(RigMath::Cross(Position(rest[chain.calf]), lower));
			limb.hingeOfCalf = Rotate(Inverse(Rotation(rest[chain.calf])), limb.hinge);
		}
		m_legM = RigMath::Length(Position(rest[left.calf])) + RigMath::Length(Position(rest[left.foot]));
		m_ballBack = Flat(position[left.toe] - position[left.foot]).Length();
		m_ballUp = position[left.foot].z - position[left.toe].z;
		m_comBind = rotation[left.com];
		m_hipsBind = rotation[left.hips];
		m_spine.assign(arms.spine.begin(), arms.spine.end());
		std::copy_n(arms.chestBindW, 4, m_chestBind.data());

		const auto stands = Read(stance);
		m_floor = std::min(stands.ball[kLeft].z, stands.ball[kRight].z);
		m_stanceCom = stands.com;
		m_stanceHips = stands.hips;
		m_stanceHipsYaw = HeadingOf(stands.hips, m_hipsBind);
		for (const auto foot : { kLeft, kRight }) {
			m_feet[foot].side = foot == kLeft ? -1.0f : 1.0f;
			m_stanceBall[foot] = Flat(stands.ball[foot]);
			float pitch;
			FootAngles(foot, stands.foot[foot], m_stanceYaw[foot], pitch);
		}
	}

	SaberLegs::Shown SaberLegs::Read(const Pose& pose) const
	{
		Shown out;
		const auto& com = pose[m_limbs[kLeft].at.com];
		const auto& hips = pose[m_limbs[kLeft].at.hips];
		out.com = Position(com);
		out.hips = Rotation(com) * Rotation(hips);
		const Vec3 middle = out.com + Rotate(Rotation(com), Position(hips));
		for (const auto leg : { kLeft, kRight }) {
			const auto& at = m_limbs[leg].at;
			out.joint[leg] = middle + Rotate(out.hips, Position(pose[at.thigh]));
			out.thigh[leg] = out.hips * Rotation(pose[at.thigh]);
			const Vec3 knee = out.joint[leg] + Rotate(out.thigh[leg], Position(pose[at.calf]));
			const Quat calf = out.thigh[leg] * Rotation(pose[at.calf]);
			out.ankle[leg] = knee + Rotate(calf, Position(pose[at.foot]));
			out.foot[leg] = calf * Rotation(pose[at.foot]);
			out.ball[leg] = out.ankle[leg] + Rotate(out.foot[leg], Position(pose[at.toe]));
		}
		return out;
	}

	void SaberLegs::Watch(const Pose& shown, Vec2 at, float heading, float dt)
	{
		if (!(dt > 0.0f)) return;
		m_now += dt;
		m_shownDt = dt;
		m_before = std::exchange(m_shown, Read(shown));
		m_shown.at = at;
		m_shown.heading = heading;
		for (const auto leg : { kLeft, kRight }) {
			auto& ball = m_shown.ball[leg];
			m_groundZ[leg] = m_terrain[leg].HeightAt(ball);
			ball.z -= m_groundZ[leg];
			m_shown.foot[leg] = Inverse(Tilt(leg, ball.z)) * m_shown.foot[leg];
		}
		m_watched = std::min(m_watched + 1, 2);
	}

	void SaberLegs::Forget() noexcept
	{
		m_active = false;
		m_watched = 0;
		m_terrain = {};
		m_groundZ = {};
	}

	bool SaberLegs::Strained() const noexcept
	{
		return m_active && std::max(m_feet[kLeft].strainedSec, m_feet[kRight].strainedSec) > kStrainedSec;
	}

	// How the ground turns a foot whose ball is this high above it. One in the air is level.
	Quat SaberLegs::Tilt(std::size_t foot, float height) const
	{
		Quat full;
		RigMath::QuatFromVectors({ 0, 0, 1 }, m_terrain[foot].terrainNormal, full.data());
		return Share(full, 1.0f - Smoothstep(0.03f, 0.12f, height - m_floor));
	}

	// The hips stay between the feet. A foot on a higher step does not raise them until the other one is up there too.
	float SaberLegs::Between() const noexcept
	{
		const float lower = std::min(m_groundZ[kLeft], m_groundZ[kRight]);
		return std::clamp(std::min(0.5f * (m_groundZ[kLeft] + m_groundZ[kRight]), std::max(lower, 0.0f)), -kSinksM, kRisesM);
	}

	// Low enough as well for the leg that reaches down. `middle` is the joint of the hips on level ground.
	float SaberLegs::Sink(const Quat& hips, const Vec3& middle, const Pose& pose, Vec2 at, float heading) const
	{
		constexpr float kStraight = 0.95f;
		float sink = Between();
		for (const auto leg : { kLeft, kRight }) {
			const auto& foot = m_feet[leg];
			const Vec3  joint = middle + Rotate(hips, Position(pose[m_limbs[leg].at.thigh])), ankle = AnkleOf(foot.ball, foot.yaw, foot.pitch);
			const float aside = (InActor(Flat(ankle) - at, heading) - Flat(joint)).Length(), longest = kStraight * m_legM;
			const float mayDrop = std::sqrt(std::max(longest * longest - aside * aside, 0.0f));
			sink = std::min(sink, m_groundZ[leg] + std::max(mayDrop - (joint.z - ankle.z), 0.0f));
		}
		return std::max(sink, -kSinksM);
	}

	// Heading and pitch of a foot, whatever its roll.
	void SaberLegs::FootAngles(std::size_t foot, const Quat& rotation, float& yaw, float& pitch) const
	{
		const auto& limb = m_limbs[foot];
		const Quat  turned = rotation * Inverse(limb.footBind);
		const Vec2  own = Ahead(limb.footYaw), side = RightOf(limb.footYaw);
		const Vec3  right = Rotate(turned, Over(side, 0.0f)), toes = Rotate(turned, Over(own, 0.0f));
		yaw = std::atan2(-right.y, right.x);
		pitch = std::atan2(-toes.z, Dot(Flat(toes), Ahead(yaw)));
	}

	Quat SaberLegs::FootRotation(std::size_t foot, float yaw, float pitch) const
	{
		return About(Over(RightOf(yaw), 0.0f), -pitch) * Yawed(yaw - m_limbs[foot].footYaw) * m_limbs[foot].footBind;
	}

	Vec3 SaberLegs::AnkleOf(const Vec3& ball, float yaw, float pitch) const
	{
		const float c = std::cos(pitch), s = std::sin(pitch);
		return ball + Over(Ahead(yaw) * (m_ballUp * s - m_ballBack * c), m_ballUp * c + m_ballBack * s);
	}

	// Takes over the feet and the hips that somebody else posed.
	void SaberLegs::Capture()
	{
		m_now = 0.0f;  // Small numbers stay exact, however long the game has been running.
		m_sinkM = Between();
		m_sinkMps = 0.0f;
		const float rate = 1.0f / m_shownDt;
		const Quat  world = Yawed(m_shown.heading), worldBefore = Yawed(m_before.heading);
		const float hipsYaw = HeadingOf(m_shown.hips, m_hipsBind);
		m_hips = {
			.x = { m_shown.com.x, (m_shown.com.x - m_before.com.x) * rate },
			.y = { m_shown.com.y, (m_shown.com.y - m_before.com.y) * rate },
			.z = { m_shown.com.z - m_sinkM, (m_shown.com.z - m_before.com.z) * rate },
			.yaw = { hipsYaw, WrapPi(hipsYaw - HeadingOf(m_before.hips, m_hipsBind)) * rate },
		};
		m_extraHips = m_shown.hips * Inverse(Yawed(hipsYaw - m_stanceHipsYaw) * m_stanceHips);
		m_extraSince = m_now;
		for (const auto leg : { kLeft, kRight }) {
			auto& foot = m_feet[leg];
			foot = { .side = foot.side };
			const Vec3 before = Over(m_before.at + InWorld(Flat(m_before.ball[leg]), m_before.heading), m_before.ball[leg].z);
			foot.ball = Over(m_shown.at + InWorld(Flat(m_shown.ball[leg]), m_shown.heading), m_shown.ball[leg].z);
			foot.speed = (foot.ball - before) * rate;
			float yaw, pitch;
			FootAngles(leg, worldBefore * m_before.foot[leg], yaw, pitch);
			const Quat rotation = world * m_shown.foot[leg];
			FootAngles(leg, rotation, foot.yaw, foot.pitch);
			foot.yawSpeed = WrapPi(foot.yaw - yaw) * rate;
			foot.pitchSpeed = WrapPi(foot.pitch - pitch) * rate;
			foot.extra = rotation * Inverse(FootRotation(leg, foot.yaw, foot.pitch));
			foot.down = foot.ball.z < m_floor + 0.023f && Flat(foot.speed).Length() < 1.2f;
			foot.turnedIn = -10.0f * kDeg;
			foot.stoodAt = m_now;
			foot.stoodHeight = foot.ball.z;

			const Vec3 along = RigMath::Normalize(m_shown.ankle[leg] - m_shown.joint[leg]);
			const Vec3 shown = RigMath::Cross(along, Rotate(m_shown.thigh[leg], m_limbs[leg].hinge));
			const Vec3 own = Over(InActor(Ahead(m_shown.heading + hipsYaw) * 0.55f + Ahead(foot.yaw) * 0.45f, m_shown.heading), 0.0f);
			foot.kneeOff = std::atan2(RigMath::Dot(RigMath::Cross(own, shown), along), RigMath::Dot(own, shown) - RigMath::Dot(own, along) * RigMath::Dot(shown, along));
		}
	}

	float SaberLegs::WhenAlong(float along) const
	{
		for (float t = m_from; t < m_from + 1.0f; t += 0.01f) {
			if (Along(BodyAt(t)) >= along) return t;
		}
		return m_hit;
	}

	// When the body comes within a running step of a place, or else nearest to it.
	float SaberLegs::WhenNear(Vec2 spot) const
	{
		float nearest = 1e3f, when = m_hit;
		for (float t = m_from + 0.01f; t < m_hit; t += 0.01f) {
			const float gap = (BodyAt(t) - spot).Length();
			if (gap < 0.42f) return t;
			if (gap < nearest) {
				nearest = gap;
				when = t;
			}
		}
		return when;
	}

	// How soon and where a running foot would land by itself: it comes down at 1.35 m/s.
	SaberLegs::Landing SaberLegs::Natural(const Foot& foot, Vec2 along) const
	{
		const float ahead = Dot(Flat(foot.ball) - m_shown.at, along);
		const float soon = ahead > 0.0f ? std::clamp((foot.ball.z - m_floor) / 1.35f, 0.015f, 0.15f) : 0.15f - 0.22f * ahead;
		return { soon, BodyAt(m_from + soon) + along * kAheadM + Vec2{ along.y, -along.x } * (kBesideM * foot.side) };
	}

	SaberLegs::Footfall* SaberLegs::Due(std::size_t foot)
	{
		const auto end = m_steps.begin() + static_cast<std::ptrdiff_t>(m_stepCount);
		const auto found = std::find_if(m_steps.begin(), end, [&](const auto& step) { return step.foot == foot; });
		return found == end ? nullptr : &*found;
	}

	void SaberLegs::Remove(const Footfall* step)
	{
		std::copy(m_steps.begin() + (step - m_steps.data()) + 1, m_steps.begin() + static_cast<std::ptrdiff_t>(m_stepCount), m_steps.begin() + (step - m_steps.data()));
		--m_stepCount;
	}

	void SaberLegs::Begin(const Path& path, float facing)
	{
		if (!m_active) Capture();
		m_active = true;
		m_leaves = false;
		m_path = path;
		m_facing = facing;
		m_from = m_now;
		m_stepCount = 0;
		m_lead = -1;
		m_gathers = false;
		for (auto& foot : m_feet) foot.flies = false;
		m_tracks.x.Begin(m_now, m_hips.x);
		m_tracks.y.Begin(m_now, m_hips.y);
		m_tracks.z.Begin(m_now, m_hips.z);
		m_tracks.yaw.Begin(m_now, m_hips.yaw);
		m_tracks.lean.Begin(m_now, m_hips.lean);
	}

	// A foot that is in the air already goes on from there.
	void SaberLegs::LiftFlying()
	{
		const float yawSpeed = WrapPi(m_shown.heading - m_before.heading) / m_shownDt;
		for (const auto foot : { kLeft, kRight }) {
			if (m_feet[foot].down) continue;
			const auto* due = Due(foot);
			const auto  step = *due;
			Remove(due);
			LiftOff(foot, step, yawSpeed);
		}
	}

	void SaberLegs::Leave(const Path& path)
	{
		const float speed = path.velocity.Length();
		const Vec2  along = speed > 0.1f ? path.velocity * (1.0f / speed) : Ahead(m_shown.heading);
		Begin(path, along.Heading());
		m_leaves = true;
		m_hit = m_now;
		m_end = m_now + path.sec;
		// The foot in the air lands first, else the one that is further behind.
		const auto  way = [&](std::size_t foot) { return Dot(Flat(m_feet[foot].ball), along); };
		const bool  isBehind = m_feet[kLeft].down == m_feet[kRight].down ? way(kLeft) < way(kRight) : !m_feet[kLeft].down;
		const auto  first = isBehind ? kLeft : kRight;
		const auto  stride = [&](std::size_t foot, float lift, float land) {
			const float side = m_feet[foot].side;
			Add({ foot, Kind::kLead, lift, land, path.After(land - m_now).at + along * kAheadM + RightOf(m_facing) * (kBesideM * side), m_facing + side * 8.0f * kDeg });
		};
		stride(first, m_now, m_end);
		stride(1 - first, m_end, m_end + kStrideSec);
		m_tracks.x.Add(m_end, 0.0f);
		m_tracks.y.Add(m_end, -0.14f);
		m_tracks.z.Add(m_now + 0.6f * path.sec, 0.93f);
		m_tracks.z.Add(m_end, 0.90f);
		m_tracks.yaw.Add(m_end, 0.0f);
		m_tracks.lean.Add(m_end, 0.0f);
		LiftFlying();
	}

	void SaberLegs::Start(const Path& path, float facing, float hitSec, float nextSec, float endSec)
	{
		Begin(path, facing);
		m_hit = m_now + hitSec;
		m_rest = m_now + nextSec + kWaitSec;
		m_end = m_now + endSec;
		const float speed = path.from.velocity.Length(), travel = (path.to - m_shown.at).Length();
		const bool  runs = speed > kRunMps;
		PlanSteps(speed, travel, runs ? path.from.velocity * (1.0f / speed) : Ahead(facing));
		PlanHips(travel, runs);
		LiftFlying();
	}

	void SaberLegs::PlanSteps(float speed, float travel, Vec2 along)
	{
		const float t0 = m_from, span = m_hit - t0;
		const bool  runs = speed > kRunMps;
		const float turn = std::abs(WrapPi(m_facing - m_shown.heading));
		std::array<Vec2, 2>  front, home;
		std::array<float, 2> ahead, need;
		for (const auto k : { kLeft, kRight }) {
			front[k] = ByGoal(kFrontSideM[k], kFrontM);
			home[k] = ByGoal(m_stanceBall[k].x, m_stanceBall[k].y);
			ahead[k] = Along(Flat(m_feet[k].ball));
			need[k] = (front[k] - Flat(m_feet[k].ball)).Length() / kFootMps;
		}
		const int flying = !m_feet[kLeft].down + !m_feet[kRight].down;
		float land = m_hit - std::min(kLandSec, 0.25f * span);

		if (travel < kStayM && !runs) {
			// Round into the stance: the lifted foot or the rear one first, and as many as fit before the hit.
			float when = t0;
			const bool leftFirst = !m_feet[kLeft].down && m_feet[kRight].down;
			for (const auto k : { leftFirst ? kLeft : kRight, leftFirst ? kRight : kLeft }) {
				if (turn <= kStayRad && !flying) break;
				const bool down = m_feet[k].down;
				if (down && ((home[k] - Flat(m_feet[k].ball)).Length() < 0.12f || when + 0.16f > m_hit - kLatestSec)) continue;
				const float lands = std::max(std::min(when + 0.22f, m_hit - kLatestSec), when + 0.12f);
				Add({ k, Kind::kSettle, when, lands, home[k], m_facing + m_stanceYaw[k] });
				when = lands - 0.03f;
			}
		} else {
			// Who lands next? The foot in the air. Of two, the one further ahead. Of a long stance, the rear one.
			const auto further = [&](bool ahead) {
				const bool left = Dot(Flat(m_feet[kLeft].ball) - Flat(m_feet[kRight].ball), along) >= 0.0f;
				return left == ahead ? kLeft : kRight;
			};
			int next = -1;
			if (flying == 1) next = m_feet[kLeft].down ? kRight : kLeft;
			else if (flying == 2) next = static_cast<int>(further(true));
			else if (runs || (std::abs(ahead[kLeft] - ahead[kRight]) > 0.75f && std::max(ahead[kLeft], ahead[kRight]) < -kPassM)) next = static_cast<int>(further(false));

			// The other one can take the lead after it, if there is time.
			bool    two = false;
			Landing natural{};
			if (runs) {
				const auto k = static_cast<std::size_t>(next);
				natural = Natural(m_feet[k], along);
				two = Dot(front[k] - natural.at, Ahead(m_facing)) > 0.75f && std::max(0.8f * natural.sec + 0.13f, 0.85f * need[1 - k]) < span - kLatestSec;
			} else if (next >= 0) {
				two = (travel > kTwoStepsM && span - kLandSec > 0.30f) || (flying == 1 && ahead[static_cast<std::size_t>(1 - next)] > -kPassM && span > 0.26f);
			}
			const std::size_t lead = next < 0 ? (ahead[kLeft] >= ahead[kRight] ? kLeft : kRight) : static_cast<std::size_t>(two ? 1 - next : next);
			const std::size_t other = 1 - lead;
			const auto& leads = m_feet[lead];
			const auto& stays = m_feet[other];
			const float side = leads.side;
			m_lead = static_cast<int>(lead);
			land = std::min(std::max(t0 + need[lead], land), m_hit - kLatestSec);
			float lift = !leads.down ? t0 : runs ? std::max(t0, std::min(land - need[lead], land - 0.16f)) : land - 0.26f;

			Footfall gather{ .foot = other, .kind = Kind::kGather, .lift = t0 };
			if (runs && two) {
				// It lands about where it was going, as near to the wanted place as its time allows.
				const Vec2  want = ByGoal(-side * kRearSideM, kRearM - 0.08f) - natural.at;
				const float far = want.Length(), goes = std::min(far, 3.5f * natural.sec);
				gather.to = natural.at + want * (goes / (far + 1e-6f));
				const float earliest = t0 + natural.sec + (Dot(want, along) > 0.0f ? goes / 5.0f : -0.3f * natural.sec);
				gather.land = std::min(std::max(WhenNear(gather.to), earliest), land - 0.13f);
				const float turns = WrapPi(m_facing - side * 14.0f * kDeg - stays.yaw), most = 10.0f * kDeg + 10.0f * (gather.land - t0);
				gather.yaw = stays.yaw + std::clamp(turns, -most, most);
				m_gathers = true;
			} else if (!runs && (ahead[other] < kReachBackM || !stays.down)) {
				// The foot that holds the body at the hit has to come along first.
				const float big = std::clamp(travel / 0.6f, 0.0f, 1.0f), across = -side * (kRearSideM + (1.0f - big) * 0.1f);
				float behind = std::lerp(m_stanceBall[kRight].y, kRearM, big);
				const float quick = t0 + std::clamp(0.10f + 0.09f * (ByGoal(across, behind) - Flat(stays.ball)).Length(), 0.12f, 0.20f);
				gather.land = std::max(quick, std::min(WhenAlong(behind - kReachAheadM), land - 0.12f));
				behind = std::max(std::min(behind, Along(BodyAt(gather.land)) + kReachAheadM), kReachBackM + 0.02f);
				lift = std::min(gather.land - 0.05f, land - need[lead]);
				gather.to = ByGoal(across, behind);
				gather.yaw = m_facing - side * 35.0f * kDeg;
				m_gathers = true;
			}
			if (m_gathers) {
				Add(gather);
				m_gatherLand = gather.land;
			}
			Add({ lead, Kind::kLead, leads.down ? std::max(t0, std::min(lift, land - 0.16f)) : t0, land, front[lead],
				m_facing + (lead == kLeft ? m_stanceYaw[kLeft] : 10.0f * kDeg) });
			if (runs && !two && (!stays.down || ahead[other] < kReachBackM)) {
				// The other one is pulled along low and stays behind, so that the body stands on both at the hit.
				const float lifts = stays.down ? WhenAlong(ahead[other] + 0.75f) : t0;
				Add({ other, Kind::kGather, lifts, std::max(land + 0.04f, lifts + 0.14f), ByGoal(-side * kRearSideM, kBehindM), m_facing - side * 35.0f * kDeg });
			}
		}
		m_land = land;

		// Afterwards into the stance: the rear foot first, then the other one, if they are not there yet.
		std::array<Vec2, 2> at;
		for (const auto k : { kLeft, kRight }) {
			at[k] = Flat(m_feet[k].ball);
			for (std::size_t i = 0; i < m_stepCount; ++i) {
				if (m_steps[i].foot == k) at[k] = m_steps[i].to;
			}
		}
		m_front = Along(at[kLeft]) >= Along(at[kRight]) ? kLeft : kRight;
		m_frontAlong = Along(at[m_front]);
		m_rearAlong = Along(at[1 - m_front]);
		std::array<std::size_t, 2> rest{};
		std::size_t count = 0;
		for (const auto k : { 1 - m_front, m_front }) {
			if ((at[k] - home[k]).Length() > 0.12f) rest[count++] = k;
		}
		const float each = count == 1 ? 0.30f : 0.24f;
		float when = m_rest;
		for (std::size_t i = 0; i < count; ++i, when += each - 0.03f) {
			const auto k = rest[i];
			Add({ k, Kind::kSettle, when, when + each, home[k], m_facing + m_stanceYaw[k] });
		}
		m_end = std::max(m_end, when + 0.09f);
	}

	void SaberLegs::PlanHips(float travel, bool runs)
	{
		const float t0 = m_from, hit = m_hit, land = m_land, span = hit - t0, back = m_end - 0.10f;
		const bool  left = m_front == kLeft;
		const float over = m_frontAlong > 0.2f ? 0.15f * std::clamp((m_rearAlong + 0.70f) / 0.80f, 0.0f, 1.0f) : 0.0f;
		// Hips do not turn faster than this.
		const auto turned = [&](float t, float yaw) { return m_hips.yaw.value + std::clamp(WrapPi(yaw - m_hips.yaw.value), -8.0f * (t - t0), 8.0f * (t - t0)); };

		if (m_lead < 0) {
			// The feet stay and only the hips work, low in a long stance.
			const float wide = std::clamp((m_frontAlong - m_rearAlong - 0.6f) / 0.5f, 0.0f, 1.0f), low = 0.08f + 0.10f * wide;
			m_tracks.z.Add(t0 + 0.5f * span, kHipsM - low + 0.04f);
			m_tracks.z.Add(hit + 0.02f, kHipsM - low);
			m_tracks.x.Add(hit, 0.0f);
			m_tracks.y.Add(t0 + 0.5f * span, over - 0.03f);
			m_tracks.y.Add(hit + 0.03f, over + 0.04f - 0.05f * wide);
			m_tracks.yaw.Add(t0 + 0.6f * span, turned(t0 + 0.6f * span, (left ? 50.0f : -12.0f) * kDeg));
			m_tracks.yaw.Add(hit + 0.05f, (left ? 30.0f : -32.0f) * kDeg);
			m_tracks.lean.Add(hit, 3.0f * kDeg);
		} else {
			// Down onto the pushing leg, up with the push, a fall into the landing, and lowest just after the hit.
			const float far = std::clamp(travel, 0.0f, 1.0f);
			const float deep = 0.05f + 0.08f * std::clamp((m_frontAlong - m_rearAlong - 0.5f) / 0.6f, 0.0f, 1.0f) + 0.06f * far;
			const float lag = 0.14f * far, bottom = hit + 0.02f, top = std::min(land - 0.10f, bottom - 0.20f);
			const float load = std::min(m_gathers ? std::max(m_gatherLand + 0.035f, t0 + 0.10f) : t0 + 0.4f * (land - t0), top);
			const float from = m_hips.z.value - kHipsM, falls = m_hips.z.speed;
			const auto  within = [&](float z, float t) { return std::clamp(z, from + (0.4f * falls - 0.8f) * (t - t0), from + (0.4f * falls + 0.6f) * (t - t0)); };
			const auto  height = [&](float t, float z, float speed = 0.0f) { m_tracks.z.Add(t, kHipsM + z, speed); };
			if (runs && !m_gathers) {
				height(top, within(-0.045f, top));
			} else if (m_gathers || span >= 0.32f || from >= -0.02f) {  // Else still low from the cut before, without the time to dip.
				const float first = within(runs ? -0.07f : -0.085f, load);
				height(load, first);
				if (top - load > 0.06f) height(top, std::max(first, std::min(-0.085f, first + 0.06f)) + 0.035f * std::clamp((top - load) / 0.12f, 0.0f, 1.0f));
			}
			if (deep > 0.10f && span > 0.3f) height(land, -deep + 0.045f, -1.3f);
			height(bottom, -deep);
			height(hit + 0.17f, -0.45f * deep, 0.5f * deep / 0.15f);
			m_tracks.x.Add(land, left ? 0.02f : 0.0f);
			const float push = 0.5f * lag / 0.12f;
			m_tracks.y.Add(land, over - lag, push);
			m_tracks.y.Add(hit + 0.05f, over, push);
			m_tracks.y.Add(hit + 0.17f, std::max(over, left ? 0.05f : 0.10f));
			if (left) m_tracks.yaw.Add(load, turned(load, 50.0f * kDeg));
			else m_tracks.yaw.Add(land, turned(land, -18.0f * kDeg));
			m_tracks.yaw.Add(hit + 0.05f, (left ? 24.0f : -24.0f) * kDeg);
			m_tracks.lean.Add(top, 8.0f * kDeg);
			m_tracks.lean.Add(land, -2.0f * kDeg);
			m_tracks.lean.Add(hit + 0.08f, 8.0f * kDeg);
		}
		m_tracks.x.Add(back, m_stanceCom.x);
		m_tracks.y.Add(back, m_stanceCom.y);
		m_tracks.z.Add(back, m_stanceCom.z);
		m_tracks.yaw.Add(back, m_stanceHipsYaw);
		m_tracks.lean.Add(back, 0.0f);
	}

	void SaberLegs::Follow(Vec2 goal, float facing)
	{
		const Vec2  before = std::exchange(m_path.to, goal);
		const float turned = WrapPi(facing - std::exchange(m_facing, facing));
		const auto  move = [&](Footfall& step) {
			const Vec2 moved = (goal + Turned(step.to - before, turned) - step.to).Limited(kFootMps * std::max(step.land - m_now, 0.0f));
			step.to = step.to + moved;
			step.yaw += turned;
			return moved;
		};
		for (std::size_t i = 0; i < m_stepCount; ++i) move(m_steps[i]);
		for (auto& foot : m_feet) {
			if (!foot.flies) continue;
			// It goes there from where it is, and makes up for what it already missed on the way.
			const float w = std::min(Smoothstep(0.0f, 1.0f, (m_now - foot.begin) / (foot.step.land - foot.begin)), 0.995f), missed = w / (1.0f - w);
			foot.late = foot.late - move(foot.step) * missed;
			foot.fromYaw -= turned * missed;
			foot.turn += turned * (1.0f + missed);
		}
	}

	Vec2 SaberLegs::Hanging(const Foot& foot, Vec2 at, float heading) const noexcept
	{
		return foot.fromBody + (at - foot.fromBody) * kCarried + InWorld(foot.hangs, heading);
	}

	// From the last frame shown, whatever the foot did then.
	void SaberLegs::LiftOff(std::size_t index, const Footfall& step, float yawSpeed)
	{
		auto& foot = m_feet[index];
		const auto& other = m_feet[1 - index];
		foot.step = step;
		foot.step.land = std::max(step.land, m_now + (step.to - Flat(foot.ball)).Length() / kQuickestMps);
		foot.flies = true;
		foot.down = false;
		foot.begin = m_now;
		foot.fromBall = foot.ball;
		foot.fromYaw = foot.yaw;
		foot.fromPitch = foot.pitch;
		foot.fromPitchSpeed = foot.pitchSpeed;
		foot.fromBody = m_shown.at;
		foot.late = {};
		const float heading = m_shown.heading;
		const Vec2  body = (m_shown.at - m_before.at) * (1.0f / m_shownDt), ball = Flat(foot.ball);
		foot.turn = WrapPi(m_facing - heading) + WrapPi(step.yaw - m_facing) - WrapPi(foot.yaw - heading);
		foot.fromOut = foot.out = WrapPi(foot.yaw - heading - m_hips.yaw.value) * foot.side;
		foot.hangs = InActor(ball - m_shown.at, heading);
		const Vec2 way = step.to - ball;
		foot.passes = std::min(std::clamp((Dot(way, Ahead(m_facing)) - 0.7f) / 0.6f, 0.0f, 1.0f),
			std::clamp((0.30f - Dot(ball - m_shown.at, Ahead(m_facing))) / 0.35f, 0.0f, 1.0f));
		foot.fade = std::min(foot.step.land - m_now, 0.20f);
		foot.drift = Flat(foot.speed) - body * kCarried - (RightOf(heading) * foot.hangs.y - Ahead(heading) * foot.hangs.x) * yawSpeed;
		foot.rise = foot.ball.z > 0.05f ? foot.speed.z : 0.4f * body.Length();  // A running foot kicks up behind.

		// Around the other leg instead of through it.
		const Vec2  spot = other.flies ? other.step.to : Flat(other.ball), out = RightOf(m_facing) * foot.side;
		const float near = std::clamp(Dot(spot - ball, way) / std::max(Dot(way, way), 1e-6f), 0.0f, 1.0f);
		foot.detour = out * (4.0f * near * (1.0f - near) * std::clamp(kRoomM - Dot(ball + way * near - spot, out), 0.0f, 0.15f));
	}

	void SaberLegs::TouchDown(std::size_t index)
	{
		auto& foot = m_feet[index];
		foot.pitch = Roll(foot, 1.0f, foot.step.land - foot.begin);
		foot.ball.z = m_floor + kHeelM * std::max(0.0f, -std::sin(foot.pitch));
		foot.flies = false;
		foot.down = true;
		foot.toes = 1.0f;
		foot.heelUp = foot.step.kind == Kind::kGather ? 14.0f * kDeg : 0.0f;
		foot.stoodAt = foot.step.land;
		foot.stoodHeight = foot.ball.z;
		foot.hasStoodPitch = false;
	}

	// The heel comes up, the toes come up, then the foot lands on its heel or its ball.
	float SaberLegs::Roll(const Foot& foot, float share, float sec) const
	{
		const bool  settles = foot.step.kind == Kind::kSettle;
		const float usual = std::max(settles ? std::min(foot.fromPitch, 45.0f * kDeg) : foot.fromPitch, (20.0f + 50.0f * foot.passes) * kDeg);
		const float peak = std::min(usual, std::max(foot.fromPitch, 0.0f) + 11.0f * 0.35f * sec);  // No faster than an ankle turns.
		const float slow = std::clamp((sec - 0.08f) / 0.12f, 0.0f, 1.0f);
		const float toes = (settles ? 4.0f : foot.step.kind == Kind::kLead ? -24.0f : 8.0f) * kDeg;
		const float lands = (settles ? 8.0f : foot.step.kind == Kind::kLead ? -10.0f : 16.0f) * kDeg * slow;
		const float at = share * sec;
		const Moving from{ foot.fromPitch, foot.fromPitchSpeed };
		const float straight = Hermite(at, 0.0f, from, sec, { lands, 0.0f }).value;  // For one that is about to land anyway.
		const float own = share < 0.35f ? Hermite(at, 0.0f, from, 0.35f * sec, { peak, 0.0f }).value :
			share < 0.78f ? Hermite(at, 0.35f * sec, { peak, 0.0f }, 0.78f * sec, { toes, 0.0f }).value :
			Hermite(at, 0.78f * sec, { toes, 0.0f }, sec, { lands, 0.0f }).value;
		return std::lerp(straight, own, slow);
	}

	SaberLegs::FootPose SaberLegs::Placed(std::size_t index, float t) const
	{
		const auto& foot = m_feet[index];
		const Quat  extra = Share(foot.extra, 1.0f - Smoothstep(0.0f, 0.12f, t - m_extraSince));
		return { extra * FootRotation(index, foot.yaw, foot.pitch), foot.ball + Rotate(extra, AnkleOf({}, foot.yaw, foot.pitch)) };
	}

	float SaberLegs::Within(float distance, float easy) const noexcept
	{
		const float from = easy * m_legM, room = kLongest * m_legM - from;
		return distance <= from ? distance : from + room * (1.0f - std::exp((from - distance) / room));
	}

	void SaberLegs::Swing(std::size_t index, float t, Vec2 at, float heading, const Vec3& joint, float hipsYaw)
	{
		auto& foot = m_feet[index];
		const float sec = foot.step.land - foot.begin, u = std::clamp((t - foot.begin) / sec, 0.0f, 1.0f), w = Smoothstep(0.0f, 1.0f, u);
		const float q = std::min((t - foot.begin) / foot.fade, 1.0f);
		const Vec2  over = (Hanging(foot, at, heading) + foot.late) * (1.0f - w) + foot.step.to * w + foot.drift * (foot.fade * q * (1.0f - q) * (1.0f - q)) + foot.detour * (4.0f * w * (1.0f - w));
		// Hips that turn more than half around do not flip the foot to their other side.
		foot.out += WrapPi((foot.fromYaw + foot.turn * w - hipsYaw) * foot.side - foot.out);
		const float far = foot.fromOut * (1.0f - w);
		foot.turnedIn = std::min(-kInRad, far);
		foot.yaw = hipsYaw + foot.side * std::clamp(foot.out, foot.turnedIn, std::max(kOutRad, far));
		foot.pitch = Roll(foot, u, sec);
		foot.toes = std::max(1.0f - Smoothstep(0.0f, 0.3f, u), Smoothstep(0.8f, 1.0f, u));  // Flat on the ground, straight in the air.
		const auto  heel = [](float pitch) { return kHeelM * std::max(0.0f, -std::sin(pitch)); };
		const float from = std::max(foot.fromBall.z - m_floor - heel(foot.fromPitch), 0.0f);
		const float slow = std::clamp((sec - 0.05f) / 0.10f, 0.0f, 1.0f), bow = std::pow(4.0f * u * (1.0f - u), 1.5f);
		const float comes = std::max(Hermite(u, 0.0f, { from, foot.rise * sec }, 1.0f, { 0.0f, 0.0f }).value, 0.0f);
		foot.ball = Over(over, m_floor + std::hypot(comes, slow * bow * (0.06f + 0.10f * foot.passes * (1.0f - u))) + heel(foot.pitch));
		// The leg gives way softly instead of running out.
		const Vec3  reach = Placed(index, t).ankle - joint;
		const float distance = RigMath::Length(reach);
		foot.ball = foot.ball + reach * (Within(distance, std::lerp(kEasy, kEasyInAir, std::min(3.0f * u, 1.0f))) / distance - 1.0f);
	}

	// How far the heel has to come up so that the leg does not run out, and whether even that falls short.
	SaberLegs::Heel SaberLegs::HeelRise(const Vec3& joint, const Foot& foot) const
	{
		const Vec3  hip = joint - foot.ball;
		const float ahead = Dot(Flat(hip), Ahead(foot.yaw));
		const float distance = RigMath::Length(hip - AnkleOf({}, foot.yaw, 0.0f)), allowed = Within(distance, kEasy);
		if (allowed == distance) return { 0.0f, false };
		const float spoke = std::hypot(m_ballBack, m_ballUp);
		const float turn = (RigMath::Dot(hip, hip) + spoke * spoke - allowed * allowed) / (2.0f * spoke * std::hypot(ahead, hip.z));
		return { std::max(std::atan2(ahead, hip.z) + std::asin(std::clamp(turn, -1.0f, 1.0f)) - std::atan2(m_ballUp, m_ballBack), 0.0f), turn > 1.0f };
	}

	// The ball stays. The foot turns on it once the hips drag it.
	bool SaberLegs::Stand(Foot& foot, float t, const Vec3& joint, float hipsYaw)
	{
		const float out = WrapPi(foot.yaw - hipsYaw) * foot.side;
		foot.turnedIn = std::min(-10.0f * kDeg, std::max(foot.turnedIn, out));
		foot.yaw = hipsYaw + foot.side * std::clamp(out, foot.turnedIn, kOutRad);
		const auto  heel = HeelRise(joint, foot);
		const float wanted = std::max(heel.pitch, t < m_hit ? foot.heelUp : 0.0f);
		if (!std::exchange(foot.hasStoodPitch, true)) foot.stoodPitch = foot.pitch - wanted;
		const float fade = 1.0f - Smoothstep(0.0f, foot.stoodPitch < 0.0f ? 0.05f : 0.12f, t - foot.stoodAt);
		foot.pitch = wanted + foot.stoodPitch * fade;
		foot.ball.z = m_floor + kHeelM * std::max(0.0f, -std::sin(foot.pitch)) + (foot.pitch >= 0.0f ? std::max(foot.stoodHeight - m_floor, 0.0f) * fade : 0.0f);
		return !heel.falls;
	}

	void SaberLegs::Apply(Pose& pose, const Pose& upper, Vec2 at, float heading, float dt)
	{
		const float t = m_now + dt, yawSpeed = WrapPi(m_shown.heading - m_before.heading) / m_shownDt;
		m_hips = { m_tracks.x.At(t), m_tracks.y.At(t), m_tracks.z.At(t), m_tracks.yaw.At(t), m_tracks.lean.At(t) };

		// The hips follow the chest halfway, and never wring the waist.
		Quat chestNow = Rotation(upper[m_limbs[kLeft].at.com]);
		for (const int joint : m_spine) {
			if (joint >= 0) chestNow = chestNow * Rotation(upper[joint]);
		}
		const float chest = HeadingOf(chestNow, m_chestBind), eased = Smoothstep(0.0f, 0.15f, t - m_extraSince);
		float yaw = m_hips.yaw.value + eased * std::clamp(0.5f * (chest - kChestAheadRad), -25.0f * kDeg, 25.0f * kDeg);
		yaw += eased * (std::clamp(yaw, chest - 50.0f * kDeg, chest + 50.0f * kDeg) - yaw);

		const auto& chain = m_limbs[kLeft].at;
		const Quat  hips = Share(m_extraHips, 1.0f - Smoothstep(0.0f, 0.2f, t - m_extraSince)) * Leaned(m_hips.lean.value) * Yawed(yaw - m_stanceHipsYaw) * m_stanceHips;
		const auto underFoot = [&](std::size_t leg) { return m_terrain[leg].HeightAt(Over(InActor(Flat(m_feet[leg].ball) - at, heading), 0.0f)); };
		for (const auto leg : { kLeft, kRight }) m_groundZ[leg] = underFoot(leg);
		const Vec3 toMiddle = Rotate(m_comBind, Position(pose[chain.hips])), onLevel{ m_hips.x.value, m_hips.y.value, m_hips.z.value };
		Math::ApproachCriticallyDamped(m_sinkM, m_sinkMps, Sink(hips, onLevel + toMiddle, pose, at, heading), 0.05f, dt);
		const Vec3 com = onLevel + Vec3{ 0.0f, 0.0f, m_sinkM };
		std::copy_n(std::array{ com.x, com.y, com.z }.data(), 3, pose[chain.com].pos);
		std::ranges::copy(m_comBind, pose[chain.com].rot);
		std::ranges::copy(Inverse(m_comBind) * hips, pose[chain.hips].rot);
		const Vec3 middle = com + toMiddle;

		for (const auto leg : { kLeft, kRight }) {
			auto& foot = m_feet[leg];
			const Vec3 local = middle + Rotate(hips, Position(pose[m_limbs[leg].at.thigh]));
			const Vec3 joint = Over(at + InWorld(Flat(local), heading), local.z - m_groundZ[leg]);
			const float hipsYaw = heading + yaw;
			const auto before = foot;
			if (foot.flies && t >= foot.step.land) {
				Swing(leg, foot.step.land, at, heading, joint, hipsYaw);
				TouchDown(leg);
			}
			if (!foot.flies) {
				if (auto* due = Due(leg)) {
					// A leg that runs out behind the body lets its foot go. On the way into a run, one on any side does.
					const auto heel = HeelRise(joint, foot);
					const bool runsOut = (m_leaves || Dot(Flat(joint - foot.ball), Ahead(m_facing)) > 0.0f) && (heel.falls || heel.pitch > kTiptoeRad);
					if (t >= due->lift || runsOut) {
						auto step = *due;
						if (step.kind == Kind::kSettle) step.land = std::min(step.land, t + 0.30f);
						Remove(due);
						LiftOff(leg, step, yawSpeed);
					}
				}
			}
			bool reaches = true;
			if (foot.flies) Swing(leg, t, at, heading, joint, hipsYaw);
			else reaches = Stand(foot, t, joint, hipsYaw);
			foot.strainedSec = reaches ? 0.0f : foot.strainedSec + dt;
			m_groundZ[leg] = underFoot(leg);

			const auto placed = Placed(leg, t);
			foot.speed = (foot.ball - before.ball) * (1.0f / dt);
			foot.yawSpeed = WrapPi(foot.yaw - before.yaw) / dt;
			foot.pitchSpeed = (foot.pitch - before.pitch) / dt;

			const auto inActor = [&](const Vec3& v) { return Over(InActor(Flat(v) - at, heading), v.z); };
			const Quat level = Yawed(-heading) * placed.rotation, tilt = Tilt(leg, foot.ball.z), rotation = tilt * level;
			const Vec3 up{ 0.0f, 0.0f, m_groundZ[leg] }, ball = inActor(foot.ball), ankle = ball + up + Rotate(tilt, inActor(placed.ankle) - ball);
			const Vec3 knee = Over(InActor(Ahead(hipsYaw) * 0.55f + Ahead(foot.yaw) * 0.45f, heading), 0.0f);
			Bend(pose, leg, hips, local, ankle, rotation, knee, foot.kneeOff * (1.0f - Smoothstep(0.0f, 0.15f, t - m_extraSince)));

			// The toes stay flat while the heel is up.
			const Vec2 side = RightOf(foot.yaw - heading);
			const Quat lift = About(Over(side, 0.0f), std::max(foot.pitch, 0.0f) * foot.toes);
			std::ranges::copy(Inverse(level) * lift * level * m_limbs[leg].toeBind, pose[m_limbs[leg].at.toe].rot);
		}
	}

	void SaberLegs::KeepOnFloor(Pose& pose) const
	{
		const auto shown = Read(pose);
		for (const auto leg : { kLeft, kRight }) {
			const float under = m_floor - shown.ball[leg].z;
			if (under <= 0.0f) continue;
			const Vec3 ankle = shown.ankle[leg] + Vec3{ 0, 0, under };
			Bend(pose, leg, shown.hips, shown.joint[leg], ankle, shown.foot[leg], KneeOf(shown, leg), 0.0f);
		}
	}

	void SaberLegs::Level(Pose& pose, float sunkM) const
	{
		if (std::ranges::none_of(m_terrain, &TerrainFootState::HasResidual)) return;
		const auto shown = Read(pose);
		const auto lowered = [](const Vec3& at, float by) { return Vec3{ at.x, at.y, at.z - by }; };
		pose[m_limbs[kLeft].at.com].pos[2] -= sunkM;
		for (const auto leg : { kLeft, kRight }) {
			const Vec3 ball = lowered(shown.ball[leg], m_terrain[leg].HeightAt(shown.ball[leg]));
			const Quat tilt = Inverse(Tilt(leg, ball.z));
			const Vec3 ankle = ball + Rotate(tilt, shown.ankle[leg] - shown.ball[leg]);
			Bend(pose, leg, shown.hips, lowered(shown.joint[leg], sunkM), ankle, tilt * shown.foot[leg], KneeOf(shown, leg), 0.0f);
		}
	}

	// Where the knee points.
	Vec3 SaberLegs::KneeOf(const Shown& shown, std::size_t leg) const
	{
		return RigMath::Cross(shown.ankle[leg] - shown.joint[leg], Rotate(shown.thigh[leg], m_limbs[leg].hinge));
	}

	// `joint` and `ankle` are the ends of the leg, `knee` the direction it bends to.
	void SaberLegs::Bend(Pose& pose, std::size_t leg, const Quat& hips, const Vec3& joint, const Vec3& ankle, const Quat& foot, const Vec3& knee, float kneeOff) const
	{
		const auto& limb = m_limbs[leg];
		const Vec3  upperLocal = Position(pose[limb.at.calf]), lowerLocal = Position(pose[limb.at.foot]);
		const float upper = RigMath::Length(upperLocal), lower = RigMath::Length(lowerLocal);
		const Vec3  along = RigMath::Normalize(ankle - joint, { 0, 0, -1 });
		const float distance = std::min(RigMath::Length(ankle - joint), 0.999f * (upper + lower));
		const Vec3  bends = Rotate(About(along, kneeOff), RigMath::Normalize(knee - along * RigMath::Dot(knee, along)));
		const float cosine = std::clamp((upper * upper + distance * distance - lower * lower) / (2.0f * upper * distance), -1.0f, 1.0f);
		const Vec3  toKnee = along * cosine + bends * std::sqrt(1.0f - cosine * cosine), hinge = RigMath::Cross(bends, along);
		const Quat  thigh = Aligned(RigMath::Normalize(upperLocal), limb.hinge, toKnee, hinge);
		const Quat  calf = Aligned(RigMath::Normalize(lowerLocal), limb.hingeOfCalf, RigMath::Normalize(along * distance - toKnee * upper), hinge);
		std::ranges::copy(Inverse(hips) * thigh, pose[limb.at.thigh].rot);
		std::ranges::copy(Inverse(thigh) * calf, pose[limb.at.calf].rot);
		std::ranges::copy(Inverse(calf) * foot, pose[limb.at.foot].rot);
	}
}
