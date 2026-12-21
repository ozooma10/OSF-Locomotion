#pragma once
#include "Animation/WallResponse.h"
#include "Telemetry/RigMath.h"

namespace OSF::Locomotion::Animation::WallData
{
#include "WallPoses.inc"
}

// Arm and finger rotations only. The physical controller owns the stop.
namespace OSF::Locomotion::Animation
{
	class WallReach
	{
		struct V
		{
			float x, y, z;
			V operator+(V b) const
			{
				return {x + b.x, y + b.y, z + b.z};
			}
			V operator-(V b) const
			{
				return {x - b.x, y - b.y, z - b.z};
			}
			V operator*(float k) const
			{
				return {x * k, y * k, z * k};
			}
			float dot(V b) const
			{
				return x * b.x + y * b.y + z * b.z;
			}
			V cross(V b) const
			{
				return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x};
			}
			float len() const
			{
				return std::sqrt(dot(*this));
			}
			V unit() const
			{
				return *this * (1.f / std::max(.00001f, len()));
			}
		};
		struct Q
		{
			float q[4]{0, 0, 0, 1};
			Q operator*(Q b) const
			{
				Q r;
				Math::QuatMul(q, b.q, r.q);
				return r;
			}
			Q inv() const
			{
				Q r;
				Math::QuatConj(q, r.q);
				return r;
			}
			V apply(const float* v) const
			{
				float u[3];
				Math::QuatRotVec(q, v, u);
				return {u[0], u[1], u[2]};
			}
			static Q basis(V x, V y, V z)
			{
				float b[16]{x.x, x.y, x.z, 0, y.x, y.y, y.z, 0, z.x, z.y, z.z};
				Q r;
				RigMath::MatrixToUnitQuat(b, r.q);
				return r;
			}
			static Q mix(Q a, Q b, float w)
			{
				Q r;
				Math::QuatSlerp(a.q, b.q, w, r.q);
				return r;
			}
			static Q read(const float* p)
			{
				return {{p[0], p[1], p[2], p[3]}};
			}
		};
		struct Joint
		{
			V pos{};
			Q rot{};
			void next(const Matching::InertialPoseJoint& j)
			{
				pos = pos + rot.apply(j.pos);
				rot = rot * Q::read(j.rot);
			}
		};
		static float ease(float t)
		{
			t = std::clamp(t, 0.f, 1.f);
			return t * t * (3 - 2 * t);
		}
		static Q guide(int v, int i, float phase)
		{
			const int a = std::clamp(int(phase), 0, 7);
			auto key = [&](int f) {
				Q r;
				for (int k = 0; k < 4; ++k)
					r.q[k] = WallData::kKeys[v][f][i][k] / 32767.f;
				Math::QuatNormalize(r.q);
				return r;
			};
			return Q::mix(key(a), key(a + 1), phase - a);
		}
		int m_ids[48]{};
		Q m_cached[48]{};
		float m_envelope = 0;
		bool m_bound = false;
		int m_take = -1;

	public:
		template <class Find> void Bind(Find find)
		{
			m_bound = true;
			for (int j = 0; j < 48; ++j)
			{
				m_ids[j] = find(WallData::kNames[j]);
				if (m_ids[j] < 0)
					m_bound = false;
			}
			Reset();
		}
		[[nodiscard]] bool Sprint() const noexcept { return m_take >= 2; }
		[[nodiscard]] bool Active() const noexcept { return m_take >= 0 && m_envelope > .55f; }
		void Reset() noexcept
		{
			m_envelope = 0;
			m_take = -1;
		}
		// Stop the reach immediately on ownership changes. When intent breaks, fade
		// the previous local rotations without chasing the wall through a turn.
		void Apply(std::vector<Matching::InertialPoseJoint>& pose, const ArmClearanceChainIndices& chain, bool allowed,
				   bool requested, float speed, float nx, float ny, float distance, float heading, float dt, bool suit,
				   Telemetry::WallReachTrace* trace = nullptr) noexcept
		{
			if (trace) {
				trace->distance = distance;
				trace->requested = requested ? 1.f : 0.f;
			}
			if (!m_bound || !allowed || !chain.Valid() || !(dt > 0 && dt <= .15f))
			{
				Reset();
				return;
			}
			if (m_take < 0 && (!requested || speed < WallResponse::kMinReachSpeed))
				return;
			auto valid = [&](int idx) { return static_cast<std::size_t>(idx) < pose.size(); };
			if (!valid(chain.com))
			{
				Reset();
				return;
			}
			for (int i : m_ids)
				if (!valid(i))
				{
					Reset();
					return;
				}
			Joint chest;
			chest.next(pose[chain.com]);
			for (int i : chain.spine)
			{
				if (!valid(i))
				{
					Reset();
					return;
				}
				chest.next(pose[i]);
			}
			const float s = std::sin(heading), c = std::cos(heading);
			const V front = {-c * nx + s * ny, -s * nx - c * ny, 0};
			const V right = {front.y, -front.x, 0}, up = {0, 0, 1};
			const V facing = chest.rot.apply(forward);
			const float facingDot = front.dot(facing);
			if (trace) trace->facingDot = facingDot;
			const bool reach = requested && facingDot > .48f;
			if (reach && m_take < 0)
			{
				Joint l = chest, r = chest;
				for (int i = 0; i < 4; i++)
				{
					l.next(pose[m_ids[i]]);
					r.next(pose[m_ids[24 + i]]);
				}
				m_take = (speed > 4.65f ? 2 : 0) + (front.dot(l.pos - r.pos) > 0 ? 1 : 0);
			}
			if (m_take < 0)
				return;
			m_envelope = std::clamp(m_envelope + dt * (reach ? (m_take >= 2 ? 5.8f : 4.5f) : -10.f), 0.f, 1.f);
			if (m_envelope <= 0)
			{
				Reset();
				return;
			}
			const float weight = ease(m_envelope);
			if (trace) {
				trace->weight = weight;
				trace->take = float(m_take + 1);
			}
			if (reach)
			{
				for (int j = 0; j < 48; ++j)
					m_cached[j] = guide(m_take, j, 8 * m_envelope);
				for (int side = 0; side < 2; ++side)
				{
					const float sign = side == 0 ? -1.f : 1.f;
					const int i = 24 * side;
					Joint parent = chest;
					const auto& clav = pose[m_ids[i]];
					parent.pos = parent.pos + chest.rot.apply(clav.pos);
					parent.rot = chest.rot * m_cached[i];
					const V shoulder = parent.pos + parent.rot.apply(pose[m_ids[i + 1]].pos);
					const float a = pose[m_ids[i + 2]].pos[0], b = pose[m_ids[i + 3]].pos[0];
					if (!(a > .12f && a < .42f && b > .12f && b < .42f))
					{
						Reset();
						if (trace) trace->weight = 0.f;
						return;
					}
					const float h = (m_take >= 2 ? 1.32f : 1.36f) + ((m_take & 1) == side ? .014f : -.014f);
					const V target =
						front * (distance - (suit ? .055f : .035f)) + right * (sign * (suit ? .255f : .225f)) + up * h;
					const V line = target - shoulder, dir = line.unit();
					const float d = std::clamp(line.len(), std::abs(a - b) + .015f, a + b - .012f);
					const float along = (a * a - b * b + d * d) / (2 * d);
					const V pole = right * (sign * .74f) - front * .52f - up;
					const V out = (pole - dir * pole.dot(dir)).unit();
					const V elbow = shoulder + dir * along + out * std::sqrt(std::max(0.f, a * a - along * along));
					const V u = (elbow - shoulder).unit(), v = (shoulder + dir * d - elbow).unit();
					const V z = u.cross(v).unit() * sign;
					if (!(z.dot(z) > .99f))
					{
						Reset();
						if (trace) trace->weight = 0.f;
						return;
					}
					const Q upper = Q::basis(u, z.cross(u), z), lower = Q::basis(v, z.cross(v), z);
					const V finger = (up + right * (sign * .125f) + front * .015f).unit();
					const V across = (right * (-1.f) + up * (sign * .125f)).unit();
					const Q palm = Q::basis(finger, across, finger.cross(across));
					const float lock = ease((m_envelope - .28f) / .72f);
					m_cached[i + 1] = Q::mix(m_cached[i + 1], parent.rot.inv() * upper, lock);
					m_cached[i + 2] = Q::mix(m_cached[i + 2], upper.inv() * lower, lock);
					m_cached[i + 3] = Q::mix(m_cached[i + 3], lower.inv() * palm, lock);
				}
			}
			for (int i = 0; i < 48; ++i)
			{
				auto& j = pose[m_ids[i]];
				const Q result = Q::mix(Q::read(j.rot), m_cached[i], weight);
				std::copy_n(result.q, 4, j.rot);
			}
			for (int i = 0; i < 2; ++i)
			{
				// Slerping the local rotations can swing the wrist *through*
				// the wall between two clear endpoints. Limit that arc after
				// blending. Rotate about the shoulder and keep the original
				// palm orientation so the fingers do not roll into the plane.
				const int first = 24 * i;
				Joint parent = chest;
				parent.next(pose[m_ids[first]]);
				auto& arm = pose[m_ids[first + 1]];
				auto& forearm = pose[m_ids[first + 2]];
				auto& hand = pose[m_ids[first + 3]];
				Joint shoulder = parent;
				shoulder.next(arm);
				Joint j = shoulder;
				j.next(forearm);
				j.next(hand);
				const V radius = j.pos - shoulder.pos;
				const float length = radius.len();
				const float along = front.dot(radius);
				constexpr float fingerAxis[3] = {1, 0, 0};
				const float fingerDepth = .14f * std::max(0.f, front.dot(j.rot.apply(fingerAxis)) - .025f);
				const float limit = distance - front.dot(shoulder.pos) - (suit ? .055f : .035f) - fingerDepth;
				if (along > limit + .0001f && length > .06f)
				{
					const auto angle = [&](float p) { return std::acos(std::clamp(p / length, -1.f, 1.f)); };
					const V axis = front.cross(radius);
					const float worldAxis[] = {axis.x, axis.y, axis.z};
					const V local = parent.rot.inv().apply(worldAxis);
					const float localAxis[] = {local.x, local.y, local.z};
					Q delta;
					const float correction = std::min(.52f, angle(limit) - angle(along)) * ease(weight / .15f);
					Math::QuatAxisAngle(localAxis, correction, delta.q);
					const Q adjusted = delta * Q::read(arm.rot);
					std::copy_n(adjusted.q, 4, arm.rot);
					Joint elbow = parent;
					elbow.next(arm);
					elbow.next(forearm);
					const Q aligned = elbow.rot.inv() * j.rot;
					std::copy_n(aligned.q, 4, hand.rot);
					j = elbow;
					j.next(hand);
				}
				if (trace) {
					trace->wristClearance[i] = distance - front.dot(j.pos);
					trace->wristZ[i] = j.pos.z;
				}
			}
		}

	private:
		static constexpr float forward[3]{0, 1, 0};
	};
} // namespace OSF::Locomotion::Animation
