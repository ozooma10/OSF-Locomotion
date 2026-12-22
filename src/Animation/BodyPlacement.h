#pragma once

// Engine-free fit of the third-person body under the first-person camera.

#include "Math/LocomotionMath.h"
#include "Telemetry/RigMath.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace OSF::Locomotion::Animation
{
	// Starfield's first-person camera barely moves, while a jog swings the chest about 40 degrees a few
	// centimetres below it. The chest is held upright and nearly facing the view, and the neck near a fixed
	// place under the eye. The legs keep their full motion.
	class BodyPlacement
	{
	public:
		using Vec3 = RigMath::Vec3;

		static constexpr float kTurnKept = 0.25f;
		static constexpr float kSwayKept = 0.10f;  // A centimetre is about 30 pixels at this distance.
		static constexpr float kNeckBehindEyeM = 0.26f;
		static constexpr float kNeckBelowEyeM = 0.23f;
		// Slower than a stride, so the body follows the resting neck and the spine takes the sway.
		static constexpr float kRestSec = 0.40f;
		static constexpr float kMaxOffsetM = 1.05f;  // A sprint start leaves the camera 0.5 m behind the root.
		static constexpr float kMaxSpineShiftM = 0.15f;
		static constexpr float kMaxSpineLiftM = 0.35f;
		static constexpr float kMaxGroundedBodyLiftM = 0.10f;  // Keeps the feet near the floor.
		static constexpr float kMaxAirborneBodyLiftM = 0.40f;
		static constexpr float kBodyLiftSec = 0.06f;
		static constexpr float kEyeStepNoiseM = 0.004f;
		static constexpr float kMaxEyeLeadM = 0.05f;

		// World axes, relative to the actor root.
		struct Pose
		{
			Vec3 spine{};
			Vec3 neck{};
			Vec3 right{};  // Across the chest. Any length.
		};

		// World axes. The turn is about the spine joint, a quaternion in (x, y, z, w) order.
		struct Edit
		{
			Vec3                 body{};
			Vec3                 spine{};
			std::array<float, 4> turn{ 0.0f, 0.0f, 0.0f, 1.0f };
		};

		void Reset() noexcept { *this = {}; }

		// The camera is read before it moves for the frame being drawn. Starts and stops shift it against the
		// root by centimetres a frame, so carry the last step on. Steady travel only has noise.
		[[nodiscard]] static Vec3 LeadEye(const Vec3& last, const Vec3& eye) noexcept
		{
			const Vec3  step{ eye.x - last.x, eye.y - last.y, 0.0f };
			const float length = RigMath::LengthXY(step);
			if (!(length > kEyeStepNoiseM)) return eye;
			return eye + step * (std::min(length - kEyeStepNoiseM, kMaxEyeLeadM) / length);
		}

		[[nodiscard]] Edit Place(const Pose& pose, const Vec3& eye, float yawRad, bool airborne, float deltaTime) noexcept
		{
			if (!pose.spine.IsFinite() || !pose.neck.IsFinite() || !pose.right.IsFinite() || !eye.IsFinite()) return {};

			Edit edit{ .turn = CalmTurn(pose, yawRad) };
			const Vec3 neck = ToView(pose.spine + RigMath::QuatRotate(edit.turn.data(), pose.neck - pose.spine), yawRad);
			m_rest = m_ready ? m_rest + (neck - m_rest) * Blend(deltaTime, kRestSec) : neck;

			const Vec3 place = ToView(eye, yawRad) - Vec3{ 0.0f, kNeckBehindEyeM, kNeckBelowEyeM };
			const Vec3 total = place + (neck - m_rest) * kSwayKept - neck;
			const Vec3 resting = place - m_rest;

			Vec3 spine = LimitXY(total - resting, kMaxSpineShiftM);
			Vec3 body = LimitXY(total - spine, kMaxOffsetM);
			const float maxLift = airborne ? kMaxAirborneBodyLiftM : kMaxGroundedBodyLiftM;
			const float lift = std::clamp(resting.z, -maxLift, maxLift);
			m_bodyLift = m_ready ? m_bodyLift + (lift - m_bodyLift) * Blend(deltaTime, kBodyLiftSec) : lift;
			body.z = m_bodyLift;
			spine.z = std::clamp(total.z - m_bodyLift, -kMaxSpineLiftM, kMaxSpineLiftM);
			m_ready = true;

			edit.body = ToWorld(body, yawRad);
			edit.spine = ToWorld(spine, yawRad);
			return edit;
		}

		// Clockwise yaw off the view, roll and forward lean of the chest.
		[[nodiscard]] static Vec3 ChestAngles(const Pose& pose, float yawRad) noexcept
		{
			const auto axes = ChestAxes(pose, yawRad);
			const Vec3 right = ToView(axes[0], yawRad);
			const Vec3 up = ToView(axes[2], yawRad);
			return { std::atan2(-right.y, right.x), std::atan2(right.z, std::hypot(right.x, right.y)), std::atan2(up.y, up.z) };
		}

		// Right, forward, up. Heading is clockwise from +Y.
		[[nodiscard]] static Vec3 ToView(const Vec3& world, float yawRad) noexcept
		{
			const float s = std::sin(yawRad);
			const float c = std::cos(yawRad);
			return { world.x * c - world.y * s, world.x * s + world.y * c, world.z };
		}

		[[nodiscard]] static Vec3 ToWorld(const Vec3& view, float yawRad) noexcept { return ToView(view, -yawRad); }

	private:
		[[nodiscard]] static std::array<Vec3, 3> ChestAxes(const Pose& pose, float yawRad) noexcept
		{
			const Vec3 up = RigMath::Normalize(pose.neck - pose.spine, { 0.0f, 0.0f, 1.0f });
			const Vec3 right = RigMath::Normalize(pose.right - up * RigMath::Dot(pose.right, up), ToWorld({ 1.0f, 0.0f, 0.0f }, yawRad));
			return { right, RigMath::Cross(up, right), up };
		}

		// Undoes the chest's lean and most of its turn and roll. Lean differs between running forward and
		// backward, so a kept share would move the chest in view on every start and reversal.
		[[nodiscard]] static std::array<float, 4> CalmTurn(const Pose& pose, float yawRad) noexcept
		{
			const auto chest = ChestAxes(pose, yawRad);
			const std::array view{ ToWorld({ 1.0f, 0.0f, 0.0f }, yawRad), ToWorld({ 0.0f, 1.0f, 0.0f }, yawRad), Vec3{ 0.0f, 0.0f, 1.0f } };
			Vec3  axis{};  // Length is twice the sine of the angle.
			float trace = 0.0f;
			for (std::size_t i = 0; i < view.size(); ++i) {
				axis = axis + RigMath::Cross(view[i], chest[i]);
				trace += RigMath::Dot(view[i], chest[i]);
			}
			const float angle = std::atan2(RigMath::Length(axis), trace - 1.0f);
			const Vec3 lean = view[0] * RigMath::Dot(axis, view[0]);
			const Vec3 undo = (axis - lean) * (1.0f - kTurnKept) + lean;
			const float share = RigMath::Length(undo) / std::max(RigMath::Length(axis), 1e-6f);
			std::array<float, 4> turn{};
			const float raw[3]{ undo.x, undo.y, undo.z };
			Math::QuatAxisAngle(raw, -share * angle, turn.data());
			return turn;
		}

		[[nodiscard]] static Vec3 LimitXY(Vec3 v, float limit) noexcept
		{
			if (const float length = RigMath::LengthXY(v); length > limit) {
				v.x *= limit / length;
				v.y *= limit / length;
			}
			return v;
		}

		[[nodiscard]] static float Blend(float deltaTime, float seconds) noexcept
		{
			return 1.0f - std::exp(-std::max(deltaTime, 0.0f) / seconds);
		}

		Vec3  m_rest{};  // Neck without the gait's sway, view frame.
		float m_bodyLift = 0.0f;
		bool  m_ready = false;
	};
}
