#pragma once

// Engine-free Starfield rig math, ancestor FK, foot-slip tracking, and CSV formatting.
// Starfield NiTransform layout (16 floats, 64 bytes):
//   [0..2]   rotation row 0 (pad [3])
//   [4..6]   rotation row 1 (pad [7])
//   [8..10]  rotation row 2 (pad [11])
//   [12..14] translation (x, y, z)
//   [15]     uniform scale
// Rotation is applied to row vectors: v_out = v.x * row0 + v.y * row1 + v.z * row2.

#include "Math/LocomotionMath.h"
#include "Telemetry/MovementTrace.h"
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
#	include "Telemetry/ControllerTrace.h"
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <string_view>

namespace OSF::Locomotion::RigMath
{
	// Models may reuse the same address while the skeleton or its buffers are rebuilt.
	struct RigIdentity
	{
		const void* model;
		const void* rig;
		const void* localData;
		const void* nodesData;
		std::uint32_t boneCount;
		std::uint32_t nodeCount;

		bool operator==(const RigIdentity&) const = default;
	};

	struct FailedRigBinding
	{
		RigIdentity identity{};
		std::uint32_t skipCount = 0;

		void Remember(RigIdentity key) noexcept
		{
			identity = key;
			skipCount = 30;  // Bound the delay even when nodes are filled in place.
		}

		bool ShouldSkip(const RigIdentity& key) noexcept
		{
			if (!skipCount || identity != key) return false;
			--skipCount;
			return true;
		}
	};

	struct Vec3
	{
		float x = 0.0f;
		float y = 0.0f;
		float z = 0.0f;

		[[nodiscard]] bool IsFinite() const noexcept
		{
			return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
		}
	};

	inline Vec3 operator+(const Vec3& a, const Vec3& b) noexcept { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
	inline Vec3 operator-(const Vec3& a, const Vec3& b) noexcept { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
	inline Vec3 operator*(const Vec3& a, float s) noexcept { return { a.x * s, a.y * s, a.z * s }; }

	[[nodiscard]] inline float Dot(const Vec3& a, const Vec3& b) noexcept
	{
		return a.x * b.x + a.y * b.y + a.z * b.z;
	}

	[[nodiscard]] inline float Length(const Vec3& v) noexcept
	{
		return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
	}

	// Shortens a vector smoothly towards the limit and keeps its direction.
	[[nodiscard]] inline Vec3 SoftLimit(const Vec3& v, float limit) noexcept
	{
		const float length = Length(v);
		return length > 1e-6f ? v * (Math::SoftClamp(length, limit) / length) : v;
	}

	[[nodiscard]] inline float LengthXY(const Vec3& v) noexcept
	{
		return std::sqrt(v.x * v.x + v.y * v.y);
	}

	[[nodiscard]] inline Vec3 Cross(const Vec3& a, const Vec3& b) noexcept
	{
		return {
			a.y * b.z - a.z * b.y,
			a.z * b.x - a.x * b.z,
			a.x * b.y - a.y * b.x,
		};
	}

	[[nodiscard]] inline Vec3 Normalize(const Vec3& v, const Vec3& fallback = { 0.0f, 1.0f, 0.0f }) noexcept
	{
		const float len = Length(v);
		if (len <= 1e-6f || !std::isfinite(len)) {
			return fallback;
		}
		const float inv = 1.0f / len;
		return { v.x * inv, v.y * inv, v.z * inv };
	}

	[[nodiscard]] inline Vec3 QuatRotate(const float q[4], const Vec3& v) noexcept
	{
		const float in[3]{ v.x, v.y, v.z };
		float out[3];
		Math::QuatRotVec(q, in, out);
		return { out[0], out[1], out[2] };
	}

	// Shortest-arc unit quaternion mapping unit vector u -> unit vector v.
	inline void QuatFromVectors(const Vec3& inputU, const Vec3& inputV, float out[4]) noexcept
	{
		const Vec3 u = Normalize(inputU);
		const Vec3 v = Normalize(inputV);
		const float d = std::clamp(Dot(u, v), -1.0f, 1.0f);
		if (d < -0.999995f) {
			Vec3 axis = Cross({ 1.0f, 0.0f, 0.0f }, u);
			if (Length(axis) < 1e-3f) {
				axis = Cross({ 0.0f, 1.0f, 0.0f }, u);
			}
			axis = Normalize(axis);
			out[0] = axis.x;
			out[1] = axis.y;
			out[2] = axis.z;
			out[3] = 0.0f;
			return;
		}
		const Vec3 c = Cross(u, v);
		out[0] = c.x;
		out[1] = c.y;
		out[2] = c.z;
		out[3] = 1.0f + d;
		Math::QuatNormalize(out);
	}

	struct Transform
	{
		Vec3  row0{ 1.0f, 0.0f, 0.0f };
		Vec3  row1{ 0.0f, 1.0f, 0.0f };
		Vec3  row2{ 0.0f, 0.0f, 1.0f };
		Vec3  pos{ 0.0f, 0.0f, 0.0f };
		float scale = 1.0f;

		[[nodiscard]] bool IsValid() const noexcept
		{
			return row0.IsFinite() && row1.IsFinite() && row2.IsFinite() &&
			       pos.IsFinite() && std::isfinite(scale) && scale > 1e-5f;
		}
	};

	[[nodiscard]] inline std::optional<Transform> ReadNiTransform(const float* slot16) noexcept
	{
		if (!slot16) {
			return std::nullopt;
		}
		Transform t{
			.row0 = { slot16[0], slot16[1], slot16[2] },
			.row1 = { slot16[4], slot16[5], slot16[6] },
			.row2 = { slot16[8], slot16[9], slot16[10] },
			.pos = { slot16[12], slot16[13], slot16[14] },
			.scale = slot16[15],
		};
		return t.IsValid() ? std::optional<Transform>{ t } : std::nullopt;
	}

	// Row-vector rotation: v * R.
	[[nodiscard]] inline Vec3 RotateRowVec(const Transform& t, const Vec3& v) noexcept
	{
		return {
			v.x * t.row0.x + v.y * t.row1.x + v.z * t.row2.x,
			v.x * t.row0.y + v.y * t.row1.y + v.z * t.row2.y,
			v.x * t.row0.z + v.y * t.row1.z + v.z * t.row2.z,
		};
	}

	[[nodiscard]] inline Vec3 TransformPoint(const Transform& parent, const Vec3& local) noexcept
	{
		return parent.pos + RotateRowVec(parent, local) * parent.scale;
	}

	// World point -> actor-local space (assumes orthonormal rotation rows).
	[[nodiscard]] inline Vec3 InversePoint(const Transform& parent, const Vec3& world) noexcept
	{
		const Vec3 d = world - parent.pos;
		const float invScale = 1.0f / parent.scale;
		return {
			Dot(d, parent.row0) * invScale,
			Dot(d, parent.row1) * invScale,
			Dot(d, parent.row2) * invScale,
		};
	}

	// Compose parent * local in Starfield row-vector convention: R_out = R_local * R_parent.
	[[nodiscard]] inline Transform Compose(const Transform& parent, const Transform& local) noexcept
	{
		return {
			.row0 = RotateRowVec(parent, local.row0),
			.row1 = RotateRowVec(parent, local.row1),
			.row2 = RotateRowVec(parent, local.row2),
			.pos = TransformPoint(parent, local.pos),
			.scale = parent.scale * local.scale,
		};
	}

	// The local transform for which Compose(parent, local) gives child.
	[[nodiscard]] inline Transform Relative(const Transform& parent, const Transform& child) noexcept
	{
		const auto unrotate = [&](const Vec3& v) noexcept -> Vec3 {
			return { Dot(v, parent.row0), Dot(v, parent.row1), Dot(v, parent.row2) };
		};
		return {
			.row0 = unrotate(child.row0),
			.row1 = unrotate(child.row1),
			.row2 = unrotate(child.row2),
			.pos = InversePoint(parent, child.pos),
			.scale = child.scale / parent.scale,
		};
	}

	// Converts a 16-float Starfield NiTransform (row-vector 3x3 basis at [0..2], [4..6], [8..10])
	// to a unit quaternion in (x, y, z, w) order matching ozz/glTF. Normalizes basis rows first
	// so non-unit bone scale does not distort the rotation.
	inline void MatrixToUnitQuat(const float* slot16, float outXyzw[4]) noexcept
	{
		if (!slot16) {
			outXyzw[0] = outXyzw[1] = outXyzw[2] = 0.0f;
			outXyzw[3] = 1.0f;
			return;
		}
		// Each lane is one basis row. Keep the scalar sum order and use full
		// precision division. Invalid or tiny axes pass through unchanged.
		auto xAxis = _mm_loadu_ps(slot16);
		auto yAxis = _mm_loadu_ps(slot16 + 4);
		auto zAxis = _mm_loadu_ps(slot16 + 8);
		auto padding = _mm_setr_ps(1.f, 0.f, 0.f, 0.f);
		_MM_TRANSPOSE4_PS(xAxis, yAxis, zAxis, padding);
		const auto lenSq = _mm_add_ps(_mm_add_ps(_mm_mul_ps(xAxis, xAxis), _mm_mul_ps(yAxis, yAxis)), _mm_mul_ps(zAxis, zAxis));
		const auto valid = _mm_and_ps(_mm_cmpgt_ps(lenSq, _mm_set1_ps(1e-12f)),
		                              _mm_cmple_ps(lenSq, _mm_set1_ps(std::numeric_limits<float>::max())));
		const auto one = _mm_set1_ps(1.f);
		const auto safe = _mm_or_ps(_mm_and_ps(valid, lenSq), _mm_andnot_ps(valid, one));
		const auto invLength = _mm_div_ps(one, _mm_sqrt_ps(safe));
		alignas(16) float u[12];
		_mm_store_ps(u, _mm_mul_ps(xAxis, invLength));
		_mm_store_ps(u + 4, _mm_mul_ps(yAxis, invLength));
		_mm_store_ps(u + 8, _mm_mul_ps(zAxis, invLength));
		const float m00 = u[0], m01 = u[1], m02 = u[2];
		const float m10 = u[4], m11 = u[5], m12 = u[6];
		const float m20 = u[8], m21 = u[9], m22 = u[10];
		const float trace = m00 + m11 + m22;
		float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;
		if (trace > 0.0f) {
			const float s = std::sqrt(trace + 1.0f) * 2.0f;
			w = 0.25f * s;
			x = (m21 - m12) / s;
			y = (m02 - m20) / s;
			z = (m10 - m01) / s;
		} else if (m00 > m11 && m00 > m22) {
			const float s = std::sqrt(1.0f + m00 - m11 - m22) * 2.0f;
			w = (m21 - m12) / s;
			x = 0.25f * s;
			y = (m01 + m10) / s;
			z = (m02 + m20) / s;
		} else if (m11 > m22) {
			const float s = std::sqrt(1.0f + m11 - m00 - m22) * 2.0f;
			w = (m02 - m20) / s;
			x = (m01 + m10) / s;
			y = 0.25f * s;
			z = (m12 + m21) / s;
		} else {
			const float s = std::sqrt(1.0f + m22 - m00 - m11) * 2.0f;
			w = (m10 - m01) / s;
			x = (m02 + m20) / s;
			y = (m12 + m21) / s;
			z = 0.25f * s;
		}
		const float n2 = x * x + y * y + z * z + w * w;
		if (n2 > 1e-12f && std::isfinite(n2)) {
			const float inv = 1.0f / std::sqrt(n2);
			outXyzw[0] = x * inv;
			outXyzw[1] = y * inv;
			outXyzw[2] = z * inv;
			outXyzw[3] = w * inv;
		} else {
			outXyzw[0] = outXyzw[1] = outXyzw[2] = 0.0f;
			outXyzw[3] = 1.0f;
		}
	}

	// Write the three padded NiTransform rows. Leave translation and scale untouched.
	inline void QuatToMatrix3x3(const float qXyzw[4], float* rows) noexcept
	{
		// Each lane evaluates the same terms for the cyclic pairs xy, yz, zx.
		const auto q = _mm_loadu_ps(qXyzw);
		const auto yzx = _mm_shuffle_ps(q, q, _MM_SHUFFLE(3, 0, 2, 1));
		const auto zxy = _mm_shuffle_ps(q, q, _MM_SHUFFLE(3, 1, 0, 2));
		const auto w = _mm_shuffle_ps(q, q, _MM_SHUFFLE(3, 3, 3, 3));
		const auto squares = _mm_add_ps(_mm_mul_ps(yzx, yzx), _mm_mul_ps(zxy, zxy));
		const auto products = _mm_mul_ps(q, yzx);
		const auto twist = _mm_mul_ps(w, zxy);
		const auto two = _mm_set1_ps(2.f);
		const auto diag = _mm_sub_ps(_mm_set1_ps(1.f), _mm_mul_ps(two, squares));
		const auto plus = _mm_mul_ps(two, _mm_add_ps(products, twist));
		const auto minus = _mm_mul_ps(two, _mm_sub_ps(products, twist));

		// [d0 p0 m2 0], [m0 d1 p1 0], [p2 m1 d2 0] in the engine's row-vector convention.
		const auto zero = _mm_setzero_ps();
		const auto row0 = _mm_movelh_ps(_mm_unpacklo_ps(diag, plus), _mm_unpackhi_ps(minus, zero));
		const auto row1 = _mm_shuffle_ps(_mm_unpacklo_ps(minus, diag), _mm_unpacklo_ps(plus, zero), _MM_SHUFFLE(3, 2, 3, 0));
		const auto row2 = _mm_shuffle_ps(_mm_unpacklo_ps(_mm_movehl_ps(plus, plus), minus), _mm_unpackhi_ps(diag, zero), _MM_SHUFFLE(1, 0, 3, 0));
		_mm_storeu_ps(rows, row0);
		_mm_storeu_ps(rows + 4, row1);
		_mm_storeu_ps(rows + 8, row2);
	}

	// Walks rig->parents from boneIndex up to a root slot (in rig->order[0..rootCount) or [0..rootCount))
	// and composes against rootTransform. Matches BGSModelNode::Update compose semantics.
	[[nodiscard]] inline std::optional<Transform> ComposeBoneWorld(
		const float*          localBuffer16,
		const std::uint16_t*  parents,
		const std::uint16_t*  order,
		std::uint32_t         rootCount,
		std::uint16_t         rigBoneCount,
		std::uint16_t         boneIndex,
		const Transform&      rootTransform) noexcept
	{
		if (!localBuffer16 || !parents || rootCount == 0 ||
			rootCount > rigBoneCount || boneIndex >= rigBoneCount || !rootTransform.IsValid()) {
			return std::nullopt;
		}

		const auto isRoot = [&](std::uint16_t slot) noexcept {
			if (!order) {
				return slot < rootCount;
			}
			for (std::uint32_t i = 0; i < rootCount; ++i) {
				if (order[i] == slot) {
					return true;
				}
			}
			return false;
		};

		auto currentLocal = ReadNiTransform(localBuffer16 + static_cast<std::size_t>(boneIndex) * 16);
		if (!currentLocal) {
			return std::nullopt;
		}

		Transform chain = *currentLocal;
		std::uint16_t child = boneIndex;
		for (std::uint32_t depth = 0; depth < rigBoneCount; ++depth) {
			if (isRoot(child)) {
				return Compose(rootTransform, chain);
			}
			const std::uint16_t parent = parents[child];
			if (parent >= rigBoneCount || parent == child) {
				return std::nullopt;
			}
			const auto parentLocal = ReadNiTransform(localBuffer16 + static_cast<std::size_t>(parent) * 16);
			if (!parentLocal) {
				return std::nullopt;
			}
			chain = Compose(*parentLocal, chain);
			child = parent;
		}
		return std::nullopt;
	}

	// Tracks planted-foot horizontal world drift across a capture.
	// A foot counts as planted when its ankle height above the actor root Z is <= plantHeightBand.
	class FootSlipTracker
	{
	public:
		struct SideStats
		{
			std::uint32_t plantedFrames = 0;
			std::uint32_t contactWindows = 0;
			float         totalDriftM = 0.0f;
			float         maxWindowDriftM = 0.0f;
			float         peakSlipSpeedMps = 0.0f;
		};

		explicit FootSlipTracker(float plantHeightBandM = 0.16f) noexcept :
			m_plantHeightBandM(plantHeightBandM)
		{}

		void Reset() noexcept
		{
			m_sides = {};
			m_stats = {};
			m_peakCapsuleSpeedMps = 0.0f;
			m_maxPreFkErrM = 0.0f;
			m_frames = 0;
		}

		void Update(
			float       deltaTime,
			float       capsuleSpeedMps,
			float       rootZ,
			const Vec3& leftFootWorld,
			const Vec3& rightFootWorld,
			float       preFkErrL,
			float       preFkErrR) noexcept
		{
			++m_frames;
			if (std::isfinite(capsuleSpeedMps)) {
				m_peakCapsuleSpeedMps = std::max(m_peakCapsuleSpeedMps, capsuleSpeedMps);
			}
			if (std::isfinite(preFkErrL)) {
				m_maxPreFkErrM = std::max(m_maxPreFkErrM, preFkErrL);
			}
			if (std::isfinite(preFkErrR)) {
				m_maxPreFkErrM = std::max(m_maxPreFkErrM, preFkErrR);
			}
			UpdateSide(0, deltaTime, rootZ, leftFootWorld);
			UpdateSide(1, deltaTime, rootZ, rightFootWorld);
		}

		[[nodiscard]] std::uint32_t Frames() const noexcept { return m_frames; }
		[[nodiscard]] float         PeakCapsuleSpeedMps() const noexcept { return m_peakCapsuleSpeedMps; }
		[[nodiscard]] float         MaxPreFkErrM() const noexcept { return m_maxPreFkErrM; }
		[[nodiscard]] SideStats     Left() const noexcept { return m_stats[0]; }
		[[nodiscard]] SideStats     Right() const noexcept { return m_stats[1]; }

	private:
		struct SideState
		{
			bool  wasPlanted = false;
			Vec3  prevPos{};
			float currentWindowDriftM = 0.0f;
		};

		void UpdateSide(std::size_t idx, float deltaTime, float rootZ, const Vec3& pos) noexcept
		{
			auto& state = m_sides[idx];
			auto& stat = m_stats[idx];
			const bool planted = pos.IsFinite() && std::isfinite(rootZ) &&
			                     (pos.z - rootZ) <= m_plantHeightBandM;
			if (planted) {
				++stat.plantedFrames;
				if (!state.wasPlanted) {
					++stat.contactWindows;
					state.currentWindowDriftM = 0.0f;
				} else {
					const float step = LengthXY(pos - state.prevPos);
					if (std::isfinite(step) && step < 1.0f) {  // ignore teleports
						stat.totalDriftM += step;
						state.currentWindowDriftM += step;
						stat.maxWindowDriftM = std::max(stat.maxWindowDriftM, state.currentWindowDriftM);
						if (deltaTime > 1e-4f) {
							stat.peakSlipSpeedMps = std::max(stat.peakSlipSpeedMps, step / deltaTime);
						}
					}
				}
				state.prevPos = pos;
			} else {
				state.currentWindowDriftM = 0.0f;
			}
			state.wasPlanted = planted;
		}

		float                    m_plantHeightBandM = 0.16f;
		std::array<SideState, 2> m_sides{};
		std::array<SideStats, 2> m_stats{};
		float                    m_peakCapsuleSpeedMps = 0.0f;
		float                    m_maxPreFkErrM = 0.0f;
		std::uint32_t            m_frames = 0;
	};

	struct TelemetryRow
	{
		std::uint32_t frame = 0;
		double        timeSec = 0.0;
		float         dt = 0.0f;
		std::uint32_t marker = 0;

		// Input snapshot
		float         moveX = 0.0f;       // [-1, 1] A/D or left stick X
		float         moveY = 0.0f;       // [-1, 1] S/W or left stick Y
		std::uint8_t  sprintHeld = 0;
		std::uint8_t  jumpHeld = 0;
		std::uint8_t  crouchHeld = 0;
		std::uint8_t  activateHeld = 0;
		std::uint8_t  drawHeld = 0;
		float         msSinceInputChange = 0.0f;

		// State & camera
		std::uint32_t cameraState = 0;
		float         cameraYawRad = 0.0f;
		std::uint8_t  weaponState = 0;
		std::uint8_t  osfSceneActive = 0;

		// Capsule & heading
		Vec3          capsulePos{};
		Vec3          logicalPos{};
		float         headingRad = 0.0f;
		float         velX = 0.0f;
		float         velY = 0.0f;
		float         speedXY = 0.0f;

		// Native animation graph variables (from IAnimationGraphManagerHolder)
		float         gvSpeed = -1.0f;
		float         gvCurrentSpeed = -1.0f;
		float         gvDirection = -1.0f;
		float         gvDirectionSmoothed = -1.0f;
		std::int32_t  gvSprintState = -1;
		std::int32_t  gvIdleLocomotion = -1;
		std::int32_t  gvIsFirstPerson = -1;
		std::int32_t  gvGunReady = -1;
		std::int32_t  gvGunPose = -1;
		std::int32_t  gvGunDown = -1;
		std::int32_t  gvSighted = -1;
		std::int32_t  gvEquipping = -1;
		std::int32_t  gvReloading = -1;

		// Post-compose foot/hips world positions & actor-local foot positions
		Vec3          lFootWorld{};
		Vec3          rFootWorld{};
		Vec3          lFootLocal{};
		Vec3          rFootLocal{};
		Vec3          hipsLocal{};
		float         lFootSpeedXY = 0.0f;
		float         rFootSpeedXY = 0.0f;

		// Distance between pre-compose local FK and the resulting world transforms.
		float         preFkErrL = -1.0f;
		float         preFkErrR = -1.0f;

		// Motion matching and pose ownership.
		std::uint8_t  mmActive = 0;
		std::int16_t  mmClip = -1;
		float         mmFrame = 0.0f;
		float         mmRate = 1.0f;
		float         speedScale = 1.0f;
		const char*   mmLowerOwner = "vanilla";
		const char*   mmUpperOwner = "vanilla";
		const char*   mmYieldReason = "none";

		// Secondary-motion layers (appended after the string columns so older parsers keep working)
		float         gravityG = 1.0f;
		float         landImpactMps = 0.0f;
		float         pelvisDynMm = 0.0f;
		float         toeBendDegL = 0.0f;
		float         toeBendDegR = 0.0f;
		float         posturePitchDeg = 0.0f;
		float         slopeRollDeg = 0.0f;
		std::uint8_t  mmMicroStep = 0;
		Telemetry::MovementTrace movement{};
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
		Telemetry::ControllerTrace controller{};
#endif
#if OSF_LOCOMOTION_DEV_TELEMETRY
		float wallBrace = 0.0f;
		bool wallBlocked = false;
		Telemetry::WallStudyTrace wallStudy{};
		Telemetry::FootstepTrace steps{};
#endif
	};

	inline constexpr const char* kCsvHeader =
		"frame,time_s,dt,marker,"
		"move_x,move_y,sprint,jump,crouch,activate,draw,ms_since_input,"
		"cam_state,cam_yaw,weapon_state,osf_active,"
		"cap_x,cap_y,cap_z,log_x,log_y,log_z,heading,vel_x,vel_y,speed_xy,"
		"gv_speed,gv_cur_speed,gv_dir,gv_dir_smooth,gv_sprint,gv_idle_loco,gv_1p,"
		"lf_wx,lf_wy,lf_wz,rf_wx,rf_wy,rf_wz,"
		"lf_lx,lf_ly,lf_lz,rf_lx,rf_ly,rf_lz,hips_lx,hips_ly,hips_lz,"
		"lf_spd_xy,rf_spd_xy,pre_fk_err_l,pre_fk_err_r,"
		"mm_active,mm_clip,mm_frame,mm_rate,speed_scale,mm_lower_owner,mm_upper_owner,mm_yield_reason,"
		"gravity_g,land_impact_mps,pel_dyn_mm,toe_l_deg,toe_r_deg,"
		"posture_pitch_deg,slope_roll_deg,mm_micro,"
		"filter_qpc,filter_move_x,filter_move_y,native_speed,movement_locked,early_release,"
		"cmd_vel_x,cmd_vel_y,commit_qpc,commit_local_x,commit_local_y,commit_heading,stop_heading"
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
		",ctrl_qpc,world_steps,world_step_dt,world_remainder_s,ctrl_input_dt,ctrl_dt,ctrl_input_x,ctrl_input_y,"
		"ctrl_desired_x,ctrl_desired_y,actor_before_x,actor_before_y,ctrl_before_x,ctrl_before_y,ctrl_after_x,ctrl_after_y,"
		"ctrl_interpolated,projected_x,projected_y"
#endif
#if OSF_LOCOMOTION_DEV_TELEMETRY
		",wall_brace,wall_blocked"
		",ws_dist,ws_request,ws_facing,ws_weight,ws_take,ws_left,ws_right,ws_lz,ws_rz,ws_nx,ws_ny,ws_gap,ws_in,ws_along,ws_keep,ws_plant,step_side,step_t,step_hold,step_dz,step_toe,step_other,ws_suit,ws_mantle,ws_weapon,ws_flat,ws_braking,air_phase,air_yaw,air_vx,air_vy,visual_yaw"
		",steps_emitted,steps_suppressed,steps_forwarded,steps_bus"
		",gv_gun_ready,gv_gun_pose,gv_gun_down,gv_sighted,gv_equipping,gv_reloading"
#endif
		"\n";

	using CsvRowBuffer = std::array<char, 1792>;

	// The view lasts until the caller reuses the buffer. Never write a partial
	// row, since losing the newline would merge two frames in the capture.
	[[nodiscard]] inline std::string_view FormatCsvRow(const TelemetryRow& r, CsvRowBuffer& buffer) noexcept
	{
		const int n = std::snprintf(
			buffer.data(), buffer.size(),
			"%u,%.6f,%.5f,%u,"
			"%.3f,%.3f,%u,%u,%u,%u,%u,%.2f,"
			"%u,%.4f,%u,%u,"
			"%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
			"%.4f,%.4f,%.4f,%.4f,%d,%d,%d,"
			"%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
			"%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
			"%.4f,%.4f,%.5f,%.5f,"
			"%u,%d,%.2f,%.3f,%.3f,%s,%s,%s,"
			"%.3f,%.3f,%.2f,%.2f,%.2f,"
			"%.3f,%.3f,%u,"
			"%lld,%.3f,%.3f,%.4f,%d,%d,"
			"%.4f,%.4f,%lld,%.6f,%.6f,%.5f,%.5f"
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
			",%lld,%u,%.9f,%.9f,%.9f,%.9f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%d,%.7f,%.7f"
#endif
#if OSF_LOCOMOTION_DEV_TELEMETRY
			",%.4f,%d"
			",%.5f,%.0f,%.4f,%.5f,%.0f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.0f,%.0f,%.5f,%.5f,%.5f,%.5f"
			",%u,%u,%u,%u"
			",%d,%d,%d,%d,%d,%d"
#endif
			"\n",
			r.frame, r.timeSec, r.dt, r.marker,
			r.moveX, r.moveY, r.sprintHeld, r.jumpHeld, r.crouchHeld, r.activateHeld, r.drawHeld, r.msSinceInputChange,
			r.cameraState, r.cameraYawRad, r.weaponState, r.osfSceneActive,
			r.capsulePos.x, r.capsulePos.y, r.capsulePos.z,
			r.logicalPos.x, r.logicalPos.y, r.logicalPos.z,
			r.headingRad, r.velX, r.velY, r.speedXY,
			r.gvSpeed, r.gvCurrentSpeed, r.gvDirection, r.gvDirectionSmoothed,
			r.gvSprintState, r.gvIdleLocomotion, r.gvIsFirstPerson,
			r.lFootWorld.x, r.lFootWorld.y, r.lFootWorld.z,
			r.rFootWorld.x, r.rFootWorld.y, r.rFootWorld.z,
			r.lFootLocal.x, r.lFootLocal.y, r.lFootLocal.z,
			r.rFootLocal.x, r.rFootLocal.y, r.rFootLocal.z,
			r.hipsLocal.x, r.hipsLocal.y, r.hipsLocal.z,
			r.lFootSpeedXY, r.rFootSpeedXY, r.preFkErrL, r.preFkErrR,
			r.mmActive, static_cast<int>(r.mmClip), r.mmFrame, r.mmRate,
			r.speedScale,
			r.mmLowerOwner ? r.mmLowerOwner : "vanilla",
			r.mmUpperOwner ? r.mmUpperOwner : "vanilla",
			r.mmYieldReason ? r.mmYieldReason : "none",
			r.gravityG, r.landImpactMps, r.pelvisDynMm, r.toeBendDegL, r.toeBendDegR,
			r.posturePitchDeg, r.slopeRollDeg,
			r.mmMicroStep,
			static_cast<long long>(r.movement.filterQpc), r.movement.inputX, r.movement.inputY,
			r.movement.nativeSpeed, r.movement.movementLocked, r.movement.earlyRelease,
			r.movement.cmdVelX, r.movement.cmdVelY, static_cast<long long>(r.movement.commitQpc),
			r.movement.commitLocalX, r.movement.commitLocalY, r.movement.commitHeading, r.movement.stopHeading
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
			, static_cast<long long>(r.controller.qpc), r.controller.steps, r.controller.stepDt, r.controller.remainder,
			r.controller.inputDt, r.controller.controllerDt, r.controller.inputX, r.controller.inputY,
			r.controller.desiredX, r.controller.desiredY, r.controller.actorX, r.controller.actorY,
			r.controller.before[0], r.controller.before[1], r.controller.after[0], r.controller.after[1],
			r.controller.interpolated, r.controller.projectedX, r.controller.projectedY
#endif
#if OSF_LOCOMOTION_DEV_TELEMETRY
			, r.wallBrace, r.wallBlocked
			, r.wallStudy.reach.distance, r.wallStudy.reach.requested, r.wallStudy.reach.facingDot,
			  r.wallStudy.reach.weight, r.wallStudy.reach.take,
			  r.wallStudy.reach.wristClearance[0], r.wallStudy.reach.wristClearance[1],
			  r.wallStudy.reach.wristZ[0], r.wallStudy.reach.wristZ[1],
			  r.wallStudy.response.normalX, r.wallStudy.response.normalY, r.wallStudy.response.gap,
			  r.wallStudy.response.normalStep, r.wallStudy.response.alongStep,
			  r.wallStudy.response.retained, r.wallStudy.response.planted,
			  r.wallStudy.step.side, r.wallStudy.step.phase, r.wallStudy.step.holdXY,
			  r.wallStudy.step.dz, r.wallStudy.step.supportToeZ, r.wallStudy.step.otherToeZ,
			  r.wallStudy.wearingSpacesuit, r.wallStudy.mantling, r.wallStudy.weaponState,
			  r.wallStudy.flatWallFloor, r.wallStudy.braking,
			  r.wallStudy.airPhase, r.wallStudy.airYaw, r.wallStudy.airVelX, r.wallStudy.airVelY,
			  r.wallStudy.visualYaw,
			  r.steps.emitted, r.steps.suppressed, r.steps.forwarded, r.steps.bus
			, r.gvGunReady, r.gvGunPose, r.gvGunDown, r.gvSighted, r.gvEquipping, r.gvReloading
#endif
		);
		if (n <= 0 || static_cast<std::size_t>(n) >= buffer.size()) return {};
		return { buffer.data(), static_cast<std::size_t>(n) };
	}
}
