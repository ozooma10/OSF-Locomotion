#pragma once

// Engine-free Starfield rig math, ancestor FK, foot-slip tracking, and CSV formatting.
// Starfield NiTransform layout (16 floats, 64 bytes):
//   [0..2]   rotation row 0 (pad [3])
//   [4..6]   rotation row 1 (pad [7])
//   [8..10]  rotation row 2 (pad [11])
//   [12..14] translation (x, y, z)
//   [15]     uniform scale
// Rotation is applied to row vectors: v_out = v.x * row0 + v.y * row1 + v.z * row2.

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
#include <optional>
#include <string>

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

		void Remember(RigIdentity a_key) noexcept
		{
			identity = a_key;
			skipCount = 30;  // Bound the delay even when nodes are filled in place.
		}

		bool ShouldSkip(const RigIdentity& a_key) noexcept
		{
			if (!skipCount || identity != a_key) return false;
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

	[[nodiscard]] inline float LengthXY(const Vec3& v) noexcept
	{
		return std::sqrt(v.x * v.x + v.y * v.y);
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

	[[nodiscard]] inline std::optional<Transform> ReadNiTransform(const float* a_slot16) noexcept
	{
		if (!a_slot16) {
			return std::nullopt;
		}
		Transform t{
			.row0 = { a_slot16[0], a_slot16[1], a_slot16[2] },
			.row1 = { a_slot16[4], a_slot16[5], a_slot16[6] },
			.row2 = { a_slot16[8], a_slot16[9], a_slot16[10] },
			.pos = { a_slot16[12], a_slot16[13], a_slot16[14] },
			.scale = a_slot16[15],
		};
		return t.IsValid() ? std::optional<Transform>{ t } : std::nullopt;
	}

	// Row-vector rotation: v * R.
	[[nodiscard]] inline Vec3 RotateRowVec(const Transform& a_t, const Vec3& a_v) noexcept
	{
		return {
			a_v.x * a_t.row0.x + a_v.y * a_t.row1.x + a_v.z * a_t.row2.x,
			a_v.x * a_t.row0.y + a_v.y * a_t.row1.y + a_v.z * a_t.row2.y,
			a_v.x * a_t.row0.z + a_v.y * a_t.row1.z + a_v.z * a_t.row2.z,
		};
	}

	[[nodiscard]] inline Vec3 TransformPoint(const Transform& a_parent, const Vec3& a_local) noexcept
	{
		return a_parent.pos + RotateRowVec(a_parent, a_local) * a_parent.scale;
	}

	// World point -> actor-local space (assumes orthonormal rotation rows).
	[[nodiscard]] inline Vec3 InversePoint(const Transform& a_parent, const Vec3& a_world) noexcept
	{
		const Vec3 d = a_world - a_parent.pos;
		const float invScale = 1.0f / a_parent.scale;
		return {
			Dot(d, a_parent.row0) * invScale,
			Dot(d, a_parent.row1) * invScale,
			Dot(d, a_parent.row2) * invScale,
		};
	}

	// Compose parent * local in Starfield row-vector convention: R_out = R_local * R_parent.
	[[nodiscard]] inline Transform Compose(const Transform& a_parent, const Transform& a_local) noexcept
	{
		return {
			.row0 = RotateRowVec(a_parent, a_local.row0),
			.row1 = RotateRowVec(a_parent, a_local.row1),
			.row2 = RotateRowVec(a_parent, a_local.row2),
			.pos = TransformPoint(a_parent, a_local.pos),
			.scale = a_parent.scale * a_local.scale,
		};
	}

	// Converts a 16-float Starfield NiTransform (row-vector 3x3 basis at [0..2], [4..6], [8..10])
	// to a unit quaternion in (x, y, z, w) order matching ozz/glTF. Normalizes basis rows first
	// so non-unit bone scale does not distort the rotation.
	inline void MatrixToUnitQuat(const float* a_slot16, float a_outXyzw[4]) noexcept
	{
		if (!a_slot16) {
			a_outXyzw[0] = a_outXyzw[1] = a_outXyzw[2] = 0.0f;
			a_outXyzw[3] = 1.0f;
			return;
		}
		float u[12]{
			a_slot16[0], a_slot16[1], a_slot16[2], 0.0f,
			a_slot16[4], a_slot16[5], a_slot16[6], 0.0f,
			a_slot16[8], a_slot16[9], a_slot16[10], 0.0f
		};
		for (int c = 0; c < 3; ++c) {
			float* axis = u + c * 4;
			const float lenSq = axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2];
			if (lenSq > 1e-12f && std::isfinite(lenSq)) {
				const float inv = 1.0f / std::sqrt(lenSq);
				axis[0] *= inv;
				axis[1] *= inv;
				axis[2] *= inv;
			}
		}
		const float m00 = u[0], m10 = u[1], m20 = u[2];
		const float m01 = u[4], m11 = u[5], m21 = u[6];
		const float m02 = u[8], m12 = u[9], m22 = u[10];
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
			a_outXyzw[0] = x * inv;
			a_outXyzw[1] = y * inv;
			a_outXyzw[2] = z * inv;
			a_outXyzw[3] = w * inv;
		} else {
			a_outXyzw[0] = a_outXyzw[1] = a_outXyzw[2] = 0.0f;
			a_outXyzw[3] = 1.0f;
		}
	}

	// Writes a unit quaternion (x, y, z, w) into a Starfield NiTransform 3x3 rotation block.
	inline void QuatToMatrix3x3(const float a_qXyzw[4], float* a_slot16) noexcept
	{
		const float x = a_qXyzw[0], y = a_qXyzw[1], z = a_qXyzw[2], w = a_qXyzw[3];
		const float xx = x * x, yy = y * y, zz = z * z;
		const float xy = x * y, xz = x * z, yz = y * z;
		const float wx = w * x, wy = w * y, wz = w * z;
		a_slot16[0] = 1.0f - 2.0f * (yy + zz);
		a_slot16[1] = 2.0f * (xy + wz);
		a_slot16[2] = 2.0f * (xz - wy);
		a_slot16[4] = 2.0f * (xy - wz);
		a_slot16[5] = 1.0f - 2.0f * (xx + zz);
		a_slot16[6] = 2.0f * (yz + wx);
		a_slot16[8] = 2.0f * (xz + wy);
		a_slot16[9] = 2.0f * (yz - wx);
		a_slot16[10] = 1.0f - 2.0f * (xx + yy);
	}

	// Walks rig->parents from a_boneIndex up to a root slot (in rig->order[0..a_rootCount) or [0..a_rootCount))
	// and composes against a_rootTransform. Matches BGSModelNode::Update compose semantics.
	[[nodiscard]] inline std::optional<Transform> ComposeBoneWorld(
		const float*          a_localBuffer16,
		const std::uint16_t*  a_parents,
		const std::uint16_t*  a_order,
		std::uint32_t         a_rootCount,
		std::uint16_t         a_rigBoneCount,
		std::uint16_t         a_boneIndex,
		const Transform&      a_rootTransform) noexcept
	{
		if (!a_localBuffer16 || !a_parents || a_rootCount == 0 ||
			a_rootCount > a_rigBoneCount || a_boneIndex >= a_rigBoneCount || !a_rootTransform.IsValid()) {
			return std::nullopt;
		}

		const auto isRoot = [&](std::uint16_t a_slot) noexcept {
			if (!a_order) {
				return a_slot < a_rootCount;
			}
			for (std::uint32_t i = 0; i < a_rootCount; ++i) {
				if (a_order[i] == a_slot) {
					return true;
				}
			}
			return false;
		};

		auto currentLocal = ReadNiTransform(a_localBuffer16 + static_cast<std::size_t>(a_boneIndex) * 16);
		if (!currentLocal) {
			return std::nullopt;
		}

		Transform chain = *currentLocal;
		std::uint16_t child = a_boneIndex;
		for (std::uint32_t depth = 0; depth < a_rigBoneCount; ++depth) {
			if (isRoot(child)) {
				return Compose(a_rootTransform, chain);
			}
			const std::uint16_t parent = a_parents[child];
			if (parent >= a_rigBoneCount || parent == child) {
				return std::nullopt;
			}
			const auto parentLocal = ReadNiTransform(a_localBuffer16 + static_cast<std::size_t>(parent) * 16);
			if (!parentLocal) {
				return std::nullopt;
			}
			chain = Compose(*parentLocal, chain);
			child = parent;
		}
		return std::nullopt;
	}

	// Tracks planted-foot horizontal world drift across a capture.
	// A foot counts as planted when its ankle height above the actor root Z is <= a_plantHeightBand.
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

		explicit FootSlipTracker(float a_plantHeightBandM = 0.16f) noexcept :
			_plantHeightBandM(a_plantHeightBandM)
		{}

		void Reset() noexcept
		{
			_sides = {};
			_stats = {};
			_peakCapsuleSpeedMps = 0.0f;
			_maxPreFkErrM = 0.0f;
			_frames = 0;
		}

		void Update(
			float       a_dt,
			float       a_capsuleSpeedMps,
			float       a_rootZ,
			const Vec3& a_leftFootWorld,
			const Vec3& a_rightFootWorld,
			float       a_preFkErrL,
			float       a_preFkErrR) noexcept
		{
			++_frames;
			if (std::isfinite(a_capsuleSpeedMps)) {
				_peakCapsuleSpeedMps = std::max(_peakCapsuleSpeedMps, a_capsuleSpeedMps);
			}
			if (std::isfinite(a_preFkErrL)) {
				_maxPreFkErrM = std::max(_maxPreFkErrM, a_preFkErrL);
			}
			if (std::isfinite(a_preFkErrR)) {
				_maxPreFkErrM = std::max(_maxPreFkErrM, a_preFkErrR);
			}
			UpdateSide(0, a_dt, a_rootZ, a_leftFootWorld);
			UpdateSide(1, a_dt, a_rootZ, a_rightFootWorld);
		}

		[[nodiscard]] std::uint32_t Frames() const noexcept { return _frames; }
		[[nodiscard]] float         PeakCapsuleSpeedMps() const noexcept { return _peakCapsuleSpeedMps; }
		[[nodiscard]] float         MaxPreFkErrM() const noexcept { return _maxPreFkErrM; }
		[[nodiscard]] SideStats     Left() const noexcept { return _stats[0]; }
		[[nodiscard]] SideStats     Right() const noexcept { return _stats[1]; }

	private:
		struct SideState
		{
			bool  wasPlanted = false;
			Vec3  prevPos{};
			float currentWindowDriftM = 0.0f;
		};

		void UpdateSide(std::size_t a_idx, float a_dt, float a_rootZ, const Vec3& a_pos) noexcept
		{
			auto& state = _sides[a_idx];
			auto& stat = _stats[a_idx];
			const bool planted = a_pos.IsFinite() && std::isfinite(a_rootZ) &&
			                     (a_pos.z - a_rootZ) <= _plantHeightBandM;
			if (planted) {
				++stat.plantedFrames;
				if (!state.wasPlanted) {
					++stat.contactWindows;
					state.currentWindowDriftM = 0.0f;
				} else {
					const float step = LengthXY(a_pos - state.prevPos);
					if (std::isfinite(step) && step < 1.0f) {  // ignore teleports
						stat.totalDriftM += step;
						state.currentWindowDriftM += step;
						stat.maxWindowDriftM = std::max(stat.maxWindowDriftM, state.currentWindowDriftM);
						if (a_dt > 1e-4f) {
							stat.peakSlipSpeedMps = std::max(stat.peakSlipSpeedMps, step / a_dt);
						}
					}
				}
				state.prevPos = a_pos;
			} else {
				state.currentWindowDriftM = 0.0f;
			}
			state.wasPlanted = planted;
		}

		float                    _plantHeightBandM = 0.16f;
		std::array<SideState, 2> _sides{};
		std::array<SideStats, 2> _stats{};
		float                    _peakCapsuleSpeedMps = 0.0f;
		float                    _maxPreFkErrM = 0.0f;
		std::uint32_t            _frames = 0;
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
#if defined(OSF_PRIVATE_WALL) || (defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH)
		float wallBrace = 0.0f;
		bool wallBlocked = false;
#endif
#if defined(OSF_PRIVATE_WALL)
		float wallStudy[32]{};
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
#if defined(OSF_PRIVATE_WALL) || (defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH)
		",wall_brace,wall_blocked"
#endif
#if defined(OSF_PRIVATE_WALL)
		",ws_dist,ws_request,ws_facing,ws_weight,ws_take,ws_left,ws_right,ws_lz,ws_rz,ws_nx,ws_ny,ws_gap,ws_in,ws_along,ws_keep,ws_plant,step_side,step_t,step_hold,step_dz,step_toe,step_other,ws_suit,ws_mantle,ws_weapon,ws_flat,ws_braking,air_phase,air_yaw,air_vx,air_vy,visual_yaw"
		",steps_emitted,steps_suppressed,steps_forwarded,steps_bus"
#endif
		"\n";

	inline std::string FormatCsvRow(const TelemetryRow& r)
	{
		char buf[1792];
		const int n = std::snprintf(
			buf, sizeof(buf),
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
#if defined(OSF_PRIVATE_WALL) || (defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH)
			",%.4f,%d"
#endif
#if defined(OSF_PRIVATE_WALL)
			",%.5f,%.0f,%.4f,%.5f,%.0f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.0f,%.0f,%.5f,%.5f,%.5f,%.5f"
			",%u,%u,%u,%u"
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
#if defined(OSF_PRIVATE_WALL) || (defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH)
			, r.wallBrace, r.wallBlocked
#endif
#if defined(OSF_PRIVATE_WALL)
			, r.wallStudy[0], r.wallStudy[1], r.wallStudy[2], r.wallStudy[3], r.wallStudy[4], r.wallStudy[5], r.wallStudy[6], r.wallStudy[7], r.wallStudy[8],
			  r.wallStudy[9], r.wallStudy[10], r.wallStudy[11], r.wallStudy[12], r.wallStudy[13], r.wallStudy[14], r.wallStudy[15], r.wallStudy[16], r.wallStudy[17], r.wallStudy[18], r.wallStudy[19], r.wallStudy[20], r.wallStudy[21], r.wallStudy[22], r.wallStudy[23], r.wallStudy[24], r.wallStudy[25],
			  r.wallStudy[26], r.wallStudy[27], r.wallStudy[28], r.wallStudy[29], r.wallStudy[30], r.wallStudy[31],
			  r.steps.emitted, r.steps.suppressed, r.steps.forwarded, r.steps.bus
#endif
		);
		return n > 0 ? std::string(buf, static_cast<std::size_t>(std::min<int>(n, static_cast<int>(sizeof(buf) - 1)))) : std::string{};
	}
}
