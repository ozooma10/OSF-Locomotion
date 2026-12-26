#pragma once

// UE 5.8 GASP-style Additive Banking/Acceleration Leans and smooth Head/Chest Look-Ahead.

#include "Animation/AdditivePoseLibraries.h"
#include "Matching/Inertializer.h"

#include <array>
#include <vector>

namespace OSF::Locomotion::Animation
{
	struct UpperBodyChainIndices
	{
		int com = -1;
		int hips = -1;
		std::array<int, 4> spine{ -1, -1, -1, -1 };  // C_Spine, C_Spine1, C_Spine2, C_Chest
		std::array<int, 3> head{ -1, -1, -1 };       // C_Neck, C_Neck1, C_Head

		[[nodiscard]] bool Valid() const noexcept
		{
			return com >= 0 && hips >= 0 && spine[0] >= 0;
		}
	};

	// UE 5.8 GASP-style Additive Banking/Acceleration Leans (BS_Relaxed_Run_Leans + BS_Relaxed_Lean_Head)
	// and smooth Head/Chest Look-Ahead (AimOffset equivalent). Operates in the visual body's frame
	// above C_Hips so lower-body Foot-Lock IK & Stride Warping are completely unaffected.
	class AdditiveLeanAndLookController
	{
	public:
		struct Config
		{
			float turnLeanScale = 1.0f;
			float accelLeanScale = 1.0f;
			float cameraLookScale = 1.0f;
			float maxBankRollRad = 0.155f;       // ~8.9 deg athletic banking into smooth mouse-steered curves
			float bankGain = 0.0110f;            // rad per (rad/s * m/s) centripetal turn acceleration
			float maxAccelPitchRad = 0.070f;     // ~4.0 deg subtle forward lean (M_Relaxed_Run_Start already has authored lean)
			float maxBrakePitchRad = 0.065f;     // ~3.7 deg subtle brake lean-back (Run_Stop/Turn already have authored lean)
			float accelPitchGain = 0.0085f;      // rad per (m/s^2)
			float maxLookYawRad = 0.62f;         // ~35.5 deg smooth head+chest look-ahead
			float maxLookPitchUpRad = 0.72f;     // ~41 deg upward camera pitch (looking up at ships/buildings)
			float maxLookPitchDownRad = 0.58f;   // ~33 deg downward camera pitch (looking down at loot/consoles)
			float lookPitchGain = 0.85f;         // camera pitch tracking gain before smooth soft-clamp
			float leanHalfLifeSec = 0.095f;      // bank and pitch smoothing
			float lookHalfLifeSec = 0.090f;      // responsive yet natural head gaze anticipation
			float headLeadHalfLifeScale = 0.50f; // fast C_Neck..C_Head spring (~45ms Resp / ~60ms Smooth)
			float torsoLagHalfLifeScale = 1.25f; // slower C_Spine..C_Chest spring (~112ms Resp / ~150ms Smooth -> ~80-105ms lead)
			float maxHeadLeadYawDeg = 42.0f;     // soft anatomical cap on |headYaw - torsoYaw| during fast flicks
			float maxHeadLeadPitchDeg = 28.0f;   // soft anatomical cap on |headPitch - torsoPitch|
			float headCounterRollFrac = 0.50f;   // keeps head horizon-level while torso banks (BS_Relaxed_Lean_Head)
			// UE 5.8 mocap additive lean blendspace scaling (used when AdditiveLeanLibrary is bound):
			float mocapLatBaseGain = 0.28f;      // Walk-speed lateral turn sensitivity (rad/s -> BlendSpace X)
			float mocapLatSpeedGain = 0.055f;    // Additional lateral turn sensitivity per m/s up through Sprint
			float mocapLonAccelGain = 0.055f;    // Longitudinal accel/brake sensitivity (m/s^2 -> BlendSpace Y)
			float mocapMaxLonWeight = 0.55f;     // Cap so Start/Stop/Turn_180 authored leans aren't doubled
			// Anticipatory lateral turn-in lead (initiates subtle banking from desired heading error before
			// backward-differenced heading angular velocity catches up; fades out on >95..126 deg 180-reversals):
			float anticipatoryBankGain = 2.2f;        // desired-error -> anticipatory angular rate (1/s)
			float anticipatoryBankWeight = 0.35f;     // blend weight of anticipatory lead vs realized angular velocity
			float maxAnticipatoryAngVelRadS = 2.5f;   // clamp anticipatory lead rate (rad/s)

			// A crouched body barely leans. It looks around as usual.
			[[nodiscard]] Config Crouched() const noexcept
			{
				constexpr float kLeanScale = 0.25f;
				Config cfg = *this;
				cfg.maxBankRollRad *= kLeanScale;
				cfg.maxAccelPitchRad *= kLeanScale;
				cfg.maxBrakePitchRad *= kLeanScale;
				cfg.mocapLatBaseGain *= kLeanScale;
				cfg.mocapLatSpeedGain *= kLeanScale;
				cfg.mocapLonAccelGain *= kLeanScale;
				return cfg;
			}
		};

		void Reset() noexcept
		{
			*this = {};
		}

		// Apply the mesh-space lean and aim libraries to the upper body.
		// Camera pitch is positive looking up. Both weights range from 0 to 1.
		// The lean mask accounts for turn damping and disable_additiveleans.
		// An external head lease sets the aim weight to zero.
		// The lean and look angles are relative to visualWorldHeading. Pass the root yaw offset
		// already on the pose so they act on the body's axes while the capsule faces elsewhere.
		void UpdateAndApply(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const UpperBodyChainIndices&              chain,
			float                                     visualWorldHeading,
			float                                     velX,
			float                                     velY,
			float                                     camWorldYaw,
			float                                     camPitchRad,
			float                                     desiredWorldYaw,
			bool                                      hasMoveInput,
			float                                     deltaTime,
			const Config&                             cfg = {},
			const AdditiveLeanLibrary*                leanLib = nullptr,
			float                                     leanWeight = 1.0f,
			const AdditiveAimOffsetLibrary*           aimOffsetLib = nullptr,
			bool                                      isCrouching = false,
			float                                     aimOffsetWeight = 1.0f,
			bool                                      hasLookTarget = false,
			float                                     lookTargetYawDeg = 0.0f,
			float                                     lookTargetPitchDeg = 0.0f,
			float                                     lookTargetWeight = 0.0f,
			float                                     offsetRootYawCw = 0.0f) noexcept;

		[[nodiscard]] float BankRollRad() const noexcept { return m_bankRoll; }
		[[nodiscard]] float AccelPitchRad() const noexcept { return m_accelPitch; }
		[[nodiscard]] float MocapLeanX() const noexcept { return m_mocapLeanX; }
		[[nodiscard]] float MocapLeanY() const noexcept { return m_mocapLeanY; }
		[[nodiscard]] float LookYawCwRad() const noexcept { return m_lookYawCw; }
		[[nodiscard]] float LookPitchRad() const noexcept { return m_lookPitch; }
		[[nodiscard]] float HeadLookYawCwRad() const noexcept { return m_headLookYawCw; }
		[[nodiscard]] float HeadLookPitchRad() const noexcept { return m_headLookPitch; }
		[[nodiscard]] float AimOffsetYawDeg() const noexcept { return m_aoYawDeg; }
		[[nodiscard]] float AimOffsetHeadYawDeg() const noexcept { return m_aoHeadYawDeg; }
		[[nodiscard]] float AimOffsetHeadPitchDeg() const noexcept { return m_aoHeadPitchDeg; }
		[[nodiscard]] float AimOffsetWeight() const noexcept { return m_aoWeight; }
		[[nodiscard]] float TargetAimOffsetYawDeg() const noexcept { return m_lastTargetAoYawDeg; }
		[[nodiscard]] float TargetAimOffsetWeight() const noexcept { return m_lastTargetAoWeight; }
		[[nodiscard]] float HeadLeanWeight() const noexcept { return m_headLeanWeight; }

	private:
		float m_bankRoll = 0.0f;
		float m_bankRollVel = 0.0f;
		float m_accelPitch = 0.0f;
		float m_accelPitchVel = 0.0f;
		float m_mocapLeanX = 0.0f;
		float m_mocapLeanXVel = 0.0f;
		float m_mocapLeanY = 0.0f;
		float m_mocapLeanYVel = 0.0f;
		float m_mocapGaitAlpha = 0.0f;
		float m_lookYawCw = 0.0f;
		float m_lookYawVel = 0.0f;
		float m_lookPitch = 0.0f;
		float m_lookPitchVel = 0.0f;
		float m_headLookYawCw = 0.0f;
		float m_headLookYawVel = 0.0f;
		float m_headLookPitch = 0.0f;
		float m_headLookPitchVel = 0.0f;
		float m_aoYawDeg = 0.0f;
		float m_aoYawVel = 0.0f;
		float m_aoPitchDeg = 0.0f;
		float m_aoPitchVel = 0.0f;
		float m_aoHeadYawDeg = 0.0f;
		float m_aoHeadYawVel = 0.0f;
		float m_aoHeadPitchDeg = 0.0f;
		float m_aoHeadPitchVel = 0.0f;
		float m_aoWeight = 0.0f;
		float m_aoCrouchAlpha = 0.0f;
		float m_lastTargetAoYawDeg = 0.0f;
		float m_lastTargetAoWeight = 0.0f;
		float m_headLeanWeight = 1.0f;
		float m_smoothedAngVelCw = 0.0f;
		float m_smoothedFwdAccel = 0.0f;
		float m_prevHeading = 0.0f;
		float m_prevFwdSpeed = 0.0f;
		bool  m_hasPrev = false;
		float m_moveIntentAlpha = 0.0f;
		float m_lastMoveAoYawDeg = 0.0f;
		float m_lastMoveAoWeight = 0.0f;
		float m_lastMoveLookCw = 0.0f;
	};
}
