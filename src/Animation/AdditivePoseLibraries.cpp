#include "Animation/AdditivePoseLibraries.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <istream>

namespace OSF::Locomotion::Animation
{
	bool AdditiveLeanLibrary::LoadFromFile(const std::filesystem::path& path, std::string& outError)
	{
		std::ifstream in(path, std::ios::binary);
		if (!in) {
			Clear();
			outError = "failed to open " + path.string();
			return false;
		}

		return LoadFromStream(in, outError);
	}

	bool AdditiveLeanLibrary::LoadFromStream(std::istream& in, std::string& outError)
	{
		Clear();
		char magic[4]{};
		std::uint32_t version = 0, poseCount = 0, boneCount = 0;
		in.read(magic, 4);
		in.read(reinterpret_cast<char*>(&version), sizeof(version));
		in.read(reinterpret_cast<char*>(&poseCount), sizeof(poseCount));
		in.read(reinterpret_cast<char*>(&boneCount), sizeof(boneCount));
		if (!in || std::memcmp(magic, "MMLP", 4) != 0 || version != 1u) {
			outError = "invalid MMLP header or version";
			return false;
		}
		if (poseCount != kPoseCount || boneCount == 0u || boneCount > 64u) {
			outError = "unexpected MMLP poseCount or boneCount";
			return false;
		}

		m_bones.resize(boneCount);
		for (std::uint32_t b = 0; b < boneCount; ++b) {
			char rawName[32]{};
			std::int32_t parentEntry = -1;
			in.read(rawName, sizeof(rawName));
			in.read(reinterpret_cast<char*>(&parentEntry), sizeof(parentEntry));
			if (!in || parentEntry < -1 || parentEntry >= static_cast<std::int32_t>(b)) {
				Clear();
				outError = "corrupt MMLP bone table (must be topological parent-first)";
				return false;
			}
			rawName[31] = '\0';
			m_bones[b].name = rawName;
			m_bones[b].parentEntry = parentEntry;
			m_bones[b].ozzIndex = -1;
		}

		m_deltas.resize(static_cast<std::size_t>(poseCount) * boneCount);
		in.read(reinterpret_cast<char*>(m_deltas.data()),
			static_cast<std::streamsize>(m_deltas.size() * sizeof(std::array<float, 4>)));
		if (!in) {
			Clear();
			outError = "truncated MMLP delta table";
			return false;
		}

		for (auto& q : m_deltas) {
			const float n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
			if (!std::isfinite(n2) || n2 < 0.5f) {
				Clear();
				outError = "non-unit quaternion in MMLP";
				return false;
			}
			Math::QuatNormalize(q.data());
			if (q[3] < 0.0f) {
				for (float& c : q) c = -c;
			}
		}

		m_loaded = true;
		return true;
	}

	std::size_t AdditiveLeanLibrary::BindSkeleton(const std::vector<std::string>& jointNames)
	{
		m_boundCount = 0;
		for (auto& b : m_bones) {
			b.ozzIndex = -1;
			const std::string want = Math::ToLower(b.name);
			b.isHead = (want == "c_neck" || want == "c_neck1" || want == "c_head");
			for (std::size_t i = 0; i < jointNames.size(); ++i) {
				if (Math::ToLower(jointNames[i]) == want) {
					b.ozzIndex = static_cast<int>(i);
					++m_boundCount;
					break;
				}
			}
		}
		return m_boundCount;
	}

	void AdditiveLeanLibrary::ApplyWorldDeltasInPlace(
		__m128*     ioWorld,
		__m128      comQ,
		std::size_t poseSize,
		float       leanX,
		float       leanY,
		float       gaitAlpha,
		float       headLeanWeight) const noexcept
	{
		const float lx = std::clamp(leanX, -1.0f, 1.0f);
		const float ly = std::clamp(leanY, -1.0f, 1.0f);
		const float absX = std::abs(lx);
		const float absY = std::abs(ly);
		if (absX < 1e-4f && absY < 1e-4f) {
			return;
		}
		const float ga = std::clamp(gaitAlpha, 0.0f, 1.0f);
		const float headW = std::clamp(headLeanWeight, 0.0f, 1.0f);
		const std::size_t n = m_bones.size();

		const std::uint32_t latWalkSlot = (lx < 0.0f) ? kWalkL : kWalkR;
		const std::uint32_t latRunSlot = (lx < 0.0f) ? kRunL : kRunR;
		const std::uint32_t lonWalkSlot = (ly > 0.0f) ? kWalkF : kWalkB;
		const std::uint32_t lonRunSlot = (ly > 0.0f) ? kRunF : kRunB;

		const auto* const latWalkBase = m_deltas.data() + static_cast<std::size_t>(latWalkSlot) * n;
		const auto* const latRunBase = m_deltas.data() + static_cast<std::size_t>(latRunSlot) * n;
		const auto* const lonWalkBase = m_deltas.data() + static_cast<std::size_t>(lonWalkSlot) * n;
		const auto* const lonRunBase = m_deltas.data() + static_cast<std::size_t>(lonRunSlot) * n;
		const bool hasLat = (absX >= 1e-4f);
		const bool hasLon = (absY >= 1e-4f);

		for (std::size_t i = 0; i < n; ++i) {
			const auto& b = m_bones[i];
			if (b.ozzIndex < 0 || static_cast<std::size_t>(b.ozzIndex) >= poseSize) {
				ioWorld[i] = (b.parentEntry < 0) ? comQ : ioWorld[static_cast<std::size_t>(b.parentEntry)];
				continue;
			}
			const float boneScale = b.isHead ? headW : 1.0f;
			const float effAbsX = hasLat ? (absX * boneScale) : 0.0f;
			const float effAbsY = hasLon ? (absY * boneScale) : 0.0f;
			if (effAbsX < 1e-4f && effAbsY < 1e-4f) {
				continue;
			}
			if (effAbsX >= 1e-4f && effAbsY >= 1e-4f) {
				const __m128 dqLat = Math::QuatLeanBlendFromIdentSimd(
					latWalkBase[i].data(), latRunBase[i].data(), ga, effAbsX);
				const __m128 dqLon = Math::QuatLeanBlendFromIdentSimd(
					lonWalkBase[i].data(), lonRunBase[i].data(), ga, effAbsY);
				const __m128 dqMesh = Math::QuatMulSimd(dqLon, dqLat);
				ioWorld[i] = Math::QuatMulSimd(dqMesh, ioWorld[i]);
			} else if (effAbsX >= 1e-4f) {
				const __m128 dqLat = Math::QuatLeanBlendFromIdentSimd(
					latWalkBase[i].data(), latRunBase[i].data(), ga, effAbsX);
				ioWorld[i] = Math::QuatMulSimd(dqLat, ioWorld[i]);
			} else {
				const __m128 dqLon = Math::QuatLeanBlendFromIdentSimd(
					lonWalkBase[i].data(), lonRunBase[i].data(), ga, effAbsY);
				ioWorld[i] = Math::QuatMulSimd(dqLon, ioWorld[i]);
			}
		}
	}

	void AdditiveLeanLibrary::ApplyToPose(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		int                                       comOzzIndex,
		float                                     leanX,
		float                                     leanY,
		float                                     gaitAlpha,
		float                                     headLeanWeight) const noexcept
	{
		if (!IsReady() || comOzzIndex < 0 || static_cast<std::size_t>(comOzzIndex) >= ioPose.size()) {
			return;
		}
		const float lx = std::clamp(leanX, -1.0f, 1.0f);
		const float ly = std::clamp(leanY, -1.0f, 1.0f);
		if (std::abs(lx) < 1e-4f && std::abs(ly) < 1e-4f) {
			return;
		}
		const std::size_t n = m_bones.size();
		if (n > 64) {
			return;
		}

		const std::size_t poseSize = ioPose.size();
		const __m128 comQ = _mm_loadu_ps(ioPose[static_cast<std::size_t>(comOzzIndex)].rot);

		// 1. Snapshot pre-additive actor-space world rotations for every entry in topological order.
		alignas(16) __m128 worldW[64];
		for (std::size_t i = 0; i < n; ++i) {
			const auto& b = m_bones[i];
			const __m128 parentW = (b.parentEntry < 0) ? comQ : worldW[static_cast<std::size_t>(b.parentEntry)];
			if (b.ozzIndex >= 0 && static_cast<std::size_t>(b.ozzIndex) < poseSize) {
				worldW[i] = Math::QuatMulSimd(
					parentW, _mm_loadu_ps(ioPose[static_cast<std::size_t>(b.ozzIndex)].rot));
			} else {
				worldW[i] = parentW;
			}
		}

		// 2. Apply 2D Walk<->Run mesh-space deltas in-place and convert back to joint-local space.
		ApplyWorldDeltasInPlace(worldW, comQ, poseSize, lx, ly, gaitAlpha, headLeanWeight);
		for (std::size_t i = 0; i < n; ++i) {
			const auto& b = m_bones[i];
			if (b.ozzIndex < 0 || static_cast<std::size_t>(b.ozzIndex) >= poseSize) {
				continue;
			}
			const __m128 parentNew = (b.parentEntry < 0) ? comQ : worldW[static_cast<std::size_t>(b.parentEntry)];
			const __m128 localQ = Math::QuatNormalizeFastSimd(
				Math::QuatMulSimd(Math::QuatConjSimd(parentNew), worldW[i]));
			_mm_storeu_ps(ioPose[static_cast<std::size_t>(b.ozzIndex)].rot, localQ);
		}
	}

	bool AdditiveAimOffsetLibrary::LoadFromFile(const std::filesystem::path& path, std::string& outError)
	{
		std::ifstream in(path, std::ios::binary);
		if (!in) {
			Clear();
			outError = "failed to open " + path.string();
			return false;
		}

		return LoadFromStream(in, outError);
	}

	bool AdditiveAimOffsetLibrary::LoadFromStream(std::istream& in, std::string& outError)
	{
		Clear();
		char magic[4]{};
		std::uint32_t version = 0, stanceCount = 0, yawCount = 0, pitchCount = 0, boneCount = 0;
		in.read(magic, 4);
		in.read(reinterpret_cast<char*>(&version), sizeof(version));
		in.read(reinterpret_cast<char*>(&stanceCount), sizeof(stanceCount));
		in.read(reinterpret_cast<char*>(&yawCount), sizeof(yawCount));
		in.read(reinterpret_cast<char*>(&pitchCount), sizeof(pitchCount));
		in.read(reinterpret_cast<char*>(&boneCount), sizeof(boneCount));
		if (!in || std::memcmp(magic, "MMAO", 4) != 0 || version != 1u) {
			outError = "invalid MMAO header or version";
			return false;
		}
		if (stanceCount == 0u || stanceCount > 4u || yawCount < 2u || yawCount > 17u ||
		    pitchCount < 2u || pitchCount > 9u || boneCount == 0u || boneCount > 64u) {
			outError = "unexpected MMAO grid dimensions";
			return false;
		}

		m_yawDeg.resize(yawCount);
		m_pitchDeg.resize(pitchCount);
		in.read(reinterpret_cast<char*>(m_yawDeg.data()), static_cast<std::streamsize>(yawCount * sizeof(float)));
		in.read(reinterpret_cast<char*>(m_pitchDeg.data()), static_cast<std::streamsize>(pitchCount * sizeof(float)));
		if (!in) {
			Clear();
			outError = "truncated MMAO axis tables";
			return false;
		}
		for (std::uint32_t i = 1; i < yawCount; ++i) {
			if (!std::isfinite(m_yawDeg[i - 1]) || !std::isfinite(m_yawDeg[i]) || m_yawDeg[i] <= m_yawDeg[i - 1]) {
				Clear();
				outError = "MMAO yaw axis must be strictly increasing";
				return false;
			}
		}
		for (std::uint32_t i = 1; i < pitchCount; ++i) {
			if (!std::isfinite(m_pitchDeg[i - 1]) || !std::isfinite(m_pitchDeg[i]) || m_pitchDeg[i] <= m_pitchDeg[i - 1]) {
				Clear();
				outError = "MMAO pitch axis must be strictly increasing";
				return false;
			}
		}

		m_bones.resize(boneCount);
		for (std::uint32_t b = 0; b < boneCount; ++b) {
			char rawName[32]{};
			std::int32_t parentEntry = -1;
			in.read(rawName, sizeof(rawName));
			in.read(reinterpret_cast<char*>(&parentEntry), sizeof(parentEntry));
			if (!in || parentEntry < -1 || parentEntry >= static_cast<std::int32_t>(b)) {
				Clear();
				outError = "corrupt MMAO bone table (must be topological parent-first)";
				return false;
			}
			rawName[31] = '\0';
			m_bones[b].name = rawName;
			m_bones[b].parentEntry = parentEntry;
			m_bones[b].ozzIndex = -1;
		}

		const std::size_t totalQuats =
			static_cast<std::size_t>(stanceCount) * pitchCount * yawCount * boneCount;
		m_deltas.resize(totalQuats);
		in.read(reinterpret_cast<char*>(m_deltas.data()),
			static_cast<std::streamsize>(totalQuats * sizeof(std::array<float, 4>)));
		if (!in) {
			Clear();
			outError = "truncated MMAO delta table";
			return false;
		}

		for (auto& q : m_deltas) {
			const float n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
			if (!std::isfinite(n2) || n2 < 0.5f) {
				Clear();
				outError = "non-unit quaternion in MMAO";
				return false;
			}
			Math::QuatNormalize(q.data());
			if (q[3] < 0.0f) {
				for (float& c : q) c = -c;
			}
		}

		m_stanceCount = stanceCount;
		auto detectUniform = [](const std::vector<float>& axis, bool& outUniform, float& outMin, float& outInvStep) noexcept {
			outUniform = false;
			outMin = axis.front();
			const float step = axis[1] - axis[0];
			if (step <= 1e-5f) return;
			for (std::size_t i = 2; i < axis.size(); ++i) {
				if (std::abs((axis[i] - axis[i - 1]) - step) > 1e-3f) {
					return;
				}
			}
			outUniform = true;
			outInvStep = 1.0f / step;
		};
		detectUniform(m_yawDeg, m_yawUniform, m_yawMin, m_yawInvStep);
		detectUniform(m_pitchDeg, m_pitchUniform, m_pitchMin, m_pitchInvStep);
		m_loaded = true;
		return true;
	}

	std::size_t AdditiveAimOffsetLibrary::BindSkeleton(const std::vector<std::string>& jointNames)
	{
		m_boundCount = 0;
		for (auto& b : m_bones) {
			b.ozzIndex = -1;
			const std::string want = Math::ToLower(b.name);
			b.isHead = (want == "c_neck" || want == "c_neck1" || want == "c_head");
			if (want == "c_head") {
				b.cascadeAlpha = 1.0f;
			} else if (want == "c_neck1") {
				b.cascadeAlpha = 0.78f;
			} else if (want == "c_neck") {
				b.cascadeAlpha = 0.45f;
			} else {
				b.cascadeAlpha = 0.0f;
			}
			for (std::size_t i = 0; i < jointNames.size(); ++i) {
				if (Math::ToLower(jointNames[i]) == want) {
					b.ozzIndex = static_cast<int>(i);
					++m_boundCount;
					break;
				}
			}
		}
		return m_boundCount;
	}

	bool AdditiveAimOffsetLibrary::MatchesLeanTopology(const AdditiveLeanLibrary& lean) const noexcept
	{
		const auto& lb = lean.Bones();
		if (lb.size() != m_bones.size()) {
			return false;
		}
		for (std::size_t i = 0; i < m_bones.size(); ++i) {
			if (lb[i].ozzIndex != m_bones[i].ozzIndex ||
			    lb[i].parentEntry != m_bones[i].parentEntry ||
			    lb[i].isHead != m_bones[i].isHead) {
				return false;
			}
		}
		return true;
	}

	void AdditiveAimOffsetLibrary::ApplyToPose(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		int                                       comOzzIndex,
		float                                     yawDeg,
		float                                     pitchDeg,
		float                                     crouchAlpha,
		float                                     weight,
		float                                     headWeight) const noexcept
	{
		ApplyToPoseCascaded(
			ioPose, comOzzIndex,
			yawDeg, pitchDeg,
			yawDeg, pitchDeg,
			crouchAlpha, weight, headWeight);
	}

	void AdditiveAimOffsetLibrary::ApplyCombinedWithLean(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		int                                       comOzzIndex,
		const AdditiveLeanLibrary&                leanLib,
		float                                     leanX,
		float                                     leanY,
		float                                     gaitAlpha,
		float                                     headLeanWeight,
		float                                     torsoYawDeg,
		float                                     torsoPitchDeg,
		float                                     headYawDeg,
		float                                     headPitchDeg,
		float                                     crouchAlpha,
		float                                     weight,
		float                                     headWeight) const noexcept
	{
		if (!IsReady() || !leanLib.IsReady() ||
		    comOzzIndex < 0 || static_cast<std::size_t>(comOzzIndex) >= ioPose.size()) {
			return;
		}
		const float lx = std::clamp(leanX, -1.0f, 1.0f);
		const float ly = std::clamp(leanY, -1.0f, 1.0f);
		const bool leanActive = (std::abs(lx) >= 1e-4f || std::abs(ly) >= 1e-4f);
		const float wAll = std::clamp(weight, 0.0f, 1.0f);
		const bool aoActive =
			wAll >= 1e-4f &&
			std::isfinite(torsoYawDeg) && std::isfinite(torsoPitchDeg) &&
			std::isfinite(headYawDeg) && std::isfinite(headPitchDeg) &&
			(std::abs(torsoYawDeg) >= 0.05f || std::abs(torsoPitchDeg) >= 0.05f ||
			 std::abs(headYawDeg) >= 0.05f || std::abs(headPitchDeg) >= 0.05f);

		if (!leanActive && !aoActive) {
			return;
		}
		if (!aoActive) {
			leanLib.ApplyToPose(ioPose, comOzzIndex, lx, ly, gaitAlpha, headLeanWeight);
			return;
		}
		if (!leanActive) {
			ApplyToPoseCascaded(
				ioPose, comOzzIndex,
				torsoYawDeg, torsoPitchDeg,
				headYawDeg, headPitchDeg,
				crouchAlpha, wAll, headWeight);
			return;
		}
		if (!MatchesLeanTopology(leanLib)) {
			leanLib.ApplyToPose(ioPose, comOzzIndex, lx, ly, gaitAlpha, headLeanWeight);
			ApplyToPoseCascaded(
				ioPose, comOzzIndex,
				torsoYawDeg, torsoPitchDeg,
				headYawDeg, headPitchDeg,
				crouchAlpha, wAll, headWeight);
			return;
		}
		const std::size_t n = m_bones.size();
		if (n > 64) {
			return;
		}

		const std::size_t poseSize = ioPose.size();
		const __m128 comQ = _mm_loadu_ps(ioPose[static_cast<std::size_t>(comOzzIndex)].rot);
		alignas(16) __m128 worldW[64];
		for (std::size_t i = 0; i < n; ++i) {
			const auto& b = m_bones[i];
			const __m128 parentW = (b.parentEntry < 0) ? comQ : worldW[static_cast<std::size_t>(b.parentEntry)];
			if (b.ozzIndex >= 0 && static_cast<std::size_t>(b.ozzIndex) < poseSize) {
				worldW[i] = Math::QuatMulSimd(
					parentW, _mm_loadu_ps(ioPose[static_cast<std::size_t>(b.ozzIndex)].rot));
			} else {
				worldW[i] = parentW;
			}
		}

		leanLib.ApplyWorldDeltasInPlace(worldW, comQ, poseSize, lx, ly, gaitAlpha, headLeanWeight);
		ApplyWorldAimAndWriteLocal(
			ioPose, comQ, worldW,
			torsoYawDeg, torsoPitchDeg,
			headYawDeg, headPitchDeg,
			crouchAlpha, wAll, headWeight);
	}

	void AdditiveAimOffsetLibrary::ApplyToPoseCascaded(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		int                                       comOzzIndex,
		float                                     torsoYawDeg,
		float                                     torsoPitchDeg,
		float                                     headYawDeg,
		float                                     headPitchDeg,
		float                                     crouchAlpha,
		float                                     weight,
		float                                     headWeight) const noexcept
	{
		if (!IsReady() || comOzzIndex < 0 || static_cast<std::size_t>(comOzzIndex) >= ioPose.size()) {
			return;
		}
		if (!std::isfinite(torsoYawDeg) || !std::isfinite(torsoPitchDeg) ||
		    !std::isfinite(headYawDeg) || !std::isfinite(headPitchDeg)) {
			return;
		}
		const float wAll = std::clamp(weight, 0.0f, 1.0f);
		if (wAll < 1e-4f ||
		    (std::abs(torsoYawDeg) < 0.05f && std::abs(torsoPitchDeg) < 0.05f &&
		     std::abs(headYawDeg) < 0.05f && std::abs(headPitchDeg) < 0.05f)) {
			return;
		}
		const std::size_t n = m_bones.size();
		if (n > 64) {
			return;
		}

		const std::size_t poseSize = ioPose.size();
		const __m128 comQ = _mm_loadu_ps(ioPose[static_cast<std::size_t>(comOzzIndex)].rot);
		alignas(16) __m128 oldW[64];
		for (std::size_t i = 0; i < n; ++i) {
			const auto& b = m_bones[i];
			const __m128 parentOld = (b.parentEntry < 0) ? comQ : oldW[static_cast<std::size_t>(b.parentEntry)];
			if (b.ozzIndex >= 0 && static_cast<std::size_t>(b.ozzIndex) < poseSize) {
				oldW[i] = Math::QuatMulSimd(
					parentOld, _mm_loadu_ps(ioPose[static_cast<std::size_t>(b.ozzIndex)].rot));
			} else {
				oldW[i] = parentOld;
			}
		}

		ApplyWorldAimAndWriteLocal(
			ioPose, comQ, oldW,
			torsoYawDeg, torsoPitchDeg,
			headYawDeg, headPitchDeg,
			crouchAlpha, wAll, headWeight);
	}

	void AdditiveAimOffsetLibrary::FindAxisBracket(
		const std::vector<float>& axis,
		bool                      uniform,
		float                     minVal,
		float                     invStep,
		float                     val,
		std::size_t&              i0,
		std::size_t&              i1,
		float&                    t) noexcept
	{
		const std::size_t cnt = axis.size();
		if (val <= axis.front()) {
			i0 = i1 = 0;
			t = 0.0f;
			return;
		}
		if (val >= axis.back()) {
			i0 = i1 = cnt - 1;
			t = 0.0f;
			return;
		}
		if (uniform) {
			const float pos = (val - minVal) * invStep;
			const std::size_t idx = std::min(static_cast<std::size_t>(pos), cnt - 2);
			i0 = idx;
			i1 = idx + 1;
			t = std::clamp(pos - static_cast<float>(idx), 0.0f, 1.0f);
			return;
		}
		for (std::size_t k = 0; k + 1 < cnt; ++k) {
			if (val <= axis[k + 1]) {
				i0 = k;
				i1 = k + 1;
				const float span = axis[k + 1] - axis[k];
				t = (span > 1e-5f) ? std::clamp((val - axis[k]) / span, 0.0f, 1.0f) : 0.0f;
				return;
			}
		}
		i0 = i1 = cnt - 1;
		t = 0.0f;
	}

	void AdditiveAimOffsetLibrary::ApplyWorldAimAndWriteLocal(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		__m128                                    comQ,
		const __m128                              oldW[64],
		float                                     torsoYawDeg,
		float                                     torsoPitchDeg,
		float                                     headYawDeg,
		float                                     headPitchDeg,
		float                                     crouchAlpha,
		float                                     wAll,
		float                                     headWeight) const noexcept
	{
		const std::size_t n = m_bones.size();
		const std::size_t poseSize = ioPose.size();
		const std::size_t yc = m_yawDeg.size();
		const std::size_t pc = m_pitchDeg.size();
		const float crouchA = (m_stanceCount >= 2u) ? std::clamp(crouchAlpha, 0.0f, 1.0f) : 0.0f;
		const bool onlyStand = (crouchA <= 1e-4f);
		const bool onlyCrouch = (crouchA >= 1.0f - 1e-4f);
		const float headW = std::clamp(headWeight, 0.0f, 1.0f);
		const auto* const deltaData = m_deltas.data();

		auto sampleBoneAt = [&](std::size_t boneIdx, float yaw, float pitch) noexcept -> __m128 {
			std::size_t y0 = 0, y1 = 0, p0 = 0, p1 = 0;
			float ty = 0.0f, tp = 0.0f;
			FindAxisBracket(m_yawDeg, m_yawUniform, m_yawMin, m_yawInvStep, yaw, y0, y1, ty);
			FindAxisBracket(m_pitchDeg, m_pitchUniform, m_pitchMin, m_pitchInvStep, pitch, p0, p1, tp);
			const float w00 = (1.0f - ty) * (1.0f - tp);
			const float w01 = ty * (1.0f - tp);
			const float w10 = (1.0f - ty) * tp;
			const float w11 = ty * tp;
			auto sampleStance = [&](std::size_t stance) noexcept -> __m128 {
				const std::size_t base00 = ((stance * pc + p0) * yc + y0) * n + boneIdx;
				const std::size_t base01 = ((stance * pc + p0) * yc + y1) * n + boneIdx;
				const std::size_t base10 = ((stance * pc + p1) * yc + y0) * n + boneIdx;
				const std::size_t base11 = ((stance * pc + p1) * yc + y1) * n + boneIdx;
				return Math::QuatBilinearNlerp4Simd(
					deltaData[base00].data(), deltaData[base01].data(),
					deltaData[base10].data(), deltaData[base11].data(),
					w00, w01, w10, w11);
			};
			if (onlyStand) {
				return sampleStance(0);
			}
			if (onlyCrouch) {
				return sampleStance(1);
			}
			return Math::QuatFastSlerpShortSimd(sampleStance(0), sampleStance(1), crouchA);
		};

		// Precompute torso bracket, bilinear weights, and base pointers once for all non-head bones.
		std::size_t ty0 = 0, ty1 = 0, tp0 = 0, tp1 = 0;
		float tty = 0.0f, ttp = 0.0f;
		FindAxisBracket(m_yawDeg, m_yawUniform, m_yawMin, m_yawInvStep, torsoYawDeg, ty0, ty1, tty);
		FindAxisBracket(m_pitchDeg, m_pitchUniform, m_pitchMin, m_pitchInvStep, torsoPitchDeg, tp0, tp1, ttp);
		const float tw00 = (1.0f - tty) * (1.0f - ttp);
		const float tw01 = tty * (1.0f - ttp);
		const float tw10 = (1.0f - tty) * ttp;
		const float tw11 = tty * ttp;
		const auto* const s0_00 = deltaData + ((0u * pc + tp0) * yc + ty0) * n;
		const auto* const s0_01 = deltaData + ((0u * pc + tp0) * yc + ty1) * n;
		const auto* const s0_10 = deltaData + ((0u * pc + tp1) * yc + ty0) * n;
		const auto* const s0_11 = deltaData + ((0u * pc + tp1) * yc + ty1) * n;
		const auto* const s1_00 = (!onlyStand) ? (deltaData + ((1u * pc + tp0) * yc + ty0) * n) : nullptr;
		const auto* const s1_01 = (!onlyStand) ? (deltaData + ((1u * pc + tp0) * yc + ty1) * n) : nullptr;
		const auto* const s1_10 = (!onlyStand) ? (deltaData + ((1u * pc + tp1) * yc + ty0) * n) : nullptr;
		const auto* const s1_11 = (!onlyStand) ? (deltaData + ((1u * pc + tp1) * yc + ty1) * n) : nullptr;
		const bool hasCascadeDelta =
			(std::abs(headYawDeg - torsoYawDeg) > 0.05f) ||
			(std::abs(headPitchDeg - torsoPitchDeg) > 0.05f);

		auto sampleTorsoBone = [&](std::size_t boneIdx) noexcept -> __m128 {
			if (onlyStand) {
				return Math::QuatBilinearNlerp4Simd(
					s0_00[boneIdx].data(), s0_01[boneIdx].data(),
					s0_10[boneIdx].data(), s0_11[boneIdx].data(),
					tw00, tw01, tw10, tw11);
			}
			if (onlyCrouch) {
				return Math::QuatBilinearNlerp4Simd(
					s1_00[boneIdx].data(), s1_01[boneIdx].data(),
					s1_10[boneIdx].data(), s1_11[boneIdx].data(),
					tw00, tw01, tw10, tw11);
			}
			const __m128 qStand = Math::QuatBilinearNlerp4Simd(
				s0_00[boneIdx].data(), s0_01[boneIdx].data(),
				s0_10[boneIdx].data(), s0_11[boneIdx].data(),
				tw00, tw01, tw10, tw11);
			const __m128 qCrouch = Math::QuatBilinearNlerp4Simd(
				s1_00[boneIdx].data(), s1_01[boneIdx].data(),
				s1_10[boneIdx].data(), s1_11[boneIdx].data(),
				tw00, tw01, tw10, tw11);
			return Math::QuatFastSlerpShortSimd(qStand, qCrouch, crouchA);
		};

		alignas(16) __m128 newW[64];
		for (std::size_t i = 0; i < n; ++i) {
			const auto& b = m_bones[i];
			const __m128 parentNew = (b.parentEntry < 0) ? comQ : newW[static_cast<std::size_t>(b.parentEntry)];
			if (b.ozzIndex < 0 || static_cast<std::size_t>(b.ozzIndex) >= poseSize) {
				newW[i] = parentNew;
				continue;
			}

			const float boneW = wAll * (b.isHead ? headW : 1.0f);
			if (boneW < 1e-4f) {
				newW[i] = oldW[i];
			} else {
				const __m128 qCell = (hasCascadeDelta && b.cascadeAlpha > 1e-4f)
					? sampleBoneAt(
						i,
						torsoYawDeg + (headYawDeg - torsoYawDeg) * b.cascadeAlpha,
						torsoPitchDeg + (headPitchDeg - torsoPitchDeg) * b.cascadeAlpha)
					: sampleTorsoBone(i);
				const __m128 dqMesh = (boneW >= 1.0f - 1e-4f)
					? qCell
					: Math::QuatFastSlerpFromIdentSimd(qCell, boneW);
				newW[i] = Math::QuatMulSimd(dqMesh, oldW[i]);
			}

			const __m128 localQ = Math::QuatNormalizeFastSimd(
				Math::QuatMulSimd(Math::QuatConjSimd(parentNew), newW[i]));
			_mm_storeu_ps(ioPose[static_cast<std::size_t>(b.ozzIndex)].rot, localQ);
		}
	}
}
