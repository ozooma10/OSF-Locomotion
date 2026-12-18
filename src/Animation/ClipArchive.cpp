#include "Animation/ClipLoader.h"

#include "ozz/animation/runtime/skeleton_utils.h"
#include "ozz/base/io/archive.h"
#include "ozz/base/io/stream.h"

#include <climits>
#include <cstring>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		// Zero-copy read-only ozz::io::Stream over a pre-loaded memory buffer.
		class SpanReadStream final : public ozz::io::Stream
		{
		public:
			SpanReadStream(const std::byte* data, std::size_t size) noexcept :
				m_data(data),
				m_size(size)
			{}

			bool opened() const override { return m_data != nullptr; }

			std::size_t Read(void* buffer, std::size_t size) override
			{
				if (!m_data || !buffer || m_pos >= m_size) {
					return 0;
				}
				const std::size_t n = std::min(size, m_size - m_pos);
				std::memcpy(buffer, m_data + m_pos, n);
				m_pos += n;
				return n;
			}

			std::size_t Write(const void*, std::size_t) override { return 0; }

			int Seek(int offset, Origin origin) override
			{
				std::int64_t next = 0;
				if (origin == kSet) {
					next = static_cast<std::int64_t>(offset);
				} else if (origin == kCurrent) {
					next = static_cast<std::int64_t>(m_pos) + static_cast<std::int64_t>(offset);
				} else if (origin == kEnd) {
					next = static_cast<std::int64_t>(m_size) + static_cast<std::int64_t>(offset);
				} else {
					return -1;
				}
				if (next < 0 || next > static_cast<std::int64_t>(m_size)) {
					return -1;
				}
				m_pos = static_cast<std::size_t>(next);
				return 0;
			}

			int Tell() const override { return static_cast<int>(m_pos); }
			std::size_t Size() const override { return m_size; }

		private:
			const std::byte* m_data = nullptr;
			std::size_t      m_size = 0;
			std::size_t      m_pos = 0;
		};
	}

	void PopulateRestPose(
		const ozz::animation::Skeleton&     skeleton,
		std::vector<JointTrs>&              outRestPose,
		std::vector<ozz::math::Transform>*  outTransforms)
	{
		const int numJoints = skeleton.num_joints();
		outRestPose.resize(static_cast<std::size_t>(numJoints));
		if (outTransforms) {
			outTransforms->resize(static_cast<std::size_t>(numJoints));
		}
		for (int j = 0; j < numJoints; ++j) {
			const auto rest = ozz::animation::GetJointLocalRestPose(skeleton, j);
			if (outTransforms) {
				(*outTransforms)[static_cast<std::size_t>(j)] = rest;
			}
			outRestPose[static_cast<std::size_t>(j)] = {
				.pos = { rest.translation.x, rest.translation.y, rest.translation.z },
				.rot = { rest.rotation.x, rest.rotation.y, rest.rotation.z, rest.rotation.w },
			};
		}
	}

	bool ReadClipArchive(std::span<const std::byte> bytes, std::size_t expectedClipCount, ClipLibrary& out)
	{
		if (bytes.empty() || bytes.size() > INT_MAX || !expectedClipCount || expectedClipCount > 4096) {
			return false;
		}
		SpanReadStream stream(bytes.data(), bytes.size());
		ozz::io::IArchive archive(&stream);

		if (!archive.TestTag<ozz::animation::Skeleton>()) {
			return false;
		}
		auto skel = ozz::make_unique<ozz::animation::Skeleton>();
		archive >> *skel;
		const int numJoints = skel->num_joints();
		if (numJoints <= 0 || numJoints > ozz::animation::Skeleton::kMaxJoints) {
			return false;
		}

		decltype(out.animations) anims;
		anims.reserve(expectedClipCount);
		for (std::size_t i = 0; i < expectedClipCount; ++i) {
			if (!archive.TestTag<ozz::animation::Animation>()) {
				return false;
			}
			auto anim = ozz::make_unique<ozz::animation::Animation>();
			archive >> *anim;
			if (anim->num_tracks() != numJoints || !(anim->duration() > 0) || !std::isfinite(anim->duration())) {
				return false;
			}
			anims.push_back(std::move(anim));
		}

		if (static_cast<std::size_t>(stream.Tell()) != bytes.size()) {
			return false;
		}

		out.skeleton = std::move(skel);
		out.animations = std::move(anims);
		PopulateRestPose(*out.skeleton, out.restPose);
		return true;
	}

	void UnpackSoaToTrs(
		const std::vector<ozz::math::SoaTransform>& soa,
		int                                         numJoints,
		std::vector<JointTrs>&                      outTrs) noexcept
	{
		UnpackSoaToAoS(soa, numJoints, outTrs);
	}
}
