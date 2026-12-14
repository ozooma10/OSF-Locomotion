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
			SpanReadStream(const std::byte* a_data, std::size_t a_size) noexcept :
				_data(a_data),
				_size(a_size)
			{}

			bool opened() const override { return _data != nullptr; }

			std::size_t Read(void* a_buffer, std::size_t a_size) override
			{
				if (!_data || !a_buffer || _pos >= _size) {
					return 0;
				}
				const std::size_t n = std::min(a_size, _size - _pos);
				std::memcpy(a_buffer, _data + _pos, n);
				_pos += n;
				return n;
			}

			std::size_t Write(const void*, std::size_t) override { return 0; }

			int Seek(int a_offset, Origin a_origin) override
			{
				std::int64_t next = 0;
				if (a_origin == kSet) {
					next = static_cast<std::int64_t>(a_offset);
				} else if (a_origin == kCurrent) {
					next = static_cast<std::int64_t>(_pos) + static_cast<std::int64_t>(a_offset);
				} else if (a_origin == kEnd) {
					next = static_cast<std::int64_t>(_size) + static_cast<std::int64_t>(a_offset);
				} else {
					return -1;
				}
				if (next < 0 || next > static_cast<std::int64_t>(_size)) {
					return -1;
				}
				_pos = static_cast<std::size_t>(next);
				return 0;
			}

			int Tell() const override { return static_cast<int>(_pos); }
			std::size_t Size() const override { return _size; }

		private:
			const std::byte* _data = nullptr;
			std::size_t      _size = 0;
			std::size_t      _pos = 0;
		};
	}

	void PopulateRestPose(
		const ozz::animation::Skeleton&     a_skeleton,
		std::vector<JointTrs>&              a_outRestPose,
		std::vector<ozz::math::Transform>*  a_outTransforms)
	{
		const int numJoints = a_skeleton.num_joints();
		a_outRestPose.resize(static_cast<std::size_t>(numJoints));
		if (a_outTransforms) {
			a_outTransforms->resize(static_cast<std::size_t>(numJoints));
		}
		for (int j = 0; j < numJoints; ++j) {
			const auto rest = ozz::animation::GetJointLocalRestPose(a_skeleton, j);
			if (a_outTransforms) {
				(*a_outTransforms)[static_cast<std::size_t>(j)] = rest;
			}
			a_outRestPose[static_cast<std::size_t>(j)] = {
				.pos = { rest.translation.x, rest.translation.y, rest.translation.z },
				.rot = { rest.rotation.x, rest.rotation.y, rest.rotation.z, rest.rotation.w },
			};
		}
	}

	bool ReadClipArchive(std::span<const std::byte> a_bytes, std::size_t a_expectedClipCount, ClipLibrary& a_out)
	{
		if (a_bytes.empty() || a_bytes.size() > INT_MAX || !a_expectedClipCount || a_expectedClipCount > 4096) {
			return false;
		}
		SpanReadStream stream(a_bytes.data(), a_bytes.size());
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

		std::vector<ozz::unique_ptr<ozz::animation::Animation>> anims;
		anims.reserve(a_expectedClipCount);
		for (std::size_t i = 0; i < a_expectedClipCount; ++i) {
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

		if (static_cast<std::size_t>(stream.Tell()) != a_bytes.size()) {
			return false;
		}

		a_out.skeleton = std::move(skel);
		a_out.animations = std::move(anims);
		PopulateRestPose(*a_out.skeleton, a_out.restPose);
		return true;
	}

	void UnpackSoaToTrs(
		const std::vector<ozz::math::SoaTransform>& a_soa,
		int                                         a_numJoints,
		std::vector<JointTrs>&                      a_outTrs) noexcept
	{
		UnpackSoaToAoS(a_soa, a_numJoints, a_outTrs);
	}
}
