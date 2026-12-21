#pragma once

#include "ozz/animation/runtime/animation.h"
#include "ozz/animation/runtime/sampling_job.h"
#include "ozz/base/maths/soa_transform.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Animation
{
	// Rapid interruptions can restart the same take in different blend slots.
	// Keep only raw Ozz output. Warping, state and weights belong to each slot.
	class BlendSampleCache
	{
	public:
		void Resize(std::size_t soaCount)
		{
			Clear();
			m_samples.resize(soaCount * kCapacity);
			m_stride = soaCount;
		}

		void Clear() noexcept
		{
			m_count = m_next = 0;
		}

		[[nodiscard]] bool Sample(const ozz::animation::SamplingJob& job, bool interrupted) noexcept
		{
			// Sequential playback already has a warm cursor. Avoid the copy unless
			// multiple fades overlap or a non-looping take holds its endpoint.
			if ((!interrupted && job.ratio != 1.0f) || !job.animation || !job.context ||
			    !m_stride || job.output.size() != m_stride ||
			    static_cast<std::size_t>(job.animation->num_soa_tracks()) != m_stride) {
				return job.Run();
			}
			const Key key{ job.animation, std::bit_cast<std::uint32_t>(job.ratio) };
			for (std::size_t i = 0; i < m_count; ++i) {
				if (m_keys[i] == key) {
					if (!job.Validate()) return false;
					std::copy_n(m_samples.data() + i * m_stride, m_stride, job.output.data());
					return true;
				}
			}
			if (!job.Run()) return false;
			std::copy_n(job.output.data(), m_stride, m_samples.data() + m_next * m_stride);
			m_keys[m_next] = key;
			m_count = std::min(m_count + 1, kCapacity);
			m_next = (m_next + 1) % kCapacity;
			return true;
		}

	private:
		struct Key
		{
			const ozz::animation::Animation* animation;
			std::uint32_t ratio;
			bool operator==(const Key&) const = default;
		};
		static constexpr std::size_t kCapacity = 16;
		std::array<Key, kCapacity> m_keys{};
		std::vector<ozz::math::SoaTransform> m_samples;
		std::size_t m_count = 0, m_next = 0, m_stride = 0;
	};
}
