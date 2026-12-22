#include "Animation/ClipLoader.h"
#include "Animation/BinaryFile.h"

#include "fastgltf/core.hpp"
#include "fastgltf/tools.hpp"
#include "fastgltf/types.hpp"

#include "ozz/animation/offline/animation_builder.h"
#include "ozz/animation/offline/animation_optimizer.h"
#include "ozz/animation/offline/raw_animation.h"
#include "ozz/animation/offline/raw_skeleton.h"
#include "ozz/animation/offline/skeleton_builder.h"
#include "ozz/animation/runtime/skeleton_utils.h"
#include "ozz/base/io/archive.h"
#include "ozz/base/io/stream.h"
#include "ozz/base/maths/simd_math.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <climits>
#include <cmath>
#include <cstring>
#include <fstream>
#include <mutex>
#include <string_view>
#include <thread>
#include <unordered_map>

namespace fastgltf
{
	template <>
	struct ElementTraits<ozz::math::Float3> : ElementTraitsBase<ozz::math::Float3, AccessorType::Vec3, float> {};

	template <>
	struct ElementTraits<ozz::math::Quaternion> : ElementTraitsBase<ozz::math::Quaternion, AccessorType::Vec4, float> {};
}

namespace OSF::Locomotion::Animation
{
	namespace
	{
		inline constexpr char          kOzzCacheMagic[4] = { 'O', 'Z', 'Z', 'C' };
		inline constexpr std::uint32_t kOzzCacheVersion = 1u;

		struct OzzCacheHeader
		{
			char          magic[4]{};
			std::uint32_t version = 0;
			std::uint32_t clipCount = 0;
			std::uint32_t reserved = 0;
			std::uint64_t sourceFingerprint = 0;
			std::uint64_t payloadHash = 0;
		};
		static_assert(sizeof(OzzCacheHeader) == 32);

		[[nodiscard]] std::uint64_t Fnv1a64Update(std::uint64_t h, const void* data, std::size_t len) noexcept
		{
			constexpr std::uint64_t kPrime = 1099511628211ull;
			const auto* p = static_cast<const std::uint8_t*>(data);
			for (std::size_t i = 0; i < len; ++i) {
				h ^= static_cast<std::uint64_t>(p[i]);
				h *= kPrime;
			}
			return h;
		}

		struct FileSizeAndMtime
		{
			std::uint64_t size = 0;
			std::uint64_t mtime = 0;
		};

		[[nodiscard]] bool StatFileSizeAndMtime(
			const std::filesystem::path& path,
			FileSizeAndMtime&            out) noexcept
		{
#ifdef _WIN32
			WIN32_FILE_ATTRIBUTE_DATA fad{};
			if (!::GetFileAttributesExW(path.c_str(), GetFileExInfoStandard, &fad)) {
				return false;
			}
			if ((fad.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) != 0u) {
				return false;
			}
			out.size = (static_cast<std::uint64_t>(fad.nFileSizeHigh) << 32u) |
			             static_cast<std::uint64_t>(fad.nFileSizeLow);
			out.mtime = (static_cast<std::uint64_t>(fad.ftLastWriteTime.dwHighDateTime) << 32u) |
			              static_cast<std::uint64_t>(fad.ftLastWriteTime.dwLowDateTime);
			return true;
#else
			std::error_code ec;
			const auto sz = std::filesystem::file_size(path, ec);
			if (ec) return false;
			const auto mt = std::filesystem::last_write_time(path, ec);
			if (ec) return false;
			out.size = static_cast<std::uint64_t>(sz);
			out.mtime = static_cast<std::uint64_t>(mt.time_since_epoch().count());
			return true;
#endif
		}

		[[nodiscard]] bool ComputeGlbFingerprint(
			const std::filesystem::path&    rootDir,
			const std::vector<std::string>& glbRelPaths,
			std::uint64_t&                  outFingerprint)
		{
			std::uint64_t h = 14695981039346656037ull;
			const std::uint32_t ver = kOzzCacheVersion;
			const std::uint32_t cnt = static_cast<std::uint32_t>(glbRelPaths.size());
			h = Fnv1a64Update(h, &ver, sizeof(ver));
			h = Fnv1a64Update(h, &cnt, sizeof(cnt));

#ifdef _WIN32
			// Single directory scan per unique parent folder (~0.3 ms for 296 files instead of 296 stat syscalls).
			using DirStatMap = std::unordered_map<std::string, FileSizeAndMtime>;
			std::unordered_map<std::string, DirStatMap> dirCache;
			std::string lowerName;
			lowerName.reserve(96);

			auto scanDirectory = [&](const std::string& dirKey) -> const DirStatMap& {
				auto it = dirCache.find(dirKey);
				if (it != dirCache.end()) {
					return it->second;
				}
				DirStatMap& map = dirCache[dirKey];
				map.reserve(512);
				std::filesystem::path pattern = dirKey.empty() ? rootDir : (rootDir / dirKey);
				pattern /= L"*";
				WIN32_FIND_DATAW ffd{};
				HANDLE hFind = ::FindFirstFileExW(
					pattern.c_str(), FindExInfoBasic, &ffd, FindExSearchNameMatch, nullptr, FIND_FIRST_EX_LARGE_FETCH);
				if (hFind != INVALID_HANDLE_VALUE) {
					do {
						if ((ffd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) != 0u) {
							continue;
						}
						std::string asciiLower;
						bool asciiOk = true;
						for (const wchar_t* wp = ffd.cFileName; *wp != L'\0'; ++wp) {
							const wchar_t wc = *wp;
							if (wc > 0x7F) {
								asciiOk = false;
								break;
							}
							const char c = static_cast<char>(wc);
							asciiLower.push_back((c >= 'A' && c <= 'Z') ? static_cast<char>(c + ('a' - 'A')) : c);
						}
						if (asciiOk) {
							FileSizeAndMtime st{};
							st.size = (static_cast<std::uint64_t>(ffd.nFileSizeHigh) << 32u) |
							          static_cast<std::uint64_t>(ffd.nFileSizeLow);
							st.mtime = (static_cast<std::uint64_t>(ffd.ftLastWriteTime.dwHighDateTime) << 32u) |
							           static_cast<std::uint64_t>(ffd.ftLastWriteTime.dwLowDateTime);
							map.emplace(std::move(asciiLower), st);
						}
					} while (::FindNextFileW(hFind, &ffd));
					::FindClose(hFind);
				}
				return map;
			};

			std::filesystem::path fallbackPath;
			for (const auto& rel : glbRelPaths) {
				const std::size_t sepPos = rel.find_last_of("/\\");
				const std::string dirKey = (sepPos != std::string::npos) ? rel.substr(0, sepPos) : std::string{};
				const std::string_view fnameView = (sepPos != std::string::npos)
					? std::string_view(rel).substr(sepPos + 1u)
					: std::string_view(rel);
				lowerName.clear();
				lowerName.reserve(fnameView.size());
				for (char c : fnameView) {
					lowerName.push_back((c >= 'A' && c <= 'Z') ? static_cast<char>(c + ('a' - 'A')) : c);
				}

				const auto& dirMap = scanDirectory(dirKey);
				FileSizeAndMtime st{};
				if (const auto fit = dirMap.find(lowerName); fit != dirMap.end()) {
					st = fit->second;
				} else {
					fallbackPath = rootDir;
					fallbackPath /= rel;
					if (!StatFileSizeAndMtime(fallbackPath, st)) {
						return false;
					}
				}
				h = Fnv1a64Update(h, rel.data(), rel.size());
				const std::uint8_t sep = 0u;
				h = Fnv1a64Update(h, &sep, 1u);
				h = Fnv1a64Update(h, &st.size, sizeof(st.size));
				h = Fnv1a64Update(h, &st.mtime, sizeof(st.mtime));
			}
#else
			std::filesystem::path fullPath;
			for (const auto& rel : glbRelPaths) {
				fullPath = rootDir;
				fullPath /= rel;
				FileSizeAndMtime st{};
				if (!StatFileSizeAndMtime(fullPath, st)) {
					return false;
				}
				h = Fnv1a64Update(h, rel.data(), rel.size());
				const std::uint8_t sep = 0u;
				h = Fnv1a64Update(h, &sep, 1u);
				h = Fnv1a64Update(h, &st.size, sizeof(st.size));
				h = Fnv1a64Update(h, &st.mtime, sizeof(st.mtime));
			}
#endif
			outFingerprint = h;
			return true;
		}

		// Contiguous write-only ozz::io::Stream appending into a std::vector<std::byte> starting after header.
		class VectorWriteStream final : public ozz::io::Stream
		{
		public:
			VectorWriteStream(std::vector<std::byte>& buf, std::size_t baseOffset) noexcept :
				m_buf(buf),
				m_base(baseOffset)
			{}

			bool opened() const override { return true; }

			std::size_t Read(void*, std::size_t) override { return 0; }

			std::size_t Write(const void* buffer, std::size_t size) override
			{
				if (!buffer || size == 0) {
					return 0;
				}
				const std::size_t absEnd = m_base + m_pos + size;
				if (absEnd > m_buf.size()) {
					m_buf.resize(absEnd);
				}
				std::memcpy(m_buf.data() + m_base + m_pos, buffer, size);
				m_pos += size;
				return size;
			}

			int Seek(int offset, Origin origin) override
			{
				const std::size_t curSize = (m_buf.size() > m_base) ? (m_buf.size() - m_base) : 0u;
				std::int64_t next = 0;
				if (origin == kSet) {
					next = static_cast<std::int64_t>(offset);
				} else if (origin == kCurrent) {
					next = static_cast<std::int64_t>(m_pos) + static_cast<std::int64_t>(offset);
				} else if (origin == kEnd) {
					next = static_cast<std::int64_t>(curSize) + static_cast<std::int64_t>(offset);
				} else {
					return -1;
				}
				if (next < 0 || next > static_cast<std::int64_t>(INT_MAX)) {
					return -1;
				}
				m_pos = static_cast<std::size_t>(next);
				return 0;
			}

			int Tell() const override { return static_cast<int>(m_pos); }
			std::size_t Size() const override { return (m_buf.size() > m_base) ? (m_buf.size() - m_base) : 0u; }

		private:
			std::vector<std::byte>& m_buf;
			std::size_t             m_base = 0;
			std::size_t             m_pos = 0;
		};

		[[nodiscard]] bool TryLoadOzzCache(
			const std::filesystem::path& cachePath,
			std::size_t                  expectedClipCount,
			std::uint64_t                expectedFingerprint,
			ClipLibrary&                 out)
		{
			MappedReadOnlyFile mapped;
			if (!mapped.Open(cachePath, sizeof(OzzCacheHeader), 256u * 1024u * 1024u)) {
				return false;
			}
			const std::size_t totalBytes = mapped.Size();
			const std::byte* const basePtr = mapped.Data();

			OzzCacheHeader hdr{};
			std::memcpy(&hdr, basePtr, sizeof(hdr));
			if (std::memcmp(hdr.magic, kOzzCacheMagic, 4) != 0 ||
			    hdr.version != kOzzCacheVersion ||
			    hdr.clipCount != static_cast<std::uint32_t>(expectedClipCount) ||
			    hdr.sourceFingerprint != expectedFingerprint) {
				return false;
			}

			const std::size_t payloadBytes = totalBytes - sizeof(OzzCacheHeader);
			if (payloadBytes == 0 || payloadBytes > static_cast<std::size_t>(INT_MAX)) {
				return false;
			}
			const std::byte* payloadPtr = basePtr + sizeof(OzzCacheHeader);
			if (FastHash64(payloadPtr, payloadBytes) != hdr.payloadHash) {
				return false;
			}

			return ReadClipArchive({ payloadPtr, payloadBytes }, expectedClipCount, out);
		}

		void TrySaveOzzCache(
			const std::filesystem::path& cachePath,
			std::uint64_t                sourceFingerprint,
			const ClipLibrary&           lib)
		{
			if (!lib.Valid()) {
				return;
			}
			std::vector<std::byte> raw;
			raw.reserve(sizeof(OzzCacheHeader) + lib.animations.size() * 160u * 1024u + 16384u);
			raw.resize(sizeof(OzzCacheHeader));

			if (!AppendClipArchive(raw, lib)) return;
			const std::size_t payloadBytes = raw.size() - sizeof(OzzCacheHeader);
			if (payloadBytes == 0 || payloadBytes > static_cast<std::size_t>(INT_MAX)) {
				return;
			}

			OzzCacheHeader hdr{};
			std::memcpy(hdr.magic, kOzzCacheMagic, 4);
			hdr.version = kOzzCacheVersion;
			hdr.clipCount = static_cast<std::uint32_t>(lib.animations.size());
			hdr.sourceFingerprint = sourceFingerprint;
			hdr.payloadHash = FastHash64(raw.data() + sizeof(OzzCacheHeader), payloadBytes);
			std::memcpy(raw.data(), &hdr, sizeof(hdr));

			if (const auto parent = cachePath.parent_path(); !parent.empty()) {
				std::error_code dirEc;
				std::filesystem::create_directories(parent, dirEc);
			}

			auto tmpPath = cachePath;
			tmpPath += ".tmp";
			{
				std::ofstream out(tmpPath, std::ios::binary | std::ios::trunc);
				if (!out) {
					return;
				}
				out.write(reinterpret_cast<const char*>(raw.data()), static_cast<std::streamsize>(raw.size()));
				if (!out.good()) {
					out.close();
					std::error_code rmEc;
					std::filesystem::remove(tmpPath, rmEc);
					return;
				}
			}
			std::error_code renEc;
			std::filesystem::rename(tmpPath, cachePath, renEc);
			if (renEc) {
				std::error_code rmEc;
				std::filesystem::remove(tmpPath, rmEc);
			}
		}

		struct AnimBuildScratch
		{
			std::string                                lower;
			std::vector<float>                         times;
			std::vector<int>                           nodeToJoint;
			std::vector<ozz::math::Quaternion>         quats;
			std::vector<ozz::math::Float3>             vec3s;
			ozz::animation::offline::RawAnimation      raw;
			ozz::animation::offline::RawAnimation      optRaw;
			ozz::animation::offline::AnimationOptimizer optimizer;
			ozz::animation::offline::AnimationBuilder  builder;

			void Prepare(std::size_t numJoints)
			{
				lower.reserve(64);
				times.reserve(512);
				quats.reserve(512);
				vec3s.reserve(512);
				raw.tracks.resize(numJoints);
				// Quality-first 1.0 mm hierarchical end-effector tolerance (ozz default) + 0.5 s IFrames:
				// visually identical to 0.5 mm while cutting clip working-set and keeping random clip-switch seeks fast.
				optimizer.setting = ozz::animation::offline::AnimationOptimizer::Setting(1e-3f, 1e-1f);
				builder.iframe_interval = 0.5f;
			}
		};

		bool LoadGltfAsset(
			const std::filesystem::path& path,
			fastgltf::Parser&            parser,
			std::vector<std::byte>&      fileBuf,
			fastgltf::Asset&             out,
			std::string&                 err)
		{
			std::ifstream f(path, std::ios::binary | std::ios::ate);
			if (!f) {
				err = "failed to open " + path.string();
				return false;
			}
			const auto sz = f.tellg();
			if (sz <= 0 || sz > 64 * 1024 * 1024) {
				err = "invalid file size for " + path.string();
				return false;
			}
			fileBuf.resize(static_cast<std::size_t>(sz));
			f.seekg(0);
			if (!f.read(reinterpret_cast<char*>(fileBuf.data()), sz)) {
				err = "failed to read " + path.string();
				return false;
			}
			auto buf = fastgltf::GltfDataBuffer::FromBytes(fileBuf.data(), fileBuf.size());
			if (buf.error() != fastgltf::Error::None) {
				err = "fastgltf buffer error";
				return false;
			}
			const auto opts = fastgltf::Options::LoadExternalBuffers | fastgltf::Options::DecomposeNodeMatrices;
			const auto cats = fastgltf::Category::Animations | fastgltf::Category::Nodes |
			                  fastgltf::Category::Buffers | fastgltf::Category::BufferViews | fastgltf::Category::Accessors;
			auto parsed = parser.loadGltf(buf.get(), path.parent_path(), opts, cats);
			if (parsed.error() != fastgltf::Error::None) {
				err = "fastgltf parse error in " + path.filename().string();
				return false;
			}
			out = std::move(parsed.get());
			return true;
		}

		ozz::math::Transform NodeTrs(const fastgltf::Node& node)
		{
			ozz::math::Transform t = ozz::math::Transform::identity();
			if (std::holds_alternative<fastgltf::TRS>(node.transform)) {
				const auto& trs = std::get<fastgltf::TRS>(node.transform);
				t.translation = { trs.translation[0], trs.translation[1], trs.translation[2] };
				t.rotation = { trs.rotation[0], trs.rotation[1], trs.rotation[2], trs.rotation[3] };
				t.scale = { trs.scale[0], trs.scale[1], trs.scale[2] };
			}
			return t;
		}

		[[nodiscard]] bool IsInDrivenBoneAllowlist(std::string_view lowerName) noexcept
		{
			for (const auto& name : kDrivenLocomotionBones) {
				if (lowerName == name) return true;
			}
			return false;
		}

		bool PruneUndrivenJointSubtree(ozz::animation::offline::RawSkeleton::Joint& joint)
		{
			bool keep = IsInDrivenBoneAllowlist(Math::ToLower(joint.name));
			auto& ch = joint.children;
			std::size_t write = 0;
			for (std::size_t i = 0; i < ch.size(); ++i) {
				if (PruneUndrivenJointSubtree(ch[i])) {
					if (write != i) {
						ch[write] = std::move(ch[i]);
					}
					++write;
					keep = true;
				}
			}
			ch.resize(write);
			return keep;
		}

		ozz::unique_ptr<ozz::animation::Skeleton> BuildSkeleton(
			const fastgltf::Asset& asset,
			bool                   pruneUndrivenJoints)
		{
			const auto& nodes = asset.nodes;
			std::vector<bool> isChild(nodes.size(), false);
			for (const auto& n : nodes) {
				for (auto ch : n.children) {
					if (ch < nodes.size()) isChild[ch] = true;
				}
			}

			ozz::animation::offline::RawSkeleton raw;
			struct Pending
			{
				std::size_t                                               idx;
				ozz::animation::offline::RawSkeleton::Joint::Children*    dst;
			};
			std::vector<bool> visited(nodes.size(), false);
			std::vector<Pending> stack;
			for (std::size_t i = nodes.size(); i-- > 0;) {
				if (!isChild[i]) stack.push_back({ i, &raw.roots });
			}

			while (!stack.empty()) {
				const auto cur = stack.back();
				stack.pop_back();
				if (cur.idx >= nodes.size() || visited[cur.idx]) return nullptr;
				visited[cur.idx] = true;
				const auto& n = nodes[cur.idx];
				auto& j = cur.dst->emplace_back();
				j.name = n.name.c_str();
				j.transform = NodeTrs(n);
				for (auto it = n.children.rbegin(); it != n.children.rend(); ++it) {
					if (*it < nodes.size()) stack.push_back({ *it, &j.children });
				}
			}
			if (pruneUndrivenJoints && !raw.roots.empty()) {
				// Only prune when the skeleton actually matches the Starfield human locomotion rig
				// (so synthetic test rigs with arbitrary joint names stay untouched).
				bool hasDriven = false;
				for (const auto& n : nodes) {
					if (IsInDrivenBoneAllowlist(Math::ToLower(n.name.c_str()))) {
						hasDriven = true;
						break;
					}
				}
				if (hasDriven) {
					std::size_t write = 0;
					for (std::size_t i = 0; i < raw.roots.size(); ++i) {
						if (PruneUndrivenJointSubtree(raw.roots[i])) {
							if (write != i) {
								raw.roots[write] = std::move(raw.roots[i]);
							}
							++write;
						}
					}
					raw.roots.resize(write);
				}
			}
			if (!raw.Validate()) return nullptr;
			ozz::animation::offline::SkeletonBuilder builder;
			return builder(raw);
		}

		struct JointTrackPolicy
		{
			std::vector<std::uint8_t> allowRot;
			std::vector<std::uint8_t> allowTrans;
		};

		JointTrackPolicy BuildJointTrackPolicy(
			const ozz::animation::Skeleton& skeleton,
			bool                            stripUndrivenTracks)
		{
			const int numJoints = skeleton.num_joints();
			const auto names = skeleton.joint_names();
			JointTrackPolicy pol{};
			pol.allowRot.assign(static_cast<std::size_t>(numJoints), 1u);
			pol.allowTrans.assign(static_cast<std::size_t>(numJoints), 1u);
			if (!stripUndrivenTracks) {
				return pol;
			}
			for (int j = 0; j < numJoints; ++j) {
				const std::string lower = Math::ToLower(names[j]);
				const bool driven = IsInDrivenBoneAllowlist(lower);
				pol.allowRot[static_cast<std::size_t>(j)] = driven ? 1u : 0u;
				// Only COM (and C_Hips for safety) carry animated translations; all other joints
				// use exact rest-pose bone offsets (and live rig->local offsets in Starfield).
				pol.allowTrans[static_cast<std::size_t>(j)] = (lower == "com" || lower == "c_hips") ? 1u : 0u;
			}
			return pol;
		}

		ozz::unique_ptr<ozz::animation::Animation> BuildAnimation(
			const fastgltf::Asset&                         asset,
			const ozz::animation::Skeleton&                skeleton,
			const std::vector<ozz::math::Transform>&       restTransforms,
			const std::unordered_map<std::string, int>&    jointByLowerName,
			const JointTrackPolicy&                        trackPolicy,
			bool                                           stripScale,
			AnimBuildScratch&                              scratch)
		{
			if (asset.animations.empty()) return nullptr;
			const auto& ganim = asset.animations[0];

			const std::size_t numJoints = restTransforms.size();
			auto& raw = scratch.raw;
			if (raw.tracks.size() != numJoints) {
				raw.tracks.resize(numJoints);
			}
			for (std::size_t i = 0; i < numJoints; ++i) {
				raw.tracks[i].rotations.clear();
				raw.tracks[i].translations.clear();
				raw.tracks[i].scales.clear();
			}
			raw.duration = 0.0f;

			// Cache node -> joint index lazily within this GLB (-2 = unresolved, -1 = not in skeleton).
			scratch.nodeToJoint.assign(asset.nodes.size(), -2);
			std::size_t cachedTimeAccessor = SIZE_MAX;

			for (const auto& ch : ganim.channels) {
				if (!ch.nodeIndex.has_value() || ch.nodeIndex.value() >= asset.nodes.size()) continue;
				if (ch.samplerIndex >= ganim.samplers.size()) continue;
				if (stripScale && ch.path == fastgltf::AnimationPath::Scale) continue;

				const std::size_t nodeIdx = ch.nodeIndex.value();
				int jointIdx = scratch.nodeToJoint[nodeIdx];
				if (jointIdx == -2) {
					Math::ToLowerInto(asset.nodes[nodeIdx].name.c_str(), scratch.lower);
					const auto it = jointByLowerName.find(scratch.lower);
					jointIdx = (it != jointByLowerName.end()) ? it->second : -1;
					scratch.nodeToJoint[nodeIdx] = jointIdx;
				}
				if (jointIdx < 0) continue;

				const auto jIdx = static_cast<std::size_t>(jointIdx);
				if (ch.path == fastgltf::AnimationPath::Rotation && !trackPolicy.allowRot[jIdx]) continue;
				if (ch.path == fastgltf::AnimationPath::Translation && !trackPolicy.allowTrans[jIdx]) continue;

				const auto& sampler = ganim.samplers[ch.samplerIndex];
				if (sampler.inputAccessor >= asset.accessors.size() ||
					sampler.outputAccessor >= asset.accessors.size()) continue;
				const auto& timeAcc = asset.accessors[sampler.inputAccessor];
				const auto& dataAcc = asset.accessors[sampler.outputAccessor];
				if (timeAcc.count != dataAcc.count || timeAcc.count == 0) continue;

				const std::size_t keyCount = timeAcc.count;
				if (sampler.inputAccessor != cachedTimeAccessor) {
					cachedTimeAccessor = sampler.inputAccessor;
					scratch.times.resize(keyCount);
					fastgltf::copyFromAccessor<float>(asset, timeAcc, scratch.times.data());
					for (float t : scratch.times) {
						if (t > raw.duration) raw.duration = t;
					}
				}
				const float* const times = scratch.times.data();

				auto& track = raw.tracks[jIdx];
				if (ch.path == fastgltf::AnimationPath::Rotation) {
					scratch.quats.resize(keyCount);
					fastgltf::copyFromAccessor<ozz::math::Quaternion>(asset, dataAcc, scratch.quats.data());
					const std::size_t base = track.rotations.size();
					track.rotations.resize(base + keyCount);
					const auto* const src = scratch.quats.data();
					auto* const dst = track.rotations.data() + base;
					for (std::size_t k = 0; k < keyCount; ++k) {
						dst[k] = { times[k], src[k] };
					}
				} else if (ch.path == fastgltf::AnimationPath::Translation) {
					scratch.vec3s.resize(keyCount);
					fastgltf::copyFromAccessor<ozz::math::Float3>(asset, dataAcc, scratch.vec3s.data());
					const std::size_t base = track.translations.size();
					track.translations.resize(base + keyCount);
					const auto* const src = scratch.vec3s.data();
					auto* const dst = track.translations.data() + base;
					for (std::size_t k = 0; k < keyCount; ++k) {
						dst[k] = { times[k], src[k] };
					}
				} else if (ch.path == fastgltf::AnimationPath::Scale) {
					scratch.vec3s.resize(keyCount);
					fastgltf::copyFromAccessor<ozz::math::Float3>(asset, dataAcc, scratch.vec3s.data());
					const std::size_t base = track.scales.size();
					track.scales.resize(base + keyCount);
					const auto* const src = scratch.vec3s.data();
					auto* const dst = track.scales.data() + base;
					for (std::size_t k = 0; k < keyCount; ++k) {
						dst[k] = { times[k], src[k] };
					}
				}
			}

			if (raw.duration <= 0.0f) raw.duration = 1.0f / 30.0f;
			for (std::size_t i = 0; i < numJoints; ++i) {
				auto& track = raw.tracks[i];
				const auto& rest = restTransforms[i];
				if (track.rotations.empty()) track.rotations.push_back({ 0.0f, rest.rotation });
				if (track.translations.empty()) track.translations.push_back({ 0.0f, rest.translation });
				if (track.scales.empty()) track.scales.push_back({ 0.0f, rest.scale });
			}

			if (scratch.optimizer(raw, skeleton, &scratch.optRaw)) {
				return scratch.builder(scratch.optRaw);
			}
			return scratch.builder(raw);
		}
	}

	bool AppendClipArchive(std::vector<std::byte>& raw, const ClipLibrary& lib)
	{
		if (!lib.Valid()) return false;
		VectorWriteStream stream(raw, raw.size());
		ozz::io::OArchive archive(&stream);
		archive << *lib.skeleton;
		for (const auto& anim : lib.animations) {
			if (!anim) return false;
			archive << *anim;
		}
		return true;
	}

	bool LoadClipLibrary(
		const std::filesystem::path&    rootDir,
		const std::vector<std::string>& glbRelPaths,
		ClipLibrary&                    out,
		std::string&                    outError,
		const std::filesystem::path&    cachePath,
		bool*                           outCacheHit,
		bool                            stripUndrivenTracks)
	{
		out = {};
		if (outCacheHit) {
			*outCacheHit = false;
		}
		if (glbRelPaths.empty()) {
			outError = "clip list is empty";
			return false;
		}

		const std::size_t clipCount = glbRelPaths.size();

		// 0. Fast path: load pre-built ozz runtime skeleton + animations from self-invalidating `.ozzcache`.
		std::uint64_t sourceFingerprint = 0;
		bool hasFingerprint = false;
		if (!cachePath.empty()) {
			hasFingerprint = ComputeGlbFingerprint(rootDir, glbRelPaths, sourceFingerprint);
			if (hasFingerprint) {
				const std::uint8_t stripByte = stripUndrivenTracks ? 1u : 0u;
				sourceFingerprint = Fnv1a64Update(sourceFingerprint, &stripByte, sizeof(stripByte));
				if (TryLoadOzzCache(cachePath, clipCount, sourceFingerprint, out)) {
					if (outCacheHit) {
						*outCacheHit = true;
					}
					return true;
				}
			}
		}

		// 1. Load clip 0 synchronously to build the shared ozz skeleton, rest pose, and lookup map.
		std::unordered_map<std::string, int> jointByLower;
		std::vector<ozz::math::Transform> restTransforms;
		JointTrackPolicy trackPolicy{};
		out.animations.resize(clipCount);

		{
			fastgltf::Parser parser;
			std::vector<std::byte> fileBuf;
			fastgltf::Asset asset;
			if (!LoadGltfAsset(rootDir / glbRelPaths[0], parser, fileBuf, asset, outError)) {
				return false;
			}
			out.skeleton = BuildSkeleton(asset, stripUndrivenTracks);
			if (!out.skeleton) {
				outError = "failed to build ozz skeleton from " + glbRelPaths[0];
				return false;
			}
			const auto names = out.skeleton->joint_names();
			const int numJoints = out.skeleton->num_joints();
			PopulateRestPose(*out.skeleton, out.restPose, &restTransforms);
			jointByLower.reserve(static_cast<std::size_t>(numJoints) * 2u);
			for (int j = 0; j < numJoints; ++j) {
				jointByLower[Math::ToLower(names[j])] = j;
			}
			trackPolicy = BuildJointTrackPolicy(*out.skeleton, stripUndrivenTracks);

			AnimBuildScratch scratch;
			scratch.Prepare(static_cast<std::size_t>(numJoints));
			out.animations[0] = BuildAnimation(
				asset, *out.skeleton, restTransforms, jointByLower, trackPolicy, stripUndrivenTracks, scratch);
			if (!out.animations[0]) {
				outError = "failed to build ozz animation from " + glbRelPaths[0];
				return false;
			}
		}

		if (clipCount > 1) {
			// 2. Load & compile remaining GLBs in parallel (each worker owns its own parser & scratch buffers).
			const unsigned hw = std::thread::hardware_concurrency();
			const std::size_t workerCount = std::min<std::size_t>(
				clipCount - 1,
				std::max<std::size_t>(1, std::min<std::size_t>(hw > 0 ? hw : 4, 16)));

			std::atomic<std::size_t> nextIndex{ 1 };
			std::atomic_bool         failed{ false };
			std::mutex               errLock;
			std::string              firstErr;
			const std::size_t        numJoints = restTransforms.size();

			auto workerFn = [&]() {
				fastgltf::Parser       parser;
				std::vector<std::byte> fileBuf;
				fileBuf.reserve(512 * 1024);
				AnimBuildScratch       scratch;
				scratch.Prepare(numJoints);

				while (!failed.load(std::memory_order_relaxed)) {
					const std::size_t i = nextIndex.fetch_add(1, std::memory_order_relaxed);
					if (i >= clipCount) {
						break;
					}
					fastgltf::Asset asset;
					std::string localErr;
					if (!LoadGltfAsset(rootDir / glbRelPaths[i], parser, fileBuf, asset, localErr)) {
						if (!failed.exchange(true, std::memory_order_acq_rel)) {
							std::scoped_lock l{ errLock };
							firstErr = std::move(localErr);
						}
						break;
					}
					auto anim = BuildAnimation(
						asset, *out.skeleton, restTransforms, jointByLower, trackPolicy, stripUndrivenTracks, scratch);
					if (!anim) {
						if (!failed.exchange(true, std::memory_order_acq_rel)) {
							std::scoped_lock l{ errLock };
							firstErr = "failed to build ozz animation from " + glbRelPaths[i];
						}
						break;
					}
					out.animations[i] = std::move(anim);
				}
			};

			if (workerCount <= 1) {
				workerFn();
			} else {
				std::vector<std::thread> workers;
				workers.reserve(workerCount);
				for (std::size_t w = 0; w < workerCount; ++w) {
					workers.emplace_back(workerFn);
				}
				for (auto& t : workers) {
					t.join();
				}
			}

			if (failed.load(std::memory_order_acquire)) {
				out = {};
				outError = std::move(firstErr);
				return false;
			}
		}

		// 3. Best-effort atomic `.ozzcache` save so subsequent boots load in ~3-5 ms instead of re-parsing GLBs.
		if (!cachePath.empty() && hasFingerprint) {
			TrySaveOzzCache(cachePath, sourceFingerprint, out);
		}
		return true;
	}
}
