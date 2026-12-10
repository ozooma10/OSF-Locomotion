#include "Animation/ClipLoader.h"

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

#ifdef _WIN32
#	ifndef WIN32_LEAN_AND_MEAN
#		define WIN32_LEAN_AND_MEAN
#	endif
#	ifndef NOMINMAX
#		define NOMINMAX
#	endif
#	include <Windows.h>
#endif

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
		inline constexpr std::uint32_t kOzzCacheVersion = 5u;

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

		[[nodiscard]] std::uint64_t Fnv1a64Update(std::uint64_t a_h, const void* a_data, std::size_t a_len) noexcept
		{
			constexpr std::uint64_t kPrime = 1099511628211ull;
			const auto* p = static_cast<const std::uint8_t*>(a_data);
			for (std::size_t i = 0; i < a_len; ++i) {
				a_h ^= static_cast<std::uint64_t>(p[i]);
				a_h *= kPrime;
			}
			return a_h;
		}

		// 4-lane 64-bit word hash (~30 GB/s on x64) for fast cache payload integrity verification.
		[[nodiscard]] std::uint64_t FastHash64(const void* a_data, std::size_t a_len) noexcept
		{
			constexpr std::uint64_t kMul1 = 0x9E3779B185EBCA87ull;
			constexpr std::uint64_t kMul2 = 0xC2B2AE3D27D4EB4Full;
			constexpr std::uint64_t kMul3 = 0x165667B19E3779F9ull;
			constexpr std::uint64_t kMul4 = 0x85EBCA77C2B2AE63ull;

			const auto* p = static_cast<const std::uint8_t*>(a_data);
			std::uint64_t h0 = 0x243F6A8885A308D3ull ^ static_cast<std::uint64_t>(a_len);
			std::uint64_t h1 = 0x13198A2E03707344ull;
			std::uint64_t h2 = 0xA4093822299F31D0ull;
			std::uint64_t h3 = 0x082EFA98EC4E6C89ull;

			std::size_t i = 0;
			for (; i + 32u <= a_len; i += 32u) {
				std::uint64_t w0 = 0, w1 = 0, w2 = 0, w3 = 0;
				std::memcpy(&w0, p + i, 8u);
				std::memcpy(&w1, p + i + 8u, 8u);
				std::memcpy(&w2, p + i + 16u, 8u);
				std::memcpy(&w3, p + i + 24u, 8u);
				h0 = (h0 ^ w0) * kMul1;
				h1 = (h1 ^ w1) * kMul2;
				h2 = (h2 ^ w2) * kMul3;
				h3 = (h3 ^ w3) * kMul4;
			}
			std::uint64_t h = (h0 ^ (h0 >> 33)) ^
			                  ((h1 ^ (h1 >> 31)) * kMul2) ^
			                  ((h2 ^ (h2 >> 29)) * kMul3) ^
			                  ((h3 ^ (h3 >> 27)) * kMul4);
			for (; i + 8u <= a_len; i += 8u) {
				std::uint64_t w = 0;
				std::memcpy(&w, p + i, 8u);
				h = (h ^ w) * kMul1;
			}
			for (; i < a_len; ++i) {
				h = (h ^ static_cast<std::uint64_t>(p[i])) * kMul2;
			}
			h ^= h >> 33;
			h *= 0xFF51AFD7ED558CCDull;
			h ^= h >> 33;
			h *= 0xC4CEB9FE1A85EC53ull;
			h ^= h >> 33;
			return h;
		}

		struct FileSizeAndMtime
		{
			std::uint64_t size = 0;
			std::uint64_t mtime = 0;
		};

		[[nodiscard]] bool StatFileSizeAndMtime(
			const std::filesystem::path& a_path,
			FileSizeAndMtime&            a_out) noexcept
		{
#ifdef _WIN32
			WIN32_FILE_ATTRIBUTE_DATA fad{};
			if (!::GetFileAttributesExW(a_path.c_str(), GetFileExInfoStandard, &fad)) {
				return false;
			}
			if ((fad.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) != 0u) {
				return false;
			}
			a_out.size = (static_cast<std::uint64_t>(fad.nFileSizeHigh) << 32u) |
			             static_cast<std::uint64_t>(fad.nFileSizeLow);
			a_out.mtime = (static_cast<std::uint64_t>(fad.ftLastWriteTime.dwHighDateTime) << 32u) |
			              static_cast<std::uint64_t>(fad.ftLastWriteTime.dwLowDateTime);
			return true;
#else
			std::error_code ec;
			const auto sz = std::filesystem::file_size(a_path, ec);
			if (ec) return false;
			const auto mt = std::filesystem::last_write_time(a_path, ec);
			if (ec) return false;
			a_out.size = static_cast<std::uint64_t>(sz);
			a_out.mtime = static_cast<std::uint64_t>(mt.time_since_epoch().count());
			return true;
#endif
		}

		[[nodiscard]] bool ComputeGlbFingerprint(
			const std::filesystem::path&    a_rootDir,
			const std::vector<std::string>& a_glbRelPaths,
			std::uint64_t&                  a_outFingerprint)
		{
			std::uint64_t h = 14695981039346656037ull;
			const std::uint32_t ver = kOzzCacheVersion;
			const std::uint32_t cnt = static_cast<std::uint32_t>(a_glbRelPaths.size());
			h = Fnv1a64Update(h, &ver, sizeof(ver));
			h = Fnv1a64Update(h, &cnt, sizeof(cnt));

#ifdef _WIN32
			// Single directory scan per unique parent folder (~0.3 ms for 296 files instead of 296 stat syscalls).
			using DirStatMap = std::unordered_map<std::string, FileSizeAndMtime>;
			std::unordered_map<std::string, DirStatMap> dirCache;
			std::string lowerName;
			lowerName.reserve(96);

			auto scanDirectory = [&](const std::string& a_dirKey) -> const DirStatMap& {
				auto it = dirCache.find(a_dirKey);
				if (it != dirCache.end()) {
					return it->second;
				}
				DirStatMap& map = dirCache[a_dirKey];
				map.reserve(512);
				std::filesystem::path pattern = a_dirKey.empty() ? a_rootDir : (a_rootDir / a_dirKey);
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
			for (const auto& rel : a_glbRelPaths) {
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
					fallbackPath = a_rootDir;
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
			for (const auto& rel : a_glbRelPaths) {
				fullPath = a_rootDir;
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
			a_outFingerprint = h;
			return true;
		}

		// Zero-copy read-only file mapping (Windows MapViewOfFile; portable ifstream fallback elsewhere).
		class MappedReadOnlyFile
		{
		public:
			MappedReadOnlyFile() = default;
			~MappedReadOnlyFile() { Close(); }
			MappedReadOnlyFile(const MappedReadOnlyFile&) = delete;
			MappedReadOnlyFile& operator=(const MappedReadOnlyFile&) = delete;

			bool Open(const std::filesystem::path& a_path, std::size_t a_minBytes, std::size_t a_maxBytes)
			{
				Close();
#ifdef _WIN32
				_hFile = ::CreateFileW(
					a_path.c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_DELETE,
					nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_SEQUENTIAL_SCAN, nullptr);
				if (_hFile == INVALID_HANDLE_VALUE) {
					return false;
				}
				LARGE_INTEGER li{};
				if (!::GetFileSizeEx(_hFile, &li) ||
				    li.QuadPart < static_cast<LONGLONG>(a_minBytes) ||
				    li.QuadPart > static_cast<LONGLONG>(a_maxBytes)) {
					Close();
					return false;
				}
				_size = static_cast<std::size_t>(li.QuadPart);
				_hMap = ::CreateFileMappingW(_hFile, nullptr, PAGE_READONLY, 0, 0, nullptr);
				if (!_hMap) {
					Close();
					return false;
				}
				_view = ::MapViewOfFile(_hMap, FILE_MAP_READ, 0, 0, 0);
				if (!_view) {
					Close();
					return false;
				}
				_data = static_cast<const std::byte*>(_view);
				return true;
#else
				std::ifstream in(a_path, std::ios::binary | std::ios::ate);
				if (!in) return false;
				const auto szPos = in.tellg();
				if (szPos < static_cast<std::streamoff>(a_minBytes) ||
				    szPos > static_cast<std::streamoff>(a_maxBytes)) {
					return false;
				}
				_size = static_cast<std::size_t>(szPos);
				_fallbackBuf.resize(_size);
				in.seekg(0);
				if (!in.read(reinterpret_cast<char*>(_fallbackBuf.data()), static_cast<std::streamsize>(_size))) {
					Close();
					return false;
				}
				_data = _fallbackBuf.data();
				return true;
#endif
			}

			void Close() noexcept
			{
#ifdef _WIN32
				if (_view) {
					::UnmapViewOfFile(_view);
					_view = nullptr;
				}
				if (_hMap) {
					::CloseHandle(_hMap);
					_hMap = nullptr;
				}
				if (_hFile != INVALID_HANDLE_VALUE) {
					::CloseHandle(_hFile);
					_hFile = INVALID_HANDLE_VALUE;
				}
#else
				_fallbackBuf.clear();
#endif
				_data = nullptr;
				_size = 0;
			}

			[[nodiscard]] const std::byte* Data() const noexcept { return _data; }
			[[nodiscard]] std::size_t      Size() const noexcept { return _size; }

		private:
#ifdef _WIN32
			HANDLE      _hFile = INVALID_HANDLE_VALUE;
			HANDLE      _hMap = nullptr;
			const void* _view = nullptr;
#else
			std::vector<std::byte> _fallbackBuf;
#endif
			const std::byte* _data = nullptr;
			std::size_t      _size = 0;
		};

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

		// Contiguous write-only ozz::io::Stream appending into a std::vector<std::byte> starting after header.
		class VectorWriteStream final : public ozz::io::Stream
		{
		public:
			VectorWriteStream(std::vector<std::byte>& a_buf, std::size_t a_baseOffset) noexcept :
				_buf(a_buf),
				_base(a_baseOffset)
			{}

			bool opened() const override { return true; }

			std::size_t Read(void*, std::size_t) override { return 0; }

			std::size_t Write(const void* a_buffer, std::size_t a_size) override
			{
				if (!a_buffer || a_size == 0) {
					return 0;
				}
				const std::size_t absEnd = _base + _pos + a_size;
				if (absEnd > _buf.size()) {
					_buf.resize(absEnd);
				}
				std::memcpy(_buf.data() + _base + _pos, a_buffer, a_size);
				_pos += a_size;
				return a_size;
			}

			int Seek(int a_offset, Origin a_origin) override
			{
				const std::size_t curSize = (_buf.size() > _base) ? (_buf.size() - _base) : 0u;
				std::int64_t next = 0;
				if (a_origin == kSet) {
					next = static_cast<std::int64_t>(a_offset);
				} else if (a_origin == kCurrent) {
					next = static_cast<std::int64_t>(_pos) + static_cast<std::int64_t>(a_offset);
				} else if (a_origin == kEnd) {
					next = static_cast<std::int64_t>(curSize) + static_cast<std::int64_t>(a_offset);
				} else {
					return -1;
				}
				if (next < 0 || next > static_cast<std::int64_t>(INT_MAX)) {
					return -1;
				}
				_pos = static_cast<std::size_t>(next);
				return 0;
			}

			int Tell() const override { return static_cast<int>(_pos); }
			std::size_t Size() const override { return (_buf.size() > _base) ? (_buf.size() - _base) : 0u; }

		private:
			std::vector<std::byte>& _buf;
			std::size_t             _base = 0;
			std::size_t             _pos = 0;
		};

		void PopulateRestPose(
			const ozz::animation::Skeleton&     a_skeleton,
			std::vector<JointTrs>&              a_outRestPose,
			std::vector<ozz::math::Transform>*  a_outTransforms = nullptr)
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

		[[nodiscard]] bool TryLoadOzzCache(
			const std::filesystem::path& a_cachePath,
			std::size_t                  a_expectedClipCount,
			std::uint64_t                a_expectedFingerprint,
			ClipLibrary&                 a_out)
		{
			MappedReadOnlyFile mapped;
			if (!mapped.Open(a_cachePath, sizeof(OzzCacheHeader), 256u * 1024u * 1024u)) {
				return false;
			}
			const std::size_t totalBytes = mapped.Size();
			const std::byte* const basePtr = mapped.Data();

			OzzCacheHeader hdr{};
			std::memcpy(&hdr, basePtr, sizeof(hdr));
			if (std::memcmp(hdr.magic, kOzzCacheMagic, 4) != 0 ||
			    hdr.version != kOzzCacheVersion ||
			    hdr.clipCount != static_cast<std::uint32_t>(a_expectedClipCount) ||
			    hdr.sourceFingerprint != a_expectedFingerprint) {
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

			SpanReadStream stream(payloadPtr, payloadBytes);
			ozz::io::IArchive archive(&stream);

			if (!archive.TestTag<ozz::animation::Skeleton>()) {
				return false;
			}
			auto skel = ozz::make_unique<ozz::animation::Skeleton>();
			archive >> *skel;
			const int numJoints = skel->num_joints();
			if (numJoints <= 0) {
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
				if (anim->num_tracks() != numJoints) {
					return false;
				}
				anims.push_back(std::move(anim));
			}

			if (static_cast<std::size_t>(stream.Tell()) != payloadBytes) {
				return false;
			}

			a_out.skeleton = std::move(skel);
			a_out.animations = std::move(anims);
			PopulateRestPose(*a_out.skeleton, a_out.restPose);
			return true;
		}

		void TrySaveOzzCache(
			const std::filesystem::path& a_cachePath,
			std::uint64_t                a_sourceFingerprint,
			const ClipLibrary&           a_lib)
		{
			if (!a_lib.Valid()) {
				return;
			}
			std::vector<std::byte> raw;
			raw.reserve(sizeof(OzzCacheHeader) + a_lib.animations.size() * 160u * 1024u + 16384u);
			raw.resize(sizeof(OzzCacheHeader));

			{
				VectorWriteStream stream(raw, sizeof(OzzCacheHeader));
				ozz::io::OArchive archive(&stream);
				archive << *a_lib.skeleton;
				for (const auto& anim : a_lib.animations) {
					if (!anim) {
						return;
					}
					archive << *anim;
				}
			}

			const std::size_t payloadBytes = raw.size() - sizeof(OzzCacheHeader);
			if (payloadBytes == 0 || payloadBytes > static_cast<std::size_t>(INT_MAX)) {
				return;
			}

			OzzCacheHeader hdr{};
			std::memcpy(hdr.magic, kOzzCacheMagic, 4);
			hdr.version = kOzzCacheVersion;
			hdr.clipCount = static_cast<std::uint32_t>(a_lib.animations.size());
			hdr.sourceFingerprint = a_sourceFingerprint;
			hdr.payloadHash = FastHash64(raw.data() + sizeof(OzzCacheHeader), payloadBytes);
			std::memcpy(raw.data(), &hdr, sizeof(hdr));

			if (const auto parent = a_cachePath.parent_path(); !parent.empty()) {
				std::error_code dirEc;
				std::filesystem::create_directories(parent, dirEc);
			}

			auto tmpPath = a_cachePath;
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
			std::filesystem::rename(tmpPath, a_cachePath, renEc);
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

			void Prepare(std::size_t a_numJoints)
			{
				lower.reserve(64);
				times.reserve(512);
				quats.reserve(512);
				vec3s.reserve(512);
				raw.tracks.resize(a_numJoints);
				// Quality-first 1.0 mm hierarchical end-effector tolerance (ozz default) + 0.5 s IFrames:
				// visually identical to 0.5 mm while cutting clip working-set and keeping random clip-switch seeks fast.
				optimizer.setting = ozz::animation::offline::AnimationOptimizer::Setting(1e-3f, 1e-1f);
				builder.iframe_interval = 0.5f;
			}
		};

		bool LoadGltfAsset(
			const std::filesystem::path& a_path,
			fastgltf::Parser&            a_parser,
			std::vector<std::byte>&      a_fileBuf,
			fastgltf::Asset&             a_out,
			std::string&                 a_err)
		{
			std::ifstream f(a_path, std::ios::binary | std::ios::ate);
			if (!f) {
				a_err = "failed to open " + a_path.string();
				return false;
			}
			const auto sz = f.tellg();
			if (sz <= 0 || sz > 64 * 1024 * 1024) {
				a_err = "invalid file size for " + a_path.string();
				return false;
			}
			a_fileBuf.resize(static_cast<std::size_t>(sz));
			f.seekg(0);
			if (!f.read(reinterpret_cast<char*>(a_fileBuf.data()), sz)) {
				a_err = "failed to read " + a_path.string();
				return false;
			}
			auto buf = fastgltf::GltfDataBuffer::FromBytes(a_fileBuf.data(), a_fileBuf.size());
			if (buf.error() != fastgltf::Error::None) {
				a_err = "fastgltf buffer error";
				return false;
			}
			const auto opts = fastgltf::Options::LoadExternalBuffers | fastgltf::Options::DecomposeNodeMatrices;
			const auto cats = fastgltf::Category::Animations | fastgltf::Category::Nodes |
			                  fastgltf::Category::Buffers | fastgltf::Category::BufferViews | fastgltf::Category::Accessors;
			auto parsed = a_parser.loadGltf(buf.get(), a_path.parent_path(), opts, cats);
			if (parsed.error() != fastgltf::Error::None) {
				a_err = "fastgltf parse error in " + a_path.filename().string();
				return false;
			}
			a_out = std::move(parsed.get());
			return true;
		}

		ozz::math::Transform NodeTrs(const fastgltf::Node& a_node)
		{
			ozz::math::Transform t = ozz::math::Transform::identity();
			if (std::holds_alternative<fastgltf::TRS>(a_node.transform)) {
				const auto& trs = std::get<fastgltf::TRS>(a_node.transform);
				t.translation = { trs.translation[0], trs.translation[1], trs.translation[2] };
				t.rotation = { trs.rotation[0], trs.rotation[1], trs.rotation[2], trs.rotation[3] };
				t.scale = { trs.scale[0], trs.scale[1], trs.scale[2] };
			}
			return t;
		}

		[[nodiscard]] bool IsInDrivenBoneAllowlist(std::string_view a_lowerName) noexcept
		{
			for (const auto& name : kDrivenLocomotionBones) {
				if (a_lowerName == name) return true;
			}
			return false;
		}

		bool PruneUndrivenJointSubtree(ozz::animation::offline::RawSkeleton::Joint& a_joint)
		{
			bool keep = IsInDrivenBoneAllowlist(Math::ToLower(a_joint.name));
			auto& ch = a_joint.children;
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
			const fastgltf::Asset& a_asset,
			bool                   a_pruneUndrivenJoints)
		{
			const auto& nodes = a_asset.nodes;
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
			if (a_pruneUndrivenJoints && !raw.roots.empty()) {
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
			const ozz::animation::Skeleton& a_skeleton,
			bool                            a_stripUndrivenTracks)
		{
			const int numJoints = a_skeleton.num_joints();
			const auto names = a_skeleton.joint_names();
			JointTrackPolicy pol{};
			pol.allowRot.assign(static_cast<std::size_t>(numJoints), 1u);
			pol.allowTrans.assign(static_cast<std::size_t>(numJoints), 1u);
			if (!a_stripUndrivenTracks) {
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
			const fastgltf::Asset&                         a_asset,
			const ozz::animation::Skeleton&                a_skeleton,
			const std::vector<ozz::math::Transform>&       a_restTransforms,
			const std::unordered_map<std::string, int>&    a_jointByLowerName,
			const JointTrackPolicy&                        a_trackPolicy,
			bool                                           a_stripScale,
			AnimBuildScratch&                              a_scratch)
		{
			if (a_asset.animations.empty()) return nullptr;
			const auto& ganim = a_asset.animations[0];

			const std::size_t numJoints = a_restTransforms.size();
			auto& raw = a_scratch.raw;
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
			a_scratch.nodeToJoint.assign(a_asset.nodes.size(), -2);
			std::size_t cachedTimeAccessor = SIZE_MAX;

			for (const auto& ch : ganim.channels) {
				if (!ch.nodeIndex.has_value() || ch.nodeIndex.value() >= a_asset.nodes.size()) continue;
				if (ch.samplerIndex >= ganim.samplers.size()) continue;
				if (a_stripScale && ch.path == fastgltf::AnimationPath::Scale) continue;

				const std::size_t nodeIdx = ch.nodeIndex.value();
				int jointIdx = a_scratch.nodeToJoint[nodeIdx];
				if (jointIdx == -2) {
					Math::ToLowerInto(a_asset.nodes[nodeIdx].name.c_str(), a_scratch.lower);
					const auto it = a_jointByLowerName.find(a_scratch.lower);
					jointIdx = (it != a_jointByLowerName.end()) ? it->second : -1;
					a_scratch.nodeToJoint[nodeIdx] = jointIdx;
				}
				if (jointIdx < 0) continue;

				const auto jIdx = static_cast<std::size_t>(jointIdx);
				if (ch.path == fastgltf::AnimationPath::Rotation && !a_trackPolicy.allowRot[jIdx]) continue;
				if (ch.path == fastgltf::AnimationPath::Translation && !a_trackPolicy.allowTrans[jIdx]) continue;

				const auto& sampler = ganim.samplers[ch.samplerIndex];
				if (sampler.inputAccessor >= a_asset.accessors.size() ||
					sampler.outputAccessor >= a_asset.accessors.size()) continue;
				const auto& timeAcc = a_asset.accessors[sampler.inputAccessor];
				const auto& dataAcc = a_asset.accessors[sampler.outputAccessor];
				if (timeAcc.count != dataAcc.count || timeAcc.count == 0) continue;

				const std::size_t keyCount = timeAcc.count;
				if (sampler.inputAccessor != cachedTimeAccessor) {
					cachedTimeAccessor = sampler.inputAccessor;
					a_scratch.times.resize(keyCount);
					fastgltf::copyFromAccessor<float>(a_asset, timeAcc, a_scratch.times.data());
					for (float t : a_scratch.times) {
						if (t > raw.duration) raw.duration = t;
					}
				}
				const float* const times = a_scratch.times.data();

				auto& track = raw.tracks[jIdx];
				if (ch.path == fastgltf::AnimationPath::Rotation) {
					a_scratch.quats.resize(keyCount);
					fastgltf::copyFromAccessor<ozz::math::Quaternion>(a_asset, dataAcc, a_scratch.quats.data());
					const std::size_t base = track.rotations.size();
					track.rotations.resize(base + keyCount);
					const auto* const src = a_scratch.quats.data();
					auto* const dst = track.rotations.data() + base;
					for (std::size_t k = 0; k < keyCount; ++k) {
						dst[k] = { times[k], src[k] };
					}
				} else if (ch.path == fastgltf::AnimationPath::Translation) {
					a_scratch.vec3s.resize(keyCount);
					fastgltf::copyFromAccessor<ozz::math::Float3>(a_asset, dataAcc, a_scratch.vec3s.data());
					const std::size_t base = track.translations.size();
					track.translations.resize(base + keyCount);
					const auto* const src = a_scratch.vec3s.data();
					auto* const dst = track.translations.data() + base;
					for (std::size_t k = 0; k < keyCount; ++k) {
						dst[k] = { times[k], src[k] };
					}
				} else if (ch.path == fastgltf::AnimationPath::Scale) {
					a_scratch.vec3s.resize(keyCount);
					fastgltf::copyFromAccessor<ozz::math::Float3>(a_asset, dataAcc, a_scratch.vec3s.data());
					const std::size_t base = track.scales.size();
					track.scales.resize(base + keyCount);
					const auto* const src = a_scratch.vec3s.data();
					auto* const dst = track.scales.data() + base;
					for (std::size_t k = 0; k < keyCount; ++k) {
						dst[k] = { times[k], src[k] };
					}
				}
			}

			if (raw.duration <= 0.0f) raw.duration = 1.0f / 30.0f;
			for (std::size_t i = 0; i < numJoints; ++i) {
				auto& track = raw.tracks[i];
				const auto& rest = a_restTransforms[i];
				if (track.rotations.empty()) track.rotations.push_back({ 0.0f, rest.rotation });
				if (track.translations.empty()) track.translations.push_back({ 0.0f, rest.translation });
				if (track.scales.empty()) track.scales.push_back({ 0.0f, rest.scale });
			}

			if (a_scratch.optimizer(raw, a_skeleton, &a_scratch.optRaw)) {
				return a_scratch.builder(a_scratch.optRaw);
			}
			return a_scratch.builder(raw);
		}
	}

	bool LoadClipLibrary(
		const std::filesystem::path&    a_rootDir,
		const std::vector<std::string>& a_glbRelPaths,
		ClipLibrary&                    a_out,
		std::string&                    a_outError,
		const std::filesystem::path&    a_cachePath,
		bool*                           a_outCacheHit,
		bool                            a_stripUndrivenTracks)
	{
		a_out = {};
		if (a_outCacheHit) {
			*a_outCacheHit = false;
		}
		if (a_glbRelPaths.empty()) {
			a_outError = "clip list is empty";
			return false;
		}

		const std::size_t clipCount = a_glbRelPaths.size();

		// 0. Fast path: load pre-built ozz runtime skeleton + animations from self-invalidating `.ozzcache`.
		std::uint64_t sourceFingerprint = 0;
		bool hasFingerprint = false;
		if (!a_cachePath.empty()) {
			hasFingerprint = ComputeGlbFingerprint(a_rootDir, a_glbRelPaths, sourceFingerprint);
			if (hasFingerprint) {
				const std::uint8_t stripByte = a_stripUndrivenTracks ? 1u : 0u;
				sourceFingerprint = Fnv1a64Update(sourceFingerprint, &stripByte, sizeof(stripByte));
				if (TryLoadOzzCache(a_cachePath, clipCount, sourceFingerprint, a_out)) {
					if (a_outCacheHit) {
						*a_outCacheHit = true;
					}
					return true;
				}
			}
		}

		// 1. Load clip 0 synchronously to build the shared ozz skeleton, rest pose, and lookup map.
		std::unordered_map<std::string, int> jointByLower;
		std::vector<ozz::math::Transform> restTransforms;
		JointTrackPolicy trackPolicy{};
		a_out.animations.resize(clipCount);

		{
			fastgltf::Parser parser;
			std::vector<std::byte> fileBuf;
			fastgltf::Asset asset;
			if (!LoadGltfAsset(a_rootDir / a_glbRelPaths[0], parser, fileBuf, asset, a_outError)) {
				return false;
			}
			a_out.skeleton = BuildSkeleton(asset, a_stripUndrivenTracks);
			if (!a_out.skeleton) {
				a_outError = "failed to build ozz skeleton from " + a_glbRelPaths[0];
				return false;
			}
			const auto names = a_out.skeleton->joint_names();
			const int numJoints = a_out.skeleton->num_joints();
			PopulateRestPose(*a_out.skeleton, a_out.restPose, &restTransforms);
			jointByLower.reserve(static_cast<std::size_t>(numJoints) * 2u);
			for (int j = 0; j < numJoints; ++j) {
				jointByLower[Math::ToLower(names[j])] = j;
			}
			trackPolicy = BuildJointTrackPolicy(*a_out.skeleton, a_stripUndrivenTracks);

			AnimBuildScratch scratch;
			scratch.Prepare(static_cast<std::size_t>(numJoints));
			a_out.animations[0] = BuildAnimation(
				asset, *a_out.skeleton, restTransforms, jointByLower, trackPolicy, a_stripUndrivenTracks, scratch);
			if (!a_out.animations[0]) {
				a_outError = "failed to build ozz animation from " + a_glbRelPaths[0];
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
					if (!LoadGltfAsset(a_rootDir / a_glbRelPaths[i], parser, fileBuf, asset, localErr)) {
						if (!failed.exchange(true, std::memory_order_acq_rel)) {
							std::scoped_lock l{ errLock };
							firstErr = std::move(localErr);
						}
						break;
					}
					auto anim = BuildAnimation(
						asset, *a_out.skeleton, restTransforms, jointByLower, trackPolicy, a_stripUndrivenTracks, scratch);
					if (!anim) {
						if (!failed.exchange(true, std::memory_order_acq_rel)) {
							std::scoped_lock l{ errLock };
							firstErr = "failed to build ozz animation from " + a_glbRelPaths[i];
						}
						break;
					}
					a_out.animations[i] = std::move(anim);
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
				a_out = {};
				a_outError = std::move(firstErr);
				return false;
			}
		}

		// 3. Best-effort atomic `.ozzcache` save so subsequent boots load in ~3-5 ms instead of re-parsing GLBs.
		if (!a_cachePath.empty() && hasFingerprint) {
			TrySaveOzzCache(a_cachePath, sourceFingerprint, a_out);
		}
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
