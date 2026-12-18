#pragma once

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <vector>

#ifdef _WIN32
#	ifndef WIN32_LEAN_AND_MEAN
#		define WIN32_LEAN_AND_MEAN
#	endif
#	ifndef NOMINMAX
#		define NOMINMAX
#	endif
#	include <Windows.h>
#endif

namespace OSF::Locomotion::Animation
{
	// 4-lane 64-bit word hash (~30 GB/s on x64) for fast cache payload integrity verification.
	[[nodiscard]] inline std::uint64_t FastHash64(const void* data, std::size_t len) noexcept
	{
		constexpr std::uint64_t kMul1 = 0x9E3779B185EBCA87ull;
		constexpr std::uint64_t kMul2 = 0xC2B2AE3D27D4EB4Full;
		constexpr std::uint64_t kMul3 = 0x165667B19E3779F9ull;
		constexpr std::uint64_t kMul4 = 0x85EBCA77C2B2AE63ull;

		const auto* p = static_cast<const std::uint8_t*>(data);
		std::uint64_t h0 = 0x243F6A8885A308D3ull ^ static_cast<std::uint64_t>(len);
		std::uint64_t h1 = 0x13198A2E03707344ull;
		std::uint64_t h2 = 0xA4093822299F31D0ull;
		std::uint64_t h3 = 0x082EFA98EC4E6C89ull;

		std::size_t i = 0;
		for (; i + 32u <= len; i += 32u) {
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
		for (; i + 8u <= len; i += 8u) {
			std::uint64_t w = 0;
			std::memcpy(&w, p + i, 8u);
			h = (h ^ w) * kMul1;
		}
		for (; i < len; ++i) {
			h = (h ^ static_cast<std::uint64_t>(p[i])) * kMul2;
		}
		h ^= h >> 33;
		h *= 0xFF51AFD7ED558CCDull;
		h ^= h >> 33;
		h *= 0xC4CEB9FE1A85EC53ull;
		h ^= h >> 33;
		return h;
	}

	// Zero-copy read-only file mapping (Windows MapViewOfFile; portable ifstream fallback elsewhere).
	class MappedReadOnlyFile
	{
	public:
		MappedReadOnlyFile() = default;
		~MappedReadOnlyFile() { Close(); }
		MappedReadOnlyFile(const MappedReadOnlyFile&) = delete;
		MappedReadOnlyFile& operator=(const MappedReadOnlyFile&) = delete;

		bool Open(const std::filesystem::path& path, std::size_t minBytes, std::size_t maxBytes)
		{
			Close();
#ifdef _WIN32
			m_hFile = ::CreateFileW(
				path.c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_DELETE,
				nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_SEQUENTIAL_SCAN, nullptr);
			if (m_hFile == INVALID_HANDLE_VALUE) {
				return false;
			}
			LARGE_INTEGER li{};
			if (!::GetFileSizeEx(m_hFile, &li) ||
			    li.QuadPart < static_cast<LONGLONG>(minBytes) ||
			    li.QuadPart > static_cast<LONGLONG>(maxBytes)) {
				Close();
				return false;
			}
			m_size = static_cast<std::size_t>(li.QuadPart);
			m_hMap = ::CreateFileMappingW(m_hFile, nullptr, PAGE_READONLY, 0, 0, nullptr);
			if (!m_hMap) {
				Close();
				return false;
			}
			m_view = ::MapViewOfFile(m_hMap, FILE_MAP_READ, 0, 0, 0);
			if (!m_view) {
				Close();
				return false;
			}
			m_data = static_cast<const std::byte*>(m_view);
			return true;
#else
			std::ifstream in(path, std::ios::binary | std::ios::ate);
			if (!in) return false;
			const auto szPos = in.tellg();
			if (szPos < static_cast<std::streamoff>(minBytes) ||
			    szPos > static_cast<std::streamoff>(maxBytes)) {
				return false;
			}
			m_size = static_cast<std::size_t>(szPos);
			m_fallbackBuf.resize(m_size);
			in.seekg(0);
			if (!in.read(reinterpret_cast<char*>(m_fallbackBuf.data()), static_cast<std::streamsize>(m_size))) {
				Close();
				return false;
			}
			m_data = m_fallbackBuf.data();
			return true;
#endif
		}

		void Close() noexcept
		{
#ifdef _WIN32
			if (m_view) {
				::UnmapViewOfFile(m_view);
				m_view = nullptr;
			}
			if (m_hMap) {
				::CloseHandle(m_hMap);
				m_hMap = nullptr;
			}
			if (m_hFile != INVALID_HANDLE_VALUE) {
				::CloseHandle(m_hFile);
				m_hFile = INVALID_HANDLE_VALUE;
			}
#else
			m_fallbackBuf.clear();
#endif
			m_data = nullptr;
			m_size = 0;
		}

		[[nodiscard]] const std::byte* Data() const noexcept { return m_data; }
		[[nodiscard]] std::size_t      Size() const noexcept { return m_size; }

	private:
#ifdef _WIN32
		HANDLE      m_hFile = INVALID_HANDLE_VALUE;
		HANDLE      m_hMap = nullptr;
		const void* m_view = nullptr;
#else
		std::vector<std::byte> m_fallbackBuf;
#endif
		const std::byte* m_data = nullptr;
		std::size_t      m_size = 0;
	};
}
