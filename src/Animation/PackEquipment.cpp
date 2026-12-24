#include "Animation/PackEquipment.h"
#include "State/EngineBindings.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <new>
#include <string_view>

namespace OSF::Locomotion::Animation::PackEquipment
{
	namespace
	{
		using Queue = RE::BSService::TaskQueue;
		using Getter = RE::TESForm* (*)(void*, std::uint32_t, RE::Actor*, std::uint32_t);
		SampleCache g_cache;

		Getter PrimaryGetter()
		{
			// The private wrapper's calling convention is proven only on Steam .244.
			static const auto getter = []() -> Getter {
				const auto image = REX::FModule::GetExecutingModule();
				constexpr REL::ID kEquippedWeapon{ 116695 };
				if (REL::GetFileVersion(image.GetFileName()) != SFSE::RUNTIME_SF_1_16_244 ||
					!State::TaskQueueAvailable()) return nullptr;
				return reinterpret_cast<Getter>(State::OptionalBinding::Code(kEquippedWeapon));
			}();
			return getter;
		}

		Primary ReadPrimary(const TypeKeywords* types)
		{
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player || !player->parentCell || !player->currentProcess) return {};
			// OSF RE engine.animation_graphs and gameplay.remote_player_puppets.
			// The .244 GetEquippedWeapon wrapper takes actor in R8, primary
			// index in R9D and releases the temporary instance before returning.
			const auto* form = PrimaryGetter()(nullptr, 0, player, 0);
			if (!form) return { 0 };
			const auto* weapon = form->As<RE::TESObjectWEAP>();
			if (!weapon) return {};
			const auto id = weapon->GetFormID();
			if (id == 0x000001f4) return { 0 };  // Starfield.esm inherent unarmed form.
			if (!types) return { id };

			// Steam .244 RTTI: WEAP keyword component +1E0. The keyword
			// implementation at RVA 5C8ED0 walks its direct array at +20.
			static_assert(offsetof(RE::TESObjectWEAP, keywords) == 0x200);
			return { id, types->Classify(weapon->keywords, [](const RE::BGSKeyword* keyword) {
				return keyword ? keyword->GetFormID() : 0u;
			}) };
		}

		class EquipmentRead final : public RE::BSService::QueuedDelegate
		{
		public:
			EquipmentRead(std::uint32_t ticket, const TypeKeywords* types) noexcept :
				m_ticket(ticket), m_types(types) {}

			static void* operator new(std::size_t size);
			static void operator delete(void* storage) noexcept;

			void Run() noexcept override
			{
				Primary result;
				try {
					if (g_cache.Pending(m_ticket) && Queue::IsQueueEnabled() &&
						Queue::GetDrainOwnerThreadID() == REX::W32::GetCurrentThreadId()) result = ReadPrimary(m_types);
				} catch (...) {
					static std::atomic_flag reported{};
					if (!reported.test_and_set()) REX::WARN("[AnimPacks] Equipped weapon read failed");
				}
				g_cache.Publish(m_ticket, result);
			}

		private:
			std::uint32_t       m_ticket;
			const TypeKeywords* m_types;
		};

		// Normally only one read is outstanding. A timeout or world reset can retire
		// its ticket before the queue releases it. Only the final delete frees the slot.
		alignas(EquipmentRead) std::byte g_readStorage[sizeof(EquipmentRead)];
		std::atomic_flag g_readInUse{};

		void* EquipmentRead::operator new(std::size_t size)
		{
			if (!g_readInUse.test_and_set(std::memory_order_acquire)) return g_readStorage;
			return ::operator new(size);
		}

		void EquipmentRead::operator delete(void* storage) noexcept
		{
			if (storage == g_readStorage) g_readInUse.clear(std::memory_order_release);
			else ::operator delete(storage);
		}

		bool Submit(std::uint32_t ticket, const TypeKeywords* types) noexcept
		{
			try {
				auto* queue = Queue::GetSingleton();
				if (!queue || !Queue::IsQueueEnabled()) return false;
				// This read needs ownership, not a frame boundary. AddTask may
				// run inline. Recheck ownership and the ticket in either case.
				queue->AddTask(new EquipmentRead(ticket, types));
				return true;
			} catch (...) {
				static std::atomic_flag reported{};
				if (!reported.test_and_set()) REX::WARN("[AnimPacks] Could not queue the equipped weapon read");
				return false;
			}
		}
	}

	// Resolve keys once at data load. No form or file pointers survive this call.
	std::uint32_t Resolve(std::string_view plugin, std::uint32_t local)
	{
		if (!Available() || !State::OptionalBinding::Rva(RE::ID::TESDataHandler::Singleton)) return 0;
		const auto* handler = RE::TESDataHandler::GetSingleton();
		if (!handler) return 0;
		const auto& files = handler->compiledFileCollection;
		for (const auto* tier : { &files.files, &files.mediumFiles, &files.smallFiles }) {
			for (const auto* file : *tier) {
				if (file && Math::ToLower(file->fileName) == plugin) {
					return FormID(file->compileIndex, file->fileIndex.mediumIndex, file->fileIndex.smallIndex, local);
				}
			}
		}
		return 0;
	}

	bool Available() { return PrimaryGetter() != nullptr; }
	Primary Sample(double now, const TypeKeywords* types)
	{
		if (!Available()) return {};
		return g_cache.Poll(now, [types](auto ticket) { return Submit(ticket, types); });
	}
	void Reset() noexcept { g_cache.Reset(); }
}
