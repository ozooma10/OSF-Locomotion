#include "Animation/PackEquipment.h"

#include "RE/B/BSService.h"
#include "RE/T/TESDataHandler.h"

namespace OSF::Locomotion::Animation::PackEquipment
{
	namespace
	{
		using Queue = RE::BSService::TaskQueue;
		using Getter = RE::TESForm* (*)(void*, std::uint32_t, RE::Actor*, std::uint32_t);
		SampleCache cache;

		// Optional private getter, pinned to Steam 1.16.244. CommonLib's
		// required-ID lookup can terminate on an absent entry. Inspect its
		// loaded v5 table without constructing a relocation for a missing ID.
		struct AddressTable : REL::IDDB
		{
			static bool Mapped(REL::ID id, std::uint32_t rva)
			{
				const auto view = &AddressTable::get_id2offset<std::uint32_t>;
				const auto offsets = (REL::IDDB::GetSingleton()->*view)();
				return id.id() < offsets.size() && offsets[id.id()] == rva;
			}
		};

		Getter PrimaryGetter()
		{
			static const auto getter = []() -> Getter {
				const auto image = REX::FModule::GetExecutingModule();
				const auto code = image.GetSection(".text");
				constexpr auto rva = 0x1FC7000u;
				namespace ids = RE::ID::BSService::TaskQueue;
				if (REL::GetFileVersion(image.GetFileName()) != SFSE::RUNTIME_SF_1_16_244 ||
					!AddressTable::Mapped(REL::ID{ 116695 }, rva) ||
					!AddressTable::Mapped(ids::Singleton, 0x5E71728) ||
					!AddressTable::Mapped(ids::QueueTask, 0x18CA630) ||
					!AddressTable::Mapped(ids::Enabled, 0x58D585E) ||
					!AddressTable::Mapped(ids::DrainOwnerThreadID, 0x5F43DC8) ||
					!AddressTable::Mapped(RE::ID::PlayerCharacter::Singleton, 0x5F43230) ||
					image.GetBaseAddress() + rva - code.GetAddress() >= code.GetSize()) return nullptr;
				return reinterpret_cast<Getter>(image.GetBaseAddress() + rva);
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
			const auto type = types->Classify(weapon->keywords, [](const RE::BGSKeyword* keyword) {
				return keyword ? keyword->GetFormID() : 0u;
			});
			return { id, type };
		}

		bool Submit(std::uint32_t ticket, const TypeKeywords* types) noexcept
		{
			try {
				auto* queue = Queue::GetSingleton();
				if (!queue || !Queue::IsQueueEnabled()) return false;
				// This read needs ownership, not a frame boundary. AddTask may
				// run inline. Recheck ownership and the ticket in either case.
				queue->AddTask([ticket, types]() noexcept {
					Primary result;
					try {
						if (cache.Pending(ticket) && Queue::IsQueueEnabled() &&
							Queue::GetDrainOwnerThreadID() == REX::W32::GetCurrentThreadId()) result = ReadPrimary(types);
					} catch (...) {}
					cache.Publish(ticket, result.id, result.type);
				});
				return true;
			} catch (...) {
				return false;
			}
		}
	}

	// Resolve keys once at data load. No form or file pointers survive this call.
	std::uint32_t Resolve(std::string_view plugin, std::uint32_t local)
	{
		if (!Available() || !AddressTable::Mapped(RE::ID::TESDataHandler::Singleton, 0x5FD9B28)) return 0;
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
		return cache.Poll(now, [types](auto ticket) { return Submit(ticket, types); });
	}
	void Reset() noexcept { cache.Reset(); }
}
