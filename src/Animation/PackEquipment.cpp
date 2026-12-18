#include "Animation/PackEquipment.h"
#include "State/EngineBindings.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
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
					State::OptionalBinding::Rva(kEquippedWeapon) != 0x1FC7000 ||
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
						if (g_cache.Pending(ticket) && Queue::IsQueueEnabled() &&
							Queue::GetDrainOwnerThreadID() == REX::W32::GetCurrentThreadId()) result = ReadPrimary(types);
					} catch (...) {
						static std::atomic_flag reported{};
						if (!reported.test_and_set()) REX::WARN("[AnimPacks] Equipped weapon read failed");
					}
					g_cache.Publish(ticket, result.id, result.type);
				});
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
