#include "API/ComposeConnection.h"

#include <cstdio>
#include <string>

using namespace OSF;
using Locomotion::ComposeConnection;
using Locomotion::ComposeMode;

namespace
{
	int failures{};
#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); ++failures; } } while (0)

	// A distinct owner catches accidental registrations in the fallback DLL.
	Compose::DriverSlot hostSlot;
	Compose::Registry hostRegistry;
	const API::ComposeAPIv1 hostAPI{
		sizeof(API::ComposeAPIv1), API::kComposeVersion,
		[](API::PreComposeCallbackV1 pre, API::PostComposeCallbackV1 post, void* ctx, std::int32_t priority) {
			return hostRegistry.Register(pre, post, ctx, priority);
		},
		[](std::uint64_t token) { return hostRegistry.Unregister(token); }
	};

	struct Buffer { float* data; };
	struct Rig { Buffer* local; Buffer* world; std::uint16_t* parents; };
	struct Model { Rig* rig; std::uint16_t rigBoneCount; };

	void Drive(const Compose::Update* update)
	{
		auto& order = *static_cast<std::string*>(update->data);
		order += 'L';
		const Compose::FinalLayer layer{ &order, [](void* state) {
			*static_cast<std::string*>(state) += 'F';
		}, &order, [](void* ctx) {
			*static_cast<std::string*>(ctx) += 'I';
		}, &order };
		CHECK(update->compose(update->context, &layer) == 17);
		order += 'T';
	}

	void CheckPath(const ComposeConnection& connection, bool shared)
	{
		const auto* api = connection.Request(API::kComposeVersion);
		CHECK(api != nullptr && !connection.Request(0x00020000));
		if (!api) return;
		CHECK(api == (shared ? &hostAPI : Compose::LocalAPI(API::kComposeVersion)));
		std::string order;
		auto token = api->Register([](const API::PreComposeV1* view, void* state) {
			*static_cast<std::string*>(state) += 'P';
			view->locals[12] += 1.0f;
		}, [](const API::PostComposeV1* view, void* state) {
			*static_cast<std::string*>(state) += 'A';
			CHECK(view->world && view->world[12] == 6.0f);
		}, &order, 0);
		CHECK(token != 0);
		CHECK(Compose::LocalRegistry().Listening() == !shared);
		CHECK(hostRegistry.Listening() == shared);

		float locals[16]{}, world[16]{};
		Buffer local{ locals }, composed{ world };
		Rig rig{ &local, &composed, nullptr };
		Model model{ &rig, 1 };
		for (int replay = 0; replay < 2; ++replay) {
			order.clear();
			auto& registry = shared ? hostRegistry : Compose::LocalRegistry();
			const auto result = Compose::Run(shared ? hostSlot.Get() : &Drive, &model, nullptr, &order, nullptr,
				[&](const Compose::FinalLayer* layer) {
					if (shared) order += 'S';
					locals[12] = 5;
					const auto ret = registry.Compose(&model, nullptr, nullptr, layer, [&] {
						order += 'N';
						world[12] = locals[12];
						return 17ULL;
					});
					if (shared) order += 'C';
					return ret;
				});
			CHECK(result == 17);
			CHECK(order == (shared ? "LSFPINACT" : "LFPINAT"));
		}
		CHECK(api->Unregister(token));
		CHECK(!hostRegistry.Listening() && !Compose::LocalRegistry().Listening());
	}
}

int main()
{
	int installs = 0;
	auto install = [&] { ++installs; return true; };
	ComposeConnection shared, standalone, refused, legacy, failed, incompatible;
	CHECK(!shared.Request(API::kComposeVersion));
	CHECK(shared.Connect(true, [](Compose::Driver driver) {
		return hostSlot.AttachOnce(driver) ? &hostAPI : nullptr;
	}, &Drive, install) == ComposeMode::Shared);
	CHECK(installs == 0);
	CheckPath(shared, true);
	CHECK(refused.Connect(true, [](Compose::Driver) -> const API::ComposeAPIv1* {
		return nullptr;
	}, &Drive, install) == ComposeMode::Unavailable);
	CHECK(incompatible.Connect(true, [](Compose::Driver) {
		static const API::ComposeAPIv1 wrongVersion{ sizeof(API::ComposeAPIv1), 42, nullptr, nullptr };
		return &wrongVersion;
	}, &Drive, install) == ComposeMode::Unavailable);
	CHECK(installs == 0 && !refused.Request(API::kComposeVersion) && !incompatible.Request(API::kComposeVersion));
	CHECK(standalone.Connect(false, nullptr, &Drive, install) == ComposeMode::Standalone);
	CHECK(installs == 1);
	CheckPath(standalone, false);
	CHECK(legacy.Connect(true, nullptr, &Drive, install) == ComposeMode::LegacyChain);
	CHECK(installs == 2 && !legacy.Request(API::kComposeVersion));
	CHECK(failed.Connect(false, nullptr, &Drive, [] { return false; }) == ComposeMode::Unavailable);
	CHECK(!failed.Request(API::kComposeVersion));
	return failures;
}
