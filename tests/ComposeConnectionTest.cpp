#include "API/ComposeCallbacks.h"
#include "API/ComposeRelay.h"

#include <cstdio>
#include <string>
#include <string_view>

using namespace OSF;

namespace RE
{
	struct Buffer { float* data; };
	struct Rig { Buffer* local; Buffer* world; std::uint16_t* parents; };
	class BGSModelNode
	{
	public:
		Rig* rig;
		std::uint16_t rigBoneCount;
	};
}

namespace
{
	int failures{};
#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); ++failures; } } while (0)

	struct Owner
	{
		Compose::Callbacks callbacks;
		std::string order;
		bool animation;
		std::uint64_t composeId{};
	};

	std::uint64_t ComposeModel(RE::BGSModelNode* model, void* root, void* data, void* output,
		const Compose::FinalLayer* layer)
	{
		auto& owner = *static_cast<Owner*>(data);
		if (owner.animation) owner.order += 'S'; // scene stamp
		const auto result = owner.callbacks.Compose(model, nullptr, root, layer, [&] {
			owner.order += 'N';
			CHECK(output == model->rig->world->data);
			model->rig->world->data[12] = model->rig->local->data[12];
			return 17ULL;
		});
		if (owner.animation) owner.order += 'C'; // contact cleanup
		return result;
	}

	std::uint64_t Drive(RE::BGSModelNode* model, void* root, void* data, void* output, Compose::ComposeModel compose)
	{
		auto& order = static_cast<Owner*>(data)->order;
		order += 'L';
		const Compose::FinalLayer layer{ data, [](void* ctx) {
			*static_cast<std::string*>(ctx) += 'F'; // Character Bus stage 200
		}, &order, [](void* ctx) {
			*static_cast<std::string*>(ctx) += 'I'; // inspect final locals
		}, &order };
		const auto result = compose(model, root, data, output, &layer);
		order += 'T';
		return result;
	}

	// Hook chain with a heel layer installed above the compose owner:
	// AboveHeels -> Heels -> owner -> engine.
	std::uint64_t OwnerHook(RE::BGSModelNode* model, void* root, void* data, void* output)
	{
		if (const auto layer = Compose::Relay::Take(model)) return ComposeModel(model, root, data, output, *layer);
		return Drive(model, root, data, output, &ComposeModel);
	}

	std::uint64_t HeelsHook(RE::BGSModelNode* model, void* root, void* data, void* output)
	{
		static_cast<Owner*>(data)->order += 'H';
		model->rig->local->data[12] += 1.0f;
		return OwnerHook(model, root, data, output);
	}

	std::uint64_t AboveHeels(RE::BGSModelNode* model, void* root, void* data, void* output, const Compose::FinalLayer* layer)
	{
		return Compose::Relay::Forward(model, layer, [&] { return HeelsHook(model, root, data, output); });
	}

	void TestHeelLayer(RE::BGSModelNode& model, float* locals, float* world)
	{
		RE::BGSModelNode other{ model };
		for (bool shared : { false, true }) {
			Owner owner{ {}, {}, shared };
			// Before Locomotion moves above the layer, its pose is written after the lift.
			CHECK(HeelsHook(&model, nullptr, &owner, world) == 17);
			CHECK(owner.order == (shared ? "HLSFINCT" : "HLFINT"));

			// Afterward it is driven once, lifted, then finished by the owner.
			for (int replay = 0; replay < 2; ++replay) {
				owner.order.clear();
				locals[12] = 5;
				CHECK(Drive(&model, nullptr, &owner, world, &AboveHeels) == 17);
				CHECK(owner.order == (shared ? "LHSFINCT" : "LHFINT"));
				CHECK(world[12] == 6.0f);
				CHECK(!Compose::Relay::Take(&model));
			}

			// A rejected model still counts as driven, without final callbacks.
			owner.order.clear();
			CHECK(AboveHeels(&model, nullptr, &owner, world, nullptr) == 17);
			CHECK(owner.order == (shared ? "HSNC" : "HN"));
		}

		// Another model composed inside the chain neither takes nor clears the relay.
		const Compose::FinalLayer layer{};
		CHECK(Compose::Relay::Forward(&model, &layer, [&] {
			CHECK(!Compose::Relay::Take(&other));
			CHECK(Compose::Relay::Forward(&other, nullptr, [&] {
				CHECK(!Compose::Relay::Take(&model));
				return 3ULL;
			}) == 3);
			const auto taken = Compose::Relay::Take(&model);
			CHECK(taken && *taken == &layer);
			return 4ULL;
		}) == 4);
	}
}

int main()
{
	const Compose::Driver drive = &Drive;
	float locals[16]{}, world[16]{};
	RE::Buffer local{ locals }, composed{ world };
	RE::Rig rig{ &local, &composed, nullptr };
	RE::BGSModelNode model{ &rig, 1 };
	for (bool shared : { false, true }) {
		static unsigned errors{};
		errors = 0;
		Owner owner{ Compose::Callbacks{ [](std::size_t index, const char* phase) noexcept {
			CHECK(index == 0);
			CHECK(std::string_view(phase) == (errors % 2 == 0 ? "pre" : "post"));
			++errors;
		} }, {}, shared };
		CHECK(drive(&model, nullptr, &owner, world, &ComposeModel) == 17);
		CHECK(owner.order == (shared ? "LSFINCT" : "LFINT"));

		// A faulty subscriber must not skip a later callback, native compose or cleanup.
		CHECK(owner.callbacks.Register([](const OSFPreComposeV1*, void*) { throw 1; },
			[](const OSFPostComposeV1*, void*) { throw 2; }, nullptr));
		const OSFPreComposeCallbackV1 pre = [](const OSFPreComposeV1* view, void* ctx) {
			auto& state = *static_cast<Owner*>(ctx);
			CHECK(view->structSize == sizeof(*view) && view->composeId > state.composeId);
			state.composeId = view->composeId;
			state.order += 'P';
			view->locals[12] += 1.0f;
		};
		const OSFPostComposeCallbackV1 post = [](const OSFPostComposeV1* view, void* ctx) {
			auto& state = *static_cast<Owner*>(ctx);
			CHECK(view->structSize == sizeof(*view) && view->composeId == state.composeId);
			state.order += 'A';
			CHECK(view->world && view->world[12] == 6.0f);
		};
		CHECK(!owner.callbacks.Register(nullptr, nullptr, &owner));
		CHECK(owner.callbacks.Register(pre, post, &owner));
		CHECK(owner.callbacks.Register(pre, post, &owner));
		for (int replay = 0; replay < 2; ++replay) {
			owner.order.clear();
			locals[12] = 5;
			CHECK(drive(&model, nullptr, &owner, world, &ComposeModel) == 17);
			CHECK(owner.order == (shared ? "LSFPINACT" : "LFPINAT"));
			CHECK(errors == 2u * (replay + 1));
		}
	}
	TestHeelLayer(model, locals, world);

	// A post-only subscriber must get a closing callback even on rig replacement.
	Compose::Callbacks callbacks;
	int closed{};
	CHECK(callbacks.Register(nullptr, [](const OSFPostComposeV1* post, void* ctx) {
		CHECK(!post->locals && !post->world && !post->boneCount && post->result == 23);
		++*static_cast<int*>(ctx);
	}, &closed));
	CHECK(callbacks.Compose(&model, &model, nullptr, nullptr, [&] {
		model.rig = nullptr;
		return 23ULL;
	}) == 23);
	CHECK(closed == 1);
	return failures;
}
