#include "API/ComposeCallbacks.h"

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
