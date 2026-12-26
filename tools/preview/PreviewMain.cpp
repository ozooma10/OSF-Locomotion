// Plays the holstered animations on a player without the game, for the workbench in OSF Animation Tools.
//
//   osf-locomotion-preview --pack Locomotion.ozzpack [--addon changed.ozzpack]...
//
// Writes one line of JSON that names the joints and clips. Then it answers commands from standard input:
// 'R' puts the player back at the start. 'S', a 32-bit count and as many Input records advance the player and
// return one Frame and the actor-space pose of every joint (JointPose) for each. All numbers are little-endian.

#include "OfflineBody.h"

#include "Animation/LocomotionPack.h"
#include "Math/LocomotionMath.h"

#include <cstdio>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <fcntl.h>
#include <io.h>

namespace
{
	using namespace OSF::Locomotion;
	using namespace OSF::Locomotion::Animation;

	enum InputFlags : std::uint32_t { kSprint = 1, kWalk = 2, kCrouch = 4, kJump = 8 };

	struct Input
	{
		float         dt;
		float         moveX, moveY;
		float         cameraYaw, cameraPitch;
		std::uint32_t flags;
	};
	static_assert(sizeof(Input) == 24);

	enum FrameFlags : std::uint32_t { kSwitchedClip = 1, kAirborne = 2 };

	struct Frame
	{
		float         timeSec;
		float         x, y, z;
		float         heading, visualHeading;
		float         speed;
		float         clipFrame, playRate;
		float         contactL, contactR;
		float         lockL, lockR;
		std::int32_t  clip;
		std::uint32_t reason;  // SwitchReason
		std::uint32_t flags;
	};
	static_assert(sizeof(Frame) == 64);

	struct JointPose
	{
		float rot[4];
		float pos[3];
	};
	static_assert(sizeof(JointPose) == 28);

	template <class T>
	[[nodiscard]] bool Read(std::vector<T>& into)
	{
		return std::fread(into.data(), sizeof(T), into.size(), stdin) == into.size();
	}

	void Write(const void* data, std::size_t size)
	{
		if (std::fwrite(data, 1, size, stdout) != size) throw std::runtime_error("the workbench closed the pipe");
	}

	// Everything the game puts on the holstered pose of an unsuited player on open, flat ground.
	class Player
	{
	public:
		Player(const ResolvedBank& bank, const LocomotionPack& pack, bool female)
			: m_joints(Offline::JointsByName(bank.Clips()))
			, m_pack(pack)
			, m_armChain(Offline::ArmChain(m_joints, bank.Clips()))
			, m_body(bank, Settings())
		{
			if (female) m_arms = ArmClearanceController::Config::Female();
			const auto find = [&](const char* name) { return m_joints.at(name); };
			m_upperBody = {
				.com = find("com"),
				.hips = find("c_hips"),
				.spine = m_armChain.spine,
				.head = { find("c_neck"), find("c_neck1"), find("c_head") },
			};
		}

		void Step(const Input& in, std::vector<char>& out)
		{
			m_timeSec += in.dt;
			const bool jump = (in.flags & kJump) != 0;
			if (!m_body.Select({
					.timeSec = m_timeSec,
					.dt = in.dt,
					.moveX = in.moveX,
					.moveY = in.moveY,
					.cameraYaw = in.cameraYaw,
					.sprint = (in.flags & kSprint) != 0,
					.walk = (in.flags & kWalk) != 0,
					.crouch = (in.flags & kCrouch) != 0,
					.jump = jump && !m_jumpHeld,
				})) {
				throw std::runtime_error("clip selection gave no pose");
			}
			m_jumpHeld = jump;
			const auto ground = Place(in);
			Append(ground, out);
		}

	private:
		[[nodiscard]] static Config::FeelProfile Settings()
		{
			Config::Preferences defaults{};
			return defaults.Resolve();
		}

		// In the order of PoseWarpingPass.cpp.
		[[nodiscard]] Offline::GroundedPose Place(const Input& in)
		{
			const auto selection = m_body.SelectionInput();
			auto& state = *m_body.selection;
			const auto& clip = m_body.Clip();
			const auto& sampled = m_body.sampled;
			(void)Offline::PlaceRoot(state, selection, m_body.query, clip, sampled);

			const float facing = state.offsetRoot.VisualWorldHeading(m_body.heading);
			const bool crouched = m_body.input.crouch;
			const auto& leans = m_body.feel.leanAndLook;
			m_leans.UpdateAndApply(state.displayedPose, m_upperBody, facing,
				state.trajectory.SmoothedVelX(), state.trajectory.SmoothedVelY(), in.cameraYaw, in.cameraPitch,
				sampled.hasMoveInput ? sampled.desiredWorldYaw : facing, sampled.hasMoveInput, in.dt,
				crouched ? leans.Crouched() : leans, &m_pack.leans,
				LeanWeight(m_body.airStep, m_body.query, clip, sampled), &m_pack.aimOffset, crouched,
				m_body.airStep.isAirbornePose ? 0.45f : 1.0f, false, 0.0f, 0.0f, 0.0f, sampled.offsetRootCw);
			m_armClearance.UpdateAndApply(state.displayedPose, m_armChain, false, in.dt, m_arms, m_body.query.actualSpeedXY);
			return Offline::PlaceFeet(state, m_body.brake, selection, m_body.query, clip, sampled);
		}

		void Append(const Offline::GroundedPose& ground, std::vector<char>& out)
		{
			const auto& state = *m_body.selection;
			const auto& sampled = m_body.sampled;
			const Frame frame{
				.timeSec = static_cast<float>(m_timeSec),
				.x = m_body.x,
				.y = m_body.y,
				.z = m_body.jump.height,
				.heading = m_body.heading,
				.visualHeading = state.offsetRoot.VisualWorldHeading(m_body.heading),
				.speed = m_body.move.speed,
				.clipFrame = state.localTimeSec * m_body.Clip().fps,
				.playRate = state.playRate,
				.contactL = sampled.contactL,
				.contactR = sampled.contactR,
				.lockL = ground.ik.lockWeightL,
				.lockR = ground.ik.lockWeightR,
				.clip = state.currentClip,
				.reason = static_cast<std::uint32_t>(sampled.switchReason),
				.flags = (sampled.SwitchedClip() ? kSwitchedClip : 0u) | (m_body.airStep.isAirbornePose ? kAirborne : 0u),
			};
			const auto& pose = state.displayedPose;
			const auto parents = m_body.bank.Clips().skeleton->joint_parents();
			m_pose.resize(pose.size());
			for (std::size_t i = 0; i < pose.size(); ++i) {
				auto& joint = m_pose[i];
				std::copy_n(pose[i].rot, 4, joint.rot);
				std::copy_n(pose[i].pos, 3, joint.pos);
				if (parents[i] < 0) continue;
				const auto& parent = m_pose[static_cast<std::size_t>(parents[i])];
				float turned[3];
				Math::QuatRotVec(parent.rot, pose[i].pos, turned);
				for (int axis = 0; axis < 3; ++axis) joint.pos[axis] = parent.pos[axis] + turned[axis];
				Math::QuatMul(parent.rot, pose[i].rot, joint.rot);
				Math::QuatNormalize(joint.rot);
			}
			const auto append = [&](const void* data, std::size_t size) {
				const auto* bytes = static_cast<const char*>(data);
				out.insert(out.end(), bytes, bytes + size);
			};
			append(&frame, sizeof(frame));
			append(m_pose.data(), m_pose.size() * sizeof(JointPose));
		}

		const std::unordered_map<std::string, int> m_joints;
		const LocomotionPack&                      m_pack;
		const ArmClearanceChainIndices             m_armChain;
		UpperBodyChainIndices                      m_upperBody{};
		ArmClearanceController::Config             m_arms{};
		ArmClearanceController                     m_armClearance;
		AdditiveLeanAndLookController              m_leans;
		Offline::Body                              m_body;
		std::vector<JointPose>                     m_pose;
		double                                     m_timeSec = 0.0;
		bool                                       m_jumpHeld = false;
	};

	// Joint and clip names are plain identifiers, so they need no escaping.
	[[nodiscard]] std::string Describe(const ResolvedBank& bank)
	{
		std::string text = "{\"joints\":[";
		const auto& skeleton = *bank.Clips().skeleton;
		for (int i = 0; i < skeleton.num_joints(); ++i) {
			text += (i ? ",{\"name\":\"" : "{\"name\":\"") + std::string(skeleton.joint_names()[i]) + "\",\"parent\":" +
				std::to_string(skeleton.joint_parents()[i]) + "}";
		}
		text += "],\"clips\":[";
		for (std::size_t i = 0; i < bank.Database().clips.size(); ++i) {
			const auto& clip = bank.Database().clips[i];
			text += (i ? ",{\"slot\":\"" : "{\"slot\":\"") + std::string(bank.Bindings()[i].slot) + "\",\"name\":\"" + clip.name +
				"\",\"frames\":" + std::to_string(clip.frameCount) + ",\"fps\":" + std::to_string(clip.fps) + "}";
		}
		text += "],\"reasons\":[";
		for (auto reason = SwitchReason::kNone; reason <= SwitchReason::kEntry; reason = static_cast<SwitchReason>(static_cast<int>(reason) + 1))
			text += (reason == SwitchReason::kNone ? "\"" : ",\"") + std::string(ToString(reason)) + "\"";
		return text + "]}\n";
	}

	void Run(int argc, char** argv)
	{
		std::string error;
		LocomotionPack pack;
		ResolvedBank bank;
		bool female = false;
		for (int i = 1; i < argc; i += 2) {
			const std::string_view option = argv[i];
			if (i + 1 == argc || (option == "--pack") != (i == 1) || (option != "--pack" && option != "--addon"))
				throw std::runtime_error("usage: osf-locomotion-preview --pack base.ozzpack [--addon changed.ozzpack]...");
			if (option == "--addon") {
				if (!Offline::ApplyAddon(argv[i + 1], bank, female, error)) throw std::runtime_error(error);
				continue;
			}
			if (!pack.Load(argv[i + 1], error)) throw std::runtime_error(error);
			bank.BindBase(BankKind::Holstered, std::move(pack.holsteredDb), std::move(pack.holsteredClips));
		}
		if (bank.Bindings().empty()) throw std::runtime_error("no pack");

		(void)_setmode(_fileno(stdin), _O_BINARY);
		(void)_setmode(_fileno(stdout), _O_BINARY);
		const auto description = Describe(bank);
		Write(description.data(), description.size());
		std::fflush(stdout);

		std::optional<Player> player;
		player.emplace(bank, pack, female);
		std::vector<char> frames;
		for (int command; (command = std::getchar()) != EOF;) {
			if (command == 'R') {
				player.emplace(bank, pack, female);
				continue;
			}
			std::vector<std::uint32_t> count(1);
			if (command != 'S' || !Read(count) || count[0] > 60u * 60u * 60u) throw std::runtime_error("unknown command");
			std::vector<Input> inputs(count[0]);
			if (!Read(inputs)) throw std::runtime_error("incomplete input");
			frames.clear();
			for (const auto& input : inputs) player->Step(input, frames);
			Write(frames.data(), frames.size());
			std::fflush(stdout);
		}
	}
}

int main(int argc, char** argv)
{
	try {
		Run(argc, argv);
		return 0;
	} catch (const std::exception& e) {
		std::fprintf(stderr, "%s\n", e.what());
		return 1;
	}
}
