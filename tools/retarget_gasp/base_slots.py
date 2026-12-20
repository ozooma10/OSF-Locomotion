"""Built-in animation slots in historical MMDB order. Slot keys survive source renames."""
from dataclasses import dataclass


@dataclass(frozen=True)
class BaseClip:
    slot: str
    source: str
    loop: bool = False


FEET = (("left", "Lfoot"), ("right", "Rfoot"))
SIDES = (("left", "L"), ("right", "R"))
DIRECTIONS = {
    "F": "forward", "FL": "forward_left", "FR": "forward_right",
    "LL": "left", "RL": "right", "B": "back", "BL": "back_left", "BR": "back_right",
}


def _paired(slot, source):
    for foot, suffix in FEET:
        yield BaseClip(f"{slot}.{foot}_foot", f"{source}_{suffix}.uasset")


def _jumps(style):
    root = f"Jump/M_{style}_Jump"
    for gait in ("Stand", "Walk", "Run", "Sprint"):
        yield from _paired(f"jump.start.{gait.lower()}", f"{root}_F_Start_{gait}")
    for gait in ("Walk", "Run"):
        yield from _paired(f"jump.step_off.{gait.lower()}", f"{root}_F_Off_{gait}")
    yield BaseClip("jump.fall", f"{root}_Loop_Fall.uasset", True)
    for gait in ("Stand", "Walk", "Run", "Sprint"):
        for impact in ("Light", "Heavy"):
            yield from _paired(f"jump.land.{gait.lower()}.{impact.lower()}", f"{root}_F_Land_{gait}_{impact}")


def _directional_jumps():
    for direction in ("B", "LL", "RL"):
        side = DIRECTIONS[direction]
        root = f"Jump/M_Relaxed_Jump_{direction}"
        yield from _paired(f"jump.start.{side}", f"{root}_Start")
        # The stationary left landing uses LR while the moving clips use LL.
        stand = "Jump/M_Relaxed_Jump_LR" if direction == "LL" else root
        for impact in ("Light", "Heavy"):
            key = f"jump.land.{side}"
            yield from _paired(f"{key}.stand.{impact.lower()}", f"{stand}_Land_Stand_{impact}")
            for gait in ("Walk", "Run"):
                yield BaseClip(f"{key}.{gait.lower()}.{impact.lower()}", f"{root}_Land_{gait}_{impact}.uasset")


def _sprint_steering():
    for side, suffix in SIDES:
        yield BaseClip(f"sprint.angle.{side}.20", f"Sprint/M_Neutral_Sprint_Loop_F_{suffix}_20.uasset", True)
    for start, end in (("FL", "FR"), ("FR", "FL")):
        yield from _paired(f"sprint.crossover.{DIRECTIONS[start]}.{DIRECTIONS[end]}",
                           f"Sprint/M_Neutral_Sprint_Diamond_{start}_{end}")


def _foot_changes():
    yield from _paired("walk.shuffle.forward", "Walk/M_Neutral_Walk_Shuffle_F_RFF_to_LFF")
    for gait in ("Walk", "Run"):
        for start, end in (("LR", "LL"), ("RR", "RL")):
            side = DIRECTIONS[end]
            yield from _paired(f"{gait.lower()}.shuffle.{side}", f"{gait}/M_Neutral_{gait}_Shuffle_{start}_to_{end}")
            yield from _paired(f"{gait.lower()}.switch.{side}", f"{gait}/M_Relaxed_{gait}_Switch_{start}_{end}")


def _micro_steps():
    for direction, foot in zip(DIRECTIONS, ("R", "L", "R", "L", "R", "L", "L", "R")):
        suffix = "RR" if direction == "RL" else direction
        yield BaseClip(f"step.{DIRECTIONS[direction]}", f"Avoidance/M_Neutral_avoid_idle_move_0_6m_{suffix}_{foot}foot.uasset")


def _stance_changes(style):
    yield BaseClip("transition.stand.crouch", f"Crouch/M_{style}_Transition_Stand_to_Crouch.uasset")
    yield BaseClip("transition.crouch.stand", f"Crouch/M_{style}_Transition_Crouch_to_Stand.uasset")


def _forward(gait):
    key = gait.lower()
    root = f"{gait}/M_Relaxed_{gait}"
    yield BaseClip(f"{key}.forward", f"{root}_Loop_F.uasset", True)
    yield from _paired(f"{key}.start.forward", f"{root}_Start_F")
    for angle in (90, 180):
        for side, suffix in SIDES:
            slot = f"{key}.start.{side}.{angle}"
            source = f"{root}_Reface_Start_{angle:03}_{suffix}"
            if gait == "Sprint":
                yield BaseClip(slot, source + ".uasset")
            else:
                yield from _paired(slot, source)
    yield from _paired(f"{key}.stop.forward", f"{root}_Stop_F")
    for angle in (90, 180):
        for side, suffix in SIDES:
            turn = f"{suffix}_{angle:03}" if gait == "Run" else f"{angle:03}_{suffix}"
            yield from _paired(f"{key}.turn.{side}.{angle}", f"{root}_Turn_{turn}")


def _slides(style, variant, sprint_variants):
    root = f"Slide/M_{style}_Slide_{variant}"
    if sprint_variants:
        yield from _paired("slide.into.sprint", f"{root}_Into_Sprint")
    yield from _paired("slide.into.run", f"{root}_Into")
    yield BaseClip("slide.loop", f"{root}_Loop.uasset", True)
    yield BaseClip("slide.out.idle.stand", f"{root}_Out_Idle_Stand.uasset")
    yield BaseClip("slide.out.idle.crouch", f"{root}_Out_Idle_Crouch.uasset")
    yield BaseClip("slide.out.walk", f"{root}_Out_Moving_Walk.uasset")
    yield BaseClip("slide.out.crouch", f"{root}_Out_Moving_Crouch.uasset")
    yield BaseClip("slide.out.run", f"{root}_Out_Moving_Run.uasset")
    if sprint_variants:
        yield BaseClip("slide.out.sprint", f"{root}_Out_Moving_Sprint.uasset")


def _holstered():
    yield BaseClip("idle.standing", "Idle/M_Relaxed_Stand_Idle_Loop.uasset", True)
    for n in range(1, 13):
        yield BaseClip(f"idle.standing.break.{n}", f"Idle/M_Relaxed_Stand_Idle_Break_v{n:02}.uasset")
    for angle in (90, 180):
        for side, suffix in SIDES:
            yield BaseClip(f"turn.standing.{side}.{angle}", f"Idle/M_Relaxed_Stand_Turn_{angle:03}_{suffix}.uasset")
    for gait in ("Walk", "Run", "Sprint"):
        yield from _forward(gait)
    for dest, sources in (("Walk", ("Run", "Sprint")), ("Run", ("Walk", "Sprint")), ("Sprint", ("Run", "Walk"))):
        for src in sources:
            yield from _paired(f"transition.{src.lower()}.{dest.lower()}", f"{dest}/M_Relaxed_Transition_{src}_to_{dest}")
    for gait in ("Walk", "Run"):
        for slope in ("up", "down"):
            yield BaseClip(f"{gait.lower()}.{slope}hill", f"{gait}/M_Relaxed_{gait}_Slope_{slope}_Loop_F.uasset", True)
    yield BaseClip("idle.crouch", "Idle/M_Neutral_Crouch_Idle_Loop.uasset", True)
    for n in range(1, 6):
        yield BaseClip(f"idle.crouch.break.{n}", f"Idle/M_Neutral_Crouch_Idle_Break_v{n:02}.uasset")
    yield from _stance_changes("Relaxed")
    yield from _forward("Crouch")
    yield from _jumps("Relaxed")
    for gait, extra in (("Walk", "_F"), ("Run", "")):
        for size in ("Wide", "Tight", "Small"):
            for side, suffix in SIDES:
                yield BaseClip(f"{gait.lower()}.arc.{size.lower()}.{side}",
                               f"{gait}/M_Neutral_{gait}_Arc{extra}_{size}_{suffix}.uasset", True)
    yield from _micro_steps()

    # Directional brakes were appended to keep earlier capture indices stable.
    for gait in ("Walk", "Run"):
        key = f"{gait.lower()}.stop"
        root = f"{gait}/M_Relaxed_{gait}"
        for direction in ("B", "LL", "RL"):
            yield from _paired(f"{key}.{DIRECTIONS[direction]}", f"{root}_Stop_{direction}")
        for angle in (90, 180):
            for side, suffix in SIDES:
                yield from _paired(f"{key}.{side}.{angle}", f"{root}_Reface_Stop_{angle:03}_{suffix}")

    # FootOut combat slide clips appended after directional brakes to preserve indices.
    yield from _slides("Relaxed", "FootOut", sprint_variants=True)
    yield from _directional_jumps()
    yield from _sprint_steering()
    yield from _foot_changes()


def _strafe(gait):
    key = gait.lower()
    root = f"{gait}/M_Neutral_{gait}"
    # LL/RL keep the hips facing forward. LR/RR twist away from the aiming pose.
    directions = ("F", "FL", "FR") if gait == "Sprint" else DIRECTIONS
    for d in directions:
        yield BaseClip(f"{key}.{DIRECTIONS[d]}", f"{root}_Loop_{d}.uasset", True)
    for action in ("Start", "Stop"):
        for d in directions:
            for foot, suffix in FEET:
                # Preserve the authored typo in the source path only.
                if (gait, action, d, foot) == ("Crouch", "Stop", "FR", "right"):
                    suffix = "Rtfoot"
                yield BaseClip(f"{key}.{action.lower()}.{DIRECTIONS[d]}.{foot}_foot",
                               f"{root}_{action}_{d}_{suffix}.uasset")
    if gait == "Sprint":
        return
    for action, cuts in (
        ("Pivot", ("F_B", "B_F", "LL_RL", "RL_LL", "FL_BR", "BR_FL", "FR_BL", "BL_FR")),
        ("Box", ("F_LL", "F_RL", "LL_F", "RL_F", "B_LL", "B_RL", "LL_B", "RL_B")),
    ):
        for cut in cuts:
            start, end = cut.split("_")
            yield from _paired(f"{key}.{action.lower()}.{DIRECTIONS[start]}.{DIRECTIONS[end]}", f"{root}_{action}_{cut}")


def _combat():
    yield BaseClip("idle.standing", "Idle/M_Neutral_Stand_Idle_Loop.uasset", True)
    yield BaseClip("idle.crouch", "Idle/M_Neutral_Crouch_Idle_Loop.uasset", True)
    yield from _stance_changes("Neutral")
    for angle in (45, 90, 135, 180):
        for side, suffix in SIDES:
            yield BaseClip(f"turn.standing.{side}.{angle}", f"Idle/M_Neutral_Stand_Turn_{angle:03}_{suffix}.uasset")
            yield BaseClip(f"turn.crouch.{side}.{angle}", f"Crouch/M_Neutral_Crouch_Idle_Turn_{angle:03}_{suffix}.uasset")
    yield from _micro_steps()
    yield from _strafe("Walk")
    yield from _paired("transition.run.walk", "Walk/M_Neutral_Transition_Run_to_Walk")
    yield from _strafe("Run")
    yield from _paired("transition.walk.run", "Run/M_Neutral_Transition_Walk_to_Run")
    yield from _strafe("Sprint")
    for foot, suffix in FEET:
        yield BaseClip(f"transition.run.sprint.{foot}_foot", f"Sprint/M_Neutral_Transition_Run_to_Sprint_{suffix}.uasset")
        yield BaseClip(f"transition.sprint.run.{foot}_foot", f"Run/M_Neutral_Transition_Sprint_to_Run_{suffix}.uasset")
    yield from _strafe("Crouch")
    yield from _jumps("Neutral")
    # KneesOut tactical slide clips for weapon-drawn combat, appended to preserve indices.
    yield from _slides("Neutral", "KneesOut", sprint_variants=False)
    yield from _foot_changes()


HOLSTERED = tuple(_holstered())
COMBAT = tuple(BaseClip("combat." + c.slot, c.source, c.loop) for c in _combat())
