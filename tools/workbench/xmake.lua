-- Staged only into a disposable test profile. The regular dev/release builds
-- never contain the synthetic stick source.
local function add_workbench(name, folder, packed)
    target(name)
        add_locomotion_plugin(folder)
        if packed then
            use_packed_assets()
        end
        add_defines("OSF_LOCOMOTION_DEV_TELEMETRY=1", "OSF_LOCOMOTION_PROFILING=1", "OSF_LOCOMOTION_WORKBENCH=1")
    target_end()
end
add_workbench("OSF Locomotion Workbench", "workbench", false)
add_workbench("OSF Locomotion Packed Workbench", "packed-workbench", true)

-- A separate provider and observer, loaded only in the disposable handoff route.
target("ZLocomotionStepProbe")
    set_default(false)
    set_values("commonlib.plugin.install", false)
    set_targetdir("$(builddir)/step-probe")
    add_rules("commonlibsf.plugin", {name = "ZLocomotionStepProbe", author = "OSF", description = "Private movement handoff test"})
    add_files("StepProbe.cpp")
    add_includedirs("../../include", "../../src")
    set_pcxxheader("../../src/pch.h")
target_end()

-- Read-only Character Bus observer for the unmodified release DLL.
target("OSFPowerProbe")
    set_default(false)
    set_values("commonlib.plugin.install", false)
    set_targetdir("$(builddir)/power-probe")
    add_rules("commonlibsf.plugin", {name = "OSFPowerProbe", author = "OSF", description = "Private Starborn movement test"})
    add_files("PowerProbe.cpp")
    add_includedirs("../../include")
    set_pcxxheader("../../src/pch.h")
target_end()

-- Read-only timings for the Genesis arena. The test runner owns the capture.
target("OSFSwingProbe")
    set_default(false)
    set_values("commonlib.plugin.install", false)
    set_targetdir("$(builddir)/swing-probe")
    add_rules("commonlibsf.plugin", {name = "OSFSwingProbe", author = "OSF", description = "Private melee timing test"})
    add_files("SwingProbe.cpp")
    add_includedirs("../../include")
    set_pcxxheader("../../src/pch.h")
target_end()

-- Optional live test consumer. No sibling SDK or Papyrus fixture is needed
-- for any of the Locomotion plugin targets.
target("OSFPairProbe")
    set_default(false)
    set_values("commonlib.plugin.install", false)
    set_targetdir("$(builddir)/pair-probe")
    add_rules("commonlibsf.plugin", {name = "OSFPairProbe", author = "OSF", description = "Private two-actor handoff test"})
    add_files("PairProbe.cpp")
    add_includedirs("../../include", "../../../OSF Animation/src")
    set_pcxxheader("../../src/pch.h")
target_end()
