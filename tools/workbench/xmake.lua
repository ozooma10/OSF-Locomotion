-- Staged only into a disposable test profile. The regular dev/release builds
-- never contain the synthetic stick source.
local function add_workbench(name, folder, packed)
    target(name)
        set_default(false)
        set_basename("OSF Locomotion")
        set_targetdir("$(builddir)/" .. folder .. "/bin")
        set_values("commonlib.plugin.install", false)
        add_rules("commonlibsf.plugin", kPluginMeta)
        add_common_plugin_config()
        if packed then
            use_packed_assets()
        end
        add_defines("OSF_LOCOMOTION_DEV_TELEMETRY=1", "OSF_LOCOMOTION_PROFILING=1", "OSF_LOCOMOTION_WORKBENCH=1")
    target_end()
end
add_workbench("OSF Locomotion Workbench", "workbench", false)
add_workbench("OSF Locomotion Packed Workbench", "packed-workbench", true)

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
