includes("lib/commonlibsf")

set_project("OSF Locomotion")
set_version("1.0.0")
set_license("GPL-3.0")
set_languages("c++23")
set_warnings("allextra")
add_rules("mode.debug", "mode.releasedbg")

add_requires("fastgltf v0.9.0")
add_requires("ozz-animation 0.16.0")
add_requires("nlohmann_json 3.12.0")  -- Offline tools and tests only.

includes("xmake/assets.lua", "xmake/core.lua", "xmake/plugin.lua")

-- Daily build with loose clips, telemetry and automatic installation.
target("OSF Locomotion")
    set_default(true)
    add_locomotion_plugin()
    add_defines("OSF_LOCOMOTION_DEV_TELEMETRY=1", "OSF_LOCOMOTION_PROFILING=1")
    add_development_assets()
target_end()

-- Build the DLL privately. The release task stages the verified pack and ZIP.
target("OSF Locomotion Release")
    add_locomotion_plugin("release")
    use_packed_assets()
    add_defines("OSF_LOCOMOTION_DEV_TELEMETRY=0", "OSF_LOCOMOTION_PROFILING=0")
target_end()

-- Packed diagnostic DLL for end-user troubleshooting (same Locomotion.ozzpack as Release,
-- no dev hotkeys or profiler, bounded [Diag] heartbeats in OSF Locomotion.log).
target("OSF Locomotion Debug")
    add_locomotion_plugin("debug-diag")
    use_packed_assets()
    add_defines("OSF_LOCOMOTION_DEV_TELEMETRY=0", "OSF_LOCOMOTION_PROFILING=0", "OSF_LOCOMOTION_DIAGNOSTIC=1")
target_end()

includes("tools/pack", "packaging")
includes("tools/profiling", "tools/workbench", "tests", "bench")
