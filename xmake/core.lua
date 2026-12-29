-- Engine-free, build-flavor-independent core animation modules shared across
-- all plugin flavors, offline tests, benchmarks, and asset tools.

local function core_root_path(p)
    return path.relative(path.join(os.projectdir(), p), os.scriptdir())
end

local kCoreSources = {
    "src/Animation/OffsetRootBone.cpp",
    "src/Animation/OrientationWarper.cpp",
    "src/Animation/AdditivePoseLibraries.cpp",
    "src/Animation/LeanAndLook.cpp",
    "src/Animation/ArmClearance.cpp",
    "src/Animation/TwoBoneLegIK.cpp",
    "src/Animation/TerrainFootFilter.cpp",
    "src/Animation/PelvisDynamics.cpp",
    "src/Animation/WalkStopPlant.cpp",
    "src/Animation/FootLockController.cpp",
    "src/Animation/SaberFootwork.cpp",
    "src/Animation/SaberLegs.cpp",
    "src/Movement/SaberAssist.cpp",
    "src/Matching/MotionMatcherRules.cpp",
    "src/Matching/MotionMatcherScoring.cpp",
    "src/Matching/MotionMatcherHolstered.cpp",
    "src/Matching/MotionMatcherStrafe.cpp",
}

target("osf-locomotion-core")
    set_kind("static")
    set_default(false)
    add_defines("NOMINMAX", "WIN32_LEAN_AND_MEAN")
    add_includedirs(core_root_path("src"), core_root_path("include"), {public = true})
    for _, src in ipairs(kCoreSources) do
        add_files(core_root_path(src))
    end
target_end()

-- Call inside any plugin target after add_files("src/**.cpp") so core .cpp files
-- are compiled once in osf-locomotion-core instead of per plugin flavor.
function use_locomotion_core_library()
    add_deps("osf-locomotion-core")
    for _, src in ipairs(kCoreSources) do
        remove_files(core_root_path(src))
    end
end

-- Config preset/INI compilation units depend on OSF_LOCOMOTION_DEV_TELEMETRY
-- (UserOptions default hotkeys differ between dev and release builds).
-- Plugin targets compile them directly via src/**.cpp with their own flavor define;
-- offline tests and benchmarks link the flavor-matched static library below.
local kConfigSources = {
    "src/Config/FeelPresets.cpp",
    "src/Config/ConfigIniParser.cpp",
}

local function add_config_library(name, dev_telemetry)
    target(name)
        set_kind("static")
        set_default(false)
        add_defines("NOMINMAX", "WIN32_LEAN_AND_MEAN", "OSF_LOCOMOTION_DEV_TELEMETRY=" .. tostring(dev_telemetry))
        add_includedirs(core_root_path("src"), core_root_path("include"), {public = true})
        for _, src in ipairs(kConfigSources) do
            add_files(core_root_path(src))
        end
    target_end()
end

add_config_library("osf-locomotion-config", 0)
add_config_library("osf-locomotion-config-dev", 1)
