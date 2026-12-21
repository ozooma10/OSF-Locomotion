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
