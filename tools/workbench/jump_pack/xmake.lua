-- Standalone private tool. Do not include this project in plugin targets.
set_project("private-jump-pack")
set_languages("c++23")
add_rules("mode.release")
add_requires("fastgltf v0.9.0", "ozz-animation 0.16.0")

local src = path.absolute("../../../src", os.scriptdir())
target("private-jump-pack")
    set_kind("binary")
    add_packages("fastgltf", "ozz-animation")
    add_defines("NOMINMAX", "WIN32_LEAN_AND_MEAN")
    add_includedirs(src)
    add_files(path.join(os.scriptdir(), "main.cpp"))
    for _, name in ipairs({"ClipArchive", "ClipLoader", "LocomotionPack"}) do
        add_files(path.join(src, "Animation", name .. ".cpp"))
    end
target_end()
