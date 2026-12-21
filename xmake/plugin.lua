-- CommonLib's default install runs without a target and only tracks DLL changes.
-- Deploy just the requested plugin, including changes to loose assets alone.
rule("commonlib.plugin")
    after_build(function (target)
        if target:values("commonlib.plugin.install") ~= false and target:installdir() then
            import("core.project.task")
            task.run("install", {target = target:name()})
        end
    end)
rule_end()

-- Targets in tools/ resolve source paths relative to their own xmake.lua.
local function root_path(p)
    return path.relative(path.join(os.projectdir(), p), os.scriptdir())
end

-- Only the daily build uses CommonLib's default output and automatic install.
function add_locomotion_plugin(private_folder)
    if private_folder then
        set_default(false)
        set_basename("OSF Locomotion")
        set_targetdir("$(builddir)/" .. private_folder .. "/bin")
        set_values("commonlib.plugin.install", false)
    end

    add_rules("commonlibsf.plugin", {
        name = "OSF Locomotion",
        author = "ozooma10",
        description = "OSF Locomotion - native third-person motion-matched locomotion for Starfield",
        email = "98544147+ozooma10@users.noreply.github.com"
    })
    add_rules("locomotion.pack_catalog", "locomotion.wall_poses")
    add_packages("fastgltf", "ozz-animation")
    add_defines("NOMINMAX", "WIN32_LEAN_AND_MEAN")
    add_syslinks("shell32", "ole32", "psapi", "user32")
    add_files(root_path("src/**.cpp"))
    use_locomotion_core_library()
    add_headerfiles(root_path("src/**.h"), root_path("include/**.h"))
    add_includedirs(root_path("src"), root_path("include"), root_path("include/OSF"))
    set_pcxxheader(root_path("src/pch.h"))
end

function use_packed_assets()
    remove_files(root_path("src/Animation/ClipLoader.cpp"))
    add_defines("OSF_LOCOMOTION_PACKED=1")
end
