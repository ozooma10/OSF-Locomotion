includes("lib/commonlibsf")
local has_hotpatch = os.isfile("../OSF HotPatch/xmake/hotpatch.lua")
if has_hotpatch then
    includes("../OSF HotPatch/xmake/hotpatch.lua")
end

rule("commonlib.plugin")
    after_build(function (target)
        local install = target:values("commonlib.plugin.install")
        if (install == nil or install) and target:installdir() then
            import("core.project.task")
            task.run("install", {target = target:name()})
        end
    end)
rule_end()

set_project("OSF Locomotion")
set_version("1.0.0")
set_license("GPL-3.0")
set_languages("c++23")
set_warnings("allextra")

add_requires("fastgltf v0.9.0")
add_requires("ozz-animation 0.16.0")
add_requires("nlohmann_json 3.12.0")  -- Offline tools and tests only.

add_rules("mode.debug", "mode.releasedbg")
add_rules("plugin.vsxmake.autoupdate")

-- Shared plugin setup. Globals are visible to the included xmake.lua files below.
kPluginMeta = {
    name = "OSF Locomotion",
    author = "ozooma10",
    description = "OSF Locomotion - native third-person motion-matched locomotion for Starfield",
    email = "98544147+ozooma10@users.noreply.github.com"
}

-- xmake resolves paths against the calling script, so anchor these to the root.
local function root_path(p)
    return path.relative(path.join(os.projectdir(), p), os.scriptdir())
end

rule("locomotion.wall_poses")
    on_load(function (target)
        target:add("includedirs", target:autogendir())
    end)
    before_build(function (target)
        os.vrunv("python", {path.join(os.projectdir(), "tools/retarget_gasp/wall_poses.py"),
                             path.join(target:autogendir(), "WallPoses.inc")})
    end)
rule_end()

function add_common_plugin_config()
    add_rules("locomotion.pack_catalog", "locomotion.wall_poses")
    add_packages("fastgltf", "ozz-animation")
    add_defines("NOMINMAX", "WIN32_LEAN_AND_MEAN")
    add_syslinks("shell32", "ole32", "psapi", "user32")
    add_files(root_path("src/**.cpp"))
    add_headerfiles(root_path("src/**.h"), root_path("include/**.h"))
    add_includedirs(root_path("src"), root_path("include"), root_path("include/OSF"))
    set_pcxxheader(root_path("src/pch.h"))
end

-- Read clips from Locomotion.ozzpack instead of compiling loose GLBs.
function use_packed_assets()
    remove_files(root_path("src/Animation/ClipLoader.cpp"))
    add_defines("OSF_LOCOMOTION_PACKED=1")
end

-- Day-to-day Debug / Dev build (default):
--   Full CSV telemetry capture, F6/F7/F8 dev hotkeys, RuntimeProfiler + live IPC,
--   [PoseDiag]/[Outfit]/transition logs, and .pdb symbols auto-deployed to MO2\mods\OSF Locomotion.
target("OSF Locomotion")
    set_default(true)
    if has_hotpatch then
        add_rules("osf.hotpatch")
    end
    add_rules("commonlibsf.plugin", kPluginMeta)
    add_common_plugin_config()
    add_defines("OSF_LOCOMOTION_DEV_TELEMETRY=1", "OSF_LOCOMOTION_PROFILING=1", "OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS=0")

    add_installfiles("assets/dev/OSF Locomotion.ini", { prefixdir = "SFSE/Plugins" })
    add_installfiles("assets/dev/osf_powers.txt", { prefixdir = "." })
    add_installfiles("assets/dev/osf_loco_skills.txt", { prefixdir = "." })
    add_installfiles("assets/dev/osf_movement.txt", { prefixdir = "." })
    add_installfiles("assets/settings/osf.locomotion.json", { prefixdir = "SFSE/Plugins/OSF/Settings/schemas" })
    add_installfiles("assets/gasp_holstered/holstered.mmdb", { prefixdir = "SFSE/Plugins/OSF/Locomotion/gasp_holstered" })
    add_installfiles("assets/gasp_holstered/holstered.mmdb.json", { prefixdir = "SFSE/Plugins/OSF/Locomotion/gasp_holstered" })
    add_installfiles("assets/gasp_holstered/holstered_leans.mmlp", { prefixdir = "SFSE/Plugins/OSF/Locomotion/gasp_holstered" })
    add_installfiles("assets/gasp_holstered/holstered_aimoffset.mmao", { prefixdir = "SFSE/Plugins/OSF/Locomotion/gasp_holstered" })
    add_installfiles("assets/gasp_holstered/clips/*.glb", { prefixdir = "SFSE/Plugins/OSF/Locomotion/gasp_holstered/clips" })
    add_installfiles("assets/gasp_combat/combat.mmdb", { prefixdir = "SFSE/Plugins/OSF/Locomotion/gasp_combat" })
    add_installfiles("assets/gasp_combat/combat.mmdb.json", { prefixdir = "SFSE/Plugins/OSF/Locomotion/gasp_combat" })
    add_installfiles("assets/gasp_combat/clips/*.glb", { prefixdir = "SFSE/Plugins/OSF/Locomotion/gasp_combat/clips" })
target_end()

task("dev")
    set_menu {
        usage = "xmake dev",
        description = "Build and deploy the day-to-day Debug/Dev build (with telemetry & PDB) to MO2."
    }
    on_run(function ()
        import("core.base.task")
        task.run("build", {target = "OSF Locomotion"})
    end)
task_end()

-- Clean Distribution Release build (`xmake release` or `xmake build "OSF Locomotion Release"`):
--   Zero CSV telemetry capture, zero profiling instrumentation, dev hotkeys unbound by default,
--   quiet production logs, clean release INI, no .pdb or .mmdb.json in the packaged payload.
target("OSF Locomotion Release")
    set_default(false)
    set_basename("OSF Locomotion")
    set_targetdir("$(builddir)/release/bin")
    set_values("commonlib.plugin.install", false)
    add_rules("commonlibsf.plugin", kPluginMeta)
    add_common_plugin_config()
    use_packed_assets()
    add_defines("OSF_LOCOMOTION_DEV_TELEMETRY=0", "OSF_LOCOMOTION_PROFILING=0", "OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS=0")
target_end()

task("release")
    set_menu {
        usage = "xmake release [options]",
        description = "Build and stage the clean distribution Release build (no debug telemetry).",
        options = {
            {nil, "deploy", "k", nil, "Also deploy the staged release tree to MO2\\mods\\OSF Locomotion Release."},
            {nil, "no-zip", "k", nil, "Skip creating the distribution .zip archive."}
        }
    }
    on_run(function ()
        import("core.base.option")
        import("core.base.task")
        import("core.project.config")
        import("core.project.project")
        import("utils.archive")

        config.load()
        task.run("build", {target = "OSF Locomotion Release"})
        task.run("build", {target = "osf-locomotion-pack"})

        local reltarget = project.target("OSF Locomotion Release")
        local dllbytes = io.readfile(reltarget:targetfile(), {encoding = "binary"})
        if not dllbytes or #dllbytes == 0 then
            raise("Missing or empty release DLL: %s", reltarget:targetfile())
        end
        for _, marker in ipairs({"OSFLocomotionProfilingBuild", "Recent capture saved", "ws_take"}) do
            if dllbytes:find(marker, 1, true) then
                raise("Release DLL contains development instrumentation: %s", marker)
            end
        end
        local version = project.version() or "0.0.0"
        local builddir = config.builddir()
        local relroot = path.join(builddir, "release")
        local distdir = path.join(relroot, "dist")
        local symboldir = path.join(relroot, "symbols")

        local function copy_required(src, dst)
            if not os.isfile(src) then
                raise("Missing required release file: %s", src)
            end
            os.mkdir(path.directory(dst))
            -- An older source can have the same size and different bytes.
            os.cp(src, dst)
        end

        local function normalize_rel(p)
            return p:gsub("\\", "/"):lower()
        end

        -- Rebuild from the ordered MMDB inputs and verify the finished pack
        -- with the runtime reader before touching either distribution tree.
        local packfile = path.join(relroot, "Locomotion.ozzpack")
        os.mkdir(relroot)
        os.vrunv(project.target("osf-locomotion-pack"):targetfile(), {"assets", packfile})

        local manifest = {
            { reltarget:targetfile(), "SFSE/Plugins/OSF Locomotion.dll" },
            { "assets/OSF Locomotion.ini", "SFSE/Plugins/OSF Locomotion.ini" },
            { "assets/settings/osf.locomotion.json", "SFSE/Plugins/OSF/Settings/schemas/osf.locomotion.json" },
            { packfile, "SFSE/Plugins/OSF/Locomotion/Locomotion.ozzpack" },
        }
        local allowlist, archive_files = {}, {}
        for _, entry in ipairs(manifest) do
            local norm = normalize_rel(entry[2])
            if allowlist[norm] or not os.isfile(entry[1]) or os.filesize(entry[1]) == 0 then
                raise("Duplicate, missing or empty release file: %s", entry[1])
            end
            allowlist[norm] = true
            table.insert(archive_files, entry[2])
        end

        local function stage_tree(root, preserve_mo2_meta)
            os.mkdir(root)
            for _, entry in ipairs(manifest) do
                copy_required(entry[1], path.join(root, entry[2]))
            end

            -- Prune any stale or non-allowlisted files (e.g. .pdb, .mmdb.json, removed clips)
            local olddir = os.cd(root)
            local existing_files = os.files("**")
            os.cd(olddir)
            for _, rel in ipairs(existing_files) do
                local norm = normalize_rel(rel)
                if not allowlist[norm] and not (preserve_mo2_meta and norm == "meta.ini") then
                    os.rm(path.join(root, rel))
                end
            end
        end

        stage_tree(distdir, false)
        cprint("${color.success}[release] Staged clean distribution tree -> %s", path.absolute(distdir))

        local pdbsrc = reltarget:symbolfile()
        if os.isfile(pdbsrc) then
            local pdbdst = path.join(symboldir, "OSF Locomotion-" .. version .. ".pdb")
            copy_required(pdbsrc, pdbdst)
            cprint("${dim}[release] Saved private symbols -> %s", path.absolute(pdbdst))
        end

        if option.get("deploy") then
            local modspath = os.getenv("XSE_SF_MODS_PATH")
            if not modspath then
                raise("XSE_SF_MODS_PATH is not set; cannot --deploy to MO2.")
            end
            local mo2rel = path.join(modspath, "OSF Locomotion Release")
            stage_tree(mo2rel, true)
            cprint("${color.success}[release] Deployed clean release mod -> %s", mo2rel)
        end

        if not option.get("no-zip") then
            local zipfile = path.absolute(path.join(relroot, "OSF Locomotion-" .. version .. ".zip"))
            local pending = zipfile .. ".pending.zip"
            if os.isfile(pending) then os.rm(pending) end
            archive.archive(pending, archive_files, { curdir = distdir })
            if not os.isfile(pending) or os.filesize(pending) == 0 then
                raise("Release archive was not created: %s", pending)
            end
            if os.isfile(zipfile) then os.rm(zipfile) end
            os.mv(pending, zipfile)
            cprint("${color.success}[release] Packaged archive -> %s", zipfile)
        end
    end)
task_end()

-- Developer tooling. None of these targets build by default.
includes("tools/pack", "tools/profiling", "tools/workbench", "tests", "bench")
