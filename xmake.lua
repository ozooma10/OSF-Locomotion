includes("lib/commonlibsf")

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

add_rules("mode.debug", "mode.releasedbg")
add_rules("plugin.vsxmake.autoupdate")

local kPluginMeta = {
    name = "OSF Locomotion",
    author = "ozooma10",
    description = "OSF Locomotion - native third-person motion-matched locomotion for Starfield",
    email = "98544147+ozooma10@users.noreply.github.com"
}

local function add_common_plugin_config()
    add_packages("fastgltf", "ozz-animation")
    add_defines("NOMINMAX", "WIN32_LEAN_AND_MEAN")
    add_syslinks("shell32", "ole32", "psapi", "user32")
    add_files("src/**.cpp")
    add_headerfiles("src/**.h", "include/**.h")
    add_includedirs("src", "include", "include/OSF")
    set_pcxxheader("src/pch.h")
end

-- Day-to-day Debug / Dev build (default):
--   Full CSV telemetry capture, F6/F7/F8 dev hotkeys, RuntimeProfiler + live IPC,
--   [PoseDiag]/[Outfit]/transition logs, and .pdb symbols auto-deployed to MO2\mods\OSF Locomotion.
target("OSF Locomotion")
    set_default(true)
    add_rules("commonlibsf.plugin", kPluginMeta)
    add_common_plugin_config()
    add_defines("OSF_LOCOMOTION_DEV_TELEMETRY=1", "OSF_LOCOMOTION_PROFILING=1", "OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS=0")

    add_installfiles("assets/dev/OSF Locomotion.ini", { prefixdir = "SFSE/Plugins" })
    add_installfiles("assets/dev/osf_powers.txt", { prefixdir = "." })
    add_installfiles("assets/dev/osf_loco_skills.txt", { prefixdir = "." })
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

-- Staged only into a disposable test profile. The regular dev/release builds
-- never contain the synthetic stick source.
target("OSF Locomotion Workbench")
    set_default(false)
    set_basename("OSF Locomotion")
    set_targetdir("$(builddir)/workbench/bin")
    set_values("commonlib.plugin.install", false)
    add_rules("commonlibsf.plugin", kPluginMeta)
    add_common_plugin_config()
    add_defines("OSF_LOCOMOTION_DEV_TELEMETRY=1", "OSF_LOCOMOTION_PROFILING=1", "OSF_LOCOMOTION_WORKBENCH=1")
target_end()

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
    add_defines("OSF_LOCOMOTION_DEV_TELEMETRY=0", "OSF_LOCOMOTION_PROFILING=0", "OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS=0")
target_end()

-- Clean Release-Speed Profiling Override (`xmake profiling` or `tools/profiling/Build-ProfilingOverride.ps1`):
--   Zero CSV telemetry / [PoseDiag] log noise, full RuntimeProfiler (stats + Perfetto trace ring +
--   per-stage heap allocation hooks + remote command.json IPC). Never packaged by `xmake release`.
target("OSF Locomotion Profiling")
    set_default(false)
    set_basename("OSF Locomotion")
    set_targetdir("$(builddir)/profiling/bin")
    set_values("commonlib.plugin.install", false)
    add_rules("commonlibsf.plugin", kPluginMeta)
    add_common_plugin_config()
    add_defines("OSF_LOCOMOTION_DEV_TELEMETRY=0", "OSF_LOCOMOTION_PROFILING=1", "OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS=1")
target_end()

task("profiling")
    set_menu {
        usage = "xmake profiling [options]",
        description = "Build the clean release-speed Profiling Override DLL (zero CSV telemetry, full profiler + alloc hooks).",
        options = {
            {nil, "deploy", "k", nil, "Deploy the profiling DLL + PDB to MO2\\mods\\OSF Locomotion Profiling."}
        }
    }
    on_run(function ()
        import("core.base.option")
        import("core.base.task")
        import("core.project.config")
        import("core.project.project")

        config.load()
        task.run("build", {target = "OSF Locomotion Profiling"})

        local proftarget = project.target("OSF Locomotion Profiling")
        cprint("${color.success}[profiling] Built clean profiling DLL -> %s", path.absolute(proftarget:targetfile()))

        if option.get("deploy") then
            local modspath = os.getenv("XSE_SF_MODS_PATH")
            if not modspath then
                raise("XSE_SF_MODS_PATH is not set; cannot --deploy to MO2.")
            end
            local dstdir = path.join(modspath, "OSF Locomotion Profiling", "SFSE", "Plugins")
            os.mkdir(dstdir)
            os.cp(proftarget:targetfile(), path.join(dstdir, "OSF Locomotion.dll"))
            local pdbsrc = proftarget:symbolfile()
            if os.isfile(pdbsrc) then
                os.cp(pdbsrc, path.join(dstdir, "OSF Locomotion.pdb"))
            end
            cprint("${color.success}[profiling] Deployed override mod -> %s", path.join(modspath, "OSF Locomotion Profiling"))
            cprint("${dim}[profiling] Enable 'OSF Locomotion Profiling' above 'OSF Locomotion' in MO2 while profiling, then disable when done.")
        end
    end)
task_end()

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

target("osf-locomotion-pack")
    set_kind("binary")
    set_default(false)
    add_packages("fastgltf", "ozz-animation")
    add_includedirs("src")
    add_files("tools/pack/*.cpp", "src/Animation/ClipLoader.cpp", "src/Animation/ClipArchive.cpp", "src/Animation/LocomotionPack.cpp")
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

        local reltarget = project.target("OSF Locomotion Release")
        local dllbytes = io.readfile(reltarget:targetfile(), {encoding = "binary"})
        if not dllbytes or #dllbytes == 0 then
            raise("Missing or empty release DLL: %s", reltarget:targetfile())
        end
        if dllbytes:find("OSFLocomotionProfilingBuild", 1, true) then
            raise("SAFETY ABORT: Release DLL contains OSFLocomotionProfilingBuild marker! Refusing to package.")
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

        -- Build the release manifest before changing either destination. V1-V3
        -- MMDBs have a 24-byte header and 144-byte records with a 64-byte path.
        local function add_clips(manifest, bank)
            local folder = "gasp_" .. bank
            local src = path.join("assets", folder)
            local db = path.join(src, bank .. ".mmdb")
            local bytes = io.readfile(db, {encoding = "binary"})
            if not bytes or #bytes < 24 or bytes:sub(1, 4) ~= "MMDB" then
                raise("Invalid or missing release database: %s", db)
            end
            local function uint32(pos)
                local a, b, c, d = bytes:byte(pos, pos + 3)
                return a + 256 * (b + 256 * (c + 256 * d))
            end
            local version, count = uint32(5), uint32(9)
            if version < 1 or version > 3 or count < 1 or count > 4096 or #bytes < 24 + count * 144 then
                raise("Invalid MMDB header or clip table: %s", db)
            end
            local seen = {}
            for i = 0, count - 1 do
                local pos = 24 + i * 144 + 65
                local rel = bytes:sub(pos, pos + 63):match("^[^%z]+")
                if not rel or not rel:match("^clips/[^/\\:]+%.glb$") then
                    raise("Invalid clip path in %s at index %d", db, i)
                end
                if not seen[rel] then
                    table.insert(manifest, {path.join(src, rel), "SFSE/Plugins/OSF/Locomotion/" .. folder .. "/" .. rel})
                    seen[rel] = true
                end
            end
        end

        local manifest = {
            { reltarget:targetfile(), "SFSE/Plugins/OSF Locomotion.dll" },
            { "assets/OSF Locomotion.ini", "SFSE/Plugins/OSF Locomotion.ini" },
            { "assets/settings/osf.locomotion.json", "SFSE/Plugins/OSF/Settings/schemas/osf.locomotion.json" },
            { "assets/gasp_holstered/holstered.mmdb", "SFSE/Plugins/OSF/Locomotion/gasp_holstered/holstered.mmdb" },
            { "assets/gasp_holstered/holstered_leans.mmlp", "SFSE/Plugins/OSF/Locomotion/gasp_holstered/holstered_leans.mmlp" },
            { "assets/gasp_holstered/holstered_aimoffset.mmao", "SFSE/Plugins/OSF/Locomotion/gasp_holstered/holstered_aimoffset.mmao" },
            { "assets/gasp_combat/combat.mmdb", "SFSE/Plugins/OSF/Locomotion/gasp_combat/combat.mmdb" },
            { "LICENSE", "LICENSE" },
            { "EXCEPTIONS", "EXCEPTIONS" },
            { "README.md", "README.md" },
        }
        add_clips(manifest, "holstered")
        add_clips(manifest, "combat")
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

task("bench")
    set_menu {
        usage = "xmake bench [options]",
        description = "Build and run the comprehensive OSF Locomotion performance profiling bench.",
        options = {
            {nil, "suite", "kv", nil, "Comma-separated benchmark suites to run (default: all)."},
            {nil, "filter", "kv", nil, "Case-insensitive substring filter on suite/name."},
            {nil, "quick", "k", nil, "Fast ~5s audit pass."},
            {nil, "full", "k", nil, "Thorough pass with higher samples + full 466-GLB startup bench."},
            {nil, "include-startup", "k", nil, "Include full 170+296 GLB startup load benchmarks."},
            {nil, "budget-us", "kv", nil, "Frame budget in microseconds (default: 300)."},
            {nil, "json", "kv", nil, "Write structured JSON benchmark report to path."},
            {nil, "csv", "kv", nil, "Write flat CSV benchmark report to path."},
            {nil, "baseline", "kv", nil, "Compare inline against a previously saved JSON baseline."},
            {nil, "label", "kv", nil, "Optional scenario/commit label recorded in report metadata."},
            {nil, "threshold", "kv", nil, "Regression/improvement threshold percentage (default: 5.0)."},
            {nil, "fail-on-regression", "k", nil, "Exit non-zero if any benchmark regresses vs --baseline."},
            {nil, "no-pin", "k", nil, "Do not pin benchmark thread affinity to core 0."},
            {nil, "list", "k", nil, "List all suites and benchmarks without executing."}
        }
    }
    on_run(function ()
        import("core.base.option")
        import("core.base.task")
        import("core.project.config")
        import("core.project.project")

        config.load()
        task.run("build", {target = "osf-locomotion-perf-bench"})

        local args = {}
        if option.get("suite") then table.insert(args, "--suite=" .. option.get("suite")) end
        if option.get("filter") then table.insert(args, "--filter=" .. option.get("filter")) end
        if option.get("quick") then table.insert(args, "--quick") end
        if option.get("full") then table.insert(args, "--full") end
        if option.get("include-startup") then table.insert(args, "--include-startup") end
        if option.get("budget-us") then table.insert(args, "--budget-us=" .. option.get("budget-us")) end
        if option.get("json") then table.insert(args, "--json=" .. option.get("json")) end
        if option.get("csv") then table.insert(args, "--csv=" .. option.get("csv")) end
        if option.get("baseline") then table.insert(args, "--baseline=" .. option.get("baseline")) end
        if option.get("label") then table.insert(args, "--label=" .. option.get("label")) end
        if option.get("threshold") then table.insert(args, "--threshold=" .. option.get("threshold")) end
        if option.get("fail-on-regression") then table.insert(args, "--fail-on-regression") end
        if option.get("no-pin") then table.insert(args, "--no-pin") end
        if option.get("list") then table.insert(args, "--list") end

        local target = project.target("osf-locomotion-perf-bench")
        os.execv(target:targetfile(), args, {curdir = os.projectdir()})
    end)
task_end()

includes("tests")
includes("bench")
