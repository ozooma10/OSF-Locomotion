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
