target("osf-locomotion-perf-bench")
    add_rules("locomotion.pack_catalog")
    set_kind("binary")
    set_default(false)
    add_deps("osf-locomotion-core", "osf-locomotion-config-dev")
    add_packages("fastgltf", "ozz-animation")
    add_defines(
        "NOMINMAX",
        "WIN32_LEAN_AND_MEAN",
        "OSF_LOCOMOTION_DEV_TELEMETRY=1",
        "OSF_LOCOMOTION_PROFILING=1",
        "OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS=1"
    )
    add_syslinks("psapi")
    add_files(
        "PerfBenchMain.cpp",
        "SuitesCore.cpp",
        "SuitesPose.cpp",
        "SuitesPipeline.cpp",
        "../src/Animation/ClipLoader.cpp", "../src/Animation/ClipArchive.cpp",
        "../src/Animation/LocomotionPack.cpp",
        "../src/Animation/ClipSelection.cpp",
        "../src/Animation/GroundContact.cpp",
        "../src/Telemetry/AllocationHooks.cpp", "../src/Telemetry/RuntimeProfiler.cpp"
    )
    add_headerfiles("BenchHarness.h", "BenchFixture.h", "Suites.h")
    add_includedirs(".", "../src", "../include")
    set_rundir(os.projectdir())
target_end()

task("bench")
    set_menu {
        usage = "xmake bench [options]",
        description = "Build and run the comprehensive OSF Locomotion performance profiling bench.",
        options = {
            {nil, "suite", "kv", nil, "Comma-separated benchmark suites to run (default: all)."},
            {nil, "filter", "kv", nil, "Case-insensitive substring filter on suite/name."},
            {nil, "quick", "k", nil, "Fast ~5s audit pass."},
            {nil, "full", "k", nil, "Thorough pass with higher samples + full 494-GLB startup bench."},
            {nil, "include-startup", "k", nil, "Include full 198+296 GLB startup load benchmarks."},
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
