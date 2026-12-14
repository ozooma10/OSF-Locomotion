target("osf-locomotion-perf-bench")
    set_kind("binary")
    set_default(false)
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
        "../src/Telemetry/AllocationHooks.cpp"
    )
    add_headerfiles("BenchHarness.h", "BenchFixture.h", "Suites.h")
    add_includedirs(".", "../src", "../include")
    set_rundir(os.projectdir())
target_end()
