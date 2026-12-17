-- Build the same slot catalog for the driver, offline packer and pack tests.
rule("locomotion.pack_catalog")
    on_load(function (target)
        target:add("includedirs", target:autogendir())
    end)
    before_build(function (target)
        os.vrunv("python", {path.join(os.projectdir(), "tools/retarget_gasp/pack_catalog.py"),
                             path.join(target:autogendir(), "PackClips.inc")})
    end)
rule_end()

target("osf-locomotion-pack")
    add_rules("locomotion.pack_catalog")
    set_kind("binary")
    set_default(false)
    add_packages("fastgltf", "ozz-animation", "nlohmann_json")
    add_includedirs("../../src")
    add_files("*.cpp", "../../src/Animation/ClipLoader.cpp", "../../src/Animation/ClipArchive.cpp",
              "../../src/Animation/LocomotionPack.cpp", "../../src/Animation/AnimPacks.cpp")
target_end()

task("pack-tool")
    set_menu {
        usage = "xmake pack-tool",
        description = "Build the standalone animation pack tool and its ZIP."
    }
    on_run(function ()
        import("core.base.task")
        import("core.project.config")
        import("core.project.project")
        import("utils.archive")

        config.load()
        task.run("build", {target = "osf-locomotion-pack"})
        local tool = project.target("osf-locomotion-pack"):targetfile()
        local stage = path.join(config.builddir(), "pack-tool")
        os.tryrm(stage)
        os.mkdir(stage)
        os.cp(tool, stage)
        os.cp("tools/pack/README.md", stage)
        os.cp("LICENSE", stage)
        os.vrunv("python", {"tools/pack/make_skeleton.py", "assets/gasp_holstered/clips/M_Relaxed_Stand_Idle_Loop.glb", stage})
        io.writefile(path.join(stage, "slots.txt"), (os.iorunv(tool, {"--slots"})))

        local zipfile = path.absolute(path.join(config.builddir(), "OSF Locomotion Pack Tool-" .. project.version() .. ".zip"))
        os.tryrm(zipfile)
        archive.archive(zipfile, {path.filename(tool), "skeleton.glb", "rig.glb", "slots.txt", "README.md", "LICENSE"}, {curdir = stage})
        cprint("${color.success}[pack-tool] %s", zipfile)
    end)
task_end()
