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
