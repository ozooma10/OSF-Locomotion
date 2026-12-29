-- Moves a player without the game for the animation workbench in OSF Animation Tools.
target("osf-locomotion-preview")
    add_rules("locomotion.pack_catalog")
    set_kind("binary")
    set_default(false)
    add_deps("osf-locomotion-core", "osf-locomotion-config")
    add_packages("fastgltf", "ozz-animation", "nlohmann_json")
    add_includedirs("../../src", "../../include")
    add_files("*.cpp", "../../src/Animation/AnimPacks.cpp", "../../src/Animation/ClipSelection.cpp", "../../src/Animation/GroundContact.cpp",
              "../../src/Animation/ClipLoader.cpp", "../../src/Animation/ClipArchive.cpp", "../../src/Animation/LocomotionPack.cpp")
target_end()
