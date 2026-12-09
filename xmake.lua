includes("lib/commonlibsf")

rule("commonlib.plugin")
    after_build(function (target)
        if target:installdir() then
            import("core.project.task")
            task.run("install", {target = target:name()})
        end
    end)
rule_end()

set_project("OSF Locomotion")
set_version("0.1.0")
set_license("GPL-3.0")
set_languages("c++23")
set_warnings("allextra")

add_requires("fastgltf v0.9.0")
add_requires("ozz-animation 0.16.0")

add_rules("mode.debug", "mode.releasedbg")
add_rules("plugin.vsxmake.autoupdate")

target("OSF Locomotion")
    add_rules("commonlibsf.plugin", {
        name = "OSF Locomotion",
        author = "ozooma10",
        description = "OSF Locomotion - native third-person motion-matched locomotion for Starfield",
        email = "98544147+ozooma10@users.noreply.github.com"
    })

    add_packages("fastgltf", "ozz-animation")
    add_defines("NOMINMAX", "WIN32_LEAN_AND_MEAN")
    add_syslinks("shell32", "ole32")
    add_files("src/**.cpp")
    add_headerfiles("src/**.h", "include/**.h")
    add_includedirs("src", "include")
    set_pcxxheader("src/pch.h")

    add_installfiles("assets/OSF Locomotion.ini", { prefixdir = "SFSE/Plugins" })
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

includes("tests")
