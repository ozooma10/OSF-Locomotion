-- The plugin, packer and offline tests share these generated headers.
local function generated_header(name, script, header)
    rule(name)
        on_load(function (target)
            target:add("includedirs", target:autogendir())
        end)
        before_build(function (target)
            os.vrunv("python", {path.join(os.projectdir(), "tools/retarget_gasp", script),
                                 path.join(target:autogendir(), header)})
        end)
    rule_end()
end

generated_header("locomotion.pack_catalog", "pack_catalog.py", "PackClips.inc")
generated_header("locomotion.wall_poses", "wall_poses.py", "WallPoses.inc")

-- The body preview page. Needs the Flex and JDK 8 toolchain that OSF Settings uses.
rule("locomotion.body_menu")
    before_build(function (target)
        os.vrunv("python", {path.join(os.projectdir(), "tools/build-body-menu.py")})
    end)
rule_end()

function add_development_assets()
    add_rules("locomotion.body_menu")
    add_installfiles("build/Interface/OSFLocomotionBodyMenu.swf", "build/Interface/OSFLocomotionBodyMenu_LRG.swf",
                     {prefixdir = "Interface"})
    add_installfiles("assets/dev/OSF Locomotion.ini", {prefixdir = "SFSE/Plugins"})
    add_installfiles("assets/dev/osf_powers.txt", "assets/dev/osf_loco_skills.txt", "assets/dev/osf_movement.txt",
                     {prefixdir = "."})
    add_installfiles("assets/settings/osf.locomotion.json", {prefixdir = "SFSE/Plugins/OSF/Settings/schemas"})

    local function install_bank(bank, files)
        local src = "assets/gasp_" .. bank .. "/"
        local dst = "SFSE/Plugins/OSF/Locomotion/gasp_" .. bank
        for _, file in ipairs(files) do
            add_installfiles(src .. file, {prefixdir = dst})
        end
        add_installfiles(src .. "clips/*.glb", {prefixdir = dst .. "/clips"})
    end
    install_bank("holstered", {"holstered.mmdb", "holstered.mmdb.json", "holstered_leans.mmlp", "holstered_aimoffset.mmao"})
    install_bank("combat", {"combat.mmdb", "combat.mmdb.json"})
end
