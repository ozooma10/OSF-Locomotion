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

function add_development_assets()
    on_load(function (target)
        import("core.base.json")
        local function install_bank(bank, extras)
            local src = "assets/gasp_" .. bank .. "/"
            local dst = "SFSE/Plugins/OSF/Locomotion/gasp_" .. bank
            local database = src .. bank .. ".mmdb"
            target:add("installfiles", database, database .. ".json", {prefixdir = dst})
            for _, file in ipairs(extras) do
                target:add("installfiles", src .. file, {prefixdir = dst})
            end
            local manifest = json.loadfile(path.join(os.projectdir(), database .. ".json"))
            for _, clip in ipairs(manifest.clips) do
                target:add("installfiles", src .. clip.glb, {prefixdir = dst .. "/clips"})
            end
        end
        install_bank("holstered", {"holstered_leans.mmlp", "holstered_aimoffset.mmao"})
        install_bank("combat", {})
    end)
    before_install(function ()
        os.vrunv("python", {"-B", path.join(os.projectdir(), "tools/retarget_gasp/dev_banks.py")})
    end)
    after_install(function (target)
        local ini = path.join(target:installdir(), "SFSE/Plugins/OSF Locomotion.ini")
        if not os.isfile(ini) then
            os.cp(path.join(os.projectdir(), "assets/dev/OSF Locomotion.ini"), ini)
        end
    end)
    add_installfiles("assets/dev/osf_powers.txt", "assets/dev/osf_loco_skills.txt", "assets/dev/osf_movement.txt",
                     {prefixdir = "."})
    add_installfiles("assets/settings/osf.locomotion.json", {prefixdir = "SFSE/Plugins/OSF/Settings/schemas"})
end
