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
        task.run("build", {target = "osf-locomotion-pack"})

        local reltarget = project.target("OSF Locomotion Release")
        local dllbytes = io.readfile(reltarget:targetfile(), {encoding = "binary"})
        if not dllbytes or #dllbytes == 0 then
            raise("Missing or empty release DLL: %s", reltarget:targetfile())
        end
        for _, marker in ipairs({"OSFLocomotionProfilingBuild", "OSFLocomotionDiagnosticBuild", "Recent capture saved", "ws_take", "OSFLocomotionMovementView"}) do
            if dllbytes:find(marker, 1, true) then
                raise("Release DLL contains development instrumentation: %s", marker)
            end
        end
        local version = project.version() or "0.0.0"
        local builddir = config.builddir()
        local relroot = path.join(builddir, "release")
        local distdir = path.join(relroot, "dist")
        local fomoddir = path.join(relroot, "fomod")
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

        -- Rebuild from the ordered MMDB inputs and verify the finished pack
        -- with the runtime reader before touching either distribution tree.
        local packfile = path.join(relroot, "Locomotion.ozzpack")
        os.mkdir(relroot)
        local packtool = path.absolute(project.target("osf-locomotion-pack"):targetfile())
        os.vrunv(packtool, {"assets", packfile})

        -- The female clips are retargeted from the GASP source, never from a leftover build.
        local femaledir = path.absolute(path.join(relroot, "female"))
        os.vrunv("python", {"tools/retarget_gasp/build_female_pack.py", "--carriage", "--out", femaledir, "--pack-exe", packtool})
        local femalepack = path.join(femaledir, "OSF_Locomotion_Female.ozzpack")

        os.vrunv("python", {"tools/build-body-menu.py"})

        local manifest = {
            { reltarget:targetfile(), "SFSE/Plugins/OSF Locomotion.dll" },
            { "assets/OSF Locomotion.ini", "SFSE/Plugins/OSF Locomotion.ini" },
            { "assets/settings/osf.locomotion.json", "SFSE/Plugins/OSF/Settings/schemas/osf.locomotion.json" },
            { "build/Interface/OSFLocomotionBodyMenu.swf", "Interface/OSFLocomotionBodyMenu.swf" },
            { "build/Interface/OSFLocomotionBodyMenu_LRG.swf", "Interface/OSFLocomotionBodyMenu_LRG.swf" },
            { packfile, "SFSE/Plugins/OSF/Locomotion/Locomotion.ozzpack" },
            { femalepack, "SFSE/Plugins/OSF/Locomotion/Packs/OSF_Locomotion_Female.ozzpack" },
        }
        local allowlist = {}
        for _, entry in ipairs(manifest) do
            local norm = normalize_rel(entry[2])
            if allowlist[norm] or not os.isfile(entry[1]) or os.filesize(entry[1]) == 0 then
                raise("Duplicate, missing or empty release file: %s", entry[1])
            end
            allowlist[norm] = true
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

        os.vrunv("python", {
            "packaging/stage_fomod.py", "stage",
            "--dist", distdir,
            "--fomod-src", "packaging/fomod",
            "--out", fomoddir,
            "--version", version
        })
        cprint("${color.success}[release] Staged verified FOMOD tree -> %s", path.absolute(fomoddir))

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
            local olddir = os.cd(fomoddir)
            local raw_fomod_files = os.files("**")
            os.cd(olddir)
            local fomod_files = {}
            for _, rel in ipairs(raw_fomod_files) do
                table.insert(fomod_files, (rel:gsub("\\", "/")))
            end
            table.sort(fomod_files)

            local zipfile = path.absolute(path.join(relroot, "OSF Locomotion-" .. version .. ".zip"))
            local pending = zipfile .. ".pending.zip"
            if os.isfile(pending) then os.rm(pending) end
            archive.archive(pending, fomod_files, { curdir = fomoddir })
            if not os.isfile(pending) or os.filesize(pending) == 0 then
                raise("Release archive was not created: %s", pending)
            end
            os.vrunv("python", {
                "packaging/stage_fomod.py", "verify",
                "--stage", fomoddir,
                "--dist", distdir,
                "--version", version,
                "--zip", pending
            })
            if os.isfile(zipfile) then os.rm(zipfile) end
            os.mv(pending, zipfile)
            cprint("${color.success}[release] Packaged verified FOMOD archive -> %s", zipfile)
        end
    end)
task_end()
