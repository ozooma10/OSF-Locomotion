@{
    Mod = 'LocomotionPowers'
    PayloadMod = 'OSF Locomotion'
    DefaultCase = 'Movement'
    BuildCommands = @(
        @{ Program = 'xmake'; Args = @('release', '--no-zip') }
        @{ Program = 'xmake'; Args = @('build', 'OSFPowerProbe') }
    )
    Cases = @{
        Movement = @{
            Kind = 'project-script'
            EntryScript = 'tools/Test-Locomotion.ps1'
            Args = @('-Packed', '-SkipBuild', '-Powers', 'Movement')
            Include = @(
                'tools/workbench/MovementInput.cs', 'tools/workbench/Powers.ps1',
                'tools/workbench/RunResult.ps1', 'tools/workbench/powers.py',
                'assets/dev/osf_powers.txt', 'build/power-probe/OSFPowerProbe.dll',
                'build/release/dist/**', 'build/release/bin/OSF Locomotion.dll'
            )
        }
        Stacking = @{
            Kind = 'project-script'
            EntryScript = 'tools/Test-Locomotion.ps1'
            Args = @('-Packed', '-SkipBuild', '-Powers', 'Stacking')
            Include = @(
                'tools/workbench/MovementInput.cs', 'tools/workbench/Powers.ps1',
                'tools/workbench/RunResult.ps1', 'tools/workbench/powers.py',
                'assets/dev/osf_powers.txt', 'build/power-probe/OSFPowerProbe.dll',
                'build/release/dist/**', 'build/release/bin/OSF Locomotion.dll'
            )
        }
        Casting = @{
            Kind = 'project-script'
            EntryScript = 'tools/Test-Locomotion.ps1'
            Args = @('-Packed', '-SkipBuild', '-Powers', 'Casting')
            Include = @(
                'tools/workbench/MovementInput.cs', 'tools/workbench/Powers.ps1',
                'tools/workbench/RunResult.ps1', 'tools/workbench/powers.py',
                'assets/dev/osf_powers.txt', 'build/power-probe/OSFPowerProbe.dll',
                'build/release/dist/**', 'build/release/bin/OSF Locomotion.dll'
            )
        }
        Impacts = @{
            Kind = 'project-script'
            EntryScript = 'tools/Test-Locomotion.ps1'
            Args = @('-Packed', '-SkipBuild', '-Powers', 'Impacts')
            Include = @(
                'tools/workbench/MovementInput.cs', 'tools/workbench/Powers.ps1',
                'tools/workbench/RunResult.ps1', 'tools/workbench/powers.py',
                'assets/dev/osf_powers.txt', 'build/power-probe/OSFPowerProbe.dll',
                'build/release/dist/**', 'build/release/bin/OSF Locomotion.dll',
                'build/power-probe/OSFPowerFixture.pex'
            )
            BuildCommands = @(
                @{ Program = 'xmake'; Args = @('release', '--no-zip') }
                @{ Program = 'xmake'; Args = @('build', 'OSFPowerProbe') }
                @{ Program = 'pwsh'; Args = @('-NoProfile', '-File', 'tools/workbench/BuildPowerFixture.ps1') }
            )
        }
    }
}
