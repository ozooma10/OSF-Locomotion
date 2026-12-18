Scriptname OSFPowerFixture Hidden

; Disposable test save only. Report cast, effect arrival and exit separately
; through the otherwise unused ResourceBuildTest01 value on the player.
Function Hit(int spellID, int effectID) Global
    Actor target = Game.GetPlayer()
    ActorValue stage = Game.GetForm(0x2407E4) as ActorValue
    Actor caster = Game.GetForm(0x5986) as Actor
    Spell power = Game.GetForm(spellID) as Spell
    MagicEffect effect = Game.GetForm(effectID) as MagicEffect
    target.SetValue(stage, 1)
    if !power || !effect || !caster
        return
    endif
    caster.MoveTo(target, 0, 4, 0)
    caster.SetAngle(0, 0, 180)
    Utility.Wait(0.35)
    target.SetValue(stage, 2)
    Utility.Wait(0.10)
    power.Cast(caster, target)
    int attempts = 0
    while !target.HasMagicEffect(effect) && attempts < 40
        Utility.Wait(0.05)
        attempts += 1
    endwhile
    if !target.HasMagicEffect(effect)
        target.SetValue(stage, -1)
        return
    endif
    target.SetValue(stage, 3)
    if spellID == 0x4329A
        ; Apply the vanilla one-second hazard spell across the input window.
        int ticks = 0
        while ticks < 5
            Utility.Wait(0.55)
            power.Cast(caster, target)
            ticks += 1
        endwhile
    endif
    attempts = 0
    while target.HasMagicEffect(effect) && attempts < 165
        Utility.Wait(0.1)
        attempts += 1
    endwhile
    if !target.HasMagicEffect(effect)
        target.SetValue(stage, 4)
    endif
EndFunction
