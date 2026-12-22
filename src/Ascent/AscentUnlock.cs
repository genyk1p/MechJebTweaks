using System;
using System.Reflection;
using HarmonyLib;
using MuMech;

namespace MechJebTweaks.Ascent
{
    /// <summary>
    /// Locks MechJeb's ascent window until a tech node is researched (career/science). Before 2.15.4 MechJeb's config set
    /// unmannedTech on MechJebModuleAscentGuidance, the window's old name, so MechJebModuleAscentMenu got no node and was there
    /// from the start. 2.15.4 names it right, but MechJeb saves unlockTechs with each vessel: the ones built before keep the
    /// window, so it is checked here too. In a tech tree where the node is dead (Unlock.UnlockGate) nothing is added: MechJeb
    /// decides. A postfix on ComputerModule.IsSpaceCenterUpgradeUnlocked, which the ascent window does not override.
    /// </summary>
    internal static class AscentUnlock
    {
        private const string HarmonyId = "MechJebTweaks.AscentUnlock";

        public static void Apply()
        {
            if (string.IsNullOrWhiteSpace(Settings.AscentUnlockTech))
            {
                Log.Info("ascent window unlock: no tech node in Settings.cfg, left to MechJeb");
                return;
            }
            if (!Unlock.Unlocks.LocksAscent) return;   // said by Unlocks: nobody gets to the node in this tech tree
            try
            {
                MethodInfo target = AccessTools.Method(typeof(ComputerModule), "IsSpaceCenterUpgradeUnlocked");
                new Harmony(HarmonyId).Patch(target, postfix: new HarmonyMethod(typeof(AscentUnlock), nameof(Postfix)));
                Log.Info($"ascent window unlock: MechJebModuleAscentMenu needs {Settings.AscentUnlockTech}");
            }
            catch (Exception e)
            {
                Log.Warning($"ascent window unlock not installed, this MechJeb version is not supported: {e.Message}");
            }
        }

        private static void Postfix(ComputerModule __instance, ref bool __result)
        {
            if (__result && __instance is MechJebModuleAscentMenu)
                __result = Unlock.Unlocks.Ascent;
        }
    }
}
