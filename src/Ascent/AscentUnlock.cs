using System;
using System.Reflection;
using HarmonyLib;
using MuMech;

namespace MechJebTweaks.Ascent
{
    /// <summary>
    /// Locks MechJeb's ascent window until a tech node is researched (career/science). MechJeb's own config sets
    /// unmannedTech on MechJebModuleAscentGuidance, the window's old name; the window is MechJebModuleAscentMenu now,
    /// so it gets no tech node and is there from the start. Checked in code rather than by a config patch: MechJeb
    /// saves unlockTechs with each vessel, so vessels already built would keep the window. A postfix on
    /// ComputerModule.IsSpaceCenterUpgradeUnlocked, which the ascent window does not override.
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
                __result = Settings.TechUnlocked(Settings.AscentUnlockTech);
        }
    }
}
