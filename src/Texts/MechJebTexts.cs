using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Reflection.Emit;
using HarmonyLib;
using KSP.Localization;
using MuMech;

namespace MechJebTweaks.Texts
{
    /// <summary>
    /// MechJeb 2.15 texts a translated game shows in English or wrong, which its dictionary cannot fix:
    /// <list type="bullet">
    /// <item>strings written in its code instead of a dictionary key — the maneuver planner's "RCS Burn", "Kill Rotation"
    /// and the "s" after the lead time, the "change eccentricity" operation with its "New eccentricity:" box, the
    /// bi-impulsive transfer's "Plan insertion burn", "Rendezvous", "Transfer" and "sec". Each literal is swapped (transpiler) for a
    /// key of this mod's dictionary; en-us holds MechJeb's own English, so an English game sees no change;</item>
    /// <item>the target's eccentricity in the info windows went through the time formatter (always "0s"); it is shown
    /// like the vessel's own (F3);</item>
    /// <item>the info windows MechJeb makes from its presets are named once, in the language of the game that made them,
    /// and kept in mechjeb_settings_global.cfg; windows made in an English game stay "Orbit Info" etc. A preset's English
    /// name is shown through the preset's key (menu, window title, toolbar tooltip). The saved name is not changed, so a
    /// renamed window or an English game keeps its own.</item>
    /// </list>
    /// A literal MechJeb no longer has (or has twice) in that method is left alone with a warning; the rest still apply.
    /// MechJeb's own dictionary keys with wrong Russian are not here: of two definitions of a key the game keeps the first,
    /// and MechJeb2 loads before this mod — those are in the build's GameData/000_RuOverrides.
    /// </summary>
    internal static class MechJebTexts
    {
        private const string HarmonyId = "MechJebTweaks.MechJebTexts";

        /// <summary>Literal in MechJeb's code → this mod's key, per patched method.</summary>
        private static readonly Dictionary<string, Dictionary<string, string>> Swaps = new Dictionary<string, Dictionary<string, string>>
        {
            ["MuMech.MechJebModuleManeuverPlanner.WindowGUI"] = new Dictionary<string, string>
            {
                ["RCS Burn"] = "#LOC_MJTweaks_MJ_RcsBurn",
                ["Kill Rotation"] = "#LOC_MJTweaks_MJ_KillRotation",
                ["s"] = "#LOC_MJTweaks_MJ_Seconds",
            },
            ["MuMech.OperationGeneric.DoParametersGUI"] = new Dictionary<string, string>
            {
                ["Plan insertion burn"] = "#LOC_MJTweaks_MJ_PlanInsertion",
                ["Rendezvous"] = "#LOC_MJTweaks_MJ_Rendezvous",
                ["Transfer"] = "#LOC_MJTweaks_MJ_Transfer",
                ["sec"] = "#LOC_MJTweaks_MJ_Sec",
            },
            ["MuMech.OperationEccentricity.DoParametersGUI"] = new Dictionary<string, string>
            {
                ["New eccentricity:"] = "#LOC_MJTweaks_MJ_NewEcc",
            },
        };

        /// <summary>English names of MechJeb's window presets, in the order of its keys #MechJeb_WindowEd_Presetname1..12.</summary>
        private static readonly string[] PresetNames =
        {
            "Orbit Info", "Surface Info", "Vessel Info", "Delta-V Stats", "Ascent Stats", "Rendezvous Info", "Landing Info",
            "Target Orbit Info", "Stopwatch", "Surface Navigation", "Atmosphere Info", "Maneuver Node Info",
        };

        /// <summary>
        /// Literals the transpiler could not swap and the number it swapped, for the Transpile call running it: read and logged
        /// after Patch returns (Harmony runs transpilers again when another mod patches the same method later — the auto
        /// physics warp row does, on the planner — and those runs only touch these two, never the log).
        /// </summary>
        private static readonly List<string> Skipped = new List<string>();
        private static int _pending;

        private static int _swapped;

        /// <summary>Called from Loader.Start inside a try: a MechJeb without one of these classes throws here, before any patch.</summary>
        public static void Apply()
        {
            var harmony = new Harmony(HarmonyId);
            Transpile(harmony, typeof(MechJebModuleManeuverPlanner), "WindowGUI", new[] { typeof(int) });
            Transpile(harmony, typeof(OperationGeneric), "DoParametersGUI", null);
            Transpile(harmony, typeof(OperationEccentricity), "DoParametersGUI", null);
            Postfix(harmony, typeof(OperationEccentricity), "GetName", nameof(EccentricityName));
            Postfix(harmony, typeof(MechJebModuleInfoItems), "TargetEccentricity", nameof(TargetEccentricity));
            Postfix(harmony, typeof(MechJebModuleCustomInfoWindow), "GetName", nameof(PresetName));
            int total = Swaps.Values.Sum(d => d.Count);
            Log.Info($"MechJeb texts: {_swapped} of {total} strings in MechJeb's code go through the dictionary");
        }

        /// <summary>The method itself, not one inherited from a base class (that would patch every MechJeb window).</summary>
        private static MethodInfo Own(Type type, string name, Type[] args)
        {
            MethodInfo target = AccessTools.Method(type, name, args);
            if (target == null || target.DeclaringType != type)
                throw new MissingMethodException($"{type.Name}.{name} (own override)");
            return target;
        }

        private static void Transpile(Harmony harmony, Type type, string name, Type[] args)
        {
            try
            {
                MethodInfo target = Own(type, name, args);
                Skipped.Clear();
                _pending = 0;
                harmony.Patch(target, transpiler: new HarmonyMethod(typeof(MechJebTexts), nameof(Transpiler)));
                _swapped += _pending;
                foreach (string s in Skipped)
                    Log.Warning($"MechJeb texts: {s}");
            }
            catch (Exception e)
            {
                // Harmony invokes the transpiler by reflection: its own exception comes wrapped in TargetInvocationException.
                Log.Warning($"MechJeb texts: {type.Name}.{name} not patched, left in English: {e.InnerException ?? e}");
            }
        }

        private static void Postfix(Harmony harmony, Type type, string name, string ours)
        {
            try
            {
                harmony.Patch(Own(type, name, null), postfix: new HarmonyMethod(typeof(MechJebTexts), ours));
            }
            catch (Exception e)
            {
                Log.Warning($"MechJeb texts: {type.Name}.{name} not patched: {e.InnerException ?? e}");
            }
        }

        /// <summary>
        /// Each listed literal found exactly once, whose key the game's dictionary has, is replaced by the key followed by a
        /// call of <see cref="Text"/>; the ldstr keeps its labels, so branches into it still land on the string.
        /// </summary>
        private static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions, MethodBase original)
        {
            List<CodeInstruction> list = instructions.ToList();
            string id = original.DeclaringType?.FullName + "." + original.Name;
            if (!Swaps.TryGetValue(id, out Dictionary<string, string> keys))
            {
                Skipped.Add($"no strings listed for {id}");
                return list;
            }
            MethodInfo text = AccessTools.Method(typeof(MechJebTexts), nameof(Text));
            foreach (KeyValuePair<string, string> swap in keys)
            {
                if (!Localizer.TryGetStringByTag(swap.Value, out _))
                {
                    Skipped.Add($"no key {swap.Value} in the dictionary, \"{swap.Key}\" left in English");
                    continue;
                }
                List<int> at = Enumerable.Range(0, list.Count)
                    .Where(i => list[i].opcode == OpCodes.Ldstr && list[i].operand as string == swap.Key).ToList();
                if (at.Count != 1)
                {
                    Skipped.Add($"\"{swap.Key}\" found {at.Count} times in {id}, left in English");
                    continue;
                }
                list[at[0]].operand = swap.Value;
                list.Insert(at[0] + 1, new CodeInstruction(OpCodes.Call, text));
                _pending++;
            }
            return list;
        }

        public static string Text(string key) => Localizer.Format(key);

        private static void EccentricityName(ref string __result)
        {
            if (Localizer.TryGetStringByTag("#LOC_MJTweaks_MJ_ChangeEcc", out string name))
                __result = name;
        }

        /// <summary>
        /// MechJeb formats it with GuiUtils.TimeToDHMS (MechJebModuleInfoItems.TargetEccentricity): "0s". No try: a postfix
        /// runs only after the original returned, and the original read the same members.
        /// </summary>
        private static void TargetEccentricity(MechJebModuleInfoItems __instance, ref string __result)
        {
            MechJebModuleTargetController target = __instance.Core.Target;
            if (target.NormalTargetExists)
                __result = target.TargetOrbit.eccentricity.ToString("F3");
        }

        private static void PresetName(ref string __result)
        {
            int i = Array.IndexOf(PresetNames, __result);
            if (i >= 0 && Localizer.TryGetStringByTag("#MechJeb_WindowEd_Presetname" + (i + 1), out string name))
                __result = name;
        }
    }
}
