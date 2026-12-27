using System;
using HarmonyLib;
using MechJebTweaks.Landing;
using MechJebTweaks.Rendezvous;
using MuMech;

namespace MechJebTweaks.PhysicsWarp
{
    /// <summary>
    /// While one of our autopilots has a node flown by MechJeb's node executor, the executor warps to it (Autowarp) and burns the main engine (not RCSOnly), whatever the player's
    /// ticks are: for the length of its calls only. Before 0.2.3 the autopilots changed Autowarp itself: it is a global setting MechJeb writes to its file, and a quickload or an
    /// exit in the middle left it on for every vessel. RCSOnly («RCS Burn» of MechJeb's planner) was not looked at: every burn went on RCS, and without RCS none ended.
    /// </summary>
    internal static class ExecutorForUs
    {
        private const string HarmonyId = "MechJebTweaks.ExecutorForUs";

        /// <summary>One of our autopilots waits for the executor.</summary>
        public static bool Ours(MechJebCore core) =>
            core != null && (core.GetComputerModule<LandingAutopilot>()?.FliesNode == true || core.GetComputerModule<SafeRendezvousAutopilot>()?.FliesNode == true);

        /// <summary>Does the executor warp to its node by itself.</summary>
        public static bool Autowarp(MechJebCore core) => core.Node.Autowarp || Ours(core);

        public static void Apply()
        {
            try
            {
                var harmony = new Harmony(HarmonyId);
                foreach (string name in new[] { nameof(MechJebModuleNodeExecutor.OnFixedUpdate), nameof(MechJebModuleNodeExecutor.Drive) })
                    harmony.Patch(AccessTools.DeclaredMethod(typeof(MechJebModuleNodeExecutor), name),
                        prefix: new HarmonyMethod(typeof(ExecutorForUs), nameof(Prefix)), finalizer: new HarmonyMethod(typeof(ExecutorForUs), nameof(Finalizer)));
                Log.Info("autopilots: patched MuMech.MechJebModuleNodeExecutor (warps to our nodes, burns them on the main engine)");
            }
            catch (Exception e)
            {
                Log.Error($"autopilots: MechJeb's «Auto-warp» and «RCS Burn» count for our nodes too, this MechJeb version is not supported: {e}");
            }
        }

        private static void Prefix(MechJebModuleNodeExecutor __instance, out bool[] __state)
        {
            __state = null;
            if (!Ours(__instance.Core))
                return;
            __state = new[] { __instance.Autowarp, __instance.RCSOnly };
            __instance.Autowarp = true;
            __instance.RCSOnly = false;
        }

        private static void Finalizer(MechJebModuleNodeExecutor __instance, bool[] __state)
        {
            if (__state == null)
                return;
            __instance.Autowarp = __state[0];
            __instance.RCSOnly = __state[1];
        }
    }
}
