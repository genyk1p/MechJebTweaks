using System;
using HarmonyLib;
using MuMech;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// While the landing autopilot, or the safe rendezvous in its braking burn, has the throttle, MechJeb's thrust limiters are off (for the rendezvous all but the guard of overheating engines) for the length of its Drive call: the ascent's would hold the braking back
    /// (2026-10-18: the acceleration limit cut the throttle to 0.235). Before 0.2.3 the autopilot switched the settings themselves off and back on: they are
    /// MechJeb's global ones, and a quickload in the middle of a landing (or any MechJeb window opened then) wrote them off for every vessel for good.
    /// </summary>
    internal static class LimitersPatch
    {
        private const string HarmonyId = "MechJebTweaks.LandingLimiters";

        public static void Apply()
        {
            try
            {
                new Harmony(HarmonyId).Patch(AccessTools.Method(typeof(MechJebModuleThrustController), nameof(MechJebModuleThrustController.Drive)),
                    prefix: new HarmonyMethod(typeof(LimitersPatch), nameof(Prefix)),
                    finalizer: new HarmonyMethod(typeof(LimitersPatch), nameof(Finalizer)));
                Log.Info("landing autopilot: patched MuMech.MechJebModuleThrustController.Drive (its limiters wait while the autopilot brakes)");
            }
            catch (Exception e)
            {
                Log.Error($"landing autopilot: MechJeb's thrust limiters stay on during a landing, this MechJeb version is not supported: {e}");
            }
        }

        private static void Prefix(MechJebModuleThrustController __instance, out bool[] __state)
        {
            __state = null;
            bool landing = __instance.Core?.GetComputerModule<LandingAutopilot>()?.LeadsThrottle == true;
            if (!landing && __instance.Core?.GetComputerModule<Rendezvous.SafeRendezvousAutopilot>()?.LeadsThrottle != true)
                return;
            __state = new[]
            {
                __instance.LimitAcceleration, __instance.LimitDynamicPressure, __instance.LimitThrottle, __instance.LimitToTerminalVelocity,
                __instance.LimitToPreventOverheats
            };
            __instance.LimitAcceleration = __instance.LimitDynamicPressure = __instance.LimitThrottle = __instance.LimitToTerminalVelocity = false;
            // a landing cannot wait for an engine to cool; a vessel that passes its station can come back, one that lost its engine cannot
            if (landing)
                __instance.LimitToPreventOverheats = false;
        }

        private static void Finalizer(MechJebModuleThrustController __instance, bool[] __state)
        {
            if (__state == null)
                return;
            __instance.LimitAcceleration = __state[0];
            __instance.LimitDynamicPressure = __state[1];
            __instance.LimitThrottle = __state[2];
            __instance.LimitToTerminalVelocity = __state[3];
            __instance.LimitToPreventOverheats = __state[4];
        }
    }
}
