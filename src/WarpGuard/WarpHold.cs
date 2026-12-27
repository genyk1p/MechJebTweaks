using KSP.Localization;
using MechJebTweaks.Docking;
using MechJebTweaks.Landing;
using MechJebTweaks.Rendezvous;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.WarpGuard
{
    /// <summary>
    /// ТП-К53: an event has stopped time (an autopause of Homestead, the stock alarm clock). MechJeb asks for its warp every tick and had it back in two seconds, and a department
    /// stood idle for months. So neither MechJeb nor our autopilots raise the warp until the player raises it, or until nothing flies the vessel any more (a new start is free).
    /// <see cref="Stopped"/> is called by name by other mods: keep the class and the method public.
    /// </summary>
    public static class WarpHold
    {
        public static bool On { get; private set; }

        /// <summary>An event has stopped time, or would have. Nothing to hold when no autopilot flies the active vessel.</summary>
        public static void Stopped(string by)
        {
            if (On || !Flying(FlightGlobals.ActiveVessel))
                return;
            On = true;
            Log.Info($"time was stopped by {by}: MechJeb and the autopilots leave it so until the player speeds it up");
            ScreenMessages.PostScreenMessage(Localizer.Format("#LOC_MJTweaks_WarpHeld"), 10f, ScreenMessageStyle.UPPER_CENTER);
        }

        internal static void Tick(Vessel vessel)
        {
            if (On && !Flying(vessel))
                Release("nothing flies the vessel any more");
        }

        /// <summary>The rate has changed. Up, while MechJeb and we do not raise it: that is the player.</summary>
        internal static void OnRate()
        {
            if (On && TimeWarp.CurrentRateIndex > 0)
                Release("the player has sped time up");
        }

        internal static void Release(string why)
        {
            if (!On)
                return;
            On = false;
            Log.Info($"time hold released: {why}");
        }

        /// <summary>Why nothing goes on, under the state of an autopilot.</summary>
        internal static void Draw()
        {
            if (!On)
                return;
            if (_style == null)
                _style = new GUIStyle(GUI.skin.label) { wordWrap = true, normal = { textColor = new Color(1f, 0.85f, 0.35f) } };
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_WarpHeld"), _style);
        }

        private static GUIStyle _style;

        private static bool Flying(Vessel vessel)
        {
            MechJebCore core = vessel != null && vessel.loaded ? vessel.GetMasterMechJeb() : null;
            if (core == null)
                return false;
            return core.Node?.Enabled == true || core.Warp?.warpToUT > 0
                || Runs<MechJebModuleAscentBaseAutopilot>(core) || Runs<MechJebModuleLandingAutopilot>(core) || Runs<MechJebModuleRendezvousAutopilot>(core)
                || Runs<SafeRendezvousAutopilot>(core) || Runs<DockingAutopilot>(core) || Runs<LandingAutopilot>(core);
        }

        private static bool Runs<T>(MechJebCore core) where T : ComputerModule
        {
            foreach (T module in core.GetComputerModules<T>())
                if (module.Enabled)
                    return true;
            return false;
        }
    }
}
