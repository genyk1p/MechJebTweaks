using MechJebTweaks.WarpGuard;
using UnityEngine;

namespace MechJebTweaks
{
    /// <summary>Loads settings and installs the Harmony patch once the game database is ready.</summary>
    [KSPAddon(KSPAddon.Startup.MainMenu, true)]
    public class Loader : MonoBehaviour
    {
        private void Start()
        {
            Settings.Load();
            Unlock.Unlocks.Read();
            TechTreeFeatures.Apply();

            WarpPatch.Apply();   // also for WarpHold
            if (!Settings.WarpGuardEnabled)
                Log.Info("warp guard disabled in Settings.cfg");

            if (Settings.LandingWarpEnabled)
                Landing.LandingWarpPatch.Apply();
            else
                Log.Info("landing warp fix disabled in Settings.cfg");

            if (Settings.ThrustCapEnabled)
                Landing.ThrustCapPatch.Apply();
            else
                Log.Info("thrust cap disabled in Settings.cfg");

            if (Settings.BurnTimeEnabled)
                BurnTime.BurnTimePatch.Apply();
            else
                Log.Info("burn time by the lit engines disabled in Settings.cfg");

            Landing.LimitersPatch.Apply();
            PhysicsWarp.ExecutorForUs.Apply();
            Ascent.OverheatGuard.Apply();
            Ascent.AscentProfiles.Apply();
            Ascent.AscentRanges.Apply();
            Ascent.RadiatorControl.Apply();
            Ascent.AscentUnlock.Apply();
            Ascent.CircularizeInclination.Apply();
            try
            {
                Texts.MechJebTexts.Apply();
            }
            catch (System.Exception e)
            {
                // a MechJeb without one of the patched classes throws on entering Apply; the warp row below must still go in
                Log.Warning($"MechJeb texts not patched, this MechJeb version is not supported: {e}");
            }

            try
            {
                PhysicsWarp.AutowarpRowPatch.Apply();
            }
            catch (System.Exception e)
            {
                Log.Warning($"auto physics warp: no row in MechJeb's windows: {e}");
            }
        }
    }

    /// <summary>Samples the active vessel's engines every physics frame while in flight.</summary>
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    public class FlightMonitor : MonoBehaviour
    {
        private void OnEnable()
        {
            GameEvents.onVesselWasModified.Add(OnVesselEvent);
            GameEvents.onVesselChange.Add(OnVesselEvent);
            GameEvents.onStageActivate.Add(OnStage);
            GameEvents.onTimeWarpRateChanged.Add(OnRate);
            GameEvents.onAlarmTriggered.Add(OnAlarm);
            ThrustTracker.Invalidate();
        }

        private void OnDisable()
        {
            GameEvents.onVesselWasModified.Remove(OnVesselEvent);
            GameEvents.onVesselChange.Remove(OnVesselEvent);
            GameEvents.onStageActivate.Remove(OnStage);
            GameEvents.onTimeWarpRateChanged.Remove(OnRate);
            GameEvents.onAlarmTriggered.Remove(OnAlarm);
            WarpHold.Release("leaving the flight scene");
            Ascent.RangeRunner.Restore("leaving the flight scene");
            Ascent.AscentRanges.SaveIfDirty(true);
        }

        private void FixedUpdate()
        {
            if (Settings.WarpGuardEnabled)
                ThrustTracker.Sample(FlightGlobals.ActiveVessel);
            WarpHold.Tick(FlightGlobals.ActiveVessel);
            Ascent.RangeRunner.Tick(FlightGlobals.ActiveVessel);
            Ascent.RadiatorControl.Tick(FlightGlobals.ActiveVessel);
        }

        private void OnRate() => WarpHold.OnRate();

        private void OnAlarm(AlarmTypeBase alarm)
        {
            if (alarm != null && (alarm.HaltWarp || alarm.PauseGame))
                WarpHold.Stopped($"the alarm \"{alarm.title}\"");
        }

        private void OnVesselEvent(Vessel vessel) => ThrustTracker.Invalidate();

        // GameEvents keeps the handler's target: a static method (no target) throws NullReferenceException in EventData.Add
        // (seen in KSP.log at every flight scene load) and the stage event was never subscribed — an instance method wraps it.
        private void OnStage(int stage) => Ascent.RangeRunner.OnStage(stage);
    }
}
