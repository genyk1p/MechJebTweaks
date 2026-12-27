using System;
using MuMech;
using MechJebTweaks.Recorder;
using UnityEngine;

namespace MechJebTweaks.Docking
{
    /// <summary>
    /// Keeps SAS target hold engaged on both vessels on request (docking window checkbox) and writes
    /// the docking lines of the window and the autopilot to KSP.log. The flight recording itself
    /// (status lines and events) moved to <see cref="FlightRecorder"/>.
    /// </summary>
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    public class DockingTelemetry : MonoBehaviour
    {
        /// <summary>Re-engage SAS target hold on both vessels whenever it drops (window checkbox).</summary>
        public static bool KeepTargetHold { get; private set; }

        /// <summary>The two vessels the checkbox was ticked for: it stayed on for any vessel with any target, and turned a rocket on the pad to the Mun.</summary>
        private static Guid _keepA, _keepB;

        /// <summary>The checkbox of the window: for this vessel and its target vessel.</summary>
        public static void Keep(bool on, Vessel vessel)
        {
            if (on == KeepTargetHold)
                return;
            Vessel other = vessel != null ? vessel.targetObject?.GetVessel() : null;
            KeepTargetHold = on && other != null;
            _keepA = vessel != null ? vessel.id : Guid.Empty;
            _keepB = other != null ? other.id : Guid.Empty;
        }

        private static bool Kept(Vessel vessel) => vessel != null && (vessel.id == _keepA || vessel.id == _keepB);

        private const float ReengageInterval = 0.5f;

        private float _nextReengage;

        private void OnEnable()
        {
            GameEvents.onPartCouple.Add(OnPartCouple);
        }

        private void OnDisable()
        {
            GameEvents.onPartCouple.Remove(OnPartCouple);
            KeepTargetHold = false;   // the scene is left
        }

        private void Update()
        {
            Vessel active = FlightGlobals.ActiveVessel;
            if (active == null || !KeepTargetHold || Time.unscaledTime < _nextReengage)
                return;

            _nextReengage = Time.unscaledTime + ReengageInterval;
            // another vessel, or another target than the pair's (none yet: the player has just come over to choose it)
            if (!Kept(active) || active.targetObject != null && !Kept(active.targetObject.GetVessel()))
            {
                Write("target hold keeping switched off: the pair is left");
                KeepTargetHold = false;
                return;
            }
            EngageTargetHold(active, "keep");
            Vessel other = active.targetObject?.GetVessel();
            if (other != null && other != active && other.loaded && !other.packed)
                EngageTargetHold(other, "keep");
        }

        /// <summary>
        /// Turns SAS on and selects target hold on a loaded vessel that has a target.
        /// Returns true if the mode had to be (re)selected.
        /// </summary>
        public static bool EngageTargetHold(Vessel vessel, string reason)
        {
            if (vessel == null || vessel.targetObject == null || vessel.Autopilot == null)
                return false;

            bool sasOn = vessel.ActionGroups[KSPActionGroup.SAS];
            if (sasOn && vessel.Autopilot.Mode == VesselAutopilot.AutopilotMode.Target)
                return false;

            VesselAutopilot.AutopilotMode previous = vessel.Autopilot.Mode;
            if (!sasOn)
                vessel.ActionGroups.SetGroup(KSPActionGroup.SAS, true);
            bool ok = vessel.Autopilot.SetMode(VesselAutopilot.AutopilotMode.Target);

            // Repeated every re-engage tick when the game refuses or something else takes SAS off: once a minute per vessel is enough.
            string key = vessel.id + (ok ? "+" : "-");
            if (!_lastHoldLog.TryGetValue(key, out float last) || Time.unscaledTime - last > 60f)
            {
                _lastHoldLog[key] = Time.unscaledTime;
                Write($"{reason}: target hold on {vessel.vesselName} " +
                      (ok ? $"engaged (was SAS {(sasOn ? previous.ToString() : "off")})" : "refused by KSP (no SAS level 3 or no target)"));
            }
            return ok;
        }

        private static readonly System.Collections.Generic.Dictionary<string, float> _lastHoldLog =
            new System.Collections.Generic.Dictionary<string, float>();

        /// <summary>Takes a vessel's attitude from its MechJeb (Smart A.S.S.): it has the last word after SAS, and with it on the nose never came to the target.</summary>
        public static void FreeAttitude(Vessel vessel)
        {
            MechJebCore core = vessel != null && vessel.loaded ? vessel.GetMasterMechJeb() : null;
            if (core?.Attitude == null || core.Attitude.Users.Count == 0)
                return;
            MechJebModuleSmartASS smart = core.GetComputerModule<MechJebModuleSmartASS>();
            if (smart != null)
                smart.target = MechJebModuleSmartASS.Target.OFF;
            core.Attitude.attitudeDeactivate();
            Write($"MechJeb's hold of the attitude of {vessel.vesselName} is off for the docking");
        }

        private void OnPartCouple(GameEvents.FromToAction<Part, Part> action)
        {
            // The docking is over: switch "keep target hold" off. Left on, it turned the station to
            // the next vessel the player merely selected as target. The flight recorder is a general
            // tool and stays as the player set it.
            if (KeepTargetHold)
                Write("docked: target hold keeping switched off");
            KeepTargetHold = false;
        }

        private static void Write(string message) => Log.Info("docking: " + message);

        /// <summary>Writes a docking line regardless of the recorder (window actions, autopilot events).</summary>
        public static void Note(string message) => Write(message);
    }
}
