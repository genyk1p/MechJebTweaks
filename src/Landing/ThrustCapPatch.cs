using System;
using System.Collections.Generic;
using System.Reflection;
using System.Runtime.CompilerServices;
using HarmonyLib;
using MuMech;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// MechJeb takes an engine's available thrust the way the game computes thrust: maxFuelFlow × Isp at the
    /// current pressure × g, scaled by the thrust limiter. Exact for engines whose thrust is proportional to the
    /// throttle. KSP Interstellar Extended thermal nozzles (ThermalEngineController) rewrite maxFuelFlow and Isp
    /// every physics frame from the reactor state, so that product depends on the current throttle: for the
    /// Lightbulb MechJeb saw 438 kN at throttle 0, 308 kN at 5% and 175 kN (the real full thrust) at 100%.
    /// With MechJeb's "minimum throttle 5%" during the coast, the landing autopilot planned the deceleration burn
    /// for 308 kN, started it far too late and crashed.
    ///
    /// The fix only touches engines on parts with one of Settings.ThrustCapModules. While such an engine runs at
    /// full throttle the fix measures its thrust; afterwards MechJeb sees exactly that, at any throttle. The fix
    /// sets the thrust, not the fuel flow: at low throttle KSPIE raises the flow and lowers Isp, and capping the
    /// flow alone left MechJeb at 102 kN (the second Mun landing came down 22 km short). In an atmosphere KSPIE
    /// takes its own pressureThreshold (exit area × static pressure, kN) off the vacuum thrust, and so does the fix.
    /// Before the first full-throttle run the part's passport thrust is a cap only.
    /// The engine's own maxFuelFlow is changed only for the duration of MechJeb's call and restored right after.
    /// </summary>
    internal static class ThrustCapPatch
    {
        private const string HarmonyId = "MechJebTweaks.ThrustCap";

        /// <summary>The fix leaves the engine alone below this share of the wanted thrust (reactor off, no fuel).</summary>
        private const double MinShareToScale = 0.01;

        private class Memory
        {
            public bool Checked;
            public PartModule Controller;
            public BaseField Threshold;
            public FieldInfo JetMode;
            public bool? LastJet;
            public float PassportThrust;
            public double LearnedVacuumThrust;
            /// <summary>The propellants the engine had at the last look: the thrust of a nozzle on another one is another (Hydrolox 3.2 times hydrogen).</summary>
            public string FirstPropellant, LastPropellant;
            public int Propellants;
            public bool CapLogged;
        }

        private static readonly ConditionalWeakTable<ModuleEngines, Memory> Engines = new ConditionalWeakTable<ModuleEngines, Memory>();

        private static ModuleEngines _restoreEngine;
        private static float _restoreFlow;
        private static bool _errorLogged;

        public static void Apply()
        {
            try
            {
                MethodInfo target = AccessTools.Method(typeof(VesselState.EngineInfo), nameof(VesselState.EngineInfo.AddNewEngine));
                new Harmony(HarmonyId).Patch(target,
                    prefix: new HarmonyMethod(typeof(ThrustCapPatch), nameof(Prefix)),
                    finalizer: new HarmonyMethod(typeof(ThrustCapPatch), nameof(Finalizer)));
                Log.Info($"patched MuMech.VesselState.EngineInfo.AddNewEngine (thrust cap for {string.Join(", ", Settings.ThrustCapModules)})");
            }
            catch (Exception e)
            {
                Log.Error($"thrust cap not installed, this MechJeb version is not supported: {e}");
            }
        }

        private static void Prefix(ModuleEngines e)
        {
            _restoreEngine = null;
            try
            {
                if (e == null || e.part == null)
                    return;
                Memory memory = Engines.GetValue(e, _ => new Memory());
                if (!memory.Checked)
                    Inspect(e, memory);
                if (memory.Controller == null)
                    return;

                // Air-breathing mode: thrust grows several times with speed (velocity curve) and is exactly
                // throttle × MechJeb's own figure, so MechJeb is right and neither the passport (a rocket-mode
                // figure) nor a measurement from another speed may cap it. Measured 2026-10-18 on the Phoenix:
                // the 490 kN passport cap held MechJeb at 32.7 m/s² while the engines could give 120.
                bool jet = IsJetMode(memory);
                if (memory.LastJet != jet)
                {
                    memory.LastJet = jet;
                    Log.Info($"thrust cap: {e.part.partInfo?.title} on {e.vessel?.vesselName}: " +
                             (jet ? "air-breathing mode, cap off" : "rocket mode, cap on"));
                }
                if (jet)
                    return;

                float flow = e.maxFuelFlow;
                if (!(flow > 0))
                    return;

                // What MechJeb is about to compute (its Isp is the curve at the current pressure; KSPIE's curve is flat).
                double isp = e.atmosphereCurve.Evaluate((float)e.part.staticPressureAtm);
                double estimate = flow * e.flowMultiplier * isp * e.g;
                if (!(estimate > 0))
                    return;
                double threshold = PressureThreshold(memory);
                ForgetOldPropellant(e, memory);

                if (e.isOperational && !e.flameout && e.finalThrust > 0 && e.currentThrottle >= Settings.ThrustCapLearnThrottle
                    && e.vessel != null && !e.vessel.packed)
                    Learn(e, memory, estimate + threshold);

                double wanted;
                string source;
                if (memory.LearnedVacuumThrust > 0)
                {
                    wanted = Math.Max(memory.LearnedVacuumThrust - threshold, 0);
                    source = "measured at full throttle";
                }
                else if (memory.PassportThrust > 0)
                {
                    wanted = Math.Min(estimate, Math.Max(memory.PassportThrust - threshold, 0));
                    source = "passport thrust, not yet measured";
                }
                else
                    return;

                if (estimate < MinShareToScale * wanted || Math.Abs(wanted - estimate) < 1e-3 * wanted)
                    return;

                _restoreEngine = e;
                _restoreFlow = flow;
                e.maxFuelFlow = (float)(flow * wanted / estimate);

                if (!memory.CapLogged)
                {
                    memory.CapLogged = true;
                    Log.Info($"thrust cap: {e.part.partInfo?.title} on {e.vessel?.vesselName}: MechJeb would see {estimate:F1} kN " +
                             $"at throttle {e.currentThrottle:F2}, set to {wanted:F1} kN ({source})");
                }
            }
            catch (Exception ex)
            {
                // Never break MechJeb's vessel state because of the fix; runs every physics frame, so log once.
                if (!_errorLogged)
                    Log.Error($"thrust cap failed: {ex}");
                _errorLogged = true;
            }
        }

        private static void Finalizer()
        {
            if (_restoreEngine != null)
            {
                _restoreEngine.maxFuelFlow = _restoreFlow;
                _restoreEngine = null;
            }
        }

        private static void Inspect(ModuleEngines e, Memory memory)
        {
            memory.Checked = true;
            foreach (string name in Settings.ThrustCapModules)
                if (e.part.Modules.Contains(name))
                {
                    memory.Controller = e.part.Modules[name];
                    break;
                }
            if (memory.Controller == null)
                return;
            memory.Threshold = memory.Controller.Fields["pressureThreshold"];
            memory.JetMode = AccessTools.Field(memory.Controller.GetType(), "_currentPropellantIsJet");
            if (memory.JetMode == null || memory.JetMode.FieldType != typeof(bool))
            {
                memory.JetMode = null;
                Log.Warning($"thrust cap: no _currentPropellantIsJet in {memory.Controller.GetType().Name}, air-breathing mode not recognised");
            }

            Part prefab = e.part.partInfo?.partPrefab;
            int index = e.part.Modules.IndexOf(e);
            if (prefab != null && index >= 0 && index < prefab.Modules.Count && prefab.Modules[index] is ModuleEngines passport)
                memory.PassportThrust = passport.maxThrust;
            Log.Info($"thrust cap: watching {e.part.partInfo?.title} ({e.engineID}) on {e.vessel?.vesselName}, passport thrust {memory.PassportThrust:F1} kN" +
                     (memory.Threshold == null ? ", no pressureThreshold field (atmosphere not accounted)" : string.Empty));
        }

        /// <summary>For the flight recorder: what the fix knows about an engine, or null if it does not touch it.</summary>
        public static string Describe(ModuleEngines e)
        {
            if (e == null || !Engines.TryGetValue(e, out Memory memory) || memory.Controller == null)
                return null;
            return $"cap learned={memory.LearnedVacuumThrust:F1} passport={memory.PassportThrust:F1} pthr={PressureThreshold(memory):F1}kN";
        }

        /// <summary>True while the KSPIE nozzle burns intake air (its own flag, switched with the propellant).</summary>
        private static bool IsJetMode(Memory memory) =>
            memory.JetMode != null && memory.JetMode.GetValue(memory.Controller) is bool jet && jet;

        /// <summary>KSPIE's thrust loss to the outside pressure, kN (0 in vacuum or when unknown).</summary>
        private static double PressureThreshold(Memory memory)
        {
            if (memory.Threshold == null)
                return 0;
            object value = memory.Threshold.GetValue(memory.Controller);
            double threshold = value is double d ? d : value is float f ? f : 0;
            return threshold > 0 && !double.IsInfinity(threshold) ? threshold : 0;
        }

        /// <summary>Another propellant than the thrust was measured on: the measurement goes, the passport holds until the next full throttle.</summary>
        private static void ForgetOldPropellant(ModuleEngines e, Memory memory)
        {
            List<Propellant> now = e.propellants;
            if (now == null || now.Count == 0)
                return;
            string first = now[0].name, last = now[now.Count - 1].name;
            if (memory.Propellants == now.Count && memory.FirstPropellant == first && memory.LastPropellant == last)
                return;
            bool changed = memory.Propellants > 0;
            memory.Propellants = now.Count;
            memory.FirstPropellant = first;
            memory.LastPropellant = last;
            if (!changed || !(memory.LearnedVacuumThrust > 0))
                return;
            Log.Info($"thrust cap: {e.part.partInfo?.title} on {e.vessel?.vesselName}: propellant changed to {first}{(now.Count > 1 ? " + " + last : "")}, " +
                     $"the {memory.LearnedVacuumThrust:F1} kN measured before are forgotten");
            memory.LearnedVacuumThrust = 0;
            memory.CapLogged = false;
        }

        private static void Learn(ModuleEngines e, Memory memory, double vacuumThrust)
        {
            double previous = memory.LearnedVacuumThrust;
            memory.LearnedVacuumThrust = vacuumThrust;
            if (previous <= 0 || Math.Abs(vacuumThrust - previous) > 0.05 * previous)
                Log.Info($"thrust cap: {e.part.partInfo?.title} on {e.vessel?.vesselName} measured at throttle {e.currentThrottle:F2}: " +
                         $"full thrust {vacuumThrust:F1} kN in vacuum ({e.part.staticPressureAtm:F3} atm now)");
        }
    }
}
