using System;
using System.Collections.Generic;
using System.Reflection;
using HarmonyLib;
using KSP.Localization;
using MechJebTweaks.Landing;
using MechJebTweaks.PhysicsWarp;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.BurnTime
{
    /// <summary>
    /// MechJeb's «Execute next node» starts half of the burn time before the node and takes that time from its stage statistics (MechJebModuleNodeExecutor.BurnTime), which are not about
    /// the vessel as it is now: the statistics light every engine of the current stage, and drop at once a stage that no burning engine and no used tank is on. A vessel with two of
    /// its five ion engines on, carrying four satellites to be dropped later, was counted with five engines and without the satellites: 22 minutes instead of 1 h 54 min, and the
    /// burn of 3 km/s began an hour and a half late (2026-12-27, todo/mechjeb-burn-time-tz.md).
    ///
    /// While at least one engine is lit, the time is counted by the lit engines, their limiters and the mass the vessel has; past the end of their propellant — by MechJeb's stages, as
    /// before. No engine lit, or «RCS Burn» — MechJeb's own figure. The windows of MechJeb show the same time.
    /// </summary>
    internal static class BurnTimePatch
    {
        private const string HarmonyId = "MechJebTweaks.BurnTime";
        /// <summary>The engines and their propellant are looked over this often, real seconds.</summary>
        private const float LookSeconds = 0.5f;
        /// <summary>A burn that begins later than this after its right start is told of, seconds.</summary>
        private const double LateSeconds = 60;
        /// <summary>Less than this share of the maneuver left: it has been burnt in part, the right start of the rest is in the past by itself.</summary>
        private const double WholeShare = 0.99;

        private delegate double BurnTimeCall(MechJebModuleNodeExecutor node, double dv, out double half, out double spoolup);

        private static BurnTimeCall _burnTime;
        private static AccessTools.FieldRef<MechJebModuleNodeExecutor, double> _ignitionUT;
        /// <summary>MechJeb's own figure is being asked for from inside the patch.</summary>
        private static bool _inside;
        private static bool _errorLogged;

        private static Vessel _vessel;
        private static float _lookedAt = -100;
        private static bool _lit;
        private static double _exhaust, _flow, _fuelSeconds;
        private static double _loggedAt = -1;

        public static void Apply()
        {
            try
            {
                MethodInfo time = AccessTools.DeclaredMethod(typeof(MechJebModuleNodeExecutor), "BurnTime");
                _burnTime = AccessTools.MethodDelegate<BurnTimeCall>(time);
                _ignitionUT = AccessTools.FieldRefAccess<MechJebModuleNodeExecutor, double>("_ignitionUT");
                var harmony = new Harmony(HarmonyId);
                harmony.Patch(time, postfix: new HarmonyMethod(typeof(BurnTimePatch), nameof(TimePostfix)));
                harmony.Patch(AccessTools.DeclaredMethod(typeof(MechJebModuleNodeExecutor), nameof(MechJebModuleNodeExecutor.OnFixedUpdate)),
                    prefix: new HarmonyMethod(typeof(BurnTimePatch), nameof(UpdatePrefix)), postfix: new HarmonyMethod(typeof(BurnTimePatch), nameof(UpdatePostfix)));
                Log.Info("burn time: patched MuMech.MechJebModuleNodeExecutor (counted by the lit engines and the mass of the vessel)");
            }
            catch (Exception e)
            {
                Log.Error($"burn time not patched, this MechJeb version is not supported: {e}");
            }
        }

        private static void TimePostfix(MechJebModuleNodeExecutor __instance, double dv, ref double halfBurnTime, double spoolupTime, ref double __result)
        {
            if (_inside || dv <= 0 || __instance.RCSOnly)
                return;
            try
            {
                Vessel vessel = __instance.Vessel;
                VesselState state = __instance.VesselState;
                Look(vessel);
                // MechJeb's figure for the ignited engines: with their limiters, the pressure here and the thrust cap of KSPIE's nozzles
                double thrust = state.limitedMaxThrustAccel * state.mass;
                if (!_lit || !(thrust > 0) || !(state.mass > 0))
                    return;
                double flow = thrust / _exhaust;
                // the thrust may be less than the engines tell of themselves (a limiter of MechJeb, the thrust cap): then they drink less as well, and the propellant lasts longer
                double fuelSeconds = _fuelSeconds * _flow / flow;
                double mechjeb = halfBurnTime;
                double Staged(double x) => Raw(__instance, x);
                double whole = BurnMath.Burn(dv, state.mass, thrust, flow, fuelSeconds, Staged);
                double half = BurnMath.Burn(dv / 2, state.mass, thrust, flow, fuelSeconds, Staged);
                if (double.IsNaN(whole) || double.IsInfinity(whole) || double.IsNaN(half) || double.IsInfinity(half))
                    return;
                __result = whole + spoolupTime;
                halfBurnTime = half + spoolupTime;
                if (__instance.Enabled && __instance.State != MechJebModuleNodeExecutor.States.BURN && Math.Abs(halfBurnTime - _loggedAt) > 0.05 * halfBurnTime)
                {
                    _loggedAt = halfBurnTime;
                    Log.Info($"burn time: {dv:F1} m/s on {vessel.vesselName}, {thrust:F1} kN, {state.mass:F2} t, propellant for {fuelSeconds:F0} s: half of the burn takes {halfBurnTime:F0} s, " +
                             $"MechJeb's own figure is {mechjeb:F0} s");
                }
            }
            catch (Exception e)
            {
                // runs every physics frame while a node is flown: MechJeb's figure stays, the reason is said once
                if (!_errorLogged)
                    Log.Error($"burn time failed, MechJeb's own figure is used: {e}");
                _errorLogged = true;
            }
        }

        /// <summary>MechJeb's own time for so many m/s, without the spool-up.</summary>
        private static double Raw(MechJebModuleNodeExecutor node, double dv)
        {
            _inside = true;
            try
            {
                double time = _burnTime(node, dv, out _, out double spoolup);
                return time - spoolup;
            }
            finally
            {
                _inside = false;
            }
        }

        /// <summary>The lit engines of the vessel: their common exhaust speed, what they drink at full throttle by their own figures, and how long the propellant lasts so.</summary>
        private static void Look(Vessel vessel)
        {
            if (vessel == _vessel && Time.realtimeSinceStartup - _lookedAt < LookSeconds)
                return;
            _vessel = vessel;
            _lookedAt = Time.realtimeSinceStartup;
            _lit = false;
            double thrust = 0, flow = 0;
            var draws = new List<BurnMath.Draw>();
            foreach (Part part in vessel.parts)
                foreach (PartModule module in part.Modules)
                {
                    if (!(module is ModuleEngines e) || !e.EngineIgnited || !e.isEnabled || e.flameout || !e.isOperational)
                        continue;
                    double full = (e.minFuelFlow + (e.maxFuelFlow - e.minFuelFlow) * e.thrustPercentage / 100) * e.flowMultiplier;
                    double isp = e.atmosphereCurve.Evaluate((float)part.staticPressureAtm);
                    if (!(full > 0) || !(isp > 0))
                        continue;
                    thrust += full * isp * e.g;
                    flow += full;
                    AddDraws(draws, part, e, full);
                }
            if (!(flow > 0))
                return;
            _lit = true;
            _exhaust = thrust / flow;
            _flow = flow;
            _fuelSeconds = BurnMath.FuelSeconds(draws);
        }

        /// <summary>What the engine takes from the tanks. The charge weighs nothing and is not counted (it is made on the way), nor is the air of the intakes.</summary>
        private static void AddDraws(List<BurnMath.Draw> draws, Part part, ModuleEngines e, double flow)
        {
            foreach (Propellant p in e.propellants)
            {
                if (p.resourceDef == null || !(p.resourceDef.density > 0) || p.name.StartsWith("Intake") || !(e.mixtureDensity > 0))
                    continue;
                var tanks = new Dictionary<int, double>();
                switch (p.GetFlowMode())
                {
                    case ResourceFlowMode.NO_FLOW:
                        AddTank(tanks, part, p.id);
                        break;
                    case ResourceFlowMode.STACK_PRIORITY_SEARCH:
                    case ResourceFlowMode.STAGE_STACK_FLOW:
                    case ResourceFlowMode.STAGE_STACK_FLOW_BALANCE:
                        foreach (Part tank in part.crossfeedPartSet.GetParts())
                            AddTank(tanks, tank, p.id);
                        break;
                    default:
                        foreach (Part tank in part.vessel.parts)
                            AddTank(tanks, tank, p.id);
                        break;
                }
                draws.Add(new BurnMath.Draw { Resource = p.id, PerSecond = flow / e.mixtureDensity * p.ratio, Tanks = tanks });
            }
        }

        private static void AddTank(Dictionary<int, double> tanks, Part part, int resource)
        {
            PartResource r = part.Resources.Get(resource);
            if (r != null && r.flowState && r.amount > 0)
                tanks[part.GetInstanceID()] = r.amount;
        }

        // ---- a burn begun too late

        private static void UpdatePrefix(MechJebModuleNodeExecutor __instance, out bool __state) => __state = __instance.State != MechJebModuleNodeExecutor.States.BURN;

        private static void UpdatePostfix(MechJebModuleNodeExecutor __instance, bool __state)
        {
            if (!__state || __instance.State != MechJebModuleNodeExecutor.States.BURN || __instance.RCSOnly || ExecutorForUs.Ours(__instance.Core))
                return;
            double late = __instance.VesselState.time - _ignitionUT(__instance);
            List<ManeuverNode> nodes = __instance.Vessel.patchedConicSolver?.maneuverNodes;
            if (!(late > LateSeconds) || nodes == null || nodes.Count == 0)
                return;
            if (nodes[0].GetBurnVector(__instance.Vessel.orbit).magnitude < WholeShare * nodes[0].DeltaV.magnitude)
                return;
            ScreenMessages.PostScreenMessage(Localizer.Format("#LOC_MJTweaks_BT_Late", KSPUtil.PrintTime(late, 2, false)), 15f, ScreenMessageStyle.UPPER_CENTER);
            Log.Info($"burn time: the burn of {__instance.Vessel.vesselName} begins {late:F0} s after its right start");
        }
    }
}
