using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using HarmonyLib;
using KSP.Localization;
using MuMech;

namespace MechJebTweaks.Ascent
{
    /// <summary>
    /// The circularization node of MechJeb's classic ascent (MechJebModuleAscentBaseAutopilot.DriveCircularizationBurn)
    /// folds an inclination fix into the burn: OrbitalManeuverCalculator.DeltaVToChangeInclination(orbit, apoapsis time,
    /// DesiredInclination), then circularizes the orbit that fix gives. MechJeb reads the sign of an inclination as the
    /// way the vessel goes (+ northward, − southward; its author keeps that on purpose, MuMech/MechJeb2#2376), so +90
    /// asks the velocity at the apoapsis to point north. A polar ascent goes north from the pad; when its apoapsis comes
    /// after the pole the vessel moves south there, the "fix" turned the velocity round and the node pointed against
    /// the motion (the player's polar ascent to 390 km, 2026-11-22). Near the highest latitude of the orbit a small
    /// inclination error also asks for a large turn of the velocity (a turn about the radius there hardly changes the
    /// inclination), so the node pointed sideways.
    ///
    /// The call in that method is swapped (transpiler) for <see cref="Correction"/>: the cheaper of +i and −i (the same
    /// choice MechJeb makes for the launch heading, Simple.DeltaVForLaunchInclination), and no fix at all when it would
    /// turn the horizontal velocity by more than <see cref="TurnPerError"/> × the inclination error +
    /// <see cref="TurnAllowance"/>: the apoapsis is then a poor place for this plane change (about 60° or more from the
    /// equator crossing), the node stays a plain circularization and the error is left whatever its size — a burn at the
    /// equator crossing fixes it far cheaper; above <see cref="ShownError"/> the player is told on screen. The maneuver
    /// planner's "change inclination" calls the same MechJeb function and keeps MechJeb's meaning of the sign.
    /// </summary>
    internal static class CircularizeInclination
    {
        private const string HarmonyId = "MechJebTweaks.CircularizeInclination";

        /// <summary>
        /// A turn about the radius changes the inclination by at most the turn itself (at the equator crossing) and by
        /// less elsewhere; a turn more than twice the error means the apoapsis is more than ~60° from the crossing.
        /// </summary>
        private const double TurnPerError = 2.0;

        /// <summary>A turn this small is cheap anywhere (0.5° of 3.5 km/s, JNSQ's low orbit, is 31 m/s across, a few m/s on the burn), deg.</summary>
        private const double TurnAllowance = 0.5;

        /// <summary>A left-out fix of a larger error is also told on screen (a warning in the log), deg.</summary>
        private const double ShownError = 0.5;

        public static void Apply()
        {
            try
            {
                MethodInfo target = AccessTools.Method(typeof(MechJebModuleAscentBaseAutopilot), "DriveCircularizationBurn");
                if (target == null)
                    throw new MissingMethodException("MechJebModuleAscentBaseAutopilot.DriveCircularizationBurn");
                new Harmony(HarmonyId).Patch(target, transpiler: new HarmonyMethod(typeof(CircularizeInclination), nameof(Transpiler)));
                Log.Info("circularization: the inclination fix takes the way the vessel goes and is left out where it would turn the velocity far");
            }
            catch (Exception e)
            {
                // Harmony invokes the transpiler by reflection: its own exception comes wrapped in TargetInvocationException.
                Log.Warning($"circularization inclination fix not installed, this MechJeb version is not supported: {(e.InnerException ?? e).Message}");
            }
        }

        /// <summary>Swaps the one call of DeltaVToChangeInclination; any other count throws and the patch is not applied.</summary>
        private static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
        {
            MethodInfo original = AccessTools.Method(typeof(OrbitalManeuverCalculator),
                nameof(OrbitalManeuverCalculator.DeltaVToChangeInclination), new[] { typeof(Orbit), typeof(double), typeof(double) });
            MethodInfo ours = AccessTools.Method(typeof(CircularizeInclination), nameof(Correction));
            if (original == null || ours == null)
                throw new MissingMethodException("OrbitalManeuverCalculator.DeltaVToChangeInclination(Orbit, double, double)");

            List<CodeInstruction> list = instructions.ToList();
            int found = 0;
            foreach (CodeInstruction ci in list)
            {
                if (!ci.Calls(original))
                    continue;
                ci.operand = ours;
                found++;
            }
            if (found != 1)
                throw new InvalidOperationException($"expected one DeltaVToChangeInclination call in DriveCircularizationBurn, found {found}");
            return list;
        }

        /// <summary>
        /// The inclination part of the circularization node, world frame like MechJeb's (added to the velocity of
        /// <c>o</c> at <c>ut</c>); zero when the fix is left out. Never throws: on an error (or a value that is not a
        /// number) the fix is left out too, so the node is a plain circularization — MechJeb's own fix is not used as the
        /// fallback, it is the very node that can point against the motion.
        /// </summary>
        public static Vector3d Correction(Orbit o, double ut, double newInclination)
        {
            try
            {
                Vector3d asked = OrbitalManeuverCalculator.DeltaVToChangeInclination(o, ut, newInclination);
                Vector3d other = OrbitalManeuverCalculator.DeltaVToChangeInclination(o, ut, -newInclination);
                // KSP's Vector3d.Angle normalizes a NaN vector to zero and answers 90°, so the inputs are checked, not the angle.
                if (!Finite(asked) || !Finite(other) || double.IsNaN(o.inclination) || double.IsNaN(newInclination))
                    throw new ArithmeticException($"not a number: +i {asked}, -i {other}, inclination {o.inclination}, asked {newInclination}");
                bool flipped = other.magnitude < asked.magnitude;
                Vector3d dv = flipped ? other : asked;

                Vector3d r = o.WorldBCIPositionAtUT(ut);
                Vector3d v = o.WorldOrbitalVelocityAtUT(ut);
                double turn = Vector3d.Angle(Vector3d.Exclude(r, v), Vector3d.Exclude(r, v + dv));
                double error = Math.Abs(o.inclination - Math.Abs(newInclination));
                double limit = TurnPerError * error + TurnAllowance;

                string sign = flipped ? $"{-newInclination:0.###}° (the vessel goes the other way there)" : $"{newInclination:0.###}°";
                if (turn > limit)
                {
                    string line = $"circularization: inclination {o.inclination:0.####}° kept, the fix to {sign} would turn the velocity " +
                                  $"{turn:0.##}° ({dv.magnitude:0.#} m/s) for an error of {error:0.####}° (limit {limit:0.##}°)";
                    // An error the player would notice (an ascent well off the plane) is told on screen too: it stays after the burn.
                    if (error > ShownError)
                    {
                        Log.Warning(line);
                        ScreenMessages.PostScreenMessage(Localizer.Format("#LOC_MJTweaks_Circ_Kept",
                            o.inclination.ToString("0.#"), dv.magnitude.ToString("0")), 10f, ScreenMessageStyle.UPPER_CENTER);
                    }
                    else
                        Log.Info(line);
                    return Vector3d.zero;
                }
                Log.Info($"circularization: inclination {o.inclination:0.####}° -> {sign}, turn {turn:0.###}°, {dv.magnitude:0.#} m/s");
                return dv;
            }
            catch (Exception e)
            {
                Log.Warning($"circularization inclination fix failed, the node is a plain circularization: {e}");
                return Vector3d.zero;
            }
        }

        private static bool Finite(Vector3d d) =>
            !double.IsNaN(d.x) && !double.IsNaN(d.y) && !double.IsNaN(d.z) &&
            !double.IsInfinity(d.x) && !double.IsInfinity(d.y) && !double.IsInfinity(d.z);
    }
}
