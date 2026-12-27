using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using KSP.Localization;
using MechJebTweaks.ControlCheck;
using ModuleWheels;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    internal enum CheckVerdict
    {
        Info,
        Ok,
        Warning,
        Bad
    }

    internal class CheckLine
    {
        public readonly CheckVerdict Verdict;
        public readonly string Text;

        public CheckLine(CheckVerdict verdict, string text)
        {
            Verdict = verdict;
            Text = text;
        }
    }

    /// <summary>
    /// "Can this vessel land our way": falling tail first, braking with engines along its axis, standing on legs at
    /// the tail. Judged on the ship as built (editor) or flying: aerodynamic torque when the flow is 5–45° off tail
    /// first (full and empty tanks), against reaction wheels and gimbals; rocket thrust along the axis against the
    /// weight on the body; air intakes facing the flow; parts meeting the flow; landing legs, parts below them and the
    /// slope the vessel can stand on. Each finding is a line marked OK / warning / bad.
    /// </summary>
    internal class LandingCheck
    {
        public readonly List<CheckLine> Lines = new List<CheckLine>();
        public CheckVerdict Overall = CheckVerdict.Ok;
        public double Milliseconds;

        private static readonly HashSet<string> AirResources = new HashSet<string> { "IntakeAir", "IntakeAtm", "IntakeLqd" };

        public static LandingCheck Compute(IList<Part> parts, Transform reference, CelestialBody body)
        {
            var check = new LandingCheck();
            if (parts == null || parts.Count == 0 || reference == null || body == null)
                return check;
            var watch = Stopwatch.StartNew();

            Vector3d nose = reference.up;
            Vector3d side1 = reference.right, side2 = reference.forward;

            // ---- masses: as now and with the engines' (and RCS) propellants gone ----
            HashSet<string> drained = Propellants(parts);
            double fullMass = ControlMath.TotalMass(parts);
            double emptyMass = fullMass - parts.Sum(p => DrainedMass(p, drained));
            Vector3d comFull = CenterOfMass(parts, null);
            Vector3d comEmpty = CenterOfMass(parts, drained);
            check.Add(CheckVerdict.Info, Localizer.Format("#LOC_MJTweaks_LC_Mass", fullMass.ToString("F1"), emptyMass.ToString("F1"),
                drained.Count > 0 ? string.Join(", ", drained.OrderBy(n => n)) : "—",
                Vector3d.Dot(comEmpty - comFull, nose).ToString("+0.00;-0.00")));

            check.Stability(parts, nose, side1, side2, comFull, comEmpty);
            check.Thrust(parts, nose, body, fullMass, emptyMass);
            check.Intakes(parts, nose);
            check.Heat(parts, nose);
            check.Legs(parts, nose, side1, side2, comFull, comEmpty);
            check.Blackout(parts);

            check.Milliseconds = watch.Elapsed.TotalMilliseconds;
            return check;
        }

        private void Add(CheckVerdict verdict, string text)
        {
            Lines.Add(new CheckLine(verdict, text));
            if (verdict > Overall)
                Overall = verdict;
        }

        // ---------------------------------------------------------------- stability tail first

        private void Stability(IList<Part> parts, Vector3d nose, Vector3d side1, Vector3d side2, Vector3d comFull, Vector3d comEmpty)
        {
            double q = Settings.LandingCheckPressure, mach = Settings.LandingCheckMach;
            Vector3 wheels = ControlMath.WheelTorque(parts);
            double wheelTorque = Math.Min(wheels.x, wheels.z);
            double gimbalTorque = GimbalTorque(parts, nose, comFull);

            double[] angles = Settings.LandingCheckAngles;
            var worstFull = new double[angles.Length];
            var worstEmpty = new double[angles.Length];
            for (int i = 0; i < angles.Length; i++)
            {
                worstFull[i] = worstEmpty[i] = double.MaxValue;
                double theta = angles[i] * Mathf.Deg2Rad;
                // Eight directions around the axis: a vessel with "wings" is not the same all round.
                for (int k = 0; k < 8; k++)
                {
                    double azimuth = k * Math.PI / 4;
                    Vector3d off = side1 * Math.Cos(azimuth) + side2 * Math.Sin(azimuth);
                    Vector3d flight = (-nose * Math.Cos(theta) + off * Math.Sin(theta)).normalized;
                    AeroModel.Forces forces = AeroModel.Compute(parts, comFull, flight, q, mach, 1.0);
                    // > 0 turns the tail back into the flow (as the black box's "tail").
                    Vector3d axis = Vector3d.Cross(nose, -flight).normalized;
                    worstFull[i] = Math.Min(worstFull[i], Vector3d.Dot(forces.Torque, axis));
                    worstEmpty[i] = Math.Min(worstEmpty[i], Vector3d.Dot(forces.TorqueAbout(comFull, comEmpty), axis));
                }
            }

            Add(CheckVerdict.Info, Localizer.Format("#LOC_MJTweaks_LC_Control", wheelTorque.ToString("F0"), gimbalTorque.ToString("F0"),
                q.ToString("F0"), mach.ToString("F1")));
            StabilityLine("#LOC_MJTweaks_LC_TankFull", angles, worstFull, wheelTorque, gimbalTorque);
            StabilityLine("#LOC_MJTweaks_LC_TankEmpty", angles, worstEmpty, wheelTorque, gimbalTorque);
        }

        private void StabilityLine(string tanks, double[] angles, double[] worst, double wheels, double gimbals)
        {
            string values = string.Join("  ", angles.Select((a, i) => $"{a:F0}°: {worst[i]:+0;-0}"));
            double min = worst.Min();
            int firstBad = Array.FindIndex(worst, w => w < 0);
            CheckVerdict verdict;
            string verdictText;
            if (min >= 0)
            {
                verdict = CheckVerdict.Ok;
                verdictText = Localizer.Format("#LOC_MJTweaks_LC_Stable");
            }
            else if (-min <= wheels)
            {
                verdict = CheckVerdict.Warning;
                verdictText = Localizer.Format("#LOC_MJTweaks_LC_UnstableWheels", angles[firstBad].ToString("F0"));
            }
            else if (-min <= wheels + gimbals)
            {
                verdict = CheckVerdict.Warning;
                verdictText = Localizer.Format("#LOC_MJTweaks_LC_UnstableGimbals", angles[firstBad].ToString("F0"));
            }
            else
            {
                verdict = CheckVerdict.Bad;
                verdictText = Localizer.Format("#LOC_MJTweaks_LC_Unstable", angles[firstBad].ToString("F0"), (-min).ToString("F0"));
            }
            Add(verdict, Localizer.Format("#LOC_MJTweaks_LC_Stability", Localizer.Format(tanks), values, verdictText));
        }

        /// <summary>Torque of all gimbals at full thrust and full deflection about the centre of mass, kN·m (weakest axis ignored).</summary>
        private static double GimbalTorque(IList<Part> parts, Vector3d nose, Vector3d com)
        {
            double torque = 0;
            foreach (Part part in parts)
            {
                ModuleGimbal gimbal = part.FindModuleImplementing<ModuleGimbal>();
                if (gimbal == null || gimbal.gimbalLock)
                    continue;
                double range = gimbal.gimbalRange * gimbal.gimbalLimiter / 100.0 * Mathf.Deg2Rad;
                double lever = Math.Abs(Vector3d.Dot((Vector3d)part.transform.position - com, nose));
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                    if (engine.isEnabled)
                        torque += engine.maxThrust * engine.thrustPercentage / 100.0 * Math.Sin(range) * lever;
            }
            return torque;
        }

        // ---------------------------------------------------------------- thrust against weight

        private void Thrust(IList<Part> parts, Vector3d nose, CelestialBody body, double fullMass, double emptyMass)
        {
            double rocket = 0, rocketAlong = 0, vacuumAlong = 0, air = 0;
            int airEngines = 0;
            foreach (Part part in parts)
            {
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                {
                    if (!engine.isEnabled)
                        continue;
                    double thrust = engine.maxThrust * engine.thrustPercentage / 100.0;
                    if (BurnsAir(engine))
                    {
                        air += thrust;
                        airEngines++;
                        continue;
                    }
                    double along = Vector3d.Dot(ThrustDirection(engine), nose);
                    vacuumAlong += thrust * along;
                    thrust *= SurfaceShare(engine, body);
                    rocket += thrust;
                    rocketAlong += thrust * along;
                }
            }

            double g = body.gravParameter / (body.Radius * body.Radius);
            if (vacuumAlong <= 0 && rocket <= 0)
            {
                Add(CheckVerdict.Bad, Localizer.Format("#LOC_MJTweaks_LC_NoRocket"));
            }
            else
            {
                double twrFull = rocketAlong / (fullMass * g), twrEmpty = emptyMass > 0 ? rocketAlong / (emptyMass * g) : 0;
                CheckVerdict verdict = twrFull < 1 ? CheckVerdict.Bad : twrFull < Settings.LandingCheckTwrWarn ? CheckVerdict.Warning : CheckVerdict.Ok;
                string text = Localizer.Format("#LOC_MJTweaks_LC_Twr", rocketAlong.ToString("F0"), body.displayName.LocalizeRemoveGender(),
                    twrFull.ToString("F2"), twrEmpty.ToString("F2"));
                if (twrFull < 1)
                    text += " " + Localizer.Format("#LOC_MJTweaks_LC_TwrLow");
                Add(verdict, text);
                double lost = vacuumAlong > 0 ? 1 - rocketAlong / vacuumAlong : 0;
                if (lost > 0.2)
                    Add(CheckVerdict.Info, Localizer.Format("#LOC_MJTweaks_LC_AirTakes", (100 * lost).ToString("F0")));
                if (rocketAlong < 0.95 * rocket)
                    Add(CheckVerdict.Warning, Localizer.Format("#LOC_MJTweaks_LC_ThrustAngle", (100 * (1 - rocketAlong / rocket)).ToString("F0")));
            }
            if (airEngines > 0)
                Add(CheckVerdict.Info, Localizer.Format("#LOC_MJTweaks_LC_AirEngines", airEngines, air.ToString("F0")));
        }

        /// <summary>The share of its thrust in vacuum an engine gives at sea level of the body: the thrust goes with the Isp (a «Poodle» at Kerbin a quarter, a «Mainsail» at Eve none).</summary>
        internal static double SurfaceShare(ModuleEngines engine, CelestialBody body)
        {
            if (!body.atmosphere || engine.atmosphereCurve == null)
                return 1;
            double vacuum = engine.atmosphereCurve.Evaluate(0f), surface = engine.atmosphereCurve.Evaluate((float)body.atmPressureASL);
            return vacuum > 0 ? Math.Max(0, Math.Min(1, surface / vacuum)) : 1;
        }

        /// <summary>An air-breather in its current mode (burns intake air).</summary>
        internal static bool BurnsAir(ModuleEngines engine) =>
            engine.propellants != null && engine.propellants.Any(p => AirResources.Contains(p.name));

        /// <summary>Unit direction an engine pushes the vessel: against its exhaust, averaged over its nozzles.</summary>
        internal static Vector3d ThrustDirection(ModuleEngines engine)
        {
            Vector3d sum = Vector3d.zero;
            if (engine.thrustTransforms != null)
                foreach (Transform t in engine.thrustTransforms)
                    if (t != null)
                        sum -= (Vector3d)t.forward;
            return sum.magnitude > 1e-6 ? sum.normalized : (Vector3d)engine.part.transform.up;
        }

        // ---------------------------------------------------------------- intakes

        private void Intakes(IList<Part> parts, Vector3d nose)
        {
            // Only the air the air-breathers burn: KSPIE gives every intake extra IntakeAtm and IntakeLqd modules.
            var burnt = new HashSet<string>();
            foreach (Part part in parts)
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                    if (engine.isEnabled && engine.propellants != null)
                        foreach (Propellant p in engine.propellants)
                            if (AirResources.Contains(p.name))
                                burnt.Add(p.name);
            if (burnt.Count == 0)
                burnt.Add("IntakeAir");

            double total = 0, facing = 0;
            var all = new HashSet<Part>();
            var facingParts = new HashSet<Part>();
            foreach (Part part in parts)
            {
                foreach (ModuleResourceIntake intake in part.FindModulesImplementing<ModuleResourceIntake>())
                {
                    if (intake.intakeTransform == null || !burnt.Contains(intake.resourceName))
                        continue;
                    // ModuleResourceIntake: clamp01(dot(surface velocity direction, intake forward)); tail first that direction is -nose.
                    double cos = Vector3d.Dot(-nose, intake.intakeTransform.forward);
                    total += intake.area;
                    facing += intake.area * Math.Max(0, cos);
                    all.Add(part);
                    if (cos > 0.5)
                        facingParts.Add(part);
                }
            }
            int count = all.Count, facingCount = facingParts.Count;
            if (count == 0)
                return;
            double share = total > 0 ? facing / total : 0;
            CheckVerdict verdict = facingCount == 0 || share < 0.25 ? CheckVerdict.Warning : CheckVerdict.Ok;
            string text = Localizer.Format("#LOC_MJTweaks_LC_Intakes", facingCount, count, facing.ToString("0.####"), total.ToString("0.####"),
                (100 * share).ToString("F0"));
            if (verdict == CheckVerdict.Warning)
                text += " " + Localizer.Format("#LOC_MJTweaks_LC_IntakesFew");
            Add(verdict, text);
        }

        // ---------------------------------------------------------------- parts meeting the flow

        private void Heat(IList<Part> parts, Vector3d nose)
        {
            var exposed = new List<KeyValuePair<Part, double>>();
            foreach (Part part in parts)
            {
                double area = AeroModel.FrontalArea(part, -nose, Settings.LandingCheckMach);
                if (area > 0.01)
                    exposed.Add(new KeyValuePair<Part, double>(part, area));
            }
            // Copies of one part (legs, radial intakes) make one line.
            foreach (var group in exposed.GroupBy(p => Title(p.Key)).OrderBy(g => g.Min(p => p.Key.skinMaxTemp)).Take(3))
            {
                Part part = group.OrderBy(p => p.Key.skinMaxTemp).First().Key;
                string title = group.Count() > 1 ? group.Key + " ×" + group.Count() : group.Key;
                Add(CheckVerdict.Info, Localizer.Format("#LOC_MJTweaks_LC_Exposed", title,
                    part.skinMaxTemp.ToString("F0"), part.maxTemp.ToString("F0"), group.Max(p => p.Value).ToString("F2")));
            }
        }

        // ---------------------------------------------------------------- legs and tipping over

        private void Legs(IList<Part> parts, Vector3d nose, Vector3d side1, Vector3d side2, Vector3d comFull, Vector3d comEmpty)
        {
            var feet = new List<Vector3d>();
            bool allDeployed = true;
            double ground = double.MaxValue;
            var legParts = new HashSet<Part>();
            foreach (Part part in parts)
            {
                ModuleWheelBase wheel = part.FindModulesImplementing<ModuleWheelBase>().FirstOrDefault(w => w.wheelType == WheelType.LEG);
                if (wheel == null)
                    continue;
                legParts.Add(part);
                ModuleWheelDeployment deployment = part.FindModuleImplementing<ModuleWheelDeployment>();
                if (deployment != null && Math.Abs(deployment.position - deployment.deployedPosition) > 0.05f)
                    allDeployed = false;

                double lowest = Lowest(part, nose, comFull);
                // Deployed, the game moves the wheel to the deploy target (ModuleWheelDeployment.OnWheelSetup); in the
                // editor the wheel stays at its rest place by the attachment, so the target is where the foot hangs from.
                Transform host = deployment != null && !string.IsNullOrEmpty(deployment.deployTargetTransformName)
                    ? part.FindModelTransform(deployment.deployTargetTransformName)
                    : null;
                if (host == null)
                    host = wheel.wheelColliderHost;
                Vector3d foot = host != null ? (Vector3d)host.position : Center(part);
                if (host != null)
                {
                    // Unloaded, the wheel hangs a full suspension travel down its -up (KSPWheelController).
                    ModuleWheelSuspension suspension = part.FindModuleImplementing<ModuleWheelSuspension>();
                    if (suspension != null && Vector3d.Dot(-host.up, -nose) > 0.5)
                        foot -= (Vector3d)host.up * suspension.suspensionDistance * part.rescaleFactor;
                    lowest = Math.Min(lowest, Vector3d.Dot(foot - comFull, nose) - wheel.radius * part.rescaleFactor);
                }
                feet.Add(foot - comFull);
                ground = Math.Min(ground, lowest);
            }

            if (feet.Count == 0)
            {
                Add(CheckVerdict.Bad, Localizer.Format("#LOC_MJTweaks_LC_NoLegs"));
                return;
            }

            // Anything reaching lower than the feet touches the ground first (engine bells, intakes).
            Part lowestOther = null;
            double lowestOtherHeight = double.MaxValue;
            foreach (Part part in parts)
            {
                if (legParts.Contains(part))
                    continue;
                double low = Lowest(part, nose, comFull);
                if (low < lowestOtherHeight)
                {
                    lowestOtherHeight = low;
                    lowestOther = part;
                }
            }
            string retracted = allDeployed ? string.Empty : " " + Localizer.Format("#LOC_MJTweaks_LC_LegsRetracted");
            if (lowestOther != null && lowestOtherHeight < ground - 0.1)
                Add(CheckVerdict.Warning, Localizer.Format("#LOC_MJTweaks_LC_BelowLegs", Title(lowestOther), (ground - lowestOtherHeight).ToString("F1")) + retracted);

            // Support polygon of the feet across the axis; the vessel tips over once its centre of mass leaves it.
            var points = feet.Select(f => new Vector2d(Vector3d.Dot(f, side1), Vector3d.Dot(f, side2))).ToList();
            double radius = points.Average(p => p.magnitude);
            Vector3d emptyShift = comEmpty - comFull;
            double tipFull = TipAngle(points, Vector2d.zero, -ground);
            double tipEmpty = TipAngle(points, new Vector2d(Vector3d.Dot(emptyShift, side1), Vector3d.Dot(emptyShift, side2)),
                Vector3d.Dot(emptyShift, nose) - ground);
            double tip = Math.Min(tipFull, tipEmpty);
            CheckVerdict verdict = feet.Count < 3 || tip < Settings.LandingCheckTipBad ? CheckVerdict.Bad
                : tip < Settings.LandingCheckTipWarn ? CheckVerdict.Warning
                : CheckVerdict.Ok;
            if (!allDeployed && verdict == CheckVerdict.Ok)
                verdict = CheckVerdict.Warning;
            string text = feet.Count < 3
                ? Localizer.Format("#LOC_MJTweaks_LC_FewLegs", feet.Count)
                : Localizer.Format("#LOC_MJTweaks_LC_Tip", feet.Count, tipFull.ToString("F0"), tipEmpty.ToString("F0"),
                    (-ground).ToString("F1"), radius.ToString("F1"));
            Add(verdict, text + retracted);
        }

        /// <summary>
        /// Slope (degrees) the vessel can stand on: the centre of mass (at height above the feet, offset across the
        /// axis) must stay over the feet's polygon. Negative when it is already outside.
        /// </summary>
        private static double TipAngle(List<Vector2d> feet, Vector2d center, double height)
        {
            List<Vector2d> hull = Hull(feet);
            if (hull.Count < 3 || height <= 0)
                return 0;
            double inside = double.MaxValue;
            for (int i = 0; i < hull.Count; i++)
            {
                Vector2d a = hull[i], b = hull[(i + 1) % hull.Count];
                double ex = b.x - a.x, ey = b.y - a.y;
                // Counter-clockwise hull: positive inside.
                double distance = (ex * (center.y - a.y) - ey * (center.x - a.x)) / Math.Sqrt(ex * ex + ey * ey);
                inside = Math.Min(inside, distance);
            }
            return Math.Atan2(inside, height) * Mathf.Rad2Deg;
        }

        /// <summary>Convex hull, counter-clockwise (Andrew's monotone chain).</summary>
        private static List<Vector2d> Hull(List<Vector2d> points)
        {
            List<Vector2d> sorted = points.OrderBy(p => p.x).ThenBy(p => p.y).ToList();
            if (sorted.Count < 3)
                return sorted;
            double Cross(Vector2d o, Vector2d a, Vector2d b) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
            var hull = new List<Vector2d>();
            for (int pass = 0; pass < 2; pass++)
            {
                int start = hull.Count;
                foreach (Vector2d p in sorted)
                {
                    while (hull.Count >= start + 2 && Cross(hull[hull.Count - 2], hull[hull.Count - 1], p) <= 1e-9)
                        hull.RemoveAt(hull.Count - 1);
                    hull.Add(p);
                }
                hull.RemoveAt(hull.Count - 1);
                sorted.Reverse();
            }
            return hull;
        }

        // ---------------------------------------------------------------- plasma blackout

        /// <summary>
        /// With the game's plasma blackout on, hot dense air cuts the signal (CommNetVessel): an uncrewed vessel loses
        /// control on the way down. 2026-10-18 wolf_cree_kerbin braked at a throttle nobody could change and came down
        /// 342 km short.
        /// </summary>
        private void Blackout(IList<Part> parts)
        {
            CommNet.CommNetParams comm = HighLogic.CurrentGame?.Parameters?.CustomParams<CommNet.CommNetParams>();
            if (comm == null || !comm.plasmaBlackout)
                return;
            int crew = HighLogic.LoadedSceneIsEditor
                ? ShipConstruction.ShipManifest?.GetAllCrew(false).Count ?? 0
                : parts.Sum(p => p.protoModuleCrew.Count);
            if (crew == 0)
                Add(CheckVerdict.Warning, Localizer.Format("#LOC_MJTweaks_LC_Blackout"));
        }

        // ---------------------------------------------------------------- parts

        /// <summary>Lowest point of a part along -nose, from its drag cube box (follows deployed legs), m above the centre of mass.</summary>
        private static double Lowest(Part part, Vector3d nose, Vector3d com)
        {
            DragCubeList cubes = part.DragCubes;
            if (cubes == null || cubes.None || cubes.WeightedSize == Vector3.zero)
                return Vector3d.Dot((Vector3d)part.transform.position - com, nose);
            Vector3 c = cubes.WeightedCenter, h = cubes.WeightedSize * 0.5f;
            double low = double.MaxValue;
            for (int i = 0; i < 8; i++)
            {
                var corner = new Vector3(c.x + ((i & 1) == 0 ? -h.x : h.x), c.y + ((i & 2) == 0 ? -h.y : h.y), c.z + ((i & 4) == 0 ? -h.z : h.z));
                low = Math.Min(low, Vector3d.Dot((Vector3d)part.partTransform.TransformPoint(corner) - com, nose));
            }
            return low;
        }

        private static Vector3d Center(Part part)
        {
            DragCubeList cubes = part.DragCubes;
            return cubes == null || cubes.None ? part.transform.position : part.partTransform.TransformPoint(cubes.WeightedCenter);
        }

        private static string Title(Part part) => part.partInfo != null ? part.partInfo.title : part.name;

        /// <summary>Propellants of every engine (its current mode) and RCS thruster aboard, the ones with mass.</summary>
        private static HashSet<string> Propellants(IList<Part> parts)
        {
            var names = new HashSet<string>();
            foreach (Part part in parts)
            {
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                    if (engine.isEnabled && engine.propellants != null)
                        foreach (Propellant p in engine.propellants)
                            names.Add(p.name);
                foreach (ModuleRCS rcs in part.FindModulesImplementing<ModuleRCS>())
                    if (rcs.propellants != null)
                        foreach (Propellant p in rcs.propellants)
                            names.Add(p.name);
            }
            names.RemoveWhere(n => (PartResourceLibrary.Instance.GetDefinition(n)?.density ?? 0) <= 0);
            return names;
        }

        private static double DrainedMass(Part part, HashSet<string> drained)
        {
            double mass = 0;
            foreach (PartResource resource in part.Resources)
                if (drained.Contains(resource.resourceName) && resource.info != null)
                    mass += resource.amount * resource.info.density;
            return mass;
        }

        private static Vector3d CenterOfMass(IList<Part> parts, HashSet<string> drained)
        {
            Vector3d sum = Vector3d.zero;
            double total = 0;
            foreach (Part part in parts)
            {
                double m = ControlMath.Mass(part) - (drained != null ? DrainedMass(part, drained) : 0);
                Vector3d at = part.rb != null && !HighLogic.LoadedSceneIsEditor
                    ? (Vector3d)part.rb.worldCenterOfMass
                    : (Vector3d)part.transform.TransformPoint(part.CoMOffset);
                sum += m * at;
                total += m;
            }
            return total > 0 ? sum / total : Vector3d.zero;
        }
    }
}
