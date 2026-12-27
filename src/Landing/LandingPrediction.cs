using System;
using System.Collections.Generic;
using System.Diagnostics;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// Where the active vessel comes down if it falls tail first without thrust from now on (<see cref="DescentSim"/>),
    /// and how far that is from MechJeb's landing target. Shared by the landing window and the black box: run at most
    /// once a second; the drag table is rebuilt every TableInterval s and whenever the vessel's parts change.
    /// </summary>
    internal static class LandingPrediction
    {
        public class Snapshot
        {
            public Vessel Vessel;
            public CelestialBody Body;
            /// <summary>Why there is no prediction (localization tag), or null.</summary>
            public string Problem;
            public DescentSim.Result Sim;

            public bool HasTarget;
            public string TargetName;
            public double TargetLatitude, TargetLongitude, TargetAltitude;
            /// <summary>The target is a vessel: the point is this far short of it, m (0 — the target itself).</summary>
            public double BesideMetres;
            /// <summary>That vessel, or null.</summary>
            public Vessel Beside;
            public double MissDown, MissCross, MissDistance;

            /// <summary>The same fall with the planned braking (<see cref="BrakePlan"/>), or null when the plan is off.</summary>
            public DescentSim.Result Braked;
            public double BrakedMissDown, BrakedMissCross, BrakedMissDistance;
            /// <summary>Thrust of the plan, kN, and how many rocket engines along the axis give it.</summary>
            public double BrakeThrust;
            public int BrakeEngines;

            /// <summary>Drag now by the model at the vessel's real attitude and as if tail first, kN (NaN out of the air).</summary>
            public double DragModel = double.NaN, DragTailFirst = double.NaN;
            public double TableMilliseconds;
        }

        private const float RunInterval = 1f;
        private const float TableInterval = 5f;

        private static Snapshot _latest;
        private static float _nextRun;
        private static Vessel _tableVessel;
        private static int _tableParts;
        private static float _tableUntil;
        private static double[] _table;
        private static double _tableMilliseconds;
        private static bool _loggedCost;
        private static bool _loggedFailure;

        /// <summary>The prediction for this vessel, recomputed if older than a second.</summary>
        public static Snapshot Get(Vessel vessel)
        {
            if (vessel == null)
                return null;
            if (_latest != null && _latest.Vessel == vessel && Time.unscaledTime < _nextRun)
                return _latest;
            _nextRun = Time.unscaledTime + RunInterval;
            try
            {
                _latest = Compute(vessel);
            }
            catch (Exception e)
            {
                // Once per session: the window and the black box ask every second.
                if (!_loggedFailure)
                    Log.Warning($"landing prediction failed: {e}");
                _loggedFailure = true;
                _latest = new Snapshot { Vessel = vessel, Body = vessel.mainBody, Problem = "#LOC_MJTweaks_LD_Failed" };
            }
            return _latest;
        }

        private static Snapshot Compute(Vessel vessel)
        {
            CelestialBody body = vessel.mainBody;
            var snap = new Snapshot { Vessel = vessel, Body = body };
            if (!body.atmosphere)
            {
                snap.Problem = "#LOC_MJTweaks_LD_NoAtmosphere";
                return snap;
            }
            if (vessel.LandedOrSplashed || vessel.situation == Vessel.Situations.PRELAUNCH)
            {
                snap.Problem = "#LOC_MJTweaks_LD_OnGround";
                return snap;
            }
            if (vessel.ReferenceTransform == null)
            {
                snap.Problem = "#LOC_MJTweaks_LD_Failed";
                return snap;
            }

            ReadTarget(vessel, snap);

            double[] table = Table(vessel);
            snap.TableMilliseconds = _tableMilliseconds;
            var sim = new DescentSim(body, vessel.totalMass, table);

            double gate = (snap.HasTarget ? snap.TargetAltitude : 0) + Settings.LandingGateAltitude;
            double period = vessel.orbit != null && vessel.orbit.eccentricity < 1 ? vessel.orbit.period : 0;
            double maxTime = Math.Max(1800, Math.Min(4 * 3600, 2 * period));
            snap.Sim = sim.Run(vessel.CoMD - body.position, vessel.srf_velocity, gate, maxTime);
            Miss(snap, snap.Sim, out snap.MissDown, out snap.MissCross, out snap.MissDistance);

            if (BrakePlan.Enabled)
            {
                BrakePlan.Engines(vessel.parts, vessel.ReferenceTransform.up, out snap.BrakeThrust, out double flow, out snap.BrakeEngines);
                var braked = new DescentSim(body, vessel.totalMass, table);
                braked.SetBraking(BrakePlan.Top.Val, BrakePlan.Bottom.Val, snap.BrakeThrust, flow);
                snap.Braked = braked.Run(vessel.CoMD - body.position, vessel.srf_velocity, gate, maxTime);
                Miss(snap, snap.Braked, out snap.BrakedMissDown, out snap.BrakedMissCross, out snap.BrakedMissDistance);
            }

            // The model against the game right now (the black box writes the real drag on its "aero:" line).
            if (vessel.atmDensity > 0 && vessel.srfSpeed > 1)
            {
                double reynolds = PhysicsGlobals.DragCurvePseudoReynolds.Evaluate((float)(vessel.atmDensity * vessel.srfSpeed));
                snap.DragModel = AeroModel.Compute(vessel.parts, vessel.CoMD, vessel.srf_velocity.normalized,
                    vessel.dynamicPressurekPa, vessel.mach, reynolds).Drag;
                snap.DragTailFirst = vessel.dynamicPressurekPa * sim.DragAt(vessel.mach) * reynolds;
            }

            if (!_loggedCost)
            {
                _loggedCost = true;
                Log.Info($"landing prediction: {snap.Sim.Steps} steps in {snap.Sim.ComputeMilliseconds:F1} ms, " +
                         $"drag table of {vessel.parts.Count} parts in {_tableMilliseconds:F1} ms");
            }
            return snap;
        }

        internal static void Miss(Snapshot snap, DescentSim.Result sim, out double down, out double cross, out double distance)
        {
            down = cross = distance = 0;
            if (!snap.HasTarget || sim.Outcome != DescentSim.Outcome.Landed)
                return;
            Geo.Miss(snap.Body, snap.TargetLatitude, snap.TargetLongitude, sim.Latitude, sim.Longitude, sim.TrackHeading, out down, out cross);
            distance = Geo.Distance(snap.Body, snap.TargetLatitude, snap.TargetLongitude, sim.Latitude, sim.Longitude);
        }

        /// <summary>The drag table of the vessel flying tail first, rebuilt when stale or when its parts changed.</summary>
        internal static double[] Table(Vessel vessel)
        {
            if (_table != null && _tableVessel == vessel && _tableParts == vessel.parts.Count && Time.unscaledTime < _tableUntil)
                return _table;
            var watch = Stopwatch.StartNew();
            using (new RetractedDeployables(vessel.parts))
                _table = DescentSim.TailFirstTable(vessel.parts, vessel.ReferenceTransform.up);
            _tableMilliseconds = watch.Elapsed.TotalMilliseconds;
            _tableVessel = vessel;
            _tableParts = vessel.parts.Count;
            _tableUntil = Time.unscaledTime + TableInterval;
            return _table;
        }

        /// <summary>ТП-К26: beside a target vessel, not on it: half of both vessels' sizes and this, m.</summary>
        private const double BesideMargin = 50;
        /// <summary>The way the vessel comes from is known while it flies faster than this over the ground, m/s; a turn of it by less than BesideTurn degrees leaves the point where it is.</summary>
        private const double BesideMinSpeed = 300, BesideTurn = 5;
        private static Vessel _besideOf, _besideTarget;
        private static double _besideHeading, _besideLat, _besideLon, _besideMetres;

        /// <summary>The point beside a landed vessel, on the side the lander comes from.</summary>
        private static void Beside(Vessel vessel, Vessel other, Snapshot snap)
        {
            CelestialBody body = other.mainBody;
            Vector3d up = body.GetSurfaceNVector(other.latitude, other.longitude);
            Vector3d normal = Vector3d.Cross(vessel.CoMD - body.position, vessel.srf_velocity);
            Vector3d along = Vector3d.Cross(normal, up);   // the way over the ground at the target
            bool known = _besideOf == vessel && _besideTarget == other
                && Geo.Distance(body, other.latitude, other.longitude, _besideLat, _besideLon) < 2 * _besideMetres;
            if (along.magnitude > 1e-6 && (vessel.srf_velocity.magnitude > BesideMinSpeed || !known))
            {
                double heading = Geo.Heading(body, other.latitude, other.longitude, along.normalized);
                if (!known || Math.Abs(Mathf.DeltaAngle((float)heading, (float)_besideHeading)) > BesideTurn)
                {
                    _besideOf = vessel;
                    _besideTarget = other;
                    _besideHeading = heading;
                    _besideMetres = Clearance(vessel, other);
                    Vector3d point = PlanePlanner.Rotate(up, Vector3d.Cross(up, along).normalized, -_besideMetres / body.Radius);
                    Vector3d world = body.position + point * body.Radius;
                    _besideLat = body.GetLatitude(world);
                    _besideLon = body.GetLongitude(world);
                    Log.Info($"landing target: {_besideMetres:F0} m short of {other.vesselName} (coming at {heading:F0}°): {_besideLat:F5}°, {_besideLon:F5}°");
                    known = true;
                }
            }
            snap.TargetLatitude = known ? _besideLat : other.latitude;
            snap.TargetLongitude = known ? _besideLon : other.longitude;
            snap.BesideMetres = known ? _besideMetres : 0;
            snap.Beside = other;
        }

        /// <summary>How far apart the middles of two vessels must stay, m.</summary>
        internal static double Clearance(Vessel vessel, Vessel other) => Math.Round(HalfSize(vessel) + HalfSize(other) + BesideMargin);

        /// <summary>The furthest part from the middle of the vessel, m (of an unloaded one by its snapshot).</summary>
        private static double HalfSize(Vessel vessel)
        {
            var points = new List<Vector3>();
            if (vessel.loaded)
                foreach (Part part in vessel.parts)
                    points.Add(part.transform.position);
            else if (vessel.protoVessel != null)
                foreach (ProtoPartSnapshot part in vessel.protoVessel.protoPartSnapshots)
                    points.Add(part.position);
            if (points.Count == 0)
                return 0;
            var box = new Bounds(points[0], Vector3.zero);
            foreach (Vector3 point in points)
                box.Encapsulate(point);
            return box.extents.magnitude;
        }

        /// <summary>
        /// Where the autopilot is going (ТП-К54): the point it was started for, until it ends. MechJeb's target may be changed or dropped on the way
        /// (the player looks at the distance to a vessel in orbit): an entry without a target had no final and handed the vessel over at a kilometre a second.
        /// </summary>
        private static Vessel _goalOf, _goalBeside;
        private static CelestialBody _goalBody;
        private static double _goalLat, _goalLon, _goalBesideMetres;
        private static string _goalName;

        /// <summary>The autopilot starts: the target of now is its goal till <see cref="LetGoal"/>. False — there is none.</summary>
        internal static bool HoldGoal(Vessel vessel)
        {
            LetGoal();
            var snap = new Snapshot { Vessel = vessel, Body = vessel.mainBody };
            ReadLive(vessel, snap);
            if (!snap.HasTarget)
                return false;
            _goalOf = vessel;
            _goalBody = vessel.mainBody;
            _goalBeside = snap.Beside;
            _goalBesideMetres = snap.BesideMetres;
            _goalLat = snap.TargetLatitude;
            _goalLon = snap.TargetLongitude;
            _goalName = snap.TargetName;
            return true;
        }

        internal static void LetGoal() => _goalOf = _goalBeside = null;

        /// <summary>The autopilot leads this vessel to its goal, and MechJeb's target is another one now, or none.</summary>
        internal static bool GoalLeft(Vessel vessel)
        {
            if (_goalOf == null || _goalOf != vessel)
                return false;
            // not by ReadLive: it would count the point beside another vessel over that of the goal, both of them every frame
            MechJebModuleTargetController target = vessel.GetMasterMechJeb()?.Target;
            if (target == null || !target.PositionTargetExists)
                return true;
            if (target.Target is Vessel other)
                return other != _goalBeside;
            return _goalBeside != null || target.targetBody != _goalBody
                || Math.Abs(target.targetLatitude - _goalLat) > 1e-6 || Math.Abs(target.targetLongitude - _goalLon) > 1e-6;
        }

        /// <summary>Where to land: the goal of the autopilot while it leads this vessel, else MechJeb's target of now.</summary>
        internal static void ReadTarget(Vessel vessel, Snapshot snap)
        {
            if (_goalOf == null || _goalOf != vessel || _goalBody != vessel.mainBody)
            {
                ReadLive(vessel, snap);
                return;
            }
            snap.TargetName = _goalName;
            if (_goalBeside != null && _goalBeside.mainBody == vessel.mainBody && _goalBeside.LandedOrSplashed)
            {
                Beside(vessel, _goalBeside, snap);
                _goalLat = snap.TargetLatitude;   // it may go away: the place stays
                _goalLon = snap.TargetLongitude;
                _goalBesideMetres = snap.BesideMetres;
            }
            else
            {
                snap.TargetLatitude = _goalLat;
                snap.TargetLongitude = _goalLon;
                snap.BesideMetres = _goalBesideMetres;
            }
            snap.HasTarget = true;
            snap.TargetAltitude = Math.Max(0, vessel.mainBody.TerrainAltitude(snap.TargetLatitude, snap.TargetLongitude));
        }

        /// <summary>MechJeb's position target (a point on the map, a landing site) or the place beside a target vessel standing on the same body.</summary>
        private static void ReadLive(Vessel vessel, Snapshot snap)
        {
            MechJebModuleTargetController target = vessel.GetMasterMechJeb()?.Target;
            if (target == null || !target.PositionTargetExists)
                return;
            if (target.Target is Vessel other)
            {
                if (other.mainBody != vessel.mainBody || !other.LandedOrSplashed)
                    return;
                snap.TargetName = other.vesselName;
                Beside(vessel, other, snap);
            }
            else
            {
                if (target.targetBody != vessel.mainBody)
                    return;
                snap.TargetLatitude = target.targetLatitude;
                snap.TargetLongitude = target.targetLongitude;
                snap.TargetName = $"{snap.TargetLatitude:F3}°, {snap.TargetLongitude:F3}°";
            }
            snap.HasTarget = true;
            snap.TargetAltitude = Math.Max(0, vessel.mainBody.TerrainAltitude(snap.TargetLatitude, snap.TargetLongitude));
        }

        /// <summary>The black box's "land:" line, or null when there is nothing to predict.</summary>
        public static string Describe(Vessel vessel)
        {
            if (vessel == null || !vessel.mainBody.atmosphere || vessel.LandedOrSplashed || vessel.situation == Vessel.Situations.PRELAUNCH)
                return null;
            // In orbit above the atmosphere with the periapsis above it too: nothing to log every second.
            if (vessel.altitude > vessel.mainBody.atmosphereDepth && vessel.orbit != null && vessel.orbit.PeA > vessel.mainBody.atmosphereDepth)
                return null;
            Snapshot snap = Get(vessel);
            if (snap == null || snap.Sim == null)
                return null;
            DescentSim.Result sim = snap.Sim;
            string drag = double.IsNaN(snap.DragModel) ? string.Empty : $" dragm={snap.DragModel:F1} dragtf={snap.DragTailFirst:F1}";
            switch (sim.Outcome)
            {
                case DescentSim.Outcome.NoReentry:
                    return $"land: no reentry pe={sim.PeriapsisAltitude / 1000:F1}{drag}";
                case DescentSim.Outcome.TimedOut:
                    return $"land: not down within the time limit qmax={sim.MaxQ:F2}{drag} simms={sim.ComputeMilliseconds:F1} steps={sim.Steps}";
            }

            string line = $"land: lat={sim.Latitude:F4} lon={sim.Longitude:F4} tfall={sim.FlightTime:F0} vimp={sim.ImpactSpeed:F1} vzimp={sim.ImpactVerticalSpeed:F1}";
            if (snap.HasTarget)
                line += $" down={snap.MissDown / 1000:F2} cross={snap.MissCross / 1000:F2} miss={snap.MissDistance / 1000:F2}";
            if (sim.GateReached)
                line += $" gatevh={sim.GateHorizontalSpeed:F1} gatevz={sim.GateVerticalSpeed:F1}";
            line += $" qmax={sim.MaxQ:F2} qmaxalt={sim.MaxQAltitude / 1000:F1} qmaxmach={sim.MaxQMach:F2}" +
                    $" gmax={sim.MaxDecel / PhysicsGlobals.GravitationalAcceleration:F2} gmaxalt={sim.MaxDecelAltitude / 1000:F1}" +
                    $"{drag} simms={sim.ComputeMilliseconds:F1} steps={sim.Steps}";
            DescentSim.Result braked = snap.Braked;
            if (braked != null && braked.Outcome == DescentSim.Outcome.Landed)
            {
                line += $" | brake {BrakePlan.Describe()} thrust={snap.BrakeThrust:F0} blat={braked.Latitude:F4} blon={braked.Longitude:F4}" +
                        $" btfall={braked.FlightTime:F0} bvimp={braked.ImpactSpeed:F1}";
                if (snap.HasTarget)
                    line += $" bdown={snap.BrakedMissDown / 1000:F2} bcross={snap.BrakedMissCross / 1000:F2} bmiss={snap.BrakedMissDistance / 1000:F2}";
                if (braked.GateReached)
                    line += $" bgatevh={braked.GateHorizontalSpeed:F1} bgatevz={braked.GateVerticalSpeed:F1}";
                line += $" bqmax={braked.MaxQ:F2} bburn={braked.BrakeTime:F0} bdv={braked.BrakeDeltaV:F0} bfuel={braked.BrakeFuel:F2}";
            }
            else if (braked != null)
                line += $" | brake {BrakePlan.Describe()} {(braked.Outcome == DescentSim.Outcome.NoReentry ? "no reentry" : "not down")}";
            if (snap.HasTarget)
                line += $" | target {snap.TargetName}";
            return line;
        }
    }
}
