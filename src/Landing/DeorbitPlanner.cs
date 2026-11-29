using System;
using System.Diagnostics;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// When to burn for the descent: the fall of <see cref="DescentSim"/> (with the braking plan when it is on) is
    /// tried with a deorbit burn at times over the coming orbit, each burn just enough to bring the periapsis down to
    /// the chosen height; the time whose fall ends the chosen overshoot beyond MechJeb's target is found by a scan and
    /// a bisection. Main thread only (the game's atmosphere and terrain calls); a plan costs some tenths of a second.
    /// </summary>
    internal static class DeorbitPlanner
    {
        public class Plan
        {
            public bool Found;
            /// <summary>Why not (localization tag), or null.</summary>
            public string Problem;
            public double UT, DeltaV, Down, Cross, FlightTime;
            public int Tries;
            public double Milliseconds;
        }

        /// <summary>Scan step over the coming orbit, s.</summary>
        private const double ScanStep = 45;

        /// <summary>A fall ending further than this from the target is not looked at (the miss along the track wraps round the body).</summary>
        private const double MaxArc = Math.PI / 2;

        public static Plan Find(Vessel vessel, double earliest, double latest, double periapsisAltitude, double overshoot)
        {
            var watch = Stopwatch.StartNew();
            var plan = new Plan();
            CelestialBody body = vessel.mainBody;
            var target = new LandingPrediction.Snapshot { Vessel = vessel, Body = body };
            LandingPrediction.ReadTarget(vessel, target);
            if (!target.HasTarget)
            {
                plan.Problem = "#LOC_MJTweaks_LA_ErrNoTarget";
                return plan;
            }
            double[] table = LandingPrediction.Table(vessel);
            double now = Planetarium.GetUniversalTime();
            double periapsisRadius = body.Radius + periapsisAltitude;

            double Try(double ut, out double cross, out DescentSim.Result result) =>
                Down(vessel, target, table, ut - now, periapsisRadius, out cross, out result);

            double prevUT = double.NaN, prevDown = double.NaN;
            double lo = double.NaN, hi = double.NaN;
            for (double ut = earliest; ut <= latest; ut += ScanStep)
            {
                double down = Try(ut, out _, out _);
                plan.Tries++;
                if (!double.IsNaN(down) && !double.IsNaN(prevDown) && prevDown < overshoot && down >= overshoot)
                {
                    lo = prevUT;
                    hi = ut;
                    break;
                }
                prevUT = ut;
                prevDown = down;
            }
            if (double.IsNaN(lo))
            {
                plan.Problem = "#LOC_MJTweaks_LA_ErrNoWindow";
                plan.Milliseconds = watch.Elapsed.TotalMilliseconds;
                return plan;
            }

            for (int i = 0; i < 16 && hi - lo > 0.2; i++)
            {
                double mid = 0.5 * (lo + hi);
                double down = Try(mid, out _, out _);
                plan.Tries++;
                if (double.IsNaN(down) || down >= overshoot)
                    hi = mid;
                else
                    lo = mid;
            }

            plan.UT = 0.5 * (lo + hi);
            plan.Down = Try(plan.UT, out plan.Cross, out DescentSim.Result best);
            plan.Tries++;
            plan.DeltaV = best.DeorbitDeltaV;
            plan.FlightTime = best.FlightTime - (plan.UT - now);
            plan.Found = !double.IsNaN(plan.Down);
            if (!plan.Found)
                plan.Problem = "#LOC_MJTweaks_LA_ErrNoWindow";
            plan.Milliseconds = watch.Elapsed.TotalMilliseconds;
            return plan;
        }

        /// <summary>
        /// The miss along the track (m, + beyond the target) of the fall from now, with the braking plan when it is on,
        /// and with a burn inSeconds from now down to periapsisRadius (NaN: no burn): for the trims after the main burn.
        /// </summary>
        public static double Now(Vessel vessel, double inSeconds, double periapsisRadius, out double cross)
        {
            CelestialBody body = vessel.mainBody;
            var target = new LandingPrediction.Snapshot { Vessel = vessel, Body = body };
            LandingPrediction.ReadTarget(vessel, target);
            cross = double.NaN;
            if (!target.HasTarget)
                return double.NaN;
            return Down(vessel, target, LandingPrediction.Table(vessel), inSeconds, periapsisRadius, out cross, out _);
        }

        /// <summary>
        /// The steady throttle of the rocket engines along the axis, between top and bottom (m above sea level), that
        /// brings the fall down aim m along the track from the target (bisection: more throttle, shorter fall). 0 when
        /// even without braking it comes down short, 1 when even full braking leaves it long. downFree / downFull: the
        /// misses without braking and at full throttle; NaN throttle when there is no target or the fall does not end near.
        /// </summary>
        public static double ThrottleForAim(Vessel vessel, double aim, double top, double bottom, out double downFree, out double downFull,
            double fullThrustOverride = double.NaN)
        {
            CelestialBody body = vessel.mainBody;
            var target = new LandingPrediction.Snapshot { Vessel = vessel, Body = body };
            LandingPrediction.ReadTarget(vessel, target);
            downFree = downFull = double.NaN;
            if (!target.HasTarget)
                return double.NaN;
            double[] table = LandingPrediction.Table(vessel);
            Vector3d nose = vessel.ReferenceTransform.up;
            BrakePlan.Engines(vessel.parts, nose, 1, out double fullThrust, out double fullFlow, out int count);
            // All the running engines (the final, air-breathers included): their propellant flow is not tracked.
            if (!double.IsNaN(fullThrustOverride))
            {
                fullThrust = fullThrustOverride;
                fullFlow = 0;
                count = fullThrust > 0 ? 1 : 0;
            }

            double DownAt(double throttle)
            {
                var sim = new DescentSim(body, vessel.totalMass, table);
                sim.SetBraking(top, bottom, fullThrust * throttle, fullFlow * throttle);
                DescentSim.Result result = sim.Run(vessel.CoMD - body.position, vessel.srf_velocity, double.NaN, 4 * 3600);
                if (result.Outcome != DescentSim.Outcome.Landed)
                    return double.NaN;
                return AlongTrack(body, target.TargetLatitude, target.TargetLongitude, result.Latitude, result.Longitude, result.TrackHeading, out _);
            }

            downFree = DownAt(0);
            if (double.IsNaN(downFree))
                return double.NaN;
            if (downFree <= aim || count == 0)
                return 0;
            downFull = DownAt(1);
            if (double.IsNaN(downFull) || downFull >= aim)
                return 1;
            double lo = 0, hi = 1;
            for (int i = 0; i < 10; i++)
            {
                double mid = 0.5 * (lo + hi);
                double down = DownAt(mid);
                if (double.IsNaN(down) || down < aim)
                    hi = mid;
                else
                    lo = mid;
            }
            return 0.5 * (lo + hi);
        }

        /// <summary>The fall with a deorbit burn inSeconds from now to periapsisRadius (NaN: no burn); NaN when it does not land near.</summary>
        private static double Down(Vessel vessel, LandingPrediction.Snapshot target, double[] table, double inSeconds,
            double periapsisRadius, out double cross, out DescentSim.Result result)
        {
            CelestialBody body = vessel.mainBody;
            result = Fall(vessel, table, vessel.CoMD - body.position, vessel.srf_velocity, inSeconds, periapsisRadius);
            cross = double.NaN;
            if (result.Outcome != DescentSim.Outcome.Landed)
                return double.NaN;
            double down = AlongTrack(body, target.TargetLatitude, target.TargetLongitude, result.Latitude, result.Longitude,
                result.TrackHeading, out cross);
            return Math.Abs(down) / body.Radius > MaxArc ? double.NaN : down;
        }

        /// <summary>
        /// The fall of the vessel from a state (position from the body's centre and surface velocity, world axes; it
        /// may be made up, as the plane planner's circular entry orbit), with the braking plan when it is on and a
        /// deorbit burn inSeconds later down to periapsisRadius (NaN: no burn).
        /// </summary>
        public static DescentSim.Result Fall(Vessel vessel, double[] table, Vector3d position, Vector3d surfaceVelocity, double inSeconds,
            double periapsisRadius)
        {
            var sim = new DescentSim(vessel.mainBody, vessel.totalMass, table);
            if (BrakePlan.Enabled)
            {
                BrakePlan.Engines(vessel.parts, vessel.ReferenceTransform.up, out double thrust, out double flow, out _);
                sim.SetBraking(BrakePlan.Top.Val, BrakePlan.Bottom.Val, thrust, flow);
            }
            if (!double.IsNaN(periapsisRadius))
                sim.SetDeorbit(Math.Max(0, inSeconds), periapsisRadius);
            return sim.Run(position, surfaceVelocity, double.NaN, Math.Max(0, inSeconds) + 4 * 3600);
        }

        /// <summary>
        /// Distance of a point from the target along the track's great circle, m (+ beyond), from the angle round the
        /// body, so it stays right however far the point is; cross: off the track, m (+ right).
        /// </summary>
        public static double AlongTrack(CelestialBody body, double targetLat, double targetLon, double lat, double lon,
            double heading, out double cross)
        {
            Geo.Axes(body, targetLat, targetLon, out Vector3d up, out Vector3d north, out Vector3d east);
            double h = heading * Mathf.Deg2Rad;
            Vector3d along = north * Math.Cos(h) + east * Math.Sin(h);
            Vector3d right = -north * Math.Sin(h) + east * Math.Cos(h);
            Vector3d point = body.GetSurfaceNVector(lat, lon);
            cross = Math.Asin(Math.Max(-1, Math.Min(1, Vector3d.Dot(point, right)))) * body.Radius;
            return Math.Atan2(Vector3d.Dot(point, along), Vector3d.Dot(point, up)) * body.Radius;
        }
    }
}
