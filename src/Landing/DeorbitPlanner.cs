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
        /// How far the target is off the track of the vessel already falling, m (a great circle through where it comes down, its way there), and how far along it from there. In the
        /// target's own axes (<see cref="AlongTrack"/>) the figure is right only near the target: the heading of an inclined track changes along it, and 12° beyond a target under
        /// the track it read 28 km.
        /// </summary>
        public static double OffDescent(Vessel vessel, out double cross)
        {
            CelestialBody body = vessel.mainBody;
            cross = double.NaN;
            var target = new LandingPrediction.Snapshot { Vessel = vessel, Body = body };
            LandingPrediction.ReadTarget(vessel, target);
            if (!target.HasTarget)
                return double.NaN;
            DescentSim.Result fall = Fall(vessel, LandingPrediction.Table(vessel), vessel.CoMD - body.position, vessel.srf_velocity, 0, double.NaN);
            if (fall.Outcome != DescentSim.Outcome.Landed)
                return double.NaN;
            double along = AlongTrack(body, fall.Latitude, fall.Longitude, target.TargetLatitude, target.TargetLongitude, fall.TrackHeading, out cross);
            return Math.Abs(along) / body.Radius > MaxArc ? double.NaN : along;
        }

        /// <summary>How long the last <see cref="ThrottleForAim"/> took, ms.</summary>
        public static double AimMilliseconds { get; private set; }

        /// <summary>A run slower than this somewhere has stopped above the ground (the simulated braking ends at 30 m/s), m/s.</summary>
        private const double StoppedSpeed = 60;
        /// <summary>
        /// The share of the thrust the final is counted on, and its least margin over the weight: when the deorbit is planned, and during the entry (a little
        /// more, or the entry would brake harder than planned from the first second).
        /// </summary>
        private const double PlanShare = 0.7, PlanWeights = 1.2, EntryShare = 0.85, EntryWeights = 1.25;

        /// <summary>
        /// The throttle of the vacuum engines in the plan's band without which the final could not stop the vessel above the ground: a heavy vessel of a low
        /// thrust in thin air (Duna, 3 t/m², 2.4 times its weight there). 0: it lands without. The planned falls count it (<see cref="Fall"/>).
        /// </summary>
        public static double EntryBrake { get; private set; }
        /// <summary>Not even at full throttle the whole way (a capsule with parachutes and a weak engine): the entry spends no propellant on it.</summary>
        public static bool EntryHopeless { get; private set; }
        private static Vessel _entryBrakeOf;
        private static double _entryBrakeUntil;

        /// <summary>Finds <see cref="EntryBrake"/> for the vessel falling from its entry orbit, at most every 10 s of real time. Not for a vessel with an
        /// atmosphere part: its thrust down there is not known ahead.</summary>
        public static void MeasureEntryBrake(Vessel vessel)
        {
            if (_entryBrakeOf == vessel && Time.realtimeSinceStartup < _entryBrakeUntil)
                return;
            if (_entryBrakeOf != vessel)
                EntryHopeless = false;
            _entryBrakeOf = vessel;
            _entryBrakeUntil = Time.realtimeSinceStartup + 10;
            double before = EntryBrake;
            EntryBrake = 0;
            if (!DeorbitSettings.GuideEntry || !DeorbitSettings.GuideFinal || LandingAutopilot.Engines(vessel, true).Count > 0)
            {
                EntryHopeless = false;
                return;
            }
            CelestialBody body = vessel.mainBody;
            BrakePlan.Engines(vessel.parts, vessel.ReferenceTransform.up, 1, out double thrust, out double flow, out int count);
            if (count == 0 || !(thrust > 0))
            {
                EntryHopeless = false;
                return;
            }
            // the entry band is high in thin air, the final is down at the ground: there the thrust is what the air leaves of it
            BrakePlan.Engines(vessel.parts, vessel.ReferenceTransform.up, 1, out double low, out _, out _, body);
            if (!(low > 0))
            {
                if (!EntryHopeless)
                    Log.Info($"landing: {vessel.vesselName} on {body.bodyName}: the engines give no thrust at the ground");
                EntryHopeless = true;
                return;
            }
            double share = FinalShare(body, low / vessel.totalMass, PlanShare, PlanWeights);
            PlanePlanner.Circle c = PlanePlanner.CircleOf(vessel, Planetarium.GetUniversalTime(), out _);
            Vector3d r = c.R0 * c.Radius;
            Vector3d surface = Vector3d.Cross(c.H, c.R0) * c.Speed - Vector3d.Cross(body.angularVelocity, r);
            double[] table = LandingPrediction.Table(vessel);

            bool Stops(double throttle)
            {
                var sim = new DescentSim(body, vessel.totalMass, table);
                sim.SetBraking(BrakePlan.Top.Val, BrakePlan.Bottom.Val, thrust * throttle, flow * throttle);
                sim.SetFinal(low * share, flow * share);
                sim.SetDeorbit(0, body.Radius + DeorbitSettings.PeriapsisFor(body));
                DescentSim.Result result = sim.Run(r, surface, double.NaN, 4 * 3600);
                return result.Outcome == DescentSim.Outcome.Landed && result.MinSpeed <= StoppedSpeed;
            }

            bool hopeless = !Stops(1);
            if (!hopeless && !Stops(0))
            {
                double lo = 0, hi = 1;
                for (int i = 0; i < 8; i++)
                {
                    double mid = 0.5 * (lo + hi);
                    if (Stops(mid))
                        hi = mid;
                    else
                        lo = mid;
                }
                EntryBrake = hi;
            }
            if (hopeless != EntryHopeless || Math.Abs(EntryBrake - before) > 0.05)
                Log.Info($"landing: {vessel.vesselName} on {body.bodyName}: thrust {thrust / vessel.totalMass:F1} m/s², at the ground {low / vessel.totalMass:F1}, " +
                         (hopeless ? "no throttle of the entry and the final stops it above the ground: the entry brakes for the target and against heating only"
                             : EntryBrake > 0 ? $"the entry has to brake at {EntryBrake:F2} between {BrakePlan.Top.Val / 1000:F0} and {BrakePlan.Bottom.Val / 1000:F0} km for the final to stop it"
                             : "the final stops it by itself"));
            EntryHopeless = hopeless;
        }

        private static double FinalShare(CelestialBody body, double fullAccel, double share, double weights) =>
            Math.Min(1, Math.Max(share, weights * body.GeeASL * PhysicsGlobals.GravitationalAcceleration / fullAccel));

        /// <summary>
        /// The steady throttle of the rocket engines along the axis, between top and bottom (m above sea level), that
        /// brings the fall down aim m along the track from the target (bisection: more throttle, shorter fall). 0 when
        /// even without braking it comes down short, 1 when even full braking leaves it long. downFree / downFull: the
        /// misses without braking and at full throttle (for the log: as of the last time it had to be tried); NaN throttle when there is no target or the fall does not end near.
        /// </summary>
        /// <param name="final">the entry of a vessel whose thrust in the final is known: enough throttle for the final, at EntryShare of the thrust from the band's
        /// bottom, to stop above the ground and not beyond the target</param>
        /// <param name="toStop">the final itself: the throttle must stop the vessel above the ground too; short of the target only from FinalLateThrottle on</param>
        /// <param name="begun">that braking has begun: short of the target it goes on with a tenth to spare (round FinalLateThrottle it went on and off every second)</param>
        public static double ThrottleForAim(Vessel vessel, double aim, double top, double bottom, out double downFree, out double downFull,
            double fullThrustOverride = double.NaN, bool final = false, bool toStop = false, bool begun = false)
        {
            var watch = Stopwatch.StartNew();
            try
            {
                return FindThrottle(vessel, aim, top, bottom, out downFree, out downFull, fullThrustOverride, final, toStop, begun);
            }
            finally
            {
                AimMilliseconds = watch.Elapsed.TotalMilliseconds;
            }
        }

        private static double FindThrottle(Vessel vessel, double aim, double top, double bottom, out double downFree, out double downFull,
            double fullThrustOverride, bool final, bool toStop, bool begun)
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

            // the final is down at the ground: there the thrust is what the air leaves of it, as in the plan of the deorbit (MeasureEntryBrake)
            double low = fullThrust;
            if (final)
                BrakePlan.Engines(vessel.parts, nose, 1, out low, out _, out _, body);

            double DownAt(double throttle, double finalThrottle, out bool stops)
            {
                var sim = new DescentSim(body, vessel.totalMass, table);
                sim.SetBraking(top, bottom, fullThrust * throttle, fullFlow * throttle);
                sim.SetFinal(low * finalThrottle, fullFlow * finalThrottle);
                DescentSim.Result result = sim.Run(vessel.CoMD - body.position, vessel.srf_velocity, double.NaN, 4 * 3600);
                stops = result.MinSpeed <= StoppedSpeed;
                if (result.Outcome != DescentSim.Outcome.Landed)
                    return double.NaN;
                return AlongTrack(body, target.TargetLatitude, target.TargetLongitude, result.Latitude, result.Longitude, result.TrackHeading, out _);
            }

            // The least throttle from lo up that is enough; 1 when none is. Asked every second, the answer hardly moves: looked for round the last one first (a run
            // of the fall from high up takes some 10 ms, and all eleven of them every second were seen as a jerk of the picture).
            double Least(double lo, Func<double, bool> enough, ref double last)
            {
                double hi = 1, from = Math.Max(lo, last - AimStep), to = last + AimStep;
                bool near = to > lo && to < 1 && enough(to);   // no last one: NaN
                if (near)
                {
                    hi = to;
                    if (from > lo && enough(from))
                        hi = from;
                    else
                        lo = Math.Max(lo, from);
                }
                else if (!enough(1))
                    return last = 1;
                else if (to < 1)
                    lo = Math.Max(lo, to);
                while (hi - lo > 0.002)
                {
                    double mid = 0.5 * (lo + hi);
                    if (enough(mid))
                        hi = mid;
                    else
                        lo = mid;
                }
                return last = 0.5 * (lo + hi);
            }

            if (_aimOf != vessel || _aimToStop != toStop)
            {
                _aimOf = vessel;
                _aimToStop = toStop;
                _lastWanted = _lastFinal = _lastFull = double.NaN;
            }
            downFree = DownAt(0, 0, out bool freeStops);
            if (double.IsNaN(downFree))
                return double.NaN;
            if (count == 0)
                return 0;
            double wanted = 0;
            bool Near(double throttle)
            {
                double down = DownAt(throttle, 0, out bool stops);
                if (throttle >= 1)
                    _lastFull = down;
                return (double.IsNaN(down) || down <= aim) && (stops || !toStop);
            }
            if (downFree > aim || toStop && !freeStops)
                wanted = Least(0, Near, ref _lastWanted);
            downFull = _lastFull;
            if (toStop && downFree <= aim)
                return begun ? Math.Min(1, 1.1 * wanted) : wanted < FinalLateThrottle ? 0 : wanted;
            if (!final)
                return wanted;

            if (!(low > 0))
                return wanted;
            double share = FinalShare(body, low / vessel.totalMass, EntryShare, EntryWeights);
            bool Finishes(double throttle)
            {
                double down = DownAt(throttle, share, out bool stops);
                return double.IsNaN(down) || stops && down <= 0;
            }
            // no throttle is enough: brake for the target only, the propellant is of more use near the ground
            return wanted >= 1 || Finishes(wanted) || !Finishes(1) ? wanted : Least(wanted, Finishes, ref _lastFinal);
        }

        /// <summary>The throttle is looked for this far to both sides of the last answer first.</summary>
        private const double AimStep = 0.015;
        private static Vessel _aimOf;
        private static bool _aimToStop;
        private static double _lastWanted, _lastFinal, _lastFull;

        /// <summary>The final brakes from here on whatever else says it is early: hardly any thrust is left over.</summary>
        internal const double FinalLateThrottle = 0.8;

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
        /// may be made up, as the plane planner's circular entry orbit), with the braking plan when it is on (at least <see cref="EntryBrake"/>) and a
        /// deorbit burn inSeconds later down to periapsisRadius (NaN: no burn).
        /// </summary>
        public static DescentSim.Result Fall(Vessel vessel, double[] table, Vector3d position, Vector3d surfaceVelocity, double inSeconds,
            double periapsisRadius)
        {
            var sim = new DescentSim(vessel.mainBody, vessel.totalMass, table);
            double throttle = Math.Max(BrakePlan.Enabled ? BrakePlan.Throttle.Val : 0, _entryBrakeOf == vessel ? EntryBrake : 0);
            if (throttle > 0)
            {
                BrakePlan.Engines(vessel.parts, vessel.ReferenceTransform.up, throttle, out double thrust, out double flow, out _);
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
