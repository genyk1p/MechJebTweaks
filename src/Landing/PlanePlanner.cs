using System;
using System.Collections.Generic;
using System.Diagnostics;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// Decision 2 of todo/landing-autopilot.md: the orbit's plane brought over the target before the deorbit.
    ///
    /// The vessel waits on the circular entry orbit. After a deorbit burn it lands where <see cref="FallModel"/> says:
    /// a fixed point relative to the burn point and the orbit (found once by <see cref="DescentSim"/>), Tau s later.
    /// The target turns with the body. A pass whose landing point is abeam the target (same angle along the orbit)
    /// misses it only sideways, by an angle; the plane is turned by that angle about the axis a quarter orbit before the
    /// landing point, which moves the landing point straight sideways onto the target (low turn, 2·v·sin(angle/2)).
    /// The cheaper way for big angles: raise the apoapsis, turn there where the vessel is slow, come back down (high
    /// turn: the axis is the apoapsis line, the angle and the pass come out of one equation). Burns are impulsive and
    /// orbits Kepler's, so a turn is planned again on the real orbit after each burn.
    /// All vectors are from the body's centre in the world axes of the moment of planning; the body turns about its
    /// angular velocity (the way <see cref="DescentSim"/> sees it).
    /// </summary>
    internal static class PlanePlanner
    {
        /// <summary>The landing point after a deorbit burn: C1 out from the centre, C2 along the motion, C3 along the orbit's normal (unit vector), Tau s after the burn.</summary>
        internal class FallModel
        {
            public double Tau, C1, C2, C3;
        }

        /// <summary>A circular orbit: the position direction at UT0, the normal (along r × v), the radius, the angular rate.</summary>
        internal struct Circle
        {
            public Vector3d R0, H;
            public double UT0, Radius, Rate;

            public Vector3d At(double ut) => Rotate(R0, H, Rate * (ut - UT0));
            public double Period => 2 * Math.PI / Rate;
            public double Speed => Radius * Rate;
        }

        internal class Turn
        {
            public bool High;
            public double LandUT, DeorbitUT;
            /// <summary>The plane's turn about Axis, rad.</summary>
            public double Angle;
            public Vector3d Axis;
            /// <summary>Low: the burn (the vessel on the axis). High: the burn at the apoapsis.</summary>
            public double NodeUT;
            /// <summary>High: the prograde burn raising the apoapsis to ApoapsisRadius, and the one back at the periapsis.</summary>
            public double RaiseUT, LowerUT, ApoapsisRadius, RaiseDeltaV;
            public double TurnDeltaV, DeltaV;
        }

        /// <summary>Burns this close to now are not planned (time to turn), s.</summary>
        public const double NodeLead = 120;
        /// <summary>The turns are looked for over this many entry orbits at most.</summary>
        private const double MaxOrbits = 80;
        /// <summary>The turn burn at least this long before the deorbit burn, s.</summary>
        public const double DeorbitGap = 600;

        // ---------------------------------------------------------------- geometry

        /// <summary>v turned by angle about the unit axis k (d/dangle = k × v, as the body's surface turns with ω × r).</summary>
        public static Vector3d Rotate(Vector3d v, Vector3d k, double angle)
        {
            double c = Math.Cos(angle), s = Math.Sin(angle);
            return v * c + Vector3d.Cross(k, v) * s + k * (Vector3d.Dot(k, v) * (1 - c));
        }

        /// <summary>The angle about the unit axis a that turns from's projection onto to's (rad, signed as <see cref="Rotate"/>).</summary>
        public static double AngleAbout(Vector3d from, Vector3d to, Vector3d a)
        {
            Vector3d f = from - Vector3d.Dot(from, a) * a, t = to - Vector3d.Dot(to, a) * a;
            return Math.Atan2(Vector3d.Dot(a, Vector3d.Cross(f, t)), Vector3d.Dot(f, t));
        }

        /// <summary>Where a surface direction of now points dt s later (the body turns).</summary>
        public static Vector3d WithBody(CelestialBody body, Vector3d direction, double dt)
        {
            Vector3d omega = body.angularVelocity;
            double rate = omega.magnitude;
            return rate > 0 ? Rotate(direction, omega / rate, rate * dt) : direction;
        }

        private static Vector3d Landing(Circle c, FallModel f, double deorbitUT)
        {
            Vector3d r = c.At(deorbitUT);
            return f.C1 * r + f.C2 * Vector3d.Cross(c.H, r) + f.C3 * c.H;
        }

        // ---------------------------------------------------------------- the circle and the fall

        /// <summary>
        /// The entry orbit the vessel will be on, a circle in its present plane, and from when (ready): by the burns of LandingAutopilot.PlanNext. On the
        /// way there the vessel goes round to another point and the body turns under it (the passes were counted from now: from 150-250 km up the
        /// picked one was gone in half of the cases once the vessel was down on the entry orbit).
        /// </summary>
        public static Circle CircleOf(Vessel vessel, double now, out double ready)
        {
            Orbit orbit = vessel.orbit;
            CelestialBody body = orbit.referenceBody;
            const double tolerance = LandingAutopilot.EntryTolerance;
            double radius = body.Radius + DeorbitSettings.EntryAltitudeFor(body);
            Vector3d r = orbit.WorldBCIPositionAtUT(now), v = orbit.WorldOrbitalVelocityAtUT(now);
            Vector3d at = r;
            ready = now;
            double HalfTo(double from, double to) => Math.PI * Math.Sqrt(Math.Pow(0.5 * (from + to), 3) / body.gravParameter);
            double Next(bool apoapsis)
            {
                double first = now + LandingAutopilot.BurnLead;
                // On the way in, before the capture, there are no apsides to wait for (MechJeb throws on the apoapsis of a hyperbola).
                if (orbit.eccentricity >= 1 || orbit.eccentricity < 1e-4)
                    return first;
                double apsis = apoapsis ? orbit.NextApoapsisTime(now) : orbit.NextPeriapsisTime(now);
                if (double.IsNaN(apsis))
                    return first;
                while (apsis < first)
                    apsis += orbit.period;
                return apsis;
            }

            bool high = orbit.PeR > radius + tolerance, apoapsisHigh = orbit.ApR > radius + tolerance, apoapsisLow = orbit.ApR < radius - tolerance;
            bool there = Math.Abs(orbit.ApR - radius) <= tolerance && Math.Abs(orbit.PeR - radius) <= tolerance;
            if (there)
                radius = orbit.semiMajorAxis;
            else if (high || apoapsisLow)
            {
                // the periapsis down to the entry altitude (from the apoapsis), or the apoapsis up to it (from the periapsis): there half an ellipse later
                double burn = Next(high);
                at = orbit.WorldBCIPositionAtUT(burn);
                ready = burn + HalfTo(at.magnitude, radius);
                at = -at;
            }
            else
            {
                // one apsis is there already: made circular at it
                ready = Next(!apoapsisHigh);
                at = orbit.WorldBCIPositionAtUT(ready);
                if (apoapsisHigh && orbit.PeR < radius - tolerance)
                {
                    ready += HalfTo(at.magnitude, radius);
                    at = -at;
                }
            }
            return new Circle
            {
                R0 = at.normalized, H = Vector3d.Cross(r, v).normalized, UT0 = ready, Radius = radius,
                Rate = Math.Sqrt(body.gravParameter / (radius * radius * radius))
            };
        }

        /// <summary>The fall after a deorbit burn at the circle's UT0 (the descent periapsis, the braking plan as set); null if it does not land.</summary>
        public static FallModel Fall(Vessel vessel, Circle c)
        {
            CelestialBody body = vessel.mainBody;
            Vector3d r = c.R0 * c.Radius;
            Vector3d v = Vector3d.Cross(c.H, c.R0) * c.Speed;
            Vector3d surface = v - Vector3d.Cross(body.angularVelocity, r);
            DescentSim.Result result = DeorbitPlanner.Fall(vessel, LandingPrediction.Table(vessel), r, surface, 0,
                body.Radius + DeorbitSettings.PeriapsisFor(body));
            if (result.Outcome != DescentSim.Outcome.Landed)
                return null;
            Vector3d land = WithBody(body, body.GetSurfaceNVector(result.Latitude, result.Longitude), result.FlightTime);
            Vector3d s = Vector3d.Cross(c.H, c.R0);
            return new FallModel
            {
                Tau = result.FlightTime,
                C1 = Vector3d.Dot(land, c.R0), C2 = Vector3d.Dot(land, s), C3 = Vector3d.Dot(land, c.H)
            };
        }

        // ---------------------------------------------------------------- low turn

        /// <summary>
        /// Every pass (landing UT within from..to) whose landing point is abeam the target, with the low turn that puts
        /// it on the target; passes whose turn cannot be burned in time are left out, but for those that need none (within FineCross: NodeUT is NaN when there is
        /// no time for one). target: its direction now; from: the vessel is on the circle.
        /// </summary>
        public static List<Turn> LowTurns(CelestialBody body, Circle c, FallModel f, Vector3d target, double now, double from, double to)
        {
            var turns = new List<Turn>();
            // The target's angle ahead of the landing point along the orbit: falls through 0 once a pass.
            double Ahead(double land) => AngleAbout(Landing(c, f, land - f.Tau), WithBody(body, target, land - now), c.H);

            double step = c.Period / 36;
            double start = from + LandingAutopilot.BurnLead + f.Tau;
            double prevT = start, prev = Ahead(start);
            // One step past the end: a pass just before it is bracketed whatever the grid's phase.
            for (double t = start + step; t <= to + step; t += step)
            {
                double u = Ahead(t);
                if (prev > 0 && u <= 0 && prev - u < Math.PI)
                {
                    double lo = prevT, hi = t;
                    for (int i = 0; i < 30; i++)
                    {
                        double mid = 0.5 * (lo + hi);
                        if (Ahead(mid) > 0)
                            lo = mid;
                        else
                            hi = mid;
                    }
                    double land = 0.5 * (lo + hi);
                    Turn turn = land <= to ? LowTurn(body, c, f, target, now, from, land) : null;
                    if (turn != null)
                        turns.Add(turn);
                }
                prevT = t;
                prev = u;
            }
            return turns;
        }

        /// <summary>The low turn for a pass abeam the target: about the axis a quarter orbit before the landing point, burned on the earliest pass over it.</summary>
        private static Turn LowTurn(CelestialBody body, Circle c, FallModel f, Vector3d target, double now, double from, double land)
        {
            Vector3d l = Landing(c, f, land - f.Tau);
            Vector3d inPlane = (l - Vector3d.Dot(l, c.H) * c.H).normalized;
            Vector3d axis = Rotate(inPlane, c.H, -Math.PI / 2);
            double angle = AngleAbout(l, WithBody(body, target, land - now), axis);
            double deorbit = land - f.Tau;
            // The vessel is on the axis line twice an orbit (at the axis and opposite it).
            double phase = AngleAbout(c.R0, axis, c.H);
            if (phase < 0)
                phase += 2 * Math.PI;
            double first = c.UT0 + phase / c.Rate;
            double node = double.NaN;
            first -= Math.Ceiling((first - from) / c.Period) * c.Period;
            for (double t = first; t < deorbit; t += c.Period / 2)
                if (t >= from + NodeLead && t <= deorbit - DeorbitGap)
                {
                    node = t;
                    break;
                }
            if (double.IsNaN(node) && Math.Abs(angle) * body.Radius > LandingAutopilot.FineCross)
                return null;
            double dv = 2 * c.Speed * Math.Sin(Math.Abs(angle) / 2);
            return new Turn { LandUT = land, DeorbitUT = deorbit, Angle = angle, Axis = axis, NodeUT = node, TurnDeltaV = dv, DeltaV = dv };
        }

        /// <summary>
        /// The earliest of the turns (landing before until) within 1 m/s or 5 % of the cheapest: not a day's wait for a
        /// tenth of a m/s. Null if none.
        /// </summary>
        public static Turn Cheapest(List<Turn> turns, double until)
        {
            double least = double.MaxValue;
            foreach (Turn t in turns)
                if (t.LandUT <= until)
                    least = Math.Min(least, t.DeltaV);
            foreach (Turn t in turns)
                if (t.LandUT <= until && t.DeltaV <= least + Math.Max(1, 0.05 * least))
                    return t;
            return null;
        }

        // ---------------------------------------------------------------- high turn

        /// <summary>
        /// The cheapest high turn from the circle: the apoapsis raised to apoapsisRadius by a prograde burn at some point
        /// of the next orbit after start, the plane turned at the apoapsis, the orbit made circular again at the
        /// periapsis, the landing before until.
        /// </summary>
        public static Turn HighTurn(CelestialBody body, Circle c, FallModel f, Vector3d target, double now, double start,
            double apoapsisRadius, double until)
        {
            double mu = body.gravParameter, r = c.Radius;
            double a1 = 0.5 * (r + apoapsisRadius);
            double half = Math.PI * Math.Sqrt(a1 * a1 * a1 / mu);
            double raise = Math.Sqrt(mu * (2 / r - 1 / a1)) - c.Speed;
            double apSpeed = Math.Sqrt(mu * (2 / apoapsisRadius - 1 / a1));
            Turn best = null;
            for (int k = 0; k < 36; k++)
            {
                double raiseUT = start + NodeLead + k * c.Period / 36;
                Vector3d at = c.At(raiseUT);
                Vector3d axis = -at;
                // Back at the periapsis (the same point: it lies on the axis) a full ellipse later, circular again.
                var after = new Circle { R0 = at, H = c.H, UT0 = raiseUT + 2 * half, Radius = r, Rate = c.Rate };
                foreach (double land in HighPasses(body, after, f, target, axis, now, after.UT0 + DeorbitGap + f.Tau, until))
                {
                    double angle = AngleAbout(Landing(after, f, land - f.Tau), WithBody(body, target, land - now), axis);
                    double turnDv = 2 * apSpeed * Math.Sin(Math.Abs(angle) / 2);
                    double dv = 2 * raise + turnDv;
                    if (best == null || dv < best.DeltaV - 0.01)
                        best = new Turn
                        {
                            High = true, LandUT = land, DeorbitUT = land - f.Tau, Angle = angle, Axis = axis, NodeUT = raiseUT + half,
                            RaiseUT = raiseUT, LowerUT = after.UT0, ApoapsisRadius = apoapsisRadius, RaiseDeltaV = raise,
                            TurnDeltaV = turnDv, DeltaV = dv
                        };
                }
            }
            return best;
        }

        /// <summary>Landing UTs (from..to) at which a turn about the fixed axis can put the landing point onto the target.</summary>
        private static IEnumerable<double> HighPasses(CelestialBody body, Circle after, FallModel f, Vector3d target, Vector3d axis,
            double now, double from, double to)
        {
            double G(double land) => Vector3d.Dot(axis, Landing(after, f, land - f.Tau) - WithBody(body, target, land - now));

            double step = after.Period / 24;
            double prevT = from, prev = G(from);
            for (double t = from + step; t <= to; t += step)
            {
                double g = G(t);
                if (prev <= 0 != g <= 0)
                {
                    double lo = prevT, hi = t, glo = prev;
                    for (int i = 0; i < 25; i++)
                    {
                        double mid = 0.5 * (lo + hi);
                        double gm = G(mid);
                        if (gm <= 0 == glo <= 0)
                        {
                            lo = mid;
                            glo = gm;
                        }
                        else
                            hi = mid;
                    }
                    yield return 0.5 * (lo + hi);
                }
                prevT = t;
                prev = g;
            }
        }

        /// <summary>
        /// The turn at the apoapsis of the real raised orbit: about its apoapsis line, for the pass nearest landNear,
        /// with the orbit made circular at the periapsis after it.
        /// </summary>
        public static Turn TurnAtApoapsis(Vessel vessel, FallModel f, Vector3d target, double now, double landNear)
        {
            Orbit orbit = vessel.orbit;
            CelestialBody body = orbit.referenceBody;
            double apUT = orbit.NextApoapsisTime(now);
            double peUT = apUT + orbit.period / 2;
            Vector3d ap = orbit.WorldBCIPositionAtUT(apUT), pe = orbit.WorldBCIPositionAtUT(peUT);
            Vector3d h = Vector3d.Cross(ap, orbit.WorldOrbitalVelocityAtUT(apUT)).normalized;
            double radius = pe.magnitude;
            var after = new Circle
            {
                R0 = pe.normalized, H = h, UT0 = peUT, Radius = radius,
                Rate = Math.Sqrt(body.gravParameter / (radius * radius * radius))
            };
            Vector3d axis = ap.normalized;
            Turn best = null;
            foreach (double land in HighPasses(body, after, f, target, axis, now, Math.Max(peUT + DeorbitGap + f.Tau, landNear - 1.5 * after.Period),
                         landNear + 1.5 * after.Period))
            {
                double angle = AngleAbout(Landing(after, f, land - f.Tau), WithBody(body, target, land - now), axis);
                double dv = 2 * orbit.WorldOrbitalVelocityAtUT(apUT).magnitude * Math.Sin(Math.Abs(angle) / 2);
                if (best == null || dv < best.DeltaV - 0.01)
                    best = new Turn
                    {
                        High = true, LandUT = land, DeorbitUT = land - f.Tau, Angle = angle, Axis = axis, NodeUT = apUT, LowerUT = peUT,
                        TurnDeltaV = dv, DeltaV = dv
                    };
            }
            return best;
        }

        /// <summary>The burn of a turn at UT on the real orbit: the velocity turned about the axis (the vessel is on it), world axes.</summary>
        public static Vector3d TurnBurn(Orbit orbit, Turn turn, double ut)
        {
            Vector3d v = orbit.WorldOrbitalVelocityAtUT(ut);
            return Rotate(v, turn.Axis, turn.Angle) - v;
        }

        /// <summary>How long the vacuum part of the landing burns for dv, s (NaN without thrust).</summary>
        public static double BurnSeconds(Vessel vessel, double dv)
        {
            BrakePlan.Engines(vessel.parts, vessel.ReferenceTransform.up, 1, out double thrust, out double flow, out _);
            if (!(thrust > 0))
                return double.NaN;
            double mass = vessel.totalMass;
            if (!(flow > 0))
                return dv * mass / thrust;
            double exhaust = thrust / flow;
            return mass / flow * (1 - Math.Exp(-dv / exhaust));
        }

        // ---------------------------------------------------------------- the choice in the window

        internal class Option
        {
            public Turn Turn;
            /// <summary>Low: which of the waits it is for (1 - the usual one): the same in every count, unlike <see cref="Window"/>.</summary>
            public int Wait;
            /// <summary>Low: the landing at most this long from now, s. High: the apoapsis radius, m.</summary>
            public double Window, ApoapsisRadius;
            public double BurnSeconds;
        }

        internal class Choice
        {
            /// <summary>Why nothing could be planned (localization tag), or null.</summary>
            public string Problem;
            /// <summary>The target comes under the orbit within the usual wait (a turn within CrossLimit): no choice needed.</summary>
            public bool Fine;
            public Turn Default;
            public readonly List<Option> Options = new List<Option>();
            public double Milliseconds;
        }

        /// <summary>
        /// Whether the plane needs turning, and the ways to do it: low turns for landings within longer and longer waits
        /// (each kept only if clearly cheaper), and the best high turn (if cheaper than the low ones).
        /// </summary>
        public static Choice Options(Vessel vessel, double crossLimit)
        {
            var watch = Stopwatch.StartNew();
            var choice = new Choice();
            CelestialBody body = vessel.mainBody;
            var snap = new LandingPrediction.Snapshot { Vessel = vessel, Body = body };
            LandingPrediction.ReadTarget(vessel, snap);
            if (!snap.HasTarget)
            {
                choice.Problem = "#LOC_MJTweaks_LA_ErrNoTarget";
                return choice;
            }
            double now = Planetarium.GetUniversalTime();
            DeorbitPlanner.MeasureEntryBrake(vessel);
            Circle c = CircleOf(vessel, now, out double ready);
            FallModel f = Fall(vessel, c);
            if (f == null)
            {
                choice.Problem = "#LOC_MJTweaks_LA_ErrNoFall";
                return choice;
            }
            Vector3d target = body.GetSurfaceNVector(snap.TargetLatitude, snap.TargetLongitude);
            double defaultUntil = ready + LandingAutopilot.DefaultDeorbitWait(vessel.orbit, c.Period) + f.Tau;
            double day = Math.Abs(body.rotationPeriod) > 0 ? Math.Abs(body.rotationPeriod) : 6 * 3600;
            // four turns of the body, but no more than MaxOrbits: with a day of weeks the search took seconds
            double last = ready + Math.Min(4 * day, MaxOrbits * c.Period);
            List<Turn> low = LowTurns(body, c, f, target, now, ready, last);

            choice.Default = Cheapest(low, defaultUntil);
            if (choice.Default != null && Math.Abs(choice.Default.Angle) * body.Radius <= crossLimit)
            {
                choice.Fine = true;
                choice.Milliseconds = watch.Elapsed.TotalMilliseconds;
                return choice;
            }

            double cheapest = double.MaxValue;
            int kind = 0;
            foreach (double wait in new[] { defaultUntil, ready + day / 2, ready + day, ready + 2 * day, last })
            {
                kind++;
                double until = Math.Min(wait, Math.Max(last, defaultUntil));
                Turn t = Cheapest(low, until);
                if (t == null || t.DeltaV > 0.9 * cheapest)
                    continue;
                cheapest = t.DeltaV;
                choice.Options.Add(new Option { Turn = t, Wait = kind, Window = until - now, BurnSeconds = BurnSeconds(vessel, t.TurnDeltaV) });
            }

            Turn high = null;
            double soi = double.IsInfinity(body.sphereOfInfluence) ? 100 * c.Radius : body.sphereOfInfluence;
            foreach (double times in new[] { 3.0, 6.0, 12.0, 24.0 })
            {
                double radius = times * c.Radius;
                if (radius > 0.8 * soi)
                    break;
                Turn t = HighTurn(body, c, f, target, now, ready, radius, last);
                if (t != null && (high == null || t.DeltaV < high.DeltaV))
                    high = t;
            }
            if (high != null && high.DeltaV < 0.9 * cheapest)
                choice.Options.Add(new Option
                {
                    Turn = high, ApoapsisRadius = high.ApoapsisRadius,
                    BurnSeconds = BurnSeconds(vessel, Math.Max(high.RaiseDeltaV, high.TurnDeltaV))
                });
            if (choice.Options.Count == 0)
                choice.Problem = "#LOC_MJTweaks_LA_ErrNoPlane";
            choice.Milliseconds = watch.Elapsed.TotalMilliseconds;
            return choice;
        }
    }
}
