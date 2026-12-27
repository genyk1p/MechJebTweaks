using System;
using System.Collections.Generic;
using System.Diagnostics;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// Descent of the active vessel to the ground, tail first, without thrust or with a planned braking between two
    /// altitudes (<see cref="SetBraking"/>): gravity, the atmosphere's drag
    /// (a table of drag per dynamic pressure against Mach from <see cref="AeroModel"/>, times the game's
    /// pseudo-Reynolds multiplier) and the air as the game computes it (pressure, temperature with the sun and
    /// latitude offset, density, speed of sound). Integrated with RK4 in the frame turning with the body, so the
    /// surface does not move under the trajectory: Coriolis and centrifugal terms instead, and the end point is a
    /// latitude/longitude right away. Lift is left out (tail first a symmetric vessel has none). Main thread only:
    /// the atmosphere and terrain calls of the game are not thread safe.
    /// </summary>
    internal class DescentSim
    {
        public enum Outcome
        {
            Landed,
            /// <summary>The orbit's periapsis is above the atmosphere: no descent without a burn.</summary>
            NoReentry,
            /// <summary>Not down within the time limit (skipped out of the atmosphere, or a very long fall).</summary>
            TimedOut
        }

        public class Result
        {
            public Outcome Outcome;
            /// <summary>Periapsis above sea level of the current orbit, m (for NoReentry).</summary>
            public double PeriapsisAltitude;

            public double Latitude, Longitude;
            /// <summary>Terrain height above sea level at the impact point, m.</summary>
            public double GroundAltitude;
            public double FlightTime;
            public double ImpactSpeed, ImpactVerticalSpeed;
            /// <summary>Direction of the horizontal velocity near the end, degrees from north (track over the ground).</summary>
            public double TrackHeading;

            /// <summary>Crossing of the gate altitude (the end of the braking burn over the target in the autopilot).</summary>
            public bool GateReached;
            public double GateAltitude, GateLatitude, GateLongitude, GateTime, GateHorizontalSpeed, GateVerticalSpeed;

            public double MaxQ, MaxQAltitude, MaxQMach;
            public double MaxDecel, MaxDecelAltitude;

            /// <summary>Atmosphere entry (top of the atmosphere), when the simulation starts above it.</summary>
            public bool EntryReached;
            public double EntryTime, EntrySpeed, EntryAngle;

            /// <summary>Planned braking (<see cref="SetBraking"/>): how long it burned, the speed it took off, the propellant, t.</summary>
            public double BrakeTime, BrakeDeltaV, BrakeFuel;

            /// <summary>The least speed of the fall, m/s: near BrakeMinSpeed when the braking stopped the vessel above the ground.</summary>
            public double MinSpeed = double.MaxValue;

            /// <summary>The planned deorbit burn (<see cref="SetDeorbit"/>), impulsive, m/s.</summary>
            public double DeorbitDeltaV;

            public double ComputeMilliseconds;
            public int Steps;
        }

        /// <summary>Below this speed the planned braking stops: it is not to turn the motion round.</summary>
        private const double BrakeMinSpeed = 30;

        /// <summary>Mach numbers of the drag table: dense around Mach 1, where the drag curves bend.</summary>
        public static readonly double[] MachGrid =
            { 0, 0.3, 0.6, 0.8, 0.9, 1.0, 1.1, 1.2, 1.4, 1.7, 2, 2.5, 3, 4, 5, 6, 8, 10, 12, 15, 20, 25, 30, 40, 50 };

        private const int MaxSteps = 40000;

        private readonly CelestialBody _body;
        private readonly double _mu, _radius, _atmosphereDepth;
        private readonly Vector3d _omega, _omegaAxis;
        private readonly double _omegaRate;
        private readonly double _mass;
        private readonly double[] _dragTable;
        private readonly CelestialBody _sun;
        private readonly Vector3d _sunDir0;
        private readonly double _terrainCheckAltitude;

        private double _brakeTop = double.NaN, _brakeBottom, _brakeThrust, _brakeFlow;
        /// <summary>The final burn below the band (<see cref="SetFinal"/>), down to the ground.</summary>
        private double _finalThrust, _finalFlow;
        /// <summary>Of the step: the band's burn or the final's.</summary>
        private double _stepThrust, _stepFlow;
        /// <summary>Propellant burned so far in the run, t.</summary>
        private double _burned;
        /// <summary>The planned braking burns over the current step.</summary>
        private bool _brakingNow;

        /// <summary>A deorbit burn planned in the run (<see cref="SetDeorbit"/>): when, s from the start, and the periapsis radius it aims at, m.</summary>
        private double _deorbitTime = double.NaN, _deorbitPeriapsis;

        /// <param name="dragTable">Drag per dynamic pressure, kN/kPa, at the Mach numbers of <see cref="MachGrid"/>.</param>
        public DescentSim(CelestialBody body, double mass, double[] dragTable)
        {
            _body = body;
            _mu = body.gravParameter;
            _radius = body.Radius;
            _atmosphereDepth = body.atmosphere ? body.atmosphereDepth : 0;
            _omega = body.angularVelocity;
            _omegaRate = _omega.magnitude;
            _omegaAxis = _omegaRate > 0 ? _omega / _omegaRate : Vector3d.up;
            _mass = Math.Max(mass, 1e-3);
            _dragTable = dragTable;
            _sun = Planetarium.fetch != null ? Planetarium.fetch.Sun : null;
            _sunDir0 = _sun != null && _sun != body ? (_sun.position - body.position).normalized : Vector3d.zero;
            double maxHeight = body.pqsController != null ? body.pqsController.mapMaxHeight : 10000;
            _terrainCheckAltitude = Math.Max(maxHeight, 1000) + 1000;
        }

        /// <summary>
        /// Brake with thrust (kN) against the motion between two altitudes above sea level, m, burning massFlow t/s;
        /// the motion is relative to the surface, as the vessel falls tail first along it.
        /// </summary>
        public void SetBraking(double top, double bottom, double thrust, double massFlow)
        {
            _brakeTop = top;
            _brakeBottom = bottom;
            _brakeThrust = thrust;
            _brakeFlow = massFlow;
        }

        /// <summary>After <see cref="SetBraking"/>: below its bottom brake on with this thrust (kN) and flow (t/s) down to the ground, as the autopilot's final would.</summary>
        public void SetFinal(double thrust, double massFlow)
        {
            _finalThrust = thrust;
            _finalFlow = massFlow;
        }

        /// <summary>
        /// Coast to time s from the start, there burn against the orbital velocity (impulsively) just enough to bring
        /// the periapsis down to periapsisRadius (m from the centre), then fall. What the deorbit planner tries out:
        /// coasting in the same frame keeps it consistent with the fall, no orbit-to-world conversions.
        /// </summary>
        public void SetDeorbit(double time, double periapsisRadius)
        {
            _deorbitTime = time;
            _deorbitPeriapsis = periapsisRadius;
        }

        /// <summary>
        /// From the vessel's position relative to the body (world, m) and velocity relative to the surface (world,
        /// m/s), now. gateAltitude: altitude above sea level whose crossing is recorded (NaN: none).
        /// </summary>
        public Result Run(Vector3d position, Vector3d surfaceVelocity, double gateAltitude, double maxTime)
        {
            var watch = Stopwatch.StartNew();
            var result = new Result { GateAltitude = gateAltitude };
            Vector3d r = position, v = surfaceVelocity;
            double t = 0;
            _burned = 0;
            _brakingNow = false;
            bool deorbitPending = !double.IsNaN(_deorbitTime);

            // Orbit (inertial velocity) entirely above the atmosphere: nothing will bring it down.
            result.PeriapsisAltitude = Periapsis(r, v + Vector3d.Cross(_omega, r)) - _radius;
            bool startedAbove = r.magnitude - _radius > _atmosphereDepth;
            if (!_body.atmosphere || startedAbove && result.PeriapsisAltitude > _atmosphereDepth && !deorbitPending)
            {
                result.Outcome = Outcome.NoReentry;
                return Finish(result, watch);
            }

            double heightAboveGround = double.MaxValue;
            Vector3d trackR = r, trackV = v;
            int steps = 0;
            while (true)
            {
                if (t > maxTime || steps >= MaxSteps)
                {
                    result.Outcome = Outcome.TimedOut;
                    break;
                }

                double altitude = r.magnitude - _radius;
                // The burn is on or off for a whole step, and a step ends where the burn starts or stops: switched
                // inside the RK4 substeps it made the prediction wobble by a km or two from second to second.
                double speed = v.magnitude;
                result.MinSpeed = Math.Min(result.MinSpeed, speed);
                _brakingNow = BrakeWanted(altitude, speed);
                Vector3d a = Accel(r, v, t, out double q, out double mach, out double aero);
                double brake = _brakingNow ? _stepThrust / Mass : 0;
                double dt = ToBrakeBoundary(altitude, Vector3d.Dot(v, r) / r.magnitude, StepSize(r, v, altitude, aero + brake));
                if (deorbitPending && t + dt > _deorbitTime)
                    dt = Math.Max(1e-6, _deorbitTime - t);

                Vector3d r0 = r, v0 = v;
                Step(ref r, ref v, a, t, dt);
                t += dt;
                steps++;
                if (deorbitPending && t >= _deorbitTime - 1e-6)
                {
                    deorbitPending = false;
                    v = DeorbitBurn(r, v, out result.DeorbitDeltaV);
                }
                if (brake > 0)
                {
                    result.BrakeTime += dt;
                    result.BrakeDeltaV += brake * dt;
                    _burned += _stepFlow * dt;
                }

                double newAltitude = r.magnitude - _radius;
                Vector3d up = r.normalized;
                double vertical = Vector3d.Dot(v, up);

                if (q > result.MaxQ)
                {
                    result.MaxQ = q;
                    result.MaxQAltitude = altitude;
                    result.MaxQMach = mach;
                }
                if (aero > result.MaxDecel)
                {
                    result.MaxDecel = aero;
                    result.MaxDecelAltitude = altitude;
                }

                if (startedAbove && !result.EntryReached && newAltitude <= _atmosphereDepth)
                {
                    result.EntryReached = true;
                    result.EntryTime = t;
                    result.EntrySpeed = v.magnitude;
                    result.EntryAngle = Math.Asin(Math.Max(-1, Math.Min(1, vertical / Math.Max(v.magnitude, 1e-6)))) * Mathf.Rad2Deg;
                }

                if (!result.GateReached && !double.IsNaN(gateAltitude) && altitude > gateAltitude && newAltitude <= gateAltitude)
                {
                    double f = (altitude - gateAltitude) / (altitude - newAltitude);
                    Vector3d rg = r0 + f * (r - r0), vg = v0 + f * (v - v0);
                    Vector3d upg = rg.normalized;
                    double vz = Vector3d.Dot(vg, upg);
                    result.GateReached = true;
                    result.GateTime = t - dt + f * dt;
                    result.GateVerticalSpeed = vz;
                    result.GateHorizontalSpeed = (vg - vz * upg).magnitude;
                    LatLon(rg, out result.GateLatitude, out result.GateLongitude);
                }

                // Ground: terrain only below the highest mountain of the body.
                if (newAltitude < _terrainCheckAltitude)
                {
                    LatLon(r, out double lat, out double lon);
                    double ground = Math.Max(0, _body.TerrainAltitude(lat, lon));
                    double above = newAltitude - ground;
                    if (above <= 0)
                    {
                        double before = Math.Min(heightAboveGround, altitude - ground);
                        double f = before > 0 ? before / (before - above) : 1;
                        Vector3d ri = r0 + f * (r - r0), vi = v0 + f * (v - v0);
                        Vector3d upi = ri.normalized;
                        LatLon(ri, out result.Latitude, out result.Longitude);
                        result.GroundAltitude = ground;
                        result.FlightTime = t - dt + f * dt;
                        result.ImpactSpeed = vi.magnitude;
                        result.ImpactVerticalSpeed = Vector3d.Dot(vi, upi);
                        if ((vi - result.ImpactVerticalSpeed * upi).magnitude > 1)
                        {
                            trackR = ri;
                            trackV = vi;
                        }
                        result.TrackHeading = Heading(trackR, trackV);
                        result.Outcome = Outcome.Landed;
                        break;
                    }
                    heightAboveGround = above;
                }
                // Track direction while there is still horizontal speed (the last metres are nearly vertical).
                if ((v - vertical * up).magnitude > 1)
                {
                    trackR = r;
                    trackV = v;
                }
            }

            result.Steps = steps;
            result.BrakeFuel = _burned;
            return Finish(result, watch);
        }

        /// <summary>
        /// Surface velocity after slowing the orbital velocity along itself until the periapsis is the planned one
        /// (bisection: the periapsis falls with the speed); dv: the speed taken off.
        /// </summary>
        private Vector3d DeorbitBurn(Vector3d r, Vector3d v, out double dv)
        {
            Vector3d spin = Vector3d.Cross(_omega, r);
            Vector3d inertial = v + spin;
            dv = 0;
            if (Periapsis(r, inertial) <= _deorbitPeriapsis)
                return v;
            double lo = 0, hi = 1;
            for (int i = 0; i < 50; i++)
            {
                double mid = 0.5 * (lo + hi);
                if (Periapsis(r, inertial * (1 - mid)) > _deorbitPeriapsis)
                    lo = mid;
                else
                    hi = mid;
            }
            dv = hi * inertial.magnitude;
            return inertial * (1 - hi) - spin;
        }

        /// <summary>Mass now, t: less the propellant the braking burned (never below half, the tanks are not tracked).</summary>
        private double Mass => Math.Max(_mass - _burned, 0.5 * _mass);

        /// <summary>Whether the planned braking burns over the step starting here (within a metre of a boundary counts as past it).</summary>
        private bool BrakeWanted(double altitude, double speed)
        {
            if (double.IsNaN(_brakeTop) || speed < BrakeMinSpeed || altitude > _brakeTop + BrakeBoundaryTolerance)
                return false;
            bool band = altitude > _brakeBottom + BrakeBoundaryTolerance;
            _stepThrust = band ? _brakeThrust : _finalThrust;
            _stepFlow = band ? _brakeFlow : _finalFlow;
            return _stepThrust > 0;
        }

        private const double BrakeBoundaryTolerance = 1;

        /// <summary>A falling step shortened to end on the next braking boundary below.</summary>
        private double ToBrakeBoundary(double altitude, double vertical, double dt)
        {
            if (double.IsNaN(_brakeTop) || _brakeThrust <= 0 && _finalThrust <= 0 || vertical >= -1e-3)
                return dt;
            foreach (double boundary in new[] { _brakeTop, _brakeBottom })
            {
                double above = altitude - boundary;
                if (above > BrakeBoundaryTolerance && above < -vertical * dt)
                    dt = above / -vertical;
            }
            return dt;
        }

        private static Result Finish(Result result, Stopwatch watch)
        {
            result.ComputeMilliseconds = watch.Elapsed.TotalMilliseconds;
            return result;
        }

        /// <summary>One RK4 step; k1v is the acceleration at the start (already computed for the step size).</summary>
        private void Step(ref Vector3d r, ref Vector3d v, Vector3d k1v, double t, double dt)
        {
            Vector3d k1r = v;
            Vector3d k2v = Accel(r + 0.5 * dt * k1r, v + 0.5 * dt * k1v, t + 0.5 * dt, out _, out _, out _), k2r = v + 0.5 * dt * k1v;
            Vector3d k3v = Accel(r + 0.5 * dt * k2r, v + 0.5 * dt * k2v, t + 0.5 * dt, out _, out _, out _), k3r = v + 0.5 * dt * k2v;
            Vector3d k4v = Accel(r + dt * k3r, v + dt * k3v, t + dt, out _, out _, out _), k4r = v + dt * k3v;
            r += dt / 6 * (k1r + 2 * k2r + 2 * k3r + k4r);
            v += dt / 6 * (k1v + 2 * k2v + 2 * k3v + k4v);
        }

        /// <summary>
        /// Above the atmosphere about 300 steps per orbit; in it short enough that neither the speed (by drag) nor the
        /// air (by the climb or fall) changes much within a step.
        /// </summary>
        private double StepSize(Vector3d r, Vector3d v, double altitude, double aero)
        {
            double rm = r.magnitude;
            if (altitude > _atmosphereDepth)
                return Math.Max(0.5, Math.Min(20, 2 * Math.PI * Math.Sqrt(rm * rm * rm / _mu) / 300));
            double speed = v.magnitude;
            double dt = 2;
            if (aero > 1e-6)
                dt = Math.Min(dt, 0.03 * speed / aero);
            double vertical = Math.Abs(Vector3d.Dot(v, r) / rm);
            if (vertical > 1e-3)
                dt = Math.Min(dt, 300 / vertical);
            return Math.Max(0.05, dt);
        }

        /// <summary>Acceleration in the frame turning with the body; aero: drag deceleration, m/s².</summary>
        private Vector3d Accel(Vector3d r, Vector3d v, double t, out double q, out double mach, out double aero)
        {
            double rm = r.magnitude;
            Vector3d a = -_mu / (rm * rm * rm) * r - 2 * Vector3d.Cross(_omega, v) - Vector3d.Cross(_omega, Vector3d.Cross(_omega, r));
            q = mach = aero = 0;
            double altitude = rm - _radius;
            double speed = v.magnitude;
            if (speed < 1e-6)
                return a;
            if (_brakingNow)
                a -= _stepThrust / Mass / speed * v;
            if (altitude >= _atmosphereDepth)
                return a;

            Air(r, altitude, t, out double density, out double soundSpeed);
            if (density <= 0)
                return a;
            q = 0.0005 * density * speed * speed;
            mach = soundSpeed > 0 ? speed / soundSpeed : 0;
            double drag = q * DragAt(mach) * PhysicsGlobals.DragCurvePseudoReynolds.Evaluate((float)(density * speed));
            aero = drag / Mass;
            return a - aero / speed * v;
        }

        /// <summary>The game's air at a point: FlightIntegrator.CalculateConstantsAtmosphere with the body's own curves.</summary>
        public void Air(Vector3d r, double altitude, double t, out double density, out double soundSpeed)
        {
            double pressure = _body.GetPressure(altitude);
            double offset = 0;
            if (_sun != null && _sunDir0 != Vector3d.zero)
            {
                // The sun turns the other way round in the frame of the body.
                Vector3d sunDir = _omegaRate > 0 ? QuaternionD.AngleAxis(-_omegaRate * t * Mathf.Rad2Deg, _omegaAxis) * _sunDir0 : _sunDir0;
                Vector3d up = r.normalized;
                _body.GetAtmoThermalStats(false, _sun, sunDir, Vector3d.Dot(sunDir, up), up, altitude, out offset, out _, out _);
            }
            double temperature = _body.GetFullTemperature(altitude, offset);
            density = _body.GetDensity(pressure, temperature);
            soundSpeed = _body.GetSpeedOfSound(pressure, density);
        }

        /// <summary>Drag per dynamic pressure at a Mach number, kN/kPa, from the table.</summary>
        public double DragAt(double mach)
        {
            double[] grid = MachGrid;
            if (mach <= grid[0])
                return _dragTable[0];
            for (int i = 1; i < grid.Length; i++)
            {
                if (mach <= grid[i])
                {
                    double f = (mach - grid[i - 1]) / (grid[i] - grid[i - 1]);
                    return _dragTable[i - 1] + f * (_dragTable[i] - _dragTable[i - 1]);
                }
            }
            return _dragTable[grid.Length - 1];
        }

        /// <summary>Drag table of a vessel flying tail first (velocity along -nose), kN/kPa at <see cref="MachGrid"/>.</summary>
        public static double[] TailFirstTable(IList<Part> parts, Vector3d nose)
        {
            var table = new double[MachGrid.Length];
            for (int i = 0; i < MachGrid.Length; i++)
                table[i] = AeroModel.DragPerPressure(parts, -nose.normalized, MachGrid[i]);
            return table;
        }

        private double Periapsis(Vector3d r, Vector3d vInertial)
        {
            double rm = r.magnitude;
            double energy = vInertial.sqrMagnitude / 2 - _mu / rm;
            double h = Vector3d.Cross(r, vInertial).magnitude;
            double e = Math.Sqrt(Math.Max(0, 1 + 2 * energy * h * h / (_mu * _mu)));
            return h * h / _mu / (1 + e);
        }

        private void LatLon(Vector3d r, out double latitude, out double longitude)
        {
            Vector3d world = _body.position + r;
            latitude = _body.GetLatitude(world);
            longitude = _body.GetLongitude(world);
        }

        /// <summary>Direction of the horizontal velocity, degrees clockwise from north.</summary>
        private double Heading(Vector3d r, Vector3d v)
        {
            LatLon(r, out double lat, out double lon);
            return Geo.Heading(_body, lat, lon, v);
        }
    }
}
