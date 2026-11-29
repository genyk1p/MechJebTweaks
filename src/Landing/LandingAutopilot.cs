using System;
using System.Collections.Generic;
using System.Linq;
using KSP.Localization;
using MechJebTweaks.Ascent;
using MechJebTweaks.Docking;
using MechJebTweaks.PhysicsWarp;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// Stage 2 of the own landing autopilot for bodies with an atmosphere (todo/landing-autopilot.md): from an orbit
    /// above the atmosphere to the top of it, aimed at MechJeb's landing target.
    /// 1. Entry orbit: circular at <see cref="DeorbitSettings.EntryAltitudeFor"/> (Hohmann-like burns by MechJeb's
    ///    node executor), never falling straight from a high orbit.
    /// 2. Deorbit: <see cref="DeorbitPlanner"/> picks the moment whose fall (with the braking plan when it is on)
    ///    ends the chosen overshoot beyond the target; the burn brings the periapsis down to the chosen height.
    /// 3. Trim: up to two small burns of the periapsis until the prediction is within TrimTolerance of the aim.
    /// 4. Coast: tail first with the profile's roll right after the burns (in vacuum), warp to the top of the
    ///    atmosphere; there the vessel is handed to the player with SAS on retrograde, unless the entry is led:
    /// 5. Entry (stage 3, <see cref="DeorbitSettings.GuideEntry"/>): tail first with the roll, no RCS, MechJeb's ascent
    ///    limiters off; the rocket engines brake at the larger of the throttle that puts the fall onto the target and
    ///    the heat floor (the fall aimed EntryOvershoot beyond the target, a margin for the final burn); below the
    ///    braking plan's bottom only the heat floor, until the vessel has cooled off or slowed to EntryHandoverSpeed.
    /// Plane changes are not done yet: the target must lie under the orbit's track (cross-track within CrossLimit).
    /// MechJeb picks this module up like its own; the landing window starts and stops it through Users.
    /// </summary>
    public class LandingAutopilot : ComputerModule
    {
        public enum Step
        {
            Idle,
            EntryOrbit,
            Plane,
            Deorbit,
            Trim,
            Coast,
            Entry,
            Final,
            Done,
            Stopped
        }

        public Step Current { get; private set; } = Step.Idle;

        /// <summary>Localized status line: the current step, or the result of the last run.</summary>
        public string Status { get; private set; } = string.Empty;

        public bool Failed { get; private set; }

        /// <summary>The deorbit burn chosen by the planner (null before it).</summary>
        internal DeorbitPlanner.Plan Plan { get; private set; }

        /// <summary>When the next burn is due (NaN when nothing is scheduled).</summary>
        public double NextEventUT { get; private set; } = double.NaN;

        /// <summary>Apsides within this of the entry altitude count as there, m.</summary>
        private const double EntryTolerance = 2000;
        /// <summary>Earliest deorbit or trim burn from now: time to turn, s.</summary>
        private const double BurnLead = 90;
        /// <summary>The prediction within this of the aimed overshoot needs no trim, m.</summary>
        private const double TrimTolerance = 5000;
        private const int MaxTrims = 2;
        /// <summary>
        /// Largest miss across the track the deorbit takes on, m; a target further off the plane needs a turn the player
        /// picks (<see cref="PlaneChoiceView"/>), a nearer one gets a small turn by itself when over FineCross.
        /// </summary>
        internal const double CrossLimit = 10000;
        private const double FineCross = 1000;
        /// <summary>Turns of the plane at most (the main one and corrections after it).</summary>
        private const int MaxPlaneTurns = 3;

        // Plane (decision 2)
        private enum PlaneStage { None, Raise, ApoapsisTurn, Lower }
        private PlaneStage _planeStage;
        private bool _planeDone, _needPlane, _wantHigh;
        private int _planeTurns;
        private double _highApoapsis, _planeUntil = double.NaN, _landUT = double.NaN, _deorbitUT = double.NaN;
        private PlanePlanner.Turn _highPlan;
        private PlanePlanner.FallModel _fall;
        /// <summary>Tail first within this many degrees for TurnSettle s before warping on.</summary>
        private const double TurnedAngle = 3;
        private const double TurnSettle = 3;
        private const double SettleSeconds = 1;

        private Vessel _vessel;
        private bool _executing;
        private Orbit _orbitBefore;
        private double _plannedDv;
        private double _settleUntil;
        private int _trims;
        private bool _oldAutowarp;
        private bool _attitudeTaken;
        private double _turnedSince;
        private bool _turned;
        private bool _needPlan, _needTrim;
        /// <summary>We asked MechJeb to warp to the atmosphere.</summary>
        private bool _warping;

        // Entry (stage 3)
        /// <summary>Hand the vessel over below this speed (the braking plan's bottom ends it too), m/s.</summary>
        private const double EntryHandoverSpeed = 300;
        /// <summary>Below the band the vessel is handed over once the hottest part is this far under the heat start.</summary>
        private const double HeatHandoverMargin = 0.05;
        private bool _throttleTaken, _rcsTaken, _oldRcs;
        private bool[] _limiters;
        private float _nextSolveReal;
        private double _nextEntryLogUT;
        private double _aimThrottle, _downFree = double.NaN, _downFull = double.NaN;
        private bool _wasAligned;
        /// <summary>Thrust only within this many degrees of tail first (axis and roll).</summary>
        private const double EntryAlignedAngle = 10;
        /// <summary>The warp to the atmosphere stops this long before it, to turn back tail first, s.</summary>
        private const double TurnBeforeEntry = 40;

        // Final (stage 4, decision 8)
        /// <summary>Above this speed the vessel stays tail first; below it thrust points up with a tilt, m/s.</summary>
        private const double FinalSlowSpeed = 150;
        /// <summary>The vertical speed profile stops at this share of the spare acceleration (thrust less gravity).</summary>
        private const double FinalBrakeShare = 0.6;
        private const double FlareHeight = 50, FlareSpeed = 5, TouchSpeed = 1;
        private const double VerticalTau = 1.5;
        /// <summary>Horizontal speed wanted towards the target per metre off it, 1/s; at most FinalMaxHorizontal (FinalTouchHorizontal in the flare), m/s.</summary>
        private const double HorizontalGain = 0.05, FinalMaxHorizontal = 20, FinalTouchHorizontal = 3;
        private const double HorizontalTau = 3;
        /// <summary>Largest tilt of the thrust off vertical when slow, degrees.</summary>
        private const double MaxTilt = 15;
        private const double GearHeight = 1000;
        /// <summary>Heights are of the lowest part, less this, m.</summary>
        private const double TouchMargin = 0.5;
        /// <summary>Slow with the air-breathers carrying: never fall faster than this, so there is thrust to steer with, m/s.</summary>
        private const double SlowDescentCap = 50;
        /// <summary>The braking burn for the target only while the horizontal speed is above this, m/s.</summary>
        private const double FinalAimMinHorizontal = 50;
        /// <summary>Tilt limit below FlareTiltHeight m, degrees.</summary>
        private const double FlareTilt = 5, FlareTiltHeight = 100;
        /// <summary>Leaning further than acos of this, the throttle counts only this share of the thrust as vertical.</summary>
        private const double NoseUpLimit = 0.3;
        /// <summary>The air-breathers take over from the rockets this long after they were lit, s.</summary>
        private const double AirMinRun = 3;
        /// <summary>
        /// A flameout counts only FlameoutGrace s after the lighting and when it lasts FlameoutConfirm s: 2026-10-21 the
        /// check ran in the very frame of Activate() and saw the flags not yet set (a false flameout at 38 km, Mach 8).
        /// </summary>
        private const double FlameoutGrace = 1, FlameoutConfirm = 0.5;
        /// <summary>While the air-breathers run, the throttle never drops below this: KSPIE nozzles left at 0 spin down (the player's rule).</summary>
        private const double AirIdleThrottle = 0.02;
        /// <summary>A rocket below this share of its propellant is not lit again; a KSPIE engine below KspieLowShare blocks the start.</summary>
        private const double EmptyShare = 0.005, KspieLowShare = 0.05;
        private const double WeakSeconds = 3;
        /// <summary>The braking burn for the target starts once it needs this deceleration, m/s² (the throttle share depends on which engines run).</summary>
        private const double FinalStartAccel = 12;
        /// <summary>
        /// Over the target (closer than OverTargetRadius m, slower sideways than OverTargetHorizontal m/s) the descent on
        /// the air-breathers may be OverTargetCap m/s, braking at OverTargetBrakeShare: 2026-10-21 it went 7 km at 50 m/s,
        /// 2.5 min, though the vessel had been over the pad since 2.7 km.
        /// </summary>
        private const double OverTargetRadius = 30, OverTargetHorizontal = 3, OverTargetCap = 100, OverTargetBrakeShare = 0.4;

        // Hover (decision 13)
        /// <summary>The hover starts this far above its height, m.</summary>
        private const double HoverEnterMargin = 10;
        /// <summary>Height held: vertical speed = error / HoverTau, within -HoverMaxVs .. HoverMaxClimb m/s.</summary>
        private const double HoverTau = 4, HoverMaxVs = 8, HoverMaxClimb = 2;
        private const double HoverGain = 0.15, HoverMaxHorizontal = 5, HoverNearHorizontal = 1.5, HoverNearRadius = 15;
        private const double HoverArrive = 1.5, HoverArriveSpeed = 0.3, HoverSettle = 2, HoverMaxSeconds = 180;
        /// <summary>Straight down from the hover at most this fast, m/s.</summary>
        private const double HoverDescent = 6;
        private const double HoverDeadband = 0.05;
        /// <summary>Hovering further than this from the point, the main engines lean (at most HoverTilt degrees) instead of RCS, m.</summary>
        private const double HoverRcsRadius = 30, HoverTilt = 10;
        private HoverState _hoverState;
        private double _hoverSince, _arrivedSince;
        private RcsCapability _rcs;
        private Vector3d? _rcsCommand;
        private double _targetLat, _targetLon, _targetAlt;
        private bool _brakeLatched, _gearDone, _slow, _overTarget;
        private double _nextFinalLogUT, _airSince, _rocketThrustAtLight, _weakSince = double.NaN, _flameoutSince = double.NaN;
        private AirState _airState;
        private bool _airBreathing;
        private readonly List<ModuleEngines> _rocketsOff = new List<ModuleEngines>();

        public LandingAutopilot(MechJebCore core) : base(core)
        {
        }

        // ---------------------------------------------------------------- start / stop

        /// <summary>Why the autopilot cannot start now (localized), or null.</summary>
        public static string CannotStartReason(Vessel vessel)
        {
            CelestialBody body = vessel.mainBody;
            if (!body.atmosphere)
                return Localizer.Format("#LOC_MJTweaks_LD_NoAtmosphere");
            if (vessel.LandedOrSplashed || vessel.altitude < body.atmosphereDepth || vessel.orbit.eccentricity >= 1)
                return Localizer.Format("#LOC_MJTweaks_LA_ErrNotOrbiting");
            var target = new LandingPrediction.Snapshot { Vessel = vessel, Body = body };
            LandingPrediction.ReadTarget(vessel, target);
            if (!target.HasTarget)
                return Localizer.Format("#LOC_MJTweaks_LA_ErrNoTarget");
            // Decision 2: a target off the orbit's plane needs a turn the player picks.
            string plane = PlaneChoiceView.Reason(vessel);
            if (plane != null)
                return plane;
            // Phase 0 of the plan: an empty KSPIE engine locks the throttle of the whole vessel (CLAUDE.md #13).
            string empty = EmptyKspieEngine(vessel);
            if (empty != null)
                return Localizer.Format("#LOC_MJTweaks_LA_ErrEmptyKspie", empty);
            List<string> engines = LandingEngines.Problems(vessel);
            if (engines.Count > 0)
                return Localizer.Format("#LOC_MJTweaks_LE_ErrEngines", engines[0]);
            return null;
        }

        public void Start(object user) => Users.Add(user);

        public void Stop(string status, bool failed)
        {
            if (Current != Step.Done)
            {
                Current = Step.Stopped;
                Status = status;
                Failed = failed;
            }
            Users.Clear();
            Enabled = false;
        }

        protected override void OnModuleEnabled()
        {
            _vessel = Vessel;
            _executing = false;
            _settleUntil = 0;
            _trims = 0;
            _turned = false;
            _turnedSince = double.NaN;
            _needPlan = _needTrim = false;
            _warping = false;
            _airState = AirState.None;
            _rocketsOff.Clear();
            Plan = null;
            Failed = false;
            NextEventUT = double.NaN;
            _planeStage = PlaneStage.None;
            _planeDone = _needPlane = _wantHigh = false;
            _planeTurns = 0;
            _planeUntil = _landUT = _deorbitUT = double.NaN;
            _highPlan = null;
            PlanePlanner.Option picked = PlaneChoiceView.Selected;
            if (picked != null)
            {
                _wantHigh = picked.Turn.High;
                _highApoapsis = picked.ApoapsisRadius;
                double day = Math.Abs(Vessel.mainBody.rotationPeriod);
                // The picked pass itself always inside, with room for its time moving a little on the real orbit.
                _planeUntil = picked.Turn.High
                    ? picked.Turn.LandUT + day / 2
                    : Math.Max(PlaneChoiceView.SelectedUntil(picked), picked.Turn.LandUT + Vessel.orbit.period / 4);
            }
            _oldAutowarp = Core.Node.Autowarp;
            Core.Node.Autowarp = true;
            int removed = Vessel.patchedConicSolver.maneuverNodes.Count;
            Vessel.RemoveAllManeuverNodes();
            Log.Info($"landing autopilot: started on {Vessel.vesselName}, {OrbitText(Vessel.orbit)}; {DeorbitSettings.Describe()}; " +
                     $"braking plan {(BrakePlan.Enabled ? BrakePlan.Describe() : "off")}" + (removed > 0 ? $"; removed {removed} planned node(s)" : "") +
                     (picked == null ? "" : picked.Turn.High
                         ? $"; plane: high turn via {(_highApoapsis - Vessel.mainBody.Radius) / 1000:F0} km, about {picked.Turn.DeltaV:F0} m/s"
                         : $"; plane: low turn, landing within {_planeUntil - Planetarium.GetUniversalTime():F0} s, about {picked.Turn.DeltaV:F0} m/s"));
            // Decision 3: above the air start altitude only the vacuum part runs (and the burns are planned on it).
            if (LandingEngines.Chosen)
                LandingEngines.StartVacuum(Vessel);
            PlanNext();
        }

        protected override void OnModuleDisabled()
        {
            if (_executing && Core.Node.Enabled)
                Core.Node.Abort();
            _executing = false;
            StopWarp();
            if (_rocketsOff.Count > 0)
                RelightRockets("autopilot stopped");
            ReleaseThrottle();
            ReleaseAttitude();
            Core.Node.Autowarp = _oldAutowarp;
            NextEventUT = double.NaN;
            if (Current != Step.Done && Current != Step.Stopped)
            {
                Current = Step.Stopped;
                Status = Localizer.Format("#LOC_MJTweaks_LA_Stopped");
                Failed = true;
            }
            Log.Info($"landing autopilot: stopped: {Current} ({Status})");
        }

        // ---------------------------------------------------------------- main loop

        public override void OnFixedUpdate()
        {
            if (Vessel != _vessel)
            {
                Stop(Localizer.Format("#LOC_MJTweaks_LA_VesselChanged"), true);
                return;
            }

            double now = Planetarium.GetUniversalTime();
            if (_executing)
            {
                if (Core.Node.Enabled)
                {
                    var nodes = Vessel.patchedConicSolver.maneuverNodes;
                    NextEventUT = nodes.Count > 0 ? nodes[0].UT : double.NaN;
                    return;
                }
                _executing = false;
                NextEventUT = double.NaN;
                // The executor also ends when the player aborts it or deletes the node: then the orbit has not changed.
                double change = (Vessel.orbit.WorldOrbitalVelocityAtUT(now) - _orbitBefore.WorldOrbitalVelocityAtUT(now)).magnitude;
                if (Vessel.patchedConicSolver.maneuverNodes.Count > 0 || change < Math.Max(0.05, 0.3 * _plannedDv))
                {
                    Log.Info($"landing autopilot: {Current} not executed (velocity changed by {change:F2} of {_plannedDv:F2} m/s), stopping");
                    Stop(Localizer.Format("#LOC_MJTweaks_LA_ErrNodeAborted"), true);
                    return;
                }
                Log.Info($"landing autopilot: {Current} done: {OrbitText(Vessel.orbit)}");
                _settleUntil = now + SettleSeconds;
                if (Current == Step.EntryOrbit)
                    _needPlan = true;
                else if (Current == Step.Plane)
                    _needPlane = true;
                else
                    _needTrim = true;
                return;
            }

            if (now < _settleUntil)
                return;
            if (_needPlane)
            {
                _needPlane = false;
                PlaneNext();
                return;
            }
            if (_needPlan)
            {
                _needPlan = false;
                PlanNext();
                return;
            }
            if (_needTrim)
            {
                _needTrim = false;
                TrimOrCoast();
                return;
            }
            if (Current == Step.Coast)
                Coast(now);
            else if (Current == Step.Entry)
                Entry(now);
            else if (Current == Step.Final)
                Final(now);
        }

        // ---------------------------------------------------------------- entry orbit and deorbit

        private void PlanNext()
        {
            Orbit orbit = Vessel.orbit;
            CelestialBody body = orbit.referenceBody;
            double now = Planetarium.GetUniversalTime();
            double h = DeorbitSettings.EntryAltitudeFor(body);

            // Started already on the way down: only the trims and the coast are left.
            if (orbit.PeA < body.atmosphereDepth)
            {
                TrimOrCoast();
                return;
            }

            if (Math.Abs(orbit.ApA - h) > EntryTolerance || Math.Abs(orbit.PeA - h) > EntryTolerance)
            {
                double ut;
                Vector3d dV;
                if (orbit.PeA > h + EntryTolerance)
                {
                    ut = Upcoming(orbit, orbit.NextApoapsisTime(now), now);
                    dV = OrbitalManeuverCalculator.DeltaVToChangePeriapsis(orbit, ut, body.Radius + h);
                }
                else if (orbit.ApA > h + EntryTolerance)
                {
                    ut = Upcoming(orbit, orbit.NextPeriapsisTime(now), now);
                    dV = OrbitalManeuverCalculator.DeltaVToChangeApoapsis(orbit, ut, body.Radius + h);
                }
                else
                {
                    ut = Upcoming(orbit, orbit.NextApoapsisTime(now), now);
                    dV = OrbitalManeuverCalculator.DeltaVToCircularize(orbit, ut);
                }
                Log.Info($"landing autopilot: entry orbit at {h / 1000:F1} km: burn {dV.magnitude:F1} m/s in {ut - now:F0} s");
                Execute(Step.EntryOrbit, orbit, dV, ut);
                return;
            }

            // Decision 2: the plane over the target first (turns, or the pass that needs none).
            if (!_planeDone && PlaneTurn())
                return;

            double groundPeriod = GroundPeriod(orbit);
            double earliest = now + BurnLead, latest = earliest + 1.1 * groundPeriod;
            // The pass the plane was set for: the deorbit within half an orbit of its planned burn.
            if (!double.IsNaN(_deorbitUT))
            {
                earliest = Math.Max(earliest, _deorbitUT - orbit.period / 2);
                latest = Math.Max(earliest + orbit.period / 4, _deorbitUT + orbit.period / 2);
            }
            Plan = DeorbitPlanner.Find(Vessel, earliest, latest, DeorbitSettings.PeriapsisFor(body), DeorbitSettings.Overshoot.Val);
            Log.Info($"landing autopilot: deorbit plan: {PlanText(Plan, now)}");
            if (!Plan.Found)
            {
                Stop(Localizer.Format(Plan.Problem), true);
                return;
            }
            if (Math.Abs(Plan.Cross) > CrossLimit)
            {
                Stop(Localizer.Format("#LOC_MJTweaks_LA_ErrCross", (Plan.Cross / 1000).ToString("F1")), true);
                return;
            }
            Vector3d burn = OrbitalManeuverCalculator.DeltaVToChangePeriapsis(orbit, Plan.UT, body.Radius + DeorbitSettings.PeriapsisFor(body));
            Execute(Step.Deorbit, orbit, burn, Plan.UT);
        }

        /// <summary>After the deorbit burn: trim the periapsis while the prediction is off the aim, then coast.</summary>
        private void TrimOrCoast()
        {
            Orbit orbit = Vessel.orbit;
            CelestialBody body = orbit.referenceBody;
            double overshoot = DeorbitSettings.Overshoot.Val;
            double down = DeorbitPlanner.Now(Vessel, 0, double.NaN, out double cross);
            if (double.IsNaN(down))
            {
                Log.Info("landing autopilot: the fall does not end near the target, stopping");
                Stop(Localizer.Format("#LOC_MJTweaks_LA_ErrNoFall"), true);
                return;
            }
            double error = down - overshoot;
            Log.Info($"landing autopilot: prediction {down / 1000:F2} km along (aim {overshoot / 1000:F1}), {cross / 1000:F2} km across, " +
                     $"{OrbitText(orbit)}");
            if (Math.Abs(error) <= TrimTolerance || _trims >= MaxTrims || Vessel.altitude < body.atmosphereDepth + 5000)
            {
                BeginCoast();
                return;
            }

            // How the miss moves with the periapsis: the fall with a burn 1 km lower, BurnLead from now.
            double pe = orbit.PeR;
            double lower = DeorbitPlanner.Now(Vessel, BurnLead, pe - 1000, out _);
            double slope = (down - lower) / 1000;
            if (double.IsNaN(lower) || slope <= 1)
            {
                Log.Info($"landing autopilot: trim not possible (slope {slope:F1} m per m), coasting");
                BeginCoast();
                return;
            }
            double newPe = Math.Max(body.Radius + 0.15 * body.atmosphereDepth, Math.Min(body.Radius + body.atmosphereDepth - 1000, pe - error / slope));
            double now = Planetarium.GetUniversalTime();
            double ut = now + BurnLead;
            Vector3d dV = OrbitalManeuverCalculator.DeltaVToChangePeriapsis(orbit, ut, newPe);
            if (dV.magnitude < 0.05)
            {
                BeginCoast();
                return;
            }
            _trims++;
            Log.Info($"landing autopilot: trim {_trims}: periapsis {(pe - body.Radius) / 1000:F2} -> {(newPe - body.Radius) / 1000:F2} km " +
                     $"({slope:F0} m along per m), dV {dV.magnitude:F2} m/s");
            Execute(Step.Trim, orbit, dV, ut);
        }

        // ---------------------------------------------------------------- plane (decision 2)

        /// <summary>The target's surface direction now (world axes), or null without a target.</summary>
        private Vector3d? TargetDirection()
        {
            var target = new LandingPrediction.Snapshot { Vessel = Vessel, Body = Vessel.mainBody };
            LandingPrediction.ReadTarget(Vessel, target);
            return target.HasTarget ? Vessel.mainBody.GetSurfaceNVector(target.TargetLatitude, target.TargetLongitude) : (Vector3d?)null;
        }

        /// <summary>
        /// On the entry orbit: the pass the deorbit is for and, when the target is off the plane by more than FineCross
        /// there, the turn that puts it under (the picked high turn first). True when a burn was scheduled or the
        /// autopilot stopped; false: the plane is done, on with the deorbit.
        /// </summary>
        private bool PlaneTurn()
        {
            Orbit orbit = Vessel.orbit;
            CelestialBody body = orbit.referenceBody;
            double now = Planetarium.GetUniversalTime();
            Vector3d? target = TargetDirection();
            if (target == null)
            {
                Stop(Localizer.Format("#LOC_MJTweaks_LA_ErrNoTarget"), true);
                return true;
            }
            PlanePlanner.Circle circle = PlanePlanner.CircleOf(Vessel, now, out _);
            _fall = PlanePlanner.Fall(Vessel, circle);
            if (_fall == null)
            {
                Log.Info("landing autopilot: plane: the fall from the entry orbit does not land, stopping");
                Stop(Localizer.Format("#LOC_MJTweaks_LA_ErrNoFall"), true);
                return true;
            }

            if (_wantHigh)
            {
                _wantHigh = false;
                PlanePlanner.Turn high = PlanePlanner.HighTurn(body, circle, _fall, target.Value, now, now, _highApoapsis, _planeUntil);
                if (high == null)
                {
                    Log.Info($"landing autopilot: plane: no high turn via {(_highApoapsis - body.Radius) / 1000:F0} km lands before {_planeUntil - now:F0} s, stopping");
                    Stop(Localizer.Format("#LOC_MJTweaks_LA_ErrNoPlane"), true);
                    return true;
                }
                _highPlan = high;
                _planeStage = PlaneStage.Raise;
                _planeUntil = high.LandUT + orbit.period;
                _landUT = high.LandUT;
                _deorbitUT = high.DeorbitUT;
                Log.Info($"landing autopilot: plane: high turn: apoapsis to {(high.ApoapsisRadius - body.Radius) / 1000:F0} km in {high.RaiseUT - now:F0} s " +
                         $"({high.RaiseDeltaV:F1} m/s), turn {high.Angle * Mathf.Rad2Deg:F2}° there ({high.TurnDeltaV:F1} m/s), back down " +
                         $"({high.RaiseDeltaV:F1} m/s), landing in {high.LandUT - now:F0} s; fall model {_fall.Tau:F0} s");
                Vector3d prograde = orbit.WorldOrbitalVelocityAtUT(high.RaiseUT).normalized;
                Execute(Step.Plane, orbit, prograde * high.RaiseDeltaV, high.RaiseUT);
                return true;
            }

            double until = double.IsNaN(_planeUntil) ? now + DefaultDeorbitWait(orbit) + _fall.Tau : _planeUntil;
            PlanePlanner.Turn best = PlanePlanner.Cheapest(PlanePlanner.LowTurns(body, circle, _fall, target.Value, now, now, until), until);
            if (best == null && _planeTurns == 0 && !double.IsNaN(_planeUntil) && double.IsNaN(_landUT))
            {
                // A turn was picked in the window, but its pass is not found now: deorbiting as it comes would miss by far.
                Log.Info($"landing autopilot: plane: the picked turn's pass is not found within {until - now:F0} s, stopping");
                Stop(Localizer.Format("#LOC_MJTweaks_LA_ErrNoPlane"), true);
                return true;
            }
            if (best == null)
            {
                // Also after a turn when the next pass is too near for another one (no node 600 s before the deorbit):
                // then the deorbit keeps to the pass planned before, and its plan shows how far off it still is.
                Log.Info(double.IsNaN(_landUT)
                    ? $"landing autopilot: plane: no pass abeam the target within {until - now:F0} s, deorbit as it comes"
                    : $"landing autopilot: plane: no time for another turn before the pass landing in {_landUT - now:F0} s, deorbit on it");
                _planeDone = true;
                return false;
            }
            _landUT = best.LandUT;
            _deorbitUT = best.DeorbitUT;
            double cross = Math.Abs(best.Angle) * body.Radius;
            Log.Info($"landing autopilot: plane: pass landing in {best.LandUT - now:F0} s (deorbit in {best.DeorbitUT - now:F0} s), " +
                     $"target {best.Angle * Mathf.Rad2Deg:F3}° ({cross / 1000:F2} km) off the plane; fall model {_fall.Tau:F0} s, " +
                     $"{_fall.C1:F3}/{_fall.C2:F3}/{_fall.C3:F4}");
            if (cross <= FineCross || _planeTurns >= MaxPlaneTurns)
            {
                _planeDone = true;
                return false;
            }
            // Without a picked turn only a small one (the window offered none: the target was near the plane).
            if (double.IsNaN(_planeUntil) && cross > CrossLimit)
            {
                Log.Info("landing autopilot: plane: the target is far off the plane and no turn was picked, stopping");
                Stop(Localizer.Format("#LOC_MJTweaks_PL_Choose"), true);
                return true;
            }
            _planeTurns++;
            _planeStage = PlaneStage.None;
            Log.Info($"landing autopilot: plane: turn {_planeTurns}: {best.Angle * Mathf.Rad2Deg:F3}° in {best.NodeUT - now:F0} s, {best.TurnDeltaV:F1} m/s");
            Execute(Step.Plane, orbit, PlanePlanner.TurnBurn(orbit, best, best.NodeUT), best.NodeUT);
            return true;
        }

        /// <summary>A plane burn done: the high turn's next burn, or back to the entry orbit and the pass.</summary>
        private void PlaneNext()
        {
            Orbit orbit = Vessel.orbit;
            double now = Planetarium.GetUniversalTime();
            switch (_planeStage)
            {
                case PlaneStage.Raise:
                {
                    Vector3d? target = TargetDirection();
                    PlanePlanner.Turn turn = target == null ? null : PlanePlanner.TurnAtApoapsis(Vessel, _fall, target.Value, now, _highPlan.LandUT);
                    if (turn == null)
                    {
                        Log.Info("landing autopilot: plane: no turn at the apoapsis lands near the planned pass, stopping");
                        Stop(Localizer.Format("#LOC_MJTweaks_LA_ErrNoPlane"), true);
                        return;
                    }
                    _planeStage = PlaneStage.ApoapsisTurn;
                    _landUT = turn.LandUT;
                    _deorbitUT = turn.DeorbitUT;
                    _planeUntil = turn.LandUT + orbit.period;
                    Log.Info($"landing autopilot: plane: at the apoapsis in {turn.NodeUT - now:F0} s turn {turn.Angle * Mathf.Rad2Deg:F2}° " +
                             $"({turn.TurnDeltaV:F1} m/s), landing in {turn.LandUT - now:F0} s");
                    Execute(Step.Plane, orbit, PlanePlanner.TurnBurn(orbit, turn, turn.NodeUT), turn.NodeUT);
                    return;
                }
                case PlaneStage.ApoapsisTurn:
                {
                    _planeStage = PlaneStage.Lower;
                    double pe = orbit.NextPeriapsisTime(now);
                    Vector3d dV = OrbitalManeuverCalculator.DeltaVToCircularize(orbit, pe);
                    Log.Info($"landing autopilot: plane: back down, circular at the periapsis in {pe - now:F0} s ({dV.magnitude:F1} m/s)");
                    Execute(Step.Plane, orbit, dV, pe);
                    return;
                }
                default:
                    _planeStage = PlaneStage.None;
                    PlanNext();
                    return;
            }
        }

        /// <summary>How long the deorbit is waited for when the plane needs no turn, s.</summary>
        internal static double DefaultDeorbitWait(Orbit orbit) => BurnLead + 1.1 * GroundPeriod(orbit);

        private void Execute(Step step, Orbit orbit, Vector3d dV, double ut)
        {
            Vessel.RemoveAllManeuverNodes();
            Vessel.PlaceManeuverNode(orbit, dV, ut);
            _orbitBefore = new Orbit(orbit.inclination, orbit.eccentricity, orbit.semiMajorAxis, orbit.LAN,
                orbit.argumentOfPeriapsis, orbit.meanAnomalyAtEpoch, orbit.epoch, orbit.referenceBody);
            _plannedDv = dV.magnitude;
            Core.Node.ExecuteOneNode(this);
            _executing = true;
            Current = step;
            Status = StepName(step);
            NextEventUT = ut;
        }

        // ---------------------------------------------------------------- coast to the atmosphere

        private void BeginCoast()
        {
            Current = Step.Coast;
            Status = StepName(Step.Coast);
            _turned = false;
            _turnedSince = double.NaN;
            Log.Info($"landing autopilot: coasting tail first, roll {DeorbitSettings.Roll.Val:F0}°");
        }

        private void Coast(double now)
        {
            CelestialBody body = Vessel.mainBody;
            if (Vessel.altitude < body.atmosphereDepth)
            {
                StopWarp();
                if (DeorbitSettings.GuideEntry)
                    BeginEntry();
                else
                    Finish();
                return;
            }
            if (_turned)
            {
                // Turned: warp to TurnBeforeEntry s before the atmosphere, then turn back tail first (on rails the
                // vessel keeps its attitude in space while the velocity turns with the orbit: 2026-10-20 it entered
                // 39° off). The player's own warp is never held back (2026-10-20: out of warp a minute early and every
                // rails warp cancelled since, the player sat minutes at 1x).
                double entry = EntryTime(now);
                NextEventUT = entry;
                if (!double.IsNaN(entry) && entry - now > TurnBeforeEntry + 5)
                {
                    Core.Warp.WarpToUT(entry - TurnBeforeEntry);
                    _warping = true;
                    return;
                }
                if (!Vessel.packed)
                    HoldTailFirst();
                return;
            }

            if (!OutOfRailsWarp())
                return;
            HoldTailFirst();
            double off = Core.Attitude.attitudeAngleFromTarget();
            double rollOff = RollOff();
            AutoPhysicsWarp.Apply(Core, Vessel, off > Settings.AutoPhysicsWarpAimAngle);
            // The roll too: MechJeb's angle from the target is the axis only (2026-10-20: "turned" at 0.1° with the roll 65° off).
            if (off <= TurnedAngle && rollOff <= TurnedAngle)
            {
                if (double.IsNaN(_turnedSince))
                    _turnedSince = now;
                if (now - _turnedSince >= TurnSettle)
                {
                    _turned = true;
                    AutoPhysicsWarp.DropPhysicsWarp();
                    Log.Info($"landing autopilot: turned tail first ({off:F1}° off, roll {rollOff:F1}° off), warping to the atmosphere");
                }
            }
            else
                _turnedSince = double.NaN;
        }

        private double EntryTime(double now)
        {
            CelestialBody body = Vessel.mainBody;
            try
            {
                return Vessel.orbit.NextTimeOfRadius(now, body.Radius + body.atmosphereDepth);
            }
            catch (ArgumentException)
            {
                return double.NaN;
            }
        }

        // ---------------------------------------------------------------- entry (stage 3)

        private void BeginEntry()
        {
            Current = Step.Entry;
            Status = StepName(Step.Entry);
            _nextSolveReal = 0;
            _nextEntryLogUT = 0;
            _aimThrottle = 0;
            TakeThrottle();
            _oldRcs = Vessel.ActionGroups[KSPActionGroup.RCS];
            _rcsTaken = true;
            // Decision 5: no RCS in the air.
            Vessel.ActionGroups.SetGroup(KSPActionGroup.RCS, false);
            double down = DeorbitPlanner.Now(Vessel, 0, double.NaN, out double cross);
            Log.Info($"landing autopilot: entry led: at the top of the atmosphere, prediction {down / 1000:F2} km along, " +
                     $"{cross / 1000:F2} km across; braking for the target and against heating down to {BrakePlan.Bottom.Val / 1000:F1} km");
        }

        /// <summary>
        /// Tail first with the roll; the throttle of the rocket engines is the larger of two: inside the plan's band the
        /// steady throttle down to its bottom that brings the fall EntryOvershoot beyond the target (re-solved every
        /// second by the prediction), and the heat floor (decision 6, thresholds in <see cref="DeorbitSettings.HeatStart"/>
        /// / HeatFull: from 0 to full throttle); below the band the heat floor alone.
        /// </summary>
        private void Entry(double now)
        {
            OverheatGuard.Measure(Vessel);
            double heat = OverheatGuard.HottestRatio;
            double heatStart = DeorbitSettings.HeatStart.Val, heatFull = Math.Max(heatStart + 0.01, DeorbitSettings.HeatFull.Val);
            double floor = Math.Max(0, Math.Min(1, (heat - heatStart) / (heatFull - heatStart)));

            // Below the band only the heat guard works, until the vessel has cooled off (2026-10-20: handed over at
            // 22 km, 1550 m/s with the bottom intake at 89 %).
            double top = BrakePlan.Top.Val, bottom = BrakePlan.Bottom.Val;
            bool belowBand = Vessel.altitude < bottom;
            if (belowBand && heat < heatStart - HeatHandoverMargin || Vessel.srfSpeed < EntryHandoverSpeed)
            {
                if (DeorbitSettings.GuideFinal)
                    BeginFinal();
                else
                    Finish();
                return;
            }
            HoldTailFirst();
            double off = Core.Attitude.attitudeAngleFromTarget();
            double rollOff = RollOff();
            // No thrust before the vessel is tail first (2026-10-20: the engines came on 39° off, just out of warp).
            bool aligned = off <= EntryAlignedAngle && rollOff <= EntryAlignedAngle;

            // Decision 6: the air-breathers brake first once there is air for them (the player lit the "Phoenix" at
            // ~39 km, Mach 7; on the way up they pull to Mach 7.4 / 41 km), the rockets only while they spool.
            if (_airState == AirState.None && DeorbitSettings.AirStartReached(Vessel))
                IgniteAirEngines(now, "entry");

            // For the target only inside the braking plan's band: higher up the fall is so long that 0.4 % of throttle
            // moved it by hundreds of km (2026-10-20, 80 km: 0.6 % "for the target", the miss 330 -> 190 km in a minute).
            if (!belowBand && Time.realtimeSinceStartup >= _nextSolveReal)
            {
                _nextSolveReal = Time.realtimeSinceStartup + 1f;
                double throttle = DeorbitPlanner.ThrottleForAim(Vessel, DeorbitSettings.EntryOvershoot.Val, Math.Min(top, Vessel.altitude + 1000), bottom,
                    out _downFree, out _downFull, _airState == AirState.None ? double.NaN : Core.VesselState.thrustAvailable);
                if (!double.IsNaN(throttle))
                    _aimThrottle = throttle;
            }

            bool inBand = !belowBand && Vessel.altitude <= top;
            double command = !aligned ? 0 : Math.Max(inBand ? _aimThrottle : 0, floor);
            if (AirIdle)
                command = Math.Max(command, AirIdleThrottle);
            Core.Thrust.TargetThrottle = (float)command;
            UpdateAirEngines(now, command, double.NaN, double.NaN);
            if (now >= _nextEntryLogUT || aligned != _wasAligned)
            {
                _nextEntryLogUT = now + 10;
                _wasAligned = aligned;
                Log.Info($"landing autopilot: entry: {Vessel.altitude / 1000:F1} km, {Vessel.srfSpeed:F0} m/s, " +
                         $"{(aligned ? "tail first" : $"turning ({off:F1}° off, roll {rollOff:F1}° off)")}, hottest {OverheatGuard.HottestText()}, " +
                         $"throttle {command:F3} (for the target {_aimThrottle:F3} in the band, heat floor {floor:F3}); " +
                         $"fall without braking {_downFree / 1000:F1} km, at full in the band {_downFull / 1000:F1} km");
            }
        }

        // ---------------------------------------------------------------- final (stage 4)

        private void BeginFinal()
        {
            var target = new LandingPrediction.Snapshot { Vessel = Vessel, Body = Vessel.mainBody };
            LandingPrediction.ReadTarget(Vessel, target);
            if (!target.HasTarget)
            {
                Finish();
                return;
            }
            _targetLat = target.TargetLatitude;
            _targetLon = target.TargetLongitude;
            _targetAlt = target.TargetAltitude;
            _brakeLatched = false;
            _gearDone = false;
            _slow = false;
            _overTarget = false;
            _hoverState = HoverState.Off;
            _rcsCommand = null;
            _nextFinalLogUT = 0;
            _nextSolveReal = 0;
            _aimThrottle = 0;
            Current = Step.Final;
            Status = StepName(Step.Final);
            double now = Planetarium.GetUniversalTime();
            double down = DeorbitPlanner.Now(Vessel, 0, double.NaN, out double cross);
            Log.Info($"landing autopilot: final from {Vessel.altitude / 1000:F1} km, {Vessel.srfSpeed:F0} m/s, fall without braking " +
                     $"{down / 1000:F2} km along, {cross / 1000:F2} km across");
            // The automatic split lights the air-breathers here at the latest; the player's atmosphere part waits for its altitude.
            if (_airState == AirState.None && (!LandingEngines.Chosen || DeorbitSettings.AirStartReached(Vessel)))
                IgniteAirEngines(now, "final");
        }

        /// <summary>
        /// Decision 8. Fast (until the speed first drops below FinalSlowSpeed): tail first; the throttle is the largest of
        /// the heat floor, the one the vertical speed profile needs along the retrograde, and, once braking for the target
        /// needs FinalStartAccel (a late burn), the steady throttle whose stop lands on the target. Slow: thrust up,
        /// tilted by at most MaxTilt (FlareTilt near the ground) to bring the vessel over the target, the throttle set by
        /// the vertical speed profile (stop at FinalBrakeShare of the spare acceleration, FlareSpeed at FlareHeight,
        /// TouchSpeed at the ground; with the air-breathers carrying, never faster than SlowDescentCap so that there is
        /// thrust to steer with), never climbing; legs at GearHeight. The air-breathers take over from the rockets
        /// (<see cref="UpdateAirEngines"/>): the helium of the test vessel does not last a rocket final.
        /// </summary>
        private void Final(double now)
        {
            Vessel vessel = Vessel;
            if (vessel.LandedOrSplashed)
            {
                Touchdown();
                return;
            }
            if (_airState == AirState.None && DeorbitSettings.AirStartReached(vessel))
                IgniteAirEngines(now, "final");
            CelestialBody body = vessel.mainBody;
            Vector3d com = vessel.CoMD;
            Vector3d radial = com - body.position;
            Vector3d up = radial.normalized;
            double g = body.gravParameter / radial.sqrMagnitude;
            Vector3d velocity = vessel.srf_velocity;
            double vs = Vector3d.Dot(velocity, up);
            Vector3d horizontal = velocity - vs * up;
            double h = Math.Max(0, Core.VesselState.altitudeBottom - TouchMargin);

            // All running engines, air-breathers too (MechJeb's thrust of each at the current air and speed).
            double fullThrust = Core.VesselState.thrustAvailable;
            double aMax = fullThrust / vessel.totalMass;
            // MechJeb's figure for KSPIE air-breathers dips for a moment (2026-10-21: 70 kN of 7000 as the throttle came
            // up from 0, and the rockets came back on for nothing): weak for WeakSeconds before giving up.
            if (aMax < 1.05 * g)
            {
                if (double.IsNaN(_weakSince))
                    _weakSince = now;
                if (now - _weakSince > WeakSeconds && !AirRunning)
                {
                    Log.Info($"landing autopilot: final: thrust {fullThrust:F0} kN cannot hold the vessel ({aMax:F1} m/s² against {g:F1}), handing over");
                    Finish();
                    return;
                }
                aMax = Math.Max(aMax, 1.05 * g);
            }
            else
                _weakSince = double.NaN;

            _slow = _slow || vessel.srfSpeed < FinalSlowSpeed;
            // The descent cap and the idle throttle as long as the air-breathers run, whoever carries (2026-10-21: with the
            // rockets back, no cap, no thrust from 6.5 to 1.2 km and nothing to steer with — 1.2 km off).
            bool airCarrying = AirIdle;

            Vector3d targetPos = body.GetWorldSurfacePosition(_targetLat, _targetLon, _targetAlt);
            Vector3d toTarget = targetPos - com;
            toTarget -= Vector3d.Dot(toTarget, up) * up;
            _overTarget = airCarrying && _slow && (_overTarget
                ? toTarget.magnitude < 3 * OverTargetRadius
                : toTarget.magnitude < OverTargetRadius && horizontal.magnitude < OverTargetHorizontal);

            // Vertical speed profile: down at most vDes, never up; the profile's own deceleration fed forward.
            double aBrake = (_overTarget ? OverTargetBrakeShare : FinalBrakeShare) * (aMax - g);
            // With the hover on, the profile stops at the hover height instead of the ground.
            double hoverHeight = DeorbitSettings.HoverHeight.Val;
            double hp = DeorbitSettings.Hover && _hoverState == HoverState.Off ? Math.Max(0, h - hoverHeight) : h;
            double vDes, feedForward;
            if (hp > FlareHeight)
            {
                vDes = Math.Sqrt(2 * aBrake * (hp - FlareHeight)) + FlareSpeed;
                feedForward = aBrake * Math.Max(0, Math.Min(1.5, -vs / Math.Max(1, vDes)));
            }
            else
            {
                vDes = TouchSpeed + (FlareSpeed - TouchSpeed) * hp / FlareHeight;
                feedForward = (FlareSpeed - TouchSpeed) / FlareHeight * Math.Max(0, -vs);
            }
            double cap = _overTarget ? OverTargetCap : SlowDescentCap;
            if (_slow && airCarrying && vDes > cap)
            {
                vDes = cap;
                feedForward = 0;
            }
            double aUp = Math.Max(0, g + feedForward + (-vDes - vs) / VerticalTau);
            if (vs > 0)
                aUp = Math.Min(aUp, 0.9 * g);

            if (!_gearDone && h < GearHeight)
            {
                _gearDone = true;
                vessel.ActionGroups.SetGroup(KSPActionGroup.Gear, true);
                Log.Info($"landing autopilot: final: legs out at {h:F0} m");
            }

            if (_slow && DeorbitSettings.Hover && _hoverState == HoverState.Off && h <= hoverHeight + HoverEnterMargin)
                BeginHover(h);
            if (_hoverState == HoverState.Holding || _hoverState == HoverState.Descending)
            {
                Hover(now, h, g, aMax, up, vs, horizontal, toTarget, aBrake);
                return;
            }

            double command, tilt = 0, aimThrottle = 0;
            if (!_slow)
            {
                HoldTailFirst();
                bool aligned = Core.Attitude.attitudeAngleFromTarget() <= EntryAlignedAngle;
                OverheatGuard.Measure(vessel);
                double heatStart = DeorbitSettings.HeatStart.Val, heatFull = Math.Max(heatStart + 0.01, DeorbitSettings.HeatFull.Val);
                double floor = Math.Max(0, Math.Min(1, (OverheatGuard.HottestRatio - heatStart) / (heatFull - heatStart)));
                double cosUp = Math.Max(0.1, -vs / Math.Max(1, vessel.srfSpeed));
                double vertical = aUp / (aMax * cosUp);
                // Braking for the target only while there is horizontal speed to take off: falling nearly straight, the
                // burn along the retrograde only slows the fall (2026-10-21: full throttle and 150 m/s on and off).
                if (horizontal.magnitude > FinalAimMinHorizontal && Time.realtimeSinceStartup >= _nextSolveReal)
                {
                    _nextSolveReal = Time.realtimeSinceStartup + 1f;
                    double x = DeorbitPlanner.ThrottleForAim(vessel, 0, vessel.altitude + 1000, _targetAlt, out _downFree, out _downFull, fullThrust);
                    if (!double.IsNaN(x))
                        _aimThrottle = x;
                    if (!_brakeLatched && _aimThrottle * aMax >= FinalStartAccel)
                    {
                        _brakeLatched = true;
                        Log.Info($"landing autopilot: final: braking burn for the target at {vessel.altitude / 1000:F1} km, {vessel.srfSpeed:F0} m/s, " +
                                 $"throttle {_aimThrottle:F2} of {fullThrust:F0} kN, fall without braking {_downFree / 1000:F2} km");
                    }
                }
                else if (horizontal.magnitude <= FinalAimMinHorizontal)
                    _aimThrottle = 0;
                aimThrottle = _brakeLatched ? _aimThrottle : 0;
                command = aligned ? Math.Max(Math.Max(vertical, aimThrottle), floor) : 0;
            }
            else
            {
                // Over the target: a horizontal speed towards it, slower near it and near the ground.
                double maxSpeed = h < FlareHeight ? FinalTouchHorizontal : FinalMaxHorizontal;
                Vector3d wanted = toTarget * HorizontalGain;
                if (wanted.magnitude > maxSpeed)
                    wanted = wanted.normalized * maxSpeed;
                Vector3d aSide = (wanted - horizontal) / HorizontalTau;
                // Sideways only as a tilt of the upward thrust; less of it near the ground.
                double maxTilt = h < FlareTiltHeight ? FlareTilt : MaxTilt;
                double sideMax = aUp * Math.Tan(maxTilt * Mathf.Deg2Rad);
                if (aSide.magnitude > sideMax)
                    aSide = aSide.normalized * sideMax;
                Vector3d thrust = up * aUp + aSide;
                Vector3d direction = thrust.magnitude > 1e-3 ? thrust.normalized : up;
                tilt = Vector3d.Angle(direction, up);
                Core.Attitude.attitudeTo(direction, AttitudeReference.INERTIAL_COT, this, true);
                _attitudeTaken = true;
                // The throttle holds the vertical part whatever the attitude: 2026-10-21 it was cut while the vessel
                // turned (11 m/s at touchdown). Leaning past NoseUpLimit only the vertical share counts.
                double cosNose = Vector3d.Dot(Core.VesselState.thrustForward, up);
                command = aUp / (aMax * Math.Max(NoseUpLimit, cosNose));
            }
            command = Math.Max(AirIdle ? AirIdleThrottle : 0, Math.Min(1, command));
            Core.Thrust.TargetThrottle = (float)command;
            UpdateAirEngines(now, command, vs, vDes);

            if (now >= _nextFinalLogUT)
            {
                _nextFinalLogUT = now + 2;
                Log.Info($"landing autopilot: final: {(_slow ? "slow" : "fast")}, {h:F0} m up, vs {vs:F1} (profile -{vDes:F1}), horizontal {horizontal.magnitude:F1} m/s, " +
                         $"target {toTarget.magnitude:F0} m away, throttle {command:F3} of {fullThrust:F0} kN ({_airState}{(_overTarget ? ", over the target" : "")})" +
                         (!_slow ? $" (for the target {aimThrottle:F2}{(_brakeLatched ? "" : $", needs {_aimThrottle:F2}")}, fall {_downFree / 1000:F2} km)" : $", tilt {tilt:F1}°"));
            }
        }

        // ---------------------------------------------------------------- hover and RCS (decision 13)

        private enum HoverState { Off, Skipped, Holding, Descending }

        private void BeginHover(double h)
        {
            _rcs = RcsCapability.Measure(Vessel);
            if (!_rcs.Any || RcsDrive.PropellantAmount(Vessel) < 0.01)
            {
                _hoverState = HoverState.Skipped;
                Log.Info("landing autopilot: final: no usable RCS, no hover");
                return;
            }
            _hoverState = HoverState.Holding;
            _hoverSince = Planetarium.GetUniversalTime();
            _arrivedSince = double.NaN;
            // Decision 5 keeps RCS off in the air; the hover is the player's choice to use it (restored at the end).
            Vessel.ActionGroups.SetGroup(KSPActionGroup.RCS, true);
            Log.Info($"landing autopilot: final: hover at {DeorbitSettings.HoverHeight.Val:F0} m (now {h:F0} m), moving over the target on RCS");
        }

        /// <summary>
        /// Holding: thrust straight up, the height held at HoverHeight; RCS gives a horizontal speed towards the target
        /// (HoverGain per metre, at most HoverMaxHorizontal, HoverNearHorizontal within HoverNearRadius). Over the target
        /// (within HoverArrive m and HoverArriveSpeed m/s for HoverSettle s, or after HoverMaxSeconds) straight down, at
        /// most HoverDescent m/s and the touchdown flare, RCS still holding the vessel over the point.
        /// </summary>
        private void Hover(double now, double h, double g, double aMax, Vector3d up, double vs, Vector3d horizontal, Vector3d toTarget, double aBrake)
        {
            double distance = toTarget.magnitude;
            double wantedVs;
            if (_hoverState == HoverState.Holding)
            {
                wantedVs = Math.Max(-HoverMaxVs, Math.Min(HoverMaxClimb, (DeorbitSettings.HoverHeight.Val - h) / HoverTau));
                bool arrived = distance < HoverArrive && horizontal.magnitude < HoverArriveSpeed;
                if (!arrived)
                    _arrivedSince = double.NaN;
                else if (double.IsNaN(_arrivedSince))
                    _arrivedSince = now;
                bool timedOut = now - _hoverSince > HoverMaxSeconds;
                if (arrived && now - _arrivedSince >= HoverSettle || timedOut)
                {
                    _hoverState = HoverState.Descending;
                    Log.Info($"landing autopilot: final: {(timedOut ? "hover timed out" : "over the target")} ({distance:F1} m, {horizontal.magnitude:F2} m/s " +
                             $"after {now - _hoverSince:F0} s), going straight down");
                }
            }
            else
            {
                double vDes = h > FlareHeight
                    ? Math.Min(HoverDescent, Math.Sqrt(2 * aBrake * (h - FlareHeight)) + FlareSpeed)
                    : TouchSpeed + (FlareSpeed - TouchSpeed) * h / FlareHeight;
                wantedVs = -vDes;
            }
            double aUp = Math.Max(0, g + (wantedVs - vs) / VerticalTau);
            if (vs > HoverMaxClimb)
                aUp = Math.Min(aUp, 0.9 * g);

            // Far from the point the main engines lean towards it (RCS at 5 m/s took minutes for 1.2 km, 2026-10-21);
            // within HoverRcsRadius thrust straight up and RCS only.
            Vector3d direction = up;
            if (distance > HoverRcsRadius)
            {
                Vector3d wantedFar = toTarget * HorizontalGain;
                if (wantedFar.magnitude > FinalMaxHorizontal)
                    wantedFar = wantedFar.normalized * FinalMaxHorizontal;
                Vector3d aSide = (wantedFar - horizontal) / HorizontalTau;
                double sideMax = aUp * Math.Tan(HoverTilt * Mathf.Deg2Rad);
                if (aSide.magnitude > sideMax)
                    aSide = aSide.normalized * sideMax;
                Vector3d thrust = up * aUp + aSide;
                if (thrust.magnitude > 1e-3)
                    direction = thrust.normalized;
            }
            Core.Attitude.attitudeTo(direction, AttitudeReference.INERTIAL_COT, this, true);
            _attitudeTaken = true;
            double cosNose = Vector3d.Dot(Core.VesselState.thrustForward, up);
            double command = Math.Max(AirIdle ? AirIdleThrottle : 0, Math.Min(1, aUp / (aMax * Math.Max(NoseUpLimit, cosNose))));
            Core.Thrust.TargetThrottle = (float)command;

            double maxSide = distance < HoverNearRadius ? HoverNearHorizontal : HoverMaxHorizontal;
            Vector3d wanted = toTarget * HoverGain;
            if (wanted.magnitude > maxSide)
                wanted = wanted.normalized * maxSide;
            _rcsCommand = distance > HoverRcsRadius
                ? Vector3d.zero
                : RcsDrive.Command(Vessel.ReferenceTransform, horizontal - wanted, _rcs, HoverDeadband);
            UpdateAirEngines(now, command, vs, -wantedVs);

            if (now >= _nextFinalLogUT)
            {
                _nextFinalLogUT = now + 2;
                Log.Info($"landing autopilot: final: {(_hoverState == HoverState.Holding ? "hover" : "down")}, {h:F1} m up, vs {vs:F2} (wanted {wantedVs:F2}), " +
                         $"horizontal {horizontal.magnitude:F2} m/s, target {distance:F1} m away, throttle {command:F3}, " +
                         $"RCS {_rcsCommand.Value.x:F2}/{_rcsCommand.Value.y:F2}/{_rcsCommand.Value.z:F2}");
            }
        }

        public override void Drive(FlightCtrlState s)
        {
            if (_rcsCommand.HasValue)
                RcsDrive.Apply(s, _rcsCommand.Value);
        }

        // ---------------------------------------------------------------- air-breathers in the final

        /// <summary>None: not tried yet; Tried: no air-breathers aboard; Backup: the rockets are back for good.</summary>
        private enum AirState { None, Tried, Spooling, Carrying, Backup }

        private string PhaseLabel => Current == Step.Final ? "final" : "entry";

        /// <summary>
        /// The engines of the atmosphere part (air) or those of the vacuum part it takes over from: the player's choice
        /// in the profile (decision 3), else the engines along the axis burning intake air or not, in their current mode.
        /// </summary>
        private List<ModuleEngines> Engines(bool air)
        {
            if (LandingEngines.Chosen)
                return LandingEngines.Engines(Vessel, air);
            var list = new List<ModuleEngines>();
            Vector3d nose = Vessel.ReferenceTransform.up;
            foreach (Part part in Vessel.parts)
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                    if (engine.isEnabled && LandingCheck.BurnsAir(engine) == air && Vector3d.Dot(LandingCheck.ThrustDirection(engine), nose) >= 0.5)
                        list.Add(engine);
            return list;
        }

        /// <summary>
        /// Lights the air-breathers (decision 6: they brake first; KSPIE nozzles spool some 10 s): low in the entry, or at
        /// the start of the final if the entry did not. Without any it stays None (and is not tried again).
        /// </summary>
        private void IgniteAirEngines(double now, string phase)
        {
            _airState = AirState.Tried;
            _rocketsOff.Clear();
            int lit = 0;
            if (LandingEngines.Chosen)
            {
                // The player's atmosphere part, in its modes (a group in both parts switches here).
                int before = Engines(true).Count(e => e.EngineIgnited);
                LandingEngines.StartAtmosphere(Vessel);
                lit = Engines(true).Count(e => e.EngineIgnited) - before;
            }
            List<ModuleEngines> air = Engines(true);
            if (air.Count == 0)
                return;
            foreach (ModuleEngines engine in air)
                if (!engine.EngineIgnited)
                {
                    engine.Activate();
                    lit++;
                }
            _airState = AirState.Spooling;
            _airSince = now;
            _flameoutSince = double.NaN;
            _airBreathing = air.Exists(LandingCheck.BurnsAir);
            _rocketThrustAtLight = Engines(false).Sum(e => (double)e.finalThrust);
            Log.Info($"landing autopilot: {phase}: {AtmoLabel} ×{air.Count} lit ({lit} newly) at {Vessel.altitude / 1000:F1} km, Mach {Vessel.mach:F1}; " +
                     $"{VacuumLabel} carry ({_rocketThrustAtLight:F0} kN now) until the {AtmoLabel} give as much");
        }

        /// <summary>
        /// The player's rule (2026-10-21): once the air-breathers have run AirMinRun s without a flameout and give at least
        /// the thrust the rockets gave when they were lit, the rockets go off for good — no switching back and forth, and
        /// their propellant (an empty KSPIE engine locks the throttle of the whole vessel, CLAUDE.md #13) is kept. Only a
        /// flameout brings them back, with all the air-breathers off (one dead in a symmetric group pushes the vessel
        /// round, decision 6), and only those that still have propellant.
        /// </summary>
        private void UpdateAirEngines(double now, double command, double vs, double vDes)
        {
            if (_airState != AirState.Spooling && _airState != AirState.Carrying)
                return;
            List<ModuleEngines> air = Engines(true);
            ModuleEngines dead = now - _airSince < FlameoutGrace ? null : air.Find(e => e.flameout || !e.EngineIgnited);
            if (dead == null)
                _flameoutSince = double.NaN;
            else
            {
                if (double.IsNaN(_flameoutSince))
                    _flameoutSince = now;
                if (now - _flameoutSince < FlameoutConfirm)
                    return;
                if (_airState == AirState.Spooling)
                    _rocketsOff.Clear();
                RelightRockets($"an engine of the {AtmoLabel} flamed out ({dead.part.partInfo.title}: {(dead.EngineIgnited ? "flameout" : "not ignited")}, " +
                               $"{now - _airSince:F1} s after the lighting, Mach {Vessel.mach:F1})", true);
                return;
            }
            if (_airState == AirState.Carrying)
                return;
            double airThrust = air.Sum(e => (double)e.finalThrust);
            if (now - _airSince < AirMinRun || airThrust < _rocketThrustAtLight)
                return;
            foreach (ModuleEngines engine in Engines(false))
                if (engine.EngineIgnited && engine.allowShutdown)
                {
                    engine.Shutdown();
                    _rocketsOff.Add(engine);
                }
            _airState = AirState.Carrying;
            Log.Info($"landing autopilot: {PhaseLabel}: {AtmoLabel} carry ({airThrust:F0} kN against the {VacuumLabel}' {_rocketThrustAtLight:F0} kN, " +
                     $"after {now - _airSince:F0} s) at {Vessel.altitude / 1000:F1} km, {VacuumLabel} ×{_rocketsOff.Count} off for good");
        }

        /// <summary>The atmosphere part is running (lit by us, not flamed out).</summary>
        private bool AirRunning => _airState == AirState.Spooling || _airState == AirState.Carrying;

        /// <summary>
        /// The atmosphere part runs and burns intake air: the idle throttle (KSPIE nozzles left at 0 spin down) and the
        /// slow descent cap (thrust to steer with) are for air-breathers; a rocket atmosphere part goes without them.
        /// </summary>
        private bool AirIdle => AirRunning && _airBreathing;

        private static string AtmoLabel => LandingEngines.Chosen ? "atmosphere part" : "air-breathers";
        private static string VacuumLabel => LandingEngines.Chosen ? "vacuum part" : "rockets";

        /// <summary>
        /// The rockets back on (only after a flameout). On a flameout the air-breathers go off too, all of them: one dead
        /// in a symmetric group pushes the vessel round (decision 6). A rocket out of propellant stays off: lit, an empty
        /// KSPIE engine locks the throttle at 0 (CLAUDE.md #13).
        /// </summary>
        private void RelightRockets(string why, bool airOff = false)
        {
            if (_rocketsOff.Count == 0)
                _rocketsOff.AddRange(Engines(false).Where(e => !e.EngineIgnited));
            foreach (ModuleEngines engine in _rocketsOff)
                if (engine != null && !engine.EngineIgnited && !OutOfPropellant(engine))
                    engine.Activate();
            int airStopped = 0;
            if (airOff)
                foreach (ModuleEngines engine in Engines(true))
                    if (engine.EngineIgnited && engine.allowShutdown)
                    {
                        engine.Shutdown();
                        airStopped++;
                    }
            Log.Info($"landing autopilot: {PhaseLabel}: {VacuumLabel} ×{_rocketsOff.Count} back on{(airOff ? $", {AtmoLabel} ×{airStopped} off" : "")}: {why}");
            _rocketsOff.Clear();
            _airState = AirState.Backup;
        }

        /// <summary>An engine whose propellants (with mass) are below EmptyShare of their tanks.</summary>
        private static bool OutOfPropellant(ModuleEngines engine) => PropellantShare(engine) < EmptyShare;

        private static double PropellantShare(ModuleEngines engine)
        {
            double least = 1;
            if (engine.propellants == null)
                return least;
            foreach (Propellant p in engine.propellants)
            {
                if (p.resourceDef == null || p.resourceDef.density <= 0)
                    continue;
                engine.part.GetConnectedResourceTotals(p.id, out double amount, out double max);
                if (max > 0)
                    least = Math.Min(least, amount / max);
            }
            return least;
        }

        /// <summary>
        /// A KSP Interstellar Extended engine (InterstellarEngineController and its kin) with its propellant almost gone:
        /// on empty it locks the throttle of the whole vessel at 0, lit or not (CLAUDE.md #13). Its title, or null.
        /// </summary>
        public static string EmptyKspieEngine(Vessel vessel)
        {
            foreach (Part part in vessel.parts)
            {
                bool kspie = false;
                foreach (PartModule module in part.Modules)
                    for (Type t = module.GetType(); t != null && !kspie; t = t.BaseType)
                        kspie = t.Name == "InterstellarEngineController";
                if (!kspie)
                    continue;
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                    if (engine.isEnabled && !LandingCheck.BurnsAir(engine) && PropellantShare(engine) < KspieLowShare)
                        return part.partInfo?.title ?? part.name;
            }
            return null;
        }

        private void Touchdown()
        {
            CelestialBody body = Vessel.mainBody;
            double miss = Geo.Distance(body, _targetLat, _targetLon, Vessel.latitude, Vessel.longitude);
            ReleaseThrottle();
            ReleaseAttitude();
            // Standing up: in the navball's surface mode KSP's "radial in" is the up axis (VesselAutopilot, surface mode).
            FlightGlobals.SetSpeedMode(FlightGlobals.SpeedDisplayModes.Surface);
            SasOn(VesselAutopilot.AutopilotMode.RadialIn);
            Log.Info($"landing autopilot: landed {miss:F0} m from the target ({Vessel.latitude:F5}°, {Vessel.longitude:F5}°), {Vessel.srfSpeed:F1} m/s" +
                     (_rocketsOff.Count > 0 ? $"; {VacuumLabel} ×{_rocketsOff.Count} left off" : string.Empty));
            _rocketsOff.Clear();
            Current = Step.Done;
            Status = Localizer.Format("#LOC_MJTweaks_LA_Landed", miss.ToString("F0"));
            Failed = false;
            Users.Clear();
            Enabled = false;
        }

        private void TakeThrottle()
        {
            if (_throttleTaken)
                return;
            MechJebModuleThrustController thrust = Core.Thrust;
            _limiters = new[] { thrust.LimitAcceleration, thrust.LimitDynamicPressure, thrust.LimitThrottle, thrust.LimitToTerminalVelocity, thrust.LimitToPreventOverheats };
            // The ascent's limiters would hold the braking back (2026-10-18: the acceleration limit cut the throttle to 0.235).
            thrust.LimitAcceleration = thrust.LimitDynamicPressure = thrust.LimitThrottle = thrust.LimitToTerminalVelocity = thrust.LimitToPreventOverheats = false;
            thrust.Users.Add(this);
            thrust.TargetThrottle = 0;
            _throttleTaken = true;
        }

        private void ReleaseThrottle()
        {
            _rcsCommand = null;
            if (_throttleTaken)
            {
                MechJebModuleThrustController thrust = Core.Thrust;
                thrust.ThrustOff();
                thrust.Users.Remove(this);
                thrust.LimitAcceleration = _limiters[0];
                thrust.LimitDynamicPressure = _limiters[1];
                thrust.LimitThrottle = _limiters[2];
                thrust.LimitToTerminalVelocity = _limiters[3];
                thrust.LimitToPreventOverheats = _limiters[4];
                _throttleTaken = false;
            }
            if (_rcsTaken && Vessel != null)
            {
                Vessel.ActionGroups.SetGroup(KSPActionGroup.RCS, _oldRcs);
                _rcsTaken = false;
            }
        }

        /// <summary>At the top of the atmosphere (entry by hand) or the bottom of the braking: the vessel goes to the player, SAS on retrograde.</summary>
        private void Finish()
        {
            bool entryLed = Current == Step.Entry;
            StopWarp();
            ReleaseThrottle();
            ReleaseAttitude();
            SasOn(VesselAutopilot.AutopilotMode.Retrograde);
            double down = DeorbitPlanner.Now(Vessel, 0, double.NaN, out double cross);
            Log.Info($"landing autopilot: {(entryLed ? $"braking done at {Vessel.altitude / 1000:F1} km, {Vessel.srfSpeed:F0} m/s" : "at the top of the atmosphere")}, " +
                     $"prediction {down / 1000:F2} km along, {cross / 1000:F2} km across; handed to the player (SAS retrograde)");
            Current = Step.Done;
            Status = Localizer.Format(entryLed ? "#LOC_MJTweaks_LA_DoneEntry" : "#LOC_MJTweaks_LA_Done");
            Failed = false;
            Users.Clear();
            Enabled = false;
        }

        /// <summary>
        /// SAS on in this mode, or in stability assist if the vessel cannot hold it. Enabled at once: with only the action
        /// group set, VesselAutopilot.Update turns it on next frame by Enable(), which is always stability assist and
        /// overwrites a mode set before (2026-10-21: radial in became stability assist in the same second).
        /// </summary>
        private void SasOn(VesselAutopilot.AutopilotMode mode)
        {
            VesselAutopilot autopilot = Vessel.Autopilot;
            if (!autopilot.CanSetMode(mode))
                mode = VesselAutopilot.AutopilotMode.StabilityAssist;
            Vessel.ActionGroups.SetGroup(KSPActionGroup.SAS, true);
            if (!autopilot.Enabled)
                autopilot.Enable(mode);
            else
                autopilot.SetMode(mode);
        }

        /// <summary>How far the roll is from the profile's, degrees (MechJeb's roll of the vessel: 0 with the top to the sky).</summary>
        private double RollOff()
        {
            double roll = Core.VesselState.vesselRoll.Value;
            return Math.Abs(Mathf.DeltaAngle((float)roll, (float)DeorbitSettings.Roll.Val));
        }

        /// <summary>Tail first along the surface velocity with the profile's roll (MechJeb's Smart A.S.S. surface retrograde).</summary>
        private void HoldTailFirst()
        {
            Quaternion attitude = Quaternion.AngleAxis((float)DeorbitSettings.Roll.Val + 180f, Vector3.forward)
                                  * Quaternion.AngleAxis(180f, Vector3.right);
            Core.Attitude.attitudeTo(attitude, AttitudeReference.SURFACE_VELOCITY, this);
            _attitudeTaken = true;
        }

        /// <summary>
        /// Our warp to the atmosphere is over: 1x and MechJeb's warp target cleared. Left set, MechJeb's warp
        /// controller warps to it by itself every tick, in the air with physics warp x2 (2026-10-20: x2 kept coming
        /// back during the player's landing).
        /// </summary>
        private void StopWarp()
        {
            if (!_warping)
                return;
            _warping = false;
            _airState = AirState.None;
            _rocketsOff.Clear();
            Core.Warp.MinimumWarp(true);
        }

        private void ReleaseAttitude()
        {
            if (!_attitudeTaken)
                return;
            Core.Attitude.attitudeDeactivate();
            _attitudeTaken = false;
        }

        private bool OutOfRailsWarp()
        {
            if (TimeWarp.WarpMode == TimeWarp.Modes.HIGH && TimeWarp.CurrentRateIndex > 0)
            {
                Core.Warp.MinimumWarp(true);
                return false;
            }
            return !Vessel.packed;
        }

        // ---------------------------------------------------------------- helpers

        /// <summary>An apsis time at least BurnLead ahead (a circular orbit's apsides are anywhere: then simply BurnLead ahead).</summary>
        private static double Upcoming(Orbit orbit, double ut, double now)
        {
            if (double.IsNaN(ut) || orbit.eccentricity < 1e-4)
                return now + BurnLead;
            while (ut < now + BurnLead)
                ut += orbit.period;
            return ut;
        }

        /// <summary>Time for the track to come round over the same ground point, s (the orbit against the body's turn).</summary>
        private static double GroundPeriod(Orbit orbit)
        {
            CelestialBody body = orbit.referenceBody;
            double n = 2 * Math.PI / orbit.period;
            double turn = body.rotates && body.rotationPeriod > 0 ? 2 * Math.PI / body.rotationPeriod : 0;
            double prograde = orbit.inclination <= 90 ? 1 : -1;
            double relative = Math.Abs(n - prograde * turn);
            return relative > 1e-9 ? 2 * Math.PI / relative : orbit.period;
        }

        private static string OrbitText(Orbit o) => $"{o.PeA / 1000:F1} x {o.ApA / 1000:F1} km, inc {o.inclination:F2}°";

        private static string PlanText(DeorbitPlanner.Plan p, double now) =>
            p.Found
                ? $"burn in {p.UT - now:F0} s, {p.DeltaV:F1} m/s, ends {p.Down / 1000:F2} km along, {p.Cross / 1000:F2} km across, " +
                  $"fall {p.FlightTime:F0} s ({p.Tries} tries, {p.Milliseconds:F0} ms)"
                : $"none ({p.Problem}, {p.Tries} tries, {p.Milliseconds:F0} ms)";

        public static string StepName(Step step)
        {
            switch (step)
            {
                case Step.EntryOrbit: return Localizer.Format("#LOC_MJTweaks_LA_StepEntry");
                case Step.Plane: return Localizer.Format("#LOC_MJTweaks_LA_StepPlane");
                case Step.Deorbit: return Localizer.Format("#LOC_MJTweaks_LA_StepDeorbit");
                case Step.Trim: return Localizer.Format("#LOC_MJTweaks_LA_StepTrim");
                case Step.Coast: return Localizer.Format("#LOC_MJTweaks_LA_StepCoast");
                case Step.Entry: return Localizer.Format("#LOC_MJTweaks_LA_StepEntryLed");
                case Step.Final: return Localizer.Format("#LOC_MJTweaks_LA_StepFinal");
                default: return string.Empty;
            }
        }
    }
}
