using System;
using System.Collections.Generic;
using KSP.Localization;
using MechJebTweaks.Docking;
using MechJebTweaks.PhysicsWarp;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Rendezvous
{
    /// <summary>
    /// Safe rendezvous autopilot, started from the "Rendezvous with offset" window. It never plans the
    /// whole route at once: each maneuver is computed from the orbit the previous one actually gave,
    /// executed by MechJeb's node executor, and only then is the next one chosen. Errors of long burns
    /// (KSPIE thermal nozzles) therefore do not pile up.
    ///
    /// At the start, from an eccentric orbit or one in another plane, the whole route is chosen once
    /// (ChooseRoute: less dV unless much slower): circularize at either apsis first, or one burn at a node
    /// (an apsis when the planes are close) that turns the plane and puts the opposite apsis at a waiting
    /// orbit next to the target. Then, anew after every burn, first matching rule wins:
    ///   0. that one burn of the chosen route, if any;
    ///   1. orbit eccentric → circularize at the apsis nearest the aimed radius (the chosen apsis, or the
    ///      waiting orbit);
    ///   2. planes differ by more than Settings.RzPlaneAngle → match planes at the nearest node;
    ///   3. no waiting orbit yet and our orbit too close in size to the target's, or so far that the braking
    ///      after a direct transfer would be too long for one burn → raise (or lower) the opposite apsis to
    ///      the waiting orbit; rule 1 then circularizes there;
    ///   4. otherwise the safe Hohmann transfer (OffsetMath), refused before the burn if its braking would be
    ///      too long; it ends the preparation.
    /// Then: mid-course correction with RCS only (skipped without RCS), then velocity matching at the
    /// offset distance. MechJeb picks this module up like its own (it scans all assemblies for
    /// ComputerModule types); the window starts and stops it through Users.
    ///
    /// "Small maneuvers on RCS" (the window's checkbox): a burn of at most the window's dV, and the braking when
    /// the speed at the target is at most that, go on RCS without turning the vessel — every ignition of the main
    /// engine costs one of its limited starts (KerbalismEngineFailures). Only when RCS gives it within
    /// Settings.RzRcsMaxSeconds and on at most Settings.RzRcsPropellantShare of the RCS propellant.
    /// </summary>
    public class SafeRendezvousAutopilot : ComputerModule
    {
        public enum Step
        {
            Idle,
            RouteBurn,
            Circularize,
            MatchPlanes,
            Phasing,
            Hohmann,
            WaitCorrection,
            RcsCorrection,
            Matching,
            Done,
            Stopped
        }

        public Step Current { get; private set; } = Step.Idle;

        /// <summary>Localized status line: the current step, or the result of the last run.</summary>
        public string Status { get; private set; } = string.Empty;

        public bool Failed { get; private set; }

        /// <summary>When the next burn or check is due (NaN when nothing is scheduled).</summary>
        public double NextEventUT { get; private set; } = double.NaN;

        private Vessel _vessel;
        private ITargetable _target;
        private double _distance;
        private bool _executing;
        private bool _needPlan;
        private double _settleUntil;
        private Step _lastPlanned;
        private int _attempts;
        private double _phasingRadius;
        /// <summary>Radius the circularization aims at (the chosen apsis, later the waiting orbit); NaN = not chosen yet.</summary>
        private double _aimRadius = double.NaN;
        /// <summary>The route from the starting orbit, chosen at the first plan (ChooseRoute).</summary>
        private bool _routeChosen;
        private Route _route;
        private bool _routeBurnDone;
        private RouteKind? _pickedRoute;
        private int _waitingRepicks;
        /// <summary>MechJeb's node executor flies a node for us (<see cref="ExecutorForUs"/>).</summary>
        internal bool FliesNode => Enabled && _executing;
        private readonly BurnWatch _burn = new BurnWatch();
        /// <summary>A warp to a time of ours is set in MechJeb: it raises the rate again every tick till that time.</summary>
        private bool _warping;

        // The burn being executed: to tell a finished burn from a cancelled one.
        private Orbit _orbitBefore;
        private double _plannedDv;

        // Mid-course correction
        private double _correctionCheckUT;
        private Orbit _desiredOrbit;
        private double _correctionStartUT;
        private double _correctionDeadline;
        private double _convergedSince;
        private RcsCapability _rcs;
        private Vector3d? _rcsCommand;
        private bool _controlsTaken;
        private bool _oldRcs;
        private bool _oldSas;
        private VesselAutopilot.AutopilotMode _oldSasMode;
        private double _nextRcsLogUT;

        // Braking guidance
        private double _burnStartUT;
        private double _burnDeadline;
        private double _burnThrottle;
        private double _nextTrimUT;
        private float _nextTrimReal;
        private BrakePhase _brakePhase;
        private double _alignedSince;
        /// <summary>Direction of the relative velocity at the closest approach (orbit frame): "along" for the burn plan.</summary>
        private Vector3d _approachDir;
        private bool _engineTaken;
        /// <summary>The braking burn has the throttle: MechJeb's limiters, but for the guard of overheating engines, do not count: the burn is planned for all of the thrust (<see cref="Landing.LimitersPatch"/>).</summary>
        internal bool LeadsThrottle => _engineTaken;
        private Vector3d _tailDirection;
        private double _noThrustSince = double.NaN;
        private const double NoThrustSeconds = 1.5;
        private double _tailUntil;
        private double _cleanupDeadline;

        /// <summary>Why PickWaitingOrbit found none (localized).</summary>
        private string _noPhasing;

        // Small maneuvers on RCS
        /// <summary>The largest burn flown on RCS, m/s; 0: everything with the main engine.</summary>
        private double _rcsMaxDv;
        /// <summary>The current step's burn is flown on RCS onto _desiredOrbit (no node executor).</summary>
        private bool _rcsBurn;
        /// <summary>The braking at the target is on RCS, planned at _rcsBrakeAccel (full RCS command).</summary>
        private bool _rcsBrake;
        private double _rcsBrakeAccel;

        // Sideways RCS nudges during the burn
        private bool _nudging;
        private Vector3d _nudgeCommand;
        private double _nudgeEndUT;
        private double _nextNudgeUT;
        private bool _nudgeRcsOn;
        private bool _oldRcsNudge;

        private const double SettleSeconds = 1.0;
        private const double BurnLead = 30.0;

        public SafeRendezvousAutopilot(MechJebCore core) : base(core)
        {
        }

        // ---------------------------------------------------------------- start / stop

        /// <summary>Why the autopilot cannot start now (localized), or null.</summary>
        public static string CannotStartReason(Vessel vessel)
        {
            ITargetable target = vessel.targetObject;
            // a moon has an orbit too, but the miss distance counts from its centre, and the game drops the target at the border of its sphere of influence
            if (target is CelestialBody)
                return Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrTargetBody");
            Orbit targetOrbit = target?.GetOrbit();
            if (targetOrbit == null)
                return Localizer.Format("#LOC_MJTweaks_RZ_NoTarget");
            if (targetOrbit.referenceBody != vessel.orbit.referenceBody)
                return Localizer.Format("#LOC_MJTweaks_RZ_OtherSoi");
            Vessel targetVessel = target.GetVessel();
            if (targetVessel != null && targetVessel.LandedOrSplashed)
                return Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrTargetLanded");
            if (targetOrbit.eccentricity > Settings.RzTargetMaxEccentricity)
                return Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrTargetEcc",
                    targetOrbit.eccentricity.ToString("F3"), Settings.RzTargetMaxEccentricity.ToString("F3"));

            CelestialBody body = vessel.orbit.referenceBody;
            bool inAtmosphere = body.atmosphere && vessel.altitude < body.atmosphereDepth;
            if (vessel.LandedOrSplashed || inAtmosphere || vessel.orbit.eccentricity >= 1)
                return Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrNotOrbiting");
            return null;
        }

        private static Vessel _sizeOf, _sizeTarget;
        private static double _minDistance;
        private static float _sizeUntil;

        /// <summary>ТП-К55: the distance is from middle to middle, so at least half of both vessels' sizes and 50 m, as beside a vessel on the ground. Measured once a second.</summary>
        internal static double MinDistance(Vessel vessel, ITargetable target)
        {
            Vessel other = target?.GetVessel();
            if (vessel == null || other == null)
                return 1;
            if (_sizeOf != vessel || _sizeTarget != other || Time.realtimeSinceStartup >= _sizeUntil)
            {
                _sizeOf = vessel;
                _sizeTarget = other;
                _sizeUntil = Time.realtimeSinceStartup + 1;
                _minDistance = Landing.LandingPrediction.Clearance(vessel, other);
            }
            return _minDistance;
        }

        /// <param name="route">The route the player picked in the window; null: the autopilot chooses (ChooseRoute).</param>
        /// <param name="rcsMaxDv">Burns up to this dV (m/s) on RCS; 0: all with the main engine.</param>
        public void Start(object user, double distance, RouteKind? route, double rcsMaxDv)
        {
            _distance = Math.Max(MinDistance(Vessel, Vessel.targetObject), distance);
            _pickedRoute = route;
            _rcsMaxDv = Math.Max(0, rcsMaxDv);
            Users.Add(user);
        }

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
            _target = Vessel.targetObject;
            // the line and the step of the last run: a start that is refused must not show them
            Current = Step.Idle;
            Status = string.Empty;
            _executing = false;
            _burn.Reset();
            _warping = false;
            _needPlan = false;
            _settleUntil = 0;
            _lastPlanned = Step.Idle;
            _attempts = 0;
            _phasingRadius = 0;
            _aimRadius = double.NaN;
            _routeChosen = false;
            _route = default;
            _routeBurnDone = false;
            _waitingRepicks = 0;
            _rcsCommand = null;
            _controlsTaken = false;
            _rcsBurn = false;
            _rcsBrake = false;
            _rcsAllowed = Settings.RzRcsPropellantShare * RcsDrive.PropellantMass(Vessel);
            Failed = false;
            NextEventUT = double.NaN;

            // the window asks the same before its button; another caller, or a target changed since, is stopped here
            string reason = CannotStartReason(Vessel);
            if (reason != null)
            {
                Stop(reason, true);
                return;
            }
            Orbit orbit = Vessel.orbit;
            Orbit target = _target.GetOrbit();
            Log.Info($"rendezvous autopilot: started for {_target.GetDisplayName()} at offset {_distance:F0} m; " +
                     $"ours {OrbitText(orbit)}, target {OrbitText(target)}, relative inclination {orbit.RelativeInclination(target):F2}°" +
                     (_rcsMaxDv > 0 ? $"; small maneuvers up to {_rcsMaxDv:F1} m/s on RCS" : ""));
            PlanNext();
        }

        protected override void OnModuleDisabled()
        {
            if (_executing && Core.Node.Enabled)
                Core.Node.Abort();
            _executing = false;
            // The node of an RCS burn is only for the player to see; nothing executes it.
            if (_rcsBurn && Vessel == _vessel && Vessel.patchedConicSolver != null)
                Vessel.RemoveAllManeuverNodes();
            _rcsBurn = false;
            ReleaseControls();
            if (_warping)
                Core.Warp.MinimumWarp(true);
            _warping = false;
            AutoPhysicsWarp.DropOurs();
            NextEventUT = double.NaN;
            if (Current != Step.Done && Current != Step.Stopped)
            {
                Current = Step.Stopped;
                Status = Localizer.Format("#LOC_MJTweaks_RZ_AP_Stopped");
                Failed = true;
            }
            Log.Info($"rendezvous autopilot: stopped: {Current} ({Status})");
        }

        // ---------------------------------------------------------------- main loop

        public override void OnFixedUpdate()
        {
            // left for a vessel nearby or a kerbal outside, it would go on in the background and warp the time of the one the player flies now
            if (Vessel != _vessel || !Vessel.isActiveVessel)
            {
                Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_VesselChanged"), true);
                return;
            }
            if (Vessel.targetObject == null || Vessel.targetObject != _target || _target.GetOrbit() == null)
            {
                Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_TargetLost"), true);
                return;
            }

            // met a moon or left the sphere of influence: every node and plan is of an orbit that is no more
            if (Vessel.orbit.referenceBody != _target.GetOrbit().referenceBody)
            {
                Stop(Localizer.Format("#LOC_MJTweaks_RZ_OtherSoi"), true);
                return;
            }

            double now = Planetarium.GetUniversalTime();
            if (_executing)
            {
                if (Core.Node.Enabled)
                {
                    // Physics warp during MechJeb's turns and burns: PhysicsWarp.ExecutorPhysicsWarp, as for any node.
                    var nodes = Vessel.patchedConicSolver.maneuverNodes;
                    NextEventUT = nodes.Count > 0 ? nodes[0].UT : double.NaN;
                    BurnWatch.Verdict burn = _burn.Look(Core, Vessel, _plannedDv, now);
                    if (burn == BurnWatch.Verdict.Done)
                    {
                        nodes[0].RemoveSelf();
                        Core.Node.Abort();
                    }
                    else if (burn == BurnWatch.Verdict.Dead)
                    {
                        Log.Info($"rendezvous autopilot: {Current}: the burn is on and nothing comes off it, stopping");
                        string text = Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrNoPush");
                        ScreenMessages.PostScreenMessage(text, 10f, ScreenMessageStyle.UPPER_CENTER);
                        Stop(text, true);
                    }
                    return;
                }

                _executing = false;
                // The executor also ends when the player aborts it or deletes the node; then the orbit has
                // not changed (2026-10-12: a cancelled circularization was taken as done and planned twice more).
                double change = (Vessel.orbit.WorldOrbitalVelocityAtUT(now) - _orbitBefore.WorldOrbitalVelocityAtUT(now)).magnitude;
                if (Vessel.patchedConicSolver.maneuverNodes.Count > 0 || change < Math.Max(Math.Min(0.5, 0.5 * _plannedDv), 0.05 * _plannedDv))
                {
                    Log.Info($"rendezvous autopilot: {Current} not executed (velocity changed by {change:F2} of {_plannedDv:F2} m/s), stopping");
                    Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrNodeAborted"), true);
                    return;
                }
                Log.Info($"rendezvous autopilot: {Current} done: ours {OrbitText(Vessel.orbit)}, " +
                         $"relative inclination {Vessel.orbit.RelativeInclination(_target.GetOrbit()):F2}°");
                _settleUntil = now + SettleSeconds;
                AfterBurn();
                return;
            }

            if (now < _settleUntil)
                return;

            if (_rcsBurn)
            {
                RcsBurn(now);
                return;
            }

            if (_needPlan)
            {
                PlanNext();
                return;
            }

            switch (Current)
            {
                case Step.WaitCorrection:
                    WaitForCorrection(now);
                    break;
                case Step.RcsCorrection:
                    RcsCorrect(now);
                    break;
                case Step.Matching:
                    Brake(now);
                    break;
            }
        }

        public override void Drive(FlightCtrlState s)
        {
            if (_rcsCommand.HasValue)
                RcsDrive.Apply(s, _rcsCommand.Value);
        }

        /// <summary>What follows a finished burn.</summary>
        private void AfterBurn()
        {
            switch (Current)
            {
                case Step.RouteBurn:
                    _routeBurnDone = true;
                    _needPlan = true;
                    break;
                case Step.Circularize:
                case Step.MatchPlanes:
                case Step.Phasing:
                    _needPlan = true;
                    break;
                case Step.Hohmann:
                    BeginTransfer();
                    break;
            }
        }

        // ---------------------------------------------------------------- preparation

        private void PlanNext()
        {
            _needPlan = false;
            Orbit orbit = Vessel.orbit;
            Orbit target = _target.GetOrbit();
            double now = Planetarium.GetUniversalTime();

            if (orbit.eccentricity >= 1)
            {
                Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrNotOrbiting"), true);
                return;
            }

            Step step;
            Vector3d dV;
            double ut;
            try
            {
                if (!_routeChosen)
                {
                    // Once per run: the whole route from the starting orbit (see ChooseRoute).
                    _routeChosen = true;
                    if (orbit.eccentricity > Settings.RzRoundEccentricity || orbit.RelativeInclination(target) > Settings.RzPlaneAngle)
                    {
                        var all = new List<Route>();
                        _route = ChooseRoute(orbit, target, now, MaxAcceleration(), all);
                        if (!_route.Valid && all.Count > 0)
                        {
                            Log.Info($"rendezvous autopilot: every route is barred: {all[0].Blocked}");
                            Stop(all[0].Blocked, true);
                            return;
                        }
                        string by = "chosen";
                        if (_pickedRoute.HasValue && _pickedRoute.Value != _route.Kind)
                        {
                            int picked = all.FindIndex(r => r.Kind == _pickedRoute.Value && r.Blocked == null);
                            if (picked >= 0)
                            {
                                by = $"picked by the player (the autopilot's choice: {_route.Kind})";
                                _route = all[picked];
                            }
                            else
                                by = $"chosen (the player's pick {_pickedRoute.Value} is no longer possible)";
                        }
                        var others = new List<string>();
                        foreach (Route r in all)
                            if (r.Kind != _route.Kind)
                                others.Add(RouteText(r, orbit.referenceBody));
                        Log.Info($"rendezvous autopilot: route {RouteText(_route, orbit.referenceBody)} {by}" +
                                 (others.Count > 0 ? $" over {string.Join("; ", others)}" : ""));
                        if (_route.Kind == RouteKind.CircularizeAp)
                            _aimRadius = orbit.ApR;
                        else if (_route.Kind == RouteKind.CircularizePe)
                            _aimRadius = orbit.PeR;
                    }
                }

                // History (test 17, 2026-10-17): a 12-minute circularization at a waiting orbit 22 km above the target
                // ended at 598 x 658 km; circularizing again at the nearer apsis left the vessel on a round orbit just
                // below the target's, where it hardly drifts, and MechJeb's Hohmann transfer then wanted 722 m/s.
                // Now a missed waiting orbit is chosen anew from the orbit actually reached.
                if (_phasingRadius > 0 && (!_route.IsBurn || _routeBurnDone) && orbit.eccentricity <= Settings.RzRoundEccentricity
                    && WaitingOrbitMissed(orbit.semiMajorAxis, _phasingRadius, target.semiMajorAxis))
                {
                    if (_waitingRepicks >= Settings.RzMaxAttempts)
                    {
                        Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrRepeat", StepName(Step.Phasing), Settings.RzMaxAttempts), true);
                        return;
                    }
                    _waitingRepicks++;
                    Log.Info($"rendezvous autopilot: waiting orbit missed: at {(orbit.semiMajorAxis - orbit.referenceBody.Radius) / 1000:F1} km " +
                             $"instead of {(_phasingRadius - orbit.referenceBody.Radius) / 1000:F1} km (target at " +
                             $"{(target.semiMajorAxis - orbit.referenceBody.Radius) / 1000:F1} km), choosing it anew");
                    _phasingRadius = 0;
                }

                if (_route.Valid && _route.IsBurn && !_routeBurnDone)
                {
                    // One burn to the waiting orbit; then rule 1 circularizes there, no other waiting orbit is picked.
                    step = Step.RouteBurn;
                    _aimRadius = _route.WaitingRadius;
                    _phasingRadius = _route.WaitingRadius;
                    ut = _route.BurnUT;
                    dV = _route.BurnDv;
                }
                else if (orbit.eccentricity > Settings.RzRoundEccentricity)
                {
                    step = Step.Circularize;
                    if (double.IsNaN(_aimRadius))
                        _aimRadius = orbit.ApR;
                    ut = CircularizeUT(orbit, now);
                    dV = OrbitalManeuverCalculator.DeltaVToCircularize(orbit, ut);
                }
                else if (_phasingRadius > 0 && (!_route.IsBurn || _routeBurnDone)
                         && NearApsisTooClose(orbit, _phasingRadius, target.semiMajorAxis))
                {
                    // History (test 25, 2026-10-17): a 6-minute circularization at a waiting orbit 11 km above the
                    // target hit its radius (616.6 km) but ended at 605.5 x 627.7 km, "round" by eccentricity yet with
                    // the periapsis at the target's height; MechJeb's transfer then wanted 58 m/s instead of 4 and was
                    // refused. Now such an orbit is circularized once more at the apsis away from the target.
                    step = Step.Circularize;
                    _aimRadius = _phasingRadius > target.semiMajorAxis ? orbit.ApR : orbit.PeR;
                    ut = CircularizeUT(orbit, now);
                    dV = OrbitalManeuverCalculator.DeltaVToCircularize(orbit, ut);
                    Log.Info($"rendezvous autopilot: waiting orbit {(orbit.PeR - orbit.referenceBody.Radius) / 1000:F1} x " +
                             $"{(orbit.ApR - orbit.referenceBody.Radius) / 1000:F1} km comes too close to the target at " +
                             $"{(target.semiMajorAxis - orbit.referenceBody.Radius) / 1000:F1} km, circularizing again away from it");
                }
                else if (orbit.RelativeInclination(target) > Settings.RzPlaneAngle)
                {
                    step = Step.MatchPlanes;
                    if (!OffsetMath.MatchPlanesNearest(orbit, target, now + BurnLead, out dV, out ut, out _))
                    {
                        Stop(Localizer.Format("#LOC_MJTweaks_RZ_Failed", Localizer.Format("#LOC_MJTweaks_RZ_NoNodes")), true);
                        return;
                    }
                }
                else if (_phasingRadius <= 0
                         && (NeedsPhasing(orbit.semiMajorAxis, target.semiMajorAxis)
                             || BrakeTooLong(orbit.referenceBody.gravParameter, orbit.semiMajorAxis, target, MaxAcceleration()))
                         && PickWaitingOrbit(orbit, target, now))
                {
                    step = Step.Phasing;
                    if (_phasingRadius <= 0)
                    {
                        Stop(_noPhasing, true);
                        return;
                    }
                    _aimRadius = _phasingRadius;
                    ut = LeadTime(now, t => ChangeRadius(orbit, t, _phasingRadius));
                    dV = ChangeRadius(orbit, ut, _phasingRadius);
                }
                else
                {
                    step = Step.Hohmann;
                    OffsetMath.Result hohmann = PlanTransfer(orbit, target, now, out double brake);
                    if (!hohmann.Ok)
                    {
                        Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrSolver", OffsetMath.Why(hohmann)), true);
                        return;
                    }
                    dV = hohmann.DeltaV;
                    ut = hohmann.UT;

                    // MechJeb's transfer far dearer than the model (test 17: 722 m/s between almost equal orbits): refuse it.
                    double mu = orbit.referenceBody.gravParameter;
                    double expected = FirstBurn(mu, orbit.semiMajorAxis, target.semiMajorAxis)
                                      + 2 * Math.Sqrt(mu / orbit.semiMajorAxis) * Math.Sin(0.5 * orbit.RelativeInclination(target) * Math.PI / 180);
                    if (dV.magnitude > 1.5 * expected + 20)
                    {
                        Log.Warning($"rendezvous autopilot: transfer refused: MechJeb's Hohmann burn {dV.magnitude:F0} m/s, expected about {expected:F0} m/s");
                        Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrHohmannCostly", dV.magnitude.ToString("F0"), expected.ToString("F0")), true);
                        return;
                    }

                    // Before the transfer, not after it (test 16): can one burn stop the vessel at the target?
                    double accel = MaxAcceleration();
                    if (accel > 0)
                    {
                        double seconds = BrakeSeconds(brake, accel);
                        if (seconds > Settings.RzBrakeMaxOrbitShare * target.period)
                        {
                            Log.Warning($"rendezvous autopilot: transfer refused: braking {brake:F0} m/s would last {seconds:F0} s " +
                                        $"({seconds / target.period:P0} of the target's orbit, at most {Settings.RzBrakeMaxOrbitShare:P0})");
                            Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrBrakeTooLong", brake.ToString("F0"), seconds.ToString("F0")), true);
                            return;
                        }
                    }

                    // The model of the braking burn itself, as BeginMatching judges it: refused there, the vessel was left on the transfer orbit.
                    if (!(_rcsMaxDv > 0 && brake <= _rcsMaxDv) && EngineModel(out Engines engines))
                    {
                        Orbit transfer = orbit.PerturbedOrbit(ut, dV);
                        double arrival = transfer.NextClosestApproachTime(target, ut);
                        engines.Level = 0;
                        double mass = Vessel.totalMass * Math.Exp(-dV.magnitude * engines.Flow / engines.Thrust);
                        BurnPlan plan = PlanBrake(transfer, target, ut + 1, arrival, mass, engines, Settings.RzBurnThrottle, out _, out _);
                        if (Misses(plan))
                        {
                            Log.Warning($"rendezvous autopilot: transfer refused: by the model the braking would {(plan.Stopped ? "end" : "still go on")} after {plan.Seconds:F0} s, " +
                                        $"{plan.Along:F0} m short / {plan.Lateral:F0} m aside of the target");
                            Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrBrakeTooLong", brake.ToString("F0"), plan.Seconds.ToString("F0")), true);
                            return;
                        }
                    }
                }
            }
            catch (Exception e)
            {
                Log.Warning($"rendezvous autopilot: planning failed: {e}");
                Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrSolver", OffsetMath.Why(new OffsetMath.Result { Key = OffsetMath.NoTransfer })), true);
                return;
            }

            _attempts = step == _lastPlanned ? _attempts + 1 : 1;
            _lastPlanned = step;
            if (_attempts > Settings.RzMaxAttempts)
            {
                Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrRepeat", StepName(step), Settings.RzMaxAttempts), true);
                return;
            }

            Execute(step, orbit, dV, ut);
        }

        /// <summary>
        /// The safe Hohmann transfer and the braking speed at its arrival. MechJeb's solver (TwoImpulseTransfer) is a
        /// local optimizer started from the given time: between close orbits the window may be a day away, and from
        /// "now" it settles on a dear fast transfer (test 19, 2026-10-17: 78 m/s instead of ~21 from a waiting orbit
        /// 55 km above the target, window ~31 h off). So it is also started shortly before the window of the round-orbit
        /// model, and the transfer with less dV plus braking is taken.
        /// </summary>
        private OffsetMath.Result PlanTransfer(Orbit orbit, Orbit target, double now, out double brake)
        {
            double mu = orbit.referenceBody.gravParameter;
            var starts = new List<double> { now + BurnLead };
            Vector3d position = orbit.getRelativePositionAtUT(now);
            Vector3d normal = Vector3d.Cross(position, orbit.getOrbitalVelocityAtUT(now)).normalized;
            double wait = WaitAndTransfer(mu, target, now, position, normal, orbit.semiMajorAxis, out _);
            if (!double.IsNaN(wait) && wait - 0.25 * orbit.period > BurnLead)
                starts.Add(now + wait - 0.25 * orbit.period);

            OffsetMath.Result best = new OffsetMath.Result { Error = "no transfer found", Key = OffsetMath.NoTransfer };
            brake = double.NaN;
            foreach (double start in starts)
            {
                OffsetMath.Result r;
                try
                {
                    r = OffsetMath.HohmannWithOffset(orbit, target, start, _distance);
                }
                catch (Exception e)
                {
                    r = new OffsetMath.Result { Error = e.Message, Key = OffsetMath.NoTransfer };
                }
                if (!r.Ok)
                {
                    Log.Info($"rendezvous autopilot: transfer searched from {start - now:F0} s: failed ({r.Error})");
                    if (!best.Ok)
                    {
                        best.Error = r.Error;
                        best.Key = r.Key;
                    }
                    continue;
                }
                Orbit transfer = orbit.PerturbedOrbit(r.UT, r.DeltaV);
                double arrival = transfer.NextClosestApproachTime(target, r.UT);
                double speed = (transfer.WorldOrbitalVelocityAtUT(arrival) - target.WorldOrbitalVelocityAtUT(arrival)).magnitude;
                Log.Info($"rendezvous autopilot: transfer searched from {start - now:F0} s: dV {r.DeltaV.magnitude:F1} m/s in {r.UT - now:F0} s, " +
                         $"braking {speed:F1} m/s");
                if (!best.Ok || r.DeltaV.magnitude + speed < best.DeltaV.magnitude + brake)
                {
                    best = r;
                    brake = speed;
                }
            }
            return best;
        }

        /// <summary>Circularize at the apsis nearest the aimed radius (the chosen apsis, or the waiting orbit).</summary>
        private double CircularizeUT(Orbit orbit, double now)
        {
            if (Math.Abs(orbit.PeR - _aimRadius) < Math.Abs(orbit.ApR - _aimRadius))
                return orbit.NextPeriapsisTime(now);
            return orbit.NextApoapsisTime(now);
        }

        /// <summary>From a round orbit: raise the apoapsis to the radius, or lower the periapsis to it.</summary>
        private static Vector3d ChangeRadius(Orbit orbit, double ut, double radius) =>
            radius > orbit.semiMajorAxis
                ? OrbitalManeuverCalculator.DeltaVToChangeApoapsis(orbit, ut, radius)
                : OrbitalManeuverCalculator.DeltaVToChangePeriapsis(orbit, ut, radius);

        /// <summary>A burn "now" that leaves MechJeb time to turn and to start half the burn early.</summary>
        private double LeadTime(double now, Func<double, Vector3d> dvAt)
        {
            double ut = now + BurnLead;
            double accel = MaxAcceleration();
            if (accel > 0)
                ut += 0.5 * dvAt(ut).magnitude / accel;
            return ut;
        }

        private double MaxAcceleration()
        {
            VesselState state = Core.VesselState;
            return state.mass > 0 ? state.thrustAvailable / state.mass : 0;
        }

        /// <summary>The round orbit reached is less than half as far from the target's as the waiting orbit meant to be, or on its other side.</summary>
        private static bool WaitingOrbitMissed(double radius, double waitingRadius, double targetRadius)
        {
            double planned = waitingRadius - targetRadius;
            return Math.Abs(planned) > 1 && (radius - targetRadius) / planned < 0.5;
        }

        /// <summary>
        /// The apsis on the target's side is less than half as far from the target's orbit as the waiting orbit
        /// meant to be (or beyond it), though the orbit counts as round and its mean radius may be right.
        /// </summary>
        private static bool NearApsisTooClose(Orbit orbit, double waitingRadius, double targetRadius)
        {
            double planned = waitingRadius - targetRadius;
            double near = planned > 0 ? orbit.PeR : orbit.ApR;
            return Math.Abs(planned) > 1 && (near - targetRadius) / planned < 0.5;
        }

        private static bool NeedsPhasing(double radius, double targetRadius) =>
            Math.Abs(radius / targetRadius - 1) < Settings.RzPhasingMinDifference;

        /// <summary>Waiting orbit above the target; below it only when above would leave the sphere of influence.</summary>
        private static double PhasingRadius(Orbit target)
        {
            CelestialBody body = target.referenceBody;
            double above = target.semiMajorAxis * Settings.RzPhasingRatio;
            if (above < 0.9 * body.sphereOfInfluence)
                return above;
            double below = target.semiMajorAxis / Settings.RzPhasingRatio;
            return below >= LowestRadius(body) ? below : 0;
        }

        /// <summary>
        /// Chooses the waiting orbit (sets _phasingRadius). True: go to it; false: the direct transfer from the
        /// current orbit was chosen (_phasingRadius is then our own radius, so no waiting orbit is picked again).
        /// No usable candidate at all: true with _phasingRadius 0.
        /// </summary>
        private bool PickWaitingOrbit(Orbit orbit, Orbit target, double now)
        {
            PhasingChoice choice = ChoosePhasing(orbit, target, now, MaxAcceleration());
            if (!choice.Chosen.Valid)
            {
                _phasingRadius = 0;
                _noPhasing = NoPhasingText(choice);
                return true;
            }
            Log.Info($"rendezvous autopilot: waiting orbit: {PhasingText(choice.Chosen, orbit)} chosen; " +
                     $"standard {PhasingText(choice.Baseline, orbit)}, time limit {choice.Budget / 3600:F1} h, " +
                     $"cheapest within it out of {choice.Candidates} candidates");
            if (choice.Chosen.Direct)
            {
                _phasingRadius = orbit.semiMajorAxis;
                return false;
            }
            _phasingRadius = choice.Chosen.Radius;
            return true;
        }

        /// <summary>A way to the transfer window: via a round waiting orbit, or the direct transfer from our orbit.</summary>
        public struct PhasingPlan
        {
            public bool Valid;
            /// <summary>No waiting orbit: wait on our own orbit for the transfer window.</summary>
            public bool Direct;
            public double Radius;
            /// <summary>Raise/lower, circularize, transfer and match velocities: all impulsive.</summary>
            public double DeltaV;
            /// <summary>From now to the arrival at the target.</summary>
            public double Seconds;
            /// <summary>Not valid because this burn, m/s, is under MinBurn; 0 otherwise.</summary>
            public double TooSmall;
        }

        public struct PhasingChoice
        {
            public PhasingPlan Chosen;
            /// <summary>The waiting orbit PhasingRatio away from the target (the old fixed choice).</summary>
            public PhasingPlan Baseline;
            public double Budget;
            public int Candidates;
            /// <summary>Every candidate was dropped for a burn under MinBurn: the largest of them, m/s; 0 otherwise.</summary>
            public double TooSmall;
        }

        /// <summary>Why there is no waiting orbit (localized).</summary>
        private static string NoPhasingText(PhasingChoice choice) => choice.TooSmall > 0
            ? Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrTooSmall", choice.TooSmall.ToString("F1"))
            : Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrNoPhasing");

        /// <summary>
        /// History (test 11, 2026-10-13): the waiting orbit was always 1.25 x the target's radius; with a bad phase
        /// that cost 527 m/s for one revolution of waiting. A waiting orbit closer to the target is much cheaper
        /// but the target drifts past more slowly, so the wait is longer. Now candidates from PhasingStep to
        /// PhasingRatio away from the target, above and below, plus the direct transfer, are each timed from the
        /// actual phase of the target; the cheapest one that takes at most SlowFactor x as long as the
        /// PhasingRatio orbit is taken.
        /// </summary>
        public static PhasingChoice ChoosePhasing(Orbit orbit, Orbit target, double now, double accel)
        {
            CelestialBody body = orbit.referenceBody;
            double burnUT = now + BurnLead;
            double targetRadius = target.semiMajorAxis;
            var choice = new PhasingChoice();

            double standard = PhasingRadius(target);
            choice.Baseline = standard > 0 ? PlanPhasing(orbit, target, now, burnUT, standard, false, accel) : default;

            var plans = new List<PhasingPlan> { PlanPhasing(orbit, target, now, now, orbit.semiMajorAxis, true, accel) };
            if (choice.Baseline.Valid)
                plans.Add(choice.Baseline);
            double step = Math.Max(0.001, Settings.RzPhasingStep);
            for (double share = step; share < Settings.RzPhasingRatio - 1 + 0.5 * step; share += step)
            {
                double above = targetRadius * (1 + share);
                if (above < 0.9 * body.sphereOfInfluence)
                    plans.Add(PlanPhasing(orbit, target, now, burnUT, above, false, accel));
                double below = targetRadius / (1 + share);
                if (below >= LowestRadius(body))
                    plans.Add(PlanPhasing(orbit, target, now, burnUT, below, false, accel));
            }

            double fastest = double.MaxValue;
            foreach (PhasingPlan p in plans)
                if (p.Valid)
                {
                    choice.Candidates++;
                    fastest = Math.Min(fastest, p.Seconds);
                }
            choice.Budget = Settings.RzSlowFactor * (choice.Baseline.Valid ? choice.Baseline.Seconds : fastest);
            foreach (PhasingPlan p in plans)
                if (p.Valid && p.Seconds <= choice.Budget && (!choice.Chosen.Valid || p.DeltaV < choice.Chosen.DeltaV))
                    choice.Chosen = p;
            if (!choice.Chosen.Valid && plans.TrueForAll(p => p.TooSmall > 0))
                foreach (PhasingPlan p in plans)
                    choice.TooSmall = Math.Max(choice.TooSmall, p.TooSmall);
            return choice;
        }

        /// <summary>
        /// Coplanar circular-orbit model: Hohmann to the waiting radius (burn at burnUT), wait there until the
        /// target is where a Hohmann transfer from that radius meets it, the transfer. Direct: the same from our
        /// own orbit without the first transfer. Invalid when a burn would be too small to execute reliably or
        /// the target never drifts relative to us.
        /// </summary>
        private static PhasingPlan PlanPhasing(Orbit orbit, Orbit target, double now, double burnUT, double radius, bool direct, double accel)
        {
            double mu = orbit.referenceBody.gravParameter;
            double ours = orbit.semiMajorAxis;
            double targetRadius = target.semiMajorAxis;
            var plan = new PhasingPlan { Direct = direct, Radius = radius };

            double smallest = FirstBurn(mu, ours, direct ? targetRadius : radius);
            if (!direct)
                smallest = Math.Min(smallest, FirstBurn(mu, radius, targetRadius));
            if (smallest < MinBurn(mu, targetRadius))
            {
                plan.TooSmall = Math.Max(0.01, smallest);
                return plan;
            }
            if (BrakeTooLong(mu, direct ? ours : radius, target, accel))
                return plan;
            // Circularizing at the waiting orbit: the second burn of the Hohmann transfer from our orbit to it.
            if (!direct && TooCloseForCircularization(mu, radius, targetRadius,
                    Math.Abs(Math.Sqrt(mu / radius) * (1 - Math.Sqrt(2 * ours / (ours + radius)))), accel))
                return plan;

            // How far the target is ahead of us along our direction of motion at burnUT, 0..2 pi.
            Vector3d position = orbit.getRelativePositionAtUT(burnUT);
            Vector3d normal = Vector3d.Cross(position, orbit.getOrbitalVelocityAtUT(burnUT)).normalized;
            Vector3d targetPosition = target.getRelativePositionAtUT(burnUT);
            double ahead = Math.Atan2(Vector3d.Dot(normal, Vector3d.Cross(position, targetPosition)), Vector3d.Dot(position, targetPosition));

            double targetRate = 2 * Math.PI / target.period;
            double seconds = burnUT - now;
            double dv = 0;
            if (!direct)
            {
                double first = HalfTransfer(mu, ours, radius);
                seconds += first;
                ahead += targetRate * first - Math.PI;
                dv += Hohmann(mu, ours, radius);
            }

            double wait = WaitForWindow(mu, target, radius, ahead, out double transfer);
            if (double.IsNaN(wait))
                return plan;

            plan.Valid = true;
            plan.DeltaV = dv + Hohmann(mu, radius, targetRadius);
            plan.Seconds = seconds + wait + transfer;
            return plan;
        }

        /// <summary>
        /// On a round orbit of <paramref name="radius"/> in the target's plane with the target <paramref name="ahead"/>
        /// radians ahead: the wait until a Hohmann transfer meets the target, and that transfer's time. NaN when the
        /// target does not drift relative to us.
        /// </summary>
        private static double WaitForWindow(double mu, Orbit target, double radius, double ahead, out double transfer)
        {
            double targetRate = 2 * Math.PI / target.period;
            double waitRate = Math.Sqrt(mu / (radius * radius * radius));
            transfer = HalfTransfer(mu, radius, target.semiMajorAxis);
            double needed = Math.PI - targetRate * transfer;
            double drift = targetRate - waitRate;
            if (Math.Abs(drift) < 1e-12)
                return double.NaN;
            return drift > 0 ? Mod2Pi(needed - ahead) / drift : Mod2Pi(ahead - needed) / -drift;
        }

        /// <summary>WaitForWindow from our position at ut, moving as for <paramref name="normal"/>.</summary>
        private static double WaitAndTransfer(double mu, Orbit target, double ut, Vector3d position, Vector3d normal, double radius, out double transfer)
        {
            Vector3d targetPosition = target.getRelativePositionAtUT(ut);
            double ahead = Math.Atan2(Vector3d.Dot(normal, Vector3d.Cross(position, targetPosition)), Vector3d.Dot(position, targetPosition));
            return WaitForWindow(mu, target, radius, ahead, out transfer);
        }

        /// <summary>
        /// Braking on arrival of a Hohmann transfer from radius r1 would last more than Settings.RzBrakeMaxOrbitShare of
        /// the target's period at BurnThrottle: one burn then curves far off the approach line. Unknown thrust: false.
        /// </summary>
        private static bool BrakeTooLong(double mu, double r1, Orbit target, double accel)
        {
            if (!(accel > 0))
                return false;
            double r2 = target.semiMajorAxis;
            double arrival = Math.Abs(Math.Sqrt(mu / r2) * (1 - Math.Sqrt(2 * r1 / (r1 + r2))));
            return BrakeSeconds(arrival, accel) > Settings.RzBrakeMaxOrbitShare * target.period;
        }

        private static double BrakeSeconds(double dv, double accel) => dv / (Settings.RzBurnThrottle * accel);

        /// <summary>
        /// A long circularization at the waiting orbit misses it (tests 17-18: 1336 m/s at 1.8 m/s², 12 min, ended at
        /// 598 x 658 km instead of 627 km round). A simulation of MechJeb's node executor (start half the burn early,
        /// thrust along the remaining burn vector) reproduced it (604 x 652 km) and gave miss ≈ 0.0085 r (n T)³, n the
        /// waiting orbit's mean motion, T the burn time at full thrust. Test 25 (2026-10-17: 1316 m/s at about
        /// 3.8 m/s², n T = 0.53, ended at 605.5 x 627.7 km instead of 616 km round) missed by 11 km where that gave
        /// 2.8 km; miss ≈ 0.0115 r (n T)^1.34 fits both flights. A waiting orbit is refused unless its distance from
        /// the target's orbit is at least Settings.RzWaitingMissMargin such misses (2 would only just keep the
        /// vessel out of WaitingOrbitMissed). Unknown thrust: never refused.
        /// </summary>
        private static bool TooCloseForCircularization(double mu, double radius, double targetRadius, double circularizeDv, double accel)
        {
            if (!(accel > 0))
                return false;
            double turned = Math.Sqrt(mu / (radius * radius * radius)) * circularizeDv / accel;
            double miss = CircularizeMissShare * radius * Math.Pow(turned, CircularizeMissPower);
            return Math.Abs(radius - targetRadius) < Settings.RzWaitingMissMargin * miss;
        }

        private const double CircularizeMissShare = 0.0115;
        private const double CircularizeMissPower = 1.34;

        /// <summary>Below this relative inclination (degrees) the nodes are ill-defined and not offered as burn points.</summary>
        private const double MinNodeAngle = 0.05;

        /// <summary>Smallest first burn of a planned transfer: smaller ones are hard to execute and to tell from a cancelled node, m/s.</summary>
        private const double MinPlanBurn = 2.0;

        /// <summary>MinPlanBurn, and at a small moon less: at Gilly the speed of an orbit is 36 m/s, and a transfer between two of them takes one or two.</summary>
        private static double MinBurn(double mu, double radius) => Math.Max(0.3, Math.Min(MinPlanBurn, 0.03 * Math.Sqrt(mu / radius)));

        private static double FirstBurn(double mu, double r1, double r2) =>
            Math.Abs(Math.Sqrt(mu / r1) * (Math.Sqrt(2 * r2 / (r1 + r2)) - 1));

        private static double HalfTransfer(double mu, double r1, double r2) => 0.5 * Period(mu, 0.5 * (r1 + r2));

        private static double Mod2Pi(double angle)
        {
            double twoPi = 2 * Math.PI;
            angle %= twoPi;
            return angle < 0 ? angle + twoPi : angle;
        }

        private static string PhasingText(PhasingPlan p, Orbit orbit) =>
            !p.Valid ? "(none)"
            : $"{(p.Direct ? "direct transfer" : $"{(p.Radius - orbit.referenceBody.Radius) / 1000:F0} km")}: dV {p.DeltaV:F0} m/s, {p.Seconds / 3600:F1} h";

        /// <summary>Lowest radius for a circular orbit of ours: above the atmosphere (or sea level) plus a margin for terrain.</summary>
        private static double LowestRadius(CelestialBody body) =>
            body.Radius + (body.atmosphere ? body.atmosphereDepth : 0) + Settings.RzTerrainMargin;

        /// <summary>
        /// What keeps the vessel from a burn at <paramref name="ut"/> on this orbit (localized), or null: a moon on the way, the border of the sphere of influence, a periapsis in
        /// the atmosphere or under the ground. Nothing asked before 0.2.3: from 40 x 89 000 km the cheapest route was a burn at the apoapsis, after the pass at 40 km.
        /// </summary>
        private static string PathBlocked(Orbit orbit, double now, double ut)
        {
            CelestialBody body = orbit.referenceBody;
            if (orbit.EndUT > now && orbit.EndUT < ut)
            {
                if (orbit.patchEndTransition == Orbit.PatchTransitionType.ENCOUNTER && orbit.nextPatch?.referenceBody != null)
                    return Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrMeets", orbit.nextPatch.referenceBody.displayName.LocalizeRemoveGender());
                if (orbit.patchEndTransition == Orbit.PatchTransitionType.ESCAPE)
                    return Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrLeaves");
            }

            if (orbit.PeR >= LowestRadius(body))
                return null;
            double periapsis = orbit.NextPeriapsisTime(now);
            if (periapsis > ut + 1)   // a burn at the periapsis itself is made there
                return null;
            double low = body.atmosphere ? body.atmosphereDepth : GroundUnder(orbit, now, periapsis) + GroundMargin;
            return orbit.PeR < body.Radius + low
                ? Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrLowPe", ((orbit.PeR - body.Radius) / 1000).ToString("F0"), Math.Ceiling(low / 1000).ToString("F0"))
                : null;
        }

        /// <summary>A pass over the ground lower than this is a crash, m.</summary>
        private const double GroundMargin = 500;

        /// <summary>The height of the ground the vessel will be over at <paramref name="ut"/>.</summary>
        private static double GroundUnder(Orbit orbit, double now, double ut)
        {
            CelestialBody body = orbit.referenceBody;
            Vector3d there = orbit.getPositionAtUT(ut);
            double turned = body.rotates && Math.Abs(body.rotationPeriod) > 1 ? 360 * (ut - now) / body.rotationPeriod : 0;
            return Math.Max(0, body.TerrainAltitude(body.GetLatitude(there), body.GetLongitude(there) - turned));
        }

        private void Execute(Step step, Orbit orbit, Vector3d dV, double ut)
        {
            string blocked = PathBlocked(orbit, Planetarium.GetUniversalTime(), ut);
            if (blocked != null)
            {
                Log.Info($"rendezvous autopilot: {step} in {ut - Planetarium.GetUniversalTime():F0} s is barred ({blocked}); ours {OrbitText(orbit)}");
                Stop(blocked, true);
                return;
            }
            bool byRcs = SmallBurnByRcs(dV, out double rcsSeconds);
            if (!byRcs && !BurnWatch.AnyEngineOn(Vessel))
            {
                Stop(Localizer.Format("#LOC_MJTweaks_AP_ErrNoEngine"), true);
                return;
            }
            _burn.Reset();
            Vessel.RemoveAllManeuverNodes();
            Vessel.PlaceManeuverNode(orbit, dV, ut);
            _orbitBefore = new Orbit(orbit.inclination, orbit.eccentricity, orbit.semiMajorAxis, orbit.LAN,
                orbit.argumentOfPeriapsis, orbit.meanAnomalyAtEpoch, orbit.epoch, orbit.referenceBody);
            _plannedDv = dV.magnitude;
            Current = step;
            if (byRcs)
            {
                BeginRcsBurn(orbit, dV, ut, rcsSeconds);
                Status = Localizer.Format("#LOC_MJTweaks_RZ_AP_ByRcs", StepName(step));
                NextEventUT = _correctionStartUT;
            }
            else
            {
                Core.Node.ExecuteOneNode(this);
                _executing = true;
                Status = StepName(step);
                NextEventUT = ut;
            }
            Log.Info($"rendezvous autopilot: {step}{(_attempts > 1 ? $" (attempt {_attempts})" : "")}: dV {dV.magnitude:F1} m/s " +
                     $"in {ut - Planetarium.GetUniversalTime():F0} s{(byRcs ? $", by RCS for about {rcsSeconds:F0} s" : "")}; ours {OrbitText(orbit)}" +
                     (step == Step.Phasing || step == Step.RouteBurn ? $", waiting orbit at {(_phasingRadius - orbit.referenceBody.Radius) / 1000:F1} km" : ""));
        }

        // ---------------------------------------------------------------- small maneuvers on RCS

        /// <summary>
        /// The burn goes on RCS: the window's checkbox is on, dV is within its limit, RCS gives it (with the vessel
        /// as it is turned now) within Settings.RzRcsMaxSeconds, and it takes at most Settings.RzRcsPropellantShare
        /// of the RCS propellant. Measures _rcs.
        /// </summary>
        private bool SmallBurnByRcs(Vector3d dV, out double seconds)
        {
            seconds = 0;
            double dv = dV.magnitude;
            if (!(_rcsMaxDv > 0) || dv > _rcsMaxDv)
                return false;
            _rcs = RcsCapability.Measure(Vessel);
            if (!_rcs.Any)
            {
                Log.Info($"rendezvous autopilot: {dv:F2} m/s is small, but there is no usable RCS: main engine");
                return false;
            }
            seconds = RcsBurnTime(dV);
            if (seconds > Settings.RzRcsMaxSeconds)
            {
                Log.Info($"rendezvous autopilot: {dv:F2} m/s would take RCS {seconds:F0} s (at most {Settings.RzRcsMaxSeconds:F0}): main engine");
                return false;
            }
            return RcsPropellantEnough(dv);
        }

        /// <summary>What RCS may still burn, t: at the start Settings.RzRcsPropellantShare of what is on board, the rest is for the docking. Counted from what is left before each
        /// burn, four equal ones took 80 %. Counted by RCS's own burns: the main engine may burn the same propellant.</summary>
        private double _rcsAllowed;

        /// <summary>The RCS propellant for dv is within what RCS may still burn; then it is written off: the burn follows.</summary>
        private bool RcsPropellantEnough(double dv)
        {
            double need = RcsDrive.PropellantFor(Vessel, dv);
            double have = RcsDrive.PropellantMass(Vessel);
            if (need <= _rcsAllowed && need <= Settings.RzRcsPropellantShare * have)
            {
                _rcsAllowed -= need;
                return true;
            }
            Log.Info($"rendezvous autopilot: {dv:F2} m/s on RCS needs {need * 1000:F0} kg of its propellant, {have * 1000:F0} kg on board " +
                     $"(RCS may burn {_rcsAllowed * 1000:F0} kg more, the rest is for the docking): not on RCS");
            return false;
        }

        /// <summary>
        /// Like the mid-course correction: RCS steers the velocity onto the orbit the impulsive burn would give,
        /// from half the RCS burn time before the node. The node stays on the map for the player.
        /// </summary>
        private void BeginRcsBurn(Orbit orbit, Vector3d dV, double ut, double seconds)
        {
            double now = Planetarium.GetUniversalTime();
            _desiredOrbit = orbit.PerturbedOrbit(ut, dV);
            _correctionStartUT = Math.Max(now, ut - 0.5 * seconds);
            _correctionDeadline = _correctionStartUT + 3 * seconds + 60;
            _convergedSince = double.NaN;
            _nextRcsLogUT = 0;
            _rcsBurn = true;
        }

        private void RcsBurn(double now)
        {
            if (!SteerOntoDesiredOrbit(now, Current.ToString()))
                return;

            ReleaseControls();
            _rcsBurn = false;
            Vessel.RemoveAllManeuverNodes();
            double change = (Vessel.orbit.WorldOrbitalVelocityAtUT(now) - _orbitBefore.WorldOrbitalVelocityAtUT(now)).magnitude;
            Log.Info($"rendezvous autopilot: {Current} done by RCS (velocity changed by {change:F2} of {_plannedDv:F2} m/s): " +
                     $"ours {OrbitText(Vessel.orbit)}, relative inclination {Vessel.orbit.RelativeInclination(_target.GetOrbit()):F2}°");
            // An RCS burn cut short (propellant, time limit) is planned again from the orbit reached, then
            // SmallBurnByRcs decides anew (without the propellant: the main engine).
            _settleUntil = now + SettleSeconds;
            AfterBurn();
        }

        // ---------------------------------------------------------------- transfer and correction

        private void BeginTransfer()
        {
            Orbit orbit = Vessel.orbit;
            Orbit target = _target.GetOrbit();
            double now = Planetarium.GetUniversalTime();
            double arrival = orbit.NextClosestApproachTime(target, now);
            double miss = orbit.Separation(target, arrival);
            Log.Info($"rendezvous autopilot: on the transfer, closest approach {miss:F0} m in {arrival - now:F0} s");

            _rcs = RcsCapability.Measure(Vessel);
            if (!_rcs.Any || RcsDrive.PropellantAmount(Vessel) < 0.01)
            {
                Log.Info("rendezvous autopilot: no usable RCS, mid-course correction skipped");
                BeginMatching();
                return;
            }
            if (arrival - now < Settings.RzCorrectionMinFlight)
            {
                Log.Info($"rendezvous autopilot: flight shorter than {Settings.RzCorrectionMinFlight:F0} s, mid-course correction skipped");
                BeginMatching();
                return;
            }

            _correctionCheckUT = now + 0.5 * (arrival - now);
            Current = Step.WaitCorrection;
            Status = StepName(Step.WaitCorrection);
            NextEventUT = _correctionCheckUT;
        }

        /// <summary>Halfway to the target: compute the correction (from the orbit actually flown) and when to fire RCS.</summary>
        private void WaitForCorrection(double now)
        {
            if (now < _correctionCheckUT - 1)
            {
                WarpTo(_correctionCheckUT);
                return;
            }
            if (!AtPhysicsSpeed())
                return;

            Orbit orbit = Vessel.orbit;
            OffsetMath.Result r;
            try
            {
                r = OffsetMath.CourseCorrectionWithOffset(orbit, _target.GetOrbit(), now, _distance);
            }
            catch (Exception e)
            {
                r = new OffsetMath.Result { Error = e.Message, Key = OffsetMath.NoTransfer };
            }

            if (!r.Ok)
            {
                Log.Warning($"rendezvous autopilot: no mid-course correction found ({r.Error}), going on");
                BeginMatching();
                return;
            }
            if (r.DeltaV.magnitude < Settings.RzCorrectionMinDv)
            {
                Log.Info($"rendezvous autopilot: mid-course correction {r.DeltaV.magnitude:F3} m/s, not needed (miss {r.Miss:F0} m)");
                BeginMatching();
                return;
            }

            _rcs = RcsCapability.Measure(Vessel);
            // two RV-105 blocks do not push outwards: that part of the correction stays undone, and the rest is made
            Vector3d possible = Possible(r.DeltaV);
            if (possible.magnitude < Settings.RzCorrectionMinDv)
            {
                Log.Info($"rendezvous autopilot: mid-course correction {r.DeltaV.magnitude:F2} m/s skipped: RCS does not push that way");
                BeginMatching();
                return;
            }
            double burnTime = RcsBurnTime(possible);
            _desiredOrbit = orbit.PerturbedOrbit(r.UT, r.DeltaV);
            _correctionStartUT = Math.Max(now, r.UT - 0.5 * burnTime);
            // It never lasts into the braking: that needs its turn.
            Orbit target = _target.GetOrbit();
            double arrival = orbit.NextClosestApproachTime(target, now);
            double speed = (orbit.WorldOrbitalVelocityAtUT(arrival) - target.WorldOrbitalVelocityAtUT(arrival)).magnitude;
            double latest = arrival - (_rcsMaxDv > 0 && speed <= _rcsMaxDv
                ? Settings.RzRcsMaxSeconds
                : BrakeSeconds(speed, MaxAcceleration()) + Settings.RzBrakeTurnLead);
            if (latest < _correctionStartUT + burnTime)
            {
                Log.Info($"rendezvous autopilot: mid-course correction {r.DeltaV.magnitude:F2} m/s skipped: it takes RCS {burnTime:F0} s, the braking begins sooner");
                BeginMatching();
                return;
            }
            if (!RcsPropellantEnough(possible.magnitude))
            {
                BeginMatching();
                return;
            }
            _correctionDeadline = Math.Min(latest, _correctionStartUT + 3 * burnTime + 60);
            _convergedSince = double.NaN;
            _nextRcsLogUT = 0;
            Current = Step.RcsCorrection;
            Status = StepName(Step.RcsCorrection);
            NextEventUT = _correctionStartUT;
            Log.Info($"rendezvous autopilot: mid-course correction {r.DeltaV.magnitude:F2} m/s by RCS, about {burnTime:F0} s, " +
                     $"starts in {_correctionStartUT - now:F0} s, planned miss {r.Miss:F0} m");
        }

        /// <summary>
        /// Time for RCS to give dV: every reference axis works in parallel, the slowest one decides;
        /// plus a few time constants for the proportional tail.
        /// </summary>
        private double RcsBurnTime(Vector3d dV)
        {
            Vector3 local = Quaternion.Inverse(Vessel.ReferenceTransform.rotation) * (Vector3)dV;
            double longest = 0;
            for (int axis = 0; axis < 3; axis++)
            {
                double available = local[axis] > 0 ? _rcs.Positive[axis] : _rcs.Negative[axis];
                if (Math.Abs(local[axis]) < 1e-4)
                    continue;
                longest = Math.Max(longest, available > 0 ? Math.Abs(local[axis]) / available : 600);
            }
            return longest + 3 * Settings.DockingRcsTimeConstant;
        }

        /// <summary>The part of a velocity change (world frame) RCS can give as the vessel is turned now: the axes it does not push along are left out.</summary>
        private Vector3d Possible(Vector3d dV)
        {
            Quaternion rotation = Vessel.ReferenceTransform.rotation;
            Vector3 local = Quaternion.Inverse(rotation) * (Vector3)dV;
            float strongest = 0;
            for (int axis = 0; axis < 3; axis++)
                strongest = Math.Max(strongest, Math.Max(_rcs.Positive[axis], _rcs.Negative[axis]));
            for (int axis = 0; axis < 3; axis++)
                if ((local[axis] > 0 ? _rcs.Positive[axis] : _rcs.Negative[axis]) <= 0.01f * strongest)
                    local[axis] = 0;
            return rotation * local;
        }

        private void RcsCorrect(double now)
        {
            if (SteerOntoDesiredOrbit(now, "correction"))
                EndCorrection(now);
        }

        /// <summary>
        /// RCS steers the vessel's velocity onto _desiredOrbit (the corrected orbit, or the orbit after a small
        /// burn) from _correctionStartUT. The error is measured against that orbit at the same moment, so gravity
        /// is the same on both sides and the burn may start early. True when finished: the error stayed within
        /// CorrectionTolerance for a second, the propellant ran out or _correctionDeadline passed.
        /// </summary>
        private bool SteerOntoDesiredOrbit(double now, string what)
        {
            if (now < _correctionStartUT - 1)
            {
                if (_correctionStartUT - now > 3)
                    WarpTo(_correctionStartUT - 1);
                else if (TimeWarp.CurrentRateIndex > 0)
                    Core.Warp.MinimumWarp(true);
                return false;
            }
            if (!AtPhysicsSpeed())
                return false;

            if (RcsDrive.PropellantAmount(Vessel) < 0.01)
            {
                Log.Warning($"rendezvous autopilot: RCS propellant ran out during the {what}, going on");
                return true;
            }

            Vector3d error = Vessel.orbit.WorldOrbitalVelocityAtUT(now) - _desiredOrbit.WorldOrbitalVelocityAtUT(now);
            double whole = error.magnitude;
            error = -Possible(-error);
            double size = error.magnitude;
            if (size <= Settings.RzCorrectionTolerance)
            {
                SetRcs(null);
                if (double.IsNaN(_convergedSince))
                    _convergedSince = now;
                else if (now - _convergedSince >= 1.0)
                    return true;
            }
            else
            {
                _convergedSince = double.NaN;
                SetRcs(RcsDrive.Command(Vessel.ReferenceTransform, error, _rcs, Settings.DockingDeadband));
            }

            if (now >= _nextRcsLogUT)
            {
                _nextRcsLogUT = now + 5;
                Log.Info($"rendezvous autopilot: {what} on RCS, velocity error {size:F3} m/s (with the axes it does not push along {whole:F3}), RCS {(_rcsCommand.HasValue ? "on" : "off")}");
            }

            if (now > _correctionDeadline)
            {
                Log.Warning($"rendezvous autopilot: {what} time limit, {size:F3} m/s left, going on");
                return true;
            }
            return false;
        }

        private void EndCorrection(double now)
        {
            ReleaseControls();
            Orbit orbit = Vessel.orbit;
            Orbit target = _target.GetOrbit();
            double arrival = orbit.NextClosestApproachTime(target, now);
            Log.Info($"rendezvous autopilot: correction done, closest approach {orbit.Separation(target, arrival):F0} m in {arrival - now:F0} s");
            BeginMatching();
        }

        // ---------------------------------------------------------------- final braking

        /// <summary>
        /// The final braking is one steady burn, tail-first against the relative velocity, planned by
        /// simulating the whole finite burn (thrust, mass flow, gravity, the target moving on its orbit).
        /// History (2026-10-12): a MechJeb "match velocities" node is burned around the node time as if the
        /// approach were straight; at ~2 m/s² against 550 m/s the burn lasts 4.5 min over ~23° of orbit, the
        /// relative path curves, and the vessel passed the target at 92 m still doing 55 m/s and stopped 1 km
        /// behind it. Closed-loop guidance stopped it right (test 5) but turned and shook the vessel all the
        /// time. Now the start is found so that the simulated burn ends the offset distance from the target on
        /// the near side; during the burn the simulation is rerun from the actual state every few seconds and
        /// only the throttle is trimmed, the vessel stays retrograde. The last metre per second goes with RCS.
        /// </summary>
        private void BeginMatching()
        {
            double now = Planetarium.GetUniversalTime();
            Orbit orbit = Vessel.orbit;
            Orbit target = _target.GetOrbit();
            double arrival = orbit.NextClosestApproachTime(target, now);
            Vector3d relativeAtArrival = orbit.getOrbitalVelocityAtUT(arrival) - target.getOrbitalVelocityAtUT(arrival);
            _approachDir = relativeAtArrival.normalized;
            double mass = Vessel.totalMass;

            // Small braking on RCS: thrust at the weakest RCS direction (it pushes any way without turning), no mass flow.
            _rcsBrake = BrakeByRcs(relativeAtArrival.magnitude, out _rcsBrakeAccel);
            Engines engines;
            if (_rcsBrake)
                engines = new Engines { Thrust = _rcsBrakeAccel * mass };
            else if (!EngineModel(out engines))
            {
                Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrNoThrust"), true);
                return;
            }
            engines.Level = 0;
            double throttle = _rcsBrake ? Settings.RzRcsBrakeThrottle : Settings.RzBurnThrottle;
            BurnPlan plan = PlanBrake(orbit, target, now + 1, arrival, mass, engines, throttle, out double start, out bool late);
            if (late)
                Log.Warning("rendezvous autopilot: even braking right now does not stop the vessel short of the target");
            if (Misses(plan))
            {
                double off = Math.Max(plan.Lateral, Math.Abs(plan.Along));
                Log.Warning($"rendezvous autopilot: braking burn would {(plan.Stopped ? "end" : "still go on")} {plan.Lateral:F0} m aside and {plan.Along:F0} m short of the target " +
                            $"({plan.Seconds:F0} s, {engines.Thrust / mass:F2} m/s²)");
                Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrWeakEngine", (off / 1000).ToString("F1"), plan.Seconds.ToString("F0")), true);
                return;
            }

            _burnStartUT = start;
            _noThrustSince = double.NaN;
            _burnThrottle = throttle;
            _brakePhase = BrakePhase.Approach;
            _attempts = 1;
            _lastPlanned = Step.Matching;
            Current = Step.Matching;
            Status = _rcsBrake ? Localizer.Format("#LOC_MJTweaks_RZ_AP_StepMatchingRcs") : StepName(Step.Matching);
            NextEventUT = _burnStartUT;
            _burnDeadline = _burnStartUT + 2 * plan.Seconds + 120;
            Log.Info($"rendezvous autopilot: braking burn planned{(_rcsBrake ? " on RCS" : "")}: closest approach {orbit.Separation(target, arrival):F0} m at " +
                     $"{relativeAtArrival.magnitude:F1} m/s in {arrival - now:F0} s; burn at {throttle:P0} of {engines.Thrust / mass:F2} m/s² " +
                     $"(mass flow {engines.Flow * 1000:F1} kg/s at full, the engines answer in {engines.Up:F1} / {engines.Down:F1} s) starts in {_burnStartUT - now:F0} s, lasts {plan.Seconds:F0} s, dV {plan.DeltaV:F0} m/s, " +
                     $"ends {plan.Along:F0} m short / {plan.Lateral:F0} m aside of the target, closest {plan.MinDistance:F0} m");
        }

        /// <summary>
        /// The braking goes on RCS: the window's checkbox is on, the speed at the target is within its limit, RCS
        /// can push every way (the vessel is not turned) and brakes within Settings.RzRcsMaxSeconds at
        /// RcsBrakeThrottle of its weakest direction, on at most RcsPropellantShare of its propellant. Measures _rcs.
        /// </summary>
        private bool BrakeByRcs(double speed, out double accel)
        {
            accel = 0;
            if (!(_rcsMaxDv > 0) || speed > _rcsMaxDv)
                return false;
            _rcs = RcsCapability.Measure(Vessel);
            accel = _rcs.Weakest;
            if (!(accel > 0))
            {
                Log.Info($"rendezvous autopilot: braking {speed:F2} m/s is small, but RCS cannot push every way: main engine");
                return false;
            }
            double seconds = speed / (Settings.RzRcsBrakeThrottle * accel);
            if (seconds > Settings.RzRcsMaxSeconds)
            {
                Log.Info($"rendezvous autopilot: braking {speed:F2} m/s would take RCS {seconds:F0} s (at most {Settings.RzRcsMaxSeconds:F0}): main engine");
                return false;
            }
            return RcsPropellantEnough(speed);
        }

        private enum BrakePhase
        {
            /// <summary>On-rails warp until BrakeTurnLead seconds before the burn.</summary>
            Approach,
            /// <summary>1x: turn tail-first against the relative velocity.</summary>
            Align,
            /// <summary>Turned: on-rails warp again (attitude stays) until BrakeWarpStop seconds before the burn.</summary>
            Coast,
            /// <summary>The burn, throttle trimmed by re-simulation; physics warp allowed until the last kilometres.</summary>
            Burn,
            /// <summary>Main engine shut, its thrust still dying away.</summary>
            Tail,
            /// <summary>Main engine off, the rest of the relative velocity with RCS.</summary>
            Cleanup
        }

        private void Brake(double now)
        {
            Orbit target = _target.GetOrbit();
            Relative(Vessel.orbit, target, now, out Vector3d toTarget, out Vector3d velocity);
            double distance = toTarget.magnitude;
            double speed = velocity.magnitude;
            Vector3d retrograde = speed > 1e-6 ? -velocity / speed : -toTarget.normalized;

            switch (_brakePhase)
            {
                case BrakePhase.Approach when _rcsBrake:
                    // On RCS nothing turns: warp straight to the burn.
                    if (now < _burnStartUT - Settings.RzBrakeWarpStop - 1)
                    {
                        WarpTo(_burnStartUT - Settings.RzBrakeWarpStop);
                        return;
                    }
                    if (!OutOfRailsWarp())
                        return;
                    _brakePhase = BrakePhase.Burn;
                    _nextTrimUT = _burnStartUT + Settings.RzBurnTrimInterval;
                    Log.Info($"rendezvous autopilot: braking on RCS: out of warp, burn in {_burnStartUT - now:F0} s, d {distance:F0} m, {speed:F2} m/s");
                    return;

                case BrakePhase.Approach:
                    if (now < _burnStartUT - Settings.RzBrakeTurnLead - 1)
                    {
                        WarpTo(_burnStartUT - Settings.RzBrakeTurnLead);
                        return;
                    }
                    if (!OutOfRailsWarp())
                        return;
                    _engineTaken = true;
                    Core.Thrust.Users.Add(this);
                    Core.Thrust.TargetThrottle = 0;
                    _brakePhase = BrakePhase.Align;
                    _alignedSince = double.NaN;
                    Log.Info($"rendezvous autopilot: braking: turning tail-first, burn in {_burnStartUT - now:F0} s, d {distance:F0} m, {speed:F1} m/s");
                    return;

                case BrakePhase.Align:
                    if (!OutOfRailsWarp())
                        return;
                    Core.Attitude.attitudeTo(retrograde, AttitudeReference.INERTIAL_COT, this);
                    double off = Core.Attitude.attitudeAngleFromTarget();
                    // Turn in physics warp, the last degrees at 1x so the vessel settles exactly.
                    PhysicsWarp(off > Settings.AutoPhysicsWarpAimAngle);
                    if (off <= Settings.RzBrakeAlignedAngle)
                    {
                        if (double.IsNaN(_alignedSince))
                            _alignedSince = now;
                    }
                    else
                        _alignedSince = double.NaN;
                    bool aligned = !double.IsNaN(_alignedSince) && now - _alignedSince >= 3;
                    if (aligned || now >= _burnStartUT - Settings.RzBrakeWarpStop)
                    {
                        _brakePhase = _burnStartUT - now > Settings.RzBrakeWarpStop + 10 ? BrakePhase.Coast : BrakePhase.Burn;
                        _nextTrimUT = _burnStartUT + Settings.RzBurnTrimInterval;
                        Log.Info($"rendezvous autopilot: braking: {(aligned ? "turned" : "not turned yet")} ({off:F1}° off), " +
                                 $"{(_brakePhase == BrakePhase.Coast ? "warping on" : "waiting for the burn")}, burn in {_burnStartUT - now:F0} s");
                    }
                    return;

                case BrakePhase.Coast:
                    if (now < _burnStartUT - Settings.RzBrakeWarpStop - 1)
                    {
                        WarpTo(_burnStartUT - Settings.RzBrakeWarpStop);
                        return;
                    }
                    if (!OutOfRailsWarp())
                        return;
                    _brakePhase = BrakePhase.Burn;
                    Log.Info($"rendezvous autopilot: braking: out of warp, burn in {_burnStartUT - now:F0} s, d {distance:F0} m, {speed:F1} m/s");
                    return;

                case BrakePhase.Tail:
                    Core.Thrust.TargetThrottle = 0;
                    Core.Attitude.attitudeTo(_tailDirection, AttitudeReference.INERTIAL_COT, this);
                    if (now < _tailUntil && EngineModel(out Engines dying) && dying.Level > 0.01)
                        return;
                    Log.Info($"rendezvous autopilot: braking: the engines are out, d {distance:F0} m, {speed:F2} m/s left");
                    BeginCleanup(now);
                    return;

                case BrakePhase.Cleanup:
                    Cleanup(now, velocity, distance);
                    return;
            }

            // BrakePhase.Burn. Physics warp (the window's checkbox) while burning far out or turning a lot;
            // always 1x in the last kilometres.
            if (!OutOfRailsWarp())
                return;
            double angle = 0;
            if (!_rcsBrake)
            {
                Core.Attitude.attitudeTo(retrograde, AttitudeReference.INERTIAL_COT, this);
                angle = Core.Attitude.attitudeAngleFromTarget();
            }
            if (distance < Settings.RzBrakeNoWarpDistance)
            {
                if (TimeWarp.CurrentRateIndex > 0)
                    TimeWarp.SetRate(0, true);
            }
            else
                PhysicsWarp(angle > Settings.AutoPhysicsWarpAimAngle || now >= _burnStartUT);

            Engines engines = default;
            bool pushes = true;
            if (_rcsBrake)
                engines.Thrust = _rcsBrakeAccel * Vessel.totalMass;
            else
                pushes = EngineModel(out engines);
            if (now >= _burnStartUT && speed <= CutSpeed(engines, Vessel.totalMass))
            {
                if (_engineTaken)
                    Core.Thrust.TargetThrottle = 0;
                Log.Info($"rendezvous autopilot: braking burn done: d {distance:F0} m, {speed:F2} m/s left, took {now - _burnStartUT:F0} s");
                if (_rcsBrake || !(engines.Down > 0))
                {
                    BeginCleanup(now);
                    return;
                }
                StopNudge();
                _tailDirection = retrograde;
                _tailUntil = now + 5 * engines.Down + 1;
                _brakePhase = BrakePhase.Tail;
                return;
            }
            if (now > _burnDeadline)
            {
                Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrBrakeTimeout"), true);
                return;
            }

            // One tick without thrust is not the end of the engine (KSPIE between two shares of its reactor's power): only a second and a half of it, once the burn is on.
            if (pushes || now < _burnStartUT)
                _noThrustSince = double.NaN;
            else if (double.IsNaN(_noThrustSince))
                _noThrustSince = now;
            if (!pushes && (now < _burnStartUT || now - _noThrustSince < NoThrustSeconds))
            {
                if (_engineTaken)
                    Core.Thrust.TargetThrottle = now >= _burnStartUT && angle <= Settings.RzBrakeAimAngle ? (float)_burnThrottle : 0f;
                return;
            }
            if (!pushes)
            {
                Stop(Localizer.Format("#LOC_MJTweaks_RZ_AP_ErrNoThrust"), true);
                return;
            }
            // Every BurnTrimInterval game seconds, but at most twice a real second (physics warp).
            if (now >= _nextTrimUT && Time.realtimeSinceStartup >= _nextTrimReal)
            {
                _nextTrimReal = Time.realtimeSinceStartup + 0.5f;
                Trim(now, engines, distance, speed, angle);
            }

            if (_rcsBrake)
            {
                // Against the relative velocity at the trimmed share of the planned acceleration, open loop.
                SetRcs(now >= _burnStartUT && speed > 1e-6
                    ? RcsDrive.Push(Vessel.ReferenceTransform, -_burnThrottle * _rcsBrakeAccel / speed * velocity, _rcs)
                    : (Vector3d?)null);
                return;
            }
            Core.Thrust.TargetThrottle = now >= _burnStartUT && angle <= Settings.RzBrakeAimAngle ? (float)_burnThrottle : 0f;
            UpdateNudge(now);
        }

        // ---------------------------------------------------------------- sideways RCS nudges during the burn

        /// <summary>
        /// The retrograde burn itself drifts sideways (test 6, 2026-10-13: planned and got ~200-230 m aside of the
        /// target instead of 100); the player's idea is to push the end point back with RCS across the engine axis,
        /// without turning. Test 7 showed two traps: (1) the relative velocity of the two vessels is no measure of
        /// what RCS gave — 80 km apart the difference in gravity alone changes it by ~0.2 m/s², more than the
        /// vessel's sideways RCS, so nudges ran long and grew to 1 m/s; (2) on an orbit a sideways push does not
        /// move the end point by "dv x time left". Now the effect of a push is taken from the burn simulation itself
        /// (two extra runs with a small push along the two axes across the engine), the push that moves the end
        /// point to BurnLateralShare x the offset aside is solved from that, NudgeGain of it is fired open loop for
        /// the time the RCS needs, and the next nudge waits until a re-simulation has seen the result.
        /// </summary>
        private void PlanNudge(double now, Func<Vector3d, BurnPlan> simulateWithPush)
        {
            if (_nudging || now < _nextNudgeUT)
                return;
            BurnPlan plan = simulateWithPush(Vector3d.zero);
            if (plan.Seconds < Settings.RzNudgeMinTime || plan.Lateral < 1)
                return;
            double wanted = Settings.RzBurnLateralShare * _distance;
            if (Math.Abs(plan.Lateral - wanted) < Settings.RzNudgeMinMiss)
                return;

            // Two directions across the engine axis (orbit frame; the orbit frame is the world frame with y and z swapped).
            Vector3d forward = Core.VesselState.forward.xzy;
            Vector3d e1 = Vector3d.Cross(forward, _approachDir);
            if (e1.magnitude < 1e-6)
                e1 = Vector3d.Cross(forward, new Vector3d(0, 0, 1));
            e1 = e1.normalized;
            Vector3d e2 = Vector3d.Cross(forward, e1).normalized;

            // Sensitivity of the end point (sideways part) to a push along e1 and e2.
            const double probe = 0.1;
            Vector3d j1 = (simulateWithPush(probe * e1).LateralVec - plan.LateralVec) / probe;
            Vector3d j2 = (simulateWithPush(probe * e2).LateralVec - plan.LateralVec) / probe;
            Vector3d want = (wanted / plan.Lateral - 1) * plan.LateralVec;

            // Least squares for x1, x2: j1 x1 + j2 x2 = want.
            double a11 = Vector3d.Dot(j1, j1), a12 = Vector3d.Dot(j1, j2), a22 = Vector3d.Dot(j2, j2);
            double b1 = Vector3d.Dot(j1, want), b2 = Vector3d.Dot(j2, want);
            double det = a11 * a22 - a12 * a12;
            if (Math.Abs(det) < 1e-9)
                return;
            double x1 = (b1 * a22 - b2 * a12) / det;
            double x2 = (a11 * b2 - a12 * b1) / det;
            Vector3d dv = (Settings.RzNudgeGain * (x1 * e1 + x2 * e2)).xzy; // world frame
            if (dv.magnitude < 0.02)
                return;
            if (dv.magnitude > Settings.RzNudgeMaxDv)
                dv = Settings.RzNudgeMaxDv / dv.magnitude * dv;

            _rcs = RcsCapability.Measure(Vessel);
            if (!_rcs.Any || RcsDrive.PropellantAmount(Vessel) < 0.01)
                return;

            // Open loop: every sideways axis fires for its share so that all end together.
            Vector3 local = Quaternion.Inverse(Vessel.ReferenceTransform.rotation) * (Vector3)dv;
            double seconds = 0;
            foreach (int axis in new[] { 0, 2 })
            {
                double available = local[axis] > 0 ? _rcs.Positive[axis] : _rcs.Negative[axis];
                if (Math.Abs(local[axis]) > 1e-4 && available > 0)
                    seconds = Math.Max(seconds, Math.Abs(local[axis]) / available);
            }
            if (!(seconds > 0))
                return;
            var command = new Vector3d();
            foreach (int axis in new[] { 0, 2 })
            {
                double available = local[axis] > 0 ? _rcs.Positive[axis] : _rcs.Negative[axis];
                if (Math.Abs(local[axis]) <= 1e-4 || available <= 0)
                    continue;
                // RcsDrive convention: a positive command pushes towards -axis.
                double share = Math.Max(Settings.DockingMinRcsCommand, Math.Abs(local[axis]) / available / seconds);
                command[axis] = -Math.Sign(local[axis]) * share;
            }

            _nudging = true;
            _nudgeCommand = command;
            _nudgeEndUT = now + seconds;
            Log.Info($"rendezvous autopilot: braking: sideways RCS nudge {dv.magnitude:F2} m/s for {seconds:F1} s, end point {plan.Lateral:F0} m aside -> {wanted:F0} m " +
                     $"(1 m/s moves it {j1.magnitude:F0} / {j2.magnitude:F0} m)");
        }

        private void UpdateNudge(double now)
        {
            if (!_nudging)
                return;
            if (now >= _nudgeEndUT || RcsDrive.PropellantAmount(Vessel) < 0.01)
            {
                StopNudge();
                // Let two re-simulations see the result before the next one.
                _nextNudgeUT = now + 2 * Settings.RzBurnTrimInterval;
                return;
            }
            if (!_nudgeRcsOn)
            {
                _oldRcsNudge = Vessel.ActionGroups[KSPActionGroup.RCS];
                Vessel.ActionGroups.SetGroup(KSPActionGroup.RCS, true);
                _nudgeRcsOn = true;
            }
            _rcsCommand = _nudgeCommand;
        }

        private void StopNudge()
        {
            if (_nudging)
                _rcsCommand = null;
            _nudging = false;
            if (_nudgeRcsOn && Vessel != null)
                Vessel.ActionGroups.SetGroup(KSPActionGroup.RCS, _oldRcsNudge);
            _nudgeRcsOn = false;
        }

        /// <summary>
        /// Re-simulates the rest of the burn from the actual state and picks the throttle (within
        /// BurnTrimMin..1) that ends it the offset distance from the target. Only the throttle changes.
        /// </summary>
        private void Trim(double now, Engines engines, double distance, double speed, double angle)
        {
            _nextTrimUT = now + Settings.RzBurnTrimInterval;
            Orbit orbit = Vessel.orbit;
            Orbit target = _target.GetOrbit();
            Vector3d r = orbit.getRelativePositionAtUT(now);
            Vector3d v = orbit.getOrbitalVelocityAtUT(now);
            double mass = Vessel.totalMass;
            Func<double, BurnPlan> planWith = th => Simulate(r, v, now, mass, engines, th, target, _approachDir);

            double lo = Settings.RzBurnTrimMin, hi = 1.0;
            BurnPlan full = planWith(hi);
            BurnPlan plan;
            if (Shortfall(full) < 0)
            {
                _burnThrottle = hi;
                plan = full;
            }
            else if (Shortfall(plan = planWith(lo)) > 0)
                _burnThrottle = lo;
            else
            {
                // More throttle stops earlier: the shortfall grows with the throttle.
                for (int i = 0; i < 20; i++)
                {
                    double mid = 0.5 * (lo + hi);
                    BurnPlan p = planWith(mid);
                    if (Shortfall(p) > 0)
                        hi = mid;
                    else
                        lo = mid;
                    plan = p;
                }
                _burnThrottle = 0.5 * (lo + hi);
            }

            Log.Info($"rendezvous autopilot: braking: d {distance:F0} m, {speed:F1} m/s, throttle {_burnThrottle:F2} -> ends " +
                     $"{plan.Along:F0} m short / {plan.Lateral:F0} m aside in {plan.Seconds:F0} s{(Shortfall(full) < 0 ? " (full throttle is not enough)" : "")}, " +
                     $"aim off {angle:F1}°, warp {TimeWarp.CurrentRate:F0}x{(_nudging ? ", nudging" : "")}");

            // Braking on RCS already pushes any way; no sideways nudges.
            if (_rcsBrake)
                return;
            double throttle = _burnThrottle;
            PlanNudge(now, push => Simulate(r, v + push, now, mass, engines, throttle, target, _approachDir));
        }

        private void BeginCleanup(double now)
        {
            // MechJeb's attitude and throttle go; RCS (with SAS stability assist) takes the rest.
            StopNudge();
            if (_engineTaken)
            {
                Core.Thrust.ThrustOff();
                Core.Thrust.Users.Remove(this);
                Core.Attitude.attitudeDeactivate();
                _engineTaken = false;
            }

            _rcs = RcsCapability.Measure(Vessel);
            if (!_rcs.Any || RcsDrive.PropellantAmount(Vessel) < 0.01)
            {
                Log.Info("rendezvous autopilot: no usable RCS for the rest of the speed");
                Finish();
                return;
            }
            _brakePhase = BrakePhase.Cleanup;
            _cleanupDeadline = now + Settings.RzCleanupTimeout;
            _convergedSince = double.NaN;
            Status = Localizer.Format("#LOC_MJTweaks_RZ_AP_StepCleanup");
        }

        /// <summary>RCS takes the relative velocity to zero; no turning.</summary>
        private void Cleanup(double now, Vector3d velocity, double distance)
        {
            if (!AtPhysicsSpeed())
                return;
            double speed = velocity.magnitude;
            if (speed <= Settings.RzCleanupTolerance)
            {
                SetRcs(null);
                if (double.IsNaN(_convergedSince))
                    _convergedSince = now;
                else if (now - _convergedSince >= 1.0)
                {
                    Finish();
                    return;
                }
            }
            else
            {
                _convergedSince = double.NaN;
                SetRcs(RcsDrive.Command(Vessel.ReferenceTransform, velocity, _rcs, Settings.DockingDeadband));
            }

            if (now > _cleanupDeadline || RcsDrive.PropellantAmount(Vessel) < 0.01)
            {
                Log.Warning($"rendezvous autopilot: RCS clean-up stopped with {speed:F2} m/s left at {distance:F0} m");
                Finish();
            }
        }

        // ---------------------------------------------------------------- burn simulation

        private struct BurnPlan
        {
            /// <summary>At the end of the burn: distance still to go to the target along the approach direction (negative: passed it).</summary>
            public double Along;
            /// <summary>At the end of the burn: distance aside of the approach line.</summary>
            public double Lateral;
            /// <summary>The same sideways part of "from the vessel to the target", as a vector (orbit frame).</summary>
            public Vector3d LateralVec;
            public double Seconds;
            public double DeltaV;
            /// <summary>Closest distance to the target during the burn.</summary>
            public double MinDistance;
            /// <summary>The speed is taken off; false: the model gave up on a burn without an end.</summary>
            public bool Stopped;
        }

        /// <summary>One retrograde burn is no use: it ends far aside of the target or behind it, or does not end. A burn long against the orbit (a weak engine) curves off the
        /// approach line: at 0.5 m/s² against 550 m/s it ended 97 km aside.</summary>
        private static bool Misses(BurnPlan p) => !p.Stopped || p.Lateral > Settings.RzBurnMaxLateral || p.Along < -Settings.RzBurnMaxLateral;

        /// <summary>
        /// The start of the braking burn that ends it the offset distance short of the target, not before <paramref name="from"/>: bisection between "far too early" (stops short)
        /// and the closest approach (passes). <paramref name="late"/>: even the earliest start passes.
        /// </summary>
        private BurnPlan PlanBrake(Orbit orbit, Orbit target, double from, double arrival, double mass, Engines engines, double throttle, out double start, out bool late)
        {
            Vector3d atArrival = orbit.getOrbitalVelocityAtUT(arrival) - target.getOrbitalVelocityAtUT(arrival);
            Vector3d approach = atArrival.normalized;
            double accel = throttle * engines.Thrust / mass;
            BurnPlan PlanAt(double t0) => Simulate(orbit.getRelativePositionAtUT(t0), orbit.getOrbitalVelocityAtUT(t0), t0, mass, engines, throttle, target, approach);

            double lo = Math.Max(from, arrival - 3 * atArrival.magnitude / accel - 3 * engines.Up - 120), hi = arrival;
            BurnPlan plan = PlanAt(lo);
            late = !(Shortfall(plan) > 0);
            for (int i = 0; i < 40 && !late; i++)
            {
                double mid = 0.5 * (lo + hi);
                BurnPlan p = PlanAt(mid);
                if (Shortfall(p) > 0)
                {
                    lo = mid;
                    plan = p;
                }
                else
                    hi = mid;
            }
            start = lo;
            return plan;
        }

        /// <summary>Positive when the burn ends farther from the target than the offset distance (started too early).</summary>
        private double Shortfall(BurnPlan p) =>
            p.Along - Math.Sqrt(Math.Max(0, _distance * _distance - p.Lateral * p.Lateral));

        /// <summary>
        /// Integrates the vessel (RK4, body-centred, orbit frame) under gravity and a thrust of fixed size
        /// pointed against the velocity relative to the target, until that velocity drops to
        /// the speed the engines are cut at, and on until their thrust has died away; the target follows its own orbit exactly.
        /// The thrust follows the throttle as the game has it: a share of the difference each tick (a «Halberd» takes 5 s to give two thirds).
        /// </summary>
        private BurnPlan Simulate(Vector3d r, Vector3d v, double t0, double mass, Engines engines, double throttle, Orbit target, Vector3d approach)
        {
            double mu = target.referenceBody.gravParameter;
            double t = t0;
            double m = mass;
            double level = engines.Up > 0 || engines.Down > 0 ? engines.Level : throttle;
            double longest = Math.Max(MaxBurnSeconds, 2 * Settings.RzBrakeMaxOrbitShare * target.period);
            double longStep = Math.Min(10, Math.Max(1, target.period / 2000));
            var plan = new BurnPlan { MinDistance = double.MaxValue };

            Vector3d Acceleration(Vector3d rr, Vector3d vv, double tt, double a)
            {
                double radius = rr.magnitude;
                Vector3d gravity = -mu / (radius * radius * radius) * rr;
                Vector3d relative = vv - target.getOrbitalVelocityAtUT(tt);
                double s = relative.magnitude;
                return s > 1e-9 ? gravity - a / s * relative : gravity;
            }

            for (int i = 0; i < 20000; i++)
            {
                Vector3d relativeVelocity = v - target.getOrbitalVelocityAtUT(t);
                double speed = relativeVelocity.magnitude;
                plan.MinDistance = Math.Min(plan.MinDistance, (r - target.getRelativePositionAtUT(t)).magnitude);
                engines.Level = level;
                if (!plan.Stopped && speed <= CutSpeed(engines, m))
                    plan.Stopped = true;
                if (plan.Stopped ? engines.Down * level * engines.Thrust / m < 0.02 || speed < 0.05 : t - t0 > longest)
                    break;

                double wanted = plan.Stopped ? 0 : throttle;
                double answer = wanted > level ? engines.Up : engines.Down;
                double dt = Math.Min(longStep, Math.Max(0.05, 0.2 * speed * m / (Math.Max(level, throttle) * engines.Thrust)));
                if (answer > 0 && Math.Abs(wanted - level) > 0.01)
                    dt = Math.Min(dt, Math.Max(0.05, 0.2 * answer));
                double after = answer > 0 ? wanted + (level - wanted) * Math.Exp(-dt / answer) : wanted;
                double share = answer > 0 ? 0.5 * (level + after) : wanted;
                double a = share * engines.Thrust / Math.Max(m, 1e-3);
                level = after;
                Vector3d k1v = Acceleration(r, v, t, a);
                Vector3d k1r = v;
                Vector3d k2v = Acceleration(r + 0.5 * dt * k1r, v + 0.5 * dt * k1v, t + 0.5 * dt, a);
                Vector3d k2r = v + 0.5 * dt * k1v;
                Vector3d k3v = Acceleration(r + 0.5 * dt * k2r, v + 0.5 * dt * k2v, t + 0.5 * dt, a);
                Vector3d k3r = v + 0.5 * dt * k2v;
                Vector3d k4v = Acceleration(r + dt * k3r, v + dt * k3v, t + dt, a);
                Vector3d k4r = v + dt * k3v;
                r += dt / 6 * (k1r + 2 * k2r + 2 * k3r + k4r);
                v += dt / 6 * (k1v + 2 * k2v + 2 * k3v + k4v);
                t += dt;
                m = Math.Max(1e-3, m - share * engines.Flow * dt);
                plan.DeltaV += a * dt;
            }

            Vector3d toTarget = target.getRelativePositionAtUT(t) - r;
            plan.Along = Vector3d.Dot(toTarget, approach);
            plan.LateralVec = toTarget - plan.Along * approach;
            plan.Lateral = plan.LateralVec.magnitude;
            plan.Seconds = t - t0;
            return plan;
        }

        /// <summary>A burn is followed at least this long, s, and longer at a high target.</summary>
        private const double MaxBurnSeconds = 3000;

        /// <summary>The engines as the model of the burn has them.</summary>
        private struct Engines
        {
            /// <summary>At full throttle, kN and t/s.</summary>
            public double Thrust, Flow;
            /// <summary>How slowly the thrust follows the throttle up and down, s: after so long two thirds of the way are done. 0 — at once.</summary>
            public double Up, Down;
            /// <summary>The share of the full thrust they give now.</summary>
            public double Level;
        }

        /// <summary>The relative speed to shut the engines at: what their dying thrust still takes off, and Settings.RzBurnCutSpeed for RCS.</summary>
        private static double CutSpeed(Engines engines, double mass) =>
            Settings.RzBurnCutSpeed + engines.Level * engines.Thrust / Math.Max(mass, 1e-3) * engines.Down;

        private static double Answer(double speed) => speed > 0 ? Math.Min(60, 1 / speed) : 0;

        /// <summary>
        /// Full thrust (MechJeb's figure, with the KSPIE thrust cap) and the mass flow at full thrust, from the
        /// vacuum Isp of the ignited engines weighted by their thrust, like the times they answer in. False when there is no thrust.
        /// </summary>
        private bool EngineModel(out Engines engines)
        {
            engines = new Engines { Thrust = Core.VesselState.thrustAvailable };
            if (!(engines.Thrust > 1e-3))
                return false;

            double sumThrust = 0, sumFlow = 0;
            foreach (ModuleEngines engine in Vessel.FindPartModulesImplementing<ModuleEngines>())
            {
                if (!engine.EngineIgnited || !engine.isOperational)
                    continue;
                double f = engine.maxThrust * engine.thrustPercentage / 100.0;
                double isp = engine.atmosphereCurve.Evaluate(0f);
                if (f <= 0 || isp <= 0)
                    continue;
                sumThrust += f;
                sumFlow += f / (isp * 9.80665);
                engines.Level += f * Math.Min(1, engine.currentThrottle * 100 / engine.thrustPercentage);
                if (!engine.useEngineResponseTime)
                    continue;
                engines.Up += f * Answer(engine.engineAccelerationSpeed);
                engines.Down += f * Answer(engine.engineDecelerationSpeed);
            }
            if (!(sumThrust > 0))
                return true;
            engines.Flow = engines.Thrust * sumFlow / sumThrust;
            engines.Level /= sumThrust;
            engines.Up /= sumThrust;
            engines.Down /= sumThrust;
            return true;
        }

        /// <summary>Line of sight to the target and relative velocity, both from the orbits (a packed target's scene position is unreliable).</summary>
        private static void Relative(Orbit ours, Orbit target, double ut, out Vector3d toTarget, out Vector3d velocity)
        {
            toTarget = target.WorldPositionAtUT(ut) - ours.WorldPositionAtUT(ut);
            velocity = ours.WorldOrbitalVelocityAtUT(ut) - target.WorldOrbitalVelocityAtUT(ut);
        }

        private void Finish()
        {
            double now = Planetarium.GetUniversalTime();
            Orbit orbit = Vessel.orbit;
            Orbit target = _target.GetOrbit();
            double distance = orbit.Separation(target, now);
            double speed = (orbit.WorldOrbitalVelocityAtUT(now) - target.WorldOrbitalVelocityAtUT(now)).magnitude;
            Current = Step.Done;
            Failed = distance > _distance + Settings.RzBurnMaxLateral;   // stopped, but nowhere near: not in green
            Status = Localizer.Format("#LOC_MJTweaks_RZ_AP_Done", Units.Distance(distance), speed.ToString("F2"));
            Log.Info($"rendezvous autopilot: done, {distance:F0} m from the target, relative speed {speed:F2} m/s");
            Users.Clear();
            Enabled = false;
        }

        // ---------------------------------------------------------------- helpers

        private void WarpTo(double ut)
        {
            Core.Warp.WarpToUT(ut);
            _warping = true;
        }

        /// <summary>The global auto physics warp choice: its rate when wanted, 1x otherwise; nothing when it is off.</summary>
        private void PhysicsWarp(bool wanted) => AutoPhysicsWarp.Apply(Core, Vessel, wanted);

        /// <summary>Out of on-rails warp and in physics; physics warp (the player's choice) is left alone.</summary>
        private bool OutOfRailsWarp()
        {
            if (TimeWarp.WarpMode == TimeWarp.Modes.HIGH && TimeWarp.CurrentRateIndex > 0)
            {
                Core.Warp.MinimumWarp(true);
                return false;
            }
            return !Vessel.packed;
        }

        /// <summary>Out of warp and in physics, ready for RCS.</summary>
        private bool AtPhysicsSpeed()
        {
            if (TimeWarp.CurrentRateIndex > 0)
            {
                Core.Warp.MinimumWarp(true);
                return false;
            }
            return !Vessel.packed;
        }

        /// <summary>RCS group on and SAS in stability assist while commanding; old state back afterwards.</summary>
        private void SetRcs(Vector3d? command)
        {
            _rcsCommand = command;
            if (command.HasValue && !_controlsTaken)
            {
                _oldRcs = Vessel.ActionGroups[KSPActionGroup.RCS];
                _oldSas = Vessel.ActionGroups[KSPActionGroup.SAS];
                _oldSasMode = Vessel.Autopilot.Mode;
                Vessel.ActionGroups.SetGroup(KSPActionGroup.RCS, true);
                Vessel.ActionGroups.SetGroup(KSPActionGroup.SAS, true);
                Vessel.Autopilot.SetMode(VesselAutopilot.AutopilotMode.StabilityAssist);
                _controlsTaken = true;
            }
        }

        private void ReleaseControls()
        {
            StopNudge();
            _rcsCommand = null;
            if (_engineTaken)
            {
                Core.Thrust.ThrustOff();
                Core.Thrust.Users.Remove(this);
                Core.Attitude.attitudeDeactivate();
                _engineTaken = false;
            }
            if (!_controlsTaken || Vessel == null)
                return;
            Vessel.ActionGroups.SetGroup(KSPActionGroup.RCS, _oldRcs);
            Vessel.ActionGroups.SetGroup(KSPActionGroup.SAS, _oldSas);
            if (_oldSas)
                Vessel.Autopilot.SetMode(_oldSasMode);
            _controlsTaken = false;
        }

        public static string StepName(Step step)
        {
            switch (step)
            {
                case Step.RouteBurn: return Localizer.Format("#LOC_MJTweaks_RZ_AP_StepRouteBurn");
                case Step.Circularize: return Localizer.Format("#LOC_MJTweaks_RZ_AP_StepCircularize");
                case Step.MatchPlanes: return Localizer.Format("#LOC_MJTweaks_RZ_AP_StepPlanes");
                case Step.Phasing: return Localizer.Format("#LOC_MJTweaks_RZ_AP_StepPhasing");
                case Step.Hohmann: return Localizer.Format("#LOC_MJTweaks_RZ_AP_StepHohmann");
                case Step.WaitCorrection: return Localizer.Format("#LOC_MJTweaks_RZ_AP_StepWaitCorrection");
                case Step.RcsCorrection: return Localizer.Format("#LOC_MJTweaks_RZ_AP_StepRcs");
                case Step.Matching: return Localizer.Format("#LOC_MJTweaks_RZ_AP_StepMatching");
                default: return step.ToString();
            }
        }

        private static string OrbitText(Orbit o) =>
            $"{o.PeA / 1000:F1} x {o.ApA / 1000:F1} km (e {o.eccentricity:F4})";

        public enum RouteKind
        {
            /// <summary>The orbit is round already: the step rules alone (planes, waiting orbit, Hohmann).</summary>
            Round,
            /// <summary>Circularize at apoapsis first, then the step rules.</summary>
            CircularizeAp,
            /// <summary>Circularize at periapsis first, then the step rules.</summary>
            CircularizePe,
            /// <summary>One burn at a node with the target's plane: plane turned, the opposite apsis at a waiting orbit.</summary>
            AscendingNode,
            DescendingNode,
            /// <summary>Planes close already: one burn at an apsis puts the opposite apsis at a waiting orbit.</summary>
            ApoapsisBurn,
            PeriapsisBurn
        }

        /// <summary>A whole route estimated in advance: total dV and time until the velocities are matched.</summary>
        public struct Route
        {
            public bool Valid;
            public RouteKind Kind;
            public double DeltaV;
            public double Seconds;
            /// <summary>Burn routes: the first burn (world dV), and the waiting orbit it heads for.</summary>
            public double BurnUT;
            public Vector3d BurnDv;
            public double WaitingRadius;
            /// <summary>Why it cannot be flown (localized): a moon or a low periapsis before its first burn; null — it can.</summary>
            public string Blocked;

            public bool IsBurn => Kind >= RouteKind.AscendingNode;
        }

        /// <summary>
        /// Rough estimate of the whole route with impulsive burns between circular orbits: wait for the
        /// apsis and circularize there, plane change on that orbit (average wait: a quarter orbit), waiting
        /// orbit if needed, average wait for the transfer window (half a synodic period), Hohmann transfer.
        /// Invalid when that apsis cannot be used: periapsis too low for a circular orbit, apoapsis outside
        /// the sphere of influence.
        /// </summary>
        public static Route PlanRoute(Orbit orbit, Orbit target, double now, bool atPeriapsis, double accel)
        {
            CelestialBody body = orbit.referenceBody;
            double mu = body.gravParameter;
            var route = new Route { Kind = atPeriapsis ? RouteKind.CircularizePe : RouteKind.CircularizeAp };
            double dv = 0;
            double seconds = 0;

            double radius = orbit.semiMajorAxis;
            if (orbit.eccentricity > Settings.RzRoundEccentricity)
            {
                if (orbit.eccentricity >= 1)
                    return route;
                route.Blocked = PathBlocked(orbit, now, atPeriapsis ? orbit.NextPeriapsisTime(now) : orbit.NextApoapsisTime(now));
                if (atPeriapsis)
                {
                    if (orbit.PeR < LowestRadius(body))
                        return route;
                    radius = orbit.PeR;
                    seconds += orbit.NextPeriapsisTime(now) - now;
                    dv += Math.Sqrt(mu * (2 / radius - 1 / orbit.semiMajorAxis)) - Math.Sqrt(mu / radius);
                }
                else
                {
                    if (orbit.ApR > body.sphereOfInfluence)
                        return route;
                    radius = orbit.ApR;
                    seconds += orbit.NextApoapsisTime(now) - now;
                    dv += Math.Sqrt(mu / radius) - Math.Sqrt(mu * (2 / radius - 1 / orbit.semiMajorAxis));
                }
            }
            else
                route.Kind = RouteKind.Round;

            double inclination = orbit.RelativeInclination(target);
            double targetRadius = target.semiMajorAxis;
            if (inclination > Settings.RzPlaneAngle)
            {
                dv += 2 * Math.Sqrt(mu / radius) * Math.Sin(0.5 * inclination * Math.PI / 180);
                seconds += 0.25 * Period(mu, radius);
            }
            else // left for the transfer, paid at the target's speed
                dv += 2 * Math.Sqrt(mu / targetRadius) * Math.Sin(0.5 * inclination * Math.PI / 180);

            if (NeedsPhasing(radius, targetRadius) || BrakeTooLong(mu, radius, target, accel))
            {
                // Round orbit in the target's plane: the autopilot's own choice, timed from the actual phase.
                if (route.Kind == RouteKind.Round && inclination <= Settings.RzPlaneAngle)
                {
                    PhasingChoice choice = ChoosePhasing(orbit, target, now, accel);
                    if (choice.Chosen.Valid)
                    {
                        route.Valid = true;
                        route.DeltaV = choice.Chosen.DeltaV;
                        route.Seconds = choice.Chosen.Seconds;
                        return route;
                    }
                    route.Blocked = NoPhasingText(choice);
                }
                double waiting = PhasingRadius(target);
                if (waiting > 0)
                {
                    dv += Hohmann(mu, radius, waiting);
                    seconds += 0.5 * Period(mu, 0.5 * (radius + waiting));
                    radius = waiting;
                }
            }

            double ours = Period(mu, radius);
            double theirs = Period(mu, targetRadius);
            if (Math.Abs(ours - theirs) > 1e-6 * theirs)
                seconds += 0.5 * ours * theirs / Math.Abs(ours - theirs);
            dv += Hohmann(mu, radius, targetRadius);
            seconds += 0.5 * Period(mu, 0.5 * (radius + targetRadius));

            route.Valid = true;
            route.DeltaV = dv;
            route.Seconds = seconds;
            return route;
        }

        /// <summary>
        /// All routes from the current orbit (the valid ones go to <paramref name="all"/>) and the chosen one: the
        /// cheapest, unless it takes more than Settings.RzSlowFactor times longer than the fastest while the
        /// fastest costs at most Settings.RzDvMargin more. Candidates: circularize at either apsis (eccentric
        /// orbit) or nothing first (round orbit); planes apart: one burn at either node to a waiting orbit;
        /// eccentric with planes close: one burn at either apsis to a waiting orbit. accel: full thrust / mass,
        /// 0 when unknown (no check of the final braking).
        /// History (test 16, 2026-10-17): from 3028 x 93 440 km, planes 36.4° apart, the autopilot circularized at
        /// apoapsis (357 m/s, raising the periapsis to 93 440 km), matched planes there (321 m/s) and went down
        /// again with a Hohmann transfer (405 m/s) straight onto the target: 1343 m/s of braking at 1.8 m/s²,
        /// which it refused only after the transfer. One burn at the high node (≈ 94 m/s) to a waiting orbit next
        /// to the target, then circularize there, saves ≈ 1000 m/s and leaves tens of m/s of braking.
        /// </summary>
        public static Route ChooseRoute(Orbit orbit, Orbit target, double now, double accel, List<Route> all)
        {
            all?.Clear();
            var candidates = new List<Route>();
            Route apoapsis = PlanRoute(orbit, target, now, false, accel);
            candidates.Add(apoapsis);
            bool round = apoapsis.Kind == RouteKind.Round;
            if (!round)
                candidates.Add(PlanRoute(orbit, target, now, true, accel));

            // Node burns whenever the planes differ at all on an eccentric orbit: high up even a few degrees cost little,
            // while left for the low orbit 5° cost ~290 m/s (test 22 setup, 2026-10-17). Apsis burns keep our plane.
            double inclination = orbit.RelativeInclination(target);
            if (inclination > Settings.RzPlaneAngle || (!round && inclination > MinNodeAngle))
            {
                if (orbit.AscendingNodeExists(target))
                    candidates.Add(PlanBurnRoute(orbit, target, now, RouteKind.AscendingNode, accel));
                if (orbit.DescendingNodeExists(target))
                    candidates.Add(PlanBurnRoute(orbit, target, now, RouteKind.DescendingNode, accel));
            }
            if (!round && inclination <= Settings.RzPlaneAngle)
            {
                candidates.Add(PlanBurnRoute(orbit, target, now, RouteKind.ApoapsisBurn, accel));
                candidates.Add(PlanBurnRoute(orbit, target, now, RouteKind.PeriapsisBurn, accel));
            }

            Route cheap = default, fast = default;
            foreach (Route r in candidates)
            {
                if (!r.Valid)
                    continue;
                all?.Add(r);
                if (r.Blocked != null)
                    continue;
                if (!cheap.Valid || r.DeltaV < cheap.DeltaV)
                    cheap = r;
                if (!fast.Valid || r.Seconds < fast.Seconds)
                    fast = r;
            }
            if (!cheap.Valid)
                return default;
            return cheap.Seconds > Settings.RzSlowFactor * fast.Seconds
                   && fast.DeltaV - cheap.DeltaV <= Settings.RzDvMargin * cheap.DeltaV
                ? fast
                : cheap;
        }

        /// <summary>
        /// One burn at the node (or apsis) of <paramref name="kind"/> that leaves the orbit in the target's plane
        /// (at a node; at an apsis: in our own plane) with the opposite apsis at a waiting radius next to the target;
        /// then circularize there, wait for the transfer window, Hohmann to the target. The waiting radius is chosen
        /// as in ChoosePhasing: candidates up to PhasingRatio above and below, the cheapest taking at most
        /// SlowFactor x as long as the PhasingRatio orbit. Analytic two-body model.
        /// </summary>
        public static Route PlanBurnRoute(Orbit orbit, Orbit target, double now, RouteKind kind, double accel)
        {
            var best = new Route { Kind = kind };
            if (orbit.eccentricity >= 1)
                return best;
            CelestialBody body = orbit.referenceBody;
            double mu = body.gravParameter;
            double targetRadius = target.semiMajorAxis;

            double start = now + BurnLead;
            double ut;
            switch (kind)
            {
                case RouteKind.AscendingNode: ut = orbit.TimeOfAscendingNode(target, start); break;
                case RouteKind.DescendingNode: ut = orbit.TimeOfDescendingNode(target, start); break;
                case RouteKind.ApoapsisBurn: ut = orbit.NextApoapsisTime(start); break;
                default: ut = orbit.NextPeriapsisTime(start); break;
            }
            if (double.IsNaN(ut) || ut < start)
                return best;
            string blocked = PathBlocked(orbit, now, ut);

            Vector3d targetNormal = Vector3d.Cross(target.getRelativePositionAtUT(now), target.getOrbitalVelocityAtUT(now)).normalized;
            Vector3d normal = kind == RouteKind.AscendingNode || kind == RouteKind.DescendingNode
                ? targetNormal
                : Vector3d.Cross(orbit.getRelativePositionAtUT(now), orbit.getOrbitalVelocityAtUT(now)).normalized;
            Vector3d position = orbit.getRelativePositionAtUT(ut);
            Vector3d velocity = orbit.getOrbitalVelocityAtUT(ut);
            // An apsis burn leaves the planes apart; that is paid on the low orbit (x circular speed there).
            double leftPlaneCost = kind == RouteKind.ApoapsisBurn || kind == RouteKind.PeriapsisBurn
                ? 2 * Math.Sin(0.5 * orbit.RelativeInclination(target) * Math.PI / 180)
                : 0;

            Route Candidate(double radius)
            {
                var r = new Route { Kind = kind, WaitingRadius = radius };
                if (FirstBurn(mu, radius, targetRadius) < MinBurn(mu, targetRadius) || BrakeTooLong(mu, radius, target, accel))
                    return r;
                if (!ApsisBurn(mu, position, velocity, normal, radius, out Vector3d after, out double apsisSpeed))
                    return r;
                if (TooCloseForCircularization(mu, radius, targetRadius, Math.Abs(apsisSpeed - Math.Sqrt(mu / radius)), accel))
                    return r;

                // The orbit after the burn: the other apsis must stay inside the sphere of influence and above the surface.
                double distance = position.magnitude;
                double energy = 0.5 * after.sqrMagnitude - mu / distance;
                if (energy >= 0)
                    return r;
                double sma = -mu / (2 * energy);
                double other = 2 * sma - radius;
                if (Math.Max(other, radius) > 0.9 * body.sphereOfInfluence || Math.Min(other, radius) < LowestRadius(body))
                    return r;

                if (!TimeToApsis(mu, position, after, radius < distance, out double toApsis, out Vector3d apsis))
                    return r;
                double arrive = ut + toApsis;
                double wait = WaitAndTransfer(mu, target, arrive, apsis.normalized * radius, normal, radius, out double transfer);
                if (double.IsNaN(wait))
                    return r;

                r.Valid = true;
                r.BurnUT = ut;
                r.BurnDv = (after - velocity).xzy;
                r.DeltaV = (after - velocity).magnitude + Math.Abs(apsisSpeed - Math.Sqrt(mu / radius)) + Hohmann(mu, radius, targetRadius)
                           + leftPlaneCost * Math.Sqrt(mu / radius);
                r.Seconds = arrive - now + wait + transfer;
                return r;
            }

            double standard = PhasingRadius(target);
            Route baseline = standard > 0 ? Candidate(standard) : default;
            var plans = new List<Route>();
            if (baseline.Valid)
                plans.Add(baseline);
            double step = Math.Max(0.001, Settings.RzPhasingStep);
            for (double share = step; share < Settings.RzPhasingRatio - 1 + 0.5 * step; share += step)
            {
                double above = targetRadius * (1 + share);
                if (above < 0.9 * body.sphereOfInfluence)
                    plans.Add(Candidate(above));
                double below = targetRadius / (1 + share);
                if (below >= LowestRadius(body))
                    plans.Add(Candidate(below));
            }

            double fastest = double.MaxValue;
            foreach (Route p in plans)
                if (p.Valid)
                    fastest = Math.Min(fastest, p.Seconds);
            double budget = Settings.RzSlowFactor * (baseline.Valid ? baseline.Seconds : fastest);
            foreach (Route p in plans)
                if (p.Valid && p.Seconds <= budget && (!best.Valid || p.DeltaV < best.DeltaV))
                    best = p;
            best.Blocked = blocked;
            return best;
        }

        /// <summary>
        /// The velocity after a burn at <paramref name="position"/> that keeps the radial speed, turns the horizontal
        /// one into the plane with <paramref name="normal"/> (the direction of motion as for that normal) and sizes it
        /// so the orbit has an apsis at <paramref name="radius"/> (energy and angular momentum: at an apsis the speed
        /// is horizontal). False when no such orbit exists (radial speed alone carries past the radius).
        /// </summary>
        private static bool ApsisBurn(double mu, Vector3d position, Vector3d velocity, Vector3d normal, double radius,
            out Vector3d after, out double apsisSpeed)
        {
            after = velocity;
            apsisSpeed = 0;
            double distance = position.magnitude;
            Vector3d up = position / distance;
            double radial = Vector3d.Dot(velocity, up);
            double ratio = radius / distance;
            if (Math.Abs(1 - ratio) < 1e-6)
                return false;
            double squared = (radial * radial + 2 * mu * (1 / radius - 1 / distance)) / (1 - ratio * ratio);
            if (!(squared > 0))
                return false;
            apsisSpeed = Math.Sqrt(squared);
            Vector3d horizontal = Vector3d.Cross(normal, up).normalized;
            after = radial * up + ratio * apsisSpeed * horizontal;
            return true;
        }

        /// <summary>Time from (position, velocity) to the periapsis (or apoapsis) and where it is. False for a round or open orbit.</summary>
        private static bool TimeToApsis(double mu, Vector3d position, Vector3d velocity, bool periapsis, out double seconds, out Vector3d apsis)
        {
            seconds = 0;
            apsis = Vector3d.zero;
            double distance = position.magnitude;
            Vector3d eccentricity = ((velocity.sqrMagnitude - mu / distance) * position - Vector3d.Dot(position, velocity) * velocity) / mu;
            double e = eccentricity.magnitude;
            double energy = 0.5 * velocity.sqrMagnitude - mu / distance;
            if (e < 1e-6 || e >= 1 || energy >= 0)
                return false;
            double sma = -mu / (2 * energy);
            Vector3d toPeriapsis = eccentricity / e;

            double cosNu = Math.Max(-1, Math.Min(1, Vector3d.Dot(toPeriapsis, position) / distance));
            double nu = Math.Acos(cosNu);
            if (Vector3d.Dot(position, velocity) < 0)
                nu = -nu;
            double ecc = 2 * Math.Atan(Math.Sqrt((1 - e) / (1 + e)) * Math.Tan(0.5 * nu));
            double mean = ecc - e * Math.Sin(ecc);
            double motion = Math.Sqrt(mu / (sma * sma * sma));
            seconds = Mod2Pi((periapsis ? 0 : Math.PI) - mean) / motion;
            apsis = periapsis ? sma * (1 - e) * toPeriapsis : -sma * (1 + e) * toPeriapsis;
            return true;
        }

        private static string RouteText(Route r, CelestialBody body) =>
            !r.Valid ? "(none)"
            : $"{r.Kind}{(r.IsBurn ? $" to waiting orbit {(r.WaitingRadius - body.Radius) / 1000:F0} km" : "")}: dV {r.DeltaV:F0} m/s, {r.Seconds / 3600:F1} h";

        private static double Period(double mu, double radius) => 2 * Math.PI * Math.Sqrt(radius * radius * radius / mu);

        private static double Hohmann(double mu, double r1, double r2)
        {
            double sum = r1 + r2;
            return Math.Abs(Math.Sqrt(mu / r1) * (Math.Sqrt(2 * r2 / sum) - 1))
                   + Math.Abs(Math.Sqrt(mu / r2) * (1 - Math.Sqrt(2 * r1 / sum)));
        }
    }
}
