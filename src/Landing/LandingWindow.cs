using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using KSP.Localization;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// "Landing (Geny)" window in MechJeb's window list. In flight: MechJeb's landing target, where the vessel comes
    /// down falling tail first without thrust (<see cref="LandingPrediction"/>) and how far from the target, and the
    /// vessel check (<see cref="LandingCheck"/>). In the editor: the check of the ship being built, for a chosen body.
    /// Nothing is steered yet: this is the groundwork of the landing autopilot for bodies with an atmosphere.
    /// </summary>
    public class LandingWindow : DisplayModule
    {
        private static GUIStyle _red, _yellow, _green, _wrap;

        private LandingCheck _check;
        private Vessel _checkVessel;
        private float _nextEditorCheck;
        private int _editorParts;
        private CelestialBody _editorBody;
        private static bool _editorCheckHidden;

        // The point target kept with the vessel in the save: MechJeb keeps no point target over a load.
        [Persistent(pass = (int)Pass.LOCAL)]
        public string targetBody = string.Empty;
        [Persistent(pass = (int)Pass.LOCAL)]
        public double targetLatitude, targetLongitude;
        private bool _targetRestored;

        public LandingWindow(MechJebCore core) : base(core)
        {
            Hidden = !Settings.LandingEnabled;
            ShowInEditor = true;
            ShowInFlight = true;
        }

        public override void OnStart(PartModule.StartState state)
        {
            base.OnStart(state);
            if (!HighLogic.LoadedSceneIsFlight)
                return;
            Core.StartCoroutine(RestoreTarget());
            GameEvents.onVesselSwitching.Add(OnSwitching);
            GameEvents.onVesselChange.Add(OnVesselChange);
        }

        public override void OnDestroy()
        {
            GameEvents.onVesselSwitching.Remove(OnSwitching);
            GameEvents.onVesselChange.Remove(OnVesselChange);
            base.OnDestroy();
        }

        /// <summary>The player leaves this vessel for one nearby or for a kerbal outside: the game and MechJeb lose a point target then. Kept here, and not written over in a save
        /// until it is back.</summary>
        private void OnSwitching(Vessel from, Vessel to)
        {
            if (from == null || from != Vessel || to == from || !_targetRestored)
                return;
            Remember();
            _targetRestored = false;
        }

        private void OnVesselChange(Vessel vessel)
        {
            if (vessel != null && vessel == Vessel && !_targetRestored)
                Core.StartCoroutine(RestoreTarget());
        }

        /// <summary>The point kept back as MechJeb's target (after a load, after a switch of vessels), once the game has put the vessel's own target back.</summary>
        private IEnumerator RestoreTarget()
        {
            for (int i = 0; i < 100 && !FlightGlobals.ready; i++)
                yield return new WaitForSeconds(0.1f);
            yield return new WaitForSeconds(1f);
            // loaded beside the active vessel (a kerbal outside at the load): the game empties the target of a vessel the player comes to, so it is put back then (OnVesselChange)
            if (Vessel == null || !Vessel.isActiveVessel)
                yield break;
            _targetRestored = true;
            Vessel vessel = Vessel;
            if (vessel == null || vessel.GetMasterMechJeb() != Core || string.IsNullOrEmpty(targetBody) ||
                targetBody != vessel.mainBody.bodyName || Core.Target.Target != null)
                yield break;
            Core.Target.SetPositionTarget(vessel.mainBody, targetLatitude, targetLongitude);
            Log.Info($"landing target: back from the save on {vessel.vesselName}: {targetLatitude:F5}°, {targetLongitude:F5}° on {targetBody}");
        }

        public override void OnSave(ConfigNode local, ConfigNode type, ConfigNode global)
        {
            // Before the restore the target is not the player's yet: keep what was loaded.
            if (_targetRestored)
                Remember();
            base.OnSave(local, type, global);
        }

        private void Remember()
        {
            MechJebModuleTargetController target = Core?.Target;
            if (target == null)
                return;
            if (target.PositionTargetExists && !(target.Target is Vessel) && target.targetBody != null)
            {
                targetBody = target.targetBody.bodyName;
                targetLatitude = target.targetLatitude;
                targetLongitude = target.targetLongitude;
            }
            else if (target.Target == null)
                targetBody = string.Empty;
        }

        public override string GetName() => Localizer.Format("#LOC_MJTweaks_LD_Title");

        public override string IconName() => "Landing Geny";

        protected override bool IsSpaceCenterUpgradeUnlocked() => Unlock.Unlocks.Landing;

        protected override GUILayoutOption[] WindowOptions() => new[] { GUILayout.Width(380f), GUILayout.Height(150f) };

        protected override void WindowGUI(int windowID)
        {
            InitStyles();
            GUILayout.BeginVertical();
            if (HighLogic.LoadedSceneIsEditor)
                DrawEditor();
            else if (Vessel != null)
                DrawFlight(Vessel);
            GUILayout.EndVertical();
            base.WindowGUI(windowID);
        }

        // ---------------------------------------------------------------- flight

        private void DrawFlight(Vessel vessel)
        {
            CelestialBody body = vessel.mainBody;
            GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_Body"),
                body.atmosphere
                    ? Localizer.Format("#LOC_MJTweaks_LD_BodyAtmo", body.displayName.LocalizeRemoveGender(), (body.atmosphereDepth / 1000).ToString("F0"))
                    : body.displayName.LocalizeRemoveGender());

            LandingPrediction.Snapshot snap = LandingPrediction.Get(vessel);
            if (snap != null && snap.Problem == "#LOC_MJTweaks_LD_NoAtmosphere")
            {
                GUILayout.Label(Localizer.Format(snap.Problem), _wrap);
                return;
            }

            // The target is set here, as in MechJeb's landing guidance; not while the autopilot flies to it.
            LandingAutopilot autopilot = Core.GetComputerModule<LandingAutopilot>();
            LandingTargetView.Draw(Core, vessel, autopilot == null || !autopilot.Enabled, _yellow, _wrap);
            DrawAutopilot(vessel, body);

            GUILayout.Space(6);
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_Prediction"));
            if (snap == null)
                return;
            if (snap.Problem != null)
                GUILayout.Label(Localizer.Format(snap.Problem), _wrap);
            else
                DrawPrediction(body, snap);
            DrawBrake(snap);

            GUILayout.Space(6);
            GUILayout.BeginHorizontal();
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_Check"), GUILayout.ExpandWidth(true));
            if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LD_CheckButton"), GUILayout.ExpandWidth(false)))
            {
                _check = RunCheck(vessel.parts, vessel.ReferenceTransform, body);
                _checkVessel = vessel;
            }
            bool shown = _check != null && _checkVessel == vessel;
            if (shown && GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LD_CheckHide"), GUILayout.ExpandWidth(false)))
            {
                _check = null;
                shown = false;
            }
            GUILayout.EndHorizontal();
            if (shown)
                DrawCheck(_check);
        }

        private void DrawPrediction(CelestialBody body, LandingPrediction.Snapshot snap)
        {
            DescentSim.Result sim = snap.Sim;
            switch (sim.Outcome)
            {
                case DescentSim.Outcome.NoReentry:
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_NoReentry", (sim.PeriapsisAltitude / 1000).ToString("F1"),
                        (body.atmosphereDepth / 1000).ToString("F0")), _wrap);
                    return;
                case DescentSim.Outcome.TimedOut:
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_TimedOut"), _wrap);
                    return;
            }

            if (sim.EntryReached)
                GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_Entry"), Localizer.Format("#LOC_MJTweaks_LD_EntryValue",
                    GuiUtils.TimeToDHMS(sim.EntryTime), sim.EntrySpeed.ToString("F0"), sim.EntryAngle.ToString("F1")));
            GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_Impact"), $"{sim.Latitude:F3}°, {sim.Longitude:F3}°");
            GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_FallTime"), GuiUtils.TimeToDHMS(sim.FlightTime));
            GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_ImpactSpeed"), $"{sim.ImpactSpeed:F0} m/s");

            if (snap.HasTarget)
                DrawMiss(snap.MissDown, snap.MissCross, snap.MissDistance);

            if (sim.GateReached)
                GuiUtils.SimpleLabel(Localizer.Format(snap.HasTarget ? "#LOC_MJTweaks_LD_Gate" : "#LOC_MJTweaks_LD_GateSea",
                        (Settings.LandingGateAltitude / 1000).ToString("0.#")),
                    Localizer.Format("#LOC_MJTweaks_LD_GateSpeeds", sim.GateHorizontalSpeed.ToString("F0"), (-sim.GateVerticalSpeed).ToString("F0")));
            GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_MaxQ"), Localizer.Format("#LOC_MJTweaks_LD_MaxQValue",
                sim.MaxQ.ToString("F1"), (sim.MaxQAltitude / 1000).ToString("F1"), sim.MaxQMach.ToString("F1")));
            GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_MaxG"), Localizer.Format("#LOC_MJTweaks_LD_MaxGValue",
                (sim.MaxDecel / PhysicsGlobals.GravitationalAcceleration).ToString("F1"), (sim.MaxDecelAltitude / 1000).ToString("F1")));
            if (!double.IsNaN(snap.DragModel))
                GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_DragNow"), $"{snap.DragModel:F0} / {snap.DragTailFirst:F0} kN");
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_Cost", sim.ComputeMilliseconds.ToString("F1"), sim.Steps), _wrap);
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_Hint"), _wrap);
        }

        /// <summary>The deorbit autopilot (<see cref="LandingAutopilot"/>): its settings, start/stop, status and plan.</summary>
        private void DrawAutopilot(Vessel vessel, CelestialBody body)
        {
            LandingAutopilot autopilot = Core.GetComputerModule<LandingAutopilot>();
            if (autopilot == null)
                return;
            GUILayout.Space(6);
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LA_Title"));
            bool running = autopilot.Enabled;
            if (!running)
            {
                DeorbitSettings.Load();
                GuiUtils.SimpleTextBox(Localizer.Format("#LOC_MJTweaks_LA_Entry", (DeorbitSettings.EntryAltitudeFor(body) / 1000).ToString("0.#")),
                    DeorbitSettings.EntryAltitude.Typed(), "km", 60f);
                GuiUtils.SimpleTextBox(Localizer.Format("#LOC_MJTweaks_LA_Periapsis", (DeorbitSettings.PeriapsisFor(body) / 1000).ToString("0.#")),
                    DeorbitSettings.Periapsis.Typed(), "km", 60f);
                GuiUtils.SimpleTextBox(Localizer.Format("#LOC_MJTweaks_LA_Overshoot"), DeorbitSettings.Overshoot.Typed(), "km", 60f);
                GuiUtils.SimpleTextBox(Localizer.Format("#LOC_MJTweaks_LA_Roll"), DeorbitSettings.Roll.Typed(), "°", 60f);
                DeorbitSettings.GuideEntry = GUILayout.Toggle(DeorbitSettings.GuideEntry,
                    Localizer.Format("#LOC_MJTweaks_LA_GuideEntry", (BrakePlan.Bottom.Val / 1000).ToString("0.#")));
                if (DeorbitSettings.GuideEntry)
                {
                    GuiUtils.SimpleTextBox(Localizer.Format("#LOC_MJTweaks_LA_EntryOvershoot"), DeorbitSettings.EntryOvershoot.Typed(), "km", 60f);
                    GuiUtils.SimpleTextBox(Localizer.Format("#LOC_MJTweaks_LA_HeatStart"), DeorbitSettings.HeatStart.Typed(), "%", 60f);
                    GuiUtils.SimpleTextBox(Localizer.Format("#LOC_MJTweaks_LA_HeatFull"), DeorbitSettings.HeatFull.Typed(), "%", 60f);
                    DeorbitSettings.ShowAirStart(body);
                    double airStart = DeorbitSettings.AirStartFor(body);
                    GuiUtils.SimpleTextBox(Localizer.Format("#LOC_MJTweaks_LA_AirStart", body.displayName.LocalizeRemoveGender(),
                            airStart > 0 ? Localizer.Format("#LOC_MJTweaks_LA_AirStartKm", (airStart / 1000).ToString("0.#"),
                                DeorbitSettings.AirStartMach.ToString("0.#")) : Localizer.Format("#LOC_MJTweaks_LA_AirStartFinal")),
                        DeorbitSettings.AirStart.Typed(), "km", 60f);
                    DeorbitSettings.GuideFinal = GUILayout.Toggle(DeorbitSettings.GuideFinal, Localizer.Format("#LOC_MJTweaks_LA_GuideFinal"));
                    if (DeorbitSettings.GuideFinal)
                    {
                        DeorbitSettings.Hover = GUILayout.Toggle(DeorbitSettings.Hover, Localizer.Format("#LOC_MJTweaks_LA_Hover"));
                        if (DeorbitSettings.Hover)
                            GuiUtils.SimpleTextBox(Localizer.Format("#LOC_MJTweaks_LA_HoverHeight"), DeorbitSettings.HoverHeight.Typed(), "m", 60f);
                    }
                }
                _showEngines = GUILayout.Toggle(_showEngines, Localizer.Format("#LOC_MJTweaks_LE_Toggle"));
                if (_showEngines)
                    LandingEngines.Draw(vessel, _yellow);
                DrawProfiles(body);
                DeorbitSettings.SaveIfChanged();
                PlaneChoiceView.Draw(vessel, _yellow);
                string reason = LandingAutopilot.CannotStartReason(vessel);
                if (reason != null)
                    GUILayout.Label(reason, _yellow);
                else if (DeorbitPlanner.EntryHopeless)
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LA_WarnWeak"), _yellow);
                if (reason == null && GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LA_Start")))
                    autopilot.Start(this);
            }
            else if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LA_Stop")))
                autopilot.Stop(Localizer.Format("#LOC_MJTweaks_LA_Stopped"), true);

            if (!string.IsNullOrEmpty(autopilot.Status))
                GUILayout.Label(autopilot.Status, autopilot.Failed ? _red : _wrap);
            if (running)
                WarpGuard.WarpHold.Draw();
            if (running && LandingPrediction.GoalLeft(vessel))
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LA_OldGoal"), _yellow);
            if (running && !double.IsNaN(autopilot.NextEventUT))
                GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LA_Next"),
                    GuiUtils.TimeToDHMS(Math.Max(0, autopilot.NextEventUT - Planetarium.GetUniversalTime())));
            DeorbitPlanner.Plan plan = autopilot.Plan;
            if (plan != null && plan.Found)
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LA_PlanInfo", plan.DeltaV.ToString("F1"), (plan.Down / 1000).ToString("F1"),
                    (plan.Cross / 1000).ToString("F1")), _wrap);
        }

        private static bool _showProfiles, _showEngines;
        private static string _profileName = string.Empty;
        private static List<LandingProfiles.Profile> _profiles;
        private static float _profilesUntil;
        private static CelestialBody _profilesBody;

        /// <summary>Landing profiles of this body (decision 10); the own landing points are in the target block.</summary>
        private void DrawProfiles(CelestialBody body)
        {
            _showProfiles = GUILayout.Toggle(_showProfiles, Localizer.Format("#LOC_MJTweaks_LP_Toggle"));
            if (!_showProfiles)
                return;
            if (_profiles == null || _profilesBody != body || Time.unscaledTime >= _profilesUntil)
            {
                _profiles = LandingProfiles.List(body);
                _profilesBody = body;
                _profilesUntil = Time.unscaledTime + 3f;
            }

            string bodyName = body.displayName.LocalizeRemoveGender();
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LP_Profiles", bodyName));
            if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LP_Default")))
                LandingProfiles.LoadDefault(body);
            foreach (LandingProfiles.Profile profile in _profiles)
            {
                GUILayout.BeginHorizontal();
                GUILayout.Label(profile.Name, GUILayout.ExpandWidth(true));
                if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LP_Load"), GUILayout.ExpandWidth(false)))
                {
                    LandingProfiles.Load(profile, body);
                    _profileName = profile.Name;
                }
                if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LP_Delete"), GUILayout.ExpandWidth(false)))
                {
                    LandingProfiles.Delete(profile, body);
                    _profiles = null;
                }
                GUILayout.EndHorizontal();
                if (_profiles == null)
                    break;
            }
            GUILayout.BeginHorizontal();
            _profileName = GUILayout.TextField(_profileName, GUILayout.ExpandWidth(true));
            if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LP_Save"), GUILayout.ExpandWidth(false)) && _profileName.Trim().Length > 0)
            {
                LandingProfiles.Save(_profileName, body);
                _profiles = null;
            }
            GUILayout.EndHorizontal();
        }

        private void DrawMiss(double missDown, double missCross, double distance)
        {
            string down = Localizer.Format(missDown >= 0 ? "#LOC_MJTweaks_LD_Over" : "#LOC_MJTweaks_LD_Short", Distance(Math.Abs(missDown)));
            string cross = Localizer.Format(missCross >= 0 ? "#LOC_MJTweaks_LD_Right" : "#LOC_MJTweaks_LD_Left", Distance(Math.Abs(missCross)));
            GUIStyle style = distance < 1000 ? _green : distance < 20000 ? _yellow : _red;
            GUILayout.BeginHorizontal();
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_Miss"), GUILayout.ExpandWidth(false));
            GUILayout.Label($"{down}, {cross} ({Distance(distance)})", style);
            GUILayout.EndHorizontal();
        }

        /// <summary>The braking plan (<see cref="BrakePlan"/>) and the prediction with it.</summary>
        private void DrawBrake(LandingPrediction.Snapshot snap)
        {
            GUILayout.Space(6);
            BrakePlan.Enabled = GUILayout.Toggle(BrakePlan.Enabled, Localizer.Format("#LOC_MJTweaks_LD_Brake"));
            if (!BrakePlan.Enabled)
                return;
            GuiUtils.SimpleTextBox(Localizer.Format("#LOC_MJTweaks_LD_BrakeFrom"), BrakePlan.Top.Typed(), "km", 60f);
            GuiUtils.SimpleTextBox(Localizer.Format("#LOC_MJTweaks_LD_BrakeTo"), BrakePlan.Bottom.Typed(), "km", 60f);
            GuiUtils.SimpleTextBox(Localizer.Format("#LOC_MJTweaks_LD_BrakeThrottle"), BrakePlan.Throttle.Typed(), "%", 60f);
            BrakePlan.SaveIfChanged();

            DescentSim.Result sim = snap.Braked;
            if (sim == null)
                return;
            if (snap.BrakeEngines == 0)
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_BrakeNoEngines"), _yellow);
            else
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_BrakeEngines", snap.BrakeEngines, snap.BrakeThrust.ToString("F0")), _wrap);
            switch (sim.Outcome)
            {
                case DescentSim.Outcome.NoReentry:
                    return;
                case DescentSim.Outcome.TimedOut:
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_TimedOut"), _wrap);
                    return;
            }

            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_Braked"));
            GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_Impact"), $"{sim.Latitude:F3}°, {sim.Longitude:F3}°");
            GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_FallTime"), GuiUtils.TimeToDHMS(sim.FlightTime));
            GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_ImpactSpeed"), $"{sim.ImpactSpeed:F0} m/s");
            if (snap.HasTarget)
                DrawMiss(snap.BrakedMissDown, snap.BrakedMissCross, snap.BrakedMissDistance);
            if (sim.GateReached)
                GuiUtils.SimpleLabel(Localizer.Format(snap.HasTarget ? "#LOC_MJTweaks_LD_Gate" : "#LOC_MJTweaks_LD_GateSea",
                        (Settings.LandingGateAltitude / 1000).ToString("0.#")),
                    Localizer.Format("#LOC_MJTweaks_LD_GateSpeeds", sim.GateHorizontalSpeed.ToString("F0"), (-sim.GateVerticalSpeed).ToString("F0")));
            GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_MaxQ"), Localizer.Format("#LOC_MJTweaks_LD_MaxQValue",
                sim.MaxQ.ToString("F1"), (sim.MaxQAltitude / 1000).ToString("F1"), sim.MaxQMach.ToString("F1")));
            GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_BrakeBurn"), Localizer.Format("#LOC_MJTweaks_LD_BrakeBurnValue",
                GuiUtils.TimeToDHMS(sim.BrakeTime), sim.BrakeDeltaV.ToString("F0"), sim.BrakeFuel.ToString("F2")));
        }

        // ---------------------------------------------------------------- editor

        private void DrawEditor()
        {
            List<CelestialBody> bodies = FlightGlobals.Bodies?.Where(b => b != null && b.atmosphere).ToList();
            if (bodies == null || bodies.Count == 0)
                return;
            if (_editorBody == null || !bodies.Contains(_editorBody))
                _editorBody = bodies.Contains(FlightGlobals.GetHomeBody()) ? FlightGlobals.GetHomeBody() : bodies[0];

            GUILayout.BeginHorizontal();
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_CheckBody"), GUILayout.ExpandWidth(true));
            int index = bodies.IndexOf(_editorBody);
            if (GUILayout.Button("◀", GUILayout.ExpandWidth(false)))
            {
                _editorBody = bodies[(index + bodies.Count - 1) % bodies.Count];
                _check = null;
            }
            GUILayout.Label(_editorBody.displayName.LocalizeRemoveGender(), GUILayout.ExpandWidth(false));
            if (GUILayout.Button("▶", GUILayout.ExpandWidth(false)))
            {
                _editorBody = bodies[(index + 1) % bodies.Count];
                _check = null;
            }
            GUILayout.EndHorizontal();
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_EditorNose"), _wrap);

            List<Part> parts = EditorLogic.fetch?.ship?.parts;
            Part root = EditorLogic.RootPart;
            if (parts == null || parts.Count == 0 || root == null)
                return;

            GUILayout.Space(6);
            GUILayout.BeginHorizontal();
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_Check"), GUILayout.ExpandWidth(true));
            if (GUILayout.Button(Localizer.Format(_editorCheckHidden ? "#LOC_MJTweaks_LD_CheckShow" : "#LOC_MJTweaks_LD_CheckHide"),
                    GUILayout.ExpandWidth(false)))
            {
                _editorCheckHidden = !_editorCheckHidden;
                _check = null;
            }
            GUILayout.EndHorizontal();
            if (_editorCheckHidden)
                return;

            // Walks every part 30+ times: every few seconds, or right away when parts are added or removed.
            if (_check == null || parts.Count != _editorParts || Time.unscaledTime >= _nextEditorCheck)
            {
                PrepareEditorDrag(parts);
                _check = RunCheck(parts, root.transform, _editorBody);
                _editorParts = parts.Count;
                _nextEditorCheck = Time.unscaledTime + 3f;
            }
            DrawCheck(_check);
        }

        /// <summary>
        /// Drag cubes in the editor: nothing keeps their weights and occlusion up to date there (FlightIntegrator only
        /// runs in flight), so do what the game's own part action window does before showing drag data.
        /// </summary>
        private static void PrepareEditorDrag(List<Part> parts)
        {
            foreach (Part part in parts)
            {
                if (part.DragCubes == null || part.DragCubes.None)
                    continue;
                try
                {
                    part.DragCubes.ForceUpdate(true, true);
                    part.DragCubes.SetDragWeights();
                    part.DragCubes.SetPartOcclusion();
                }
                catch (Exception)
                {
                    // A part without drag cube data yet: the check takes it as it is.
                }
            }
        }

        // ---------------------------------------------------------------- check

        private static bool _loggedCheckFailure;

        /// <summary>The check, or a single red line when it throws (logged once per session).</summary>
        private static LandingCheck RunCheck(IList<Part> parts, Transform reference, CelestialBody body)
        {
            try
            {
                // The vessel as it comes down: panels and radiators folded.
                using (new RetractedDeployables(parts))
                    return LandingCheck.Compute(parts, reference, body);
            }
            catch (Exception e)
            {
                if (!_loggedCheckFailure)
                    Log.Warning($"landing check failed: {e}");
                _loggedCheckFailure = true;
                var failed = new LandingCheck();
                failed.Lines.Add(new CheckLine(CheckVerdict.Bad, Localizer.Format("#LOC_MJTweaks_LD_CheckFailed")));
                failed.Overall = CheckVerdict.Bad;
                return failed;
            }
        }

        private void DrawCheck(LandingCheck check)
        {
            string overall = check.Overall == CheckVerdict.Bad ? "#LOC_MJTweaks_LD_CheckBad"
                : check.Overall == CheckVerdict.Warning ? "#LOC_MJTweaks_LD_CheckWarn"
                : "#LOC_MJTweaks_LD_CheckOk";
            GUILayout.Label(Localizer.Format(overall), StyleOf(check.Overall));
            foreach (CheckLine line in check.Lines)
                GUILayout.Label("• " + line.Text, StyleOf(line.Verdict));
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_CheckCost", check.Milliseconds.ToString("F0")), _wrap);
        }

        private static GUIStyle StyleOf(CheckVerdict verdict)
        {
            switch (verdict)
            {
                case CheckVerdict.Ok: return _green;
                case CheckVerdict.Warning: return _yellow;
                case CheckVerdict.Bad: return _red;
                default: return _wrap;
            }
        }

        private static string Distance(double metres) => metres < 1000 ? $"{metres:F0} m" : $"{metres / 1000:F2} km";

        private static void InitStyles()
        {
            if (_red != null)
                return;
            _red = new GUIStyle(GUI.skin.label) { wordWrap = true, normal = { textColor = new Color(1f, 0.35f, 0.3f) } };
            _yellow = new GUIStyle(GUI.skin.label) { wordWrap = true, normal = { textColor = new Color(1f, 0.85f, 0.3f) } };
            _green = new GUIStyle(GUI.skin.label) { wordWrap = true, normal = { textColor = new Color(0.4f, 1f, 0.4f) } };
            _wrap = new GUIStyle(GUI.skin.label) { wordWrap = true };
        }
    }
}
