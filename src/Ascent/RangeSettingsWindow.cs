using KSP.Localization;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Ascent
{
    /// <summary>
    /// Settings of one altitude range, opened from the ranges list in the ascent path editor. Hidden from MechJeb's
    /// window list. Laid out like MechJeb's Ascent Settings, with MechJeb's own labels and text boxes.
    /// </summary>
    public class RangeSettingsWindow : DisplayModule
    {
        private static int _index = -1;

        public RangeSettingsWindow(MechJebCore core) : base(core)
        {
            Hidden = true;
        }

        public static void Open(MechJebCore core, int index)
        {
            _index = index;
            RangeSettingsWindow window = core.GetComputerModule<RangeSettingsWindow>();
            if (window != null)
                window.Enabled = true;
        }

        /// <summary>A range was removed: close the window if it showed that one, shift the index otherwise.</summary>
        public static void Closed(int index)
        {
            if (_index == index)
                _index = -1;
            else if (_index > index)
                _index--;
        }

        public override string GetName()
        {
            if (_index < 0 || _index >= AscentRanges.Ranges.Count)
                return Localizer.Format("#LOC_MJTweaks_AR_WindowTitle0");
            AscentRanges.Bounds(Core, _index, out double bottom, out double top);
            return Localizer.Format("#LOC_MJTweaks_AR_WindowTitle", _index + 1, (bottom / 1000).ToString("0.##"), (top / 1000).ToString("0.##"));
        }

        public override string IconName() => "Ascent Range Settings";

        protected override GUILayoutOption[] WindowOptions() => new[] { GUILayout.Width(300f), GUILayout.Height(30f) };

        protected override void WindowGUI(int windowID)
        {
            GUILayout.BeginVertical();
            if (_index < 0 || _index >= AscentRanges.Ranges.Count)
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_AR_NoRange"));
            else
            {
                RangeSettings s = AscentRanges.Ranges[_index].Settings;
                string before = s.Signature();
                DrawSettings(s, _index == 0);
                DrawEngines(s, Vessel);
                if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_AR_TakeCurrent")))
                {
                    RangeSettings taken = RangeRunner.Running && RangeRunner.Defaults != null
                        ? RangeRunner.Defaults.Clone()
                        : RangeSettings.Capture(Core);
                    // MechJeb has no engine settings: the range keeps its own.
                    foreach (EngineChoice c in s.Engines.Values)
                        taken.Engines[c.Key] = c;
                    AscentRanges.Ranges[_index].Settings = taken;
                }
                if (AscentRanges.Ranges[_index].Settings.Signature() != before)
                    AscentRanges.Changed();
                if (RangeRunner.CurrentIndex == _index)
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_AR_ActiveNow"), GuiUtils.GreenLabel);
            }
            GUILayout.EndVertical();
            AscentRanges.SaveIfDirty();
            base.WindowGUI(windowID);
        }

        private static void DrawSettings(RangeSettings s, bool vertical)
        {
            CachedLocalizer l = CachedLocalizer.Instance;
            GUILayout.BeginVertical(GUI.skin.box);
            s.PreventEngineOverheats = GUILayout.Toggle(s.PreventEngineOverheats, l.MechJebAscentCheckbox12);
            s.PartOverheatGuard = GUILayout.Toggle(s.PartOverheatGuard, Localizer.Format("#LOC_MJTweaks_OG_Toggle"));
            GuiUtils.ToggledTextBox(ref s.LimitQ, l.MechJebAscentCheckbox11, s.MaxQ.Typed(), "pa", null, 80f);
            GuiUtils.ToggledTextBox(ref s.LimitAcceleration, l.MechJebAscentCheckbox16, s.MaxAcceleration.Typed(), "m/s²", null, 30f);
            GuiUtils.ToggledTextBox(ref s.LimitThrottle, l.MechJebAscentCheckbox17, s.MaxThrottle.Typed(), "%", null, 30f);
            GuiUtils.ToggledTextBox(ref s.MinThrottleOn, l.MechJebAscentCheckbox18, s.MinThrottle.Typed(), "%", null, 30f);
            GUILayout.BeginHorizontal();
            s.Electric = GUILayout.Toggle(s.Electric, l.MechJebAscentCheckbox20, GUILayout.Width(110f));
            GuiUtils.SimpleTextField(s.ElectricLo.Typed(), 30f);
            GUILayout.Label("% Hi", GUILayout.ExpandWidth(false));
            GuiUtils.SimpleTextField(s.ElectricHi.Typed(), 30f);
            GUILayout.Label("%", GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();

            s.ForceRoll = GUILayout.Toggle(s.ForceRoll, l.MechJebAscentCheckbox2);
            if (s.ForceRoll)
            {
                GUILayout.BeginHorizontal();
                GUILayout.Space(15f);
                if (vertical)
                {
                    GuiUtils.SimpleTextBox(l.MechJebAscentLabel22 + ": ", s.VerticalRoll.Typed(), "º", 30f);
                    GuiUtils.SimpleTextBox("Alt: ", s.RollAltitude.Typed(), "m", 30f);
                }
                else
                    GuiUtils.SimpleTextBox(l.MechJebAscentLabel23 + ": ", s.TurnRoll.Typed(), "º", 30f);
                GUILayout.EndHorizontal();
            }

            GuiUtils.ToggledTextBox(ref s.LimitAoA, l.MechJebAscentCheckbox3, s.MaxAoA.Typed(), "º", null, 30f);
            if (s.LimitAoA)
            {
                GUILayout.BeginHorizontal();
                GUILayout.Space(25f);
                GuiUtils.SimpleTextBox(l.MechJebAscentLabel24, s.AoAFadeout.Typed(), "Pa", 50f);
                GUILayout.EndHorizontal();
            }

            GUILayout.BeginHorizontal();
            s.CorrectiveSteering = GUILayout.Toggle(s.CorrectiveSteering, l.MechJebAscentCheckbox4, GUILayout.ExpandWidth(false));
            if (s.CorrectiveSteering)
                GuiUtils.SimpleTextBox(l.MechJebAscentLabel25, s.CorrectiveGain.Typed(), null, 40f, null, false);
            GUILayout.EndHorizontal();

            s.Autostage = GUILayout.Toggle(s.Autostage, l.MechJebAscentCheckbox5);
            GUILayout.EndVertical();
        }

        private static string[] _runLabels, _runLabelsSolid;

        /// <summary>Engine groups of the vessel: run state and propellant mode for this range; choices for groups this vessel lacks in red.</summary>
        private static void DrawEngines(RangeSettings s, Vessel vessel)
        {
            if (_runLabels == null)
                _runLabels = new[]
                {
                    Localizer.Format("#LOC_MJTweaks_EG_Keep"), Localizer.Format("#LOC_MJTweaks_EG_On"), Localizer.Format("#LOC_MJTweaks_EG_Off")
                };

            if (_runLabelsSolid == null)
                _runLabelsSolid = new[] { _runLabels[0], _runLabels[1] };

            GUILayout.BeginVertical(GUI.skin.box);
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_EG_Title"));
            System.Collections.Generic.List<EngineGroup> groups = EngineGroups.Of(vessel);
            if (groups.Count == 0)
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_EG_None"));

            foreach (EngineGroup group in groups)
            {
                s.Engines.TryGetValue(group.Key, out EngineChoice choice);
                EngineRun run = choice?.Run ?? EngineRun.Keep;
                string mode = choice?.Mode;

                GUILayout.Label(group.Label);
                GUILayout.BeginHorizontal();
                GUILayout.Space(10f);
                // «off» is the last label: not offered for solid fuel
                var newRun = (EngineRun)GUILayout.Toolbar(!group.CanStop && run == EngineRun.Off ? (int)EngineRun.Keep : (int)run, group.CanStop ? _runLabels : _runLabelsSolid);
                GUILayout.EndHorizontal();
                if (!group.CanStop)
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_EG_NoStop"));
                else if (!group.CanRelight && newRun == EngineRun.Off)
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_EG_NoRelight"), GuiUtils.YellowLabel);

                string newMode = mode;
                if (group.Modes.Count > 0)
                {
                    GUILayout.BeginHorizontal();
                    GUILayout.Space(10f);
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_EG_Mode"), GUILayout.ExpandWidth(false));
                    bool fits = mode == null || group.Modes.Contains(mode);
                    // One button cycles through "keep" and the modes this vessel can use.
                    if (GUILayout.Button(group.ModeLabel(mode), fits ? GUI.skin.button : GuiUtils.RedLabel))
                    {
                        int at = mode == null ? -1 : group.Modes.IndexOf(mode);
                        newMode = at + 1 < group.Modes.Count ? group.Modes[at + 1] : null;
                    }
                    GUILayout.EndHorizontal();
                }

                if (newRun != run || newMode != mode)
                {
                    if (choice == null)
                        s.Engines[group.Key] = choice = new EngineChoice { Key = group.Key, Title = group.Label };
                    choice.Run = newRun;
                    choice.Mode = newMode;
                    if (!choice.DoesSomething)
                        s.Engines.Remove(group.Key);
                }
            }

            // Choices made for engine groups this vessel does not have.
            foreach (EngineChoice c in new System.Collections.Generic.List<EngineChoice>(s.Engines.Values))
            {
                string problem = EngineGroups.ProblemOf(c, groups);
                if (problem == null || groups.Exists(g => g.Key == c.Key))
                    continue;
                GUILayout.BeginHorizontal();
                GUILayout.Label(problem, GuiUtils.RedLabel);
                if (GUILayout.Button("×", GUILayout.ExpandWidth(false)))
                    s.Engines.Remove(c.Key);
                GUILayout.EndHorizontal();
            }
            GUILayout.EndVertical();
        }
    }
}
