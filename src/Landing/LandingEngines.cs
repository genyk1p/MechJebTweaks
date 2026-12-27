using System.Collections.Generic;
using System.Linq;
using KSP.Localization;
using MechJebTweaks.Ascent;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// One engine group in the landing profile's two parts (decision 3): it runs in the vacuum part (above the air
    /// start altitude, <see cref="DeorbitSettings.AirStartFor"/>) and/or the atmosphere part (below it), in the mode
    /// chosen for that part (null: as it is).
    /// </summary>
    internal class LandingEngineChoice
    {
        public string Key, Title;
        public bool Vacuum, Atmosphere;
        public string VacuumMode, AtmosphereMode;

        public bool DoesSomething => Vacuum || Atmosphere;

        public string ModeIn(bool atmosphere) => atmosphere ? AtmosphereMode : VacuumMode;
    }

    /// <summary>
    /// The engines of the two parts of a landing, chosen by the player in the profile (2026-10-21: "the autopilot does
    /// not have to work every case out: the player picks the engines and modes for both parts"). Either part may be
    /// rockets or air-breathers. Nothing chosen: the autopilot's own split (rockets along the axis in vacuum,
    /// air-breathers in the air). Groups are known by <see cref="EngineGroup.Key"/>, as in the ascent ranges.
    /// </summary>
    internal static class LandingEngines
    {
        public static readonly Dictionary<string, LandingEngineChoice> Choices = new Dictionary<string, LandingEngineChoice>();

        /// <summary>
        /// The parts of the groups chosen, by the key the group had when the autopilot started: the key has the number of engines in it, and after one of four has blown up the
        /// other three are a group of another key, chosen for nothing.
        /// </summary>
        private static readonly Dictionary<Part, string> Held = new Dictionary<Part, string>();

        /// <summary>The autopilot starts: the choices hold for the parts they are of now.</summary>
        public static void Hold(Vessel vessel)
        {
            Held.Clear();
            foreach (EngineGroup group in EngineGroups.Of(vessel))
                if (Choices.ContainsKey(group.Key))
                    foreach (Part part in group.Parts)
                        Held[part] = group.Key;
        }

        public static void LetGo() => Held.Clear();

        private static LandingEngineChoice ChoiceOf(EngineGroup group)
        {
            foreach (Part part in group.Parts)
                if (Held.TryGetValue(part, out string key))
                    return Choices.TryGetValue(key, out LandingEngineChoice held) ? held : null;
            return Choices.TryGetValue(group.Key, out LandingEngineChoice c) ? c : null;
        }

        /// <summary>The player chose engines (kept with the deorbit settings, read on first use).</summary>
        public static bool Chosen
        {
            get
            {
                DeorbitSettings.Load();
                return Choices.Values.Any(c => c.DoesSomething);
            }
        }

        public static string Describe()
        {
            if (!Chosen)
                return "engines auto";
            string Part(bool atmosphere) =>
                string.Join(" + ", Choices.Values.Where(c => atmosphere ? c.Atmosphere : c.Vacuum).OrderBy(c => c.Key)
                    .Select(c => c.Title + (c.ModeIn(atmosphere) != null ? $" [{c.ModeIn(atmosphere)}]" : "")));
            return $"engines: vacuum {Part(false)}; atmosphere {Part(true)}";
        }

        public static void WriteTo(ConfigNode node)
        {
            foreach (LandingEngineChoice c in Choices.Values.Where(c => c.DoesSomething).OrderBy(c => c.Key))
            {
                ConfigNode e = node.AddNode("LANDING_ENGINE");
                e.AddValue("key", c.Key);
                e.AddValue("title", c.Title);
                e.AddValue("vacuum", c.Vacuum);
                if (c.VacuumMode != null)
                    e.AddValue("vacuumMode", c.VacuumMode);
                e.AddValue("atmosphere", c.Atmosphere);
                if (c.AtmosphereMode != null)
                    e.AddValue("atmosphereMode", c.AtmosphereMode);
            }
        }

        /// <summary>Replaces the choices with the node's (none in it: the automatic split).</summary>
        public static void ReadFrom(ConfigNode node)
        {
            Choices.Clear();
            foreach (ConfigNode e in node.GetNodes("LANDING_ENGINE"))
            {
                string key = e.GetValue("key");
                if (string.IsNullOrEmpty(key))
                    continue;
                var c = new LandingEngineChoice
                {
                    Key = key,
                    Title = e.GetValue("title") ?? key,
                    VacuumMode = e.GetValue("vacuumMode"),
                    AtmosphereMode = e.GetValue("atmosphereMode")
                };
                e.TryGetValue("vacuum", ref c.Vacuum);
                e.TryGetValue("atmosphere", ref c.Atmosphere);
                if (c.DoesSomething)
                    Choices[key] = c;
            }
        }

        /// <summary>What in the choices does not fit this vessel (localized), empty if all does.</summary>
        public static List<string> Problems(Vessel vessel)
        {
            var problems = new List<string>();
            if (!Chosen)
                return problems;
            List<EngineGroup> groups = EngineGroups.Of(vessel);
            foreach (LandingEngineChoice c in Choices.Values.Where(c => c.DoesSomething))
            {
                EngineGroup group = groups.FirstOrDefault(g => g.Key == c.Key);
                if (group == null)
                    problems.Add(Localizer.Format("#LOC_MJTweaks_EG_NoGroup", c.Title));
                else
                    foreach (string mode in new[] { c.Vacuum ? c.VacuumMode : null, c.Atmosphere ? c.AtmosphereMode : null })
                        if (mode != null && !group.Modes.Contains(mode))
                            problems.Add(Localizer.Format("#LOC_MJTweaks_EG_NoMode", group.Label, group.ModeLabel(mode)));
            }
            if (!Choices.Values.Any(c => c.Vacuum))
                problems.Add(Localizer.Format("#LOC_MJTweaks_LE_NoVacuum"));
            return problems;
        }

        /// <summary>The vessel's groups of one part, with their choices.</summary>
        public static List<KeyValuePair<EngineGroup, LandingEngineChoice>> Groups(Vessel vessel, bool atmosphere)
        {
            var list = new List<KeyValuePair<EngineGroup, LandingEngineChoice>>();
            foreach (EngineGroup group in EngineGroups.Of(vessel))
                if (ChoiceOf(group) is LandingEngineChoice c && (atmosphere ? c.Atmosphere : c.Vacuum))
                    list.Add(new KeyValuePair<EngineGroup, LandingEngineChoice>(group, c));
            return list;
        }

        /// <summary>Parts of the vacuum part's engines; null when nothing is chosen (the automatic split).</summary>
        public static HashSet<Part> VacuumParts(Vessel vessel)
        {
            if (vessel == null || !Chosen)
                return null;
            return new HashSet<Part>(Groups(vessel, false).SelectMany(p => p.Key.Parts));
        }

        /// <summary>
        /// Engines of one part (atmosphere: every group chosen for it; vacuum: only those not in the atmosphere part
        /// too — they are the ones the atmosphere part takes over from).
        /// </summary>
        public static List<ModuleEngines> Engines(Vessel vessel, bool atmosphere)
        {
            var list = new List<ModuleEngines>();
            foreach (KeyValuePair<EngineGroup, LandingEngineChoice> pair in Groups(vessel, atmosphere))
            {
                if (!atmosphere && pair.Value.Atmosphere)
                    continue;
                foreach (Part part in pair.Key.Parts)
                    foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                        if (engine.isEnabled)
                            list.Add(engine);
            }
            return list;
        }

        /// <summary>The start of the landing: the vacuum part's groups in their modes and running, every other engine off.</summary>
        public static void StartVacuum(Vessel vessel)
        {
            foreach (EngineGroup group in EngineGroups.Of(vessel))
            {
                LandingEngineChoice c = ChoiceOf(group);
                bool on = c != null && c.Vacuum;
                if (on && c.VacuumMode != null && c.VacuumMode != EngineGroups.CurrentMode(group))
                    EngineGroups.SwitchMode(group, c.VacuumMode, "landing vacuum part");
                if (on || group.Parts.Exists(p => p.FindModulesImplementing<ModuleEngines>().Exists(e => e.isEnabled && e.EngineIgnited && e.allowShutdown)))
                    EngineGroups.Run(group, on, "landing vacuum part");
            }
        }

        /// <summary>Below the air start altitude: the atmosphere part's groups in their modes and running (the vacuum part stays on till it takes over).</summary>
        public static void StartAtmosphere(Vessel vessel)
        {
            foreach (KeyValuePair<EngineGroup, LandingEngineChoice> pair in Groups(vessel, true))
            {
                string mode = pair.Value.AtmosphereMode;
                if (mode != null && mode != EngineGroups.CurrentMode(pair.Key))
                    EngineGroups.SwitchMode(pair.Key, mode, "landing atmosphere part");
                EngineGroups.Run(pair.Key, true, "landing atmosphere part");
            }
        }

        // ---------------------------------------------------------------- the window

        private static string[] _onOff;

        /// <summary>Every engine group of the vessel: in the vacuum part / the atmosphere part, and the mode in each.</summary>
        public static void Draw(Vessel vessel, GUIStyle warning)
        {
            if (_onOff == null)
                _onOff = new[] { Localizer.Format("#LOC_MJTweaks_LE_Off"), Localizer.Format("#LOC_MJTweaks_LE_On") };
            GUILayout.BeginVertical(GUI.skin.box);
            GUILayout.Label(Localizer.Format(Chosen ? "#LOC_MJTweaks_LE_Title" : "#LOC_MJTweaks_LE_Auto"), GUILayout.ExpandWidth(true));
            List<EngineGroup> groups = EngineGroups.Of(vessel);
            if (groups.Count == 0)
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_EG_None"));
            foreach (EngineGroup group in groups)
            {
                Choices.TryGetValue(group.Key, out LandingEngineChoice choice);
                var edited = new LandingEngineChoice
                {
                    Key = group.Key,
                    Title = group.Label,
                    Vacuum = choice?.Vacuum ?? false,
                    Atmosphere = choice?.Atmosphere ?? false,
                    VacuumMode = choice?.VacuumMode,
                    AtmosphereMode = choice?.AtmosphereMode
                };
                GUILayout.Label(group.Label);
                edited.Vacuum = DrawPart(group, "#LOC_MJTweaks_LE_Vacuum", edited.Vacuum, ref edited.VacuumMode);
                edited.Atmosphere = DrawPart(group, "#LOC_MJTweaks_LE_Atmosphere", edited.Atmosphere, ref edited.AtmosphereMode);
                if (choice == null ? edited.DoesSomething
                        : edited.Vacuum != choice.Vacuum || edited.Atmosphere != choice.Atmosphere
                          || edited.VacuumMode != choice.VacuumMode || edited.AtmosphereMode != choice.AtmosphereMode)
                {
                    if (edited.DoesSomething)
                        Choices[group.Key] = edited;
                    else
                        Choices.Remove(group.Key);
                }
            }
            // Choices for groups this vessel does not have.
            foreach (LandingEngineChoice c in Choices.Values.ToList())
            {
                if (groups.Exists(g => g.Key == c.Key))
                    continue;
                GUILayout.BeginHorizontal();
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_EG_NoGroup", c.Title), GuiUtils.RedLabel);
                if (GUILayout.Button("×", GUILayout.ExpandWidth(false)))
                    Choices.Remove(c.Key);
                GUILayout.EndHorizontal();
            }
            if (Chosen)
                foreach (string problem in Problems(vessel))
                    GUILayout.Label(problem, warning);
            GUILayout.EndVertical();
        }

        /// <summary>One part's line of a group: off/on and the mode button (cycles "as it is" and the modes the vessel can use).</summary>
        private static bool DrawPart(EngineGroup group, string label, bool on, ref string mode)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Space(10f);
            GUILayout.Label(Localizer.Format(label), GUILayout.Width(90f));
            on = GUILayout.Toolbar(on ? 1 : 0, _onOff, GUILayout.Width(110f)) == 1;
            if (on && group.Modes.Count > 0)
            {
                bool fits = mode == null || group.Modes.Contains(mode);
                if (GUILayout.Button(group.ModeLabel(mode), fits ? GUI.skin.button : GuiUtils.RedLabel))
                {
                    int at = mode == null ? -1 : group.Modes.IndexOf(mode);
                    mode = at + 1 < group.Modes.Count ? group.Modes[at + 1] : null;
                }
            }
            GUILayout.EndHorizontal();
            return on;
        }
    }
}
