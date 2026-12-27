using System;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using System.Reflection.Emit;
using HarmonyLib;
using KSP.Localization;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Ascent
{
    /// <summary>One altitude range: its own ascent settings up to its top (the first range ends where the turn starts).</summary>
    internal class AscentRange
    {
        /// <summary>Top altitude above the surface, m (shown in km). Not used for the vertical range.</summary>
        public readonly EditableDoubleMult Top = new EditableDoubleMult(20000.0, 1000.0);
        public RangeSettings Settings;
    }

    /// <summary>
    /// Altitude ranges for MechJeb's classic ascent. Range 1 runs from the pad to the start of the turn; range N
    /// from the top of range N−1 to its own top; above the last one MechJeb's own settings apply. While the ranges
    /// are on and the ascent autopilot flies, the settings of the range the vessel is in are put into MechJeb, and
    /// MechJeb's own settings are put back above the last range and when the autopilot stops.
    ///
    /// With the ranges on, the turn starts by altitude only (MechJeb's "or speed" condition is switched off), so the
    /// top of range 1 is known in advance. A range whose top is not above the previous range's top is removed, the
    /// next one taking its place — when the turn start moves up or a top is lowered under the next one.
    ///
    /// The ranges are shared by every vessel (kept in PluginData like the other ascent choices of this mod) and go
    /// into ascent profiles.
    /// </summary>
    internal static class AscentRanges
    {
        private const string HarmonyId = "MechJebTweaks.AscentRanges";
        public const string NodeName = "RANGES";
        public const double NewRangeHeight = 10000;

        public static bool Enabled;
        public static readonly List<AscentRange> Ranges = new List<AscentRange>();

        /// <summary>Changed on every edit; the runner re-applies the current range when it changes.</summary>
        public static int Version;

        private static bool _loaded;
        private static bool _dirty;
        private static float _dirtySince;

        private static string FilePath =>
            Path.Combine(KSPUtil.ApplicationRootPath, "GameData", "MechJebTweaks", "PluginData", "AscentRanges.cfg");

        // ---------------------------------------------------------------- the list

        public static void EnsureLoaded()
        {
            if (_loaded)
                return;
            _loaded = true;
            try
            {
                if (File.Exists(FilePath))
                {
                    ConfigNode node = ConfigNode.Load(FilePath)?.GetNode(NodeName);
                    if (node != null)
                        LoadFrom(node);
                }
            }
            catch (Exception e)
            {
                Log.Warning($"ascent ranges: cannot read {FilePath}: {e.Message}");
            }
        }

        public static void SaveTo(ConfigNode node)
        {
            EnsureLoaded();
            node.AddValue("enabled", Enabled);
            foreach (AscentRange range in Ranges)
            {
                ConfigNode r = node.AddNode("RANGE");
                r.AddValue("top", range.Top.Val);
                range.Settings.Save(r.AddNode("SETTINGS"));
            }
        }

        public static void LoadFrom(ConfigNode node)
        {
            _loaded = true;
            RangesGui.ForgetPath();   // another list, not an edit of this one
            Ranges.Clear();
            Enabled = false;
            node.TryGetValue("enabled", ref Enabled);
            foreach (ConfigNode r in node.GetNodes("RANGE"))
            {
                var range = new AscentRange { Settings = RangeSettings.Load(r.GetNode("SETTINGS") ?? new ConfigNode()) };
                double top = range.Top.Val;
                if (r.TryGetValue("top", ref top))
                    range.Top.Val = top;
                Ranges.Add(range);
            }
            Changed();
        }

        /// <summary>Marks an edit: the runner re-applies, the file is written a moment later.</summary>
        public static void Changed()
        {
            Version++;
            _dirty = true;
            _dirtySince = Time.realtimeSinceStartup;
        }

        /// <summary>Writes the file once edits stop for a second (text boxes change on every key).</summary>
        public static void SaveIfDirty(bool now = false)
        {
            if (!_dirty || (!now && Time.realtimeSinceStartup - _dirtySince < 1f))
                return;
            _dirty = false;
            try
            {
                Directory.CreateDirectory(Path.GetDirectoryName(FilePath));
                var file = new ConfigNode();
                SaveTo(file.AddNode(NodeName));
                file.Save(FilePath);
            }
            catch (Exception e)
            {
                Log.Warning($"ascent ranges: cannot write {FilePath}: {e.Message}");
            }
        }

        /// <summary>Range 1 must exist while the ranges are on; it starts as a copy of MechJeb's settings.</summary>
        public static void EnsureVertical(MechJebCore core)
        {
            if (Ranges.Count == 0)
            {
                Ranges.Add(new AscentRange { Settings = RangeSettings.Capture(core) });
                Changed();
            }
        }

        public static void Add(MechJebCore core)
        {
            EnsureVertical(core);
            double below = Ranges.Count == 1 ? VerticalEnd(core) : Ranges[Ranges.Count - 1].Top.Val;
            var range = new AscentRange { Settings = RangeSettings.Capture(core) };
            range.Top.Val = Math.Round((below + NewRangeHeight) / 1000.0) * 1000.0;
            Ranges.Add(range);
            Changed();
            Log.Info($"ascent ranges: added range {Ranges.Count} up to {range.Top.Val / 1000:F1} km");
        }

        public static void Remove(int index)
        {
            if (index <= 0 || index >= Ranges.Count)
                return;
            Ranges.RemoveAt(index);
            Changed();
            Log.Info($"ascent ranges: removed range {index + 1}");
        }

        /// <summary>
        /// Removes every range whose top is not above the previous range's top, starting with the turn start as the
        /// top of range 1, and checks again down the list. Returns how many were removed.
        /// </summary>
        public static int Normalize(MechJebCore core)
        {
            int removed = 0;
            double previous = VerticalEnd(core);
            for (int i = 1; i < Ranges.Count;)
            {
                if (Ranges[i].Top.Val <= previous)
                {
                    Log.Info($"ascent ranges: range {i + 1} (up to {Ranges[i].Top.Val / 1000:F1} km) is under {previous / 1000:F1} km, removed");
                    Ranges.RemoveAt(i);
                    removed++;
                    continue;
                }
                previous = Ranges[i].Top.Val;
                i++;
            }
            if (removed > 0)
                Changed();
            return removed;
        }

        /// <summary>Where MechJeb's classic ascent ends the vertical climb, m above the surface.</summary>
        public static double VerticalEnd(MechJebCore core)
        {
            MechJebModuleAscentClassicAutopilot classic = core.GetComputerModule<MechJebModuleAscentClassicAutopilot>();
            return classic != null ? classic.VerticalAscentEnd() : 0;
        }

        /// <summary>Bottom and top of a range, m.</summary>
        public static void Bounds(MechJebCore core, int index, out double bottom, out double top)
        {
            double vertical = VerticalEnd(core);
            bottom = index == 0 ? 0 : index == 1 ? vertical : Math.Max(vertical, Ranges[index - 1].Top.Val);
            top = index == 0 ? vertical : Ranges[index].Top.Val;
        }

        /// <summary>The range for an altitude above the surface, −1 above the last one.</summary>
        public static int IndexAt(MechJebCore core, double altitude)
        {
            if (Ranges.Count == 0)
                return -1;
            if (altitude < VerticalEnd(core))
                return 0;
            for (int i = 1; i < Ranges.Count; i++)
                if (altitude < Ranges[i].Top.Val)
                    return i;
            return -1;
        }

        // ---------------------------------------------------------------- Harmony

        public static void Apply()
        {
            var harmony = new Harmony(HarmonyId);
            try
            {
                harmony.Patch(AccessTools.Method(typeof(MechJebModuleAscentClassicAutopilot), "SpeedAscentEnd"),
                    prefix: new HarmonyMethod(typeof(AscentRanges), nameof(SpeedAscentEndPrefix)));
                Log.Info("ascent ranges: patched MechJebModuleAscentClassicAutopilot.SpeedAscentEnd (turn by altitude only)");
            }
            catch (Exception e)
            {
                Log.Error($"ascent ranges not installed, this MechJeb version is not supported: {e}");
                return;
            }
            try
            {
                // Inside the window's layout group: drawn after base.WindowGUI (GUI.DragWindow) it would get no clicks.
                harmony.Patch(AccessTools.Method(typeof(MechJebModuleAscentClassicPathMenu), "WindowGUI", new[] { typeof(int) }),
                    transpiler: new HarmonyMethod(typeof(AscentRanges), nameof(PathMenuTranspiler)));
                harmony.Patch(AccessTools.Method(typeof(MechJebModuleAscentClassicPathMenu), "DrawnPath"),
                    prefix: new HarmonyMethod(typeof(RangesGui), nameof(RangesGui.DrawBands)));
                Log.Info("ascent ranges: list and bands added to MechJebModuleAscentClassicPathMenu");
            }
            catch (Exception e)
            {
                Log.Warning($"ascent ranges: no list in the ascent path editor: {(e.InnerException ?? e).Message}");
            }
            try
            {
                harmony.Patch(AccessTools.Method(typeof(ComputerModule), nameof(ComputerModule.OnSave)),
                    prefix: new HarmonyMethod(typeof(RangeRunner), nameof(RangeRunner.BeforeSave)),
                    finalizer: new HarmonyMethod(typeof(RangeRunner), nameof(RangeRunner.AfterSave)));
                Log.Info("ascent ranges: patched ComputerModule.OnSave (MechJeb writes the player's own settings, not a range's)");
            }
            catch (Exception e)
            {
                Log.Error($"ascent ranges: a vessel lost in its ascent leaves the settings of a range to every vessel: {(e.InnerException ?? e).Message}");
            }
        }

        /// <summary>Calls <see cref="RangesGui.DrawList"/> right before the window's last GUILayout.EndVertical().</summary>
        private static IEnumerable<CodeInstruction> PathMenuTranspiler(IEnumerable<CodeInstruction> instructions)
        {
            MethodInfo endVertical = AccessTools.Method(typeof(GUILayout), nameof(GUILayout.EndVertical));
            var list = new List<CodeInstruction>(instructions);
            int end = list.FindLastIndex(i => i.Calls(endVertical));
            if (end < 0)
            {
                Log.Warning("ascent ranges: no GUILayout.EndVertical in the path editor, no list there");
                return list;
            }
            // Labels on the EndVertical call move to the inserted first instruction, so jumps still land before it.
            var load = new CodeInstruction(OpCodes.Ldarg_0);
            load.MoveLabelsFrom(list[end]);
            list.InsertRange(end, new[]
            {
                load,
                new CodeInstruction(OpCodes.Call, AccessTools.Method(typeof(RangesGui), nameof(RangesGui.DrawList)))
            });
            return list;
        }

        /// <summary>With the ranges on the vertical climb ends by altitude only.</summary>
        private static bool SpeedAscentEndPrefix(ref double __result)
        {
            EnsureLoaded();
            if (!Enabled)
                return true;
            __result = double.MaxValue;
            return false;
        }
    }

    /// <summary>
    /// Puts the current range's settings into MechJeb while the ascent autopilot flies, and MechJeb's own settings
    /// back afterwards. Called every physics frame for the active vessel.
    /// </summary>
    internal static class RangeRunner
    {
        private const int NotRunning = int.MinValue;

        private static MechJebCore _core;
        private static RangeSettings _defaults;
        private static int _applied = NotRunning;
        private static int _appliedVersion;
        private static int _enginesPending = -1;
        /// <summary>What went into MechJeb last: a value that differs from it since is the player's change.</summary>
        private static RangeSettings _put;
        /// <summary>Ticks till the range is put in once more: on a return to the vessel MechJeb reads its files over it in the same tick.</summary>
        private static int _again;
        private const int AgainTicks = 5;
        private static bool _stagedOnGround;

        private static bool AnyEngineLit(Vessel vessel)
        {
            foreach (Part part in vessel.parts)
                foreach (PartModule module in part.Modules)
                    if (module is ModuleEngines engine && engine.EngineIgnited)
                        return true;
            return false;
        }

        /// <summary>From GameEvents.onStageActivate: staging on the pad while a range waits to set its engines.</summary>
        public static void OnStage(int stage)
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            if (!Running || _enginesPending < 0 || vessel == null)
                return;
            if (vessel.situation == Vessel.Situations.PRELAUNCH || vessel.situation == Vessel.Situations.LANDED)
                _stagedOnGround = true;
        }

        /// <summary>True while range settings sit in MechJeb instead of the player's own.</summary>
        public static bool Running => _applied != NotRunning;

        public static int CurrentIndex => Running ? _applied : -1;

        public static RangeSettings Defaults => _defaults;

        /// <summary>
        /// MechJeb writes its settings to files every few seconds, also while a range's sit in it. The part with MechJeb lost then, or the game gone, they stayed MechJeb's own for
        /// every vessel. So for the length of the writing the player's own are in.
        /// </summary>
        internal static void BeforeSave(ComputerModule __instance, out Held __state)
        {
            __state = null;
            if (!Running || _defaults == null || !(__instance is MechJebModuleThrustController || __instance is MechJebModuleAscentSettings) || __instance.Core != _core)
                return;
            try
            {
                RangeSettings live = RangeSettings.Capture(_core);
                __state = new Held { Live = live, Texts = Array.ConvertAll(RangeSettings.Fields(_core), f => f.TextConfig) };
                TakeChanges(live);
                _defaults.Put(_core);
            }
            catch (Exception e)
            {
                Log.Error($"ascent ranges: MechJeb writes the settings of the range as its own: {e}");
            }
        }

        internal static void AfterSave(Held __state)
        {
            if (__state == null || _core == null)
                return;
            __state.Live.Put(_core);
            // «2.» half typed stays «2.»
            EditableDoubleMult[] fields = RangeSettings.Fields(_core);
            for (int i = 0; i < fields.Length; i++)
                fields[i].TextConfig = __state.Texts[i];
        }

        /// <summary>What was in MechJeb before its writing: the values, and the texts of its fields.</summary>
        internal sealed class Held
        {
            public RangeSettings Live;
            public string[] Texts;
        }

        /// <summary>What the player has changed in MechJeb's own windows during the ascent stays after it.</summary>
        private static void TakeChanges(RangeSettings live)
        {
            if (_put == null || _again > 0)
                return;
            _defaults.TakeChanges(_put, live);
            _put = live;
        }

        private static void PutIn(RangeSettings settings)
        {
            settings.Apply(_core);
            _put = settings.Clone();
        }

        /// <summary>The first range whose engine settings still matter: all on the ground, in flight from the one the vessel is in; those passed do nothing any more.</summary>
        internal static int FirstOf(Vessel vessel)
        {
            if (vessel == null || OnGround(vessel))
                return 0;
            MechJebCore core = vessel.GetMasterMechJeb();
            if (core == null)
                return 0;
            int index = AscentRanges.IndexAt(core, core.VesselState.altitudeTrue);
            return index < 0 ? AscentRanges.Ranges.Count : index;
        }

        internal static bool OnGround(Vessel vessel) => vessel.situation == Vessel.Situations.PRELAUNCH || vessel.situation == Vessel.Situations.LANDED;

        /// <summary>Why the ascent autopilot was refused last time (engine settings not fitting the vessel), or null.</summary>
        public static string BlockedReason;

        public static void Tick(Vessel vessel)
        {
            try
            {
                AscentRanges.EnsureLoaded();
                MechJebCore core = vessel != null ? vessel.GetMasterMechJeb() : null;
                if (Running && core != _core)
                    Restore("vessel changed");

                bool fly = core != null && AscentRanges.Enabled && AscentRanges.Ranges.Count > 0
                           && core.AscentSettings.AscentType == AscentType.CLASSIC
                           && core.Ascent != null && core.Ascent.Enabled;
                if (!fly)
                {
                    if (Running)
                        Restore(core == null ? "no MechJeb" : !AscentRanges.Enabled ? "ranges off" : "ascent autopilot off");
                    return;
                }

                if (!Running)
                {
                    // Engine settings made for another vessel: the autopilot does not start.
                    List<string> problems = EngineGroups.Problems(vessel);
                    if (problems.Count > 0)
                    {
                        // switched off, the autopilot cuts the throttle: the player may hold it by hand
                        float throttle = FlightInputHandler.state != null ? FlightInputHandler.state.mainThrottle : 0;
                        core.Ascent.Users.Clear();
                        if (FlightInputHandler.state != null)
                            FlightInputHandler.state.mainThrottle = throttle;
                        vessel.ctrlState.mainThrottle = throttle;
                        BlockedReason = Localizer.Format("#LOC_MJTweaks_EG_Blocked") + "\n" + string.Join("\n", problems);
                        ScreenMessages.PostScreenMessage(Localizer.Format("#LOC_MJTweaks_EG_Blocked"), 6f, ScreenMessageStyle.UPPER_CENTER);
                        Log.Warning($"ascent ranges: {vessel.vesselName}: ascent autopilot not started: {string.Join("; ", problems)}");
                        return;
                    }
                    BlockedReason = null;
                    _core = core;
                    _defaults = RangeSettings.Capture(core);
                    _put = null;
                    _again = AgainTicks;
                    Log.Info($"ascent ranges: {vessel.vesselName}: ascent started with {AscentRanges.Ranges.Count} range(s), " +
                             $"turn at {AscentRanges.VerticalEnd(core) / 1000:F2} km");
                }

                int index = AscentRanges.IndexAt(core, core.VesselState.altitudeTrue);
                if (index != _applied || AscentRanges.Version != _appliedVersion)
                {
                    bool moved = index != _applied;
                    TakeChanges(RangeSettings.Capture(core));
                    PutIn(index >= 0 ? AscentRanges.Ranges[index].Settings : _defaults);
                    _applied = index;
                    _appliedVersion = AscentRanges.Version;
                    if (moved)
                    {
                        Log.Info($"ascent ranges: {vessel.vesselName} at {core.VesselState.altitudeTrue / 1000:F2} km: " +
                                 (index >= 0 ? $"range {index + 1} {Describe(index)}" : "above the last range, MechJeb's own settings"));
                        // Engines once on entering a range; above the last one they stay as they are.
                        _enginesPending = index;
                    }
                }

                else if (_again > 0 && --_again == 0)
                    PutIn(index >= 0 ? AscentRanges.Ranges[index].Settings : _defaults);

                // Not before the launch: range 1 acts right after the staging that lights the engines (one physics
                // frame later), or after liftoff if no staging came. Applied after liftoff only, engines lit by the
                // launch staging and stopped by range 1 dropped wolf_cree_kerbin back on the pad (2026-10-18).
                // The staging event alone did not do it in the game (three launches on 2026-10-18 still lit the
                // helium engines until liftoff), so on the ground the engines themselves are watched as well.
                bool onGround = OnGround(vessel);
                if (_enginesPending >= 0 && _enginesPending < AscentRanges.Ranges.Count && (!onGround || _stagedOnGround || AnyEngineLit(vessel)))
                {
                    Log.Info($"ascent ranges: {vessel.vesselName}: engines of range {_enginesPending + 1} applied " +
                             (onGround ? $"on the ground ({(_stagedOnGround ? "after staging" : "engines lit")})" : "after liftoff"));
                    _stagedOnGround = false;
                    EngineGroups.Apply(vessel, AscentRanges.Ranges[_enginesPending].Settings, _enginesPending + 1);
                    _enginesPending = -1;
                }
            }
            catch (Exception e)
            {
                Log.Error($"ascent ranges failed, ranges switched off: {e}");
                AscentRanges.Enabled = false;
                if (Running)
                    Restore("error");
            }
        }

        public static void Restore(string why)
        {
            if (!Running)
                return;
            try
            {
                if (_defaults != null)
                {
                    TakeChanges(RangeSettings.Capture(_core));
                    _defaults.Apply(_core);
                }
            }
            catch (Exception e)
            {
                Log.Error($"ascent ranges: putting MechJeb's settings back failed: {e}");
            }
            Log.Info($"ascent ranges: MechJeb's own settings back ({why})");
            _applied = NotRunning;
            _enginesPending = -1;
            _stagedOnGround = false;
            _core = null;
            _defaults = null;
            _put = null;
            _again = 0;
        }

        private static string Describe(int index)
        {
            RangeSettings s = AscentRanges.Ranges[index].Settings;
            return $"(acc {(s.LimitAcceleration ? s.MaxAcceleration.Val.ToString("0.#") : "off")}, " +
                   $"Q {(s.LimitQ ? s.MaxQ.Val.ToString("0") : "off")}, " +
                   $"AoA {(s.LimitAoA ? s.MaxAoA.Val.ToString("0.#") : "off")}, " +
                   $"roll {(s.ForceRoll ? (index == 0 ? s.VerticalRoll.Val : s.TurnRoll.Val).ToString("0") : "off")}, " +
                   $"autostage {(s.Autostage ? "on" : "off")}, part guard {(s.PartOverheatGuard ? "on" : "off")})";
        }
    }

    /// <summary>The ranges list under the ascent path editor and the colored bands on its graph.</summary>
    internal static class RangesGui
    {
        private static readonly Color[] BandColors =
        {
            new Color(0.2f, 0.8f, 0.3f, 0.22f), new Color(1f, 0.75f, 0.1f, 0.22f), new Color(0.9f, 0.3f, 0.9f, 0.22f),
            new Color(0.1f, 0.8f, 0.9f, 0.22f), new Color(1f, 0.4f, 0.2f, 0.22f)
        };

        private static Texture2D _pixel;

        public static Color ColorOf(int index, float alpha)
        {
            Color c = BandColors[index % BandColors.Length];
            c.a = alpha;
            return c;
        }

        /// <summary>Called from the path editor's WindowGUI (transpiler): the checkbox and the list under the graph.</summary>
        public static void DrawList(MechJebModuleAscentClassicPathMenu __instance)
        {
            try
            {
                MechJebCore core = __instance.Core;
                if (core == null)
                    return;
                AscentRanges.EnsureLoaded();

                GUILayout.BeginVertical(GUI.skin.box);
                bool on = GUILayout.Toggle(AscentRanges.Enabled, Localizer.Format("#LOC_MJTweaks_AR_Toggle"));
                if (on != AscentRanges.Enabled)
                {
                    AscentRanges.Enabled = on;
                    if (on)
                        AscentRanges.EnsureVertical(core);
                    AscentRanges.Changed();
                    Log.Info($"ascent ranges: {(on ? "on" : "off")}");
                }
                if (AscentRanges.Enabled)
                    DrawRows(core);
                GUILayout.EndVertical();
                AscentRanges.SaveIfDirty();
            }
            catch (Exception e)
            {
                Log.Error($"ascent ranges: drawing the list failed: {e}");
            }
        }

        private static void DrawRows(MechJebCore core)
        {
            AscentRanges.EnsureVertical(core);
            // Ranges a raised turn start or a lowered top swallowed go away once no text box is being typed in. Only by an edit made here (ТП-К62): the list is one for every
            // vessel, and one that turns later, or stands on a hill of an airless body, only passes over the ranges under its turn.
            string path = PathText(core);
            if (_pathOf != core)
            {
                _pathOf = core;
                _path = path;
            }
            else if (GUIUtility.keyboardControl == 0 && _path != path)
            {
                _path = path;
                AscentRanges.Normalize(core);
            }

            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_AR_TurnByAltitude"), GuiUtils.YellowLabel);
            int current = RangeRunner.CurrentIndex;
            for (int i = 0; i < AscentRanges.Ranges.Count; i++)
            {
                AscentRanges.Bounds(core, i, out double bottom, out double top);
                Color colour = GUI.color;
                if (top <= bottom)
                    GUI.color = new Color(1, 1, 1, 0.5f);   // under the turn of this vessel: passed over
                GUILayout.BeginHorizontal();
                var swatch = new GUIStyle(GUI.skin.label) { normal = { textColor = ColorOf(i, 1f) }, fontStyle = FontStyle.Bold };
                GUILayout.Label(current == i ? "▶" + (i + 1) : (i + 1) + ".", swatch, GUILayout.Width(26));
                if (i == 0)
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_AR_Vertical", (AscentRanges.VerticalEnd(core) / 1000).ToString("0.##")),
                        GUILayout.ExpandWidth(true));
                else
                {
                    GUILayout.Label($"{bottom / 1000:0.##} –", GUILayout.ExpandWidth(false));
                    string before = AscentRanges.Ranges[i].Top.Text;
                    GuiUtils.SimpleTextField(AscentRanges.Ranges[i].Top.Typed(), 45f);
                    if (AscentRanges.Ranges[i].Top.Text != before)
                        AscentRanges.Changed();
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_AR_Km"), GUILayout.ExpandWidth(true));
                }
                if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_AR_Settings"), GUILayout.ExpandWidth(false)))
                    RangeSettingsWindow.Open(core, i);
                if (i > 0 && GUILayout.Button("×", GUILayout.ExpandWidth(false)))
                {
                    AscentRanges.Remove(i);
                    RangeSettingsWindow.Closed(i);
                    GUILayout.EndHorizontal();
                    GUI.color = colour;
                    break;
                }
                GUILayout.EndHorizontal();
                GUI.color = colour;
            }
            if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_AR_Add")))
                AscentRanges.Add(core);
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_AR_Above"));
            DrawEngineProblems(core.vessel);
        }

        private static MechJebCore _pathOf;
        private static string _path;

        /// <summary>The next look at the list takes it as it is.</summary>
        internal static void ForgetPath() => _pathOf = null;

        /// <summary>What the editor sets that moves the start of the turn, and the tops of the ranges.</summary>
        private static string PathText(MechJebCore core)
        {
            MechJebModuleAscentSettings a = core.AscentSettings;
            var text = new System.Text.StringBuilder();
            text.Append(a.AutoPath).Append(' ').Append(a.AutoTurnPerc).Append(' ').Append(a.TurnStartAltitude.Val);
            foreach (AscentRange range in AscentRanges.Ranges)
                text.Append(' ').Append(range.Top.Val);
            return text.ToString();
        }

        /// <summary>
        /// Engine settings in the ranges that do not fit this vessel, with a button that resets them to "keep".
        /// Shown under the ranges and in the profiles block; the ascent autopilot will not start while any are left.
        /// </summary>
        /// <returns>There are some.</returns>
        public static bool DrawEngineProblems(Vessel vessel)
        {
            if (!AscentRanges.Enabled || vessel == null)
                return false;
            List<string> problems = EngineGroups.Problems(vessel);
            if (problems.Count == 0)
                return false;
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_EG_Warning"), GuiUtils.RedLabel);
            foreach (string problem in problems)
                GUILayout.Label("• " + problem, GuiUtils.RedLabel);
            if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_EG_Reset")))
                EngineGroups.ResetProblems(vessel);
            return true;
        }

        /// <summary>Prefix on the path editor's DrawnPath (repaint only): bands under the red path line.</summary>
        public static void DrawBands(MechJebModuleAscentClassicPathMenu __instance, Rect r, float scaleY)
        {
            try
            {
                MechJebCore core = __instance.Core;
                if (core == null || !AscentRanges.Enabled || AscentRanges.Ranges.Count == 0 || scaleY <= 0)
                    return;
                if (_pixel == null)
                {
                    _pixel = new Texture2D(1, 1);
                    _pixel.SetPixel(0, 0, Color.white);
                    _pixel.Apply();
                }

                // The graph is in altitude above sea level; the ranges are above the surface under the vessel.
                double ground = core.vessel != null ? Math.Max(0, core.vessel.altitude - core.VesselState.altitudeTrue) : 0;
                int current = RangeRunner.CurrentIndex;
                var label = new GUIStyle(GUI.skin.label) { fontStyle = FontStyle.Bold, alignment = TextAnchor.UpperRight };
                for (int i = 0; i < AscentRanges.Ranges.Count; i++)
                {
                    AscentRanges.Bounds(core, i, out double bottom, out double top);
                    if (top <= bottom)
                        continue;
                    float yBottom = r.yMax - (float)((bottom + ground) / scaleY);
                    float yTop = r.yMax - (float)((top + ground) / scaleY);
                    if (yBottom <= r.yMin)
                        break;
                    yTop = Mathf.Max(yTop, r.yMin);
                    yBottom = Mathf.Min(yBottom, r.yMax);
                    if (yBottom - yTop < 1)
                        yTop = yBottom - 1;
                    Color old = GUI.color;
                    GUI.color = ColorOf(i, current == i ? 0.45f : 0.22f);
                    GUI.DrawTexture(new Rect(r.xMin, yTop, r.width, yBottom - yTop), _pixel);
                    GUI.color = ColorOf(i, 0.9f);
                    GUI.DrawTexture(new Rect(r.xMin, yTop, r.width, 1), _pixel);
                    GUI.color = old;
                    if (yBottom - yTop >= 12)
                    {
                        label.normal.textColor = ColorOf(i, 1f);
                        GUI.Label(new Rect(r.xMin, yTop, r.width - 4, 18), (i + 1).ToString(), label);
                    }
                }
            }
            catch (Exception e)
            {
                Log.Error($"ascent ranges: drawing the bands failed: {e}");
            }
        }
    }
}
