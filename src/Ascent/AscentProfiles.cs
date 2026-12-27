using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using HarmonyLib;
using KSP.Localization;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Ascent
{
    /// <summary>
    /// Named ascent profiles, shared by every save: everything MechJeb's ascent uses — the ascent settings (orbit,
    /// path, roll, AoA, ...), the thrust limiters, the autostaging settings — plus this mod's overheat guard, saved
    /// to and loaded from GameData/MechJebTweaks/PluginData/AscentProfiles/&lt;name&gt;.cfg.
    ///
    /// MechJeb itself keeps these settings in three places (one set for all vessels, one per vessel name, one inside
    /// the vessel), so a change on one vessel shows up on another and a new vessel gets some of someone else's
    /// settings. A profile stores each module the way MechJeb saves it (its LOCAL, TYPE and GLOBAL passes) and puts
    /// all of them back with MechJeb's own loader.
    ///
    /// The block is drawn at the bottom of MechJeb's ascent window (a postfix on its RefreshRateGUI, which is drawn
    /// last inside the window's layout group).
    /// </summary>
    internal static class AscentProfiles
    {
        private const string HarmonyId = "MechJebTweaks.AscentProfiles";
        private const string RootName = "MJT_ASCENT_PROFILE";

        private static string Folder =>
            Path.Combine(KSPUtil.ApplicationRootPath, "GameData", "MechJebTweaks", "PluginData", "AscentProfiles");

        private static bool _open;
        private static string _name = string.Empty;
        private static List<string> _names;
        private static string _deleteAsked;
        private static string _status;
        private static bool _statusBad;
        private static Vector2 _scroll;

        public static void Apply()
        {
            try
            {
                new Harmony(HarmonyId).Patch(AccessTools.Method(typeof(MechJebModuleAscentMenu), "RefreshRateGUI"),
                    postfix: new HarmonyMethod(typeof(AscentProfiles), nameof(DrawBlock)));
                Log.Info("ascent profiles: block added to MechJebModuleAscentMenu");
            }
            catch (Exception e)
            {
                Log.Warning($"ascent profiles: no block in MechJeb's ascent window, this MechJeb version is not supported: {e.Message}");
            }
        }

        /// <summary>The MechJeb modules a profile holds, by node name.</summary>
        private static IEnumerable<KeyValuePair<string, ComputerModule>> Modules(MechJebCore core)
        {
            yield return new KeyValuePair<string, ComputerModule>("AscentSettings", core.AscentSettings);
            yield return new KeyValuePair<string, ComputerModule>("ThrustController", core.Thrust);
            yield return new KeyValuePair<string, ComputerModule>("StagingController", core.Staging);
        }

        // ---------------------------------------------------------------- files

        public static List<string> List()
        {
            var names = new List<string>();
            try
            {
                if (Directory.Exists(Folder))
                    foreach (string file in Directory.GetFiles(Folder, "*.cfg"))
                    {
                        ConfigNode root = ConfigNode.Load(file)?.GetNode(RootName);
                        string name = root?.GetValue("name");
                        names.Add(string.IsNullOrEmpty(name) ? Path.GetFileNameWithoutExtension(file) : name);
                    }
            }
            catch (Exception e)
            {
                Log.Warning($"ascent profiles: cannot list {Folder}: {e.Message}");
            }
            return names.OrderBy(n => n, StringComparer.CurrentCultureIgnoreCase).ToList();
        }

        private static string FileOf(string name)
        {
            string safe = new string(name.Trim().Select(c => Path.GetInvalidFileNameChars().Contains(c) ? '_' : c).ToArray());
            return Path.Combine(Folder, safe + ".cfg");
        }

        public static bool Exists(string name) => File.Exists(FileOf(name));

        public static void Save(MechJebCore core, string name)
        {
            var root = new ConfigNode(RootName);
            root.AddValue("name", name.Trim());
            root.AddValue("saved", DateTime.Now.ToString("yyyy-MM-dd HH:mm"));
            root.AddValue("vessel", core.vessel?.vesselName ?? string.Empty);
            root.AddValue("overheatGuard", OverheatGuard.Enabled);
            foreach (KeyValuePair<string, ComputerModule> m in Modules(core))
            {
                ConfigNode node = root.AddNode(m.Key);
                m.Value.OnSave(node.AddNode("LOCAL"), node.AddNode("TYPE"), node.AddNode("GLOBAL"));
            }
            AscentRanges.SaveTo(root.AddNode(AscentRanges.NodeName));

            Directory.CreateDirectory(Folder);
            var file = new ConfigNode();
            file.AddNode(root);
            file.Save(FileOf(name));
            Log.Info($"ascent profiles: saved \"{name.Trim()}\" from {core.vessel?.vesselName} to {FileOf(name)}");
        }

        public static void Load(MechJebCore core, string name)
        {
            ConfigNode root = ConfigNode.Load(FileOf(name))?.GetNode(RootName);
            if (root == null)
                throw new IOException($"no {RootName} in {FileOf(name)}");

            foreach (KeyValuePair<string, ComputerModule> m in Modules(core))
            {
                ConfigNode node = root.GetNode(m.Key);
                if (node == null)
                {
                    Log.Warning($"ascent profiles: \"{name}\" has no {m.Key}, left as is");
                    continue;
                }
                m.Value.OnLoad(node.GetNode("LOCAL"), node.GetNode("TYPE"), node.GetNode("GLOBAL"));
                m.Value.Dirty = true;
            }
            bool guard = false;
            if (root.TryGetValue("overheatGuard", ref guard))
                OverheatGuard.Enabled = guard;
            ConfigNode ranges = root.GetNode(AscentRanges.NodeName);
            if (ranges != null)
                AscentRanges.LoadFrom(ranges);
            else
            {
                // A profile saved before the ranges existed: it flies without them.
                AscentRanges.EnsureLoaded();
                AscentRanges.Enabled = false;
                AscentRanges.Changed();
            }
            AscentRanges.SaveIfDirty(true);
            Log.Info($"ascent profiles: loaded \"{name}\" into {core.vessel?.vesselName}");
        }

        public static void Delete(string name)
        {
            File.Delete(FileOf(name));
            Log.Info($"ascent profiles: deleted \"{name}\"");
        }

        // ---------------------------------------------------------------- the block in MechJeb's ascent window

        private static void DrawBlock(MechJebModuleAscentMenu __instance)
        {
            try
            {
                MechJebCore core = __instance.Core;
                if (core == null)
                    return;

                GUILayout.BeginVertical(GUI.skin.box);
                bool open = GUILayout.Toggle(_open, Localizer.Format("#LOC_MJTweaks_AP_Title"));
                if (open != _open)
                {
                    _open = open;
                    _names = null;
                    _deleteAsked = null;
                }
                if (_open)
                    DrawContents(core);
                // Engine settings not fitting this vessel (e.g. a profile made for another one): always visible,
                // the ascent autopilot refuses to start until they are reset.
                if (!RangesGui.DrawEngineProblems(core.vessel) && Event.current.type == EventType.Repaint)
                    RangeRunner.BlockedReason = null;   // reset, switched off, or another vessel
                if (RangeRunner.BlockedReason != null && !(core.Ascent != null && core.Ascent.Enabled))
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_EG_Blocked"), GuiUtils.RedLabel);
                GUILayout.EndVertical();
            }
            catch (Exception e)
            {
                Log.Error($"ascent profiles: drawing failed: {e}");
            }
        }

        private static void DrawContents(MechJebCore core)
        {
            if (_names == null)
                _names = List();
            bool running = core.Ascent != null && core.Ascent.Enabled;

            GUILayout.BeginHorizontal();
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_AP_Name"), GUILayout.ExpandWidth(false));
            _name = GUILayout.TextField(_name, 40, GUILayout.ExpandWidth(true));
            bool valid = !string.IsNullOrEmpty(_name.Trim());
            // While a range's settings sit in MechJeb a save would store them as the profile's own.
            GUI.enabled = valid && !RangeRunner.Running;
            if (GUILayout.Button(Localizer.Format(valid && Exists(_name) ? "#LOC_MJTweaks_AP_Overwrite" : "#LOC_MJTweaks_AP_Save"), GUILayout.ExpandWidth(false)))
                Act(() => Save(core, _name), "#LOC_MJTweaks_AP_Saved", _name.Trim());
            GUI.enabled = true;
            GUILayout.EndHorizontal();

            if (_names.Count == 0)
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_AP_Empty"));
            else
            {
                if (running)
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_AP_NoLoadRunning"), GuiUtils.YellowLabel);
                if (_names.Count > 6)
                    _scroll = GUILayout.BeginScrollView(_scroll, GUILayout.Height(150));
                foreach (string name in _names.ToList())
                {
                    GUILayout.BeginHorizontal();
                    GUI.enabled = !running;
                    if (GUILayout.Button(name))
                    {
                        _name = name;
                        Act(() => Load(core, name), "#LOC_MJTweaks_AP_Loaded", name);
                    }
                    GUI.enabled = true;
                    bool asked = _deleteAsked == name;
                    if (GUILayout.Button(asked ? Localizer.Format("#LOC_MJTweaks_AP_DeleteSure") : "×",
                            asked ? GuiUtils.RedLabel : GUI.skin.button, GUILayout.ExpandWidth(false)))
                    {
                        if (asked)
                            Act(() => Delete(name), "#LOC_MJTweaks_AP_Deleted", name);
                        else
                            _deleteAsked = name;
                    }
                    GUILayout.EndHorizontal();
                }
                if (_names.Count > 6)
                    GUILayout.EndScrollView();
            }

            if (!string.IsNullOrEmpty(_status))
                GUILayout.Label(_status, _statusBad ? GuiUtils.RedLabel : GuiUtils.GreenLabel);
        }

        private static void Act(Action action, string doneKey, string name)
        {
            try
            {
                action();
                _status = Localizer.Format(doneKey, name);
                _statusBad = false;
            }
            catch (Exception e)
            {
                Log.Error($"ascent profiles: \"{name}\": {e}");
                _status = Localizer.Format("#LOC_MJTweaks_AP_Failed", e.Message);
                _statusBad = true;
            }
            _names = null;
            _deleteAsked = null;
        }
    }
}
