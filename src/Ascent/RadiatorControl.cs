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
    /// <summary>
    /// "KSPIE radiators by atmosphere": while the active vessel is inside an atmosphere every deployable KSP
    /// Interstellar Extended radiator is kept retracted, outside it they are deployed. KSPIE's own automation
    /// retracts by dynamic pressure (above 0.25 kPa), and on a powerful vessel the pressure grows faster than the
    /// radiator folds; a radiator deployed by hand has the automation off and KSPIE breaks it off at that pressure.
    /// Here only the altitude against the atmosphere's top counts, so on the pad and all the way up they are folded.
    /// The radiators are switched through their own Deploy/Retract buttons, which also turn KSPIE's automation off
    /// for them (it would otherwise unfold them on the pad).
    ///
    /// Works in any flight phase while the checkbox is on (one choice for every vessel, kept in PluginData). The
    /// checkbox sits under MechJeb's "Auto-deploy antennas" in Ascent Settings.
    /// </summary>
    internal static class RadiatorControl
    {
        private const string HarmonyId = "MechJebTweaks.RadiatorControl";
        private const string RadiatorModule = "FNRadiator";

        /// <summary>Deploys only this far above the atmosphere's top, so they do not flap at the boundary, m.</summary>
        private const double DeployMargin = 500;
        private const float CheckInterval = 0.5f;

        private static int _enabled = -1;
        private static float _nextCheck;
        private static string _lastState;
        /// <summary>Radiators the last tick asked to deploy that stayed shut: logged when the number changes, not each tick.</summary>
        private static int _lastRefused;

        private static string FilePath =>
            Path.Combine(KSPUtil.ApplicationRootPath, "GameData", "MechJebTweaks", "PluginData", "Radiators.cfg");

        public static bool Enabled
        {
            get
            {
                if (_enabled < 0)
                    Load();
                return _enabled > 0;
            }
            set
            {
                if (value == Enabled)
                    return;
                _enabled = value ? 1 : 0;
                _lastState = null;
                _lastRefused = 0;
                Save();
                Log.Info($"radiators by atmosphere: {(value ? "on" : "off")}");
            }
        }

        public static void Apply()
        {
            try
            {
                new Harmony(HarmonyId).Patch(AccessTools.Method(typeof(MechJebModuleAscentSettingsMenu), "ShowAscentSettingsGUIElements"),
                    transpiler: new HarmonyMethod(typeof(RadiatorControl), nameof(Transpiler)));
            }
            catch (Exception e)
            {
                Log.Warning($"radiators by atmosphere: no checkbox in Ascent Settings: {(e.InnerException ?? e).Message}");
            }
        }

        /// <summary>Calls <see cref="DrawRow"/> right after the store to AutoDeployAntennas.</summary>
        private static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
        {
            FieldInfo antennas = AccessTools.Field(typeof(MechJebModuleAscentSettings), nameof(MechJebModuleAscentSettings.AutoDeployAntennas));
            var list = new List<CodeInstruction>(instructions);
            int store = list.FindIndex(i => i.StoresField(antennas));
            if (store < 0)
            {
                Log.Warning("radiators by atmosphere: \"Auto-deploy antennas\" not found in Ascent Settings, no checkbox there");
                return list;
            }
            list.Insert(store + 1, new CodeInstruction(OpCodes.Call, AccessTools.Method(typeof(RadiatorControl), nameof(DrawRow))));
            Log.Info("radiators by atmosphere: checkbox added under \"Auto-deploy antennas\" in Ascent Settings");
            return list;
        }

        public static void DrawRow()
        {
            try
            {
                bool on = GUILayout.Toggle(Enabled, Localizer.Format("#LOC_MJTweaks_RAD_Toggle"));
                if (on != Enabled)
                    Enabled = on;
            }
            catch (Exception e)
            {
                Log.Error($"radiators by atmosphere: drawing the checkbox failed: {e}");
            }
        }

        // ---------------------------------------------------------------- flight

        /// <summary>From the flight monitor every physics frame; acts twice a second.</summary>
        public static void Tick(Vessel vessel)
        {
            if (!Enabled || vessel == null || vessel.packed || Time.time < _nextCheck)
                return;
            _nextCheck = Time.time + CheckInterval;
            try
            {
                CelestialBody body = vessel.mainBody;
                bool hasAir = body != null && body.atmosphere;
                double top = hasAir ? body.atmosphereDepth : 0;

                int retracted = 0, deployed = 0, refused = 0, total = 0;
                foreach (Part part in vessel.parts)
                    foreach (PartModule module in part.Modules)
                    {
                        if (!IsRadiator(module) || !(Value(module, "isDeployable") is bool deployable) || !deployable)
                            continue;
                        total++;
                        bool open = Value(module, "radiatorIsEnabled") is bool e && e;
                        if (hasAir && vessel.altitude < top)
                        {
                            if (open && Invoke(module, "RetractRadiator"))
                                retracted++;
                        }
                        else if (!hasAir || vessel.altitude > top + DeployMargin)
                        {
                            // KSPIE keeps a radiator shut while it is shielded from the airstream (a fairing, a closed bay) and
                            // for a moment after the start (FNRadiator.Deploy returns at once): counted as deployed only when it
                            // opened, else asked again next tick without a line each time (it once wrote «deployed 1 of 1» twice
                            // a second, 2026-11-04)
                            if (!open && Invoke(module, "DeployRadiator"))
                            {
                                if (Value(module, "radiatorIsEnabled") is bool now && now)
                                    deployed++;
                                else
                                    refused++;
                            }
                        }
                    }

                string state = total == 0 ? "none" : hasAir && vessel.altitude < top ? "in atmosphere" : "outside";
                if (retracted + deployed > 0 || state != _lastState)
                {
                    if (retracted + deployed > 0)
                        Log.Info($"radiators by atmosphere: {vessel.vesselName} at {vessel.altitude / 1000:F1} km ({state}, top {top / 1000:F1} km): " +
                                 $"retracted {retracted}, deployed {deployed} of {total}");
                    _lastState = state;
                }
                if (refused != _lastRefused)
                {
                    if (refused > 0)
                        Log.Info($"radiators by atmosphere: {vessel.vesselName}: {refused} of {total} stay shut when asked to deploy " +
                                 "(KSPIE: shielded from the airstream — a fairing or a closed bay?); asked again twice a second, logged on change");
                    _lastRefused = refused;
                }
            }
            catch (Exception e)
            {
                Log.Error($"radiators by atmosphere failed, switched off: {e}");
                _enabled = 0;
            }
        }

        private static bool IsRadiator(PartModule module)
        {
            for (Type t = module.GetType(); t != null; t = t.BaseType)
                if (t.Name == RadiatorModule)
                    return true;
            return false;
        }

        private static object Value(PartModule module, string name)
        {
            FieldInfo field = AccessTools.Field(module.GetType(), name);
            return field?.GetValue(module);
        }

        private static bool Invoke(PartModule module, string eventName)
        {
            BaseEvent e = module.Events[eventName];
            if (e == null)
                return false;
            e.Invoke();
            return true;
        }

        /// <summary>For the black box: deployable KSPIE radiators open / all.</summary>
        public static string Describe(Vessel vessel)
        {
            int open = 0, total = 0;
            foreach (Part part in vessel.parts)
                foreach (PartModule module in part.Modules)
                    if (IsRadiator(module) && Value(module, "isDeployable") is bool d && d)
                    {
                        total++;
                        if (Value(module, "radiatorIsEnabled") is bool e && e)
                            open++;
                    }
            return total == 0 ? null : $"radiators open {open}/{total}";
        }

        // ---------------------------------------------------------------- persistence

        private static void Load()
        {
            _enabled = 0;
            try
            {
                if (File.Exists(FilePath))
                {
                    ConfigNode node = ConfigNode.Load(FilePath);
                    bool on = false;
                    if (node != null && node.TryGetValue("Enabled", ref on))
                        _enabled = on ? 1 : 0;
                }
            }
            catch (Exception e)
            {
                Log.Warning($"radiators by atmosphere: cannot read {FilePath}: {e.Message}");
            }
        }

        private static void Save()
        {
            try
            {
                Directory.CreateDirectory(Path.GetDirectoryName(FilePath));
                var node = new ConfigNode();
                node.AddValue("Enabled", _enabled > 0);
                node.Save(FilePath);
            }
            catch (Exception e)
            {
                Log.Warning($"radiators by atmosphere: cannot write {FilePath}: {e.Message}");
            }
        }
    }
}
