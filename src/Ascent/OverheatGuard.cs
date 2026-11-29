using System;
using System.IO;
using System.Reflection;
using System.Runtime.CompilerServices;
using HarmonyLib;
using KSP.Localization;
using MechJebTweaks.Landing;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Ascent
{
    /// <summary>
    /// Part overheat guard for MechJeb's ascent autopilot. MechJeb's own "Prevent engine overheats" looks only at
    /// the parts' internal temperature and only from 95%; on an ascent it is the skin that heats up, and MechJeb does
    /// not see it. The guard takes the hottest part by both temperatures (internal / maxTemp, skin / skinMaxTemp) and
    /// caps the throttle by how hot it is: no cap below 70%, 100% down to 5% between 70 and 85%, 5% down to 0 between
    /// 85 and 90%, engines off from 90%. The ascent climbs into thinner air, so at the same speed the heating falls
    /// and the throttle comes back along the same curve. The cap goes on top of everything MechJeb computed, past its
    /// minimum-throttle limiter, which would otherwise keep 5%.
    ///
    /// Works only while MechJeb's ascent autopilot is on (all its phases, circularization included). KSPIE reactors
    /// and generators run hot inside by design: only their skin is watched. The on/off choice is shared by every
    /// vessel and kept in PluginData, like MechJeb's own thrust limiters.
    /// </summary>
    internal static class OverheatGuard
    {
        private const string HarmonyId = "MechJebTweaks.OverheatGuard";

        public const double CapStart = 0.70;
        public const double CapLow = 0.85;
        public const double CapCut = 0.90;
        public const double LowThrottle = 0.05;

        /// <summary>Parts with one of these KSPIE modules (or a module derived from them): internal temperature not watched.</summary>
        private static readonly string[] HotInsideModules = { "InterstellarReactor", "FNGenerator" };

        private static readonly ConditionalWeakTable<Part, object> HotInside = new ConditionalWeakTable<Part, object>();
        private static readonly object Yes = new object();
        private static readonly object No = new object();

        private static int _enabled = -1;
        private static bool _drawInAscentMenu;

        /// <summary>The last measurement, for the window and the black box.</summary>
        public static Vessel LastVessel;
        public static Part HottestPart;
        public static double HottestRatio;
        public static bool HottestIsSkin;
        public static double LastCap = 1;
        public static bool Limiting;
        /// <summary>Л4: the guard holds the idle throttle instead of its cap below it; the fewest ignitions left then.</summary>
        public static bool IdleHeld;
        public static int IdleLeft;
        /// <summary>Л4-em (round «engmono»): the fewest seconds of burn left without risk of those engines while the idle is held
        /// (below 0 — past the window), NaN — no time line (IgnitionSaver.HoldIdle).</summary>
        public static double IdleSafeLeft = double.NaN;
        private static bool _pastWindow;

        private enum Band { None, Limit, Cut }
        private static Band _band = Band.None;

        private static string FilePath =>
            Path.Combine(KSPUtil.ApplicationRootPath, "GameData", "MechJebTweaks", "PluginData", "OverheatGuard.cfg");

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
                Save();
                Log.Info($"overheat guard: {(value ? "on" : "off")}");
            }
        }

        /// <summary>Switches the guard for an altitude range: no file write, no log line (the ranges log their own).</summary>
        public static void SetQuietly(bool on)
        {
            if (_enabled < 0)
                Load();
            _enabled = on ? 1 : 0;
        }

        public static void Apply()
        {
            var harmony = new Harmony(HarmonyId);
            try
            {
                harmony.Patch(AccessTools.Method(typeof(MechJebModuleThrustController), nameof(MechJebModuleThrustController.Drive)),
                    postfix: new HarmonyMethod(typeof(OverheatGuard), nameof(DrivePostfix)));
                Log.Info("overheat guard: patched MuMech.MechJebModuleThrustController.Drive");
            }
            catch (Exception e)
            {
                Log.Error($"overheat guard not installed, this MechJeb version is not supported: {e}");
                return;
            }

            try
            {
                MethodInfo menu = AccessTools.Method(typeof(MechJebModuleAscentSettingsMenu), "ShowAscentSettingsGUIElements");
                harmony.Patch(menu,
                    prefix: new HarmonyMethod(typeof(OverheatGuard), nameof(MenuPrefix)),
                    finalizer: new HarmonyMethod(typeof(OverheatGuard), nameof(MenuFinalizer)));
                harmony.Patch(AccessTools.Method(typeof(MechJebModuleThrustController), nameof(MechJebModuleThrustController.LimitToPreventOverheatsInfoItem)),
                    postfix: new HarmonyMethod(typeof(OverheatGuard), nameof(DrawRow)));
                Log.Info("overheat guard: row added under \"Prevent engine overheats\" in MechJebModuleAscentSettingsMenu");
            }
            catch (Exception e)
            {
                Log.Warning($"overheat guard: no row in Ascent Settings (the guard is off unless already switched on): {e.Message}");
            }
        }

        /// <summary>Throttle cap for a heat ratio (temperature / its maximum) of the hottest part.</summary>
        public static double Cap(double ratio)
        {
            if (ratio < CapStart)
                return 1;
            if (ratio < CapLow)
                return 1 - (ratio - CapStart) / (CapLow - CapStart) * (1 - LowThrottle);
            if (ratio < CapCut)
                return LowThrottle * (CapCut - ratio) / (CapCut - CapLow);
            return 0;
        }

        // ---------------------------------------------------------------- the limiter

        private static void DrivePostfix(MechJebModuleThrustController __instance, FlightCtrlState s)
        {
            try
            {
                MechJebCore core = __instance.Core;
                Vessel vessel = __instance.Vessel;
                bool ascent = core?.Ascent != null && core.Ascent.Enabled;
                if (!Enabled || !ascent || vessel == null || s == null)
                {
                    if (vessel != null && vessel == LastVessel)
                        Release(vessel, Enabled ? "ascent autopilot off" : "guard off");
                    return;
                }

                Measure(vessel);
                double cap = Cap(HottestRatio);
                LastCap = cap;
                Band band = cap >= 1 ? Band.None : cap > 0 ? Band.Limit : Band.Cut;
                if (band != _band)
                {
                    _band = band;
                    Log.Info($"overheat guard: {vessel.vesselName}: {(band == Band.None ? "released" : band == Band.Limit ? "limiting" : "engines cut")}, " +
                             $"hottest {HottestText()}, throttle cap {cap:F3}");
                }

                Limiting = cap < 1 && s.mainThrottle > cap;
                // Л4 (round «ign»): where the guard itself would take the throttle below the idle (MechJeb asked for more),
                // an engine KEF counts running stays at the idle throttle — every 0 -> throttle is an ignition of a
                // per-flight passport (a first stage: 1). MechJeb's own 0 (the coast of the classic ascent) is not raised: Л5.
                bool hold = cap < 1 && cap < IgnitionSaver.Idle && s.mainThrottle > cap
                            && IgnitionSaver.HoldIdle(vessel, out IdleLeft, out IdleSafeLeft);
                if (!hold)
                    IdleSafeLeft = double.NaN;
                if (hold != IdleHeld)
                {
                    IdleHeld = hold;
                    _pastWindow = false;
                    Log.Info(hold
                        ? $"ign saver: overheat guard: {vessel.vesselName}: idle throttle {IgnitionSaver.Idle:P1} instead of {cap:P1}, ignitions left {IdleLeft}" +
                          (double.IsNaN(IdleSafeLeft) ? "" : IdleSafeLeft > 0 ? $", burn time left without risk {IdleSafeLeft:F0} s"
                              : $", burn time {-IdleSafeLeft:F0} s over the window without risk")
                        : $"ign saver: overheat guard: {vessel.vesselName}: idle throttle released (" +
                          (cap >= IgnitionSaver.Idle ? $"cap {cap:P1} above the idle" : s.mainThrottle <= cap ? "MechJeb asks no more than the cap"
                              : "no running engine of Kerbalism engine failures") + ")");
                }
                // Л4-em: the idle burns on past the window without risk — once in the log (the guard cannot cut it: ИП12)
                if (hold && !double.IsNaN(IdleSafeLeft) && (IdleSafeLeft <= 0) != _pastWindow)
                {
                    _pastWindow = IdleSafeLeft <= 0;
                    if (_pastWindow)
                        Log.Info($"ign saver: overheat guard: {vessel.vesselName}: idle throttle past the burn time window without risk");
                }
                if (cap >= 1)
                    return;
                double limit = hold ? Math.Min(IgnitionSaver.Idle, s.mainThrottle) : cap;
                if (__instance.ThrottleLimit > limit)
                    __instance.ThrottleLimit = (float)limit;
                __instance.VesselState.throttleLimit = __instance.ThrottleLimit;
                if (s.mainThrottle > limit)
                {
                    s.mainThrottle = (float)limit;
                    __instance.LastThrottle = s.mainThrottle;
                }
            }
            catch (Exception e)
            {
                Log.Error($"overheat guard failed, switched off: {e}");
                _enabled = 0;
            }
        }

        private static void Release(Vessel vessel, string why)
        {
            if (_band != Band.None)
                Log.Info($"overheat guard: {vessel.vesselName}: released ({why})");
            _band = Band.None;
            Limiting = false;
            LastCap = 1;
            LastVessel = null;
            if (IdleHeld)
                Log.Info($"ign saver: overheat guard: {vessel.vesselName}: idle throttle released ({why})");
            IdleHeld = false;
        }

        /// <summary>Finds the hottest part of the vessel by internal and skin temperature.</summary>
        public static void Measure(Vessel vessel)
        {
            LastVessel = vessel;
            HottestPart = null;
            HottestRatio = 0;
            HottestIsSkin = false;
            foreach (Part part in vessel.parts)
            {
                if (part.skinMaxTemp > 0)
                {
                    double skin = part.skinTemperature / part.skinMaxTemp;
                    if (skin > HottestRatio)
                    {
                        HottestRatio = skin;
                        HottestPart = part;
                        HottestIsSkin = true;
                    }
                }
                if (part.maxTemp > 0 && !IsHotInside(part))
                {
                    double inside = part.temperature / part.maxTemp;
                    if (inside > HottestRatio)
                    {
                        HottestRatio = inside;
                        HottestPart = part;
                        HottestIsSkin = false;
                    }
                }
            }
        }

        private static bool IsHotInside(Part part)
        {
            if (HotInside.TryGetValue(part, out object known))
                return known == Yes;
            bool hot = false;
            foreach (PartModule module in part.Modules)
            {
                for (Type type = module.GetType(); type != null && !hot; type = type.BaseType)
                    hot = Array.IndexOf(HotInsideModules, type.Name) >= 0;
                if (hot)
                    break;
            }
            HotInside.Add(part, hot ? Yes : No);
            return hot;
        }

        /// <summary>A share as percent with up to two decimals, a decimal comma in Russian: 0.002 -> «0,2».</summary>
        internal static string Percent(double share)
        {
            string s = (share * 100).ToString("0.##", System.Globalization.CultureInfo.InvariantCulture);
            return Localizer.CurrentLanguage != null && Localizer.CurrentLanguage.StartsWith("ru") ? s.Replace('.', ',') : s;
        }

        public static string HottestText() =>
            HottestPart == null
                ? "none"
                : $"{HottestPart.partInfo?.title} {HottestRatio * 100:F0}% ({(HottestIsSkin ? "skin" : "internal")})";

        // ---------------------------------------------------------------- the row in Ascent Settings

        private static void MenuPrefix() => _drawInAscentMenu = true;

        private static void MenuFinalizer() => _drawInAscentMenu = false;

        /// <summary>Drawn right after MechJeb's "Prevent engine overheats", only inside the Ascent Settings window.</summary>
        private static void DrawRow(MechJebModuleThrustController __instance)
        {
            if (!_drawInAscentMenu)
                return;
            try
            {
                bool active = Enabled && LastCap < 1 && LastVessel == __instance.Vessel;
                bool on = GUILayout.Toggle(Enabled, Localizer.Format("#LOC_MJTweaks_OG_Toggle"),
                    active ? GuiUtils.GreenToggle : GuiUtils.Skin.toggle);
                if (on != Enabled)
                    Enabled = on;
                if (!Enabled || __instance.Vessel == null)
                    return;

                if (LastVessel != __instance.Vessel)
                    Measure(__instance.Vessel);
                if (HottestPart == null)
                    return;
                string where = Localizer.Format(HottestIsSkin ? "#LOC_MJTweaks_OG_Skin" : "#LOC_MJTweaks_OG_Inside");
                string text = Localizer.Format("#LOC_MJTweaks_OG_Hottest", HottestPart.partInfo?.title, (HottestRatio * 100).ToString("F0"), where);
                if (active)
                    text += Localizer.Format("#LOC_MJTweaks_OG_Cap", (LastCap * 100).ToString("F0"));
                GUILayout.BeginHorizontal();
                GUILayout.Space(20);
                GUILayout.Label(text, HottestRatio >= CapLow ? GuiUtils.RedLabel : HottestRatio >= CapStart ? GuiUtils.YellowLabel : GuiUtils.Skin.label);
                GUILayout.EndHorizontal();
                if (active && IdleHeld)
                {
                    // Л4: on 0.2 % the flame is hardly seen and the throttle gauge stands at zero (ign-r2-B7)
                    GUILayout.BeginHorizontal();
                    GUILayout.Space(20);
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_IgnIdle", Percent(IgnitionSaver.Idle), Math.Max(0, IdleLeft)), GuiUtils.Skin.label);
                    GUILayout.EndHorizontal();
                    if (!double.IsNaN(IdleSafeLeft))
                    {
                        // Л4-em: the burn time of the per-flight passport the idle spends (only a line: Л4 cannot cut, ИП12)
                        GUILayout.BeginHorizontal();
                        GUILayout.Space(20);
                        GUILayout.Label(IdleSafeLeft > 0
                            ? Localizer.Format("#LOC_MJTweaks_IgnTimeLeft", IdleSafeLeft.ToString("F0"))
                            : Localizer.Format("#LOC_MJTweaks_IgnTimeOver", (-IdleSafeLeft).ToString("F0")),
                            IdleSafeLeft > 0 ? GuiUtils.Skin.label : GuiUtils.YellowLabel);
                        GUILayout.EndHorizontal();
                    }
                }
            }
            catch (Exception e)
            {
                Log.Error($"overheat guard: drawing the row failed: {e}");
            }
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
                Log.Warning($"overheat guard: cannot read {FilePath}: {e.Message}");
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
                Log.Warning($"overheat guard: cannot write {FilePath}: {e.Message}");
            }
        }
    }
}
