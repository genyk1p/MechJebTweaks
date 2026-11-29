using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using MuMech;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// Settings of the deorbit part of the landing autopilot (decisions 2, 4 and 5 of todo/landing-autopilot.md),
    /// one set for every vessel, kept in PluginData (later: in the landing profiles). Altitudes of 0 mean "from the
    /// body": the entry orbit EntryShare above the top of the atmosphere, the periapsis of the descent at
    /// PeriapsisShare of the atmosphere's height (JNSQ Kerbin, 80 km: 88 and 36 km), so a stock Kerbin works too.
    /// </summary>
    internal static class DeorbitSettings
    {
        public const double EntryShare = 1.1;
        public const double PeriapsisShare = 0.45;

        /// <summary>Circular orbit the deorbit starts from, m above sea level; 0: from the body.</summary>
        public static readonly EditableDoubleMult EntryAltitude = new EditableDoubleMult(0, 1000);
        /// <summary>Periapsis of the descent, m; 0: from the body. Lower is steeper and hotter.</summary>
        public static readonly EditableDoubleMult Periapsis = new EditableDoubleMult(0, 1000);
        /// <summary>Overshoot the deorbit aims at on the prediction (with the braking plan when it is on), m.</summary>
        public static readonly EditableDoubleMult Overshoot = new EditableDoubleMult(25000, 1000);
        /// <summary>Roll held tail first from the deorbit on, degrees (MechJeb's surface retrograde roll).</summary>
        public static readonly EditableDouble Roll = 0.0;
        /// <summary>Lead the entry too (stage 3): tail first, braking for the target and against heating, down to the plan's bottom.</summary>
        public static bool GuideEntry = true;
        /// <summary>Lead the final too (stage 4): the braking burn for the target, the vertical descent with tilt steering, the touchdown.</summary>
        public static bool GuideFinal = true;
        /// <summary>
        /// Decision 13 (a profile checkbox, the player's choice): hover HoverHeight m above the ground, thrust straight
        /// up, RCS moving the vessel over the target, then straight down. Cheap on air-breathers, dear on rockets.
        /// </summary>
        public static bool Hover;
        public static readonly EditableDouble HoverHeight = 200.0;
        /// <summary>
        /// Where the entry braking puts the fall, m beyond the target: a margin for the final braking burn, which can
        /// only shorten the fall. The heat floor's extra braking low down costs 8-12 km (2026-10-20: aim 0 ended -7.5 km,
        /// aim +10 ended -1.5 km), so 20 km leaves some 10 km for the burn.
        /// </summary>
        public static readonly EditableDoubleMult EntryOvershoot = new EditableDoubleMult(20000, 1000);
        /// <summary>
        /// Heat floor of the entry braking: the throttle rises from 0 at HeatStart of the hottest part's limit to full at
        /// HeatFull. 2026-10-20 the ascent's 70/85 % braked wolf_cree_kerbin down to 73-78 % at up to 55 % throttle and
        /// 242 km short, while the player flies 85-94 % at 15-20 %.
        /// </summary>
        public static readonly EditableDoubleMult HeatStart = new EditableDoubleMult(0.85, 0.01);
        public static readonly EditableDoubleMult HeatFull = new EditableDoubleMult(0.95, 0.01);
        /// <summary>
        /// The entry lights the air-breathers below this altitude, m: one number per body (the player's rule, 2026-10-21:
        /// thin Duna air works lower, thick Eve air higher), a profile keeps the one of its body. The window's field shows
        /// the current body's (<see cref="ShowAirStart"/>). 0: where the air is as dense as on the home world at
        /// AirStartHome m (wolf_cree_kerbin's Phoenix nozzles breathed at 38 km), and then only below AirStartMach too;
        /// set by hand, the altitude alone.
        /// </summary>
        public static readonly EditableDoubleMult AirStart = new EditableDoubleMult(0, 1000);
        public const double AirStartHome = 40000, AirStartMach = 8;
        private static readonly Dictionary<string, double> _airStart = new Dictionary<string, double>();
        private static readonly Dictionary<string, double> _airStartAuto = new Dictionary<string, double>();
        private static string _airStartBody;

        /// <summary>
        /// The last landing target seen in MechJeb (body name, latitude, longitude): MechJeb does not keep its position
        /// target in the save, so after every load the window offers it back with one button.
        /// </summary>
        public static string LastTargetBody = string.Empty;
        public static double LastTargetLat, LastTargetLon;

        /// <summary>Remembers MechJeb's target (written at once when it changed).</summary>
        public static void RememberTarget(CelestialBody body, double lat, double lon)
        {
            Load();
            if (LastTargetBody == body.bodyName && Math.Abs(LastTargetLat - lat) < 1e-6 && Math.Abs(LastTargetLon - lon) < 1e-6)
                return;
            LastTargetBody = body.bodyName;
            LastTargetLat = lat;
            LastTargetLon = lon;
            Save();
        }

        private static bool _loaded;
        private static string _saved;

        private static string FilePath =>
            Path.Combine(KSPUtil.ApplicationRootPath, "GameData", "MechJebTweaks", "PluginData", "LandingDeorbit.cfg");

        public static double EntryAltitudeFor(CelestialBody body) =>
            EntryAltitude.Val > 0 ? EntryAltitude.Val : Math.Round(body.atmosphereDepth * EntryShare / 1000) * 1000;

        public static double PeriapsisFor(CelestialBody body) =>
            Periapsis.Val > 0 ? Periapsis.Val : Math.Round(body.atmosphereDepth * PeriapsisShare / 1000) * 1000;

        /// <summary>The body's own altitude set by hand, m; 0: automatic.</summary>
        public static double AirStartOf(string bodyName)
        {
            Load();
            return _airStart.TryGetValue(bodyName, out double value) ? value : 0;
        }

        /// <summary>The altitude the air-breathers are lit below on this body, m; 0: not in the entry (the final lights them).</summary>
        public static double AirStartFor(CelestialBody body)
        {
            double own = AirStartOf(body.bodyName);
            return own > 0 ? own : AirStartAuto(body);
        }

        /// <summary>Time to light the air-breathers in the entry: below AirStartFor, and below AirStartMach when it is automatic.</summary>
        public static bool AirStartReached(Vessel vessel) =>
            vessel.altitude < AirStartFor(vessel.mainBody) && (AirStartOf(vessel.mainBody.bodyName) > 0 || vessel.mach < AirStartMach);

        /// <summary>Puts the body's value into the window's field (when the body changed) or takes the field's edit back.</summary>
        public static void ShowAirStart(CelestialBody body)
        {
            Load();
            if (_airStartBody != body.bodyName)
            {
                _airStartBody = body.bodyName;
                AirStart.Val = AirStartOf(body.bodyName);
            }
            else if (AirStart.Val > 0)
                _airStart[body.bodyName] = AirStart.Val;
            else
                _airStart.Remove(body.bodyName);
        }

        /// <summary>Where the body's air is as dense as the home world's at AirStartHome, m (to 1 km); 0 if it never is.</summary>
        private static double AirStartAuto(CelestialBody body)
        {
            if (_airStartAuto.TryGetValue(body.bodyName, out double cached))
                return cached;
            double result = 0;
            CelestialBody home = FlightGlobals.GetHomeBody();
            if (body.atmosphere && home != null && home.atmosphere)
            {
                double wanted = Density(home, AirStartHome);
                if (Density(body, 0) > wanted)
                {
                    double low = 0, high = body.atmosphereDepth;
                    for (int i = 0; i < 40; i++)
                    {
                        double mid = (low + high) / 2;
                        if (Density(body, mid) > wanted)
                            low = mid;
                        else
                            high = mid;
                    }
                    result = Math.Round(low / 1000) * 1000;
                }
            }
            _airStartAuto[body.bodyName] = result;
            return result;
        }

        private static double Density(CelestialBody body, double altitude) =>
            body.GetDensity(body.GetPressure(altitude), body.GetTemperature(altitude));

        public static string Describe() =>
            $"entry {(EntryAltitude.Val > 0 ? $"{EntryAltitude.Val / 1000:0.#} km" : "auto")}, " +
            $"periapsis {(Periapsis.Val > 0 ? $"{Periapsis.Val / 1000:0.#} km" : "auto")}, overshoot {Overshoot.Val / 1000:0.#} km, roll {Roll.Val:0.#}, entry {(GuideEntry ? "led" : "by hand")}, final {(GuideFinal ? "led" : "by hand")}, after entry {EntryOvershoot.Val / 1000:0.#} km, heat {HeatStart.Val * 100:0}-{HeatFull.Val * 100:0}%, " +
            $"air-breathers {(_airStart.Count > 0 ? string.Join(", ", _airStart.OrderBy(p => p.Key).Select(p => $"{p.Key} {p.Value / 1000:0.#} km")) : "auto")}, " +
            $"hover {(Hover ? $"at {HoverHeight.Val:0} m" : "off")}, {LandingEngines.Describe()}";

        public static void SaveIfChanged()
        {
            Load();
            if (Describe() != _saved)
                Save();
        }

        /// <summary>
        /// Everything but the last target. A landing profile (bodyName given) holds its body's air-breather altitude as
        /// AirStart, the settings file every body's as AIR_START nodes.
        /// </summary>
        public static void WriteTo(ConfigNode node, string bodyName = null)
        {
            if (bodyName != null)
                node.AddValue("AirStart", AirStartOf(bodyName));
            else
                foreach (KeyValuePair<string, double> pair in _airStart.OrderBy(p => p.Key))
                {
                    ConfigNode air = node.AddNode("AIR_START");
                    air.AddValue("body", pair.Key);
                    air.AddValue("altitude", pair.Value);
                }
            node.AddValue("EntryAltitude", EntryAltitude.Val);
            node.AddValue("Periapsis", Periapsis.Val);
            node.AddValue("Overshoot", Overshoot.Val);
            node.AddValue("Roll", Roll.Val);
            node.AddValue("GuideEntry", GuideEntry);
            node.AddValue("GuideFinal", GuideFinal);
            node.AddValue("EntryOvershoot", EntryOvershoot.Val);
            node.AddValue("HeatStart", HeatStart.Val);
            node.AddValue("HeatFull", HeatFull.Val);
            node.AddValue("Hover", Hover);
            node.AddValue("HoverHeight", HoverHeight.Val);
            LandingEngines.WriteTo(node);
        }

        public static void ReadFrom(ConfigNode node, string bodyName = null)
        {
            double value = 0;
            if (bodyName != null && node.TryGetValue("AirStart", ref value))
                SetAirStart(bodyName, value);
            foreach (ConfigNode air in node.GetNodes("AIR_START"))
            {
                string body = air.GetValue("body");
                if (!string.IsNullOrEmpty(body) && air.TryGetValue("altitude", ref value))
                    SetAirStart(body, value);
            }
            if (node.TryGetValue("EntryAltitude", ref value))
                EntryAltitude.Val = value;
            if (node.TryGetValue("Periapsis", ref value))
                Periapsis.Val = value;
            if (node.TryGetValue("Overshoot", ref value))
                Overshoot.Val = value;
            if (node.TryGetValue("Roll", ref value))
                Roll.Val = value;
            node.TryGetValue("GuideEntry", ref GuideEntry);
            node.TryGetValue("GuideFinal", ref GuideFinal);
            if (node.TryGetValue("EntryOvershoot", ref value))
                EntryOvershoot.Val = value;
            if (node.TryGetValue("HeatStart", ref value))
                HeatStart.Val = value;
            if (node.TryGetValue("HeatFull", ref value))
                HeatFull.Val = value;
            node.TryGetValue("Hover", ref Hover);
            if (node.TryGetValue("HoverHeight", ref value))
                HoverHeight.Val = value;
            LandingEngines.ReadFrom(node);
        }

        private static void SetAirStart(string bodyName, double altitude)
        {
            if (altitude > 0)
                _airStart[bodyName] = altitude;
            else
                _airStart.Remove(bodyName);
            if (_airStartBody == bodyName)
                AirStart.Val = altitude;
        }

        /// <summary>
        /// The defaults: altitudes from the body, the rest as the mod ships it (the "default" profile of any body; of the
        /// air-breather altitudes only that body's goes back to automatic).
        /// </summary>
        public static void ResetToDefaults(string bodyName)
        {
            SetAirStart(bodyName, 0);
            EntryAltitude.Val = 0;
            Periapsis.Val = 0;
            Overshoot.Val = 25000;
            Roll.Val = 0;
            GuideEntry = true;
            GuideFinal = true;
            EntryOvershoot.Val = 20000;
            HeatStart.Val = 0.85;
            HeatFull.Val = 0.95;
            Hover = false;
            HoverHeight.Val = 200;
            LandingEngines.Choices.Clear();
        }

        public static void Load()
        {
            if (_loaded)
                return;
            _loaded = true;
            try
            {
                if (File.Exists(FilePath))
                {
                    ConfigNode node = ConfigNode.Load(FilePath);
                    double value = 0;
                    if (node != null)
                    {
                        ReadFrom(node);
                        node.TryGetValue("LastTargetBody", ref LastTargetBody);
                        if (node.TryGetValue("LastTargetLat", ref value))
                            LastTargetLat = value;
                        if (node.TryGetValue("LastTargetLon", ref value))
                            LastTargetLon = value;
                    }
                }
            }
            catch (Exception e)
            {
                Log.Warning($"landing deorbit settings: cannot read {FilePath}: {e.Message}");
            }
            _saved = Describe();
        }

        private static void Save()
        {
            _saved = Describe();
            try
            {
                Directory.CreateDirectory(Path.GetDirectoryName(FilePath));
                var node = new ConfigNode();
                WriteTo(node);
                node.AddValue("LastTargetBody", LastTargetBody);
                node.AddValue("LastTargetLat", LastTargetLat);
                node.AddValue("LastTargetLon", LastTargetLon);
                node.Save(FilePath);
                Log.Info($"landing deorbit settings: {_saved}");
            }
            catch (Exception e)
            {
                Log.Warning($"landing deorbit settings: cannot write {FilePath}: {e.Message}");
            }
        }
    }
}
