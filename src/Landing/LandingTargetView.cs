using System;
using System.Collections.Generic;
using System.Globalization;
using System.Reflection;
using KSP.Localization;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// The target block of the landing window: what MechJeb's landing guidance window offers for the landing point —
    /// coordinates typed in, a pick on the map, the list of landing sites (MechJeb's config, launch sites, statics,
    /// waypoints), 10 m nudges — together with the player's own points (decision 9), so the target is set without
    /// going to MechJeb. The target itself stays MechJeb's position target.
    /// </summary>
    internal static class LandingTargetView
    {
        private const double NudgeMetres = 10;

        private class Entry
        {
            public string Name, Shown;
            public double Latitude, Longitude;
            public bool Own;
        }

        private static string _lat = string.Empty, _lon = string.Empty, _ownName = string.Empty;
        private static double _shownLat = double.NaN, _shownLon = double.NaN;
        private static bool _badInput, _initTried;
        private static int _siteIndex;
        private static readonly object ComboOwner = new object();

        /// <summary>The target line; with <paramref name="editable"/> also the ways to set it.</summary>
        public static void Draw(MechJebCore core, Vessel vessel, bool editable, GUIStyle warning, GUIStyle wrap)
        {
            CelestialBody body = vessel.mainBody;
            MechJebModuleTargetController target = core.Target;
            var snap = new LandingPrediction.Snapshot { Vessel = vessel, Body = body };
            LandingPrediction.ReadTarget(vessel, snap);
            bool point = snap.HasTarget && !(target.Target is Vessel);
            List<Entry> sites = Sites(core, body);

            if (snap.HasTarget)
            {
                string name = snap.TargetName;
                if (point)
                {
                    DeorbitSettings.RememberTarget(body, snap.TargetLatitude, snap.TargetLongitude);
                    Entry site = sites.Find(s => Same(s.Latitude, snap.TargetLatitude) && Same(s.Longitude, snap.TargetLongitude));
                    if (site != null)
                        name = site.Shown;
                }
                GuiUtils.SimpleLabel(Localizer.Format("#LOC_MJTweaks_LD_Target"), name);
                if (snap.BesideMetres > 0)
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LT_Beside", snap.BesideMetres.ToString("F0"), snap.TargetName), wrap);
                double altitude = body.TerrainAltitude(snap.TargetLatitude, snap.TargetLongitude, true);
                string where = $"{Format(snap.TargetLatitude)}°, {Format(snap.TargetLongitude)}°";
                if (body.ocean && altitude < 0)
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LT_Sea", where, (-altitude).ToString("F0")), warning);
                else
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LT_Where", where, altitude.ToString("F0"),
                        body.GetExperimentBiomeSafe(snap.TargetLatitude, snap.TargetLongitude)), wrap);
            }
            else
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LD_NoTarget"), wrap);
            if (!editable)
                return;

            if (!snap.HasTarget)
            {
                // MechJeb does not keep its point target in the save: the last one back with a click.
                DeorbitSettings.Load();
                if (DeorbitSettings.LastTargetBody == body.bodyName &&
                    GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LD_LastTarget", DeorbitSettings.LastTargetLat.ToString("F3"),
                        DeorbitSettings.LastTargetLon.ToString("F3"))))
                    Set(core, body, DeorbitSettings.LastTargetLat, DeorbitSettings.LastTargetLon, "last target");
            }

            // The typed coordinates follow the target whenever it changes (a site, the map, a nudge), not while typing.
            if (point && (snap.TargetLatitude != _shownLat || snap.TargetLongitude != _shownLon))
            {
                _shownLat = snap.TargetLatitude;
                _shownLon = snap.TargetLongitude;
                _lat = Format(_shownLat);
                _lon = Format(_shownLon);
                _badInput = false;
            }
            GUILayout.BeginHorizontal();
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LT_Lat"), GUILayout.ExpandWidth(false));
            _lat = GUILayout.TextField(_lat, GUILayout.Width(85f));
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LT_Lon"), GUILayout.ExpandWidth(false));
            _lon = GUILayout.TextField(_lon, GUILayout.Width(85f));
            if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LT_Set"), GUILayout.ExpandWidth(false)))
            {
                _badInput = !TryAngle(_lat, 90, out double lat) | !TryAngle(_lon, 360, out double lon);
                if (!_badInput)
                    Set(core, body, lat, lon, "typed in");
            }
            GUILayout.EndHorizontal();
            if (_badInput)
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LT_BadInput"), warning);

            if (point)
            {
                GUILayout.BeginHorizontal();
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LT_Nudge", NudgeOf(body, snap.TargetAltitude).ToString("F0")), GUILayout.ExpandWidth(true));
                if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LT_North"), GUILayout.ExpandWidth(false)))
                    Nudge(core, body, snap, NudgeMetres, 0, "north");
                if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LT_South"), GUILayout.ExpandWidth(false)))
                    Nudge(core, body, snap, -NudgeMetres, 0, "south");
                if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LT_West"), GUILayout.ExpandWidth(false)))
                    Nudge(core, body, snap, 0, -NudgeMetres, "west");
                if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LT_East"), GUILayout.ExpandWidth(false)))
                    Nudge(core, body, snap, 0, NudgeMetres, "east");
                GUILayout.EndHorizontal();
            }

            if (target.pickingPositionTarget)
            {
                GUILayout.BeginHorizontal();
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LT_Picking", body.displayName.LocalizeRemoveGender()), wrap, GUILayout.ExpandWidth(true));
                if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LT_Cancel"), GUILayout.ExpandWidth(false)))
                    target.StopPickPositionTargetOnMap();
                GUILayout.EndHorizontal();
            }
            else if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LT_Map")))
            {
                Log.Info($"landing target: picking on the map of {body.bodyName}");
                target.PickPositionTargetOnMap();
            }

            if (sites.Count > 0)
            {
                GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LT_Sites", body.displayName.LocalizeRemoveGender()));
                _siteIndex = Mathf.Clamp(_siteIndex, 0, sites.Count - 1);
                GUILayout.BeginHorizontal();
                _siteIndex = GuiUtils.ComboBox.Box(_siteIndex, sites.ConvertAll(s => s.Shown).ToArray(), ComboOwner);
                _siteIndex = Mathf.Clamp(_siteIndex, 0, sites.Count - 1);
                Entry picked = sites[_siteIndex];
                if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LP_SetTarget"), GUILayout.ExpandWidth(false)))
                    Set(core, body, picked.Latitude, picked.Longitude, $"site \"{picked.Name}\"");
                if (picked.Own && GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LP_Delete"), GUILayout.ExpandWidth(false)))
                    LandingSites.Forget(body, picked.Name);
                GUILayout.EndHorizontal();
            }

            GUILayout.BeginHorizontal();
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_LT_Own"), GUILayout.ExpandWidth(false));
            _ownName = GUILayout.TextField(_ownName, GUILayout.ExpandWidth(true));
            if (snap.HasTarget && GUILayout.Button(Localizer.Format("#LOC_MJTweaks_LP_Remember"), GUILayout.ExpandWidth(false)) &&
                _ownName.Trim().Length > 0)
            {
                LandingSites.Remember(body, _ownName, snap.TargetLatitude, snap.TargetLongitude);
                _ownName = string.Empty;
            }
            GUILayout.EndHorizontal();
        }

        /// <summary>MechJeb's landing sites on this body (in its order), then the player's own, marked with a star.</summary>
        private static List<Entry> Sites(MechJebCore core, CelestialBody body)
        {
            var result = new List<Entry>();
            List<MechJebModuleLandingGuidance.LandingSite> mechJeb = MechJebModuleLandingGuidance.LandingSites;
            if (mechJeb == null && !_initTried)
            {
                // MechJeb builds its list when its landing guidance starts; if it has not, ask it once.
                _initTried = true;
                try
                {
                    MechJebModuleLandingGuidance guidance = core.GetComputerModule<MechJebModuleLandingGuidance>();
                    typeof(MechJebModuleLandingGuidance).GetMethod("InitLandingSitesList", BindingFlags.Instance | BindingFlags.NonPublic)
                        ?.Invoke(guidance, null);
                    mechJeb = MechJebModuleLandingGuidance.LandingSites;
                }
                catch (Exception e)
                {
                    Log.Warning($"landing target: MechJeb's landing sites unavailable: {e.Message}");
                }
            }
            if (mechJeb != null)
                foreach (MechJebModuleLandingGuidance.LandingSite site in mechJeb)
                    if (site.Body == body)
                        result.Add(new Entry { Name = site.Name, Shown = site.Name, Latitude = site.Latitude, Longitude = site.Longitude });
            foreach (LandingSites.Site site in LandingSites.Of(body))
                result.Add(new Entry { Name = site.Name, Shown = "★ " + site.Name, Latitude = site.Latitude, Longitude = site.Longitude, Own = true });
            return result;
        }

        private static void Set(MechJebCore core, CelestialBody body, double lat, double lon, string how)
        {
            lon = Normalize(lon);
            core.Target.SetPositionTarget(body, lat, lon);
            Log.Info($"landing target: {how}: {lat:F5}°, {lon:F5}° on {body.bodyName}");
        }

        /// <summary>MechJeb keeps the target in whole seconds of arc: a move is of whole ones, one at the least.</summary>
        private static double Seconds(double degrees) =>
            degrees == 0 ? 0 : Math.Sign(degrees) * Math.Max(1, Math.Round(Math.Abs(degrees) * 3600)) / 3600;

        /// <summary>What a press moves the point by to the north, m: about 10, in whole seconds of arc of this body.</summary>
        private static double NudgeOf(CelestialBody body, double altitude)
        {
            double radius = body.Radius + Math.Max(0, altitude);
            return Seconds(NudgeMetres / radius * Mathf.Rad2Deg) * Mathf.Deg2Rad * radius;
        }

        /// <summary>Moves the point by metres north and east on the ground.</summary>
        private static void Nudge(MechJebCore core, CelestialBody body, LandingPrediction.Snapshot snap, double north, double east, string how)
        {
            double radius = body.Radius + Math.Max(0, snap.TargetAltitude);
            double lat = snap.TargetLatitude + Seconds(north / radius * Mathf.Rad2Deg);
            double cos = Math.Max(0.01, Math.Cos(snap.TargetLatitude * Mathf.Deg2Rad));
            double lon = snap.TargetLongitude + Seconds(east / (radius * cos) * Mathf.Rad2Deg);
            Set(core, body, Math.Max(-90, Math.Min(90, lat)), lon, $"{NudgeOf(body, snap.TargetAltitude):F0} m {how}");
        }

        /// <summary>
        /// Degrees as the player types them: "5.25", "5,25", "−5.25", "5.25 S" or "5,25 Ю" (south and west negative).
        /// </summary>
        private static bool TryAngle(string text, double limit, out double value)
        {
            value = double.NaN;
            string s = (text ?? string.Empty).Trim().Replace('−', '-').Replace(',', '.').Replace("°", string.Empty);
            if (s.Length == 0)
                return false;
            double sign = 1;
            char last = char.ToUpperInvariant(s[s.Length - 1]);
            if ("NSEWСЮВЗ".IndexOf(last) >= 0)
            {
                if ("SWЮЗ".IndexOf(last) >= 0)
                    sign = -1;
                s = s.Substring(0, s.Length - 1).Trim();
            }
            if (!double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out value) || double.IsNaN(value) ||
                double.IsInfinity(value) || Math.Abs(value) > limit)
                return false;
            value *= sign;
            return true;
        }

        private static double Normalize(double lon) => ((lon + 180) % 360 + 360) % 360 - 180;

        private static bool Same(double a, double b) => Math.Abs(Normalize(a - b)) < 1.5e-4;   // half a second of arc, MechJeb's rounding

        private static string Format(double degrees) => degrees.ToString("0.#####", CultureInfo.InvariantCulture);
    }
}
