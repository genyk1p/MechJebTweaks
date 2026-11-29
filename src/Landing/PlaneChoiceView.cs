using System;
using KSP.Localization;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// The plane turns offered in the landing window (decision 2: the ways and their price in m/s are shown, the
    /// player picks one): computed when the vessel or the target changes, every RefreshSeconds, or on the button; the
    /// pick is kept across the refreshes by its kind and wait.
    /// </summary>
    internal static class PlaneChoiceView
    {
        private const float RefreshSeconds = 120;

        private static PlanePlanner.Choice _choice;
        private static Vessel _vessel;
        private static double _lat = double.NaN, _lon = double.NaN;
        private static float _computedAt;
        private static double _computedUT;
        private static string _selectedKey;

        /// <summary>The picked way, or null (none needed or none picked).</summary>
        public static PlanePlanner.Option Selected
        {
            get
            {
                if (_choice == null || _choice.Fine || _selectedKey == null)
                    return null;
                return _choice.Options.Find(o => Key(o) == _selectedKey);
            }
        }

        /// <summary>When the picked low turn's landing must come at the latest (UT), for the autopilot.</summary>
        public static double SelectedUntil(PlanePlanner.Option option) => _computedUT + option.Window;

        private static string Key(PlanePlanner.Option o) => o.Turn.High ? "high" : "low:" + Math.Round(o.Window);

        public static PlanePlanner.Choice Current(Vessel vessel, bool force = false)
        {
            // the plane is chosen from space only: on the ground or in the air the "orbit" is meaningless
            CelestialBody body = vessel.mainBody;
            if (vessel.LandedOrSplashed || body.atmosphere && vessel.altitude < body.atmosphereDepth)
            {
                _choice = null;
                return null;
            }
            var snap = new LandingPrediction.Snapshot { Vessel = vessel, Body = vessel.mainBody };
            LandingPrediction.ReadTarget(vessel, snap);
            if (!snap.HasTarget)
                return null;
            if (force || _choice == null || _vessel != vessel || snap.TargetLatitude != _lat || snap.TargetLongitude != _lon
                || Time.realtimeSinceStartup - _computedAt > RefreshSeconds)
            {
                if (_vessel != vessel || snap.TargetLatitude != _lat || snap.TargetLongitude != _lon)
                    _selectedKey = null;
                _vessel = vessel;
                _lat = snap.TargetLatitude;
                _lon = snap.TargetLongitude;
                _computedAt = Time.realtimeSinceStartup;
                _computedUT = Planetarium.GetUniversalTime();
                try
                {
                    _choice = PlanePlanner.Options(vessel, LandingAutopilot.DefaultDeorbitWait(vessel.orbit), LandingAutopilot.CrossLimit);
                    Log.Info($"landing plane: {Describe(_choice)}");
                }
                catch (Exception e)
                {
                    Log.Error($"landing plane: {e}");
                    _choice = new PlanePlanner.Choice { Problem = "#LOC_MJTweaks_LA_ErrNoPlane" };
                }
            }
            return _choice;
        }

        /// <summary>Why the autopilot cannot start for the plane (localized), or null.</summary>
        public static string Reason(Vessel vessel)
        {
            PlanePlanner.Choice choice = Current(vessel);
            if (choice == null)
                return null;
            if (choice.Problem != null && !choice.Fine)
                return Localizer.Format(choice.Problem);
            if (!choice.Fine && Selected == null)
                return Localizer.Format("#LOC_MJTweaks_PL_Choose");
            return null;
        }

        public static void Draw(Vessel vessel, GUIStyle warning)
        {
            PlanePlanner.Choice choice = Current(vessel);
            if (choice == null || choice.Fine)
                return;
            GUILayout.BeginVertical(GUI.skin.box);
            GUILayout.Label(Localizer.Format("#LOC_MJTweaks_PL_Needed"), warning);
            double now = Planetarium.GetUniversalTime();
            double period = vessel.orbit.period;
            foreach (PlanePlanner.Option o in choice.Options)
            {
                PlanePlanner.Turn t = o.Turn;
                string text = t.High
                    ? Localizer.Format("#LOC_MJTweaks_PL_High", (o.ApoapsisRadius - vessel.mainBody.Radius) / 1000 >= 10000
                            ? ((o.ApoapsisRadius - vessel.mainBody.Radius) / 1e6).ToString("0.#") + " Mm"
                            : ((o.ApoapsisRadius - vessel.mainBody.Radius) / 1000).ToString("0") + " km",
                        t.DeltaV.ToString("0"), Duration(t.LandUT - now), (Math.Abs(t.Angle) * Mathf.Rad2Deg).ToString("0.#"))
                    : Localizer.Format("#LOC_MJTweaks_PL_Low", t.DeltaV.ToString("0"), Duration(t.LandUT - now),
                        (Math.Abs(t.Angle) * Mathf.Rad2Deg).ToString("0.#"));
                if (!double.IsNaN(o.BurnSeconds))
                    text += Localizer.Format("#LOC_MJTweaks_PL_Burn", o.BurnSeconds.ToString("0"));
                bool picked = _selectedKey == Key(o);
                if (GUILayout.Toggle(picked, text) != picked)
                    _selectedKey = picked ? null : Key(o);
                if (o.BurnSeconds > period / 10)
                    GUILayout.Label(Localizer.Format("#LOC_MJTweaks_PL_LongBurn"), warning);
            }
            if (choice.Problem != null)
                GUILayout.Label(Localizer.Format(choice.Problem), warning);
            if (GUILayout.Button(Localizer.Format("#LOC_MJTweaks_PL_Recount")))
                Current(vessel, true);
            GUILayout.EndVertical();
        }

        public static string Duration(double seconds)
        {
            seconds = Math.Max(0, seconds);
            int hours = (int)(seconds / 3600);
            int minutes = (int)((seconds - hours * 3600) / 60);
            return hours > 0 ? Localizer.Format("#LOC_MJTweaks_PL_Hours", hours, minutes) : Localizer.Format("#LOC_MJTweaks_PL_Minutes", minutes);
        }

        private static string Describe(PlanePlanner.Choice c)
        {
            if (c.Problem != null && c.Options.Count == 0)
                return $"{c.Problem} ({c.Milliseconds:F0} ms)";
            if (c.Fine)
                return $"no turn needed, the target {Math.Abs(c.Default.Angle) * Mathf.Rad2Deg:F2}° off the plane on the pass in " +
                       $"{c.Default.LandUT - Planetarium.GetUniversalTime():F0} s ({c.Milliseconds:F0} ms)";
            string text = $"turn needed ({c.Milliseconds:F0} ms):";
            foreach (PlanePlanner.Option o in c.Options)
                text += o.Turn.High
                    ? $" high via {(o.ApoapsisRadius - _vessel.mainBody.Radius) / 1000:F0} km: {o.Turn.DeltaV:F0} m/s (raise {o.Turn.RaiseDeltaV:F0} x2, turn {Math.Abs(o.Turn.Angle) * Mathf.Rad2Deg:F1}° for {o.Turn.TurnDeltaV:F0}), landing in {o.Turn.LandUT - _computedUT:F0} s;"
                    : $" low within {o.Window:F0} s: {o.Turn.DeltaV:F0} m/s, turn {Math.Abs(o.Turn.Angle) * Mathf.Rad2Deg:F2}°, landing in {o.Turn.LandUT - _computedUT:F0} s;";
            return text;
        }
    }
}
