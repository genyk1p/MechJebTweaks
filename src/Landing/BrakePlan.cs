using System;
using System.Collections.Generic;
using System.IO;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// The planned braking against heating on the way down: the rocket engines along the axis at a throttle between
    /// two altitudes, pushing against the motion (the vessel falls tail first). The heat itself cannot be predicted
    /// well, so the player sets the plan from the last descents; the prediction with it shows where the vessel comes
    /// down if it brakes so. One plan for every vessel, kept in PluginData (later: in the landing profiles).
    /// </summary>
    internal static class BrakePlan
    {
        public static readonly EditableDoubleMult Top = new EditableDoubleMult(58000, 1000);
        public static readonly EditableDoubleMult Bottom = new EditableDoubleMult(22000, 1000);
        public static readonly EditableDoubleMult Throttle = new EditableDoubleMult(0.2, 0.01);

        private static int _enabled = -1;
        private static string _saved;

        private static string FilePath =>
            Path.Combine(KSPUtil.ApplicationRootPath, "GameData", "MechJebTweaks", "PluginData", "LandingBrake.cfg");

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
            }
        }

        /// <summary>The plan as a line for the log and the black box.</summary>
        public static string Describe() =>
            $"{Top.Val / 1000:0.#}-{Bottom.Val / 1000:0.#} km at {Throttle.Val * 100:0.#}%";

        /// <summary>The plan into a landing profile.</summary>
        public static void WriteTo(ConfigNode node)
        {
            node.AddValue("BrakeEnabled", Enabled);
            node.AddValue("BrakeTop", Top.Val);
            node.AddValue("BrakeBottom", Bottom.Val);
            node.AddValue("BrakeThrottle", Throttle.Val);
        }

        /// <summary>The plan from a landing profile (written to PluginData as the current one).</summary>
        public static void ReadFrom(ConfigNode node)
        {
            if (_enabled < 0)
                Load();
            bool enabled = false;
            double value = 0;
            if (node.TryGetValue("BrakeEnabled", ref enabled))
                _enabled = enabled ? 1 : 0;
            if (node.TryGetValue("BrakeTop", ref value))
                Top.Val = value;
            if (node.TryGetValue("BrakeBottom", ref value))
                Bottom.Val = value;
            if (node.TryGetValue("BrakeThrottle", ref value))
                Throttle.Val = value;
            Save();
        }

        /// <summary>
        /// The default plan for a body: on, the band at the same shares of the atmosphere's height as 58-22 km on JNSQ
        /// Kerbin (80 km), 20 % throttle.
        /// </summary>
        public static void ResetToDefaults(CelestialBody body)
        {
            if (_enabled < 0)
                Load();
            _enabled = 1;
            double depth = body.atmosphere ? body.atmosphereDepth : 80000;
            Top.Val = Math.Round(depth * 0.725 / 1000) * 1000;
            Bottom.Val = Math.Round(depth * 0.275 / 1000) * 1000;
            Throttle.Val = 0.2;
            Save();
        }

        /// <summary>Writes the plan when an edited field changed it (called by the window every frame).</summary>
        public static void SaveIfChanged()
        {
            if (_enabled < 0)
                Load();
            if (Describe() != _saved)
                Save();
        }

        private static void Load()
        {
            _enabled = 0;
            try
            {
                if (File.Exists(FilePath))
                {
                    ConfigNode node = ConfigNode.Load(FilePath);
                    bool enabled = false;
                    double value = 0;
                    if (node != null)
                    {
                        if (node.TryGetValue("Enabled", ref enabled))
                            _enabled = enabled ? 1 : 0;
                        if (node.TryGetValue("Top", ref value))
                            Top.Val = value;
                        if (node.TryGetValue("Bottom", ref value))
                            Bottom.Val = value;
                        if (node.TryGetValue("Throttle", ref value))
                            Throttle.Val = value;
                    }
                }
            }
            catch (Exception e)
            {
                Log.Warning($"landing brake plan: cannot read {FilePath}: {e.Message}");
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
                node.AddValue("Enabled", _enabled > 0);
                node.AddValue("Top", Top.Val);
                node.AddValue("Bottom", Bottom.Val);
                node.AddValue("Throttle", Throttle.Val);
                node.Save(FilePath);
                Log.Info($"landing brake plan: {(_enabled > 0 ? "on" : "off")}, {_saved}");
            }
            catch (Exception e)
            {
                Log.Warning($"landing brake plan: cannot write {FilePath}: {e.Message}");
            }
        }

        /// <summary>
        /// Thrust of the rocket engines along the axis at the plan's throttle, kN, and their propellant flow, t/s
        /// (vacuum Isp). The air-breathers are left out: whether they get air is not known ahead.
        /// </summary>
        public static void Engines(IList<Part> parts, Vector3d nose, out double thrust, out double massFlow, out int count) =>
            Engines(parts, nose, Throttle.Val, out thrust, out massFlow, out count);

        /// <summary>The same at a given throttle (the landing autopilot's entry braking); <paramref name="surface"/> — a body: the thrust they have at its sea level, not in vacuum.</summary>
        public static void Engines(IList<Part> parts, Vector3d nose, double throttle, out double thrust, out double massFlow, out int count, CelestialBody surface = null)
        {
            thrust = massFlow = 0;
            count = 0;
            throttle = Math.Max(0, Math.Min(1, throttle));
            // The vacuum part of the landing profile when the player chose one (decision 3), else the rockets.
            HashSet<Part> vacuum = parts.Count > 0 ? LandingEngines.VacuumParts(parts[0].vessel) : null;
            foreach (Part part in parts)
            {
                if (vacuum != null && !vacuum.Contains(part))
                    continue;
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                {
                    if (!engine.isEnabled || vacuum == null && LandingCheck.BurnsAir(engine))
                        continue;
                    double along = Vector3d.Dot(LandingCheck.ThrustDirection(engine), nose);
                    if (along < 0.5)
                        continue;
                    double full = engine.maxThrust * engine.thrustPercentage / 100.0;
                    double isp = engine.atmosphereCurve != null ? engine.atmosphereCurve.Evaluate(0f) : 0;
                    thrust += throttle * full * along * (surface != null ? LandingCheck.SurfaceShare(engine, surface) : 1);
                    if (isp > 0)
                        massFlow += throttle * full / (isp * PhysicsGlobals.GravitationalAcceleration);
                    count++;
                }
            }
        }
    }
}
