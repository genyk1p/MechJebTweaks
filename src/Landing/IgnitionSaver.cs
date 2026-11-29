using System;
using System.Collections.Generic;
using System.Reflection;
using HarmonyLib;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// Saving ignitions (todo/eng-tz.md, round «ign», Л1–Л4; the helper they share). Kerbalism's engine failures (KEF) count an
    /// ignition at every start of an engine and add a failure chance past its passport rated_ignitions — and with round «ign» of
    /// the build the passport is per flight (a first stage: 1). An engine throttled to 0 in a pause of a burn and lit again has
    /// used one more. So our autopilots keep an idle throttle (Settings.IgnIdleThrottle, 0.2 %) instead of 0 while an engine of
    /// the vessel needs it — <see cref="HoldIdle"/>:
    /// - a rocket engine (ModuleEngines not burning air, LandingCheck.BurnsAir) with no minimum thrust (the game holds that one
    ///   itself) and not on a KSPIE part (WarpPlugin: their passports are large and the idle of a thermal nozzle is not linear);
    /// - its part has KEF's EngineFailures switched on and not broken, with a passport above 0;
    /// - KEF counts it running — its own field «running» (KEF checks every 0,5 s), not the autopilot's throttle: a pulse KEF did
    ///   not see is not an ignition;
    /// - engine failures are on in the game's difficulty settings (KEF's PreferencesEngineFailures; the «easy» preset turns them off).
    /// No Kerbalism or KEF, members changed, failures off, IgnIdleThrottle 0 — nothing is held, as before this round. Found by name
    /// (no reference): one line in KSP.log when not found.
    /// </summary>
    internal static class IgnitionSaver
    {
        private const string KefTypeName = "KERBALISM.EngineFailures.EngineFailures";
        private const string PrefsTypeName = "KERBALISM.EngineFailures.PreferencesEngineFailures";
        private const string ReliabilityTypeName = "KERBALISM.Reliability";

        private static bool _looked, _ready;
        private static Type _kef;
        private static FieldInfo _rated, _ignitions, _quality, _running, _broken, _prefsOn;
        private static PropertyInfo _prefsInstance;
        private static MethodInfo _effectiveIgnitions;
        // round «engmono» (Л4-em): the burn time window — optional, without them no time line (Л1–Л4 work on)
        private static FieldInfo _ratedDuration, _duration, _prefsChance;
        /// <summary>KEF's failure moment drawn at the first burn (EngineFailures.fail_duration, kept till the repair); null — not
        /// found, the window by the formula alone.</summary>
        private static FieldInfo _failDuration;
        private static MethodInfo _effectiveDuration;
        private static bool _timeFailed;

        /// <summary>KEF's earliest failure moment by burn time, a share of the passport ÷ the burn failure chance (KEF.cs:453-467:
        /// fail_duration = R ÷ chance × (0,4 + (1 − u^8))) — the window without risk.</summary>
        public const double SafeShare = 0.4;

        // KEF modules of the vessel with their part's rocket engines: rebuilt when the vessel or its part count changes, not every frame
        private static Vessel _vessel;
        private static int _parts = -1;
        private static readonly List<PartModule> Watched = new List<PartModule>();

        /// <summary>The highest idle throttle taken: the overheat guard's own low step (5 %). Above it the «idle» would switch
        /// the guard off for rockets with engine failures (a value in percent written as a fraction, «2» for 2 %).</summary>
        public const double IdleMax = 0.05;
        private static bool _idleWarned;

        /// <summary>The idle throttle, 0..IdleMax; 0 switches Л1–Л4 off.</summary>
        public static double Idle
        {
            get
            {
                double v = Settings.IgnIdleThrottle;
                if (!(v > 0))
                    return 0;
                if (v > IdleMax)
                {
                    if (!_idleWarned)
                        Log.Warning($"ign saver: IGNITION_SAVER IdleThrottle = {v} is above {IdleMax} (a fraction, 0.002 = 0.2 %) — {IdleMax} taken");
                    _idleWarned = true;
                    return IdleMax;
                }
                return v;
            }
        }

        /// <summary>
        /// True when an engine of <paramref name="vessel"/> must not be throttled to 0 (see the class); <paramref name="left"/> —
        /// the fewest ignitions left of those engines to their passport (with «quality», Kerbalism's EffectiveIgnitions; below 0 —
        /// an engine already past it), 0 when none. Never throws: a failure logs once and holds nothing.
        /// </summary>
        public static bool HoldIdle(Vessel vessel, out int left) => HoldIdle(vessel, out left, out _);

        /// <summary>
        /// As <see cref="HoldIdle(Vessel, out int)"/>; <paramref name="safeLeft"/> (round «engmono», Л4-em) — the fewest seconds of
        /// burn left without risk over the same engines: 0,4 ÷ chance × EffectiveDuration(quality, rated_operation_duration) −
        /// operation_duration (below 0 — past the window); once KEF has drawn the failure moment (fail_duration above 0, kept till
        /// the repair) — the smaller of that and fail_duration − operation_duration (Д-em-5 Б: a chance or a passport changed after
        /// the draw makes the formula promise too much; the drawn moment shows only where the formula is wrong). Only engines with
        /// rated_operation_duration above 1 (KEF counts no time below, KEF.cs:448). NaN when there is none, the burn failure chance
        /// is 0 or KEF's time fields are not found.
        /// </summary>
        public static bool HoldIdle(Vessel vessel, out int left, out double safeLeft)
        {
            left = 0;
            safeLeft = double.NaN;
            if (vessel == null || Idle <= 0 || !Look())
                return false;
            try
            {
                if (!FailuresOn())
                    return false;
                if (vessel != _vessel || vessel.parts.Count != _parts)
                    Collect(vessel);
                double chance = BurnChance();
                bool hold = false;
                foreach (PartModule m in Watched)
                {
                    if (m == null || !m.isEnabled || (bool)_broken.GetValue(m) || !(bool)_running.GetValue(m))
                        continue;
                    int rated = (int)_rated.GetValue(m);
                    if (rated <= 0)
                        continue;
                    bool quality = (bool)_quality.GetValue(m);
                    int m0 = Effective(quality, rated) - (int)_ignitions.GetValue(m);
                    left = hold ? Math.Min(left, m0) : m0;
                    hold = true;
                    if (chance > 0 && !_timeFailed)
                    {
                        try
                        {
                            double r = (double)_ratedDuration.GetValue(m);
                            if (r > 1)
                            {
                                double run = (double)_duration.GetValue(m);
                                double s = SafeShare / chance * EffectiveDuration(quality, r) - run;
                                if (_failDuration != null)
                                {
                                    double drawn = (double)_failDuration.GetValue(m);
                                    if (drawn > 0)
                                        s = Math.Min(s, drawn - run);
                                }
                                safeLeft = double.IsNaN(safeLeft) ? s : Math.Min(safeLeft, s);
                            }
                        }
                        catch (Exception e)
                        {
                            // only the optional time line goes; the idle throttle (Л1–Л4) works on
                            _timeFailed = true;
                            safeLeft = double.NaN;
                            Log.Error($"ign saver: reading the burn time failed — no time line in the overheat guard window: {e}");
                        }
                    }
                }
                return hold;
            }
            catch (Exception e)
            {
                Log.Error($"ign saver: reading Kerbalism engine failures failed, idle throttle not held: {e}");
                _ready = false;
                return false;
            }
        }

        private static void Collect(Vessel vessel)
        {
            _vessel = vessel;
            _parts = vessel.parts.Count;
            Watched.Clear();
            foreach (Part part in vessel.parts)
            {
                if (part.partInfo?.partUrl != null && part.partInfo.partUrl.StartsWith("WarpPlugin/", StringComparison.Ordinal))
                    continue;   // KSPIE: left as before (Л-«Общее»)
                bool rocket = false;
                PartModule kef = null;
                foreach (PartModule m in part.Modules)
                {
                    if (m is ModuleEngines e && !LandingCheck.BurnsAir(e) && e.minThrust <= 0)
                        rocket = true;
                    else if (_kef.IsInstanceOfType(m))
                        kef = m;
                }
                if (rocket && kef != null)
                    Watched.Add(kef);
            }
        }

        private static int Effective(bool quality, int rated) =>
            _effectiveIgnitions?.Invoke(null, new object[] { quality, rated }) is int i ? i : rated;

        private static double EffectiveDuration(bool quality, double rated) =>
            _effectiveDuration?.Invoke(null, new object[] { quality, rated }) is double d ? d : rated;

        /// <summary>KEF's burn failure chance of the game (the difficulty settings); 0 when its time fields were not found.</summary>
        private static double BurnChance()
        {
            if (_ratedDuration == null || _duration == null || _prefsChance == null)
                return 0;
            object prefs = _prefsInstance.GetValue(null, null);
            return prefs != null ? (float)_prefsChance.GetValue(prefs) : 0;
        }

        private static bool FailuresOn()
        {
            if (HighLogic.CurrentGame == null)
                return false;
            object prefs = _prefsInstance.GetValue(null, null);
            return prefs != null && (bool)_prefsOn.GetValue(prefs);
        }

        private static bool Look()
        {
            if (_looked)
                return _ready;
            _looked = true;
            try
            {
                _kef = AccessTools.TypeByName(KefTypeName);
                Type prefs = AccessTools.TypeByName(PrefsTypeName);
                if (_kef == null || prefs == null)
                {
                    Log.Info("ign saver: no Kerbalism engine failures — idle throttle not held (Л1–Л4 off)");
                    return false;
                }
                _rated = AccessTools.Field(_kef, "rated_ignitions");
                _ignitions = AccessTools.Field(_kef, "ignitions");
                _quality = AccessTools.Field(_kef, "quality");
                _running = AccessTools.Field(_kef, "running");
                _broken = AccessTools.Field(_kef, "broken");
                _prefsInstance = AccessTools.Property(prefs, "Instance");
                _prefsOn = AccessTools.Field(prefs, "engineFailures");
                if (_rated?.FieldType != typeof(int) || _ignitions?.FieldType != typeof(int) || _quality?.FieldType != typeof(bool)
                    || _running?.FieldType != typeof(bool) || _broken?.FieldType != typeof(bool) || _prefsInstance == null
                    || _prefsOn?.FieldType != typeof(bool))
                {
                    Log.Warning("ign saver: Kerbalism engine failures without the expected fields — idle throttle not held (Л1–Л4 off)");
                    return false;
                }
                Type reliability = AccessTools.TypeByName(ReliabilityTypeName);
                _effectiveIgnitions = reliability == null ? null
                    : AccessTools.Method(reliability, "EffectiveIgnitions", new[] { typeof(bool), typeof(int) });
                if (_effectiveIgnitions == null || _effectiveIgnitions.ReturnType != typeof(int))
                {
                    _effectiveIgnitions = null;
                    Log.Warning("ign saver: no KERBALISM.Reliability.EffectiveIgnitions — ignitions left counted without «quality»");
                }
                // Л4-em: the burn time window — optional (without it the window has no time line, the idle throttle works on)
                _ratedDuration = AccessTools.Field(_kef, "rated_operation_duration");
                _duration = AccessTools.Field(_kef, "operation_duration");
                _prefsChance = AccessTools.Field(prefs, "engineOperationFailureChance");
                _failDuration = AccessTools.Field(_kef, "fail_duration");
                if (_failDuration != null && _failDuration.FieldType != typeof(double))
                    _failDuration = null;
                if (_failDuration == null)
                    Log.Warning("ign saver: Kerbalism engine failures without fail_duration — the window without risk by the formula alone");
                if (_ratedDuration?.FieldType != typeof(double) || _duration?.FieldType != typeof(double) || _prefsChance?.FieldType != typeof(float))
                {
                    _ratedDuration = _duration = _prefsChance = null;
                    Log.Warning("ign saver: Kerbalism engine failures without rated_operation_duration / operation_duration / " +
                                "engineOperationFailureChance — no burn time line in the overheat guard window");
                }
                _effectiveDuration = reliability == null ? null
                    : AccessTools.Method(reliability, "EffectiveDuration", new[] { typeof(bool), typeof(double) });
                if (_ratedDuration != null && (_effectiveDuration == null || _effectiveDuration.ReturnType != typeof(double)))
                {
                    _effectiveDuration = null;
                    Log.Warning("ign saver: no KERBALISM.Reliability.EffectiveDuration — burn time without risk counted without «quality»");
                }
                _ready = true;
                Log.Info($"ign saver: Kerbalism engine failures found, idle throttle {Idle:P1}" + (Idle <= 0 ? " — 0: off" : ""));
            }
            catch (Exception e)
            {
                Log.Error($"ign saver: looking for Kerbalism engine failures failed — idle throttle not held: {e}");
                _ready = false;
            }
            return _ready;
        }
    }
}
