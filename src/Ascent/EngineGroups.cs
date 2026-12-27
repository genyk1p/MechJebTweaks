using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using HarmonyLib;
using KSP.Localization;
using UnityEngine;

namespace MechJebTweaks.Ascent
{
    internal enum EngineRun { Keep, On, Off }

    /// <summary>What a range does with one engine group: run state and propellant mode (null = keep).</summary>
    internal class EngineChoice
    {
        public string Key;
        public string Title;
        public EngineRun Run;
        public string Mode;

        public bool DoesSomething => Run != EngineRun.Keep || Mode != null;
    }

    /// <summary>
    /// An engine and its symmetry counterparts. Known in a profile by part name, size and order among groups of
    /// the same part and size ("ThermalAirospikeHybrid|4|0").
    /// </summary>
    internal class EngineGroup
    {
        public enum Kinds { Plain, MultiMode, KspieThermal }

        public string Key;
        public string PartName;
        public string Title;
        public int Count;
        public int Stage;
        public Kinds Kind;
        public readonly List<Part> Parts = new List<Part>();

        /// <summary>Modes that can be chosen on this vessel, by their KSPIE / stock name.</summary>
        public readonly List<string> Modes = new List<string>();

        /// <summary>What the game calls a mode in the menu of the part («Booster»), where the name in Modes is an inner one («S1SRB_Abort»).</summary>
        public readonly Dictionary<string, string> ModeTitles = new Dictionary<string, string>();

        /// <summary>Solid fuel burns to its end: the game does not shut it down.</summary>
        public bool CanStop = true;
        /// <summary>Shut down once, some engines do not light again.</summary>
        public bool CanRelight = true;

        public string ModeLabel(string mode) =>
            mode != null && ModeTitles.TryGetValue(mode, out string title) ? Localizer.Format(title).LocalizeRemoveGender() : EngineGroups.ModeLabel(mode);

        public string Label => $"{Title} ×{Count} ({Localizer.Format("#LOC_MJTweaks_EG_Stage", Stage)})";
    }

    /// <summary>
    /// Engine groups of a vessel and their propellant modes; switching engines and modes for the altitude ranges;
    /// checking a range set against a vessel.
    ///
    /// Modes: stock MultiModeEngine (its two engine IDs) and KSP Interstellar Extended thermal nozzles
    /// (ThermalEngineController and subclasses: the propellant list by guiName). A KSPIE mode is offered when KSPIE
    /// itself would accept it (the same test as its SetupPropellants: resources known, tech, upgrade, reactor core
    /// temperature and cooling, atom and propellant types) and the vessel can store every propellant (capacity
    /// above zero — KSPIE looks at the amount at the moment of switching). KSPIE is read by reflection; without it
    /// those engines are plain on/off. Other engines (KSPIE electric and chemical included) are on/off only.
    /// </summary>
    internal static class EngineGroups
    {
        private const string ThermalController = "ThermalEngineController";

        private static Vessel _cachedVessel;
        private static int _cachedParts;
        private static float _cachedAt;
        private static List<EngineGroup> _cached;

        private static MethodInfo _hasTech;
        private static MethodInfo _hasTechNotEmpty;
        private static bool _kspieLooked;

        /// <summary>The vessel's engine groups, recomputed at most once a second or when the part count changes.</summary>
        public static List<EngineGroup> Of(Vessel vessel)
        {
            if (vessel == null)
                return new List<EngineGroup>();
            if (_cached != null && vessel == _cachedVessel && vessel.parts.Count == _cachedParts && Time.realtimeSinceStartup - _cachedAt < 1f)
                return _cached;
            _cached = Scan(vessel);
            _cachedVessel = vessel;
            _cachedParts = vessel.parts.Count;
            _cachedAt = Time.realtimeSinceStartup;
            return _cached;
        }

        private static List<EngineGroup> Scan(Vessel vessel)
        {
            var groups = new List<EngineGroup>();
            var seen = new HashSet<Part>();
            List<Part> parts = vessel.parts;
            for (int i = 0; i < parts.Count; i++)
            {
                Part part = parts[i];
                if (seen.Contains(part) || part.FindModuleImplementing<ModuleEngines>() == null)
                    continue;
                var group = new EngineGroup
                {
                    PartName = part.partInfo?.name ?? part.name,
                    Title = part.partInfo?.title ?? part.name,
                    Stage = part.inverseStage
                };
                group.Parts.Add(part);
                seen.Add(part);
                foreach (Part twin in part.symmetryCounterparts)
                    if (twin != null && twin.vessel == vessel && seen.Add(twin))
                        group.Parts.Add(twin);
                group.Count = group.Parts.Count;
                FillModes(group, vessel);
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                {
                    group.CanStop &= engine.allowShutdown;
                    group.CanRelight &= engine.allowRestart;
                }
                groups.Add(group);
            }

            foreach (IGrouping<string, EngineGroup> same in groups.GroupBy(g => g.PartName + "|" + g.Count))
            {
                int n = 0;
                foreach (EngineGroup g in same)
                    g.Key = same.Key + "|" + n++;
            }
            return groups;
        }

        private static void FillModes(EngineGroup group, Vessel vessel)
        {
            Part part = group.Parts[0];
            MultiModeEngine multi = part.FindModuleImplementing<MultiModeEngine>();
            if (multi != null)
            {
                group.Kind = EngineGroup.Kinds.MultiMode;
                group.Modes.Add(multi.primaryEngineID);
                group.Modes.Add(multi.secondaryEngineID);
                if (!string.IsNullOrEmpty(multi.primaryEngineModeDisplayName))
                    group.ModeTitles[multi.primaryEngineID] = multi.primaryEngineModeDisplayName;
                if (!string.IsNullOrEmpty(multi.secondaryEngineModeDisplayName))
                    group.ModeTitles[multi.secondaryEngineID] = multi.secondaryEngineModeDisplayName;
                return;
            }
            PartModule thermal = Thermal(part);
            if (thermal != null)
            {
                group.Kind = EngineGroup.Kinds.KspieThermal;
                try
                {
                    if (Get(thermal, "fuelConfigNodes") is ConfigNode[] nodes)
                        foreach (ConfigNode node in nodes)
                        {
                            string name = node.GetValue("guiName");
                            if (!string.IsNullOrEmpty(name) && !group.Modes.Contains(name) && KspieModeValid(thermal, node, vessel))
                                group.Modes.Add(name);
                        }
                }
                catch (Exception e)
                {
                    Log.Warning($"engine groups: cannot read KSPIE modes of {group.Title}: {e.Message}");
                }
                return;
            }
            group.Kind = EngineGroup.Kinds.Plain;
        }

        private static PartModule Thermal(Part part)
        {
            foreach (PartModule module in part.Modules)
                for (Type t = module.GetType(); t != null; t = t.BaseType)
                    if (t.Name == ThermalController)
                        return module;
            return null;
        }

        /// <summary>The test of KSPIE's ThermalEngineController.SetupPropellants, without switching anything.</summary>
        private static bool KspieModeValid(PartModule controller, ConfigNode node, Vessel vessel)
        {
            object reactor = Get(controller, "AttachedReactor");
            if (reactor == null)
                return false;
            LookUpKspie();

            foreach (ConfigNode p in node.GetNodes("PROPELLANT"))
            {
                string name = p.GetValue("name");
                string storage = p.HasValue("storageName") ? p.GetValue("storageName") : name;
                if (string.IsNullOrEmpty(name) || PartResourceLibrary.Instance.GetDefinition(name) == null)
                    return false;
                PartResourceDefinition stored = PartResourceLibrary.Instance.GetDefinition(storage);
                if (stored == null)
                    return false;
                vessel.GetConnectedResourceTotals(stored.id, out double _, out double capacity);
                if (!(capacity > 0))
                    return false;
            }

            string tech = node.HasValue("TechRequirement") ? node.GetValue("TechRequirement") : string.Empty;
            if (!HasTech(tech, false))
                return false;
            if (Flag(node, "RequiresUpgrade") && !(Get(controller, "isupgraded") is bool up && up))
                return false;
            if (Number(node, "minimumCoreTemp", 0) > Convert.ToDouble(Get(reactor, "MaxCoreTemperature") ?? double.MaxValue))
                return false;
            if (Number(node, "coolingFactor", 1) < Convert.ToDouble(Get(reactor, "MinCoolingFactor") ?? 0.0))
                return false;
            if (Flag(node, "isLFO") && !HasTech(Get(controller, "afterburnerTechReq") as string ?? string.Empty, true))
                return false;

            int atom = node.HasValue("atomType") ? int.Parse(node.GetValue("atomType")) : 1;
            int prop = node.HasValue("propType") ? int.Parse(node.GetValue("propType")) : 1;
            int reactorAtoms = Convert.ToInt32(Get(reactor, "SupportedPropellantAtoms") ?? 511);
            int reactorTypes = Convert.ToInt32(Get(reactor, "SupportedPropellantTypes") ?? 511);
            int engineAtoms = Convert.ToInt32(Get(controller, "supportedPropellantAtoms") ?? 511);
            int engineTypes = Convert.ToInt32(Get(controller, "supportedPropellantTypes") ?? 511);
            return (atom & reactorAtoms) == atom && (atom & engineAtoms) == atom
                   && (prop & reactorTypes) == prop && (prop & engineTypes) == prop;
        }

        private static void LookUpKspie()
        {
            if (_kspieLooked)
                return;
            _kspieLooked = true;
            Type helper = AccessTools.TypeByName("FNPlugin.PluginHelper");
            _hasTech = helper != null ? AccessTools.Method(helper, "HasTechRequirementOrEmpty") : null;
            _hasTechNotEmpty = helper != null ? AccessTools.Method(helper, "HasTechRequirementAndNotEmpty") : null;
            if (_hasTech == null || _hasTechNotEmpty == null)
                Log.Warning("engine groups: KSPIE PluginHelper tech checks not found, KSPIE tech requirements not checked");
        }

        private static bool HasTech(string tech, bool notEmpty)
        {
            MethodInfo check = notEmpty ? _hasTechNotEmpty : _hasTech;
            if (check == null)
                return !notEmpty || tech.Length > 0;
            return check.Invoke(null, new object[] { tech }) is bool ok && ok;
        }

        private static bool Flag(ConfigNode node, string name) =>
            node.HasValue(name) && bool.TryParse(node.GetValue(name), out bool v) && v;

        private static double Number(ConfigNode node, string name, double fallback) =>
            node.HasValue(name) && double.TryParse(node.GetValue(name), System.Globalization.NumberStyles.Float,
                System.Globalization.CultureInfo.InvariantCulture, out double v) ? v : fallback;

        /// <summary>A field or property by name, public or not, including explicit interface implementations.</summary>
        private static object Get(object obj, string name)
        {
            if (obj == null)
                return null;
            Type type = obj.GetType();
            FieldInfo field = AccessTools.Field(type, name);
            if (field != null)
                return field.GetValue(obj);
            PropertyInfo property = AccessTools.Property(type, name);
            if (property != null)
                return property.GetValue(obj, null);
            foreach (Type iface in type.GetInterfaces())
            {
                PropertyInfo p = iface.GetProperty(name);
                if (p != null)
                    return p.GetValue(obj, null);
            }
            return null;
        }

        /// <summary>The engine group's current mode, null for plain engines.</summary>
        public static string CurrentMode(EngineGroup group)
        {
            Part part = group.Parts[0];
            switch (group.Kind)
            {
                case EngineGroup.Kinds.MultiMode:
                    MultiModeEngine multi = part.FindModuleImplementing<MultiModeEngine>();
                    return multi == null ? null : multi.runningPrimary ? multi.primaryEngineID : multi.secondaryEngineID;
                case EngineGroup.Kinds.KspieThermal:
                    return Get(Thermal(part), "_fuelmode") as string;
                default:
                    return null;
            }
        }

        /// <summary>A mode for the window: KSPIE names are localization keys or plain text, some with a gender tag ("Монотопливо^N").</summary>
        public static string ModeLabel(string mode) => mode == null ? Localizer.Format("#LOC_MJTweaks_EG_Keep") : Localizer.Format(mode).LocalizeRemoveGender();

        // ---------------------------------------------------------------- applying a range

        /// <summary>On entering a range: runs or stops engine groups and switches modes as the range says.</summary>
        public static void Apply(Vessel vessel, RangeSettings settings, int rangeNumber)
        {
            if (settings.Engines.Count == 0)
                return;
            List<EngineGroup> groups = Of(vessel);
            foreach (EngineChoice choice in settings.Engines.Values.Where(c => c.DoesSomething))
            {
                EngineGroup group = groups.FirstOrDefault(g => g.Key == choice.Key);
                if (group == null)
                {
                    Log.Warning($"engine groups: range {rangeNumber}: no group {choice.Title} on {vessel.vesselName}, skipped");
                    continue;
                }
                try
                {
                    if (choice.Mode != null && choice.Mode != CurrentMode(group))
                        SwitchMode(group, choice.Mode, $"range {rangeNumber}");
                    if (choice.Run != EngineRun.Keep)
                        Run(group, choice.Run == EngineRun.On, $"range {rangeNumber}");
                }
                catch (Exception e)
                {
                    Log.Error($"engine groups: range {rangeNumber}: {group.Label}: {e}");
                }
            }
        }

        /// <summary>Starts or stops every engine of the group (who: "range N", "landing vacuum" … for the log).</summary>
        internal static void Run(EngineGroup group, bool on, string who)
        {
            int changed = 0, refused = 0;
            foreach (Part part in group.Parts)
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                {
                    if (!engine.isEnabled)
                        continue; // the idle mode of a multi-mode engine
                    if (on && !engine.EngineIgnited)
                    {
                        engine.Activate();
                        if (engine.EngineIgnited)
                            changed++;
                        else
                            refused++;
                    }
                    else if (!on && engine.EngineIgnited)
                    {
                        engine.Shutdown();
                        if (!engine.EngineIgnited)
                            changed++;
                        else
                            refused++;
                    }
                }
            if (refused > 0)
                Log.Warning($"engine groups: {who}: {group.Label}: {refused} engine(s) did not {(on ? "light" : "shut down")}");
            if (changed > 0 || refused == 0)
                Log.Info($"engine groups: {who}: {group.Label} " +
                     (changed > 0 ? $"{(on ? "started" : "shut down")} ({changed} engine(s))" : $"already {(on ? "running" : "off")}"));
        }

        internal static void SwitchMode(EngineGroup group, string mode, string who)
        {
            foreach (Part part in group.Parts)
            {
                if (group.Kind == EngineGroup.Kinds.MultiMode)
                {
                    MultiModeEngine multi = part.FindModuleImplementing<MultiModeEngine>();
                    if (multi == null)
                        continue;
                    if (mode == multi.primaryEngineID && !multi.runningPrimary)
                        multi.SetPrimary(true);
                    else if (mode == multi.secondaryEngineID && multi.runningPrimary)
                        multi.SetSecondary(true);
                }
                else if (group.Kind == EngineGroup.Kinds.KspieThermal)
                {
                    PartModule thermal = Thermal(part);
                    if (!(Get(thermal, "fuelConfigNodes") is ConfigNode[] nodes))
                        continue;
                    int index = Array.FindIndex(nodes, n => n.GetValue("guiName") == mode);
                    if (index < 0)
                        continue;
                    MethodInfo setup = AccessTools.Method(thermal.GetType(), "SetupPropellants", new[] { typeof(int), typeof(bool), typeof(bool) });
                    setup?.Invoke(thermal, new object[] { index, true, true });
                }
            }
            Log.Info($"engine groups: {who}: {group.Label} switched to {mode}, now {CurrentMode(group) ?? "?"}");
        }

        // ---------------------------------------------------------------- checking a range set

        /// <summary>
        /// What in the ranges does not fit this vessel: missing groups, modes it cannot use. In flight the ranges passed do nothing any more, and a group that is gone was staged
        /// or lost an engine: entering its range passes over it. On the ground it is a set of ranges made for another vessel.
        /// </summary>
        public static List<string> Problems(Vessel vessel)
        {
            var problems = new List<string>();
            if (vessel == null)
                return problems;
            List<EngineGroup> groups = Of(vessel);
            bool ground = RangeRunner.OnGround(vessel);
            int first = RangeRunner.FirstOf(vessel);
            for (int i = first; i < AscentRanges.Ranges.Count; i++)
                foreach (EngineChoice choice in AscentRanges.Ranges[i].Settings.Engines.Values.Where(c => c.DoesSomething))
                {
                    if (!ground && !groups.Exists(g => g.Key == choice.Key))
                        continue;
                    string problem = ProblemOf(choice, groups);
                    if (problem != null)
                        problems.Add(Localizer.Format("#LOC_MJTweaks_EG_ProblemRange", i + 1, problem));
                }
            return problems;
        }

        /// <summary>Why a choice does not fit the vessel, or null.</summary>
        public static string ProblemOf(EngineChoice choice, List<EngineGroup> groups)
        {
            EngineGroup group = groups.FirstOrDefault(g => g.Key == choice.Key);
            if (group == null)
                return Localizer.Format("#LOC_MJTweaks_EG_NoGroup", choice.Title);
            if (choice.Mode != null && !group.Modes.Contains(choice.Mode))
                return Localizer.Format("#LOC_MJTweaks_EG_NoMode", group.Label, group.ModeLabel(choice.Mode));
            return null;
        }

        /// <summary>Drops every engine choice that does not fit the vessel (the group's other choices stay).</summary>
        public static int ResetProblems(Vessel vessel)
        {
            List<EngineGroup> groups = Of(vessel);
            int reset = 0;
            bool ground = RangeRunner.OnGround(vessel);
            int first = RangeRunner.FirstOf(vessel);
            foreach (AscentRange range in AscentRanges.Ranges.Skip(first))
                foreach (EngineChoice choice in range.Settings.Engines.Values.ToList())
                {
                    if (!ground && !groups.Exists(g => g.Key == choice.Key))
                        continue;   // staged: it keeps its settings for the next launch
                    EngineGroup group = groups.FirstOrDefault(g => g.Key == choice.Key);
                    if (group == null)
                    {
                        range.Settings.Engines.Remove(choice.Key);
                        reset++;
                    }
                    else if (choice.Mode != null && !group.Modes.Contains(choice.Mode))
                    {
                        choice.Mode = null;
                        reset++;
                    }
                }
            if (reset > 0)
            {
                AscentRanges.Changed();
                Log.Info($"engine groups: {reset} engine setting(s) not fitting {vessel.vesselName} reset to keep");
            }
            return reset;
        }
    }
}
