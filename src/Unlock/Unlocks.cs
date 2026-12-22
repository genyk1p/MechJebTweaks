using System;
using System.Collections.Generic;
using System.Linq;
using MechJebTweaks.Unlock.Core;

namespace MechJebTweaks.Unlock
{
    /// <summary>
    /// When the mod's windows open in career and science: the tech nodes of Settings.cfg, or, in a mod's tech tree where nobody gets
    /// to those nodes, the nodes found in their place (<see cref="UnlockGate"/>). Read once, at the main menu,
    /// after Settings.cfg. Checked in code rather than through MechJeb's unlockTechs config: that one is saved with each vessel, so
    /// vessels already in flight would keep the window unlocked.
    /// </summary>
    internal static class Unlocks
    {
        /// <summary>SASServiceLevel with «maneuver» and «target», the highest of the game.</summary>
        private const int FullSas = 3;

        private static UnlockGate _docking, _rendezvousOffset, _landing, _ascent, _recorder;

        public static bool Docking => IsOpen(_docking);
        public static bool RendezvousOffset => IsOpen(_rendezvousOffset);
        public static bool Landing => IsOpen(_landing);
        public static bool Recorder => IsOpen(_recorder);

        /// <summary>MechJeb's own ascent window: open — this mod does not lock it.</summary>
        public static bool Ascent => IsOpen(_ascent);

        /// <summary>The mod has a node to lock the ascent window by; false — MechJeb decides.</summary>
        public static bool LocksAscent => _ascent == null || _ascent.By == UnlockBy.Settings;

        /// <summary>The nodes the tech tree tells about the windows in; null — none.</summary>
        public static string DockingLine => _docking?.LineNode;
        public static string RendezvousOffsetLine => _rendezvousOffset?.LineNode;
        public static string LandingLine => _landing?.LineNode;

        private static bool IsOpen(UnlockGate gate) =>
            gate == null || HighLogic.CurrentGame == null || HighLogic.CurrentGame.Mode == Game.Modes.SANDBOX
            || ResearchAndDevelopment.Instance == null
            || gate.IsOpen(id => ResearchAndDevelopment.GetTechnologyState(id) == RDTech.State.Available);

        public static void Read()
        {
            _docking = UnlockGate.AsSet(UnlockGate.Ids(Settings.DockingUnlockTech));
            _rendezvousOffset = UnlockGate.AsSet(UnlockGate.Ids(Settings.RendezvousOffsetUnlockTech));
            _landing = UnlockGate.AsSet(UnlockGate.Ids(Settings.LandingUnlockTech));
            _ascent = UnlockGate.AsSet(UnlockGate.Ids(Settings.AscentUnlockTech));
            _recorder = UnlockGate.AsSet(UnlockGate.Ids(Settings.RecorderUnlockTech));
            try
            {
                var tree = Tree();
                if (tree.Count == 0)
                {
                    Log.Warning("unlocks: no tech tree in the game database: the windows wait for the nodes of Settings.cfg, whatever the tree is");
                    return;
                }
                var parts = Parts();
                _docking = Ask("docking", _docking, "MechJebModuleDockingGuidance", true, tree, parts);
                _rendezvousOffset = Ask("rendezvous with offset", _rendezvousOffset, "MechJebModuleRendezvousGuidance", true, tree, parts);
                _landing = Ask("landing", _landing, "MechJebModuleLandingGuidance", true, tree, parts);
                _ascent = Ask("ascent", _ascent, null, false, tree, parts);
                _recorder = Ask("flight recorder", _recorder, null, true, tree, parts);
            }
            catch (Exception e)
            {
                Log.Warning($"unlocks: the tech tree not read, the windows wait for the nodes of Settings.cfg: {e}");
            }
        }

        private static UnlockGate Ask(string window, UnlockGate set, string neighbour, bool replace, Dictionary<string, TechNode> tree, List<TechPart> parts)
        {
            var gate = UnlockGate.For(set.Wanted, neighbour == null ? null : NodesOf(neighbour), replace, tree, parts);
            if (gate.By == UnlockBy.Always || gate.By == UnlockBy.Settings) return gate;
            string dead = $"unlocks: nobody gets to {string.Join(", ", gate.Wanted)} in this tech tree (no such node, or hidden with no parts to build with): the {window} window ";
            string nodes = string.Join(", ", gate.Nodes);
            if (!replace) Log.Info(dead + "is left to MechJeb");
            else if (gate.Nodes.Count == 0) Log.Warning(dead + (gate.By == UnlockBy.Neighbour ? $"opens without a node, as MechJeb's {neighbour}" : "opens without a node: no probe with a full SAS in the tree"));
            else Log.Info(dead + (gate.By == UnlockBy.Neighbour ? $"opens with {nodes}, as MechJeb's {neighbour}" : $"opens with any node of a probe with a full SAS: {nodes}"));
            return gate;
        }

        /// <summary>
        /// The tech tree as the game takes it (RDTechTree.GetTechNodesFromDB): all the TechTree nodes of the database after ModuleManager
        /// together — a mod may add its own one beside the stock tree. Not AssetBase.RnDTechTree: at the main menu it asks the settings of a
        /// loaded game, and there is none.
        /// </summary>
        private static Dictionary<string, TechNode> Tree()
        {
            var tree = new Dictionary<string, TechNode>(StringComparer.Ordinal);
            foreach (ConfigNode n in GameDatabase.Instance.GetConfigNodes("TechTree").SelectMany(t => t.GetNodes("RDNode")))
            {
                string id = n.GetValue("id");
                var node = new TechNode();
                n.TryGetValue("cost", ref node.Cost);
                n.TryGetValue("hideEmpty", ref node.HideEmpty);
                if (!string.IsNullOrEmpty(id)) tree[id] = node;
            }
            return tree;
        }

        private static List<TechPart> Parts() =>
            PartLoader.LoadedPartsList.Where(p => p != null).Select(p => new TechPart
            {
                Node = p.TechRequired,
                Buildable = !p.TechHidden && p.category != PartCategories.none,
                FullSasProbe = IsFullSasProbe(p)
            }).ToList();

        private static bool IsFullSasProbe(AvailablePart p)
        {
            if (p.partPrefab == null) return false;
            var command = p.partPrefab.FindModuleImplementing<ModuleCommand>();
            return command != null && command.minimumCrew == 0
                   && p.partPrefab.FindModulesImplementing<ModuleSAS>().Any(s => s.SASServiceLevel >= FullSas && !s.RequireCrew);
        }

        /// <summary>
        /// The nodes a window of MechJeb opens with in this game: unlockTechs of the parts' configs after ModuleManager (an author of a
        /// tech tree moves them there), not of a live module — MechJeb saves them with each vessel. Null — no part has the window.
        /// </summary>
        private static List<string> NodesOf(string window)
        {
            List<string> nodes = null;
            foreach (ConfigNode part in GameDatabase.Instance.GetConfigNodes("PART"))
                foreach (ConfigNode module in part.GetNodes("MODULE"))
                {
                    if (module.GetValue("name") != "MechJebCore") continue;
                    var own = module.GetNode("MechJebLocalSettings")?.GetNode(window);
                    if (own == null || !own.HasValue("unlockTechs")) continue;
                    nodes = nodes ?? new List<string>();
                    foreach (string id in UnlockGate.Ids(own.GetValue("unlockTechs")))
                        if (!nodes.Contains(id)) nodes.Add(id);
                }
            return nodes;
        }
    }
}
