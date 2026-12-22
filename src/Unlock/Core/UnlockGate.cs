using System;
using System.Collections.Generic;
using System.Linq;

// Which tech nodes open a window of the mod (todo/mechjebtweaks-other-tech-trees-tz.md). No KSP or Unity types: compiled into
// tests/MechJebTweaks.Tests too. The game's side - Unlock/Unlocks.cs.
namespace MechJebTweaks.Unlock.Core
{
    /// <summary>A part as the gate sees it.</summary>
    public struct TechPart
    {
        /// <summary>Id of the tech node the part is in.</summary>
        public string Node;

        /// <summary>
        /// The player can build with it: not hidden by a mod, nor a line about a mod's feature (a «part» of no category that MechJeb,
        /// this mod or SurveyedLanding put into a node to tell what it opens). Other parts leave their node empty: a tree that moved
        /// its parts away does not know of them, and nobody gets to the node.
        /// </summary>
        public bool Buildable;

        /// <summary>A probe core holding a full SAS («maneuver», «target») without a crew.</summary>
        public bool FullSasProbe;
    }

    /// <summary>A node of the tech tree.</summary>
    public struct TechNode
    {
        /// <summary>Its price, science.</summary>
        public double Cost;

        /// <summary>The game does not show the node while it has no parts: nobody can research it then.</summary>
        public bool HideEmpty;
    }

    /// <summary>What the nodes of a gate are taken from.</summary>
    public enum UnlockBy
    {
        /// <summary>No node in Settings.cfg: always open.</summary>
        Always,

        /// <summary>The nodes of Settings.cfg.</summary>
        Settings,

        /// <summary>The nodes of MechJeb's own window of the same kind in this tree.</summary>
        Neighbour,

        /// <summary>The nodes of the probe cores with a full SAS.</summary>
        Probes,

        /// <summary>Nothing in the tree to wait for: open.</summary>
        Nothing
    }

    /// <summary>
    /// The nodes of Settings.cfg are the stock tree's. A mod's tree may keep such a node with no parts in it, hidden (hideEmpty) and never to
    /// be researched (Gradual Progression Tech Tree), or drop it: the node is dead, the window would stay locked for good. An empty node
    /// the tree shows can be researched: it is alive. All of them dead — the window
    /// opens with the node this tree gives to MechJeb's own window of the kind, else with any node of a probe with a full SAS, else
    /// without a node. One of them alive — as Settings.cfg says.
    /// </summary>
    public sealed class UnlockGate
    {
        public readonly UnlockBy By;

        /// <summary>The window opens with any one of these; empty — it is open. Replacements — the cheapest first.</summary>
        public readonly IReadOnlyList<string> Nodes;

        /// <summary>The nodes of Settings.cfg: one of them researched opens the window, dead or not.</summary>
        public readonly IReadOnlyList<string> Wanted;

        /// <summary>The node the tech tree tells about the window in; null — the window needs none.</summary>
        public readonly string LineNode;

        private UnlockGate(UnlockBy by, IReadOnlyList<string> nodes, IReadOnlyList<string> wanted, string lineNode)
        {
            By = by;
            Nodes = nodes;
            Wanted = wanted;
            LineNode = lineNode;
        }

        /// <summary>The ids of an UnlockTech (or MechJeb's unlockTechs) value.</summary>
        public static string[] Ids(string techs) =>
            (techs ?? string.Empty).Split(new[] { ' ', ',', ';', '\t' }, StringSplitOptions.RemoveEmptyEntries);

        /// <summary>As Settings.cfg says, the tree not asked.</summary>
        public static UnlockGate AsSet(IReadOnlyList<string> wanted) => wanted.Count == 0
            ? new UnlockGate(UnlockBy.Always, wanted, wanted, null)
            : new UnlockGate(UnlockBy.Settings, wanted, wanted, wanted[0]);

        /// <param name="wanted">The nodes of Settings.cfg.</param>
        /// <param name="neighbour">The nodes of MechJeb's own window of the kind in this tree; empty — MechJeb opens it always; null — no
        /// such window found.</param>
        /// <param name="replace">Look for other nodes when all the wanted ones are dead; false — the window is then not this mod's to
        /// lock (MechJeb's own).</param>
        /// <param name="tree">Nodes of the tech tree.</param>
        /// <param name="parts">All the parts of the game.</param>
        public static UnlockGate For(IReadOnlyList<string> wanted, IReadOnlyList<string> neighbour, bool replace,
            IReadOnlyDictionary<string, TechNode> tree, IReadOnlyCollection<TechPart> parts)
        {
            if (wanted.Count == 0) return AsSet(wanted);
            // a node a part names and the tree does not have cannot be researched
            var known = parts.Where(p => p.Buildable && !string.IsNullOrEmpty(p.Node) && tree.ContainsKey(p.Node)).ToList();
            var alive = new HashSet<string>(known.Select(p => p.Node).Concat(tree.Where(n => !n.Value.HideEmpty).Select(n => n.Key)), StringComparer.Ordinal);
            string first = wanted.FirstOrDefault(alive.Contains);
            if (first != null) return new UnlockGate(UnlockBy.Settings, wanted, wanted, first);
            if (!replace) return new UnlockGate(UnlockBy.Nothing, new string[0], wanted, null);
            if (neighbour != null && neighbour.Count == 0) return new UnlockGate(UnlockBy.Neighbour, neighbour, wanted, null);

            List<string> Cheapest(IEnumerable<string> ids) => ids.Distinct().OrderBy(n => tree[n].Cost).ThenBy(n => n, StringComparer.Ordinal).ToList();
            var nodes = Cheapest((neighbour ?? new string[0]).Where(alive.Contains));
            if (nodes.Count > 0) return new UnlockGate(UnlockBy.Neighbour, nodes, wanted, nodes[0]);
            nodes = Cheapest(known.Where(p => p.FullSasProbe).Select(p => p.Node));
            return nodes.Count > 0
                ? new UnlockGate(UnlockBy.Probes, nodes, wanted, nodes[0])
                : new UnlockGate(UnlockBy.Nothing, nodes, wanted, null);
        }

        public bool IsOpen(Func<string, bool> researched) => Nodes.Count == 0 || Nodes.Any(researched) || Wanted.Any(researched);
    }
}
