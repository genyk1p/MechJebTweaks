using System.Collections.Generic;
using System.Linq;
using MechJebTweaks.Unlock.Core;
using NUnit.Framework;

namespace MechJebTweaks.Tests
{
    /// <summary>Which nodes open a window of the mod, with the stock tree and with a mod's one.</summary>
    public class UnlockGateTests
    {
        private const string Docking = "advUnmanned", Landing = "largeUnmanned";

        private static TechPart Part(string node) => new TechPart { Node = node, Buildable = true };
        private static TechPart Probe(string node) => new TechPart { Node = node, Buildable = true, FullSasProbe = true };
        /// <summary>A hidden part, or a mod's line about its feature.</summary>
        private static TechPart Line(string node, bool probe = false) => new TechPart { Node = node, FullSasProbe = probe };

        private static TechNode Node(double cost, bool hideEmpty = false) => new TechNode { Cost = cost, HideEmpty = hideEmpty };

        private static readonly Dictionary<string, TechNode> StockTree = new Dictionary<string, TechNode>
        {
            ["start"] = Node(0), ["unmannedTech"] = Node(160), [Docking] = Node(550), [Landing] = Node(1000)
        };

        /// <summary>As Gradual Progression Tech Tree leaves it: the stock nodes are there, hidden, the parts are in its own.</summary>
        private static readonly Dictionary<string, TechNode> OtherTree = new Dictionary<string, TechNode>
        {
            ["start"] = Node(0), ["unmannedTech"] = Node(160, true), [Docking] = Node(550, true), [Landing] = Node(1000, true),
            ["gptt_probe2"] = Node(60, true), ["gptt_probe3"] = Node(150, true), ["gptt_probe4"] = Node(300, true)
        };

        private static readonly TechPart[] StockParts = { Part("start"), Probe("unmannedTech"), Probe(Docking), Probe(Landing) };
        private static readonly TechPart[] OtherParts =
            { Part("start"), Part("gptt_probe2"), Probe("gptt_probe4"), Probe("gptt_probe3"), Probe("gptt_probe3"), Line(Docking, true), Line(Landing) };

        private static UnlockGate Gate(string wanted, string neighbour, Dictionary<string, TechNode> tree, TechPart[] parts, bool replace = true) =>
            UnlockGate.For(UnlockGate.Ids(wanted), neighbour == null ? null : UnlockGate.Ids(neighbour), replace, tree, parts);

        private static bool Open(UnlockGate g, params string[] researched) => g.IsOpen(researched.Contains);

        [Test]
        public void TheStockTreeIsAsSettingsSay()
        {
            var g = Gate(Landing, "unmannedTech", StockTree, StockParts);
            Assert.That(g.By, Is.EqualTo(UnlockBy.Settings));
            Assert.That(g.LineNode, Is.EqualTo(Landing));
            Assert.That(Open(g, "start", "unmannedTech", Docking), Is.False, "MechJeb's own landing window opens earlier");
            Assert.That(Open(g, Landing), Is.True);
        }

        [Test]
        public void AnEmptyListIsAlwaysOpen()
        {
            var g = Gate(" , ", "gptt_probe3", OtherTree, OtherParts);
            Assert.That(g.By, Is.EqualTo(UnlockBy.Always));
            Assert.That(g.LineNode, Is.Null);
            Assert.That(Open(g), Is.True);
        }

        [Test]
        public void ADeadNodeGivesWayToMechJebsOwnWindow()
        {
            var g = Gate(Docking, "gptt_probe3", OtherTree, OtherParts);
            Assert.That(g.By, Is.EqualTo(UnlockBy.Neighbour));
            Assert.That(g.LineNode, Is.EqualTo("gptt_probe3"));
            Assert.That(Open(g, "start", "gptt_probe2", "gptt_probe4"), Is.False);
            Assert.That(Open(g, "gptt_probe3"), Is.True);
            Assert.That(Open(g, Docking), Is.True, "researched all the same (a save from before the tree): open");
        }

        [Test]
        public void OneLivingNodeOfTheListIsEnough()
        {
            var g = Gate(Docking + ", gptt_probe4", "gptt_probe3", OtherTree, OtherParts);
            Assert.That(g.By, Is.EqualTo(UnlockBy.Settings));
            Assert.That(g.LineNode, Is.EqualTo("gptt_probe4"), "not in the node nobody gets to");
            Assert.That(Open(g, "gptt_probe3"), Is.False);
            Assert.That(Open(g, "gptt_probe4"), Is.True);
        }

        [Test]
        public void BothDeadTheProbesNodesOpen()
        {
            foreach (string neighbour in new[] { Docking, "noSuchNode", null })
            {
                var g = Gate(Docking, neighbour, OtherTree, OtherParts);
                Assert.That(g.By, Is.EqualTo(UnlockBy.Probes), neighbour);
                Assert.That(g.Nodes, Is.EqualTo(new[] { "gptt_probe3", "gptt_probe4" }), "the cheapest first");
                Assert.That(g.LineNode, Is.EqualTo("gptt_probe3"));
                Assert.That(Open(g, "gptt_probe2"), Is.False);
                Assert.That(Open(g, "gptt_probe4"), Is.True, "any of them");
            }
        }

        [Test]
        public void NothingToWaitForIsOpen()
        {
            var g = Gate(Docking, Docking, OtherTree, new[] { Part("gptt_probe2"), Line("gptt_probe3", true) });
            Assert.That(g.By, Is.EqualTo(UnlockBy.Nothing));
            Assert.That(g.LineNode, Is.Null);
            Assert.That(Open(g), Is.True);
        }

        [Test]
        public void MechJebsWindowOpenFromTheStartOpensOurs()
        {
            var g = Gate(Docking, "", OtherTree, OtherParts);
            Assert.That(g.By, Is.EqualTo(UnlockBy.Neighbour));
            Assert.That(Open(g), Is.True);
        }

        [Test]
        public void ANodeTheTreeDoesNotHaveIsDead()
        {
            var tree = new Dictionary<string, TechNode> { ["start"] = Node(0), ["p"] = Node(5) };
            var g = Gate(Docking, null, tree, new[] { Probe(Docking), Probe("p") });
            Assert.That(g.Nodes, Is.EqualTo(new[] { "p" }));
        }

        [Test]
        public void AnEmptyNodeTheTreeShowsIsAlive()
        {
            // it can be researched: the player (or a pack) set it on purpose
            var tree = new Dictionary<string, TechNode>(OtherTree) { ["own"] = Node(40) };
            var g = Gate("own", "gptt_probe3", tree, OtherParts);
            Assert.That(g.By, Is.EqualTo(UnlockBy.Settings));
            Assert.That(g.LineNode, Is.EqualTo("own"));
            Assert.That(Open(g, "gptt_probe3"), Is.False);
        }

        [Test]
        public void MechJebsOwnAscentWindowIsLeftToItInAnotherTree()
        {
            var g = Gate("unmannedTech", null, OtherTree, OtherParts, false);
            Assert.That(g.By, Is.EqualTo(UnlockBy.Nothing));
            Assert.That(Open(g), Is.True);
            Assert.That(Open(Gate("unmannedTech", null, StockTree, StockParts, false), "start"), Is.False, "the stock tree: as before");
        }
    }
}
