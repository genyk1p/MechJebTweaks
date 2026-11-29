using System;
using KSP.UI.Screens;
using UnityEngine;

namespace MechJebTweaks
{
    /// <summary>
    /// The «features» parts — ours and MechJeb's own (mumech_MJ2_AR202_features1…4) — are not parts to build with: category = none
    /// keeps them out of the stock tabs, but Filter Extensions lists every part by its attach profile («Surface Attach Only»)
    /// and the search finds them, so once their node is researched the player could place an empty 0.00001 t case. An exclude
    /// filter of the editor's part list — the way KSPIE keeps its hidden parts out (HideHiddenPartsFilter) — keeps them out of
    /// every tab and the search.
    /// </summary>
    [KSPAddon(KSPAddon.Startup.EditorAny, false)]
    public class FeaturesEditorFilter : MonoBehaviour
    {
        private void Start()
        {
            try
            {
                EditorPartList.Instance.ExcludeFilters.AddFilter(
                    new EditorPartListFilter<AvailablePart>("MechJebTweaks features", p => !TechTreeFeatures.IsFeature(p)));
                EditorPartList.Instance.Refresh();
            }
            catch (Exception e)
            {
                Log.Warning($"tech tree: the «features» parts not kept out of the editor's part list: {e}");
            }
        }
    }

    /// <summary>
    /// The mod's «features» in the tech tree (GameData/MechJebTweaks/Parts/Features.cfg), as MechJeb's own
    /// (mumech_MJ2_AR202_features1…4): a part kept out of the VAB (<see cref="FeaturesEditorFilter"/>) that says which node opens
    /// one of the mod's windows. Its node is
    /// the window's UnlockTech of Settings.cfg — the first node listed, since the window opens with any of them — set at the main
    /// menu once the settings are read, before any game is loaded, so the tech tree puts the part there. A window switched off,
    /// or one that opens without a node, hides its part (TechHidden). The parts need MechJeb (:NEEDS[MechJeb2]); without it
    /// there is nothing to place.
    /// </summary>
    internal static class TechTreeFeatures
    {
        public static void Apply()
        {
            Place("MechJebTweaks.Feature.Docking", Settings.DockingEnabled, Settings.DockingUnlockTech, "docking");
            Place("MechJebTweaks.Feature.RendezvousOffset", Settings.RendezvousOffsetEnabled, Settings.RendezvousOffsetUnlockTech,
                "rendezvous with offset");
            Place("MechJebTweaks.Feature.Landing", Settings.LandingEnabled, Settings.LandingUnlockTech, "landing");
        }

        /// <summary>A «features» part, ours or MechJeb's (KSP's names: "_" of the config's name turned into ".").</summary>
        internal static bool IsFeature(AvailablePart p) =>
            p?.name != null && (p.name.StartsWith("MechJebTweaks.Feature.", StringComparison.Ordinal)
                                || p.name.StartsWith("mumech.MJ2.AR202.features", StringComparison.Ordinal));

        /// <summary>The first node of an UnlockTech list (the separators of Settings.TechUnlocked); null — none.</summary>
        internal static string FirstTech(string techs)
        {
            string[] ids = (techs ?? string.Empty).Split(new[] { ' ', ',', ';', '\t' }, StringSplitOptions.RemoveEmptyEntries);
            return ids.Length > 0 ? ids[0] : null;
        }

        /// <summary>The part's node (KSP's name of it — "_" of the config's name turned into "."), or hidden.</summary>
        private static void Place(string partName, bool enabled, string techs, string window)
        {
            try
            {
                AvailablePart ap = PartLoader.getPartInfoByName(partName);
                if (ap == null)
                {
                    Log.Info($"tech tree: no part {partName} for the {window} window (MechJeb not installed?)");
                    return;
                }
                string node = FirstTech(techs);
                if (!enabled || node == null)
                {
                    ap.TechHidden = true;
                    Log.Info($"tech tree: {partName} hidden — the {window} window is {(enabled ? "open without a tech node" : "off")}");
                    return;
                }
                ap.TechHidden = false;
                ap.TechRequired = node;
                Log.Info($"tech tree: {partName} in node {node} (the {window} window)");
            }
            catch (Exception e)
            {
                Log.Warning($"tech tree: {partName} not placed — the tech tree shows it where its config says: {e}");
            }
        }
    }
}
