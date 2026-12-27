using System;
using UnityEngine;

namespace MechJebTweaks.Docking
{
    /// <summary>Whether two docking ports can take each other, by the rules of the game (ModuleDockingNode.FindNodeApproaches and CheckDockContact).</summary>
    internal static class PortFit
    {
        /// <summary>The port the vessel is controlled from; null — it is controlled from something else.</summary>
        public static ModuleDockingNode Of(Vessel vessel)
        {
            Part part = vessel.GetReferenceTransformPart();
            if (part == null)
                return null;
            ModuleDockingNode first = null;
            foreach (ModuleDockingNode node in part.FindModulesImplementing<ModuleDockingNode>())
            {
                if (node.controlTransform != null && node.controlTransform == vessel.ReferenceTransform)
                    return node;
                first = first ?? node;
            }
            return first;
        }

        /// <summary>What keeps the ports from docking (a key of the localization), or null; ports not known are not judged.</summary>
        public static string Problem(ModuleDockingNode ours, ModuleDockingNode theirs)
        {
            if (theirs != null)
            {
                if (theirs.IsDisabled)
                    return "#LOC_MJTweaks_DK_PortClosed";
                if (Taken(theirs))
                    return "#LOC_MJTweaks_DK_PortTaken";
            }
            if (ours != null)
            {
                if (ours.IsDisabled)
                    return "#LOC_MJTweaks_DK_OurPortClosed";
                if (Taken(ours))
                    return "#LOC_MJTweaks_DK_OurPortTaken";
            }
            if (ours == null || theirs == null || ours.nodeTypes == null || theirs.nodeTypes == null)
                return null;
            if (!ours.nodeTypes.Overlaps(theirs.nodeTypes))
                return "#LOC_MJTweaks_DK_PortSize";
            // two probes, two cones, or ports of different patterns
            if (ours.gendered != theirs.gendered || ours.gendered && ours.genderFemale == theirs.genderFemale
                || ours.snapRotation != theirs.snapRotation || ours.snapRotation && ours.snapOffset != theirs.snapOffset)
                return "#LOC_MJTweaks_DK_PortKind";
            return null;
        }

        private static bool Taken(ModuleDockingNode node) =>
            node.state != null && (node.state.StartsWith("Docked") || node.state.StartsWith("PreAttached"));

        /// <summary>
        /// How far to roll our vessel, degrees, for the ports to take each other once they face; 0 — they will as they are, or do not care. The game counts the angle one way only
        /// and wants it from a multiple of the snap up to the tolerance after it: 1.8° for APAS 75-A, 0.8° for MOS-DM. One port that agrees is enough.
        /// </summary>
        public static double RollLeft(ModuleDockingNode ours, ModuleDockingNode theirs)
        {
            if (ours?.nodeTransform == null || theirs?.nodeTransform == null)
                return 0;
            Transform b = theirs.nodeTransform;
            Vector3 up = Quaternion.FromToRotation(ours.nodeTransform.forward, -b.forward) * ours.nodeTransform.up;
            // up of ours against theirs, 0..360, as the game turns it
            double angle = Mathf.Atan2(-Vector3.Dot(up, b.right), Vector3.Dot(up, b.up)) * Mathf.Rad2Deg;
            if (angle < 0)
                angle += 360;
            return Math.Min(Left(ours, angle), Left(theirs, angle));
        }

        private static double Left(ModuleDockingNode node, double angle)
        {
            if (!(node.captureMinRollDot > -1))
                return 0;
            double window = Math.Acos(Math.Min(1.0, node.captureMinRollDot)) * Mathf.Rad2Deg;
            if (!node.snapRotation || !(node.snapOffset > 0))
            {
                double off = Math.Min(angle, 360 - angle);
                return off < 0.9 * window ? 0 : off;
            }
            double after = angle % node.snapOffset;
            if (after < 0.9 * window)
                return 0;
            double back = after - 0.5 * window;
            return Math.Min(back, node.snapOffset - back);
        }
    }
}
