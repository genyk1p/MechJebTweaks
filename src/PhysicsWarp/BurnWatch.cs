using System.Collections.Generic;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.PhysicsWarp
{
    /// <summary>
    /// A node burn that gives nothing: the engine did not light (Kerbalism counts the ignitions), is out of propellant, or something holds the throttle at 0. MechJeb's executor ends
    /// a burn only when the remaining vector turns over, so it waits for ever. Watched by the vector itself, not by the throttle: whatever the reason, nothing comes off it.
    /// </summary>
    internal sealed class BurnWatch
    {
        /// <summary>This much must come off the remaining burn, m/s, in this much game time, s: a KSPIE nozzle spools for some 10 s, an ion tug gives 0.01 m/s in seconds.</summary>
        private const double Least = 0.01, Seconds = 20;
        /// <summary>...and this much of the player's own time, s: on physics warp ×4 twenty seconds are five, too few to stage by hand.</summary>
        private const float RealSeconds = 15;
        /// <summary>What is left is under this share of the burn and this many m/s: it is done, the vector only will not turn over.</summary>
        private const double DoneShare = 0.02, DoneDv = 0.1;

        public enum Verdict { Fine, Done, Dead }

        private double _best = double.NaN, _since;
        private float _sinceReal;

        public void Reset() => _best = double.NaN;

        /// <param name="planned">The burn's dV, m/s.</param>
        public Verdict Look(MechJebCore core, Vessel vessel, double planned, double now)
        {
            List<ManeuverNode> nodes = vessel.patchedConicSolver?.maneuverNodes;
            if (core.Node.State != MechJebModuleNodeExecutor.States.BURN || nodes == null || nodes.Count == 0 || vessel.packed)
            {
                Reset();
                return Verdict.Fine;
            }
            double left = nodes[0].GetBurnVector(vessel.orbit).magnitude;
            if (double.IsNaN(_best) || left < _best - Least)
            {
                _best = left;
                _since = now;
                _sinceReal = Time.realtimeSinceStartup;
                return Verdict.Fine;
            }
            if (now - _since < Seconds || Time.realtimeSinceStartup - _sinceReal < RealSeconds)
                return Verdict.Fine;
            return left < DoneShare * planned + DoneDv ? Verdict.Done : Verdict.Dead;
        }

        /// <summary>An engine of the vessel is on (staged or switched on). Not whether it pushes: a KSPIE nozzle tells so only with the throttle open.</summary>
        public static bool AnyEngineOn(Vessel vessel)
        {
            foreach (Part part in vessel.parts)
                foreach (PartModule module in part.Modules)
                    if (module is ModuleEngines engine && engine.isEnabled && engine.EngineIgnited)
                        return true;
            return false;
        }
    }
}
