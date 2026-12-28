using System;
using System.Collections.Generic;

namespace MechJebTweaks.BurnTime
{
    /// <summary>The time a maneuver takes on the engines that are lit now, kept free of KSP and MechJeb for the tests. Tonnes, kN, m/s, seconds.</summary>
    public static class BurnMath
    {
        /// <summary>Speed change <paramref name="dv"/> at constant thrust: t = m·c/F·(1 − exp(−Δv/c)), c = F/flow.</summary>
        public static double Time(double dv, double mass, double thrust, double flow)
        {
            if (dv <= 0)
                return 0;
            if (flow <= 0)
                return dv * mass / thrust;
            double c = thrust / flow;
            return mass / flow * (1 - Math.Exp(-dv / c));
        }

        /// <summary>The speed the lit engines give in <paramref name="seconds"/>.</summary>
        public static double DeltaV(double seconds, double mass, double thrust, double flow)
        {
            double burnt = flow * seconds;
            if (double.IsInfinity(seconds) || burnt >= mass)
                return double.PositiveInfinity;
            return burnt <= 0 ? thrust * seconds / mass : thrust / flow * Math.Log(mass / (mass - burnt));
        }

        /// <summary>
        /// The burn on the lit engines while their propellant lasts, <paramref name="fuelSeconds"/>; what it does not cover is counted as MechJeb counts it:
        /// <paramref name="staged"/> is its time for the first so many m/s of the vessel.
        /// </summary>
        public static double Burn(double dv, double mass, double thrust, double flow, double fuelSeconds, Func<double, double> staged)
        {
            double covered = DeltaV(fuelSeconds, mass, thrust, flow);
            if (dv <= covered)
                return Time(dv, mass, thrust, flow);
            return fuelSeconds + Math.Max(0, staged(dv) - staged(covered));
        }

        /// <summary>One engine and one of its propellants: how much it takes a second and the tanks it takes it from (any keys, the same for the same tank).</summary>
        public class Draw
        {
            public int Resource;
            public double PerSecond;
            public Dictionary<int, double> Tanks;
        }

        /// <summary>
        /// The time until the first of the propellants runs out. Engines whose tanks overlap drink from one pool, engines of side boosters each from their own.
        /// </summary>
        public static double FuelSeconds(List<Draw> draws)
        {
            double least = double.PositiveInfinity;
            var left = new List<Draw>(draws);
            while (left.Count > 0)
            {
                Draw first = left[left.Count - 1];
                left.RemoveAt(left.Count - 1);
                double perSecond = first.PerSecond;
                var pool = new Dictionary<int, double>(first.Tanks);
                bool grew = true;
                while (grew)
                {
                    grew = false;
                    for (int i = left.Count - 1; i >= 0; i--)
                    {
                        Draw d = left[i];
                        if (d.Resource != first.Resource || !Overlap(pool, d.Tanks))
                            continue;
                        perSecond += d.PerSecond;
                        foreach (KeyValuePair<int, double> tank in d.Tanks)
                            pool[tank.Key] = tank.Value;
                        left.RemoveAt(i);
                        grew = true;
                    }
                }
                if (perSecond <= 0)
                    continue;
                double amount = 0;
                foreach (double a in pool.Values)
                    amount += a;
                least = Math.Min(least, amount / perSecond);
            }
            return least;
        }

        private static bool Overlap(Dictionary<int, double> a, Dictionary<int, double> b)
        {
            if (a.Count > b.Count)
                (a, b) = (b, a);
            foreach (int key in a.Keys)
                if (b.ContainsKey(key))
                    return true;
            return false;
        }
    }
}
