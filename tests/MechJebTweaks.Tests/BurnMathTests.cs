using System;
using System.Collections.Generic;
using MechJebTweaks.BurnTime;
using NUnit.Framework;

namespace MechJebTweaks.Tests
{
    public class BurnMathTests
    {
        private const double G = 9.80665;

        private static double NoStages(double dv) => throw new InvalidOperationException("the propellant lasts: MechJeb's stages are not asked");

        /// <summary>рет_группа_4_една: 18.497 t, two «Dawn»-like engines of 2 kN, Isp 4200 s, half of 3029.4 m/s: the game says 6876.5 s.</summary>
        [Test]
        public void TwoIonEnginesAsTheGameCounts()
        {
            double flow = 4 / (4200 * G);
            Assert.That(BurnMath.Burn(3029.434 / 2, 18.49725, 4, flow, 1e9, NoStages), Is.EqualTo(6876.5).Within(2));
        }

        [Test]
        public void TimeAndDeltaVAreInverse()
        {
            double flow = 0.05, thrust = 200, mass = 40;
            double t = BurnMath.Time(1500, mass, thrust, flow);
            Assert.That(BurnMath.DeltaV(t, mass, thrust, flow), Is.EqualTo(1500).Within(1e-6));
            Assert.That(BurnMath.Time(0, mass, thrust, flow), Is.Zero);
        }

        [Test]
        public void PastThePropellantByTheStages()
        {
            double flow = 0.05, thrust = 200, mass = 40, last = 100;
            double covered = BurnMath.DeltaV(last, mass, thrust, flow);
            // stages of MechJeb: 0.3 s for each m/s
            Assert.That(BurnMath.Burn(covered + 200, mass, thrust, flow, last, x => 0.3 * x), Is.EqualTo(last + 60).Within(1e-6));
            Assert.That(BurnMath.Burn(covered - 1, mass, thrust, flow, last, NoStages), Is.LessThan(last));
            // the stages give no more than this: the time does not go down
            Assert.That(BurnMath.Burn(covered + 200, mass, thrust, flow, last, x => 5), Is.EqualTo(last));
        }

        [Test]
        public void PropellantWithoutAnEndAndEnginesWithoutFlow()
        {
            Assert.That(BurnMath.DeltaV(double.PositiveInfinity, 10, 5, 0.001), Is.EqualTo(double.PositiveInfinity));
            Assert.That(BurnMath.Time(100, 10, 5, 0), Is.EqualTo(200));
        }

        private static BurnMath.Draw Draw(int resource, double perSecond, params int[] tanks)
        {
            var d = new BurnMath.Draw { Resource = resource, PerSecond = perSecond, Tanks = new Dictionary<int, double>() };
            foreach (int t in tanks) d.Tanks[t] = 100;
            return d;
        }

        [Test]
        public void OnePoolIsSharedBoostersAreNot()
        {
            Assert.That(BurnMath.FuelSeconds(new List<BurnMath.Draw> { Draw(1, 1, 7), Draw(1, 1, 7) }), Is.EqualTo(50));
            Assert.That(BurnMath.FuelSeconds(new List<BurnMath.Draw> { Draw(1, 1, 7), Draw(1, 1, 8) }), Is.EqualTo(100));
            // two apart, joined by the third
            Assert.That(BurnMath.FuelSeconds(new List<BurnMath.Draw> { Draw(1, 1, 7), Draw(1, 1, 8), Draw(1, 1, 7, 8) }), Is.EqualTo(200.0 / 3).Within(1e-9));
            // the scarcest of the propellants ends the burn
            Assert.That(BurnMath.FuelSeconds(new List<BurnMath.Draw> { Draw(1, 1, 7), Draw(2, 4, 7) }), Is.EqualTo(25));
            Assert.That(BurnMath.FuelSeconds(new List<BurnMath.Draw>()), Is.EqualTo(double.PositiveInfinity));
        }
    }
}
