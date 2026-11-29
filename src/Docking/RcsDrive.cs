using System;
using UnityEngine;

namespace MechJebTweaks.Docking
{
    /// <summary>
    /// Proportional RCS translation, shared by the docking autopilot and the rendezvous autopilot's
    /// course correction. No integral term: MechJeb's PID controller wound up and circled around the
    /// wanted direction on heavy vessels with weak RCS.
    /// </summary>
    internal static class RcsDrive
    {
        /// <summary>
        /// Translation command for a velocity error (current - wanted, world axes): wanted acceleration =
        /// error / time constant, divided by the RCS acceleration available in the direction that reduces
        /// the error, per reference axis. Axes with an error below the deadband get no command.
        /// </summary>
        public static Vector3d Command(Transform reference, Vector3d worldError, RcsCapability rcs, double deadband)
        {
            Vector3 local = Quaternion.Inverse(reference.rotation) * (Vector3)worldError;
            var command = new Vector3d();
            for (int axis = 0; axis < 3; axis++)
            {
                double e = local[axis];
                if (Math.Abs(e) < deadband)
                    continue;
                // A positive error is reduced by pushing towards -axis, and vice versa.
                double available = e > 0 ? rcs.Negative[axis] : rcs.Positive[axis];
                command[axis] = available > 0 ? e / (available * Settings.DockingRcsTimeConstant) : Math.Sign(e);
                // Stock ModuleRCS ignores a thruster's share at or below 5% (CalculateThrust: totalForce >
                // EPSILON = 0.05). With strong RCS the proportional command for the last few cm/s fell
                // right there (test 14: 0.05 on two axes for 20 s, acceleration 0, RCS on until contact).
                // Canted thrusters get only part of an axis command, hence a margin above 5%.
                if (Math.Abs(command[axis]) < Settings.DockingMinRcsCommand)
                    command[axis] = Math.Sign(command[axis]) * Settings.DockingMinRcsCommand;
            }
            return command;
        }

        /// <summary>
        /// Open-loop translation command for a wanted acceleration (world axes): per reference axis its share of
        /// the RCS acceleration available that way. Shares stock RCS would ignore (below DockingMinRcsCommand) are
        /// left out rather than raised, so a long push does not drift sideways.
        /// </summary>
        public static Vector3d Push(Transform reference, Vector3d worldAcceleration, RcsCapability rcs)
        {
            Vector3 local = Quaternion.Inverse(reference.rotation) * (Vector3)worldAcceleration;
            var command = new Vector3d();
            for (int axis = 0; axis < 3; axis++)
            {
                double a = local[axis];
                double available = a > 0 ? rcs.Positive[axis] : rcs.Negative[axis];
                // A positive command pushes towards -axis.
                double c = available > 0 ? -a / available : -Math.Sign(a);
                command[axis] = Math.Abs(c) < Settings.DockingMinRcsCommand ? 0 : c;
            }
            return command;
        }

        /// <summary>
        /// Writes a command from <see cref="Command"/> into the flight controls. MechJeb's convention
        /// (MechJebModuleRCSController): X &lt;- x, Y &lt;- z, Z &lt;- y (fore/aft).
        /// </summary>
        public static void Apply(FlightCtrlState s, Vector3d c)
        {
            s.X = Mathf.Clamp((float)c.x, -1f, 1f);
            s.Y = Mathf.Clamp((float)c.z, -1f, 1f);
            s.Z = Mathf.Clamp((float)c.y, -1f, 1f);
        }

        /// <summary>Total amount of the propellants of the vessel's enabled RCS thrusters.</summary>
        public static double PropellantAmount(Vessel vessel)
        {
            double total = 0;
            var seen = new System.Collections.Generic.HashSet<string>();
            foreach (ModuleRCS rcs in RcsCapability.Thrusters(vessel.parts))
            {
                foreach (Propellant propellant in rcs.propellants)
                {
                    if (!seen.Add(propellant.name))
                        continue;
                    PartResourceDefinition definition = PartResourceLibrary.Instance.GetDefinition(propellant.name);
                    if (definition == null)
                        continue;
                    vessel.GetConnectedResourceTotals(definition.id, out double amount, out _);
                    total += amount;
                }
            }
            return total;
        }

        /// <summary>Mass of the propellants of the vessel's enabled RCS thrusters, t.</summary>
        public static double PropellantMass(Vessel vessel)
        {
            double total = 0;
            var seen = new System.Collections.Generic.HashSet<string>();
            foreach (ModuleRCS rcs in RcsCapability.Thrusters(vessel.parts))
            {
                foreach (Propellant propellant in rcs.propellants)
                {
                    if (!seen.Add(propellant.name))
                        continue;
                    PartResourceDefinition definition = PartResourceLibrary.Instance.GetDefinition(propellant.name);
                    if (definition == null)
                        continue;
                    vessel.GetConnectedResourceTotals(definition.id, out double amount, out _);
                    total += amount * definition.density;
                }
            }
            return total;
        }

        /// <summary>
        /// Propellant (t) the RCS burns to give dv: rocket equation at the thrusters' thrust-weighted vacuum Isp,
        /// divided by Settings.DockingRcsEfficiency (not all of the thrust ends up as translation). Infinity without RCS.
        /// </summary>
        public static double PropellantFor(Vessel vessel, double dv)
        {
            double sumThrust = 0, sumFlow = 0;
            foreach (ModuleRCS rcs in RcsCapability.Thrusters(vessel.parts))
            {
                double isp = rcs.atmosphereCurve.Evaluate(0f);
                if (rcs.thrusterPower <= 0 || isp <= 0)
                    continue;
                sumThrust += rcs.thrusterPower;
                sumFlow += rcs.thrusterPower / isp;
            }
            if (!(sumFlow > 0))
                return double.PositiveInfinity;
            double isp0 = sumThrust / sumFlow;
            return vessel.totalMass * (1 - Math.Exp(-dv / (isp0 * 9.80665))) / Settings.DockingRcsEfficiency;
        }
    }
}
