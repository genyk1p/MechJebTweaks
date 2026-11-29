using System;
using MuMech;
using UnityEngine;

namespace MechJebTweaks.Recorder
{
    /// <summary>
    /// The flight recorder's "aero:" line, groundwork for a landing autopilot that falls tail first: does the vessel
    /// hold itself tail first, how hard the air pushes it around against the torque MechJeb can steer with, and how
    /// much intake air the jets really get against what they burn. The forces are the ones the game applied this
    /// physics frame (FlightIntegrator.ApplyAeroDrag/ApplyAeroLift and ModuleLiftingSurface), summed as torque about
    /// the centre of mass. Torques in kN·m.
    /// </summary>
    internal static class AeroProbe
    {
        public static string Describe(Vessel v)
        {
            if (v.atmDensity <= 0 || v.srfSpeed < 1 || v.ReferenceTransform == null)
                return null;

            Vector3d com = v.CoMD;
            Vector3d torque = Vector3d.zero;
            Vector3d lift = Vector3d.zero;
            double drag = 0;
            foreach (Part p in v.parts)
            {
                if (p.partTransform == null)
                    continue;
                Vector3d dragForce = -(Vector3d)p.dragVectorDir * p.dragScalar;
                torque += Vector3d.Cross(DragPoint(p) - com, dragForce);
                drag += p.dragScalar;

                Vector3d bodyLift = p.partTransform.TransformDirection(p.bodyLiftLocalVector);
                torque += Vector3d.Cross((Vector3d)p.partTransform.TransformPoint(p.bodyLiftLocalPosition) - com, bodyLift);
                lift += bodyLift;

                foreach (ModuleLiftingSurface surface in p.FindModulesImplementing<ModuleLiftingSurface>())
                {
                    torque += Vector3d.Cross((Vector3d)p.partTransform.TransformPoint(p.CoLOffset) - com, surface.liftForce);
                    torque += Vector3d.Cross((Vector3d)p.partTransform.TransformPoint(p.CoPOffset) - com, surface.dragForce);
                    lift += (Vector3d)surface.liftForce;
                    drag += surface.dragForce.magnitude;
                }
            }

            // aoa 0° = nose first, 180° = tail first. "tail" is the torque turning the nose against the airflow, i.e.
            // towards tail first; negative turns the vessel nose first. "side" is the rest of pitch/yaw.
            Vector3d forward = v.ReferenceTransform.up;
            Vector3d flow = v.srf_velocity.normalized;
            double aoa = Vector3d.Angle(forward, flow);
            double roll = Vector3d.Dot(torque, forward);
            Vector3d axis = Vector3d.Cross(forward, -flow);
            double tail = axis.magnitude > 1e-3 ? Vector3d.Dot(torque, axis.normalized) : 0;
            double side = Math.Sqrt(Math.Max(0, torque.sqrMagnitude - roll * roll - tail * tail));

            string line = $"aero: q={v.dynamicPressurekPa:F2}kPa mach={v.mach:F2} rho={v.atmDensity:F4} aoa={aoa:F1} " +
                          $"drag={drag:F1}kN dacc={(v.totalMass > 0 ? drag / v.totalMass : 0):F2} lift={lift.magnitude:F1}kN " +
                          $"tail={tail:F1} side={side:F1} rollt={roll:F1}";

            // MechJeb's steering torque: x pitch, y roll, z yaw.
            VesselState state = v.GetMasterMechJeb()?.VesselState;
            if (state != null)
                line += $" ctl={Math.Min(state.torqueAvailable.x, state.torqueAvailable.z):F1} ctlroll={state.torqueAvailable.y:F1}";

            return line + IntakeAir(v);
        }

        /// <summary>
        /// Intake air flowing in from the intakes now (units/s) against what the burning air-breathers take, the
        /// vessel's stored air and how many of them flamed out. Empty without IntakeAir intakes.
        /// </summary>
        private static string IntakeAir(Vessel v)
        {
            bool intakes = false;
            double inflow = 0;
            foreach (ModuleResourceIntake intake in v.FindPartModulesImplementing<ModuleResourceIntake>())
            {
                if (intake.resourceName != "IntakeAir")
                    continue;
                intakes = true;
                if (intake.intakeEnabled)
                    inflow += intake.airFlow;
            }
            if (!intakes)
                return string.Empty;

            double use = 0;
            int jets = 0, flameouts = 0;
            foreach (ModuleEngines engine in v.FindPartModulesImplementing<ModuleEngines>())
            {
                if (!engine.EngineIgnited)
                    continue;
                foreach (Propellant propellant in engine.propellants)
                {
                    if (propellant.name != "IntakeAir")
                        continue;
                    jets++;
                    if (engine.flameout)
                        flameouts++;
                    use += propellant.currentRequirement / TimeWarp.fixedDeltaTime;
                    break;
                }
            }

            PartResourceDefinition air = PartResourceLibrary.Instance.GetDefinition("IntakeAir");
            double stored = 0, max = 0;
            if (air != null)
                v.GetConnectedResourceTotals(air.id, out stored, out max);
            return $" | air in={inflow:F2} use={use:F2} store={stored:F2} storemax={max:F2} jets={jets} flameouts={flameouts}";
        }

        /// <summary>Where the game applies a part's drag: its centre of pressure, or the parent's centre of mass for physicsless parts.</summary>
        private static Vector3d DragPoint(Part p)
        {
            if (p.rb == null && PhysicsGlobals.ApplyDragToNonPhysicsPartsAtParentCoM)
                for (Part host = p.parent; host != null; host = host.parent)
                    if (host.rb != null)
                        return host.rb.worldCenterOfMass;
            return p.partTransform.TransformPoint(p.CoPOffset);
        }
    }
}
