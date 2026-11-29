using System;
using System.Collections.Generic;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// Aerodynamic forces of a set of parts (a vessel in flight or the ship in the editor) for any direction of
    /// flight, computed the way the game's FlightIntegrator does it: drag cubes (DragCubeList.AddSurfaceDragDirection
    /// into our own CubeData, so the parts' own state is not touched), the other drag models, body lift and
    /// lifting surfaces, each force at the point where the game applies it. Main thread only.
    /// </summary>
    internal static class AeroModel
    {
        public struct Forces
        {
            /// <summary>Drag of all parts and lifting surfaces, kN (sum of magnitudes, along -velocity).</summary>
            public double Drag;
            /// <summary>Body lift and lifting surface lift, world vector, kN.</summary>
            public Vector3d Lift;
            /// <summary>Aerodynamic torque about the given centre, world vector, kN·m.</summary>
            public Vector3d Torque;
            /// <summary>Total aerodynamic force (drag and lift), world vector, kN.</summary>
            public Vector3d Force;

            /// <summary>The torque about another point, for the centre the forces were computed about.</summary>
            public Vector3d TorqueAbout(Vector3d computedAbout, Vector3d center) =>
                Torque + Vector3d.Cross(computedAbout - center, Force);
        }

        /// <summary>
        /// Forces when the parts move along velocityDir (world, unit) through air at dynamic pressure q (kPa) and Mach
        /// mach; reynolds is the game's pseudo-Reynolds drag multiplier (DragCurvePseudoReynolds of density x speed).
        /// Torque about center (world).
        /// </summary>
        public static Forces Compute(IList<Part> parts, Vector3d center, Vector3d velocityDir, double q, double mach, double reynolds)
        {
            var result = new Forces();
            if (parts == null)
                return result;
            bool editor = HighLogic.LoadedSceneIsEditor;
            Vector3 dir = (Vector3)velocityDir;
            foreach (Part part in parts)
            {
                if (part == null || part.partTransform == null || part.ShieldedFromAirstream)
                    continue;
                bool physicsless = IsPhysicsless(part, editor);
                if (physicsless && !PhysicsGlobals.ApplyDragToNonPhysicsParts)
                    continue;

                double dragValue = DragValue(part, dir, (float)mach, out DragCubeList.CubeData cube);
                double drag = q * dragValue * reynolds * PhysicsGlobals.DragMultiplier;
                Vector3d at = physicsless && PhysicsGlobals.ApplyDragToNonPhysicsPartsAtParentCoM
                    ? ParentCenter(part, editor)
                    : (Vector3d)part.partTransform.TransformPoint(part.CoPOffset);
                result.Drag += drag;
                result.Force += -velocityDir * drag;
                result.Torque += Vector3d.Cross(at - center, -velocityDir * drag);

                if (!part.hasLiftModule && !part.DragCubes.None)
                {
                    double scalar = q * part.bodyLiftMultiplier * PhysicsGlobals.BodyLiftMultiplier
                                    * PhysicsGlobals.BodyLiftCurve.liftMachCurve.Evaluate((float)mach);
                    Vector3d lift = Vector3.ProjectOnPlane(part.transform.rotation * ((float)scalar * cube.liftForce), -dir);
                    Vector3d liftAt = physicsless && PhysicsGlobals.ApplyDragToNonPhysicsPartsAtParentCoM
                        ? ParentCenter(part, editor)
                        : (Vector3d)part.partTransform.TransformPoint(part.CoLOffset);
                    result.Lift += lift;
                    result.Force += lift;
                    result.Torque += Vector3d.Cross(liftAt - center, lift);
                }

                foreach (PartModule module in part.Modules)
                {
                    if (!(module is ModuleLiftingSurface surface))
                        continue;
                    if (!Surface(surface, dir, q, mach, out Vector3 surfaceLift, out Vector3 surfaceDrag))
                        continue;
                    result.Lift += (Vector3d)surfaceLift;
                    result.Drag += surfaceDrag.magnitude;
                    result.Torque += Vector3d.Cross((Vector3d)part.partTransform.TransformPoint(part.CoLOffset) - center, surfaceLift);
                    result.Torque += Vector3d.Cross((Vector3d)part.partTransform.TransformPoint(part.CoPOffset) - center, surfaceDrag);
                    result.Force += (Vector3d)(surfaceLift + surfaceDrag);
                }
            }
            return result;
        }

        /// <summary>
        /// Drag per unit of dynamic pressure, kN/kPa, when the parts move along velocityDir at Mach mach, before the
        /// pseudo-Reynolds multiplier. Lifting surfaces included. What the descent simulation tabulates.
        /// </summary>
        public static double DragPerPressure(IList<Part> parts, Vector3d velocityDir, double mach) =>
            Compute(parts, Vector3d.zero, velocityDir, 1.0, mach, 1.0).Drag;

        /// <summary>Frontal area of a part facing the flow along velocityDir after occlusion by its neighbours, m².</summary>
        public static double FrontalArea(Part part, Vector3d velocityDir, double mach)
        {
            if (part == null || part.partTransform == null || part.ShieldedFromAirstream || part.DragCubes == null || part.DragCubes.None)
                return 0;
            DragValue(part, (Vector3)velocityDir, (float)mach, out DragCubeList.CubeData cube);
            return cube.crossSectionalArea;
        }

        /// <summary>The game's CalculateDragValue for a flight along dir (world, unit): kN per kPa.</summary>
        private static double DragValue(Part part, Vector3 dir, float mach, out DragCubeList.CubeData cube)
        {
            cube = new DragCubeList.CubeData();
            cube.Reset();
            DragCubeList cubes = part.DragCubes;
            bool useCubes = cubes != null && !cubes.None;
            if (useCubes)
            {
                // FlightIntegrator: dragVectorDirLocal = -InverseTransformDirection(velocity dir); SetDrag(v) adds -v.
                Vector3 local = -part.partTransform.InverseTransformDirection(dir);
                Vector3 surface = cubes.RotateDragVector ? cubes.DragVectorRotation * -local : -local;
                cubes.AddSurfaceDragDirection(surface, mach, ref cube);
            }

            switch (part.dragModel)
            {
                case Part.DragModel.DEFAULT:
                    return cube.areaDrag * PhysicsGlobals.DragCubeMultiplier;
                case Part.DragModel.SPHERICAL:
                    return part.maximum_drag;
                case Part.DragModel.CYLINDRICAL:
                    return Mathf.Lerp(part.minimum_drag, part.maximum_drag,
                        Mathf.Abs(Vector3.Dot(part.partTransform.TransformDirection(part.dragReferenceVector), dir)));
                case Part.DragModel.CONIC:
                    return Mathf.Lerp(part.minimum_drag, part.maximum_drag,
                        Vector3.Angle(part.partTransform.TransformDirection(part.dragReferenceVector), dir) / 180f);
                case Part.DragModel.CUBE:
                    return !PhysicsGlobals.DragCubesUseSpherical && useCubes
                        ? cube.areaDrag * PhysicsGlobals.DragCubeMultiplier
                        : part.maximum_drag;
                default:
                    return 0;
            }
        }

        /// <summary>
        /// Lift and drag of a wing or fin for a flight along dir, kN (ModuleLiftingSurface's own formulas, deflection
        /// of control surfaces left as it is). The module's display fields are put back afterwards.
        /// </summary>
        private static bool Surface(ModuleLiftingSurface surface, Vector3 dir, double q, double mach, out Vector3 lift, out Vector3 drag)
        {
            lift = drag = Vector3.zero;
            float liftScalar = surface.liftScalar, dragScalar = surface.dragScalar;
            try
            {
                surface.SetupCoefficients(dir, out Vector3 nVel, out Vector3 liftVector, out float liftDot, out float absDot);
                lift = surface.GetLiftVector(liftVector, liftDot, absDot, q * 1000.0, (float)mach);
                if (surface.useInternalDragModel)
                    drag = surface.GetDragVector(nVel, absDot, q * 1000.0, (float)mach);
                return true;
            }
            catch (Exception)
            {
                return false; // not started yet (no base transform / attach node)
            }
            finally
            {
                surface.liftScalar = liftScalar;
                surface.dragScalar = dragScalar;
            }
        }

        /// <summary>
        /// Parts without their own rigidbody (PhysicsSignificance = 1): in flight their mass and forces go to the parent.
        /// In the editor nothing has a rigidbody yet, so the config flag decides.
        /// </summary>
        public static bool IsPhysicsless(Part part, bool editor)
        {
            if (!editor)
                return part.rb == null;
            return part.parent != null && (part.PhysicsSignificance == 1 || part.physicalSignificance == Part.PhysicalSignificance.NONE);
        }

        /// <summary>Centre of mass of the nearest ancestor with physics: where the game applies a physicsless part's drag.</summary>
        private static Vector3d ParentCenter(Part part, bool editor)
        {
            Part p = part.parent;
            while (p != null && IsPhysicsless(p, editor))
                p = p.parent;
            if (p == null)
                return part.partTransform.TransformPoint(part.CoPOffset);
            return !editor && p.rb != null ? (Vector3d)p.rb.worldCenterOfMass : (Vector3d)p.transform.TransformPoint(p.CoMOffset);
        }
    }
}
