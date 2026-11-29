using System;
using System.Collections.Generic;
using System.Linq;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// For the time of a computation, the drag cubes of the deployed retractable panels (ModuleDeployablePart: solar
    /// panels, radiators) are switched to their retracted cube, then put back. In the air they are folded (the
    /// radiators by our RadiatorControl, panels would break off), and a sun-tracking panel blends its two extended
    /// cubes by the pivot angle. 2026-10-18 (wolf_cree_kerbin, two conformal KSPIE radiators, 12.85 m² faces
    /// extended): in orbit the prediction jumped by ±40 km at every drag table rebuild, and by 200 km when the
    /// radiators folded at the top of the atmosphere. Main thread only.
    /// </summary>
    internal sealed class RetractedDeployables : IDisposable
    {
        private readonly List<KeyValuePair<Part, List<KeyValuePair<string, float>>>> _saved =
            new List<KeyValuePair<Part, List<KeyValuePair<string, float>>>>();

        public RetractedDeployables(IList<Part> parts)
        {
            foreach (Part part in parts)
            {
                DragCubeList cubes = part.DragCubes;
                if (cubes == null || cubes.None || cubes.Procedural)
                    continue;
                ModuleDeployablePart deployable = part.FindModuleImplementing<ModuleDeployablePart>();
                if (deployable == null || !deployable.retractable || deployable.deployState == ModuleDeployablePart.DeployState.RETRACTED
                    || deployable.deployState == ModuleDeployablePart.DeployState.BROKEN)
                    continue;
                DragCube retracted = cubes.Cubes.FirstOrDefault(c => c.Name.StartsWith("RETRACTED", StringComparison.OrdinalIgnoreCase));
                if (retracted == null)
                    continue;
                _saved.Add(new KeyValuePair<Part, List<KeyValuePair<string, float>>>(part,
                    cubes.Cubes.Select(c => new KeyValuePair<string, float>(c.Name, c.Weight)).ToList()));
                foreach (DragCube cube in cubes.Cubes)
                    cubes.SetCubeWeight(cube.Name, cube == retracted ? 1f : 0f);
                cubes.SetDragWeights();
                cubes.SetPartOcclusion();
            }
        }

        /// <summary>How many parts were folded for the computation.</summary>
        public int Count => _saved.Count;

        public void Dispose()
        {
            foreach (KeyValuePair<Part, List<KeyValuePair<string, float>>> pair in _saved)
            {
                DragCubeList cubes = pair.Key.DragCubes;
                if (cubes == null)
                    continue;
                foreach (KeyValuePair<string, float> weight in pair.Value)
                    cubes.SetCubeWeight(weight.Key, weight.Value);
                cubes.SetDragWeights();
                cubes.SetPartOcclusion();
            }
            _saved.Clear();
        }
    }
}
