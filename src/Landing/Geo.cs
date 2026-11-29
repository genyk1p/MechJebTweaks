using System;
using UnityEngine;

namespace MechJebTweaks.Landing
{
    /// <summary>Surface geometry of a body: local axes, track direction, distances and the miss of a landing point.</summary>
    internal static class Geo
    {
        /// <summary>
        /// Up, north and east at a surface point (world unit vectors), taken from the body's own latitude/longitude
        /// grid, so they hold whatever the handedness of the frame and the direction the body turns.
        /// </summary>
        public static void Axes(CelestialBody body, double lat, double lon, out Vector3d up, out Vector3d north, out Vector3d east)
        {
            const double d = 0.01;
            up = body.GetSurfaceNVector(lat, lon);
            north = Vector3d.Exclude(up, body.GetSurfaceNVector(lat + d, lon) - body.GetSurfaceNVector(lat - d, lon)).normalized;
            east = Vector3d.Exclude(up, body.GetSurfaceNVector(lat, lon + d) - body.GetSurfaceNVector(lat, lon - d)).normalized;
        }

        /// <summary>Direction of the horizontal part of a velocity (world) at a point, degrees clockwise from north.</summary>
        public static double Heading(CelestialBody body, double lat, double lon, Vector3d velocity)
        {
            Axes(body, lat, lon, out Vector3d up, out Vector3d north, out Vector3d east);
            Vector3d horizontal = velocity - Vector3d.Dot(velocity, up) * up;
            if (horizontal.magnitude < 1e-6)
                return 0;
            double heading = Math.Atan2(Vector3d.Dot(horizontal, east), Vector3d.Dot(horizontal, north)) * Mathf.Rad2Deg;
            return heading < 0 ? heading + 360 : heading;
        }

        /// <summary>Great-circle distance at sea level, m.</summary>
        public static double Distance(CelestialBody body, double lat1, double lon1, double lat2, double lon2)
        {
            double angle = Vector3d.Angle(body.GetSurfaceNVector(lat1, lon1), body.GetSurfaceNVector(lat2, lon2)) * Mathf.Deg2Rad;
            return angle * body.Radius;
        }

        /// <summary>
        /// Where a landing point lies from the target along the track (heading, degrees): down &gt; 0 beyond the target
        /// (overshoot), &lt; 0 short of it; cross &gt; 0 to the right of the track, &lt; 0 to the left. Metres at sea level.
        /// </summary>
        public static void Miss(CelestialBody body, double targetLat, double targetLon, double lat, double lon, double heading,
            out double down, out double cross)
        {
            Axes(body, targetLat, targetLon, out Vector3d up, out Vector3d north, out Vector3d east);
            Vector3d offset = (body.GetSurfaceNVector(lat, lon) - up) * body.Radius;
            double h = heading * Mathf.Deg2Rad;
            Vector3d along = north * Math.Cos(h) + east * Math.Sin(h);
            Vector3d right = -north * Math.Sin(h) + east * Math.Cos(h);
            down = Vector3d.Dot(offset, along);
            cross = Vector3d.Dot(offset, right);
            // The chord is shorter than the arc: scale both to the great-circle distance.
            double flat = Math.Sqrt(down * down + cross * cross);
            if (flat > 1)
            {
                double scale = Distance(body, targetLat, targetLon, lat, lon) / flat;
                down *= scale;
                cross *= scale;
            }
        }
    }
}
