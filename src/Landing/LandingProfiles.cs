using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;

namespace MechJebTweaks.Landing
{
    /// <summary>
    /// Named landing profiles (decision 10), shared by every save: the body, the deorbit / entry / final settings
    /// (<see cref="DeorbitSettings"/>) and the braking plan (<see cref="BrakePlan"/>), one file each in
    /// PluginData/LandingProfiles. The window lists only the profiles of the current body; the "default" of any body
    /// is <see cref="DeorbitSettings.ResetToDefaults"/> with the plan from the body's atmosphere.
    /// </summary>
    internal static class LandingProfiles
    {
        private const string RootName = "MJT_LANDING_PROFILE";

        private static string Folder =>
            Path.Combine(KSPUtil.ApplicationRootPath, "GameData", "MechJebTweaks", "PluginData", "LandingProfiles");

        internal sealed class Profile
        {
            public string Name, File;
        }

        /// <summary>The profiles saved for this body, sorted by name.</summary>
        public static List<Profile> List(CelestialBody body)
        {
            var found = new List<Profile>();
            try
            {
                if (Directory.Exists(Folder))
                    foreach (string file in Directory.GetFiles(Folder, "*.cfg"))
                    {
                        ConfigNode root = ConfigNode.Load(file)?.GetNode(RootName);
                        if (root == null || root.GetValue("body") != body.bodyName)
                            continue;
                        string name = root.GetValue("name");
                        found.Add(new Profile { Name = string.IsNullOrEmpty(name) ? Path.GetFileNameWithoutExtension(file) : name, File = file });
                    }
            }
            catch (Exception e)
            {
                Log.Warning($"landing profiles: cannot list {Folder}: {e.Message}");
            }
            return found.OrderBy(p => p.Name, StringComparer.CurrentCultureIgnoreCase).ToList();
        }

        /// <summary>The file of a body's profile. Before 0.2.3 it was the name alone, and one saved for another body under the same name wrote it over: such a file is
        /// read as it is and gets the new name with the next saving.</summary>
        private static string FileOf(string name, string body) => Path.Combine(Folder, Safe(body + " - " + name.Trim()) + ".cfg");

        /// <summary>A name as a config value holds it: «//» begins a comment there and braces a node.</summary>
        private static string Clean(string name)
        {
            string s = name.Replace("{", "(").Replace("}", ")");
            while (s.Contains("//"))
                s = s.Replace("//", "/");
            return s.Trim().TrimEnd('/').Trim();
        }

        private static string Safe(string name) => new string(name.Select(c => Path.GetInvalidFileNameChars().Contains(c) ? '_' : c).ToArray());

        public static void Save(string name, CelestialBody body)
        {
            name = Clean(name);
            if (name.Length == 0)
                return;
            var root = new ConfigNode(RootName);
            root.AddValue("name", name.Trim());
            root.AddValue("body", body.bodyName);
            root.AddValue("saved", DateTime.Now.ToString("yyyy-MM-dd HH:mm"));
            DeorbitSettings.WriteTo(root, body.bodyName);
            BrakePlan.WriteTo(root);
            Directory.CreateDirectory(Folder);
            var file = new ConfigNode();
            file.AddNode(root);
            string old = List(body).Find(p => p.Name == name)?.File, path;
            if (old != null && !Path.GetFileName(old).Equals(Safe(name) + ".cfg", StringComparison.OrdinalIgnoreCase))
                path = old;
            else
            {
                // «a:b» and «a?b», «Work» and «work» make one file name: the other profile is not written over
                path = FileOf(name, body.bodyName);
                for (int i = 2; File.Exists(path); i++)
                    path = FileOf(name + " " + i, body.bodyName);
            }
            file.Save(path);
            if (old != null && old != path)
                File.Delete(old);
            Log.Info($"landing profiles: saved \"{name.Trim()}\" for {body.bodyName}: {DeorbitSettings.Describe()}; braking plan {BrakePlan.Describe()}");
        }

        public static bool Load(Profile profile, CelestialBody body)
        {
            string name = profile.Name;
            ConfigNode root = File.Exists(profile.File) ? ConfigNode.Load(profile.File)?.GetNode(RootName) : null;
            if (root == null)
            {
                Log.Warning($"landing profiles: no profile \"{name}\" for {body.bodyName}");
                return false;
            }
            DeorbitSettings.ReadFrom(root, root.GetValue("body"));
            DeorbitSettings.SaveIfChanged();
            BrakePlan.ReadFrom(root);
            Log.Info($"landing profiles: loaded \"{name}\": {DeorbitSettings.Describe()}; braking plan {BrakePlan.Describe()}");
            return true;
        }

        public static void Delete(Profile profile, CelestialBody body)
        {
            if (File.Exists(profile.File))
                File.Delete(profile.File);
            Log.Info($"landing profiles: deleted \"{profile.Name}\" of {body.bodyName}");
        }

        /// <summary>The body's default profile: the settings as the mod ships them, the plan from its atmosphere.</summary>
        public static void LoadDefault(CelestialBody body)
        {
            DeorbitSettings.ResetToDefaults(body.bodyName);
            DeorbitSettings.SaveIfChanged();
            BrakePlan.ResetToDefaults(body);
            Log.Info($"landing profiles: default for {body.bodyName}: {DeorbitSettings.Describe()}; braking plan {BrakePlan.Describe()}");
        }
    }

    /// <summary>
    /// The player's own landing points (decision 9), per body, shared by every save, in PluginData/LandingSites.cfg:
    /// "remember the current target" under a name, pick one back as MechJeb's target.
    /// </summary>
    internal static class LandingSites
    {
        public class Site
        {
            public string Body, Name;
            public double Latitude, Longitude;
        }

        private static List<Site> _sites;

        private static string FilePath =>
            Path.Combine(KSPUtil.ApplicationRootPath, "GameData", "MechJebTweaks", "PluginData", "LandingSites.cfg");

        public static List<Site> Of(CelestialBody body)
        {
            Load();
            return _sites.Where(s => s.Body == body.bodyName).OrderBy(s => s.Name, StringComparer.CurrentCultureIgnoreCase).ToList();
        }

        /// <summary>Adds a point, or moves the one of that name on that body.</summary>
        public static void Remember(CelestialBody body, string name, double lat, double lon)
        {
            Load();
            name = name.Trim();
            _sites.RemoveAll(s => s.Body == body.bodyName && s.Name == name);
            _sites.Add(new Site { Body = body.bodyName, Name = name, Latitude = lat, Longitude = lon });
            Save();
            Log.Info($"landing sites: \"{name}\" on {body.bodyName} at {lat:F5}°, {lon:F5}°");
        }

        public static void Forget(CelestialBody body, string name)
        {
            Load();
            _sites.RemoveAll(s => s.Body == body.bodyName && s.Name == name);
            Save();
            Log.Info($"landing sites: forgot \"{name}\" on {body.bodyName}");
        }

        private static void Load()
        {
            if (_sites != null)
                return;
            _sites = new List<Site>();
            try
            {
                if (!File.Exists(FilePath))
                    return;
                ConfigNode root = ConfigNode.Load(FilePath);
                if (root == null)
                    return;
                foreach (ConfigNode node in root.GetNodes("SITE"))
                {
                    var site = new Site { Body = node.GetValue("body"), Name = node.GetValue("name") };
                    double.TryParse(node.GetValue("lat"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out site.Latitude);
                    double.TryParse(node.GetValue("lon"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out site.Longitude);
                    if (!string.IsNullOrEmpty(site.Body) && !string.IsNullOrEmpty(site.Name))
                        _sites.Add(site);
                }
            }
            catch (Exception e)
            {
                Log.Warning($"landing sites: cannot read {FilePath}: {e.Message}");
            }
        }

        private static void Save()
        {
            try
            {
                Directory.CreateDirectory(Path.GetDirectoryName(FilePath));
                var root = new ConfigNode();
                foreach (Site site in _sites)
                {
                    ConfigNode node = root.AddNode("SITE");
                    node.AddValue("body", site.Body);
                    node.AddValue("name", site.Name);
                    node.AddValue("lat", site.Latitude.ToString("R", System.Globalization.CultureInfo.InvariantCulture));
                    node.AddValue("lon", site.Longitude.ToString("R", System.Globalization.CultureInfo.InvariantCulture));
                }
                root.Save(FilePath);
            }
            catch (Exception e)
            {
                Log.Warning($"landing sites: cannot write {FilePath}: {e.Message}");
            }
        }
    }
}
