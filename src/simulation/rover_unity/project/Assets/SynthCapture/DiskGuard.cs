using System.IO;
using UnityEngine;

namespace SynthCapture
{
    /// <summary>Free-space checks shared by every dataset writer.</summary>
    public static class DiskGuard
    {
        /// <summary>
        /// Free space, in GB, on the drive holding <paramref name="path"/>: the mount
        /// with the longest matching root. Returns 0 when it cannot be read, so a
        /// caller refuses to keep writing blind.
        /// </summary>
        public static double FreeGB(string path, string who)
        {
            try
            {
                // Resolve symlinks first (Datasets/sequences may link to a pen drive),
                // or the drive below would be judged by the link's location instead.
                string full = RealPath(Path.GetFullPath(path));
                DriveInfo best = null;
                foreach (var d in DriveInfo.GetDrives())
                {
                    string root = d.RootDirectory.FullName;
                    if (!d.IsReady || !full.StartsWith(root, System.StringComparison.OrdinalIgnoreCase)) continue;
                    if (best == null || root.Length > best.RootDirectory.FullName.Length) best = d;
                }
                if (best == null) throw new IOException("no mounted drive contains " + full);
                return best.AvailableFreeSpace / 1e9;
            }
            catch (System.Exception e)
            {
                Debug.LogWarning($"[{who}] Could not read free disk space: {e.Message}");
                return 0;
            }
        }

        /// <summary>
        /// The path with every symlink resolved (readlink -f), or the path unchanged
        /// where that is unavailable. The deepest existing ancestor is resolved, so it
        /// works before the target folder has been created.
        /// </summary>
        public static string RealPath(string path)
        {
            if (Application.platform != RuntimePlatform.LinuxEditor &&
                Application.platform != RuntimePlatform.OSXEditor &&
                Application.platform != RuntimePlatform.LinuxPlayer &&
                Application.platform != RuntimePlatform.OSXPlayer)
                return path;
            try
            {
                var psi = new System.Diagnostics.ProcessStartInfo("readlink", $"-m \"{path}\"")
                {
                    RedirectStandardOutput = true,
                    UseShellExecute = false,
                    CreateNoWindow = true,
                };
                using (var p = System.Diagnostics.Process.Start(psi))
                {
                    string resolved = p.StandardOutput.ReadToEnd().Trim();
                    if (!p.WaitForExit(2000) || p.ExitCode != 0 || resolved.Length == 0) return path;
                    return resolved;
                }
            }
            catch
            {
                return path;
            }
        }
    }
}
