using System.IO;
using System.Text;
using UnityEngine;

namespace GuidewireSim
{
    /**
     * Minimal JSONL logger for dataset generation: logs pre-correction positions, per-node displacement vectors, and post-correction positions.
     * Intended to be called once per simulation loop when enabled.
     */
    public class DataLogger : MonoBehaviour
    {
        [Tooltip("Relative file name to write JSONL samples. Written under Application.persistentDataPath.")]
        [SerializeField] string fileName = "guidewire_dataset.jsonl";
        [Tooltip("Limit number of samples to write this run (0 = unlimited).")]
        [SerializeField] int maxSamples = 0;
        [Tooltip("Also log a compact summary to the console for quick checks.")]
        [SerializeField] bool logToConsole = false;

        int written = 0;
        string fullPath;

        private void Awake()
        {
            string dir = Path.Combine(Application.persistentDataPath, "guidewire_logs");
            if (!Directory.Exists(dir)) Directory.CreateDirectory(dir);
            fullPath = Path.Combine(dir, fileName);
        }

        public void LogStep(Vector3[] pre, Vector3[] disp, Vector3[] post)
        {
            if (maxSamples > 0 && written >= maxSamples) return;
            if (pre == null || post == null) return;

            var sb = new StringBuilder(1024);
            sb.Append('{');
            AppendArray(sb, "pre", pre);
            sb.Append(',');
            AppendArray(sb, "disp", disp);
            sb.Append(',');
            AppendArray(sb, "post", post);
            sb.Append('}');

            try
            {
                File.AppendAllText(fullPath, sb.ToString());
                File.AppendAllText(fullPath, "\n");
                written++;
                if (logToConsole)
                {
                    Debug.Log($"Logged sample #{written} to {fullPath} (N={pre.Length}).");
                }
            }
            catch (System.Exception ex)
            {
                Debug.LogWarning($"DataLogger write failed: {ex.Message}");
            }
        }

        private void AppendArray(StringBuilder sb, string name, Vector3[] v)
        {
            sb.Append('"').Append(name).Append('"').Append(':');
            if (v == null)
            {
                sb.Append("null");
                return;
            }
            sb.Append('[');
            bool first = true;
            for (int i = 0; i < v.Length; i++)
            {
                if (!first) sb.Append(',');
                first = false;
                sb.Append('[');
                sb.Append(v[i].x.ToString("R")).Append(',')
                  .Append(v[i].y.ToString("R")).Append(',')
                  .Append(v[i].z.ToString("R"));
                sb.Append(']');
            }
            sb.Append(']');
        }
    }
}

