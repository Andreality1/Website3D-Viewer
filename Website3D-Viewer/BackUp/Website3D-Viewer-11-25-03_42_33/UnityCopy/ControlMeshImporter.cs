using System;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;

// Converts a mesh from another program (OBJ text) into the control mesh format: points and panels.
// Each quad face becomes one panel. A triangle is split into three quads around its centre point.
// Positions are mirrored in z, as Unity's own OBJ import does, so the mesh looks the same as in the source program.
// Points that share a position are merged, so neighbouring panels share their points.
// The corner order of a quad face (c00, c10, c01, c11) is the face order 0, 1, 3, 2, so the tops follow the faces.
public static class ControlMeshImporter
{
    // Converts the text of an OBJ file. Returns false, with the reason, when the file cannot be converted.
    public static bool FromObj(string text, string name, out ControlMeshFile data, out string message)
    {
        data = null;
        message = "";
        var raw = new List<Vector3>();
        var faces = new List<int[]>();

        try
        {
            foreach (string line0 in text.Replace("\r", "").Split('\n'))
            {
                string line = line0.Trim();
                if (line.StartsWith("v "))
                {
                    string[] t = line.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
                    if (t.Length < 4) { message = "A vertex line has fewer than 3 numbers."; return false; }
                    float x = float.Parse(t[1], CultureInfo.InvariantCulture);
                    float y = float.Parse(t[2], CultureInfo.InvariantCulture);
                    float z = float.Parse(t[3], CultureInfo.InvariantCulture);
                    raw.Add(new Vector3(x, y, -z));   // mirrored in z
                }
                else if (line.StartsWith("f "))
                {
                    string[] t = line.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
                    int n = t.Length - 1;
                    if (n != 3 && n != 4)
                    {
                        message = "A face has " + n + " corners. Only triangles and quads can be converted.";
                        return false;
                    }
                    int[] f = new int[n];
                    for (int k = 0; k < n; k++)
                    {
                        string part = t[k + 1].Split('/')[0];   // "12/3/4" uses only the vertex number
                        int idx = int.Parse(part, CultureInfo.InvariantCulture);
                        idx = idx < 0 ? raw.Count + idx : idx - 1;   // negative numbers count back from the last vertex
                        if (idx < 0 || idx >= raw.Count)
                        {
                            message = "A face uses vertex " + part + ", which is not defined before it.";
                            return false;
                        }
                        f[k] = idx;
                    }
                    faces.Add(f);
                }
            }
        }
        catch (FormatException)
        {
            message = "A vertex or face line has a value that is not a number.";
            return false;
        }

        // merge vertices that share a position (OBJ files often repeat a vertex for each texture seam)
        var points = new List<Vector3>();
        var weld = new int[raw.Count];
        var byPosition = new Dictionary<string, int>();
        for (int i = 0; i < raw.Count; i++)
        {
            string key = PositionKey(raw[i]);
            int id;
            if (!byPosition.TryGetValue(key, out id))
            {
                id = points.Count;
                byPosition[key] = id;
                points.Add(raw[i]);
            }
            weld[i] = id;
        }

        // each panel lists its corners as c00, c10, c01, c11
        var panels = new List<int[]>();
        var midpoints = new Dictionary<long, int>();
        int triangles = 0;
        foreach (int[] face in faces)
        {
            int[] f = new int[face.Length];
            for (int k = 0; k < face.Length; k++) f[k] = weld[face[k]];
            for (int i = 0; i < f.Length; i++)
                for (int j = i + 1; j < f.Length; j++)
                    if (f[i] == f[j]) { message = "A face uses the same point twice."; return false; }

            if (f.Length == 4)
            {
                // the face runs around the panel in the order 00, 10, 11, 01
                panels.Add(new[] { f[0], f[1], f[3], f[2] });
            }
            else
            {
                // a triangle becomes three quads around its centre point
                triangles++;
                int a = f[0], b = f[1], c = f[2];
                int ab = Midpoint(a, b, points, midpoints);
                int bc = Midpoint(b, c, points, midpoints);
                int ca = Midpoint(c, a, points, midpoints);
                int centre = points.Count;
                points.Add((points[a] + points[b] + points[c]) * (1f / 3f));
                panels.Add(new[] { a, ab, ca, centre });
                panels.Add(new[] { b, bc, ab, centre });
                panels.Add(new[] { c, ca, bc, centre });
            }
        }

        if (points.Count < 4 || panels.Count == 0)
        {
            message = "The file has no faces that can become panels.";
            return false;
        }

        // an edge can border at most two panels, otherwise the shape is not a surface
        var uses = new Dictionary<long, int>();
        foreach (int[] p in panels)
        {
            int[] ring = { p[0], p[1], p[3], p[2] };
            for (int e = 0; e < 4; e++)
            {
                long key = EdgeKey(ring[e], ring[(e + 1) % 4]);
                int seen;
                uses.TryGetValue(key, out seen);
                uses[key] = seen + 1;
            }
        }
        foreach (int count in uses.Values)
            if (count > 2)
            {
                message = "An edge is shared by more than two faces, so the file is not a surface.";
                return false;
            }

        data = new ControlMeshFile
        {
            name = name,
            points = new ControlMeshPoint[points.Count],
            panels = new ControlMeshPanel[panels.Count]
        };
        for (int i = 0; i < points.Count; i++)
            data.points[i] = new ControlMeshPoint { name = "P" + i, x = points[i].x, y = points[i].y, z = points[i].z };
        for (int i = 0; i < panels.Count; i++)
            data.panels[i] = new ControlMeshPanel { corners = panels[i] };

        message = "Converted " + points.Count + " points and " + panels.Count + " panels"
            + (triangles > 0 ? " (" + triangles + " triangles split into quads)" : "") + ".";
        return true;
    }

    static string PositionKey(Vector3 p)
    {
        // positions that agree to 0.00001 share a key
        return ((long)Math.Round(p.x * 100000.0)) + " " + ((long)Math.Round(p.y * 100000.0)) + " " + ((long)Math.Round(p.z * 100000.0));
    }

    static long EdgeKey(int a, int b)
    {
        return (long)Math.Min(a, b) * 1000000L + Math.Max(a, b);
    }

    // the middle point of an edge, made once and shared by the two triangles that use the edge
    static int Midpoint(int a, int b, List<Vector3> points, Dictionary<long, int> midpoints)
    {
        long key = EdgeKey(a, b);
        int id;
        if (!midpoints.TryGetValue(key, out id))
        {
            id = points.Count;
            points.Add((points[a] + points[b]) * 0.5f);
            midpoints[key] = id;
        }
        return id;
    }
}
