using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;

// Numbers for the 3D view, computed from the Surface script: the summary, and the scene data (mesh, curvature at each
// vertex, normal arrows, panel edges, seams). The seam numbers are the ones the harness reports: G0 gap, G1 angle and
// the G2 jump of normal curvature across each shared side.
public class ViewerInfo
{
    public int Points;
    public int Panels;
    public bool Closed;
    public float Volume;
    public int ReversedSeams;
    public int Seams;
    public double WorstGap;
    public double WorstAngle;
    public double WorstJump;
    // where each worst value is: the two panels, the corners of the seam, and how far along it
    public string WorstGapAt = "";
    public string WorstAngleAt = "";
    public string WorstJumpAt = "";
    public float PeakCurvature;
    public int Triangles;
    public int Edges;
    public float ShortestEdge;
    public float AverageEdge;
    public float LongestEdge;
    public float EdgeRatio;
    public float EdgesWithin25;   // percent of the edges whose length is within 25% of the average
    public float RemeshSeconds;   // time the remeshing took, when the even triangles are on
    public int OrderedN;          // cells per panel side of the ordered grid, 0 when it is off
    public string OrderedChecks = "";   // the two checks of the ordered grid (OrderedGrid.Validate)
    public int EvenPanels;              // panels of the even panel layer (PanelLayout.cs), 0 when it is off
    public float EvenPanelSize;         // its panel size, as a multiple of the average original panel
    public string EvenPanelChecks = ""; // checks 1..9 of the even panels
}

public static class ViewerData
{
    const int Grid = 8;         // mesh samples per panel side (the same as the Unity UpdateMesh)
    const int Along = 12;       // samples per panel side for the drawn edges
    const int SeamSamples = 9;  // samples along each seam, away from its two ends

    const int Iterations = 10;   // remeshing passes, when the even triangles are on (Remesh.cs)
    static readonly float[] CU = { 0f, 1f, 0f, 1f };
    static readonly float[] CV = { 0f, 0f, 1f, 1f };

    // Returns the scene as JSON, and fills info with the summary numbers.
    // orderedN >= 2 builds the ordered grid (OrderedGrid.cs, n x n cells in every panel) instead of the other meshes.
    // panelsN >= 2 builds the even panels (PanelLayout.cs: diamond panels of about one size, n x n cells each), with
    // panelSize the panel size as a multiple of the average original panel.
    public static string Build(Surface_3D_NURBS_22 s, out ViewerInfo info, bool even = false, int orderedN = 0,
        int panelsN = 0, float panelSize = 0.5f)
    {
        info = new ViewerInfo
        {
            Points = s.pos.Length,
            Panels = s.PanelCount,
            Closed = s.IsClosed(),
            Volume = s.EnclosedVolume(),
            ReversedSeams = s.CountReversedSeams()
        };

        var nets = new Vector3[s.PanelCount][,];
        for (int p = 0; p < s.PanelCount; p++) nets[p] = s.PanelNetOf(p);

        // the mesh: the display grid, or (when even is on) the triangles made close to one size by Remesh.cs
        Vector3[] verts, norms;
        int[] tris;
        int[] vPanel;
        float[] vU, vV;
        Vector3[] tint = null;            // a colour per vertex (the even panels), or none
        var borders = new List<float>(); var borderCol = new List<float>();   // the even panels' lines, dots and colors (empty for the other meshes)
        var dots = new List<float>(); var dotCol = new List<float>();
        var unpaired = new List<float>(); var unpairedCol = new List<float>();
        if (panelsN >= 2)
        {
            var clock = System.Diagnostics.Stopwatch.StartNew();
            PanelLayout.Result r = PanelLayout.Build(nets, s.flipNormals, panelsN, panelSize);
            clock.Stop();
            PanelSpheres.Remember(r, nets, s.flipNormals, panelsN);
            verts = r.Verts;
            norms = r.Norms;
            tris = r.Tris;
            vPanel = r.Panel;
            vU = r.U;
            vV = r.V;
            tint = r.Tint;
            borders = r.Borders;
            borderCol = r.BorderCol;
            dots = r.Dots;
            dotCol = r.DotCol;
            unpaired = r.Unpaired;
            unpairedCol = r.UnpairedCol;
            info.RemeshSeconds = (float)clock.Elapsed.TotalSeconds;
            info.OrderedN = panelsN;
            info.EvenPanels = r.PanelCount;
            info.EvenPanelSize = panelSize;
            info.EvenPanelChecks = r.Checks;
        }
        else if (orderedN >= 2)
        {
            var clock = System.Diagnostics.Stopwatch.StartNew();
            OrderedGrid.Result r = OrderedGrid.Build(nets, s.panels, s.flipNormals, orderedN);
            clock.Stop();
            verts = r.Verts;
            norms = r.Norms;
            tris = r.Tris;
            vPanel = r.Panel;
            vU = r.U;
            vV = r.V;
            info.RemeshSeconds = (float)clock.Elapsed.TotalSeconds;
            info.OrderedN = orderedN;
            info.OrderedChecks = OrderedGrid.Validate(r, nets, s.panels).Text;
        }
        else if (even)
        {
            var clock = System.Diagnostics.Stopwatch.StartNew();
            Remesh.Result r = Remesh.Run(s, nets, Iterations);
            clock.Stop();
            verts = r.Verts;
            norms = r.Norms;
            tris = r.Tris;
            vPanel = r.Panel;
            vU = r.U;
            vV = r.V;
            info.RemeshSeconds = (float)clock.Elapsed.TotalSeconds;
        }
        else
        {
            s.BuildMeshArrays(Grid, out verts, out norms, out tris);
            int g = Grid + 1;
            vPanel = new int[verts.Length];
            vU = new float[verts.Length];
            vV = new float[verts.Length];
            for (int id = 0; id < verts.Length; id++)
            {
                int rem = id % (g * g);
                vPanel[id] = id / (g * g);
                vU[id] = (float)(rem / g) / Grid;
                vV[id] = (float)(rem % g) / Grid;
            }
        }
        // the curvature at each vertex (measured against the mesh normal, so it follows the top)
        var curv = new float[verts.Length];
        for (int id = 0; id < verts.Length; id++)
        {
            int p = vPanel[id];
            curv[id] = 0.5f * (CrossCurvature(nets[p], vU[id], vV[id], true, norms[id]) + CrossCurvature(nets[p], vU[id], vV[id], false, norms[id]));
            info.PeakCurvature = Math.Max(info.PeakCurvature, Math.Abs(curv[id]));
        }

        // colour scale: the 95th percentile of |curvature|, so single spikes do not wash out the colours
        var magnitudes = new float[curv.Length];
        for (int i = 0; i < curv.Length; i++) magnitudes[i] = Math.Abs(curv[i]);
        Array.Sort(magnitudes);
        float curvScale = magnitudes.Length > 0 ? magnitudes[Math.Min(magnitudes.Length - 1, (int)(magnitudes.Length * 0.95))] : 1f;
        if (curvScale < 1e-6f) curvScale = 1f;

        // edges of every panel, sampled along its four sides
        var edges = new List<float>();
        for (int p = 0; p < s.PanelCount; p++)
            for (int k = 0; k < Along; k++)
            {
                float t0 = (float)k / Along, t1 = (float)(k + 1) / Along;
                AddSeg(edges, PanelNet.Eval(nets[p], t0, 0f), PanelNet.Eval(nets[p], t1, 0f));
                AddSeg(edges, PanelNet.Eval(nets[p], t0, 1f), PanelNet.Eval(nets[p], t1, 1f));
                AddSeg(edges, PanelNet.Eval(nets[p], 0f, t0), PanelNet.Eval(nets[p], 0f, t1));
                AddSeg(edges, PanelNet.Eval(nets[p], 1f, t0), PanelNet.Eval(nets[p], 1f, t1));
            }

        // one arrow per panel: from its centre along its top
        var arrows = new List<float>();
        for (int p = 0; p < s.PanelCount; p++)
        {
            s.PanelNormal(p, out Vector3 c, out Vector3 n, out float len);
            Vector3 tip = c + n * len;
            Vector3 side = Perpendicular(n);
            Vector3 back = tip - n * (0.25f * len);
            AddSeg(arrows, c, tip);
            AddSeg(arrows, tip, back + side * (0.15f * len));
            AddSeg(arrows, tip, back - side * (0.15f * len));
        }

        // seams: each shared side, sampled; the segment colour shows how far its G2 curvature jump goes
        var seamSegs = new List<float>();
        var seamJumps = new List<float>();
        double worstGap = 0, worstAngle = 0, worstJump = 0;
        string gapAt = "", angleAt = "", jumpAt = "";
        int seams = 0;
        for (int a = 0; a < s.PanelCount; a++)
            for (int b = a + 1; b < s.PanelCount; b++)
            {
                int[] ca = Corners(s, a), cb = Corners(s, b);
                int[] ring = { ca[0], ca[1], ca[3], ca[2] };
                for (int e = 0; e < 4; e++)
                {
                    int p0 = ring[e], p1 = ring[(e + 1) % 4];
                    int ai = Array.IndexOf(ca, p0), aj = Array.IndexOf(ca, p1);
                    int bi = Array.IndexOf(cb, p0), bj = Array.IndexOf(cb, p1);
                    if (bi < 0 || bj < 0) continue;
                    if ((bi ^ bj) != 1 && (bi ^ bj) != 2) continue;   // a diagonal, not a side
                    seams++;
                    bool aAcrossU = (ai ^ aj) == 2, bAcrossU = (bi ^ bj) == 2;
                    var pts = new Vector3[SeamSamples];
                    var jump = new float[SeamSamples];
                    for (int k = 0; k < SeamSamples; k++)
                    {
                        float t = (k + 1) / (float)(SeamSamples + 1);
                        float ua = CU[ai] + (CU[aj] - CU[ai]) * t, va = CV[ai] + (CV[aj] - CV[ai]) * t;
                        float ub = CU[bi] + (CU[bj] - CU[bi]) * t, vb = CV[bi] + (CV[bj] - CV[bi]) * t;
                        Vector3 pa = PanelNet.Eval(nets[a], ua, va), pb = PanelNet.Eval(nets[b], ub, vb);
                        Vector3 na = TopAt(s, nets[a], ua, va), nb = TopAt(s, nets[b], ub, vb);
                        if (PanelNet.Dot(na, nb) < 0f) nb = -nb;   // compare on the same side, as the harness does
                        double gap = PanelNet.Length(pa - pb);
                        double angle = Math.Acos(Math.Min(1f, PanelNet.Dot(na, nb))) * 180.0 / Math.PI;
                        float ka = CrossCurvature(nets[a], ua, va, aAcrossU, na);
                        float kb = CrossCurvature(nets[b], ub, vb, bAcrossU, nb);
                        pts[k] = pa;
                        jump[k] = Math.Abs(ka - kb);
                        string place = "panels " + a + " and " + b + ", corners " + p0 + " to " + p1 + ", " + (int)(t * 100f) + "% along the seam";
                        if (gap > worstGap) { worstGap = gap; gapAt = place; }
                        if (angle > worstAngle) { worstAngle = angle; angleAt = place; }
                        if (jump[k] > worstJump) { worstJump = jump[k]; jumpAt = place; }
                    }
                    for (int k = 0; k + 1 < SeamSamples; k++)
                    {
                        AddSeg(seamSegs, pts[k], pts[k + 1]);
                        seamJumps.Add(0.5f * (jump[k] + jump[k + 1]));
                    }
                }
            }
        info.Seams = seams;
        info.WorstGap = worstGap;
        info.WorstAngle = worstAngle;
        info.WorstJump = worstJump;
        info.WorstGapAt = gapAt;
        info.WorstAngleAt = angleAt;
        info.WorstJumpAt = jumpAt;

        // the triangle wireframe: every edge once, so the two copies of a seam point count as one point
        int[] canon = Weld(verts);
        var wires = new List<float>();
        var edgeLengths = new List<float>();
        var seenEdges = new HashSet<long>();
        for (int t = 0; t + 2 < tris.Length; t += 3)
            for (int e = 0; e < 3; e++)
            {
                int ci = canon[tris[t + e]], cj = canon[tris[t + (e + 1) % 3]];
                if (ci == cj) continue;
                long key = ci < cj ? (long)ci * verts.Length + cj : (long)cj * verts.Length + ci;
                if (!seenEdges.Add(key)) continue;
                AddSeg(wires, verts[ci], verts[cj]);
                edgeLengths.Add(PanelNet.Length(verts[ci] - verts[cj]));
            }
        info.Triangles = tris.Length / 3;
        info.Edges = edgeLengths.Count;
        if (edgeLengths.Count > 0)
        {
            float shortest = float.MaxValue, longest = 0f, sum = 0f;
            foreach (float l in edgeLengths) { shortest = Math.Min(shortest, l); longest = Math.Max(longest, l); sum += l; }
            float average = sum / edgeLengths.Count;
            int within = 0;
            foreach (float l in edgeLengths) if (Math.Abs(l - average) <= 0.25f * average) within++;
            info.ShortestEdge = shortest;
            info.AverageEdge = average;
            info.LongestEdge = longest;
            info.EdgeRatio = shortest > 1e-9f ? longest / shortest : 0f;
            info.EdgesWithin25 = 100f * within / edgeLengths.Count;
        }

        // colour value of each seam segment: 0 smooth, 1 the worst jump on this shape
        double scale = Math.Max(worstJump, 1e-9);
        List<float> heat = seamJumps.ConvertAll(j => (float)Math.Min(1.0, j / scale));

        var sb = new StringBuilder("{");
        Arr(sb, "positions", Flatten(verts)); sb.Append(",");
        Arr(sb, "normals", Flatten(norms)); sb.Append(",");
        Arr(sb, "curv", curv); sb.Append(",");
        sb.Append("\"tris\":[");
        for (int i = 0; i < tris.Length; i++) { if (i > 0) sb.Append(","); sb.Append(tris[i]); }
        sb.Append("],");
        Arr(sb, "edges", edges); sb.Append(",");
        Arr(sb, "arrows", arrows); sb.Append(",");
        Arr(sb, "seamSegments", seamSegs); sb.Append(",");
        Arr(sb, "seamHeat", heat); sb.Append(",");
        Arr(sb, "wires", wires); sb.Append(",");
        if (tint != null) { Arr(sb, "tint", Flatten(tint)); sb.Append(","); }
        Arr(sb, "borders", borders); sb.Append(",");
        Arr(sb, "borderCol", borderCol); sb.Append(",");
        Arr(sb, "dots", dots); sb.Append(",");
        Arr(sb, "dotCol", dotCol); sb.Append(",");
        Arr(sb, "unpaired", unpaired); sb.Append(",");
        Arr(sb, "unpairedCol", unpairedCol); sb.Append(",");
        sb.Append("\"curvScale\":").Append(curvScale.ToString("R", CultureInfo.InvariantCulture));
        sb.Append("}");
        return sb.ToString();
    }

    // For each point, the number of the first point at the same place (within a thousandth of the shape's size).
    // The two copies of a seam point sit a hair apart, so they count as one point.
    static int[] Weld(Vector3[] pts)
    {
        var lo = new Vector3(float.MaxValue, float.MaxValue, float.MaxValue);
        var hi = new Vector3(float.MinValue, float.MinValue, float.MinValue);
        foreach (Vector3 p in pts)
        {
            lo = new Vector3(Math.Min(lo.x, p.x), Math.Min(lo.y, p.y), Math.Min(lo.z, p.z));
            hi = new Vector3(Math.Max(hi.x, p.x), Math.Max(hi.y, p.y), Math.Max(hi.z, p.z));
        }
        float tol = Math.Max(1e-9f, 1e-3f * PanelNet.Length(hi - lo));
        var result = new int[pts.Length];
        var cells = new Dictionary<(int, int, int), List<int>>();
        for (int i = 0; i < pts.Length; i++)
        {
            int cx = (int)Math.Floor(pts[i].x / tol), cy = (int)Math.Floor(pts[i].y / tol), cz = (int)Math.Floor(pts[i].z / tol);
            int found = -1;
            for (int dx = -1; dx <= 1 && found < 0; dx++)
                for (int dy = -1; dy <= 1 && found < 0; dy++)
                    for (int dz = -1; dz <= 1 && found < 0; dz++)
                    {
                        if (!cells.TryGetValue((cx + dx, cy + dy, cz + dz), out List<int> list)) continue;
                        foreach (int j in list)
                            if (PanelNet.Length(pts[j] - pts[i]) <= tol) { found = j; break; }
                    }
            if (found >= 0) result[i] = result[found];
            else
            {
                result[i] = i;
                if (!cells.TryGetValue((cx, cy, cz), out List<int> own)) cells[(cx, cy, cz)] = own = new List<int>();
                own.Add(i);
            }
        }
        return result;
    }

    // the top of a panel at (u, v), as the Surface script makes it (turned round when flipNormals is set)
    static Vector3 TopAt(Surface_3D_NURBS_22 s, Vector3[,] Q, float u, float v)
    {
        const float h = 1e-3f;
        Vector3 du = (PanelNet.Eval(Q, u + h, v) - PanelNet.Eval(Q, u - h, v)) * (1f / (2f * h));
        Vector3 dv = (PanelNet.Eval(Q, u, v + h) - PanelNet.Eval(Q, u, v - h)) * (1f / (2f * h));
        Vector3 n = PanelNet.Cross(dv, du);
        if (s.flipNormals) n = -n;
        float l = PanelNet.Length(n);
        return l > 1e-9f ? n * (1f / l) : n;
    }

    // the curvature of the panel across the side (u if acrossU, else v), measured against the normal n
    static float CrossCurvature(Vector3[,] q, float u, float v, bool acrossU, Vector3 n)
    {
        float h = 0.02f;
        Vector3 a, b, c = PanelNet.Eval(q, u, v);
        if (acrossU) { a = PanelNet.Eval(q, u - h, v); b = PanelNet.Eval(q, u + h, v); }
        else { a = PanelNet.Eval(q, u, v - h); b = PanelNet.Eval(q, u, v + h); }
        Vector3 d1 = (b - a) * (1f / (2f * h));
        Vector3 d2 = (b - c * 2f + a) * (1f / (h * h));
        float s = PanelNet.Dot(d1, d1);
        return s > 1e-12f ? PanelNet.Dot(d2, n) / s : 0f;
    }

    static int[] Corners(Surface_3D_NURBS_22 s, int p)
    {
        return new[] { s.panels[4 * p], s.panels[4 * p + 1], s.panels[4 * p + 2], s.panels[4 * p + 3] };
    }

    static Vector3 Perpendicular(Vector3 n)
    {
        Vector3 axis = Math.Abs(n.y) < 0.9f ? new Vector3(0f, 1f, 0f) : new Vector3(1f, 0f, 0f);
        Vector3 p = PanelNet.Cross(n, axis);
        float l = PanelNet.Length(p);
        return l > 1e-9f ? p * (1f / l) : new Vector3(1f, 0f, 0f);
    }

    static void AddSeg(List<float> list, Vector3 a, Vector3 b)
    {
        list.Add(a.x); list.Add(a.y); list.Add(a.z);
        list.Add(b.x); list.Add(b.y); list.Add(b.z);
    }

    static IEnumerable<float> Flatten(Vector3[] v)
    {
        foreach (Vector3 p in v) { yield return p.x; yield return p.y; yield return p.z; }
    }

    static void Arr(StringBuilder sb, string name, IEnumerable<float> values)
    {
        sb.Append("\"" + name + "\":[");
        bool first = true;
        foreach (float v in values)
        {
            if (!first) sb.Append(",");
            first = false;
            float x = float.IsFinite(v) ? v : 0f;
            sb.Append(x.ToString("R", CultureInfo.InvariantCulture));
        }
        sb.Append("]");
    }
}
