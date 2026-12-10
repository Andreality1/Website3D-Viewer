using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;

// The ordered grid: every panel is the same n x n cells (n >= 2) inside its own (u, v) square, two triangles per cell,
// always cut along the same diagonal. The grid lines are straight in (u, v): each column is one u value and each row
// one v value, so every cell is a rectangle and every triangle a right triangle in (u, v). Only the spacing of the
// lines changes, so the triangles come out closer to one size in 3D.
//
// The spacing is shared across seams: the u lines of a panel meet its bottom and top sides, the v lines its left and
// right sides, so two panels that share a side must use the same values along it. Those links form chains (side ->
// opposite side of the same panel -> the partner panel -> ...). Each chain gets one table, placed so equal steps of
// the table are equal steps of 3D length, summed over all the panels in the chain.
//
// Lookup: the triangle under (u, v) of panel p is found with a binary search of u in the panel's column values and of
// v in its row values, then the side of the cell's diagonal (Locate).
public static class OrderedGrid
{
    public sealed class Result
    {
        public int N;                 // cells per panel side
        public float[][] UCols;       // UCols[p][a]: the u value of column line a of panel p (a = 0..n)
        public float[][] VRows;       // VRows[p][b]: the v value of row line b of panel p (b = 0..n)
        public Vector3[] Verts;       // (n + 1)^2 per panel, panel p at p * (n + 1)^2 + a * (n + 1) + b
        public Vector3[] Norms;
        public int[] Tris;            // 2 n^2 per panel; cell (a, b) holds triangles 2 (a n + b) and 2 (a n + b) + 1
        public int[] Panel;
        public float[] U;
        public float[] V;
        public int UniformChains;     // chains that kept even (u, v) spacing because their links disagree
        public int Chains;
    }

    const int Samples = 64;      // samples along a panel for its 3D length
    const int Across = 5;        // lines across the panel whose lengths are summed

    // The ordered grid of all panels. panels holds the four corner numbers of each panel, panels[4 * p + k], in the
    // local order (0,0), (1,0), (0,1), (1,1).
    public static Result Build(Vector3[][,] nets, int[] panels, bool flipNormals, int n)
    {
        if (n < 2) throw new ArgumentException("OrderedGrid: n must be 2 or more");
        int np = nets.Length;

        // ---- chains of shared spacing ----
        // member (p, axis): axis 0 = the u lines (sides 0 bottom and 1 top), axis 1 = the v lines (sides 2 and 3)
        int m = np * 2;
        var parent = new int[m];
        var flip = new bool[m];      // the member's table runs the other way from its root's
        for (int i = 0; i < m; i++) parent[i] = i;
        bool[] broken = new bool[m];
        for (int p = 0; p < np; p++)
            for (int side = 0; side < 4; side++)
            {
                if (!SideCorners(side, out int l0, out int l1)) continue;
                int g0 = panels[4 * p + l0], g1 = panels[4 * p + l1];
                for (int q = 0; q < np; q++)
                {
                    if (q == p) continue;
                    for (int sq = 0; sq < 4; sq++)
                    {
                        SideCorners(sq, out int k0, out int k1);
                        int h0 = panels[4 * q + k0], h1 = panels[4 * q + k1];
                        bool same = h0 == g0 && h1 == g1, reversed = h0 == g1 && h1 == g0;
                        if (!same && !reversed) continue;
                        int a = p * 2 + Axis(side), b = q * 2 + Axis(sq);
                        if (!Union(parent, flip, a, b, reversed)) broken[Find(parent, flip, a, out _)] = true;
                    }
                }
            }

        // ---- one table per chain: equal steps of summed 3D length ----
        var cum = new Dictionary<int, double[]>();
        for (int i = 0; i < m; i++)
        {
            int root = Find(parent, flip, i, out bool f);
            if (!cum.TryGetValue(root, out double[] c)) cum[root] = c = new double[Samples + 1];
            double[] len = MemberLength(nets[i / 2], i % 2);   // cumulative 3D length along the member's axis
            double total = len[Samples];
            for (int k = 0; k <= Samples; k++)
            {
                // in the root's direction
                double x = f ? total - len[Samples - k] : len[k];
                c[k] += x;
            }
        }
        var tables = new Dictionary<int, float[]>();
        int uniform = 0;
        foreach (var kv in cum)
        {
            double[] c = kv.Value;
            bool bad = broken[kv.Key] || !(c[Samples] > 1e-12);
            if (bad) uniform++;
            tables[kv.Key] = bad ? UniformTable(n) : InvertTable(c, n);
        }

        // ---- each panel's column and row values ----
        var res = new Result { N = n, UCols = new float[np][], VRows = new float[np][], UniformChains = uniform, Chains = cum.Count };
        for (int p = 0; p < np; p++)
            for (int axis = 0; axis < 2; axis++)
            {
                int root = Find(parent, flip, p * 2 + axis, out bool f);
                float[] t = tables[root];
                var mine = new float[n + 1];
                for (int k = 0; k <= n; k++) mine[k] = f ? 1f - t[n - k] : t[k];
                mine[0] = 0f;
                mine[n] = 1f;
                if (axis == 0) res.UCols[p] = mine; else res.VRows[p] = mine;
            }

        // ---- the mesh: (n + 1)^2 points per panel, two triangles per cell, the same cut in every cell ----
        int g = n + 1;
        res.Verts = new Vector3[np * g * g];
        res.Norms = new Vector3[np * g * g];
        res.Panel = new int[np * g * g];
        res.U = new float[np * g * g];
        res.V = new float[np * g * g];
        res.Tris = new int[np * n * n * 6];
        int tri = 0;
        for (int p = 0; p < np; p++)
        {
            int baseIdx = p * g * g;
            for (int a = 0; a < g; a++)
                for (int b = 0; b < g; b++)
                {
                    int id = baseIdx + a * g + b;
                    float u = res.UCols[p][a], v = res.VRows[p][b];
                    res.Verts[id] = PanelNet.Eval(nets[p], u, v);
                    res.Norms[id] = Top(nets[p], u, v, flipNormals);
                    res.Panel[id] = p;
                    res.U[id] = u;
                    res.V[id] = v;
                }
            for (int a = 0; a < n; a++)
                for (int b = 0; b < n; b++)
                {
                    int i00 = baseIdx + a * g + b, i10 = baseIdx + (a + 1) * g + b;
                    int i01 = baseIdx + a * g + b + 1, i11 = baseIdx + (a + 1) * g + b + 1;
                    AddFacing(res, ref tri, i00, i10, i11);
                    AddFacing(res, ref tri, i00, i11, i01);
                }
        }
        return res;
    }

    // The triangle of panel p under (u, v): a binary search in the column and row values, then the side of the cell's
    // diagonal (from its (0,0) corner to its (1,1) corner).
    public static int Locate(Result r, int p, float u, float v)
    {
        int n = r.N;
        int a = Interval(r.UCols[p], u), b = Interval(r.VRows[p], v);
        float[] uc = r.UCols[p], vr = r.VRows[p];
        float s = (u - uc[a]) / Math.Max(1e-12f, uc[a + 1] - uc[a]);
        float t = (v - vr[b]) / Math.Max(1e-12f, vr[b + 1] - vr[b]);
        return p * 2 * n * n + 2 * (a * n + b) + (t <= s ? 0 : 1);
    }

    // ---- the two checks ----------------------------------------------------------------------------------------

    public sealed class Checks
    {
        public bool InsidePanels;      // check 1
        public bool SameCellCount;     // check 2
        public float WorstAreaError;   // largest |sum of cell areas - 1| over the panels, in (u, v)
        public int PointsOutside;      // points with (u, v) outside [0, 1]
        public int TrianglesAcross;    // triangles that use points of two panels
        public int CellsBackwards;     // cells with no area or turned round (a line out of order)
        public int PanelsWrongCount;   // panels without n x n cells and 2 n^2 triangles
        public int LookupWrong;        // test points that Locate put in a triangle that does not hold them
        public int LookupTests;
        public float WorstSeamGap;     // largest 3D distance between the two copies of a seam point
        public int Flipped;            // triangles facing against their top
        public string Text;
    }

    public static Checks Validate(Result r, Vector3[][,] nets, int[] panels)
    {
        int n = r.N, np = r.UCols.Length, g = n + 1;
        var c = new Checks();

        // check 1: inside the panel
        for (int i = 0; i < r.U.Length; i++)
            if (!(r.U[i] >= 0f && r.U[i] <= 1f && r.V[i] >= 0f && r.V[i] <= 1f)) c.PointsOutside++;
        for (int t = 0; t + 2 < r.Tris.Length; t += 3)
            if (r.Panel[r.Tris[t]] != r.Panel[r.Tris[t + 1]] || r.Panel[r.Tris[t]] != r.Panel[r.Tris[t + 2]]) c.TrianglesAcross++;
        for (int p = 0; p < np; p++)
        {
            double area = 0;
            for (int a = 0; a < n; a++)
                for (int b = 0; b < n; b++)
                {
                    double du = r.UCols[p][a + 1] - r.UCols[p][a], dv = r.VRows[p][b + 1] - r.VRows[p][b];
                    if (!(du > 0) || !(dv > 0)) c.CellsBackwards++;
                    area += du * dv;
                }
            c.WorstAreaError = Math.Max(c.WorstAreaError, (float)Math.Abs(area - 1.0));
        }

        // check 2: the same n x n cells in every panel
        int perPanel = 2 * n * n;
        var count = new int[np];
        for (int t = 0; t + 2 < r.Tris.Length; t += 3) count[r.Panel[r.Tris[t]]]++;
        for (int p = 0; p < np; p++)
            if (count[p] != perPanel || r.UCols[p].Length != g || r.VRows[p].Length != g) c.PanelsWrongCount++;

        // lookup: random points must land in a triangle whose (u, v) holds them
        var rnd = new System.Random(12345);
        for (int p = 0; p < np; p++)
            for (int k = 0; k < 50; k++)
            {
                float u = (float)rnd.NextDouble(), v = (float)rnd.NextDouble();
                int t = Locate(r, p, u, v);
                c.LookupTests++;
                if (!Holds(r, t, u, v)) c.LookupWrong++;
            }

        // seams: the two copies of each side point must sit at the same place
        for (int p = 0; p < np; p++)
            for (int side = 0; side < 4; side++)
            {
                SideCorners(side, out int l0, out int l1);
                int g0 = panels[4 * p + l0], g1 = panels[4 * p + l1];
                for (int q = p + 1; q < np; q++)
                    for (int sq = 0; sq < 4; sq++)
                    {
                        SideCorners(sq, out int k0, out int k1);
                        int h0 = panels[4 * q + k0], h1 = panels[4 * q + k1];
                        bool same = h0 == g0 && h1 == g1, reversed = h0 == g1 && h1 == g0;
                        if (!same && !reversed) continue;
                        for (int j = 0; j <= n; j++)
                        {
                            Vector3 a = r.Verts[SideVertex(p, side, j, n)];
                            Vector3 b = r.Verts[SideVertex(q, sq, reversed ? n - j : j, n)];
                            c.WorstSeamGap = Math.Max(c.WorstSeamGap, PanelNet.Length(a - b));
                        }
                    }
            }

        // triangles facing against their top
        for (int t = 0; t + 2 < r.Tris.Length; t += 3)
        {
            int i0 = r.Tris[t], i1 = r.Tris[t + 1], i2 = r.Tris[t + 2];
            Vector3 f = PanelNet.Cross(r.Verts[i1] - r.Verts[i0], r.Verts[i2] - r.Verts[i0]);
            if (PanelNet.Dot(f, r.Norms[i0] + r.Norms[i1] + r.Norms[i2]) < 0f) c.Flipped++;
        }

        c.InsidePanels = c.PointsOutside == 0 && c.TrianglesAcross == 0 && c.CellsBackwards == 0 && c.WorstAreaError < 1e-4f;
        c.SameCellCount = n >= 2 && c.PanelsWrongCount == 0;
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        sb.Append("Check 1, inside the panels: ").Append(c.InsidePanels ? "PASS" : "FAIL")
          .Append(" (points outside ").Append(c.PointsOutside)
          .Append(", triangles across panels ").Append(c.TrianglesAcross)
          .Append(", cells out of order ").Append(c.CellsBackwards)
          .Append(", largest cell-area error ").Append(c.WorstAreaError.ToString("0.0e0", ci)).Append(")\n");
        sb.Append("Check 2, same cells in every panel: ").Append(c.SameCellCount ? "PASS" : "FAIL")
          .Append(" (").Append(n).Append(" x ").Append(n).Append(" cells, ").Append(perPanel).Append(" triangles per panel, ")
          .Append(c.PanelsWrongCount).Append(" panels different)\n");
        sb.Append("Lookup: ").Append(c.LookupTests - c.LookupWrong).Append(" of ").Append(c.LookupTests).Append(" test points found in the right triangle\n");
        sb.Append("Seams: largest gap ").Append(c.WorstSeamGap.ToString("0.000000", ci))
          .Append("; triangles facing against their top ").Append(c.Flipped)
          .Append("; spacing chains ").Append(r.Chains).Append(", kept uniform ").Append(r.UniformChains);
        c.Text = sb.ToString();
        return c;
    }

    // ---- helpers -----------------------------------------------------------------------------------------------

    // the two local corners of a side, in the direction of its parameter (u for sides 0 and 1, v for sides 2 and 3)
    static bool SideCorners(int side, out int l0, out int l1)
    {
        switch (side)
        {
            case 0: l0 = 0; l1 = 1; return true;   // bottom, v = 0
            case 1: l0 = 2; l1 = 3; return true;   // top, v = 1
            case 2: l0 = 0; l1 = 2; return true;   // left, u = 0
            default: l0 = 1; l1 = 3; return true;  // right, u = 1
        }
    }

    // sides 0 and 1 run along u, so the u lines meet them; sides 2 and 3 run along v
    static int Axis(int side) { return side < 2 ? 0 : 1; }

    static int SideVertex(int p, int side, int j, int n)
    {
        int g = n + 1, baseIdx = p * g * g;
        switch (side)
        {
            case 0: return baseIdx + j * g;              // a = j, b = 0
            case 1: return baseIdx + j * g + n;          // a = j, b = n
            case 2: return baseIdx + j;                  // a = 0, b = j
            default: return baseIdx + n * g + j;         // a = n, b = j
        }
    }

    static int Find(int[] parent, bool[] flip, int i, out bool f)
    {
        f = false;
        int root = i;
        while (parent[root] != root) { f ^= flip[root]; root = parent[root]; }
        return root;
    }

    // joins a and b; reversed says b runs the other way from a. False when the chain already disagrees.
    static bool Union(int[] parent, bool[] flip, int a, int b, bool reversed)
    {
        int ra = Find(parent, flip, a, out bool fa), rb = Find(parent, flip, b, out bool fb);
        if (ra == rb) return (fa ^ fb) == reversed;
        parent[rb] = ra;
        flip[rb] = fa ^ fb ^ reversed;
        return true;
    }

    // cumulative 3D length along one axis of a panel, summed over a few lines across it
    static double[] MemberLength(Vector3[,] net, int axis)
    {
        var c = new double[Samples + 1];
        for (int j = 0; j < Across; j++)
        {
            float w = (float)j / (Across - 1);
            Vector3 prev = axis == 0 ? PanelNet.Eval(net, 0f, w) : PanelNet.Eval(net, w, 0f);
            double run = 0;
            for (int k = 1; k <= Samples; k++)
            {
                float t = (float)k / Samples;
                Vector3 cur = axis == 0 ? PanelNet.Eval(net, t, w) : PanelNet.Eval(net, w, t);
                run += PanelNet.Length(cur - prev);
                prev = cur;
                c[k] += run;
            }
        }
        return c;
    }

    // the parameter values where the cumulative length reaches 0, 1/n, ..., 1 of its total
    static float[] InvertTable(double[] c, int n)
    {
        // a small even share keeps every step above zero where the panel has no length
        double total = c[Samples];
        var d = new double[Samples + 1];
        for (int k = 0; k <= Samples; k++) d[k] = c[k] + 0.02 * total * k / Samples;
        double all = d[Samples];
        var t = new float[n + 1];
        int seg = 0;
        for (int i = 0; i <= n; i++)
        {
            double aim = all * i / n;
            while (seg < Samples - 1 && d[seg + 1] < aim) seg++;
            double span = d[seg + 1] - d[seg];
            double f = span > 0 ? (aim - d[seg]) / span : 0;
            t[i] = (float)((seg + Math.Min(1.0, Math.Max(0.0, f))) / Samples);
        }
        t[0] = 0f;
        t[n] = 1f;
        return t;
    }

    static float[] UniformTable(int n)
    {
        var t = new float[n + 1];
        for (int i = 0; i <= n; i++) t[i] = (float)i / n;
        return t;
    }

    // the interval k with values[k] <= x < values[k + 1] (the last one includes 1)
    static int Interval(float[] values, float x)
    {
        int lo = 0, hi = values.Length - 2;
        while (lo < hi)
        {
            int mid = (lo + hi + 1) / 2;
            if (values[mid] <= x) lo = mid; else hi = mid - 1;
        }
        return lo;
    }

    // true when (u, v) lies in the (u, v) triangle t (with a small tolerance)
    static bool Holds(Result r, int t, float u, float v)
    {
        int i0 = r.Tris[3 * t], i1 = r.Tris[3 * t + 1], i2 = r.Tris[3 * t + 2];
        double x0 = r.U[i0], y0 = r.V[i0], x1 = r.U[i1], y1 = r.V[i1], x2 = r.U[i2], y2 = r.V[i2];
        double det = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
        if (Math.Abs(det) < 1e-18) return false;
        double l1 = ((u - x0) * (y2 - y0) - (x2 - x0) * (v - y0)) / det;
        double l2 = ((x1 - x0) * (v - y0) - (u - x0) * (y1 - y0)) / det;
        const double e = 1e-5;
        return l1 >= -e && l2 >= -e && l1 + l2 <= 1 + e;
    }

    static Vector3 Top(Vector3[,] Q, float u, float v, bool flipNormals)
    {
        const float h = 1e-3f;
        Vector3 du = (PanelNet.Eval(Q, u + h, v) - PanelNet.Eval(Q, u - h, v)) * (1f / (2f * h));
        Vector3 dv = (PanelNet.Eval(Q, u, v + h) - PanelNet.Eval(Q, u, v - h)) * (1f / (2f * h));
        Vector3 nn = PanelNet.Cross(dv, du);
        if (flipNormals) nn = -nn;
        float l = PanelNet.Length(nn);
        return l > 1e-9f ? nn * (1f / l) : new Vector3(0f, 1f, 0f);
    }

    // adds the triangle turned the way its top faces; the cut of the cell stays the same, only the winding changes
    static void AddFacing(Result r, ref int t, int a, int b, int c)
    {
        Vector3 f = PanelNet.Cross(r.Verts[b] - r.Verts[a], r.Verts[c] - r.Verts[a]);
        if (PanelNet.Dot(f, r.Norms[a] + r.Norms[b] + r.Norms[c]) < 0f) { int s = b; b = c; c = s; }
        r.Tris[t++] = a;
        r.Tris[t++] = b;
        r.Tris[t++] = c;
    }
}
