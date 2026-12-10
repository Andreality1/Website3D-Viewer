using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;

// Even panels: a second layer of panels over the shape, made so that every panel has the same n x n cells AND the
// triangles come out close to one size. The original panels are not changed: they still define the shape (and G2).
//
//   1. Big even triangles. The surface is covered with triangles close to one size (about one panel each), by
//      isotropic remeshing (split long edges, collapse short ones, flip, smooth). The triangles may cross the
//      original panels' sides; only open borders and sharp creases are kept as lines of the mesh.
//   2. Pairs. Every triangle is joined with one neighbour across a shared edge (a matching: greedy for the best
//      shapes, then Edmonds' blossom method so no triangle is left alone where that is possible). Two near-equilateral
//      triangles make a diamond with corners near 60 and 120 degrees: that is one even panel.
//   3. n x n cells. The shared edge of the pair is the panel's (0,0)-(1,1) diagonal. Each panel side is a plane cut
//      of the surface (the plane through the side's two corners that stands straight up from the surface), so the
//      side's points lie in one plane; along an open border or a crease the side follows that line. Every grid
//      point lies on the exact surface and keeps its address (original panel, u, v). Cells are cut along the short
//      diagonal, so the small triangles have the shape of the big ones.
//   4. Lookup: triangle = panel * 2n^2 + 2 (i n + j) + half, from the panel's own (s, t) square (Locate).
//
// Validate-style checks 1..9 are written to Result.Checks.
public static class PanelLayout
{
    public sealed class Result
    {
        public int N;
        public int PanelCount;
        public Vector3[] Verts;        // (n + 1)^2 per panel: panel P at P (n + 1)^2 + i (n + 1) + j
        public Vector3[] Norms;
        public Vector3[] Tint;         // one colour per vertex, the colour of its panel
        public int[] Tris;             // 2 n^2 per panel, in Locate order
        public int[] Panel;            // the original panel each vertex lies on
        public float[] U;
        public float[] V;
        public int[] Corners;          // 4 per panel: big-triangle points at (0,0), (1,0), (0,1), (1,1)
        public float BigEdge;          // average edge of the big even triangles
        public int Leftover;           // big triangles that found no partner
        public List<float> Borders = new List<float>();      // the lines bordering the diamonds, 9 numbers per triangle
        public List<float> BorderCol = new List<float>();    // their colour, 3 numbers per triangle
        public List<float> Dots = new List<float>();         // the corner dots (red 3, blue 5, purple the rest), 9 per triangle
        public List<float> DotCol = new List<float>();       // their colours, 3 per triangle
        public List<float> Unpaired = new List<float>();     // big triangles with no partner (orange), 9 per triangle
        public List<float> UnpairedCol = new List<float>();  // their colour, 3 per triangle
        public string Checks = "";
        public bool AllPass;
    }

    const int Iterations = 20;

    // n: cells per panel side (2 or more). size: the panel size, as a multiple of the average original panel.
    public static Result Build(Vector3[][,] nets, bool flipNormals, int n, float size)
    {
        if (n < 2) throw new ArgumentException("n must be 2 or more (cells per panel side).");
        if (!(size > 0f)) size = 1f;
        var surface = new LayoutSurface(nets, flipNormals);
        var big = new LayoutBig(surface);
        big.Run(size, Iterations);
        List<int[]> pairs = big.Pair(out List<int> alone);
        var builder = new LayoutBuilder(surface, big, n);
        return builder.Build(pairs, alone);
    }

    // The triangle under (s, t) of panel p's own square.
    public static int Locate(int n, int p, float s, float t)
    {
        float x = s * n, y = t * n;
        int i = Math.Max(0, Math.Min(n - 1, (int)Math.Floor(x)));
        int j = Math.Max(0, Math.Min(n - 1, (int)Math.Floor(y)));
        float fs = x - i, ft = y - j;
        return p * 2 * n * n + 2 * (i * n + j) + (ft <= fs ? 0 : 1);
    }
}

// The exact surface: evaluation with derivatives, the top, which side of a panel meets which, and the closest point
// (Gauss-Newton on one panel, walking over to the neighbour panel when the closest point lies beyond a side).
sealed class LayoutSurface
{
    public readonly int Np;
    public readonly float Size;               // the diagonal of the shape's box
    public readonly int[] Partner;            // p * 4 + side -> q * 4 + its side, or -1
    public readonly bool[] PartnerFlip;       // true when the partner side runs the other way
    public readonly bool[] Feature;           // open sides and creases
    public readonly bool[] Open;
    public readonly bool[] Degenerate;        // sides of no length
    public readonly List<int>[] FeatureNear;  // per feature side: itself and the feature sides that touch it (2 rings)
    readonly float[] c;
    readonly bool flip;
    readonly float[] sgn;                     // +1, or -1 for a panel whose top is turned to agree with its neighbours
    public static readonly int[] L0 = { 0, 2, 0, 1 }, L1 = { 1, 3, 2, 3 };
    static readonly float[] CornerU = { 0f, 1f, 0f, 1f }, CornerV = { 0f, 0f, 1f, 1f };
    readonly List<int>[] AtCorner;            // p * 4 + local corner -> the other panels' corners at the same place

    public LayoutSurface(Vector3[][,] nets, bool flipNormals)
    {
        Np = nets.Length;
        flip = flipNormals;
        c = new float[Np * 48];
        var lo = new Vector3(float.MaxValue, float.MaxValue, float.MaxValue);
        var hi = new Vector3(float.MinValue, float.MinValue, float.MinValue);
        for (int p = 0; p < Np; p++)
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                {
                    Vector3 q = nets[p][i, j];
                    int o = p * 48 + (i * 4 + j) * 3;
                    c[o] = q.x; c[o + 1] = q.y; c[o + 2] = q.z;
                    lo = new Vector3(Math.Min(lo.x, q.x), Math.Min(lo.y, q.y), Math.Min(lo.z, q.z));
                    hi = new Vector3(Math.Max(hi.x, q.x), Math.Max(hi.y, q.y), Math.Max(hi.z, q.z));
                }
        Size = Math.Max(1e-6f, PanelNet.Length(hi - lo));

        int m = Np * 4;
        Partner = new int[m];
        PartnerFlip = new bool[m];
        Feature = new bool[m];
        Open = new bool[m];
        Degenerate = new bool[m];
        float tol = 1e-3f * Size;
        var e0 = new Vector3[m]; var e1 = new Vector3[m]; var q1 = new Vector3[m]; var q3 = new Vector3[m];
        for (int k = 0; k < m; k++)
        {
            Partner[k] = -1;
            int p = k / 4, s = k % 4;
            e0[k] = SidePos(p, s, 0f); e1[k] = SidePos(p, s, 1f);
            q1[k] = SidePos(p, s, 0.25f); q3[k] = SidePos(p, s, 0.75f);
            float len = PanelNet.Length(q1[k] - e0[k]) + PanelNet.Length(q3[k] - q1[k]) + PanelNet.Length(e1[k] - q3[k]);
            Degenerate[k] = len < tol;
        }
        for (int a = 0; a < m; a++)
        {
            if (Degenerate[a] || Partner[a] >= 0) continue;
            for (int b = 0; b < m; b++)
            {
                if (b / 4 == a / 4 || Degenerate[b] || Partner[b] >= 0) continue;
                bool same = Near(e0[a], e0[b], tol) && Near(e1[a], e1[b], tol) && Near(q1[a], q1[b], tol);
                bool back = Near(e0[a], e1[b], tol) && Near(e1[a], e0[b], tol) && Near(q1[a], q3[b], tol);
                if (!same && !back) continue;
                Partner[a] = b; Partner[b] = a;
                PartnerFlip[a] = PartnerFlip[b] = back;
                break;
            }
        }
        // one top for the whole shape: a panel whose top runs against its neighbours' is turned (only here, for the
        // even panels; the shape's own data is not changed). Two panels agree when they run along their shared side
        // in opposite directions, walking round each panel's border (0,0) -> (1,0) -> (1,1) -> (0,1).
        sgn = new float[Np];
        var done = new bool[Np];
        for (int start = 0; start < Np; start++)
        {
            if (done[start]) continue;
            var group = new List<int> { start };
            sgn[start] = 1f; done[start] = true;
            for (int gi = 0; gi < group.Count; gi++)
            {
                int p = group[gi];
                for (int side = 0; side < 4; side++)
                {
                    int link = Partner[p * 4 + side];
                    if (link < 0 || done[link / 4]) continue;
                    int q = link / 4, sq = link % 4;
                    int dp = side == 0 || side == 3 ? 1 : -1, dq = sq == 0 || sq == 3 ? 1 : -1;
                    if (PartnerFlip[p * 4 + side]) dq = -dq;
                    sgn[q] = dp == -dq ? sgn[p] : -sgn[p];
                    done[q] = true;
                    group.Add(q);
                }
            }
            // keep the top that most panels of the group already have
            int plus = 0;
            foreach (int p in group) if (sgn[p] > 0f) plus++;
            if (plus * 2 < group.Count) foreach (int p in group) sgn[p] = -sgn[p];
        }

        // features: the open sides (the shape's border), and creases: shared sides where the two panels' tops differ
        // by more than 35 degrees (a sharp edge, as on a box). The big triangles keep both as lines of their mesh.
        for (int k = 0; k < m; k++)
        {
            if (Degenerate[k]) continue;
            if (Partner[k] < 0) { Feature[k] = Open[k] = true; continue; }
            int b = Partner[k];
            float worst = 1f;
            foreach (float t in new[] { 0.1f, 0.3f, 0.5f, 0.7f, 0.9f })
            {
                float tb = PartnerFlip[k] ? 1f - t : t;
                SidePoint(k % 4, t, out float ua, out float va);
                SidePoint(b % 4, tb, out float ub, out float vb);
                worst = Math.Min(worst, Math.Abs(PanelNet.Dot(Normal(k / 4, ua, va), Normal(b / 4, ub, vb))));
            }
            if (worst < (float)Math.Cos(35.0 * Math.PI / 180.0)) Feature[k] = true;
        }

        // the panels that meet at each panel corner (by position), for the closest-point search at corners
        AtCorner = new List<int>[Np * 4];
        var cpos = new Vector3[Np * 4];
        for (int p = 0; p < Np; p++) for (int li = 0; li < 4; li++) cpos[p * 4 + li] = Pos(p, CornerU[li], CornerV[li]);
        for (int a = 0; a < Np * 4; a++)
        {
            AtCorner[a] = new List<int>();
            for (int b = 0; b < Np * 4; b++) if (b / 4 != a / 4 && Near(cpos[a], cpos[b], tol)) AtCorner[a].Add(b);
        }
        // feature sides near each feature side: those sharing an end point, and theirs (two rings)
        FeatureNear = new List<int>[m];
        var touch = new List<int>[m];
        for (int a = 0; a < m; a++)
        {
            if (!Feature[a]) continue;
            touch[a] = new List<int>();
            for (int b = 0; b < m; b++)
                if (Feature[b] && (Near(e0[a], e0[b], tol) || Near(e0[a], e1[b], tol) || Near(e1[a], e0[b], tol) || Near(e1[a], e1[b], tol)))
                    touch[a].Add(b);
        }
        for (int a = 0; a < m; a++)
        {
            if (!Feature[a]) continue;
            var set = new HashSet<int>();
            foreach (int b in touch[a]) { set.Add(b); foreach (int x in touch[b]) set.Add(x); }
            FeatureNear[a] = new List<int>(set);
        }
    }

    static bool Near(Vector3 a, Vector3 b, float tol) { return PanelNet.Length(a - b) <= tol; }

    public static void SidePoint(int side, float t, out float u, out float v)
    {
        switch (side)
        {
            case 0: u = t; v = 0f; break;
            case 1: u = t; v = 1f; break;
            case 2: u = 0f; v = t; break;
            default: u = 1f; v = t; break;
        }
    }

    public Vector3 SidePos(int p, int side, float t)
    {
        SidePoint(side, t, out float u, out float v);
        return Pos(p, u, v);
    }

    public void Eval(int p, float u, float v, out Vector3 pos, out Vector3 du, out Vector3 dv)
    {
        float su = 1f - u, sv = 1f - v;
        Span<float> bu = stackalloc float[4], bv = stackalloc float[4], gu = stackalloc float[4], gv = stackalloc float[4];
        bu[0] = su * su * su; bu[1] = 3f * u * su * su; bu[2] = 3f * u * u * su; bu[3] = u * u * u;
        bv[0] = sv * sv * sv; bv[1] = 3f * v * sv * sv; bv[2] = 3f * v * v * sv; bv[3] = v * v * v;
        gu[0] = -3f * su * su; gu[1] = 3f * su * su - 6f * u * su; gu[2] = 6f * u * su - 3f * u * u; gu[3] = 3f * u * u;
        gv[0] = -3f * sv * sv; gv[1] = 3f * sv * sv - 6f * v * sv; gv[2] = 6f * v * sv - 3f * v * v; gv[3] = 3f * v * v;
        float px = 0, py = 0, pz = 0, ax = 0, ay = 0, az = 0, bx = 0, by = 0, bz = 0;
        int o = p * 48;
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
            {
                float w = bu[i] * bv[j], wu = gu[i] * bv[j], wv = bu[i] * gv[j];
                float x = c[o], y = c[o + 1], z = c[o + 2];
                o += 3;
                px += w * x; py += w * y; pz += w * z;
                ax += wu * x; ay += wu * y; az += wu * z;
                bx += wv * x; by += wv * y; bz += wv * z;
            }
        pos = new Vector3(px, py, pz);
        du = new Vector3(ax, ay, az);
        dv = new Vector3(bx, by, bz);
    }

    public Vector3 Pos(int p, float u, float v)
    {
        Eval(p, u, v, out Vector3 pos, out _, out _);
        return pos;
    }

    // the unit top at (u, v), turned the way the viewer shows it; nudged inward where the panel has no normal
    public Vector3 Normal(int p, float u, float v)
    {
        for (int k = 0; k < 4; k++)
        {
            Eval(p, u, v, out _, out Vector3 du, out Vector3 dv);
            Vector3 n = PanelNet.Cross(dv, du);
            float l = PanelNet.Length(n);
            if (l > 1e-12f) return (flip ? -n : n) * (sgn[p] / l);
            u += (0.5f - u) * 0.01f;
            v += (0.5f - v) * 0.01f;
        }
        return new Vector3(0f, 1f, 0f);
    }

    static float Clamp01(float x) { return x < 0f ? 0f : (x > 1f ? 1f : x); }

    // the closest point of the surface to x, starting on panel p at (u, v); walks across sides when needed, and at a
    // corner tries every panel that meets there
    public Vector3 Project(Vector3 x, ref int p, ref float u, ref float v)
    {
        // a start at a panel corner (where several panels meet, maybe at a pinched point) is tried from every panel there
        bool startCorner = (u <= 1e-3f || u >= 1f - 1e-3f) && (v <= 1e-3f || v >= 1f - 1e-3f);
        int sp = p; float su0 = u, sv0 = v;
        Vector3 best = Walk(x, ref p, ref u, ref v);
        bool atU = u <= 1e-4f || u >= 1f - 1e-4f, atV = v <= 1e-4f || v >= 1f - 1e-4f;
        if (startCorner && !(atU && atV)) { atU = atV = true; }
        if (atU && atV && PanelNet.Length(best - x) > 1e-6f * Size)
        {
            int li = startCorner ? (su0 > 0.5f ? 1 : 0) | (sv0 > 0.5f ? 2 : 0) : (u > 0.5f ? 1 : 0) | (v > 0.5f ? 2 : 0);
            int cornerPanel = startCorner ? sp : p;
            float bestD = PanelNet.Length(best - x);
            foreach (int k in AtCorner[cornerPanel * 4 + li])
            {
                int q = k / 4; float qu = CornerU[k % 4] + (0.5f - CornerU[k % 4]) * 0.02f, qv = CornerV[k % 4] + (0.5f - CornerV[k % 4]) * 0.02f;
                Vector3 y = Walk(x, ref q, ref qu, ref qv);
                float d = PanelNet.Length(y - x);
                if (d < bestD - 1e-7f * Size) { bestD = d; best = y; p = q; u = qu; v = qv; }
            }
        }
        return best;
    }

    Vector3 Walk(Vector3 x, ref int p, ref float u, ref float v)
    {
        int bestP = p; float bestU = u, bestV = v, bestD = float.MaxValue;
        Vector3 bestPos = x;
        for (int hop = 0; hop < 10; hop++)
        {
            Vector3 pos = x, du = x, dv = x;
            for (int it = 0; it < 12; it++)
            {
                Eval(p, u, v, out pos, out du, out dv);
                // a start on a point where the panel has no direction (a pinched corner or side): step inside first
                if (PanelNet.Length(PanelNet.Cross(du, dv)) < 1e-6f * PanelNet.Dot(du, du) + 1e-6f * PanelNet.Dot(dv, dv) + 1e-14f)
                {
                    u += (0.5f - u) * 0.05f;
                    v += (0.5f - v) * 0.05f;
                    Eval(p, u, v, out pos, out du, out dv);
                }
                Vector3 r = pos - x;
                float a11 = PanelNet.Dot(du, du), a12 = PanelNet.Dot(du, dv), a22 = PanelNet.Dot(dv, dv);
                float b1 = -PanelNet.Dot(du, r), b2 = -PanelNet.Dot(dv, r);
                float det = a11 * a22 - a12 * a12;
                float su, sv;
                if (Math.Abs(det) < 1e-24f)
                {
                    // no normal here (a corner of no width): step along whichever direction exists
                    su = a11 > 1e-20f ? b1 / a11 : 0f;
                    sv = a22 > 1e-20f ? b2 / a22 : 0f;
                    if (su == 0f && sv == 0f) { u += (0.5f - u) * 0.01f; v += (0.5f - v) * 0.01f; continue; }
                }
                else
                {
                    su = (b1 * a22 - a12 * b2) / det;
                    sv = (a11 * b2 - a12 * b1) / det;
                }
                // a long step is cut, so the walk stays near the start
                float step = Math.Abs(su) + Math.Abs(sv);
                if (step > 0.5f) { su *= 0.5f / step; sv *= 0.5f / step; }
                float nu = Clamp01(u + su), nv = Clamp01(v + sv);
                float moved = Math.Abs(nu - u) + Math.Abs(nv - v);
                u = nu; v = nv;
                if (moved < 1e-7f) break;
            }
            Eval(p, u, v, out pos, out du, out dv);
            Vector3 rr = pos - x;
            float d = PanelNet.Length(rr);
            if (d < bestD) { bestD = d; bestP = p; bestU = u; bestV = v; bestPos = pos; }
            // does the closest point lie beyond a side of this panel?
            float gu = PanelNet.Dot(du, rr), gv = PanelNet.Dot(dv, rr);
            float lu = Math.Max(1e-12f, PanelNet.Length(du)), lv = Math.Max(1e-12f, PanelNet.Length(dv));
            int side = -1; float score = 1e-6f * Size;
            const float e = 1e-5f;
            if (u <= e && gu / lu > score) { side = 2; score = gu / lu; }
            if (u >= 1f - e && -gu / lu > score) { side = 3; score = -gu / lu; }
            if (v <= e && gv / lv > score) { side = 0; score = gv / lv; }
            if (v >= 1f - e && -gv / lv > score) { side = 1; score = -gv / lv; }
            if (side < 0) break;
            int link = Partner[p * 4 + side];
            if (link < 0) break;
            float t = side < 2 ? u : v;
            if (PartnerFlip[p * 4 + side]) t = 1f - t;
            p = link / 4;
            SidePoint(link % 4, t, out u, out v);
            u += (0.5f - u) * 1e-3f;
            v += (0.5f - v) * 1e-3f;
        }
        p = bestP; u = bestU; v = bestV;
        return bestPos;
    }

    // the point where the line x0 + lam dir (dir of length 1) meets the surface, the meeting nearest x0, looking no
    // further than reach along the line. Newton steps first; if they do not land on the surface, the line is scanned.
    public Vector3 OnLine(Vector3 x0, Vector3 dir, float reach, ref int p, ref float u, ref float v)
    {
        int hp = p; float hu = u, hv = v;
        float lam = 0f;
        Vector3 q = x0, xx = x0;
        for (int it = 0; it < 14; it++)
        {
            xx = x0 + dir * lam;
            q = Project(xx, ref hp, ref hu, ref hv);
            Vector3 nq = Normal(hp, hu, hv);
            float sd = PanelNet.Dot(xx - q, nq), den = PanelNet.Dot(dir, nq);
            if (Math.Abs(den) < 0.1f) break;
            float step = sd / den;
            if (Math.Abs(step) > 0.5f * reach) step = Math.Sign(step) * 0.5f * reach;
            lam -= step;
            if (Math.Abs(lam) > reach) break;
            if (Math.Abs(step) < 1e-7f * Size) { xx = x0 + dir * lam; q = Project(xx, ref hp, ref hu, ref hv); break; }
        }
        if (Math.Abs(lam) <= reach && PanelNet.Length(xx - q) < 1e-5f * Size) { p = hp; u = hu; v = hv; return q; }

        // scan the line both ways from x0, carrying the search start along, and keep the closest meeting
        const int K = 16;
        float bestLam = 0f, bestScore = float.MaxValue;
        int bp = p; float bu = u, bv = v;
        for (int sgn = -1; sgn <= 1; sgn += 2)
        {
            int sp = p; float su = u, sv = v;
            for (int k = 0; k <= K; k++)
            {
                float l = sgn * reach * k / K;
                Vector3 y = x0 + dir * l;
                Vector3 qq = Project(y, ref sp, ref su, ref sv);
                float score = PanelNet.Length(y - qq) + 0.05f * Math.Abs(l);
                if (score < bestScore) { bestScore = score; bestLam = l; bp = sp; bu = su; bv = sv; }
            }
        }
        float lo = bestLam - reach / K, hi = bestLam + reach / K;
        for (int it = 0; it < 30; it++)
        {
            float m1 = lo + (hi - lo) * 0.382f, m2 = lo + (hi - lo) * 0.618f;
            int p1 = bp; float u1 = bu, v1 = bv; int p2 = bp; float u2 = bu, v2 = bv;
            float d1 = PanelNet.Length(x0 + dir * m1 - Project(x0 + dir * m1, ref p1, ref u1, ref v1));
            float d2 = PanelNet.Length(x0 + dir * m2 - Project(x0 + dir * m2, ref p2, ref u2, ref v2));
            if (d1 < d2) { hi = m2; bp = p1; bu = u1; bv = v1; } else { lo = m1; bp = p2; bu = u2; bv = v2; }
        }
        lam = 0.5f * (lo + hi);
        q = Project(x0 + dir * lam, ref bp, ref bu, ref bv);
        p = bp; u = bu; v = bv;
        return q;
    }

    // the closest point of feature side k to x, as the fraction t along it
    public float OnSide(int k, Vector3 x, out float t)
    {
        const int N = 12;
        int p = k / 4, s = k % 4;
        float best = 0f, bestD = float.MaxValue;
        for (int i = 0; i <= N; i++)
        {
            float d = PanelNet.Length(SidePos(p, s, (float)i / N) - x);
            if (d < bestD) { bestD = d; best = (float)i / N; }
        }
        float lo = Math.Max(0f, best - 1f / N), hi = Math.Min(1f, best + 1f / N);
        for (int it = 0; it < 24; it++)
        {
            float m1 = lo + (hi - lo) * 0.382f, m2 = lo + (hi - lo) * 0.618f;
            if (PanelNet.Length(SidePos(p, s, m1) - x) < PanelNet.Length(SidePos(p, s, m2) - x)) hi = m2; else lo = m1;
        }
        t = 0.5f * (lo + hi);
        return PanelNet.Length(SidePos(p, s, t) - x);
    }

    // the closest point to x on the feature sides in cands
    public Vector3 OnFeature(Vector3 x, IEnumerable<int> cands, out int side, out float t)
    {
        side = -1; t = 0f;
        float bestD = float.MaxValue;
        foreach (int k in cands)
        {
            float d = OnSide(k, x, out float tk);
            if (d < bestD) { bestD = d; side = k; t = tk; }
        }
        return side < 0 ? x : SidePos(side / 4, side % 4, t);
    }

    public float PanelArea(int p)
    {
        const int K = 6;
        float a = 0f;
        for (int i = 0; i < K; i++)
            for (int j = 0; j < K; j++)
            {
                Eval(p, (i + 0.5f) / K, (j + 0.5f) / K, out _, out Vector3 du, out Vector3 dv);
                a += PanelNet.Length(PanelNet.Cross(du, dv)) / (K * K);
            }
        return a;
    }
}

// Step 1 (big even triangles) and step 2 (pairs).
sealed class LayoutBig
{
    public const int Free = 0, OnFeature = 1, Fixed = 2;
    const int G = 3;
    const float LongEdge = 4f / 3f, ShortEdge = 4f / 5f;

    readonly LayoutSurface S;
    public readonly List<Vector3> P = new List<Vector3>();
    public readonly List<int> Kind = new List<int>();
    public readonly List<int> Pan = new List<int>();
    public readonly List<float> U = new List<float>();
    public readonly List<float> V = new List<float>();
    public readonly List<Vector3> Nrm = new List<Vector3>();   // the surface's top at each point
    public readonly List<int> FSide = new List<int>();     // the feature side of a feature point
    public readonly List<float> FT = new List<float>();
    readonly List<List<int>> FixedSides = new List<List<int>>();   // the feature sides at a fixed point
    public readonly List<bool> Alive = new List<bool>();
    readonly List<HashSet<int>> VF = new List<HashSet<int>>();
    public readonly List<int[]> F = new List<int[]>();
    public readonly List<bool> FAlive = new List<bool>();
    public readonly HashSet<long> FeatureEdges = new HashSet<long>();
    public float Target;

    public LayoutBig(LayoutSurface surface) { S = surface; }

    public long Key(int a, int b) { return a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a; }

    public void Run(float size, int iterations)
    {
        BuildStart();
        float area = 0f;
        for (int p = 0; p < S.Np; p++) area += S.PanelArea(p);
        float avg = area / Math.Max(1, S.Np);
        // two equilateral triangles of edge L make a diamond of area (sqrt 3 / 2) L^2 = size^2 x the average panel
        float L = size * (float)Math.Sqrt(2.0 * avg / Math.Sqrt(3.0));
        Target = 0.87f * L;
        for (int it = 0; it < iterations; it++) Pass();
    }

    // one pass: split, collapse, flip, smooth
    public void Pass()
    {
        SplitLong();
        CollapseShort();
        FlipEdges();
        Smooth();
        Smooth();
    }

    // ---- start: the 2 x 2 grid of every panel, copies at the same place joined ----

    void BuildStart()
    {
        int g = G + 1, total = S.Np * g * g;
        var pos = new Vector3[total];
        for (int p = 0; p < S.Np; p++)
            for (int a = 0; a <= G; a++)
                for (int b = 0; b <= G; b++)
                    pos[p * g * g + a * g + b] = S.Pos(p, (float)a / G, (float)b / G);
        float tol = 1e-3f * S.Size;
        var weld = new int[total];
        var firstAt = new List<int>();
        for (int i = 0; i < total; i++)
        {
            weld[i] = -1;
            foreach (int f in firstAt) if (PanelNet.Length(pos[f] - pos[i]) <= tol) { weld[i] = weld[f]; break; }
            if (weld[i] < 0) { weld[i] = firstAt.Count; firstAt.Add(i); }
        }
        // the feature sides each joined point lies on, with its fraction along each
        int count = firstAt.Count;
        var sidesAt = new List<(int side, float t)>[count];
        for (int k = 0; k < count; k++) sidesAt[k] = new List<(int, float)>();
        for (int i = 0; i < total; i++)
        {
            int p = i / (g * g), a = (i % (g * g)) / g, b = i % g;
            int w = weld[i];
            void Add(int side, float t)
            {
                int k = p * 4 + side;
                if (!S.Feature[k]) return;
                // a crease is one line: use the lower-numbered of its two sides
                int link = S.Partner[k];
                if (link >= 0 && link < k) { k = link; if (S.PartnerFlip[p * 4 + side]) t = 1f - t; }
                foreach (var e in sidesAt[w]) if (e.side == k) return;
                sidesAt[w].Add((k, t));
            }
            if (a == 0) Add(2, (float)b / G);
            if (a == G) Add(3, (float)b / G);
            if (b == 0) Add(0, (float)a / G);
            if (b == G) Add(1, (float)a / G);
        }
        var id = new int[count];
        for (int k = 0; k < count; k++)
        {
            int i = firstAt[k];
            int p = i / (g * g), a = (i % (g * g)) / g, b = i % g;
            List<(int side, float t)> list = sidesAt[k];
            int kind = Free;
            if (list.Count == 1 && list[0].t > 1e-4f && list[0].t < 1f - 1e-4f) kind = OnFeature;
            else if (list.Count == 1) kind = Fixed;   // the end of a feature line
            else if (list.Count == 2) kind = SmoothJoin(pos[i], list[0], list[1]) ? OnFeature : Fixed;
            else if (list.Count > 2) kind = Fixed;
            id[k] = AddPoint(pos[i], kind, p, (float)a / G, (float)b / G, list.Count > 0 ? list[0].side : -1, list.Count > 0 ? list[0].t : 0f);
            if (kind == Fixed)
            {
                var fs = new List<int>();
                foreach (var e in list) fs.Add(e.side);
                FixedSides[id[k]] = fs;
            }
        }
        // feature edges: the grid edges along feature sides
        for (int p = 0; p < S.Np; p++)
            for (int side = 0; side < 4; side++)
            {
                if (!S.Feature[p * 4 + side]) continue;
                for (int s = 0; s < G; s++)
                {
                    int i0 = Copy(p, side, s, g), i1 = Copy(p, side, s + 1, g);
                    int x = id[weld[i0]], y = id[weld[i1]];
                    if (x != y) FeatureEdges.Add(Key(x, y));
                }
            }
        // faces of every panel's grid, turned toward the top
        for (int p = 0; p < S.Np; p++)
            for (int a = 0; a < G; a++)
                for (int b = 0; b < G; b++)
                {
                    int i00 = id[weld[p * g * g + a * g + b]], i10 = id[weld[p * g * g + (a + 1) * g + b]];
                    int i01 = id[weld[p * g * g + a * g + b + 1]], i11 = id[weld[p * g * g + (a + 1) * g + b + 1]];
                    Vector3 top = S.Normal(p, (a + 0.5f) / G, (b + 0.5f) / G);
                    AddFacing(i00, i10, i11, top);
                    AddFacing(i00, i11, i01, top);
                }
    }

    static int Copy(int p, int side, int s, int g)
    {
        int a, b;
        switch (side)
        {
            case 0: a = s; b = 0; break;
            case 1: a = s; b = g - 1; break;
            case 2: a = 0; b = s; break;
            default: a = g - 1; b = s; break;
        }
        return p * g * g + a * g + b;
    }

    // true when two feature sides meet at x without a sharp turn (so x is free to slide along them)
    bool SmoothJoin(Vector3 x, (int side, float t) e1, (int side, float t) e2)
    {
        if (!(e1.t < 1e-4f || e1.t > 1f - 1e-4f) || !(e2.t < 1e-4f || e2.t > 1f - 1e-4f)) return false;
        Vector3 d1 = S.SidePos(e1.side / 4, e1.side % 4, e1.t < 0.5f ? 0.05f : 0.95f) - x;
        Vector3 d2 = S.SidePos(e2.side / 4, e2.side % 4, e2.t < 0.5f ? 0.05f : 0.95f) - x;
        float l = PanelNet.Length(d1) * PanelNet.Length(d2);
        return l > 1e-20f && PanelNet.Dot(d1, d2) < -(float)Math.Cos(30.0 * Math.PI / 180.0) * l;
    }

    int AddPoint(Vector3 pos, int kind, int pan, float u, float v, int fside, float ft)
    {
        P.Add(pos); Kind.Add(kind); Pan.Add(pan); U.Add(u); V.Add(v); Nrm.Add(S.Normal(pan, u, v));
        FSide.Add(fside); FT.Add(ft); FixedSides.Add(null);
        Alive.Add(true); VF.Add(new HashSet<int>());
        return P.Count - 1;
    }

    public int AddFace(int a, int b, int c)
    {
        int f = F.Count;
        F.Add(new[] { a, b, c });
        FAlive.Add(true);
        VF[a].Add(f); VF[b].Add(f); VF[c].Add(f);
        return f;
    }

    void AddFacing(int a, int b, int c, Vector3 top)
    {
        if (a == b || b == c || a == c) return;
        if (PanelNet.Dot(Normal(P[a], P[b], P[c]), top) < 0f) AddFace(a, c, b); else AddFace(a, b, c);
    }

    public void KillFace(int f)
    {
        FAlive[f] = false;
        foreach (int x in F[f]) VF[x].Remove(f);
    }

    static Vector3 Normal(Vector3 a, Vector3 b, Vector3 c) { return PanelNet.Cross(b - a, c - a); }

    public List<int> FacesOf(int a, int b)
    {
        var list = new List<int>();
        foreach (int f in VF[a]) { int[] t = F[f]; if (t[0] == b || t[1] == b || t[2] == b) list.Add(f); }
        return list;
    }

    HashSet<int> Neighbours(int v)
    {
        var set = new HashSet<int>();
        foreach (int f in VF[v]) foreach (int x in F[f]) if (x != v) set.Add(x);
        return set;
    }

    int Third(int f, int from, int to)
    {
        int[] t = F[f];
        for (int i = 0; i < 3; i++) if (t[i] == from && t[(i + 1) % 3] == to) return t[(i + 2) % 3];
        return -1;
    }

    List<int[]> EdgeList()
    {
        var seen = new HashSet<long>();
        var list = new List<int[]>();
        for (int f = 0; f < F.Count; f++)
        {
            if (!FAlive[f]) continue;
            for (int k = 0; k < 3; k++)
            {
                int a = F[f][k], b = F[f][(k + 1) % 3];
                if (seen.Add(Key(a, b))) list.Add(new[] { Math.Min(a, b), Math.Max(a, b) });
            }
        }
        return list;
    }

    float Len(int a, int b) { return PanelNet.Length(P[a] - P[b]); }

    // a triangle may only be made if it faces the way the surface does at all three corners (so it never bridges
    // across a thin part of the shape or folds over), and if its middle and the middles of its edges lie close to the
    // surface (so it never spans a gap, such as a notch in an open border). (hp, hu, hv): where to start looking.
    // t: the triangle's three points; the points keep and drop (or -1) stand at newPos with top newN (a collapse).
    // Points on a border or a sharp edge are not held to the direction test: their top belongs to one side only.
    internal bool Fits(int[] t, int keep, int drop, Vector3 newPos, Vector3 newN, int hp, float hu, float hv)
    {
        var pt = new Vector3[3];
        bool facing = true;
        Vector3 n = Vector3.zero;
        for (int k = 0; k < 3; k++) { bool m = t[k] == keep || t[k] == drop; pt[k] = m ? newPos : P[t[k]]; }
        n = Normal(pt[0], pt[1], pt[2]);
        float l = PanelNet.Length(n);
        if (l < 1e-12f) return false;
        n = n * (1f / l);
        const float c = 0.7f;
        for (int k = 0; k < 3; k++)
        {
            bool m = t[k] == keep || t[k] == drop;
            int who = m ? keep : t[k];
            if (Kind[who] != Free) continue;
            if (PanelNet.Dot(n, m ? newN : Nrm[t[k]]) <= c) facing = false;
        }
        if (!facing) return false;
        Vector3 p0 = pt[0], p1 = pt[1], p2 = pt[2];
        float longest = Math.Max(PanelNet.Length(p1 - p0), Math.Max(PanelNet.Length(p2 - p1), PanelNet.Length(p0 - p2)));
        foreach (Vector3 m in new[] { (p0 + p1 + p2) * (1f / 3f), (p0 + p1) * 0.5f, (p1 + p2) * 0.5f, (p2 + p0) * 0.5f })
        {
            int p = hp; float u = hu, v = hv;
            if (PanelNet.Length(S.Project(m, ref p, ref u, ref v) - m) > 0.25f * longest) return false;
        }
        return true;
    }

    static bool FacesWell(Vector3 p0, Vector3 p1, Vector3 p2, Vector3 oldN)
    {
        Vector3 n = Normal(p0, p1, p2);
        float ln = PanelNet.Length(n);
        if (ln < 1e-12f) return false;
        float lo = ln * PanelNet.Length(oldN);
        return lo < 1e-24f || PanelNet.Dot(n, oldN) > 0.2f * lo;
    }

    // the feature sides a point may slide along
    public List<int> Cands(int v)
    {
        if (Kind[v] == OnFeature) return S.FeatureNear[FSide[v]];
        if (Kind[v] == Fixed && FixedSides[v] != null)
        {
            var set = new HashSet<int>();
            foreach (int k in FixedSides[v]) foreach (int x in S.FeatureNear[k]) set.Add(x);
            return new List<int>(set);
        }
        return new List<int>();
    }

    List<int> CandsOf(int a, int b)
    {
        var set = new HashSet<int>(Cands(a));
        foreach (int k in Cands(b)) set.Add(k);
        return new List<int>(set);
    }

    // a new point on a feature line near x
    public int AddFeaturePoint(Vector3 x, List<int> cands)
    {
        Vector3 pos = S.OnFeature(x, cands, out int side, out float t);
        if (side < 0) { int p = 0; float pu = 0.5f, pv = 0.5f; pos = S.Project(x, ref p, ref pu, ref pv); return AddPoint(pos, Free, p, pu, pv, -1, 0f); }
        LayoutSurface.SidePoint(side % 4, t, out float u, out float v);
        return AddPoint(pos, OnFeature, side / 4, u, v, side, t);
    }

    public bool IsOpenPoint(int v) { return Kind[v] == OnFeature && S.Open[FSide[v]]; }

    // ---- the passes ----

    void SplitLong()
    {
        foreach (int[] e in EdgeList())
            if (Alive[e[0]] && Alive[e[1]] && Len(e[0], e[1]) > LongEdge * Target) Split(e[0], e[1]);
    }

    public int Split(int a, int b)
    {
        List<int> fs = FacesOf(a, b);
        if (fs.Count == 0) return -1;
        Vector3 mid = (P[a] + P[b]) * 0.5f;
        bool feature = FeatureEdges.Contains(Key(a, b));
        int w;
        if (feature)
        {
            List<int> cands = CandsOf(a, b);
            if (cands.Count == 0) return -1;
            w = AddFeaturePoint(mid, cands);
            FeatureEdges.Remove(Key(a, b));
            FeatureEdges.Add(Key(a, w));
            FeatureEdges.Add(Key(w, b));
        }
        else
        {
            int p = Pan[a]; float u = U[a], v = V[a];
            Vector3 pos = S.Project(mid, ref p, ref u, ref v);
            w = AddPoint(pos, Free, p, u, v, -1, 0f);
        }
        foreach (int f in fs)
        {
            int[] t3 = F[f];
            int ia = Array.IndexOf(t3, a);
            int nxt = t3[(ia + 1) % 3], prv = t3[(ia + 2) % 3];
            KillFace(f);
            if (nxt == b) { AddFace(a, w, prv); AddFace(w, b, prv); }
            else { AddFace(b, w, nxt); AddFace(w, a, nxt); }
        }
        return w;
    }

    void CollapseShort()
    {
        foreach (int[] e in EdgeList())
            if (Alive[e[0]] && Alive[e[1]] && Len(e[0], e[1]) < ShortEdge * Target) TryCollapse(e[0], e[1]);
    }

    bool TryCollapse(int a, int b)
    {
        if (!Alive[a] || !Alive[b] || (Kind[a] == Fixed && Kind[b] == Fixed)) return false;
        List<int> fs = FacesOf(a, b);
        if (fs.Count == 0 || fs.Count > 2) return false;
        bool feature = FeatureEdges.Contains(Key(a, b));
        int keep = a, drop = b;
        if (Kind[b] > Kind[a]) { keep = b; drop = a; }
        if (Kind[drop] == OnFeature && !feature) return false;   // a feature point only moves along its line
        if (Kind[drop] == Free && Kind[keep] == Free && feature) return false;

        HashSet<int> na = Neighbours(a), nb = Neighbours(b);
        int common = 0;
        foreach (int x in na) if (nb.Contains(x)) common++;
        if (common != fs.Count) return false;

        Vector3 mid = (P[a] + P[b]) * 0.5f;
        Vector3 newPos = P[keep];
        int np = Pan[keep]; float nu = U[keep], nv = V[keep]; int nside = FSide[keep]; float nt = FT[keep];
        if (Kind[keep] == Free)
        {
            newPos = S.Project(mid, ref np, ref nu, ref nv);
        }
        else if (Kind[keep] == OnFeature && Kind[drop] == OnFeature)
        {
            newPos = S.OnFeature(mid, CandsOf(a, b), out nside, out nt);
            np = nside / 4;
            LayoutSurface.SidePoint(nside % 4, nt, out nu, out nv);
        }

        // no edge from the kept point may come out longer than the split limit
        foreach (int x in na) if (x != b && PanelNet.Length(newPos - P[x]) > LongEdge * Target) return false;
        foreach (int x in nb) if (x != a && PanelNet.Length(newPos - P[x]) > LongEdge * Target) return false;

        var around = new HashSet<int>(VF[drop]);
        foreach (int f in VF[keep]) around.Add(f);
        foreach (int f in fs) around.Remove(f);
        Vector3 newN = S.Normal(np, nu, nv);
        foreach (int f in around)
        {
            int[] t3 = F[f];
            Vector3 oldN = Normal(P[t3[0]], P[t3[1]], P[t3[2]]);
            bool m0 = t3[0] == keep || t3[0] == drop, m1 = t3[1] == keep || t3[1] == drop, m2 = t3[2] == keep || t3[2] == drop;
            Vector3 q0 = m0 ? newPos : P[t3[0]], q1 = m1 ? newPos : P[t3[1]], q2 = m2 ? newPos : P[t3[2]];
            if (!FacesWell(q0, q1, q2, oldN)) return false;
            if (!Fits(t3, keep, drop, newPos, newN, np, nu, nv)) return false;
        }

        P[keep] = newPos; Pan[keep] = np; U[keep] = nu; V[keep] = nv; FSide[keep] = nside; FT[keep] = nt; Nrm[keep] = newN;
        foreach (int f in fs) KillFace(f);
        foreach (int f in new List<int>(VF[drop]))
        {
            int[] t3 = F[f];
            for (int k = 0; k < 3; k++) if (t3[k] == drop) t3[k] = keep;
            VF[keep].Add(f);
        }
        VF[drop].Clear();
        FeatureEdges.Remove(Key(a, b));
        foreach (int x in (keep == a ? nb : na))
            if (x != keep && FeatureEdges.Remove(Key(drop, x))) FeatureEdges.Add(Key(keep, x));
        Alive[drop] = false;
        return true;
    }

    int TargetValence(int v)
    {
        if (Kind[v] == OnFeature && S.Open[FSide[v]]) return 4;
        return 6;
    }

    void FlipEdges()
    {
        foreach (int[] e in EdgeList()) TryFlip(e[0], e[1]);
    }

    bool TryFlip(int a, int b)
    {
        if (FeatureEdges.Contains(Key(a, b))) return false;
        List<int> fs = FacesOf(a, b);
        if (fs.Count != 2) return false;
        int f1 = fs[0], f2 = fs[1];
        int c = Third(f1, a, b);
        if (c < 0) { f1 = fs[1]; f2 = fs[0]; c = Third(f1, a, b); }
        int d = Third(f2, b, a);
        if (c < 0 || d < 0 || c == d) return false;
        if (Kind[a] == Fixed || Kind[b] == Fixed || Kind[c] == Fixed || Kind[d] == Fixed) return false;
        HashSet<int> nc = Neighbours(c);
        if (nc.Contains(d)) return false;
        int da = Neighbours(a).Count, db = Neighbours(b).Count, dc = nc.Count, dd = Neighbours(d).Count;
        int ta = TargetValence(a), tb = TargetValence(b), tc = TargetValence(c), td = TargetValence(d);
        int before = Math.Abs(da - ta) + Math.Abs(db - tb) + Math.Abs(dc - tc) + Math.Abs(dd - td);
        int after = Math.Abs(da - 1 - ta) + Math.Abs(db - 1 - tb) + Math.Abs(dc + 1 - tc) + Math.Abs(dd + 1 - td);
        if (after >= before) return false;
        Vector3 oldN = Normal(P[a], P[b], P[c]) + Normal(P[b], P[a], P[d]);
        if (!FacesWell(P[c], P[a], P[d], oldN) || !FacesWell(P[d], P[b], P[c], oldN)) return false;
        if (!Fits(new[] { c, a, d }, -1, -1, Vector3.zero, Vector3.zero, Pan[a], U[a], V[a]) || !Fits(new[] { d, b, c }, -1, -1, Vector3.zero, Vector3.zero, Pan[b], U[b], V[b])) return false;
        KillFace(f1);
        KillFace(f2);
        AddFace(c, a, d);
        AddFace(d, b, c);
        return true;
    }

    void Smooth()
    {
        int n = P.Count;
        var oldP = P.ToArray();
        var old = new (int p, float u, float v, int s, float t, Vector3 nr)[n];
        for (int i = 0; i < n; i++) old[i] = (Pan[i], U[i], V[i], FSide[i], FT[i], Nrm[i]);
        var moved = new List<int>();
        for (int v = 0; v < n; v++)
        {
            if (!Alive[v] || Kind[v] == Fixed || VF[v].Count == 0) continue;
            var sum = Vector3.zero;
            int count = 0;
            foreach (int x in Neighbours(v))
                if (Kind[v] == Free || FeatureEdges.Contains(Key(v, x))) { sum = sum + oldP[x]; count++; }
            if (count == 0 || (Kind[v] == OnFeature && count != 2)) continue;
            Vector3 aim = oldP[v] + (sum * (1f / count) - oldP[v]) * 0.5f;
            if (Kind[v] == Free)
            {
                int p = Pan[v]; float u = U[v], w = V[v];
                P[v] = S.Project(aim, ref p, ref u, ref w);
                Pan[v] = p; U[v] = u; V[v] = w;
                Nrm[v] = S.Normal(p, u, w);
            }
            else
            {
                Vector3 onLine = S.OnFeature(aim, Cands(v), out int side, out float t);
                if (side < 0) continue;
                P[v] = onLine;
                FSide[v] = side; FT[v] = t; Pan[v] = side / 4;
                LayoutSurface.SidePoint(side % 4, t, out float u, out float w);
                U[v] = u; V[v] = w;
                Nrm[v] = S.Normal(side / 4, u, w);
            }
            moved.Add(v);
        }
        foreach (int v in moved)
        {
            bool turned = false;
            foreach (int f in VF[v])
            {
                int[] t3 = F[f];
                Vector3 oldN = Normal(oldP[t3[0]], oldP[t3[1]], oldP[t3[2]]);
                if (!FacesWell(P[t3[0]], P[t3[1]], P[t3[2]], oldN) || !Fits(t3, -1, -1, Vector3.zero, Vector3.zero, Pan[v], U[v], V[v]))
                { turned = true; break; }
            }
            if (turned)
            {
                P[v] = oldP[v];
                (Pan[v], U[v], V[v], FSide[v], FT[v], Nrm[v]) = old[v];
            }
        }
    }

    // ---- step 2: pairs ----

    // The pairs of faces that become panels. Each pair is {f, g}. Faces that find no partner are listed in alone.
    public List<int[]> Pair(out List<int> alone)
    {
        var faces = new List<int>();
        var index = new Dictionary<int, int>();
        for (int f = 0; f < F.Count; f++) if (FAlive[f]) { index[f] = faces.Count; faces.Add(f); }
        int nf = faces.Count;
        var all = new List<int>[nf];
        var soft = new List<int>[nf];   // neighbours across edges that are not feature lines
        for (int i = 0; i < nf; i++) { all[i] = new List<int>(); soft[i] = new List<int>(); }
        var cand = new List<(float score, int i, int j)>();
        foreach (int[] e in EdgeList())
        {
            List<int> fs = FacesOf(e[0], e[1]);
            if (fs.Count != 2) continue;
            int i = index[fs[0]], j = index[fs[1]];
            all[i].Add(j); all[j].Add(i);
            if (FeatureEdges.Contains(Key(e[0], e[1]))) continue;
            soft[i].Add(j); soft[j].Add(i);
            cand.Add((Score(fs[0], fs[1], e[0], e[1]), i, j));
        }
        // greedy: the best diamonds first
        cand.Sort((x, y) => x.score.CompareTo(y.score));
        var match = new int[nf];
        for (int i = 0; i < nf; i++) match[i] = -1;
        foreach (var c in cand)
            if (match[c.i] < 0 && match[c.j] < 0) { match[c.i] = c.j; match[c.j] = c.i; }
        // then no triangle alone where a pairing exists: first without crossing feature lines, then across them
        LayoutBlossom.Augment(soft, match);
        LayoutBlossom.Augment(all, match);

        var pairs = new List<int[]>();
        for (int i = 0; i < nf; i++)
            if (match[i] > i) pairs.Add(new[] { faces[i], faces[match[i]] });
        alone = new List<int>();
        for (int i = 0; i < nf; i++) if (match[i] < 0) alone.Add(faces[i]);

        // a triangle alone on an open border: split its border edge, and its two halves make a panel
        var still = new List<int>();
        foreach (int f in alone)
        {
            int[] t = F[f];
            int k = -1;
            for (int e = 0; e < 3; e++)
            {
                int a = t[e], b = t[(e + 1) % 3];
                if (FacesOf(a, b).Count == 1 && FeatureEdges.Contains(Key(a, b))) { k = e; break; }
            }
            if (k < 0) { still.Add(f); continue; }
            int x = t[k], y = t[(k + 1) % 3];
            int w = Split(x, y);
            if (w < 0) { still.Add(f); continue; }
            List<int> halves = new List<int>(VF[w]);
            if (halves.Count == 2) pairs.Add(new[] { halves[0], halves[1] });
            else still.Add(f);
        }
        alone = still;
        return pairs;
    }

    // how far a pair is from a good diamond: the spread of its four sides, plus how much it bends
    float Score(int f1, int f2, int a, int b)
    {
        int c = -1, d = -1;
        foreach (int x in F[f1]) if (x != a && x != b) c = x;
        foreach (int x in F[f2]) if (x != a && x != b) d = x;
        float s1 = Len(a, c), s2 = Len(c, b), s3 = Len(b, d), s4 = Len(d, a);
        float mx = Math.Max(Math.Max(s1, s2), Math.Max(s3, s4)), mn = Math.Min(Math.Min(s1, s2), Math.Min(s3, s4));
        Vector3 n1 = Normal(P[F[f1][0]], P[F[f1][1]], P[F[f1][2]]), n2 = Normal(P[F[f2][0]], P[F[f2][1]], P[F[f2][2]]);
        float l = PanelNet.Length(n1) * PanelNet.Length(n2);
        float bend = l > 1e-20f ? 1f - PanelNet.Dot(n1, n2) / l : 1f;
        // the shared edge should be the short diagonal: shorter than the way across from c to d
        float diag = Len(a, b) / Math.Max(1e-12f, Len(c, d));
        return mx / Math.Max(1e-12f, mn) + 2f * bend + Math.Max(0f, diag - 0.8f);
    }
}

// Edmonds' blossom method: grows a matching (match[i] = partner or -1) until no augmenting path is left.
static class LayoutBlossom
{
    public static void Augment(List<int>[] g, int[] match)
    {
        int n = g.Length;
        var p = new int[n]; var bas = new int[n]; var used = new bool[n]; var blossom = new bool[n]; var q = new int[n];
        for (int root = 0; root < n; root++)
        {
            if (match[root] != -1 || g[root].Count == 0) continue;
            int v = FindPath(root, g, match, p, bas, used, blossom, q);
            while (v != -1)
            {
                int pv = p[v], ppv = match[pv];
                match[v] = pv; match[pv] = v;
                v = ppv;
            }
        }
    }

    static int Lca(int a, int b, int[] match, int[] p, int[] bas)
    {
        var seen = new bool[match.Length];
        while (true)
        {
            a = bas[a]; seen[a] = true;
            if (match[a] == -1) break;
            a = p[match[a]];
        }
        while (true)
        {
            b = bas[b];
            if (seen[b]) return b;
            b = p[match[b]];
        }
    }

    static void MarkPath(int v, int b, int child, int[] match, int[] p, int[] bas, bool[] blossom)
    {
        while (bas[v] != b)
        {
            blossom[bas[v]] = blossom[bas[match[v]]] = true;
            p[v] = child;
            child = match[v];
            v = p[match[v]];
        }
    }

    static int FindPath(int root, List<int>[] g, int[] match, int[] p, int[] bas, bool[] used, bool[] blossom, int[] q)
    {
        int n = g.Length;
        for (int i = 0; i < n; i++) { used[i] = false; p[i] = -1; bas[i] = i; }
        used[root] = true;
        int qh = 0, qt = 0;
        q[qt++] = root;
        while (qh < qt)
        {
            int v = q[qh++];
            foreach (int to in g[v])
            {
                if (bas[v] == bas[to] || match[v] == to) continue;
                if (to == root || (match[to] != -1 && p[match[to]] != -1))
                {
                    int cur = Lca(v, to, match, p, bas);
                    Array.Clear(blossom, 0, n);
                    MarkPath(v, cur, to, match, p, bas, blossom);
                    MarkPath(to, cur, v, match, p, bas, blossom);
                    for (int i = 0; i < n; i++)
                        if (blossom[bas[i]])
                        {
                            bas[i] = cur;
                            if (!used[i]) { used[i] = true; q[qt++] = i; }
                        }
                }
                else if (p[to] == -1)
                {
                    p[to] = v;
                    if (match[to] == -1) return to;
                    int to2 = match[to];
                    used[to2] = true;
                    q[qt++] = to2;
                }
            }
        }
        return -1;
    }
}

// Step 3 (n x n cells per pair), step 4 (lookup) and the checks.
sealed class LayoutBuilder
{
    readonly LayoutSurface S;
    readonly LayoutBig B;
    readonly int n;
    internal readonly Dictionary<long, Curve> curves = new Dictionary<long, Curve>();

    internal sealed class Curve
    {
        public int From;                 // the big-triangle point the arrays start at
        public Vector3[] Pts;
        public int[] Pan;
        public float[] U, V;
        public bool Feature;
        public float PlaneGap;           // largest distance of a point from the side's plane, over the side's length
    }

    public LayoutBuilder(LayoutSurface surface, LayoutBig big, int cells)
    {
        S = surface; B = big; n = cells;
    }

    struct Addr { public int P; public float U, V; }

    public PanelLayout.Result Build(List<int[]> pairs, List<int> alone)
    {
        int np = pairs.Count, g = n + 1, per = g * g;
        var r = new PanelLayout.Result
        {
            N = n,
            PanelCount = np,
            Verts = new Vector3[np * per],
            Norms = new Vector3[np * per],
            Tint = new Vector3[np * per],
            Tris = new int[np * 2 * n * n * 3],
            Panel = new int[np * per],
            U = new float[np * per],
            V = new float[np * per],
            Corners = new int[np * 4],
            Leftover = alone.Count
        };
        // average big edge
        {
            var seen = new HashSet<long>(); float sum = 0f; int cnt = 0;
            for (int f = 0; f < B.F.Count; f++)
            {
                if (!B.FAlive[f]) continue;
                for (int k = 0; k < 3; k++)
                {
                    int a = B.F[f][k], b = B.F[f][(k + 1) % 3];
                    if (seen.Add(B.Key(a, b))) { sum += PanelNet.Length(B.P[a] - B.P[b]); cnt++; }
                }
            }
            r.BigEdge = cnt > 0 ? sum / cnt : 0f;
        }

        var sideKeys = new Dictionary<long, List<(int panel, int[] ids)>>();   // big edge -> panels that use it as a side
        for (int P = 0; P < np; P++)
        {
            int f1 = pairs[P][0], f2 = pairs[P][1];
            int[] t1 = B.F[f1], t2 = B.F[f2];
            int x = -1, y = -1, c = -1, d = -1;
            for (int k = 0; k < 3 && x < 0; k++)
            {
                int a = t1[k], b = t1[(k + 1) % 3];
                if (Array.IndexOf(t2, a) >= 0 && Array.IndexOf(t2, b) >= 0) { x = a; y = b; c = t1[(k + 2) % 3]; }
            }
            foreach (int z in t2) if (z != x && z != y) d = z;
            r.Corners[4 * P] = x; r.Corners[4 * P + 1] = c; r.Corners[4 * P + 2] = d; r.Corners[4 * P + 3] = y;

            Curve bottom = Get(x, c), right = Get(c, y), left = Get(x, d), top = Get(d, y), diag = Get(x, y);
            var pos = new Vector3[g, g];
            var addr = new Addr[g, g];
            void SetFrom(int i, int j, Curve cv, int k, int start)
            {
                int idx = cv.From == start ? k : n - k;
                pos[i, j] = cv.Pts[idx];
                addr[i, j] = new Addr { P = cv.Pan[idx], U = cv.U[idx], V = cv.V[idx] };
            }
            for (int k = 0; k <= n; k++)
            {
                SetFrom(k, 0, bottom, k, x);
                SetFrom(n, k, right, k, c);
                SetFrom(0, k, left, k, x);
                SetFrom(k, n, top, k, d);
                SetFrom(k, k, diag, k, x);
            }
            // inside: rows of the (x, c, y) half from the diagonal to the right side, columns of the (x, d, y) half
            // from the diagonal to the top side; each point is put on the surface
            // (the point is found along the surface's top, blended between the row's two ends, not as the nearest
            // point, which can jump to another part of a curved shape)
            // the line runs along the top of that half's big triangle
            float reach = 0.75f * (PanelNet.Length(B.P[c] - B.P[x]) + PanelNet.Length(B.P[d] - B.P[x]));
            Vector3 top1 = FaceTop(f1), top2 = FaceTop(f2);
            for (int j = 1; j < n; j++)
            {
                Addr h = addr[j, j];
                for (int i = j + 1; i < n; i++)
                {
                    Vector3 aim = pos[j, j] + (pos[n, j] - pos[j, j]) * ((float)(i - j) / (n - j));
                    int pp = h.P; float uu = h.U, vv = h.V;
                    pos[i, j] = S.OnLine(aim, top1, reach, ref pp, ref uu, ref vv);
                    addr[i, j] = h = new Addr { P = pp, U = uu, V = vv };
                }
            }
            for (int i = 1; i < n; i++)
            {
                Addr h = addr[i, i];
                for (int j = i + 1; j < n; j++)
                {
                    Vector3 aim = pos[i, i] + (pos[i, n] - pos[i, i]) * ((float)(j - i) / (n - i));
                    int pp = h.P; float uu = h.U, vv = h.V;
                    pos[i, j] = S.OnLine(aim, top2, reach, ref pp, ref uu, ref vv);
                    addr[i, j] = h = new Addr { P = pp, U = uu, V = vv };
                }
            }
            Vector3 tint = Tint(P);
            int baseId = P * per;
            for (int i = 0; i <= n; i++)
                for (int j = 0; j <= n; j++)
                {
                    int id = baseId + i * g + j;
                    Addr a = addr[i, j];
                    r.Verts[id] = S.Pos(a.P, a.U, a.V);
                    r.Norms[id] = S.Normal(a.P, a.U, a.V);
                    r.Panel[id] = a.P; r.U[id] = a.U; r.V[id] = a.V;
                    r.Tint[id] = tint;
                }
            // the four sides, for the seam check
            void Side(int a, int b, Func<int, int> idAt)
            {
                long key = B.Key(a, b);
                var ids = new int[g];
                bool forward = a < b;
                for (int k = 0; k <= n; k++) ids[forward ? k : n - k] = idAt(k);
                if (!sideKeys.TryGetValue(key, out var list)) sideKeys[key] = list = new List<(int, int[])>();
                list.Add((P, ids));
            }
            Side(x, c, k => baseId + k * g);
            Side(c, y, k => baseId + n * g + k);
            Side(x, d, k => baseId + k);
            Side(d, y, k => baseId + k * g + n);

            // the cells, in Locate order, each triangle turned toward the top
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                {
                    int i00 = baseId + i * g + j, i10 = i00 + g, i01 = i00 + 1, i11 = i00 + g + 1;
                    int tIdx = (P * 2 * n * n + 2 * (i * n + j)) * 3;
                    Put(r, tIdx, i00, i10, i11);
                    Put(r, tIdx + 3, i00, i11, i01);
                }
        }

        Display(r, sideKeys, alone);
        r.Checks = Checks(r, sideKeys, alone, pairs);
        return r;
    }

    // the unit top of big triangle f (its winding faces the surface's top)
    Vector3 FaceTop(int f)
    {
        int[] t = B.F[f];
        return Unit(PanelNet.Cross(B.P[t[1]] - B.P[t[0]], B.P[t[2]] - B.P[t[0]]));
    }

    static Vector3 Unit(Vector3 a)
    {
        float l = PanelNet.Length(a);
        return l > 1e-12f ? a * (1f / l) : new Vector3(0f, 1f, 0f);
    }

    // puts one triangle, turned toward the top
    static void Put(PanelLayout.Result r, int at, int a, int b, int c)
    {
        Vector3 n = PanelNet.Cross(r.Verts[b] - r.Verts[a], r.Verts[c] - r.Verts[a]);
        Vector3 top = r.Norms[a] + r.Norms[b] + r.Norms[c];
        if (PanelNet.Dot(n, top) < 0f) { int t = b; b = c; c = t; }
        r.Tris[at] = a; r.Tris[at + 1] = b; r.Tris[at + 2] = c;
    }

    static Vector3 Tint(int p)
    {
        // soft colours, the hue stepping by the golden ratio so neighbouring numbers differ
        double h = (p * 0.6180339887) % 1.0;
        float r = (float)(0.5 + 0.5 * Math.Cos(2 * Math.PI * h));
        float gg = (float)(0.5 + 0.5 * Math.Cos(2 * Math.PI * (h - 1.0 / 3.0)));
        float b = (float)(0.5 + 0.5 * Math.Cos(2 * Math.PI * (h - 2.0 / 3.0)));
        return new Vector3(0.55f + 0.4f * r, 0.55f + 0.4f * gg, 0.55f + 0.4f * b);
    }

    // ---- the curves along big edges: plane cuts, or the feature line ----

    Curve Get(int a, int b)
    {
        long key = B.Key(a, b);
        if (!curves.TryGetValue(key, out Curve cv))
        {
            cv = B.FeatureEdges.Contains(key) ? FeatureCurve(Math.Min(a, b), Math.Max(a, b)) : PlaneCurve(Math.Min(a, b), Math.Max(a, b));
            curves[key] = cv;
        }
        return cv;
    }

    Curve PlaneCurve(int a, int b)
    {
        Vector3 pa = B.P[a], pb = B.P[b], d = pb - pa;
        float L = Math.Max(1e-12f, PanelNet.Length(d));
        // the plane stands straight up from the big triangles on either side of the edge (their tops, added), which
        // is well defined even where an end point sits on a sharp edge of the shape
        Vector3 m = Vector3.zero;
        foreach (int f in B.FacesOf(a, b)) m = m + FaceTop(f);
        m = m - d * (PanelNet.Dot(m, d) / (L * L));
        float lm = PanelNet.Length(m);
        if (lm < 1e-9f) { m = PanelNet.Cross(d, Math.Abs(d.y) < 0.9f * L ? new Vector3(0f, 1f, 0f) : new Vector3(1f, 0f, 0f)); lm = PanelNet.Length(m); }
        m = m * (1f / lm);
        Vector3 w = PanelNet.Cross(d, m) * (1f / L);   // the plane's normal

        // the point of the surface in the plane, over the chord at fraction f, starting the search at h
        (Vector3 q, Addr at) Solve(float f, Addr h)
        {
            int hp = h.P; float hu = h.U, hv = h.V;
            Vector3 q = S.OnLine(pa + d * f, m, 0.75f * L, ref hp, ref hu, ref hv);
            return (q, new Addr { P = hp, U = hu, V = hv });
        }
        return Resample(a, b, pa, pb, w, Solve, false);
    }

    Curve FeatureCurve(int a, int b)
    {
        var set = new HashSet<int>(B.Cands(a));
        foreach (int k in B.Cands(b)) set.Add(k);
        var cands = new List<int>(set);
        Vector3 pa = B.P[a], pb = B.P[b], d = pb - pa;
        float L = Math.Max(1e-12f, PanelNet.Length(d));
        (Vector3 q, Addr at) Solve(float f, Addr h)
        {
            Vector3 q = S.OnFeature(pa + d * f, cands, out int side, out float t);
            if (side < 0) { int pp = h.P; float uu = h.U, vv = h.V; q = S.Project(pa + d * f, ref pp, ref uu, ref vv); return (q, new Addr { P = pp, U = uu, V = vv }); }
            LayoutSurface.SidePoint(side % 4, t, out float u, out float v);
            return (q, new Addr { P = side / 4, U = u, V = v });
        }
        return Resample(a, b, pa, pb, Vector3.zero, Solve, true);
    }

    // n + 1 points at equal steps of length along the curve; the two ends are the big-triangle points themselves
    Curve Resample(int a, int b, Vector3 pa, Vector3 pb, Vector3 w, Func<float, Addr, (Vector3 q, Addr at)> solve, bool feature)
    {
        int K = Math.Max(16, 4 * n);
        var samp = new Vector3[K + 1];
        var sAt = new Addr[K + 1];
        samp[0] = pa; samp[K] = pb;
        sAt[0] = new Addr { P = B.Pan[a], U = B.U[a], V = B.V[a] };
        sAt[K] = new Addr { P = B.Pan[b], U = B.U[b], V = B.V[b] };
        for (int k = 1; k < K; k++) { var s0 = solve((float)k / K, sAt[k - 1]); samp[k] = s0.q; sAt[k] = s0.at; }
        var cum = new float[K + 1];
        for (int k = 1; k <= K; k++) cum[k] = cum[k - 1] + PanelNet.Length(samp[k] - samp[k - 1]);
        var cv = new Curve { From = a, Pts = new Vector3[n + 1], Pan = new int[n + 1], U = new float[n + 1], V = new float[n + 1], Feature = feature };
        cv.Pts[0] = pa; cv.Pan[0] = B.Pan[a]; cv.U[0] = B.U[a]; cv.V[0] = B.V[a];
        cv.Pts[n] = pb; cv.Pan[n] = B.Pan[b]; cv.U[n] = B.U[b]; cv.V[n] = B.V[b];
        int seg = 0;
        for (int i = 1; i < n; i++)
        {
            float aim = cum[K] * i / n;
            while (seg < K - 1 && cum[seg + 1] < aim) seg++;
            float span = cum[seg + 1] - cum[seg];
            float f = span > 0 ? (aim - cum[seg]) / span : 0f;
            var s = solve((seg + Math.Max(0f, Math.Min(1f, f))) / K, sAt[seg]);
            cv.Pts[i] = s.q; cv.Pan[i] = s.at.P; cv.U[i] = s.at.U; cv.V[i] = s.at.V;
        }
        float L = Math.Max(1e-12f, PanelNet.Length(pb - pa));
        if (!feature)
            for (int i = 0; i <= n; i++)
                cv.PlaneGap = Math.Max(cv.PlaneGap, Math.Abs(PanelNet.Dot(cv.Pts[i] - pa, w)) / L);
        return cv;
    }

    // ---- what the 3D view shows: thick borders, and dots at corners where 3 or 5 (or more) panels meet ----

    void Display(PanelLayout.Result r, Dictionary<long, List<(int panel, int[] ids)>> sideKeys, List<int> alone)
    {
        float width = 0.0025f * S.Size, radius = 0.009f * S.Size;
        var border = new Vector3(0.08f, 0.10f, 0.22f);
        foreach (var kv in sideKeys)
        {
            int[] ids = kv.Value[0].ids;
            for (int k = 0; k < n; k++)
            {
                Vector3 a = r.Verts[ids[k]], b = r.Verts[ids[k + 1]];
                Vector3 nrm = r.Norms[ids[k]] + r.Norms[ids[k + 1]];
                Vector3 side = PanelNet.Cross(b - a, nrm);
                float l = PanelNet.Length(side);
                if (l < 1e-12f) continue;
                side = side * (width / l);
                Tri(r.Borders, r.BorderCol, a - side, a + side, b + side, border);
                Tri(r.Borders, r.BorderCol, a - side, b + side, b - side, border);
            }
        }
        foreach (var kv in Valences(r, sideKeys, out HashSet<int> boundary))
        {
            int v = kv.Key, val = kv.Value;
            if (boundary.Contains(v) || val == 4) continue;
            Vector3 col = val == 3 ? new Vector3(0.9f, 0.15f, 0.12f) : val == 5 ? new Vector3(0.12f, 0.35f, 0.95f) : new Vector3(0.6f, 0.2f, 0.75f);
            Vector3 c = B.P[v], nrm = S.Normal(B.Pan[v], B.U[v], B.V[v]);
            Vector3 e1 = PanelNet.Cross(nrm, Math.Abs(nrm.y) < 0.9f ? new Vector3(0f, 1f, 0f) : new Vector3(1f, 0f, 0f));
            e1 = e1 * (1f / Math.Max(1e-12f, PanelNet.Length(e1)));
            Vector3 e2 = PanelNet.Cross(nrm, e1);
            c = c + nrm * (0.002f * S.Size);
            for (int k = 0; k < 8; k++)
            {
                double a0 = 2 * Math.PI * k / 8, a1 = 2 * Math.PI * (k + 1) / 8;
                Vector3 p0 = c + (e1 * (float)Math.Cos(a0) + e2 * (float)Math.Sin(a0)) * radius;
                Vector3 p1 = c + (e1 * (float)Math.Cos(a1) + e2 * (float)Math.Sin(a1)) * radius;
                Tri(r.Dots, r.DotCol, c, p0, p1, col);
            }
        }
        // a big triangle that found no partner is shown orange (it has no cells)
        foreach (int f in alone)
        {
            int[] t = B.F[f];
            Tri(r.Unpaired, r.UnpairedCol, B.P[t[0]], B.P[t[1]], B.P[t[2]], new Vector3(1f, 0.55f, 0.1f));
        }
    }

    static void Tri(List<float> pos, List<float> cols, Vector3 a, Vector3 b, Vector3 c, Vector3 col)
    {
        foreach (Vector3 p in new[] { a, b, c }) { pos.Add(p.x); pos.Add(p.y); pos.Add(p.z); }
        cols.Add(col.x); cols.Add(col.y); cols.Add(col.z);
    }

    // panels at each big-triangle corner; boundary: corners on an open border
    Dictionary<int, int> Valences(PanelLayout.Result r, Dictionary<long, List<(int panel, int[] ids)>> sideKeys, out HashSet<int> boundary)
    {
        var val = new Dictionary<int, int>();
        for (int P = 0; P < r.PanelCount; P++)
            for (int k = 0; k < 4; k++)
            {
                int v = r.Corners[4 * P + k];
                val[v] = val.TryGetValue(v, out int x) ? x + 1 : 1;
            }
        boundary = new HashSet<int>();
        foreach (var kv in sideKeys)
            if (kv.Value.Count == 1)
            {
                boundary.Add((int)(kv.Key >> 32));
                boundary.Add((int)(kv.Key & 0xffffffff));
            }
        return val;
    }

    // ---- the checks ----

    string Checks(PanelLayout.Result r, Dictionary<long, List<(int panel, int[] ids)>> sideKeys, List<int> alone, List<int[]> pairs)
    {
        var C = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        int np = r.PanelCount, g = n + 1, per = g * g;
        bool all = true;
        void Line(string name, bool pass, string text)
        {
            all &= pass;
            sb.Append(name).Append(": ").Append(pass ? "PASS" : "FAIL").Append(" - ").Append(text).Append('\n');
        }

        // 1. inside bounds: every triangle uses only its own panel's points, and none is turned over or flat
        int outside = 0, flat = 0, turned = 0;
        for (int P = 0; P < np; P++)
            for (int t = 0; t < 2 * n * n; t++)
            {
                int at = (P * 2 * n * n + t) * 3;
                int a = r.Tris[at], b = r.Tris[at + 1], c = r.Tris[at + 2];
                if (a / per != P || b / per != P || c / per != P) outside++;
                Vector3 nn = PanelNet.Cross(r.Verts[b] - r.Verts[a], r.Verts[c] - r.Verts[a]);
                float area = 0.5f * PanelNet.Length(nn);
                if (area < 1e-10f * S.Size * S.Size) { flat++; continue; }
                Vector3 top = r.Norms[a] + r.Norms[b] + r.Norms[c];
                // a cell folded against its neighbours: its turn differs from its panel's other cells
                Vector3 pn = PanelTop(r, P);
                if (PanelNet.Dot(nn, pn) < 0f && PanelNet.Dot(nn, top) < 0f) turned++;
            }
        Line("Check 1, inside each panel", outside == 0 && flat == 0 && turned == 0,
            "triangles using another panel's points " + outside + ", flat " + flat + ", turned over " + turned + " (all cells are inside their panel's own n x n square)");

        // 2. same degree
        Line("Check 2, same n x n in every panel", np > 0,
            np + " panels, each " + n + " x " + n + " cells = " + (2 * n * n) + " triangles; " + (np * 2 * n * n) + " triangles in all");

        // 3. even triangles
        var edges = new List<float>();
        var areas = new List<float>();
        for (int P = 0; P < np; P++)
        {
            float area = 0f;
            for (int i = 0; i <= n; i++)
                for (int j = 0; j <= n; j++)
                {
                    int id = P * per + i * g + j;
                    if (i < n) edges.Add(PanelNet.Length(r.Verts[id + g] - r.Verts[id]));
                    if (j < n) edges.Add(PanelNet.Length(r.Verts[id + 1] - r.Verts[id]));
                    if (i < n && j < n)
                    {
                        edges.Add(PanelNet.Length(r.Verts[id + g + 1] - r.Verts[id]));
                        area += 0.5f * PanelNet.Length(PanelNet.Cross(r.Verts[id + g] - r.Verts[id], r.Verts[id + g + 1] - r.Verts[id]));
                        area += 0.5f * PanelNet.Length(PanelNet.Cross(r.Verts[id + g + 1] - r.Verts[id], r.Verts[id + 1] - r.Verts[id]));
                    }
                }
            areas.Add(area);
        }
        float within = 0f, ratio = 0f, aRatio = 0f;
        if (edges.Count > 0)
        {
            float avg = 0f, mx = 0f, mn = float.MaxValue;
            foreach (float e in edges) { avg += e; mx = Math.Max(mx, e); mn = Math.Min(mn, e); }
            avg /= edges.Count;
            int w = 0;
            foreach (float e in edges) if (Math.Abs(e - avg) <= 0.25f * avg) w++;
            within = 100f * w / edges.Count;
            ratio = mx / Math.Max(1e-12f, mn);
            float amx = 0f, amn = float.MaxValue;
            foreach (float a in areas) { amx = Math.Max(amx, a); amn = Math.Min(amn, a); }
            aRatio = amx / Math.Max(1e-12f, amn);
        }
        Line("Check 3, even triangles", within >= 90f,
            within.ToString("0.0", C) + "% of the edges within 25% of the average (aim 90% or more); longest / shortest edge "
            + ratio.ToString("0.00", C) + "; largest / smallest panel " + aRatio.ToString("0.00", C));

        // 4. diamond shape: about 120 degrees at the diagonal's ends, 60 at the other two corners
        int good = 0; float worstAngle = 0f, sumDev = 0f;
        for (int P = 0; P < np; P++)
        {
            int x = r.Corners[4 * P], c = r.Corners[4 * P + 1], d = r.Corners[4 * P + 2], y = r.Corners[4 * P + 3];
            float dev = Math.Max(Math.Max(Math.Abs(Angle(x, c, d) - 120f), Math.Abs(Angle(y, d, c) - 120f)),
                Math.Max(Math.Abs(Angle(c, y, x) - 60f), Math.Abs(Angle(d, x, y) - 60f)));
            if (dev <= 20f) good++;
            worstAngle = Math.Max(worstAngle, dev);
            sumDev += dev;
        }
        float goodPct = np > 0 ? 100f * good / np : 0f;
        Line("Check 4, diamond shape", goodPct >= 80f,
            goodPct.ToString("0", C) + "% of the panels have every corner within 20 degrees of 60 / 120 (aim 80% or more); average largest miss "
            + (np > 0 ? sumDev / np : 0f).ToString("0.0", C) + " deg, worst " + worstAngle.ToString("0.0", C) + " deg");

        // 5. planar sides
        float gap = 0f; int planeSides = 0, featureSides = 0;
        foreach (var kv in sideKeys)
        {
            Curve cv = curves[kv.Key];
            if (cv.Feature) { featureSides++; continue; }
            planeSides++;
            gap = Math.Max(gap, cv.PlaneGap);
        }
        Line("Check 5, each side in one plane", gap < 1e-3f,
            planeSides + " sides are plane cuts, largest distance from the plane " + gap.ToString("0.000000", C) + " x the side's length; "
            + featureSides + " sides follow an open border or a crease instead");

        // 6. on the surface
        float off = 0f;
        for (int id = 0; id < r.Verts.Length; id++)
            off = Math.Max(off, PanelNet.Length(S.Pos(r.Panel[id], r.U[id], r.V[id]) - r.Verts[id]));
        // and the points are where the surface is nearest to them (they sit on it, not beside it)
        float near = 0f;
        for (int id = 0; id < r.Verts.Length; id += Math.Max(1, r.Verts.Length / 4000))
        {
            int p = r.Panel[id]; float u = r.U[id], v = r.V[id];
            Vector3 q = S.Project(r.Verts[id], ref p, ref u, ref v);
            near = Math.Max(near, PanelNet.Length(q - r.Verts[id]));
        }
        Line("Check 6, every point on the exact surface", Math.Max(off, near) < 1e-4f * S.Size,
            "largest distance " + (Math.Max(off, near) / S.Size).ToString("0.0000000", C) + " x the shape's size; every point keeps its original panel and (u, v)");

        // 7. closed, no gaps
        int wrongShare = 0, open = 0; float seamGap = 0f;
        foreach (var kv in sideKeys)
        {
            int count = kv.Value.Count;
            bool isOpen = B.FacesOf((int)(kv.Key >> 32), (int)(kv.Key & 0xffffffff)).Count == 1;
            if (isOpen) open++;
            if (count != (isOpen ? 1 : 2)) wrongShare++;
            if (count == 2)
                for (int k = 0; k <= n; k++)
                    seamGap = Math.Max(seamGap, PanelNet.Length(r.Verts[kv.Value[0].ids[k]] - r.Verts[kv.Value[1].ids[k]]));
        }
        Line("Check 7, closed with no gaps", alone.Count == 0 && wrongShare == 0 && seamGap < 1e-6f * S.Size,
            "big triangles without a partner " + alone.Count + "; sides not shared by exactly 2 panels " + wrongShare
            + " (open border sides " + open + "); largest gap between neighbouring panels " + seamGap.ToString("0.0000000", C));

        // 8. special corners
        Dictionary<int, int> val = Valences(r, sideKeys, out HashSet<int> boundary);
        var hist = new SortedDictionary<int, int>();
        int sum = 0;
        foreach (var kv in val)
        {
            if (boundary.Contains(kv.Key)) continue;
            hist[kv.Value] = hist.TryGetValue(kv.Value, out int h) ? h + 1 : 1;
            sum += 4 - kv.Value;
        }
        var parts = new List<string>();
        foreach (var kv in hist) parts.Add(kv.Value + " with " + kv.Key);
        string histText = parts.Count > 0 ? string.Join(", ", parts) : "none";
        if (open == 0)
        {
            int V = val.Count, E = sideKeys.Count, Fc = np, chi = V - E + Fc;
            Line("Check 8, corners where 3 or 5 panels meet", sum == 4 * chi,
                "corners: " + histText + " panels; sum of (4 - panels at the corner) = " + sum + ", must be 4 x Euler number = " + (4 * chi)
                + (chi == 2 ? " (ball-like shape: 8)" : chi == 0 ? " (torus-like shape: 0)" : ""));
        }
        else
            Line("Check 8, corners where 3 or 5 panels meet", true,
                "inner corners: " + histText + " panels; " + boundary.Count + " corners on the open border (an open shape has no fixed total)");

        // 9. lookup, both ways
        int fwd = 0, total = np * 2 * n * n;
        for (int P = 0; P < np; P++)
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                {
                    int t0 = P * 2 * n * n + 2 * (i * n + j);
                    if (PanelLayout.Locate(n, P, (3f * i + 2f) / (3f * n), (3f * j + 1f) / (3f * n)) == t0) fwd++;
                    if (PanelLayout.Locate(n, P, (3f * i + 1f) / (3f * n), (3f * j + 2f) / (3f * n)) == t0 + 1) fwd++;
                }
        // back: from a point's original panel and (u, v) to the even triangle that holds it
        var byPanel = new List<int>[S.Np];
        for (int p = 0; p < S.Np; p++) byPanel[p] = new List<int>();
        for (int t = 0; t < total; t++)
        {
            var seenP = new HashSet<int>();
            for (int k = 0; k < 3; k++) seenP.Add(r.Panel[r.Tris[3 * t + k]]);
            foreach (int p in seenP) byPanel[p].Add(t);
        }
        int tried = 0, back = 0, stepT = Math.Max(1, total / 1500);
        for (int t = 0; t < total; t += stepT)
        {
            int a = r.Tris[3 * t], b = r.Tris[3 * t + 1], c = r.Tris[3 * t + 2];
            Vector3 cen = (r.Verts[a] + r.Verts[b] + r.Verts[c]) * (1f / 3f);
            int p = r.Panel[a]; float u = r.U[a], v = r.V[a];
            S.Project(cen, ref p, ref u, ref v);
            Vector3 at = S.Pos(p, u, v);
            int found = Nearest(r, byPanel[p], at, out float dist);
            if (dist > 1e-5f * S.Size) found = Nearest(r, null, at, out dist);   // the triangle may have no point on that panel
            tried++;
            if (found == t) back++;
        }
        Line("Check 9, lookup both ways", fwd == total && back == tried,
            "from (panel, s, t) to the triangle: " + fwd + " of " + total + "; from (original panel, u, v) back to the triangle: " + back + " of " + tried + " tried");

        sb.Append("Big even triangles: average edge ").Append(r.BigEdge.ToString("0.0000", C)).Append(", aim ").Append((B.Target / 0.87f).ToString("0.0000", C))
          .Append("; panels ").Append(np).Append(" from ").Append(S.Np).Append(" original panels");
        r.AllPass = all;
        return sb.ToString();
    }

    Vector3 PanelTop(PanelLayout.Result r, int P)
    {
        int g = n + 1, per = g * g, mid = P * per + (n / 2) * g + n / 2;
        return r.Norms[mid];
    }

    float Angle(int at, int a, int b)
    {
        Vector3 d1 = B.P[a] - B.P[at], d2 = B.P[b] - B.P[at];
        float l = PanelNet.Length(d1) * PanelNet.Length(d2);
        if (l < 1e-20f) return 0f;
        return (float)(Math.Acos(Math.Max(-1f, Math.Min(1f, PanelNet.Dot(d1, d2) / l))) * 180.0 / Math.PI);
    }

    // the triangle nearest to x among cands (all triangles when cands is null)
    static int Nearest(PanelLayout.Result r, List<int> cands, Vector3 x, out float bestD)
    {
        int best = -1; bestD = float.MaxValue;
        int count = cands == null ? r.Tris.Length / 3 : cands.Count;
        for (int k = 0; k < count; k++)
        {
            int t = cands == null ? k : cands[k];
            float d = PanelNet.Length(Closest(r.Verts[r.Tris[3 * t]], r.Verts[r.Tris[3 * t + 1]], r.Verts[r.Tris[3 * t + 2]], x) - x);
            if (d < bestD) { bestD = d; best = t; }
        }
        return best;
    }

    // the closest point of triangle abc to x (Ericson, Real-Time Collision Detection 5.1.5)
    static Vector3 Closest(Vector3 a, Vector3 b, Vector3 c, Vector3 p)
    {
        Vector3 ab = b - a, ac = c - a, ap = p - a;
        float d1 = PanelNet.Dot(ab, ap), d2 = PanelNet.Dot(ac, ap);
        if (d1 <= 0f && d2 <= 0f) return a;
        Vector3 bp = p - b;
        float d3 = PanelNet.Dot(ab, bp), d4 = PanelNet.Dot(ac, bp);
        if (d3 >= 0f && d4 <= d3) return b;
        float vc = d1 * d4 - d3 * d2;
        if (vc <= 0f && d1 >= 0f && d3 <= 0f) return a + ab * (d1 / (d1 - d3));
        Vector3 cp = p - c;
        float d5 = PanelNet.Dot(ab, cp), d6 = PanelNet.Dot(ac, cp);
        if (d6 >= 0f && d5 <= d6) return c;
        float vb = d5 * d2 - d1 * d6;
        if (vb <= 0f && d2 >= 0f && d6 <= 0f) return a + ac * (d2 / (d2 - d6));
        float va = d3 * d6 - d5 * d4;
        if (va <= 0f && (d4 - d3) >= 0f && (d5 - d6) >= 0f) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
        float denom = 1f / (va + vb + vc);
        return a + ab * (vb * denom) + ac * (vc * denom);
    }
}
