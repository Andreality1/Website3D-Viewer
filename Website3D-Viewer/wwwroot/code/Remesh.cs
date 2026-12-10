using System;
using System.Collections.Generic;
using UnityEngine;

// Makes the triangles of the shape close to one size: isotropic remeshing (Botsch and Kobbelt, 2004) on the shape's
// own panels. Each pass splits the edges longer than 4/3 of the target edge, collapses the edges shorter than 4/5,
// flips edges to even out the number of edges at each point, and moves each point to the middle of its neighbours
// and back onto its panel. A point on a seam belongs to both panels while the mesh changes. At the end each panel
// gets its own copy of its points, so each panel still shades with its own top, as the display grid does.
public static class Remesh
{
    // One entry per copy of a point (a point as one panel sees it). Tris holds three copy numbers per triangle.
    public sealed class Result
    {
        public Vector3[] Verts;
        public Vector3[] Norms;
        public int[] Tris;
        public int[] Panel;
        public float[] U;
        public float[] V;
        public float TargetEdge;
    }

    // nets[p] is the Bezier net of panel p; iterations is the number of passes.
    public static Result Run(Surface_3D_NURBS_22 s, Vector3[][,] nets, int iterations)
    {
        return new RemeshWork(s, nets).Run(iterations);
    }
}

// The working mesh. A point is tied to the inside of a panel (interior), to one of its sides (side, shared with
// another panel or open), or to a corner of the shape (corner, fixed). A face is owned by the panel it lies on.
sealed class RemeshWork
{
    const int G = 8;                        // the start grid of each panel, the same as the display grid
    const int Stride = (G + 1) * (G + 1);   // copies per panel in that grid
    const int KindInterior = 0, KindSide = 1, KindCorner = 2;
    const float LongEdge = 4f / 3f, ShortEdge = 4f / 5f;   // limits, as fractions of the target edge
    static readonly float[] CU = { 0f, 1f, 0f, 1f };
    static readonly float[] CV = { 0f, 0f, 1f, 1f };

    readonly Surface_3D_NURBS_22 s;
    readonly Vector3[][,] nets;
    readonly int np;
    readonly int[] partner;                       // panel * 4 + side -> the other panel * 4 + its side, or -1
    readonly List<Vector3> P = new List<Vector3>();
    readonly List<int> Kind = new List<int>();
    readonly List<int> Pan = new List<int>();     // the panel a point is tied to (the lower one, on a seam)
    readonly List<int> Side = new List<int>();    // the side of that panel (side points)
    readonly List<int> Corner = new List<int>();  // the shape's corner number (corner points)
    readonly List<float> A = new List<float>();   // u of an interior point, or the fraction along its side
    readonly List<float> B = new List<float>();   // v of an interior point
    readonly List<bool> Alive = new List<bool>();
    readonly List<HashSet<int>> VF = new List<HashSet<int>>();   // the live faces at each point
    readonly List<int[]> F = new List<int[]>();
    readonly List<int> Own = new List<int>();     // the panel each face lies on
    readonly List<bool> FAlive = new List<bool>();
    float target;

    public RemeshWork(Surface_3D_NURBS_22 surface, Vector3[][,] panelNets)
    {
        s = surface;
        nets = panelNets;
        np = nets.Length;
        partner = new int[np * 4];
        for (int i = 0; i < partner.Length; i++) partner[i] = -1;
    }

    public Remesh.Result Run(int iterations)
    {
        BuildStart();
        if (target > 1e-9f)
            for (int it = 0; it < iterations; it++)
            {
                SplitLong();
                CollapseShort();
                FlipEdges();
                Smooth();
            }
        return Output();
    }

    // The start mesh: the grid of every panel, with the copies of each shared point joined into one point.
    void BuildStart()
    {
        int total = np * Stride;
        int[] parent = new int[total];
        for (int i = 0; i < total; i++) parent[i] = i;

        // corners: every copy of one corner of the shape is the same point
        int[] firstCorner = new int[s.pos.Length];
        for (int i = 0; i < firstCorner.Length; i++) firstCorner[i] = -1;
        for (int p = 0; p < np; p++)
            for (int li = 0; li < 4; li++)
            {
                int copy = Copy(p, (li & 1) * G, (li >> 1) * G);
                int g = s.panels[4 * p + li];
                if (firstCorner[g] < 0) firstCorner[g] = copy; else Join(parent, copy, firstCorner[g]);
            }

        // sides: a side shared with another panel joins the copies at each fraction along it
        int[] ring = { 0, 1, 3, 2 };
        for (int a = 0; a < np; a++)
            for (int e = 0; e < 4; e++)
            {
                int l0 = ring[e], l1 = ring[(e + 1) % 4];
                int sideA = SideOf(l0, l1);
                for (int b = 0; b < np; b++)
                {
                    if (b == a) continue;
                    int bi = IndexIn(b, s.panels[4 * a + l0]), bj = IndexIn(b, s.panels[4 * a + l1]);
                    if (bi < 0 || bj < 0 || ((bi ^ bj) != 1 && (bi ^ bj) != 2)) continue;
                    int sideB = SideOf(bi, bj);
                    partner[a * 4 + sideA] = b * 4 + sideB;
                    partner[b * 4 + sideB] = a * 4 + sideA;
                    for (int j = 0; j <= G; j++)
                    {
                        float t = (float)j / G;
                        int ca = Copy(a, Idx(CU[l0] + (CU[l1] - CU[l0]) * t), Idx(CV[l0] + (CV[l1] - CV[l0]) * t));
                        int cb = Copy(b, Idx(CU[bi] + (CU[bj] - CU[bi]) * t), Idx(CV[bi] + (CV[bj] - CV[bi]) * t));
                        Join(parent, ca, cb);
                    }
                }
            }

        // one point per group of copies: a corner if any copy is a corner, else a side point if any copy is on a
        // side (tied to the lowest panel's copy), else an interior point
        bool[] isCorner = new bool[total];
        int[] repP = new int[total], repA = new int[total], repB = new int[total];
        for (int i = 0; i < total; i++) repP[i] = int.MaxValue;
        for (int c = 0; c < total; c++)
        {
            int p = c / Stride, rem = c % Stride, a = rem / (G + 1), b = rem % (G + 1);
            int r = Find(parent, c);
            bool corner = (a == 0 || a == G) && (b == 0 || b == G);
            bool side = a == 0 || a == G || b == 0 || b == G;
            if (corner)
            {
                if (!isCorner[r]) { isCorner[r] = true; repP[r] = p; repA[r] = a; repB[r] = b; }
            }
            else if (side)
            {
                if (!isCorner[r] && p < repP[r]) { repP[r] = p; repA[r] = a; repB[r] = b; }
            }
            else { repP[r] = p; repA[r] = a; repB[r] = b; }
        }
        int[] pointOfRoot = new int[total];
        for (int c = 0; c < total; c++)
        {
            if (Find(parent, c) != c) continue;
            int p = repP[c], a = repA[c], b = repB[c];
            if (isCorner[c])
            {
                int li = (a == G ? 1 : 0) | (b == G ? 2 : 0);
                pointOfRoot[c] = AddPoint(Eval(p, CU[li], CV[li]), KindCorner, -1, -1, 0f, 0f, s.panels[4 * p + li]);
            }
            else if (a == 0 || a == G || b == 0 || b == G)
            {
                int side = a == 0 ? 2 : a == G ? 3 : b == 0 ? 0 : 1;
                float t = (side < 2 ? a : b) / (float)G;
                SidePoint(side, t, out float u, out float v);
                pointOfRoot[c] = AddPoint(Eval(p, u, v), KindSide, p, side, t, 0f, -1);
            }
            else
            {
                float u = (float)a / G, v = (float)b / G;
                pointOfRoot[c] = AddPoint(Eval(p, u, v), KindInterior, p, -1, u, v, -1);
            }
        }

        // the faces of each panel's grid, made the way the display grid makes them
        for (int p = 0; p < np; p++)
            for (int a = 0; a < G; a++)
                for (int b = 0; b < G; b++)
                {
                    int i00 = pointOfRoot[Find(parent, Copy(p, a, b))], i10 = pointOfRoot[Find(parent, Copy(p, a + 1, b))];
                    int i01 = pointOfRoot[Find(parent, Copy(p, a, b + 1))], i11 = pointOfRoot[Find(parent, Copy(p, a + 1, b + 1))];
                    Vector3 top = Top(p, (a + 0.5f) / G, (b + 0.5f) / G);
                    AddFacing(i00, i10, i11, p, top);
                    AddFacing(i00, i11, i01, p, top);
                }

        // the target edge: the side of an equilateral triangle with the same area as the start mesh's triangles
        float area = 0f;
        int count = F.Count;
        for (int f = 0; f < F.Count; f++) area += 0.5f * PanelNet.Length(Normal(P[F[f][0]], P[F[f][1]], P[F[f][2]]));
        // the passes settle at about 1.15 times the edge they aim for, so the aim is 0.87 of the equilateral size
        target = count > 0 ? 0.87f * (float)Math.Sqrt(4.0 * area / (Math.Sqrt(3.0) * count)) : 0f;
    }

    // ---- helpers ----------------------------------------------------------------------------------------------

    int Copy(int p, int a, int b) { return p * Stride + a * (G + 1) + b; }

    static int Idx(float x) { return (int)Math.Round(x * G); }

    static int Find(int[] parent, int i)
    {
        while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; }
        return i;
    }

    static void Join(int[] parent, int x, int y)
    {
        x = Find(parent, x);
        y = Find(parent, y);
        if (x != y) parent[Math.Max(x, y)] = Math.Min(x, y);
    }

    // the side (0 bottom v=0, 1 top v=1, 2 left u=0, 3 right u=1) that two corners (local numbers) lie on
    static int SideOf(int l0, int l1)
    {
        if (CV[l0] == CV[l1]) return CV[l0] == 0f ? 0 : 1;
        return CU[l0] == 0f ? 2 : 3;
    }

    int IndexIn(int p, int global)
    {
        for (int li = 0; li < 4; li++) if (s.panels[4 * p + li] == global) return li;
        return -1;
    }

    int LocalCorner(int p, int global)
    {
        int li = IndexIn(p, global);
        return li < 0 ? 0 : li;
    }

    static void SidePoint(int side, float t, out float u, out float v)
    {
        switch (side)
        {
            case 0: u = t; v = 0f; break;
            case 1: u = t; v = 1f; break;
            case 2: u = 0f; v = t; break;
            default: u = 1f; v = t; break;
        }
    }

    Vector3 Eval(int p, float u, float v) { return PanelNet.Eval(nets[p], u, v); }

    static Vector3 Normal(Vector3 a, Vector3 b, Vector3 c) { return PanelNet.Cross(b - a, c - a); }

    static float Clamp01(float x) { return x < 0f ? 0f : (x > 1f ? 1f : x); }

    float Length(int a, int b) { return PanelNet.Length(P[a] - P[b]); }

    // the top of panel p at (u, v), the way ViewerData shows it (turned round when flipNormals is set)
    Vector3 Top(int p, float u, float v)
    {
        const float h = 1e-3f;
        Vector3[,] Q = nets[p];
        Vector3 du = (PanelNet.Eval(Q, u + h, v) - PanelNet.Eval(Q, u - h, v)) * (1f / (2f * h));
        Vector3 dv = (PanelNet.Eval(Q, u, v + h) - PanelNet.Eval(Q, u, v - h)) * (1f / (2f * h));
        Vector3 n = PanelNet.Cross(dv, du);
        if (s.flipNormals) n = -n;
        float l = PanelNet.Length(n);
        return l > 1e-9f ? n * (1f / l) : n;
    }

    int AddPoint(Vector3 pos, int kind, int pan, int side, float a, float b, int corner)
    {
        P.Add(pos);
        Kind.Add(kind);
        Pan.Add(pan);
        Side.Add(side);
        A.Add(a);
        B.Add(b);
        Corner.Add(corner);
        Alive.Add(true);
        VF.Add(new HashSet<int>());
        return P.Count - 1;
    }

    void AddFace(int a, int b, int c, int owner)
    {
        int f = F.Count;
        F.Add(new[] { a, b, c });
        Own.Add(owner);
        FAlive.Add(true);
        VF[a].Add(f);
        VF[b].Add(f);
        VF[c].Add(f);
    }

    // adds the face turned the way the top faces
    void AddFacing(int a, int b, int c, int owner, Vector3 top)
    {
        if (PanelNet.Dot(Normal(P[a], P[b], P[c]), top) < 0f) AddFace(a, c, b, owner);
        else AddFace(a, b, c, owner);
    }

    void KillFace(int f)
    {
        FAlive[f] = false;
        foreach (int x in F[f]) VF[x].Remove(f);
    }

    List<int> FacesOf(int a, int b)
    {
        var list = new List<int>();
        foreach (int f in VF[a])
        {
            int[] t = F[f];
            if (t[0] == b || t[1] == b || t[2] == b) list.Add(f);
        }
        return list;
    }

    HashSet<int> Neighbours(int v)
    {
        var set = new HashSet<int>();
        foreach (int f in VF[v])
            foreach (int x in F[f])
                if (x != v) set.Add(x);
        return set;
    }

    // the vertex that completes face f after its directed edge from -> to, or -1 if the face runs the other way
    int Third(int f, int from, int to)
    {
        int[] t = F[f];
        for (int i = 0; i < 3; i++)
            if (t[i] == from && t[(i + 1) % 3] == to) return t[(i + 2) % 3];
        return -1;
    }

    // true when the edge a-b lies on a side of its panel: one face (an open side) or two faces of two panels (a seam)
    bool OnSeamOrEdge(int a, int b)
    {
        List<int> fs = FacesOf(a, b);
        return fs.Count == 1 || (fs.Count == 2 && Own[fs[0]] != Own[fs[1]]);
    }

    List<int[]> EdgeList()
    {
        var seen = new HashSet<long>();
        var list = new List<int[]>();
        long n = P.Count;
        for (int f = 0; f < F.Count; f++)
        {
            if (!FAlive[f]) continue;
            for (int k = 0; k < 3; k++)
            {
                int a = F[f][k], b = F[f][(k + 1) % 3];
                int lo = Math.Min(a, b), hi = Math.Max(a, b);
                if (seen.Add(lo * n + hi)) list.Add(new[] { lo, hi });
            }
        }
        return list;
    }

    // the number of edges a point should have: six inside a panel or along a seam, four along an open side
    int TargetValence(int v)
    {
        if (Kind[v] == KindInterior) return 6;
        return partner[Pan[v] * 4 + Side[v]] >= 0 ? 6 : 4;
    }

    // where point x is after a collapse that moves the kept point to newPos (the dropped point is now the kept one)
    Vector3 Moved(int x, int keep, int drop, Vector3 newPos)
    {
        return x == keep || x == drop ? newPos : P[x];
    }

    // true when the new triangle (p0, p1, p2) still faces the way the old one did (oldN)
    static bool FacesWell(Vector3 p0, Vector3 p1, Vector3 p2, Vector3 oldN)
    {
        Vector3 n = Normal(p0, p1, p2);
        float ln = PanelNet.Length(n);
        if (ln < 1e-7f) return false;   // a triangle with no area is not allowed
        float lo = ln * PanelNet.Length(oldN);
        return lo < 1e-18f || PanelNet.Dot(n, oldN) > 0.2f * lo;
    }

    // closest point on panel p to x, starting from (u, v): a few Gauss-Newton steps. Returns false when the steps
    // wanted to leave the panel: a point of the interior should not be pushed onto the panel's edge, so the caller
    // then keeps the point where it was.
    bool ProjectPatch(int p, Vector3 x, ref float u, ref float v)
    {
        const float h = 1e-4f;
        bool inside = true;
        for (int it = 0; it < 8; it++)
        {
            Vector3 r = Eval(p, u, v) - x;
            Vector3 du = (Eval(p, u + h, v) - Eval(p, u - h, v)) * (0.5f / h);
            Vector3 dv = (Eval(p, u, v + h) - Eval(p, u, v - h)) * (0.5f / h);
            float a11 = PanelNet.Dot(du, du), a12 = PanelNet.Dot(du, dv), a22 = PanelNet.Dot(dv, dv);
            float b1 = -PanelNet.Dot(du, r), b2 = -PanelNet.Dot(dv, r);
            float det = a11 * a22 - a12 * a12;
            if (Math.Abs(det) < 1e-20f) break;
            float su = (b1 * a22 - a12 * b2) / det, sv = (a11 * b2 - a12 * b1) / det;
            float nu = u + su, nv = v + sv;
            // a small overshoot (rounding at an edge of the panel) still counts as inside
            if (nu < -1e-3f || nu > 1.001f || nv < -1e-3f || nv > 1.001f) inside = false;
            u = Clamp01(nu);
            v = Clamp01(nv);
            if (Math.Abs(su) + Math.Abs(sv) < 1e-7f) break;
        }
        return inside;
    }

    float DistSide(int p, int side, float t, Vector3 x)
    {
        SidePoint(side, t, out float u, out float v);
        return PanelNet.Length(Eval(p, u, v) - x);
    }

    // the fraction along side `side` of panel p that is closest to x
    float ProjectSide(int p, int side, Vector3 x)
    {
        const int N = 12;
        float best = 0f, bestD = float.MaxValue;
        for (int k = 0; k <= N; k++)
        {
            float d = DistSide(p, side, (float)k / N, x);
            if (d < bestD) { bestD = d; best = (float)k / N; }
        }
        float lo = Math.Max(0f, best - 1f / N), hi = Math.Min(1f, best + 1f / N);
        for (int it = 0; it < 20; it++)
        {
            float m1 = lo + (hi - lo) * 0.382f, m2 = lo + (hi - lo) * 0.618f;
            if (DistSide(p, side, m1, x) < DistSide(p, side, m2, x)) hi = m2;
            else lo = m1;
        }
        return 0.5f * (lo + hi);
    }

    // where point w sits in panel p's own (u, v). A seam point that belongs to the other panel is projected onto
    // this panel's side of the seam.
    void UVIn(int w, int p, out float u, out float v)
    {
        if (Kind[w] == KindCorner)
        {
            int li = LocalCorner(p, Corner[w]);
            u = CU[li];
            v = CV[li];
            return;
        }
        if (Pan[w] == p)
        {
            if (Kind[w] == KindInterior) { u = A[w]; v = B[w]; }
            else SidePoint(Side[w], A[w], out u, out v);
            return;
        }
        int link = Kind[w] == KindSide ? partner[Pan[w] * 4 + Side[w]] : -1;
        if (link >= 0 && link / 4 == p)
        {
            int sp = link % 4;
            SidePoint(sp, ProjectSide(p, sp, P[w]), out u, out v);
            return;
        }
        u = 0.5f;
        v = 0.5f;
        ProjectPatch(p, P[w], ref u, ref v);
    }

    // if both points lie on the same side of panel p's square, that side (0..3), else -1; t is their middle along it
    int CommonSide(int p, int a, int b, out float t)
    {
        UVIn(a, p, out float ua, out float va);
        UVIn(b, p, out float ub, out float vb);
        const float e = 1e-5f;
        t = 0f;
        if (Math.Abs(va) < e && Math.Abs(vb) < e) { t = 0.5f * (ua + ub); return 0; }
        if (Math.Abs(va - 1f) < e && Math.Abs(vb - 1f) < e) { t = 0.5f * (ua + ub); return 1; }
        if (Math.Abs(ua) < e && Math.Abs(ub) < e) { t = 0.5f * (va + vb); return 2; }
        if (Math.Abs(ua - 1f) < e && Math.Abs(ub - 1f) < e) { t = 0.5f * (va + vb); return 3; }
        return -1;
    }

    // ---- the passes -------------------------------------------------------------------------------------------

    // splits the edge a-b at its middle point
    void Split(int a, int b)
    {
        List<int> fs = FacesOf(a, b);
        int p = Own[fs[0]];
        Vector3 mid = (P[a] + P[b]) * 0.5f;
        int w;
        // a side point needs an edge along a side: an open edge, or an edge between two panels (a seam)
        bool alongSide = fs.Count == 1 || Own[fs[0]] != Own[fs[1]];
        int side = alongSide ? CommonSide(p, a, b, out _) : -1;
        if (side >= 0)
        {
            // on a side: the new point is tied to the seam's lower panel, as the other seam points are
            int link = partner[p * 4 + side];
            int cp = p, cs = side;
            if (link >= 0 && link / 4 < p) { cp = link / 4; cs = link % 4; }
            float t = ProjectSide(cp, cs, mid);
            SidePoint(cs, t, out float u, out float v);
            w = AddPoint(Eval(cp, u, v), KindSide, cp, cs, t, 0f, -1);
        }
        else
        {
            UVIn(a, p, out float ua, out float va);
            UVIn(b, p, out float ub, out float vb);
            float u = 0.5f * (ua + ub), v = 0.5f * (va + vb);
            if (!ProjectPatch(p, mid, ref u, ref v)) return;
            w = AddPoint(Eval(p, u, v), KindInterior, p, -1, u, v, -1);
        }
        foreach (int f in fs)
        {
            int[] t3 = F[f];
            int owner = Own[f];
            int ia = Array.IndexOf(t3, a);
            int nxt = t3[(ia + 1) % 3], prv = t3[(ia + 2) % 3];
            KillFace(f);
            if (nxt == b)
            {
                AddFace(a, w, prv, owner);
                AddFace(w, b, prv, owner);
            }
            else
            {
                AddFace(b, w, nxt, owner);
                AddFace(w, a, nxt, owner);
            }
        }
    }

    void SplitLong()
    {
        foreach (int[] e in EdgeList())
            if (Alive[e[0]] && Alive[e[1]] && Length(e[0], e[1]) > LongEdge * target && FacesOf(e[0], e[1]).Count > 0)
                Split(e[0], e[1]);
    }

    void CollapseShort()
    {
        foreach (int[] e in EdgeList())
            if (Alive[e[0]] && Alive[e[1]] && Length(e[0], e[1]) < ShortEdge * target)
                TryCollapse(e[0], e[1]);
    }

    void FlipEdges()
    {
        foreach (int[] e in EdgeList()) TryFlip(e[0], e[1]);
    }

    // collapses the edge a-b to one point, if the surface stays a surface and no triangle turns over
    bool TryCollapse(int a, int b)
    {
        if (!Alive[a] || !Alive[b] || (Kind[a] == KindCorner && Kind[b] == KindCorner)) return false;
        List<int> fs = FacesOf(a, b);
        if (fs.Count == 0 || fs.Count > 2) return false;
        int keep, drop;
        if (Kind[a] == KindCorner || (Kind[a] == KindSide && Kind[b] == KindInterior)) { keep = a; drop = b; }
        else if (Kind[b] == KindCorner || (Kind[b] == KindSide && Kind[a] == KindInterior)) { keep = b; drop = a; }
        else if (Kind[a] == KindInterior && Kind[b] == KindInterior) { keep = a; drop = b; }
        else
        {
            // two side points: only along the side, and both tied to the same side
            if (fs.Count == 2 && Own[fs[0]] == Own[fs[1]]) return false;
            if (Pan[a] != Pan[b] || Side[a] != Side[b]) return false;
            keep = a;
            drop = b;
        }

        // link condition: the two points share exactly the points opposite the edge
        HashSet<int> na = Neighbours(a), nb = Neighbours(b);
        int common = 0;
        foreach (int x in na) if (nb.Contains(x)) common++;
        if (common != fs.Count) return false;

        // where the kept point goes
        Vector3 mid = (P[a] + P[b]) * 0.5f;
        Vector3 newPos = P[keep];
        float newA = A[keep], newB = B[keep];
        if (Kind[keep] == KindInterior)
        {
            int owner = Own[fs[0]];
            UVIn(a, owner, out float ua, out float va);
            UVIn(b, owner, out float ub, out float vb);
            float u = 0.5f * (ua + ub), v = 0.5f * (va + vb);
            if (!ProjectPatch(owner, mid, ref u, ref v)) return false;
            newPos = Eval(owner, u, v);
            newA = u;
            newB = v;
        }
        else if (Kind[keep] == KindSide && Kind[drop] == KindSide)
        {
            newA = ProjectSide(Pan[keep], Side[keep], mid);
            SidePoint(Side[keep], newA, out float u, out float v);
            newPos = Eval(Pan[keep], u, v);
        }

        // no triangle around the collapse may turn over
        var around = new HashSet<int>(VF[drop]);
        foreach (int f in VF[keep]) around.Add(f);
        foreach (int f in fs) around.Remove(f);
        foreach (int f in around)
        {
            int[] t3 = F[f];
            Vector3 oldN = Normal(P[t3[0]], P[t3[1]], P[t3[2]]);
            if (!FacesWell(Moved(t3[0], keep, drop, newPos), Moved(t3[1], keep, drop, newPos), Moved(t3[2], keep, drop, newPos), oldN))
                return false;
        }

        // do it: the faces on the edge go, and the dropped point's other faces now use the kept point
        P[keep] = newPos;
        A[keep] = newA;
        B[keep] = newB;
        foreach (int f in fs) KillFace(f);
        foreach (int f in new List<int>(VF[drop]))
        {
            int[] t3 = F[f];
            for (int k = 0; k < 3; k++) if (t3[k] == drop) t3[k] = keep;
            VF[keep].Add(f);
        }
        VF[drop].Clear();
        Alive[drop] = false;
        return true;
    }

    // flips the edge a-b between its two triangles, if that evens out the number of edges at the four points
    bool TryFlip(int a, int b)
    {
        List<int> fs = FacesOf(a, b);
        if (fs.Count != 2 || Own[fs[0]] != Own[fs[1]]) return false;
        int f1 = fs[0], f2 = fs[1];
        int c = Third(f1, a, b);
        if (c < 0)
        {
            f1 = fs[1];
            f2 = fs[0];
            c = Third(f1, a, b);
        }
        int d = Third(f2, b, a);
        if (c < 0 || d < 0 || c == d) return false;
        if (Kind[a] == KindCorner || Kind[b] == KindCorner || Kind[c] == KindCorner || Kind[d] == KindCorner) return false;
        if (Kind[a] == KindSide && Kind[b] == KindSide) return false;
        if (Kind[c] == KindSide && Kind[d] == KindSide) return false;
        HashSet<int> nc = Neighbours(c);
        if (nc.Contains(d)) return false;
        int da = Neighbours(a).Count, db = Neighbours(b).Count, dc = nc.Count, dd = Neighbours(d).Count;
        int ta = TargetValence(a), tb = TargetValence(b), tc = TargetValence(c), td = TargetValence(d);
        int before = Math.Abs(da - ta) + Math.Abs(db - tb) + Math.Abs(dc - tc) + Math.Abs(dd - td);
        int after = Math.Abs(da - 1 - ta) + Math.Abs(db - 1 - tb) + Math.Abs(dc + 1 - tc) + Math.Abs(dd + 1 - td);
        if (after >= before) return false;

        // the new triangles must face the way the old pair did
        Vector3 oldN = Normal(P[a], P[b], P[c]) + Normal(P[b], P[a], P[d]);
        if (!FacesWell(P[c], P[a], P[d], oldN) || !FacesWell(P[d], P[b], P[c], oldN)) return false;
        int owner = Own[f1];
        KillFace(f1);
        KillFace(f2);
        AddFace(c, a, d, owner);
        AddFace(d, b, c, owner);
        return true;
    }

    // moves each point toward the middle of its neighbours (a side point only along its side), then back onto its
    // panel. A move that turns a triangle over is undone.
    void Smooth()
    {
        int n = P.Count;
        var oldP = P.ToArray();
        var oldA = A.ToArray();
        var oldB = B.ToArray();
        var moved = new List<int>();
        for (int v = 0; v < n; v++)
        {
            if (!Alive[v] || Kind[v] == KindCorner) continue;
            var sum = new Vector3(0f, 0f, 0f);
            int count = 0;
            foreach (int x in Neighbours(v))
            {
                if (Kind[v] == KindInterior || (Kind[x] != KindInterior && OnSeamOrEdge(v, x)))
                {
                    sum = sum + P[x];
                    count++;
                }
            }
            if (count == 0 || (Kind[v] == KindSide && count != 2)) continue;
            Vector3 aim = P[v] + (sum * (1f / count) - P[v]) * 0.5f;
            if (Kind[v] == KindInterior)
            {
                float u = A[v], w = B[v];
                if (!ProjectPatch(Pan[v], aim, ref u, ref w)) continue;
                P[v] = Eval(Pan[v], u, w);
                A[v] = u;
                B[v] = w;
            }
            else
            {
                float t = ProjectSide(Pan[v], Side[v], aim);
                SidePoint(Side[v], t, out float u, out float w);
                P[v] = Eval(Pan[v], u, w);
                A[v] = t;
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
                if (!FacesWell(P[t3[0]], P[t3[1]], P[t3[2]], oldN)) { turned = true; break; }
            }
            if (turned)
            {
                P[v] = oldP[v];
                A[v] = oldA[v];
                B[v] = oldB[v];
            }
        }
    }

    // the mesh as the viewer needs it: one copy of each point for each panel that uses it, triangles facing the top
    Remesh.Result Output()
    {
        var verts = new List<Vector3>();
        var norms = new List<Vector3>();
        var panel = new List<int>();
        var us = new List<float>();
        var vs = new List<float>();
        var tris = new List<int>();
        var copyOf = new Dictionary<long, int>();
        for (int f = 0; f < F.Count; f++)
        {
            if (!FAlive[f]) continue;
            int p = Own[f];
            var idx = new int[3];
            for (int k = 0; k < 3; k++)
            {
                int w = F[f][k];
                long key = (long)w * np + p;
                if (!copyOf.TryGetValue(key, out int id))
                {
                    UVIn(w, p, out float u, out float v);
                    id = verts.Count;
                    copyOf[key] = id;
                    verts.Add(Eval(p, u, v));
                    norms.Add(Top(p, u, v));
                    panel.Add(p);
                    us.Add(u);
                    vs.Add(v);
                }
                idx[k] = id;
            }
            Vector3 cross = Normal(verts[idx[0]], verts[idx[1]], verts[idx[2]]);
            Vector3 sum = norms[idx[0]] + norms[idx[1]] + norms[idx[2]];
            if (PanelNet.Dot(cross, sum) < 0f)
            {
                int tmp = idx[1];
                idx[1] = idx[2];
                idx[2] = tmp;
            }
            tris.Add(idx[0]);
            tris.Add(idx[1]);
            tris.Add(idx[2]);
        }
        return new Remesh.Result
        {
            Verts = verts.ToArray(),
            Norms = norms.ToArray(),
            Tris = tris.ToArray(),
            Panel = panel.ToArray(),
            U = us.ToArray(),
            V = vs.ToArray(),
            TargetEdge = target
        };
    }
}
