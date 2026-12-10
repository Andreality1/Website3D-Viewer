using System;
using System.Collections.Generic;
using UnityEngine;

// Fit for G2, as the website runs it. This file belongs to the website only: the Unity project keeps its own FitForG2
// (Surface_3D_NURBS_22.cs), which is not changed. Fit reads the surface through its public data (positions, panels,
// tangents, offsets) and writes the new offsets to surface.offsets. Nothing else in the surface changes.
//
// The residuals are those of the Unity script: for each shared side, G0 (the edges meet), G1 (the normals continue)
// and G2 (the curvature continues) at the 4 points along the side, plus a pull of 0.5 toward zero offset.
// The solve is different. The residuals are linear in the offsets, so one solve gives the exact answer, and the normal
// equations are sparse: a shared side only involves its two panels. They are factored by a sparse Cholesky, with the
// panels in minimum-degree order, instead of forming the full residual matrix and eliminating it densely.
// If a side or residual definition changes in Surface_3D_NURBS_22.cs, change it here too.
public static class G2Solver
{
    const double G2Pull = 0.5;
    const double WeightG0 = 100.0, WeightG1 = 10.0, WeightG2 = 1.0;

    static readonly int[] GI = { 0, 3, 0, 3 }, GJ = { 0, 0, 3, 3 };   // Bezier grid position of corners c00, c10, c01, c11
    static readonly int[,] InnerIdx = BuildInnerIdx();

    struct JoinSide
    {
        public int a, b, p, q;
        public float alpha;
    }

    // Fits the offsets of every panel of s. before and after are the RMS residuals. Returns the report line.
    public static string Fit(Surface_3D_NURBS_22 s, out float before, out float after)
    {
        before = 0f;
        after = 0f;
        if (s == null || !s.IsValid || s.PanelCount == 0) return "No panels yet.";
        EnsureOffsets(s);
        int P = s.PanelCount;
        List<JoinSide> sides = SharedSides(s);
        if (sides.Count == 0) return "No shared sides, so there is nothing to match.";

        var baseNets = new Vector3[P][,];
        for (int p = 0; p < P; p++) baseNets[p] = PanelNet.Bezier(s.PanelHermite(p));

        // at[p]: where panel p sits in the factor
        int[] order = MinimumDegreeOrder(P, sides);
        int[] at = new int[P];
        for (int t = 0; t < P; t++) at[order[t]] = t;

        var factor = new BlockCholesky(P);
        var rhs = new double[3][];   // per coordinate: 12 numbers per panel, in factor order
        for (int c = 0; c < 3; c++) rhs[c] = new double[12 * P];

        var eA = new int[4, 2]; var a1I = new int[4, 2]; var a2I = new int[4, 2];
        var eB = new int[4, 2]; var b1I = new int[4, 2]; var b2I = new int[4, 2];
        var J = new double[12 * 24];       // this side's 12 rows by its 24 unknowns: 12 of panel a, then 12 of panel b
        var constant = new double[3][];    // this side's residual without offsets, per coordinate
        for (int c = 0; c < 3; c++) constant[c] = new double[12];

        foreach (JoinSide side in sides)
        {
            SideIdx(CornersOf(s, side.a), side.p, side.q, eA, a1I, a2I);
            SideIdx(CornersOf(s, side.b), side.p, side.q, eB, b1I, b2I);
            Vector3[,] na = baseNets[side.a], nb = baseNets[side.b];
            double[] zero = SideResidual(na, nb, eA, a1I, a2I, eB, b1I, b2I, side.alpha);

            // The residual is linear, so a unit step in each unknown gives its column. Each net point is put back
            // exactly after its step.
            for (int t = 0; t < 24; t++)
            {
                Vector3[,] net = t < 12 ? na : nb;
                int k = t < 12 ? t : t - 12;
                int i = InnerIdx[k, 0], j = InnerIdx[k, 1];
                Vector3 keep = net[i, j];
                net[i, j] = keep + new Vector3(1f, 0f, 0f);
                double[] step = SideResidual(na, nb, eA, a1I, a2I, eB, b1I, b2I, side.alpha);
                net[i, j] = keep;
                for (int row = 0; row < 12; row++)
                    J[row * 24 + t] = step[SideRow(row, 0)] - zero[SideRow(row, 0)];
            }
            for (int c = 0; c < 3; c++)
                for (int row = 0; row < 12; row++)
                    constant[c][row] = zero[SideRow(row, c)];

            // this side's part of the normal equations, J^T J, in the blocks of panel a, of panel b and between them
            var aa = new double[144];
            var bb = new double[144];
            var ab = new double[144];
            for (int u = 0; u < 12; u++)
                for (int v = 0; v < 12; v++)
                {
                    double saa = 0.0, sbb = 0.0, sab = 0.0;
                    for (int row = 0; row < 12; row++)
                    {
                        saa += J[row * 24 + u] * J[row * 24 + v];
                        sbb += J[row * 24 + 12 + u] * J[row * 24 + 12 + v];
                        sab += J[row * 24 + u] * J[row * 24 + 12 + v];
                    }
                    aa[u * 12 + v] = saa;
                    bb[u * 12 + v] = sbb;
                    ab[u * 12 + v] = sab;
                }
            int pa = at[side.a], pb = at[side.b];
            factor.Add(pa, pa, aa);
            factor.Add(pb, pb, bb);
            factor.Add(pa, pb, ab);

            // and its part of the right-hand sides, -J^T c, for each coordinate
            for (int c = 0; c < 3; c++)
                for (int u = 0; u < 12; u++)
                {
                    double sa = 0.0, sb = 0.0;
                    for (int row = 0; row < 12; row++)
                    {
                        sa += J[row * 24 + u] * constant[c][row];
                        sb += J[row * 24 + 12 + u] * constant[c][row];
                    }
                    rhs[c][12 * pa + u] -= sa;
                    rhs[c][12 * pb + u] -= sb;
                }
        }

        // the pull toward zero offset: 0.5 on every unknown
        for (int p = 0; p < P; p++) factor.AddDiagonal(at[p], G2Pull * G2Pull);
        factor.Factor();
        for (int c = 0; c < 3; c++) factor.Solve(rhs[c]);

        // the residual before (the offsets as they are), then after the solve
        double[] xNow = new double[36 * P];
        for (int i = 0; i < 12 * P; i++)
        {
            xNow[3 * i] = s.offsets[i].x;
            xNow[3 * i + 1] = s.offsets[i].y;
            xNow[3 * i + 2] = s.offsets[i].z;
        }
        before = (float)RmsOf(Residual(s, xNow, baseNets, sides));

        double[] xs = new double[36 * P];
        for (int p = 0; p < P; p++)
            for (int k = 0; k < 12; k++)
            {
                int i = 12 * p + k, q = 12 * at[p] + k;
                for (int c = 0; c < 3; c++) xs[3 * i + c] = rhs[c][q];
                s.offsets[i] = new Vector3((float)rhs[0][q], (float)rhs[1][q], (float)rhs[2][q]);
            }
        after = (float)RmsOf(Residual(s, xs, baseNets, sides));

        return "Website solver (G2Solver.cs): G2 fit over " + sides.Count + " shared side(s), all inner points together: residual "
            + before.ToString("0.0000") + " before, " + after.ToString("0.0000") + " after.";
    }

    static int[,] BuildInnerIdx()
    {
        var t = new int[12, 2];
        int k = 0;
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
            {
                if ((i == 0 || i == 3) && (j == 0 || j == 3)) continue;
                t[k, 0] = i;
                t[k, 1] = j;
                k++;
            }
        return t;
    }

    // one offset per inner point of every panel (new panels start at zero), as the surface's own EnsureOffsets does
    static void EnsureOffsets(Surface_3D_NURBS_22 s)
    {
        int n = 12 * s.PanelCount;
        if (s.offsets != null && s.offsets.Length == n) return;
        var o = new Vector3[n];
        if (s.offsets != null) Array.Copy(s.offsets, o, Math.Min(s.offsets.Length, n));
        s.offsets = o;
    }

    static int[] CornersOf(Surface_3D_NURBS_22 s, int p)
    {
        return new[] { s.panels[4 * p], s.panels[4 * p + 1], s.panels[4 * p + 2], s.panels[4 * p + 3] };
    }

    // the distance between the middle of side (p, q) and the middle of the opposite side of panel a
    static float AcrossSize(Surface_3D_NURBS_22 s, int a, int p, int q)
    {
        int[] c = CornersOf(s, a);
        int r = -1, t = -1;
        foreach (int x in c)
            if (x != p && x != q) { if (r < 0) r = x; else t = x; }
        if (r < 0 || t < 0) return 0f;
        Vector3 m1 = (s.pos[p] + s.pos[q]) * 0.5f, m2 = (s.pos[r] + s.pos[t]) * 0.5f;
        return PanelNet.Length(m1 - m2);
    }

    // Every pair of panels that share a side, with the side's two corners and the size ratio
    static List<JoinSide> SharedSides(Surface_3D_NURBS_22 s)
    {
        var list = new List<JoinSide>();
        int P = s.PanelCount;
        for (int a = 0; a < P; a++)
            for (int b = a + 1; b < P; b++)
            {
                int[] ca = CornersOf(s, a), cb = CornersOf(s, b);
                int[] ring = { ca[0], ca[1], ca[3], ca[2] };
                for (int e = 0; e < 4; e++)
                {
                    int p = ring[e], q = ring[(e + 1) % 4];
                    int bi = Array.IndexOf(cb, p), bj = Array.IndexOf(cb, q);
                    if (bi < 0 || bj < 0) continue;
                    if ((bi ^ bj) != 1 && (bi ^ bj) != 2) continue;   // a diagonal, not a side
                    float aa = AcrossSize(s, a, p, q), bb = AcrossSize(s, b, p, q);
                    float alpha = aa > 1e-6f ? bb / aa : 1f;
                    list.Add(new JoinSide { a = a, b = b, p = p, q = q, alpha = Math.Max(alpha, 0.01f) });
                }
            }
        return list;
    }

    // Bezier grid indices along a side from corner p to corner q of a panel with corners c:
    // e = the 4 edge points, in1 and in2 = the two rows in from the edge.
    static void SideIdx(int[] c, int p, int q, int[,] e, int[,] in1, int[,] in2)
    {
        int sp = Array.IndexOf(c, p), sq = Array.IndexOf(c, q);
        if (GI[sp] == GI[sq])
        {
            int fi = GI[sp], i1 = fi == 0 ? 1 : 2, i2 = fi == 0 ? 2 : 1;
            int step = (GJ[sq] - GJ[sp]) / 3;
            for (int k = 0; k < 4; k++)
            {
                int j = GJ[sp] + step * k;
                e[k, 0] = fi; e[k, 1] = j;
                in1[k, 0] = i1; in1[k, 1] = j;
                in2[k, 0] = i2; in2[k, 1] = j;
            }
        }
        else
        {
            int fj = GJ[sp], j1 = fj == 0 ? 1 : 2, j2 = fj == 0 ? 2 : 1;
            int step = (GI[sq] - GI[sp]) / 3;
            for (int k = 0; k < 4; k++)
            {
                int i = GI[sp] + step * k;
                e[k, 0] = i; e[k, 1] = fj;
                in1[k, 0] = i; in1[k, 1] = j1;
                in2[k, 0] = i; in2[k, 1] = j2;
            }
        }
    }

    // Where residual row `row` (one of the 12 rows of a side: 4 points along it, times G0, G1, G2) sits in
    // SideResidual, for a coordinate (0 = x, 1 = y, 2 = z).
    static int SideRow(int row, int coordinate)
    {
        return 9 * (row / 3) + 3 * (row % 3) + coordinate;
    }

    static void PutResidual(double[] r, int at, Vector3 v, double w)
    {
        r[at] = w * v.x;
        r[at + 1] = w * v.y;
        r[at + 2] = w * v.z;
    }

    // The residuals of one shared side, as 36 numbers: for each of its 4 points along the side, G0, G1 and G2 (3 numbers
    // each, see SideRow). na and nb are the nets of its two panels; the index arrays come from SideIdx.
    static double[] SideResidual(Vector3[,] na, Vector3[,] nb, int[,] eA, int[,] a1I, int[,] a2I, int[,] eB, int[,] b1I, int[,] b2I, float alpha)
    {
        var r = new double[36];
        float be = alpha * alpha;
        for (int k = 0; k < 4; k++)
        {
            Vector3 E = na[eA[k, 0], eA[k, 1]];
            Vector3 Eb = nb[eB[k, 0], eB[k, 1]];
            Vector3 a1 = na[a1I[k, 0], a1I[k, 1]], a2 = na[a2I[k, 0], a2I[k, 1]];
            Vector3 b1 = nb[b1I[k, 0], b1I[k, 1]], b2 = nb[b2I[k, 0], b2I[k, 1]];
            PutResidual(r, 9 * k, E - Eb, WeightG0);
            PutResidual(r, 9 * k + 3, (b1 - E) + (a1 - E) * alpha, WeightG1);
            PutResidual(r, 9 * k + 6, (b2 - b1 * 2f + E) - (E - a1 * 2f + a2) * be, WeightG2);
        }
        return r;
    }

    // Every G0, G1 and G2 residual and the pull toward zero offset, for the offsets x (3 numbers per offset). Used for
    // the before and after numbers of the report.
    static double[] Residual(Surface_3D_NURBS_22 s, double[] x, Vector3[][,] baseNets, List<JoinSide> sides)
    {
        int P = baseNets.Length;
        var nets = new Vector3[P][,];
        for (int p = 0; p < P; p++)
        {
            nets[p] = (Vector3[,])baseNets[p].Clone();
            for (int k = 0; k < 12; k++)
            {
                int b = 3 * (12 * p + k);
                nets[p][InnerIdx[k, 0], InnerIdx[k, 1]] += new Vector3((float)x[b], (float)x[b + 1], (float)x[b + 2]);
            }
        }

        var r = new List<double>();
        var eA = new int[4, 2]; var a1I = new int[4, 2]; var a2I = new int[4, 2];
        var eB = new int[4, 2]; var b1I = new int[4, 2]; var b2I = new int[4, 2];
        foreach (JoinSide side in sides)
        {
            SideIdx(CornersOf(s, side.a), side.p, side.q, eA, a1I, a2I);
            SideIdx(CornersOf(s, side.b), side.p, side.q, eB, b1I, b2I);
            r.AddRange(SideResidual(nets[side.a], nets[side.b], eA, a1I, a2I, eB, b1I, b2I, side.alpha));
        }
        for (int i = 0; i < x.Length; i++)
            r.Add(G2Pull * x[i]);
        return r.ToArray();
    }

    static double RmsOf(double[] r)
    {
        double s = 0.0;
        foreach (double v in r) s += v * v;
        return Math.Sqrt(s / Math.Max(1, r.Length));
    }

    // A fill-reducing order for the factor: each step takes the panel with the fewest neighbours still to come, and
    // joins those neighbours to each other (the fill the factor will get). order[t] is the panel taken at step t.
    static int[] MinimumDegreeOrder(int n, List<JoinSide> sides)
    {
        var graph = new bool[n, n];
        foreach (JoinSide side in sides)
        {
            graph[side.a, side.b] = true;
            graph[side.b, side.a] = true;
        }
        var done = new bool[n];
        var order = new int[n];
        var next = new List<int>();
        for (int t = 0; t < n; t++)
        {
            int best = -1, bestDegree = int.MaxValue;
            for (int v = 0; v < n; v++)
            {
                if (done[v]) continue;
                int degree = 0;
                for (int u = 0; u < n; u++)
                    if (!done[u] && graph[v, u]) degree++;
                if (degree < bestDegree) { bestDegree = degree; best = v; }
            }
            order[t] = best;
            done[best] = true;
            next.Clear();
            for (int u = 0; u < n; u++)
                if (!done[u] && graph[best, u]) next.Add(u);
            for (int x = 0; x < next.Count; x++)
                for (int y = 0; y < next.Count; y++)
                    if (x != y) graph[next[x], next[y]] = true;
        }
        return order;
    }

    // Sparse Cholesky factor of a symmetric matrix made of 12 x 12 blocks, one block row and column per panel (its 12
    // offsets for one coordinate). A block is stored only where it is not zero, and blocks fill in during the factor.
    // The panels must already be numbered in factor order: block (i, j) is kept for j <= i.
    sealed class BlockCholesky
    {
        const int S = 12;
        readonly int n;
        readonly double[][][] L;   // L[i][j] for j <= i: the block (row-major), or null when it is zero

        public BlockCholesky(int panels)
        {
            n = panels;
            L = new double[n][][];
            for (int i = 0; i < n; i++) L[i] = new double[n][];
        }

        double[] Block(int i, int j)
        {
            if (L[i][j] == null) L[i][j] = new double[S * S];
            return L[i][j];
        }

        // Adds the 12 x 12 block m, whose rows belong to panel i and whose columns belong to panel j.
        public void Add(int i, int j, double[] m)
        {
            if (i >= j)
            {
                double[] t = Block(i, j);
                for (int k = 0; k < S * S; k++) t[k] += m[k];
            }
            else
            {
                // only the lower triangle is kept, so the transposed block goes there
                double[] t = Block(j, i);
                for (int r = 0; r < S; r++)
                    for (int c = 0; c < S; c++)
                        t[r * S + c] += m[c * S + r];
            }
        }

        public void AddDiagonal(int i, double v)
        {
            double[] t = Block(i, i);
            for (int k = 0; k < S; k++) t[k * S + k] += v;
        }

        // Factors in place: each diagonal block becomes its Cholesky factor, and the blocks below it the rest of the
        // factor. Right-looking: after each panel, the blocks it touches lose their product.
        public void Factor()
        {
            var below = new List<int>();
            for (int k = 0; k < n; k++)
            {
                double[] Lkk = L[k][k];
                CholeskyInPlace(Lkk);
                below.Clear();
                for (int i = k + 1; i < n; i++)
                {
                    if (L[i][k] == null) continue;
                    SolveRowsInPlace(L[i][k], Lkk);
                    below.Add(i);
                }
                for (int x = 0; x < below.Count; x++)
                    for (int y = 0; y <= x; y++)
                        SubtractProduct(Block(below[x], below[y]), L[below[x]][k], L[below[y]][k]);
            }
        }

        // Solves (L L^T) x = b for one right-hand side. b holds 12 numbers per panel, in factor order, and becomes x.
        public void Solve(double[] b)
        {
            for (int k = 0; k < n; k++)
            {
                for (int j = 0; j < k; j++)
                {
                    double[] Lkj = L[k][j];
                    if (Lkj == null) continue;
                    for (int r = 0; r < S; r++)
                    {
                        double s = 0.0;
                        for (int c = 0; c < S; c++) s += Lkj[r * S + c] * b[j * S + c];
                        b[k * S + r] -= s;
                    }
                }
                ForwardSolve(L[k][k], b, k * S);
            }
            for (int k = n - 1; k >= 0; k--)
            {
                for (int i = k + 1; i < n; i++)
                {
                    double[] Lik = L[i][k];
                    if (Lik == null) continue;
                    for (int c = 0; c < S; c++)
                    {
                        double s = 0.0;
                        for (int r = 0; r < S; r++) s += Lik[r * S + c] * b[i * S + r];
                        b[k * S + c] -= s;
                    }
                }
                BackSolve(L[k][k], b, k * S);
            }
        }

        // Cholesky factor of one symmetric block, in place. The upper triangle is cleared afterwards.
        static void CholeskyInPlace(double[] A)
        {
            for (int j = 0; j < S; j++)
            {
                double d = A[j * S + j];
                for (int m = 0; m < j; m++) d -= A[j * S + m] * A[j * S + m];
                // the pull toward zero offset keeps the matrix positive definite; this only guards against rounding
                d = d > 1e-300 ? Math.Sqrt(d) : 1e-150;
                A[j * S + j] = d;
                for (int i = j + 1; i < S; i++)
                {
                    double s = A[i * S + j];
                    for (int m = 0; m < j; m++) s -= A[i * S + m] * A[j * S + m];
                    A[i * S + j] = s / d;
                }
            }
            for (int r = 0; r < S; r++)
                for (int c = r + 1; c < S; c++) A[r * S + c] = 0.0;
        }

        // X <- X * inverse(Lt)^T for the lower triangle Lt: each row x of X becomes the y with Lt y = x
        static void SolveRowsInPlace(double[] X, double[] Lt)
        {
            for (int r = 0; r < S; r++) ForwardSolve(Lt, X, r * S);
        }

        // C <- C - A * B^T
        static void SubtractProduct(double[] C, double[] A, double[] B)
        {
            for (int r = 0; r < S; r++)
                for (int c = 0; c < S; c++)
                {
                    double s = 0.0;
                    for (int m = 0; m < S; m++) s += A[r * S + m] * B[c * S + m];
                    C[r * S + c] -= s;
                }
        }

        // Solves Lt y = b in place, for the 12 numbers of b from position at
        static void ForwardSolve(double[] Lt, double[] b, int at)
        {
            for (int r = 0; r < S; r++)
            {
                double s = b[at + r];
                for (int c = 0; c < r; c++) s -= Lt[r * S + c] * b[at + c];
                b[at + r] = s / Lt[r * S + r];
            }
        }

        // Solves Lt^T x = b in place, for the 12 numbers of b from position at
        static void BackSolve(double[] Lt, double[] b, int at)
        {
            for (int r = S - 1; r >= 0; r--)
            {
                double s = b[at + r];
                for (int c = r + 1; c < S; c++) s -= Lt[c * S + r] * b[at + c];
                b[at + r] = s / Lt[r * S + r];
            }
        }
    }
}
