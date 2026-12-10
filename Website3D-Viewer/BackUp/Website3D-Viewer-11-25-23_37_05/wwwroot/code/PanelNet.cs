using System;
using UnityEngine;

// Panel math. A panel is one cell of the control grid, between 4 corner control points.
// Each control point stores its own data: position P, tangent along u (Tu), tangent along v (Tv),
// and twist (Tuv). A panel is the bicubic Hermite patch built from its 4 corners' stored data only.
// Two panels that share an edge read the same stored data at that edge, so their tangents match
// across it (C1, which includes G1). Moving one point changes only the panels that use it.
public static class PanelNet
{
    // 1D Hermite -> Bezier: b = A * [p0, p1, d0, d1]
    static readonly float[,] A =
    {
        { 1f, 0f, 0f,        0f       },
        { 1f, 0f, 1f / 3f,   0f       },
        { 0f, 1f, 0f,       -1f / 3f  },
        { 0f, 1f, 0f,        0f       }
    };

    // H[a, b]: a = {P at u0, P at u1, Tu at u0, Tu at u1}; b = {P at v0, P at v1, Tv at v0, Tv at v1}.
    // The entries H[2..3, 2..3] are the twist values. Returns the 4 x 4 Bezier net Q[i, j]
    // (i along u, j along v).
    public static Vector3[,] Bezier(Vector3[,] H)
    {
        Vector3[,] Q = new Vector3[4, 4];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
            {
                Vector3 s = Vector3.zero;
                for (int a = 0; a < 4; a++)
                    for (int b = 0; b < 4; b++)
                        s += H[a, b] * (A[i, a] * A[j, b]);
                Q[i, j] = s;
            }
        return Q;
    }

    // Hermite data of a panel from its 4 corner indices into the control grid:
    // c00 = (i, j), c10 = (i+1, j), c01 = (i, j+1), c11 = (i+1, j+1).
    public static Vector3[,] Hermite(Vector3[] pos, Vector3[] tu, Vector3[] tv, Vector3[] tuv,
        int c00, int c10, int c01, int c11)
    {
        Vector3[,] H = new Vector3[4, 4];
        H[0, 0] = pos[c00]; H[1, 0] = pos[c10]; H[0, 1] = pos[c01]; H[1, 1] = pos[c11];
        H[2, 0] = tu[c00];  H[3, 0] = tu[c10];  H[2, 1] = tu[c01];  H[3, 1] = tu[c11];
        H[0, 2] = tv[c00];  H[1, 2] = tv[c10];  H[0, 3] = tv[c01];  H[1, 3] = tv[c11];
        H[2, 2] = tuv[c00]; H[3, 2] = tuv[c10]; H[2, 3] = tuv[c01]; H[3, 3] = tuv[c11];
        return H;
    }

    static float[] Bern(float t)
    {
        float s = 1f - t;
        return new float[] { s * s * s, 3f * t * s * s, 3f * t * t * s, t * t * t };
    }

    public static Vector3 Eval(Vector3[,] Q, float u, float v)
    {
        float[] bu = Bern(u);
        float[] bv = Bern(v);
        Vector3 p = Vector3.zero;
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                p += Q[i, j] * (bu[i] * bv[j]);
        return p;
    }

    // Samples every filled panel on an n x n grid. Each panel gets its own vertices, so there are no gaps.
    public static void BuildArrays(Vector3[] pos, Vector3[] tu, Vector3[] tv, Vector3[] tuv,
        int[] panels, int n,
        out Vector3[] verts, out Vector3[] norms, out int[] tris)
    {
        int count = panels.Length / 4;

        int g = n + 1;
        verts = new Vector3[count * g * g];
        norms = new Vector3[count * g * g];
        tris = new int[count * n * n * 6];
        int t = 0;
        float h = 1e-3f;

        for (int p = 0; p < count; p++)
            {
                Vector3[,] Q = Bezier(Hermite(pos, tu, tv, tuv,
                    panels[4 * p], panels[4 * p + 1], panels[4 * p + 2], panels[4 * p + 3]));
                int baseIdx = p * g * g;

                for (int a = 0; a < g; a++)
                    for (int b = 0; b < g; b++)
                    {
                        float u = (float)a / n, v = (float)b / n;
                        int id = baseIdx + a * g + b;
                        verts[id] = Eval(Q, u, v);
                        Vector3 du = (Eval(Q, u + h, v) - Eval(Q, u - h, v)) * (1f / (2f * h));
                        Vector3 dv = (Eval(Q, u, v + h) - Eval(Q, u, v - h)) * (1f / (2f * h));
                        Vector3 nn = Cross(dv, du);
                        float len = Length(nn);
                        norms[id] = len > 1e-9f ? nn * (1f / len) : new Vector3(0f, 1f, 0f);
                    }

                for (int a = 0; a < n; a++)
                    for (int b = 0; b < n; b++)
                    {
                        int i00 = baseIdx + a * g + b;
                        int i10 = baseIdx + (a + 1) * g + b;
                        int i01 = baseIdx + a * g + b + 1;
                        int i11 = baseIdx + (a + 1) * g + b + 1;
                        AddTriangle(verts, norms, tris, ref t, i00, i10, i11);
                        AddTriangle(verts, norms, tris, ref t, i00, i11, i01);
                    }
            }
    }

    // Samples ready-made Bezier nets (one per panel) on an n x n grid. Each panel gets its own vertices.
    public static void BuildArraysFromBezier(Vector3[][,] nets, int n,
        out Vector3[] verts, out Vector3[] norms, out int[] tris)
    {
        int count = nets.Length;
        int g = n + 1;
        verts = new Vector3[count * g * g];
        norms = new Vector3[count * g * g];
        tris = new int[count * n * n * 6];
        int t = 0;
        float h = 1e-3f;

        for (int p = 0; p < count; p++)
        {
            Vector3[,] Q = nets[p];
            int baseIdx = p * g * g;
            for (int a = 0; a < g; a++)
                for (int b = 0; b < g; b++)
                {
                    float u = (float)a / n, v = (float)b / n;
                    int id = baseIdx + a * g + b;
                    verts[id] = Eval(Q, u, v);
                    Vector3 du = (Eval(Q, u + h, v) - Eval(Q, u - h, v)) * (1f / (2f * h));
                    Vector3 dv = (Eval(Q, u, v + h) - Eval(Q, u, v - h)) * (1f / (2f * h));
                    Vector3 nn = Cross(dv, du);
                    float len = Length(nn);
                    norms[id] = len > 1e-9f ? nn * (1f / len) : new Vector3(0f, 1f, 0f);
                }
            for (int a = 0; a < n; a++)
                for (int b = 0; b < n; b++)
                {
                    int i00 = baseIdx + a * g + b;
                    int i10 = baseIdx + (a + 1) * g + b;
                    int i01 = baseIdx + a * g + b + 1;
                    int i11 = baseIdx + (a + 1) * g + b + 1;
                    AddTriangle(verts, norms, tris, ref t, i00, i10, i11);
                    AddTriangle(verts, norms, tris, ref t, i00, i11, i01);
                }
        }
    }

    static void AddTriangle(Vector3[] verts, Vector3[] norms, int[] tris, ref int t, int a, int b, int c)
    {
        Vector3 faceNormal = Cross(verts[b] - verts[a], verts[c] - verts[a]);
        if (Dot(faceNormal, norms[a]) < 0f)
        {
            int swap = b;
            b = c;
            c = swap;
        }
        tris[t++] = a;
        tris[t++] = b;
        tris[t++] = c;
    }

    public static Vector3 Cross(Vector3 a, Vector3 b)
    {
        return new Vector3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
    }

    public static float Dot(Vector3 a, Vector3 b)
    {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    public static float Length(Vector3 a)
    {
        return (float)Math.Sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
    }
}
