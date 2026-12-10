using System;
using System.Collections.Generic;
using UnityEngine;

// Converts a grid of NURBS control points (the shape files of folder 9: Free, Cylinder, Torus, Sphere) into the
// control mesh format. Control points are not points on the surface, so the surface is sampled instead: every sample
// lies on the surface, and each cell between neighbouring samples becomes one panel. Periodic directions (the seam of
// a cylinder or torus) wrap around. Weights are used, as in a rational B-spline. Layout as folder 9: degree 3, points
// row by row (v first), index = row * columns + column.
public static class ShapeGridImporter
{
    const int Degree = 3;

    public static bool PeriodicU(string shape) { return !string.Equals(shape, "Free", StringComparison.OrdinalIgnoreCase); }
    public static bool PeriodicV(string shape) { return string.Equals(shape, "Torus", StringComparison.OrdinalIgnoreCase); }

    // Knots as folder 9 builds them: uniform when periodic, otherwise clamped (4 equal knots at each end).
    // Both have spans + 7 knots for spans + 3 basis functions.
    static double[] Knots(int spans, bool periodic)
    {
        var u = new double[spans + 7];
        for (int i = 0; i < u.Length; i++)
            u[i] = periodic ? i : Math.Min(Math.Max(i - 3, 0), spans);
        return u;
    }

    // The 4 cubic basis values at t (Piegl and Tiller, A2.2) and the index of the first basis function of the span.
    static void Basis(double[] U, int count, double t, double[] N, out int first)
    {
        int k = count - 1;
        for (int i = Degree; i < count; i++)
            if (t >= U[i] && t < U[i + 1]) { k = i; break; }
        var left = new double[Degree + 1];
        var right = new double[Degree + 1];
        N[0] = 1.0;
        for (int j = 1; j <= Degree; j++)
        {
            left[j] = t - U[k + 1 - j];
            right[j] = U[k + j] - t;
            double saved = 0.0;
            for (int r = 0; r < j; r++)
            {
                double temp = N[r] / (right[r + 1] + left[j - r]);
                N[r] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            N[j] = saved;
        }
        first = k - Degree;
    }

    // The point on the surface at (a, b), with a in [0, spansU] and b in [0, spansV].
    public static Vector3 Point(ShapeGridFile f, double a, double b)
    {
        bool pu = PeriodicU(f.shape), pv = PeriodicV(f.shape);
        int nu = pu ? f.spansU : f.spansU + 3;   // control points per row in the file
        int nv = pv ? f.spansV : f.spansV + 3;
        double tu = pu ? a + Degree : a;
        double tv = pv ? b + Degree : b;
        var Nu = new double[4];
        var Nv = new double[4];
        int fu, fv;
        Basis(Knots(f.spansU, pu), f.spansU + 3, tu, Nu, out fu);
        Basis(Knots(f.spansV, pv), f.spansV + 3, tv, Nv, out fv);

        double sx = 0, sy = 0, sz = 0, sw = 0;
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
            {
                int cu = pu ? (fu + i) % nu : fu + i;
                int cv = pv ? (fv + j) % nv : fv + j;
                ShapeGridPoint p = f.points[cv * nu + cu];
                double w = (p.w > 0f ? p.w : 1f) * Nu[i] * Nv[j];
                sx += w * p.x; sy += w * p.y; sz += w * p.z; sw += w;
            }
        if (sw < 1e-12) return Vector3.zero;
        return new Vector3((float)(sx / sw), (float)(sy / sw), (float)(sz / sw));
    }

    // Samples the surface: samplesPerSpan samples per span in each direction. Returns false, with the reason,
    // when the file does not match its own spans.
    public static bool Convert(ShapeGridFile f, int samplesPerSpan, out ControlMeshFile data, out string message)
    {
        data = null;
        message = "";
        if (f == null || f.points == null || f.spansU < 1 || f.spansV < 1)
        {
            message = "The shape file needs spansU and spansV (at least 1) and a points list.";
            return false;
        }
        bool pu = PeriodicU(f.shape), pv = PeriodicV(f.shape);
        int nu = pu ? f.spansU : f.spansU + 3;
        int nv = pv ? f.spansV : f.spansV + 3;
        if (f.points.Length != nu * nv)
        {
            message = "Shape " + f.shape + " with spans " + f.spansU + " x " + f.spansV + " needs " + nu + " x " + nv
                + " = " + (nu * nv) + " control points, the file has " + f.points.Length + ".";
            return false;
        }

        int s = Math.Max(1, samplesPerSpan);
        int countU = pu ? f.spansU * s : f.spansU * s + 1;   // a periodic direction does not repeat its first sample
        int countV = f.spansV * s + 1;

        var points = new ControlMeshPoint[countU * countV];
        for (int kv = 0; kv < countV; kv++)
            for (int ku = 0; ku < countU; ku++)
            {
                Vector3 p = Point(f, ku / (double)s, kv / (double)s);
                int id = kv * countU + ku;
                points[id] = new ControlMeshPoint { name = "P" + id, x = p.x, y = p.y, z = p.z };
            }

        int cellsU = countU;
        int cellsV = countV - 1;
        var panels = new ControlMeshPanel[cellsU * cellsV];
        for (int kv = 0; kv < cellsV; kv++)
            for (int ku = 0; ku < cellsU; ku++)
            {
                int ku1 = pu ? (ku + 1) % countU : ku + 1;
                panels[kv * cellsU + ku] = new ControlMeshPanel
                {
                    corners = new[] { kv * countU + ku, kv * countU + ku1, (kv + 1) * countU + ku, (kv + 1) * countU + ku1 }
                };
            }

        data = new ControlMeshFile { name = f.name, points = points, panels = panels };
        message = "Sampled the " + f.shape + " surface at " + s + " per span: " + points.Length + " points and "
            + panels.Length + " panels.";
        return true;
    }
}

// A shape file of control points, as folder 9 writes it.
[Serializable]
public class ShapeGridFile
{
    public string name;
    public string shape;
    public int spansU;
    public int spansV;
    public ShapeGridPoint[] points;
}

[Serializable]
public class ShapeGridPoint
{
    public string name;
    public float x;
    public float y;
    public float z;
    public float w = 1f;
}
