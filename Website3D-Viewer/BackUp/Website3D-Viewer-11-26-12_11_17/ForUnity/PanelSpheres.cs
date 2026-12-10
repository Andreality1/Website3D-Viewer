// RHOMBUS SPHERES, for Unity: one solid sphere around each rhombus of an EvenPanels layout (EvenPanels.cs).
//
// The sphere is the space the rhombus occupies. It holds every grid point of the rhombus, so it holds all of the rhombus's
// triangles (a sphere is convex, and a triangle is the hull of its three corners). It grows, where needed, to hold the true
// surface between the grid points too. Searches test the spheres first, so a ray or a point only reaches the triangles of the
// spheres it meets, and a sphere never misses a hit.
//
// THE RULE
//   1. Centre and radius around the (n + 1)^2 grid points of the rhombus: the centre by Badoiu and Clarkson's steps (close
//      to the smallest sphere), then the radius that holds every grid point.
//   2. Surface margin: the surface between the grid points is sampled (Samples + 1 per cell side), each sample is projected
//      onto the original surface, and the sphere grows to hold any sample that lies outside it.
//
// THE CHECKS (PanelSpheres.Result.Checks, one line per check)
//   S1 grid points inside their sphere          S2 surface margin (how far the spheres grew)
//   S3 tightness: radius / (diameter / 2) from 1.000 to 1.225
//   S4 triangles = rhombi x 2 n^2
//   S5 random rays: no hit that the spheres missed
//   S6 random points: the sphere of the rhombus that owns a point holds it
//   and radius / side (a flat 60/120 rhombus gives 0.866).
//
// HOW TO USE (after EvenPanels.Build, with the same nets and the same n)
//   PanelSpheres.Result spheres = PanelSpheres.Build(layout, nets, surface.flipNormals, 8);
//   Debug.Log(spheres.Checks);
//   if (PanelSpheres.Raycast(spheres, layout, origin, direction, out int rhombus, out float distance)) { ... }
//   int count = PanelSpheres.SpheresContaining(spheres, point, list);   // the rhombi whose spheres hold the point
//
// Rhombus r owns the triangles r * 2 n^2 to (r + 1) * 2 n^2 - 1 of layout.Tris.
//
// NOTES
//   - Needs EvenPanels.cs in the same project. Needs Unity 2021.2 or newer.
//   - Build the spheres once and keep the result. The checks run on random rays and points, so they take a little time.

using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;

public static class PanelSpheres
{
    // the samples per cell side on the surface (Samples + 1 per side) for the margin step
    public const int Samples = 3;
    // the random rays (S5) and random points (S6) of the checks
    public const int CheckRays = 500;
    public const int CheckPoints = 1000;

    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    public sealed class Result
    {
        public int Count;                 // one sphere per rhombus
        public int CellsPerSide;          // n
        public int TrianglesPerRhombus;   // 2 n^2
        public Vector3[] Centre;          // per rhombus
        public float[] Radius;            // per rhombus
        public string Checks = "";        // one line per check
        public bool AllPass;              // true when S1, S3, S4, S5 and S6 pass
    }

    // The spheres of an even layout. The layout must have been built with the same n.
    public static Result Build(EvenPanels.Result layout, Vector3[][,] nets, bool flipNormals, int n)
    {
        if (n < 2) throw new ArgumentException("n must be 2 or more (cells per rhombus side).");
        if (layout.N != n) throw new ArgumentException("the layout was built with n = " + layout.N + ", not " + n + ".");

        var surface = new EvenSurface(nets, flipNormals);
        int g = n + 1, per = g * g, count = layout.PanelCount, perRhombus = 2 * n * n;
        var res = new Result
        {
            Count = count,
            CellsPerSide = n,
            TrianglesPerRhombus = perRhombus,
            Centre = new Vector3[count],
            Radius = new float[count]
        };

        var pts = new Vector3[per];
        double minTight = double.MaxValue, maxTight = 0, sumRatio = 0;
        float maxOutside = 0f, maxGrowth = 0f;
        int grown = 0;
        for (int P = 0; P < count; P++)
        {
            for (int k = 0; k < per; k++) pts[k] = layout.Verts[P * per + k];
            Sphere(pts, out Vector3 c, out float rr);

            // S1: every grid point is inside the sphere
            for (int k = 0; k < per; k++) maxOutside = Math.Max(maxOutside, Dist(pts[k], c) - rr);

            // S3: the radius against half the diameter of the rhombus
            float diam = 0f;
            for (int i = 0; i < per; i++)
                for (int j = i + 1; j < per; j++)
                    diam = Math.Max(diam, Dist(pts[i], pts[j]));
            double tight = diam > 1e-9f ? rr / (diam / 2.0) : 1.0;
            minTight = Math.Min(minTight, tight);
            maxTight = Math.Max(maxTight, tight);

            // S2: the true surface between the grid points, projected onto the surface; the sphere grows to hold it
            float growth = 0f;
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                {
                    int b00 = P * per + i * g + j, b10 = b00 + g, b01 = b00 + 1, b11 = b00 + g + 1;
                    for (int a = 0; a <= Samples; a++)
                        for (int b = 0; b <= Samples; b++)
                        {
                            float s = (float)a / Samples, t = (float)b / Samples;
                            Vector3 x = layout.Verts[b00] * ((1f - s) * (1f - t)) + layout.Verts[b10] * (s * (1f - t))
                                      + layout.Verts[b01] * ((1f - s) * t) + layout.Verts[b11] * (s * t);
                            int hp = layout.Panel[b00];
                            float hu = layout.U[b00], hv = layout.V[b00];
                            Vector3 q = surface.Project(x, ref hp, ref hu, ref hv);
                            growth = Math.Max(growth, Dist(q, c) - rr);
                        }
                }
            if (growth > 0f) grown++;

            // the side of the rhombus (n grid edges), for the scale
            double edgeSum = 0;
            int edgeCount = 0;
            for (int i = 0; i <= n; i++)
                for (int j = 0; j <= n; j++)
                {
                    int id = P * per + i * g + j;
                    if (i < n) { edgeSum += Dist(layout.Verts[id + g], layout.Verts[id]); edgeCount++; }
                    if (j < n) { edgeSum += Dist(layout.Verts[id + 1], layout.Verts[id]); edgeCount++; }
                }
            double gridEdge = edgeSum / edgeCount, side = gridEdge * n;
            maxGrowth = Math.Max(maxGrowth, (float)(growth / gridEdge));
            sumRatio += (rr + growth) / side;

            res.Centre[P] = c;
            res.Radius[P] = rr + growth;
        }

        // the checks
        float size = surface.Size;
        int tris = layout.Tris.Length / 3;
        bool s1 = maxOutside <= 1e-6f * size;
        bool s3 = minTight >= 0.999 && maxTight <= 1.2247;
        bool s4 = tris == count * perRhombus;

        var sb = new StringBuilder();
        sb.Append("S1 grid points outside their sphere: largest " + maxOutside.ToString("0.000000", Inv) + " (must be 0): " + Verdict(s1) + "\n");
        sb.Append("S2 true surface between the grid points: a sphere grew on " + grown + " of " + count + " rhombi, by at most "
            + maxGrowth.ToString("0.000", Inv) + " grid edges (the surface stays inside)\n");
        sb.Append("S3 tightness: radius / (diameter / 2) from " + minTight.ToString("0.000", Inv) + " to " + maxTight.ToString("0.000", Inv)
            + " (must be 1.000 to 1.225): " + Verdict(s3) + "\n");
        sb.Append("S4 triangles: " + tris + " = " + count + " rhombi x " + perRhombus + ": " + Verdict(s4) + "\n");
        sb.Append("Radius / side: average " + (sumRatio / count).ToString("0.000", Inv) + " (a flat 60/120 rhombus gives 0.866)\n");

        bool s5, s6;
        SearchChecks(res, layout, size, sb, out s5, out s6);

        res.AllPass = s1 && s3 && s4 && s5 && s6;
        res.Checks = sb.ToString();
        return res;
    }

    // the nearest rhombus a ray meets: the spheres first, then the triangles of the spheres it meets.
    // Returns false when the ray meets no rhombus. The distance is along the direction (which is normalised here).
    public static bool Raycast(Result spheres, EvenPanels.Result layout, Vector3 origin, Vector3 direction,
        out int rhombus, out float distance)
    {
        Vector3 d = Unit(direction);
        rhombus = -1;
        distance = 0f;
        float best = float.MaxValue;
        for (int i = 0; i < spheres.Count; i++)
        {
            if (!RaySphere(origin, d, spheres.Centre[i], spheres.Radius[i])) continue;
            int first = i * spheres.TrianglesPerRhombus, end = first + spheres.TrianglesPerRhombus;
            for (int t = first; t < end; t++)
            {
                float tt = RayTriangle(origin, d, layout, t);
                if (tt > 0f && tt < best) { best = tt; rhombus = i; }
            }
        }
        if (rhombus < 0) return false;
        distance = best;
        return true;
    }

    // the rhombi whose spheres hold a point: their numbers go into the list (cleared first). Returns how many.
    public static int SpheresContaining(Result spheres, Vector3 point, List<int> rhombi)
    {
        rhombi.Clear();
        for (int i = 0; i < spheres.Count; i++)
            if (Dist(point, spheres.Centre[i]) <= spheres.Radius[i]) rhombi.Add(i);
        return rhombi.Count;
    }

    // S5 and S6: random rays and random points on the mesh, against the spheres
    static void SearchChecks(Result res, EvenPanels.Result layout, float size, StringBuilder sb, out bool s5, out bool s6)
    {
        int per = res.TrianglesPerRhombus, T = layout.Tris.Length / 3;

        // the box of the mesh
        Vector3 lo = layout.Verts[0], hi = layout.Verts[0];
        for (int k = 0; k < layout.Verts.Length; k++)
        {
            Vector3 v = layout.Verts[k];
            lo = new Vector3(Math.Min(lo.x, v.x), Math.Min(lo.y, v.y), Math.Min(lo.z, v.z));
            hi = new Vector3(Math.Max(hi.x, v.x), Math.Max(hi.y, v.y), Math.Max(hi.z, v.z));
        }
        Vector3 ctr = (lo + hi) * 0.5f;
        float half = Len(hi - lo) * 0.5f;

        // S5: a random ray; the nearest triangle it hits must belong to a rhombus whose sphere the ray reaches
        var rnd = new System.Random(11);
        int hitRays = 0, missRays = 0;
        double passSum = 0;
        for (int k = 0; k < CheckRays; k++)
        {
            Vector3 o = ctr + RandomDir(rnd) * (3f * half);
            Vector3 aim = ctr + RandomDir(rnd) * (0.7f * half * (float)rnd.NextDouble());
            Vector3 d = Unit(aim - o);
            float bestT = float.MaxValue;
            int bestTri = -1;
            for (int t = 0; t < T; t++)
            {
                float tt = RayTriangle(o, d, layout, t);
                if (tt > 0f && tt < bestT) { bestT = tt; bestTri = t; }
            }
            if (bestTri < 0) continue;
            hitRays++;
            int owner = bestTri / per;
            bool found = false;
            int passes = 0;
            for (int P = 0; P < res.Count; P++)
                if (RaySphere(o, d, res.Centre[P], res.Radius[P])) { passes++; if (P == owner) found = true; }
            passSum += passes;
            if (!found) missRays++;
        }
        s5 = missRays == 0;
        sb.Append("S5 " + CheckRays + " random rays through the shape: " + hitRays + " hit the mesh; hits the spheres missed: " + missRays
            + ": " + Verdict(s5) + "; a ray passes " + (hitRays > 0 ? passSum / hitRays : 0.0).ToString("0.00", Inv) + " spheres on average\n");

        // S6: a random point on the mesh; the sphere of the rhombus that owns it must hold it
        var rnd2 = new System.Random(5);
        int pointMiss = 0;
        double inSum = 0;
        for (int k = 0; k < CheckPoints; k++)
        {
            int t = rnd2.Next(T);
            float u1 = (float)rnd2.NextDouble(), u2 = (float)rnd2.NextDouble();
            if (u1 + u2 > 1f) { u1 = 1f - u1; u2 = 1f - u2; }
            Vector3 a = layout.Verts[layout.Tris[3 * t]];
            Vector3 b = layout.Verts[layout.Tris[3 * t + 1]];
            Vector3 c = layout.Verts[layout.Tris[3 * t + 2]];
            Vector3 x = a + (b - a) * u1 + (c - a) * u2;
            int owner = t / per;
            int inside = 0;
            bool ownerIn = false;
            for (int P = 0; P < res.Count; P++)
                if (Dist(x, res.Centre[P]) <= res.Radius[P] + 1e-5f * size) { inside++; if (P == owner) ownerIn = true; }
            if (!ownerIn) pointMiss++;
            inSum += inside;
        }
        s6 = pointMiss == 0;
        sb.Append("S6 " + CheckPoints + " random points on the mesh: the sphere of the rhombus that owns a point missed it " + pointMiss
            + " times: " + Verdict(s6) + "; a point lies in " + (inSum / CheckPoints).ToString("0.00", Inv) + " spheres on average\n");
    }

    // a sphere around the points: the centre by Badoiu and Clarkson's steps, then the radius that holds every point
    static void Sphere(Vector3[] pts, out Vector3 c, out float r)
    {
        c = pts[0];
        for (int i = 1; i <= 1000; i++)
        {
            int far = 0;
            float best = -1f;
            for (int k = 0; k < pts.Length; k++)
            {
                float d = Dist(pts[k], c);
                if (d > best) { best = d; far = k; }
            }
            c = c + (pts[far] - c) * (1f / (i + 1));
        }
        r = 0f;
        for (int k = 0; k < pts.Length; k++) r = Math.Max(r, Dist(pts[k], c));
    }

    // does the ray (origin o, unit direction d) reach the sphere (centre c, radius r) at some distance >= 0?
    static bool RaySphere(Vector3 o, Vector3 d, Vector3 c, float r)
    {
        Vector3 oc = o - c;
        float b = Dot(oc, d);
        float disc = b * b - (Dot(oc, oc) - r * r);
        if (disc < 0f) return false;
        return -b + (float)Math.Sqrt(disc) >= 0f;
    }

    // Moller-Trumbore: the distance along the ray to triangle t of the layout, or -1 when the ray misses it
    static float RayTriangle(Vector3 o, Vector3 d, EvenPanels.Result layout, int t)
    {
        Vector3 a = layout.Verts[layout.Tris[3 * t]];
        Vector3 b = layout.Verts[layout.Tris[3 * t + 1]];
        Vector3 c = layout.Verts[layout.Tris[3 * t + 2]];
        Vector3 e1 = b - a, e2 = c - a;
        Vector3 p = Cross(d, e2);
        float det = Dot(e1, p);
        if (Math.Abs(det) < 1e-12f) return -1f;
        float inv = 1f / det;
        Vector3 tv = o - a;
        float u = Dot(tv, p) * inv;
        if (u < 0f || u > 1f) return -1f;
        Vector3 q = Cross(tv, e1);
        float v = Dot(d, q) * inv;
        if (v < 0f || u + v > 1f) return -1f;
        float dist = Dot(e2, q) * inv;
        return dist > 1e-6f ? dist : -1f;
    }

    // a random unit direction (uniform over the sphere)
    static Vector3 RandomDir(System.Random rnd)
    {
        double z = 2 * rnd.NextDouble() - 1;
        double phi = 2 * Math.PI * rnd.NextDouble();
        double rho = Math.Sqrt(1 - z * z);
        return new Vector3((float)(rho * Math.Cos(phi)), (float)(rho * Math.Sin(phi)), (float)z);
    }

    static Vector3 Unit(Vector3 v)
    {
        float l = Len(v);
        return l > 1e-12f ? v * (1f / l) : v;
    }

    static float Len(Vector3 v) { return EvenMath.Len(v); }
    static float Dot(Vector3 a, Vector3 b) { return EvenMath.Dot(a, b); }
    static Vector3 Cross(Vector3 a, Vector3 b) { return EvenMath.Cross(a, b); }
    static float Dist(Vector3 a, Vector3 b) { return EvenMath.Len(a - b); }
    static string Verdict(bool ok) { return ok ? "PASS" : "FAIL"; }
}
