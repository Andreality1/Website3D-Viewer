using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;

// Panel spheres: one ball around each even panel (a rhombus). The ball holds all of the rhombus's grid points, so it holds
// all of its triangles (a ball is convex, and a triangle is the hull of its three corners). It grows, where needed, to hold
// the true surface between the grid points as well. A ray or a point is tested against the balls first; only the triangles
// of the rhombi whose balls it touches are tested exactly (the viewer does this when you hover a rhombus).
public static class PanelSpheres
{
    static readonly CultureInfo C = CultureInfo.InvariantCulture;
    const int Samples = 3;      // samples per cell side on the true surface (Samples + 1 per side)
    const int Rays = 500;       // check S5: random rays
    const int Points = 1000;    // check S6: random points on the mesh

    static PanelLayout.Result layout;   // the even layout the spheres belong to
    static LayoutSurface surface;       // the surface that layout was made on
    static int cells;                   // cells per rhombus side (n)
    static Vector3[] centres;           // made on first use for the current layout
    static float[] radii;
    static string checks = "";

    // true while an even layout is known, so the spheres can be made
    public static bool HaveLayout { get { return layout != null; } }

    // the check lines, one per line (filled in by Json)
    public static string Checks { get { return checks; } }

    // ViewerData calls this when it builds the even panels. The spheres themselves are made on first use.
    public static void Remember(PanelLayout.Result r, Vector3[][,] nets, bool flipNormals, int n)
    {
        layout = r;
        surface = new LayoutSurface(nets, flipNormals);
        cells = n;
        centres = null;
        radii = null;
        checks = "";
    }

    // The spheres as JSON for the viewer: how many rhombi, the triangles of each (2 n^2, in order), and a centre and radius per rhombus.
    public static string Json()
    {
        if (layout == null) return null;
        if (centres == null) Compute();
        var sb = new StringBuilder("{");
        sb.Append("\"count\":").Append(centres.Length).Append(",");
        sb.Append("\"perPanel\":").Append(2 * cells * cells).Append(",");
        sb.Append("\"centres\":[");
        for (int i = 0; i < centres.Length; i++)
        {
            if (i > 0) sb.Append(",");
            sb.Append(Num(centres[i].x)).Append(",").Append(Num(centres[i].y)).Append(",").Append(Num(centres[i].z));
        }
        sb.Append("],\"radii\":[");
        for (int i = 0; i < radii.Length; i++)
        {
            if (i > 0) sb.Append(",");
            sb.Append(Num(radii[i]));
        }
        sb.Append("]}");
        return sb.ToString();
    }

    static string Num(float v) { return v.ToString("R", C); }
    static string Verdict(bool ok) { return ok ? "PASS" : "FAIL"; }
    static float Dist(Vector3 a, Vector3 b) { return PanelNet.Length(a - b); }

    // one ball per rhombus, then the checks as text
    static void Compute()
    {
        int n = cells, g = n + 1, per = g * g, D = layout.PanelCount;
        centres = new Vector3[D];
        radii = new float[D];
        var pts = new Vector3[per];
        double minTight = double.MaxValue, maxTight = 0, sumRatio = 0;
        float maxOutside = 0f, maxGrowth = 0f;
        int grown = 0;
        for (int P = 0; P < D; P++)
        {
            for (int k = 0; k < per; k++) pts[k] = layout.Verts[P * per + k];
            Ball(pts, out Vector3 c, out float rr);

            // S1: every grid point is inside the ball
            for (int k = 0; k < per; k++) maxOutside = Math.Max(maxOutside, Dist(pts[k], c) - rr);

            // S3: the radius against half the diameter of the rhombus
            float diam = 0f;
            for (int i = 0; i < per; i++)
                for (int j = i + 1; j < per; j++)
                    diam = Math.Max(diam, Dist(pts[i], pts[j]));
            double tight = rr / (diam / 2.0);
            minTight = Math.Min(minTight, tight);
            maxTight = Math.Max(maxTight, tight);

            // S2: the true surface between the grid points, projected onto the surface; the ball grows to hold it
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
            double es = 0;
            int ec = 0;
            for (int i = 0; i <= n; i++)
                for (int j = 0; j <= n; j++)
                {
                    int id = P * per + i * g + j;
                    if (i < n) { es += Dist(layout.Verts[id + g], layout.Verts[id]); ec++; }
                    if (j < n) { es += Dist(layout.Verts[id + 1], layout.Verts[id]); ec++; }
                }
            double gridEdge = es / ec, side = gridEdge * n;
            maxGrowth = Math.Max(maxGrowth, (float)(growth / gridEdge));
            sumRatio += (rr + growth) / side;

            centres[P] = c;
            radii[P] = rr + growth;
        }

        float size = surface.Size;
        int tris = layout.Tris.Length / 3;
        var sb = new StringBuilder();
        sb.Append("S1 grid points outside their sphere: largest " + maxOutside.ToString("0.000000", C) + " (must be 0): "
            + Verdict(maxOutside <= 1e-6f * size) + "\n");
        sb.Append("S2 true surface between the grid points: a sphere grew on " + grown + " of " + D + " rhombi, by at most "
            + maxGrowth.ToString("0.000", C) + " grid edges (the surface stays inside)\n");
        sb.Append("S3 tightness: radius / (diameter / 2) from " + minTight.ToString("0.000", C) + " to " + maxTight.ToString("0.000", C)
            + " (must be 1.000 to 1.225): " + Verdict(minTight >= 0.999 && maxTight <= 1.2247) + "\n");
        sb.Append("S4 triangles: " + tris + " = " + D + " rhombi x " + (2 * n * n) + ": " + Verdict(tris == D * 2 * n * n) + "\n");
        sb.Append("Radius / side: average " + (sumRatio / D).ToString("0.000", C) + " (a flat 60/120 rhombus gives 0.866)\n");
        SearchChecks(sb, D);
        checks = sb.ToString();
    }

    // A ball around the points: its centre by Badoiu and Clarkson's steps (close to the smallest ball), then the radius that holds every point.
    static void Ball(Vector3[] pts, out Vector3 c, out float r)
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

    // S5 and S6: random rays and points on the mesh, tested against the spheres the viewer uses.
    static void SearchChecks(StringBuilder sb, int D)
    {
        int n = cells, per = 2 * n * n, T = layout.Tris.Length / 3;
        Vector3 lo = layout.Verts[0], hi = layout.Verts[0];
        for (int k = 0; k < layout.Verts.Length; k++)
        {
            Vector3 v = layout.Verts[k];
            lo = new Vector3(Math.Min(lo.x, v.x), Math.Min(lo.y, v.y), Math.Min(lo.z, v.z));
            hi = new Vector3(Math.Max(hi.x, v.x), Math.Max(hi.y, v.y), Math.Max(hi.z, v.z));
        }
        Vector3 ctr = (lo + hi) * 0.5f;
        float half = PanelNet.Length(hi - lo) * 0.5f;

        // S5: a random ray; the nearest triangle it hits must belong to a rhombus whose sphere the ray reaches
        var rnd = new Random(11);
        int hitRays = 0, missRays = 0;
        double passSum = 0;
        for (int k = 0; k < Rays; k++)
        {
            Vector3 o = ctr + RandomDir(rnd) * (3f * half);
            Vector3 aim = ctr + RandomDir(rnd) * (0.7f * half * (float)rnd.NextDouble());
            Vector3 d = Unit(aim - o);
            float bestT = float.MaxValue;
            int bestTri = -1;
            for (int t = 0; t < T; t++)
            {
                float tt = RayTriangle(o, d, t);
                if (tt > 0f && tt < bestT) { bestT = tt; bestTri = t; }
            }
            if (bestTri < 0) continue;
            hitRays++;
            int owner = bestTri / per;
            bool found = false;
            int passes = 0;
            for (int P = 0; P < D; P++)
                if (RaySphere(o, d, centres[P], radii[P])) { passes++; if (P == owner) found = true; }
            passSum += passes;
            if (!found) missRays++;
        }

        // S6: a random point on the mesh; the sphere of the rhombus that owns it must hold it
        var rnd2 = new Random(5);
        int pointMiss = 0;
        double inSum = 0;
        for (int k = 0; k < Points; k++)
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
            for (int P = 0; P < D; P++)
                if (Dist(x, centres[P]) <= radii[P] + 1e-5f * surface.Size) { inside++; if (P == owner) ownerIn = true; }
            if (!ownerIn) pointMiss++;
            inSum += inside;
        }
        sb.Append("S5 " + Rays + " random rays through the shape: " + hitRays + " hit the mesh; hits the spheres missed: " + missRays
            + ": " + Verdict(missRays == 0) + "; a ray passes " + (hitRays > 0 ? passSum / hitRays : 0.0).ToString("0.00", C) + " spheres on average\n");
        sb.Append("S6 " + Points + " random points on the mesh: the sphere of the rhombus that owns a point missed it " + pointMiss
            + " times: " + Verdict(pointMiss == 0) + "; a point lies in " + (inSum / Points).ToString("0.00", C) + " spheres on average\n");
    }

    // Moller-Trumbore: the distance along the ray to triangle t of the even mesh, or -1 when it misses
    static float RayTriangle(Vector3 o, Vector3 d, int t)
    {
        Vector3 a = layout.Verts[layout.Tris[3 * t]];
        Vector3 b = layout.Verts[layout.Tris[3 * t + 1]];
        Vector3 c = layout.Verts[layout.Tris[3 * t + 2]];
        Vector3 e1 = b - a, e2 = c - a;
        Vector3 p = PanelNet.Cross(d, e2);
        float det = PanelNet.Dot(e1, p);
        if (Math.Abs(det) < 1e-12f) return -1f;
        float inv = 1f / det;
        Vector3 tv = o - a;
        float u = PanelNet.Dot(tv, p) * inv;
        if (u < 0f || u > 1f) return -1f;
        Vector3 q = PanelNet.Cross(tv, e1);
        float v = PanelNet.Dot(d, q) * inv;
        if (v < 0f || u + v > 1f) return -1f;
        float dist = PanelNet.Dot(e2, q) * inv;
        return dist > 1e-6f ? dist : -1f;
    }

    // does the ray (origin o, unit direction d) reach the ball (centre c, radius r) at some distance >= 0?
    static bool RaySphere(Vector3 o, Vector3 d, Vector3 c, float r)
    {
        Vector3 oc = o - c;
        float b = PanelNet.Dot(oc, d);
        float disc = b * b - (PanelNet.Dot(oc, oc) - r * r);
        if (disc < 0f) return false;
        return -b + (float)Math.Sqrt(disc) >= 0f;
    }

    static Vector3 RandomDir(Random rnd)
    {
        double z = 2 * rnd.NextDouble() - 1;
        double phi = 2 * Math.PI * rnd.NextDouble();
        double rho = Math.Sqrt(1 - z * z);
        return new Vector3((float)(rho * Math.Cos(phi)), (float)(rho * Math.Sin(phi)), (float)z);
    }

    static Vector3 Unit(Vector3 v)
    {
        float l = PanelNet.Length(v);
        return l > 1e-12f ? v * (1f / l) : v;
    }
}
