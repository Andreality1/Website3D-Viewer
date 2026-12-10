// RayMeasure.cs: measures the surface the way the camera sees it.
// A ray leaves the camera through each pixel, or through s x s sub-samples of it, and hits the exact bicubic patches,
// not the mesh. At the hit, every measure comes from the patch's own derivatives, in double precision: the normal, the
// first and second fundamental forms, the Gaussian curvature K, the mean curvature H and the principal curvatures.
// A pixel's measures are averaged over the sub-rays that hit and multiplied by its coverage, so they fade into the
// background at an edge the way the colour does.
// Nothing here uses Unity or Blazor types. A net comes in as plain points with the PanelNet layout: Q[i, j] has i along u
// and j along v. The top normal is Pv x Pu, turned round when the surface flips its normals.

using System;
using System.Collections.Generic;

namespace SurfaceRays
{
    // A vector in double precision.
    public struct V3
    {
        public double X, Y, Z;

        public V3(double x, double y, double z) { X = x; Y = y; Z = z; }

        public static V3 operator +(V3 a, V3 b) { return new V3(a.X + b.X, a.Y + b.Y, a.Z + b.Z); }
        public static V3 operator -(V3 a, V3 b) { return new V3(a.X - b.X, a.Y - b.Y, a.Z - b.Z); }
        public static V3 operator -(V3 a) { return new V3(-a.X, -a.Y, -a.Z); }
        public static V3 operator *(V3 a, double s) { return new V3(a.X * s, a.Y * s, a.Z * s); }
        public static V3 operator *(double s, V3 a) { return new V3(a.X * s, a.Y * s, a.Z * s); }

        public static double Dot(V3 a, V3 b) { return a.X * b.X + a.Y * b.Y + a.Z * b.Z; }

        public static V3 Cross(V3 a, V3 b)
        {
            return new V3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
        }

        public double Length { get { return Math.Sqrt(Dot(this, this)); } }

        public V3 Normalized()
        {
            double l = Length;
            return l > 0 ? this * (1.0 / l) : this;
        }
    }

    // What one ray measures at its hit.
    public struct Hit
    {
        public bool Found;
        public int Panel;
        public double T;                // distance along the ray
        public double U, V;             // the place on the panel
        public V3 P;                    // the point
        public V3 N;                    // the top normal, unit length
        public double E, F, G;          // first fundamental form
        public double L, M, Nc;         // second fundamental form (Nc is the N of the form)
        public double K, H;             // Gaussian curvature and mean curvature
        public double K1, K2;           // principal curvatures, K1 >= K2
        public double KappaU, KappaV;   // normal curvatures along u and along v (the website averages these)
        public double Area;             // |Pv x Pu|: the area of one (u, v) unit square at this point
        public bool FacesCamera;        // the top points toward the camera
    }

    // The bicubic patch: 4 x 4 control points, Q[i, j] with i along u and j along v.
    public static class Patch
    {
        public const double LeafFraction = 1e-3;   // a piece this small (relative to the patch) is searched by Newton
        public const int MaxDepth = 14;            // and so is any piece at this depth

        // A point of the patch with its first and second derivatives.
        public struct Derivs
        {
            public V3 P, Pu, Pv, Puu, Puv, Pvv;
        }

        // The 4 cubic Bernstein values at t, and their first and second derivatives.
        static void Basis(double t, double[] b, double[] d1, double[] d2)
        {
            double s = 1 - t;
            b[0] = s * s * s; b[1] = 3 * t * s * s; b[2] = 3 * t * t * s; b[3] = t * t * t;
            d1[0] = -3 * s * s; d1[1] = 3 * s * s - 6 * t * s; d1[2] = 6 * t * s - 3 * t * t; d1[3] = 3 * t * t;
            d2[0] = 6 * s; d2[1] = 18 * t - 12; d2[2] = 6 - 18 * t; d2[3] = 6 * t;
        }

        // Scratch buffers, reused by every call (the viewer runs on one thread).
        static readonly double[] bu = new double[4], bu1 = new double[4], bu2 = new double[4];
        static readonly double[] bv = new double[4], bv1 = new double[4], bv2 = new double[4];

        // The point and its derivatives at (u, v).
        public static Derivs Evaluate(V3[,] q, double u, double v)
        {
            Basis(u, bu, bu1, bu2);
            Basis(v, bv, bv1, bv2);
            var d = new Derivs();
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                {
                    V3 c = q[i, j];
                    d.P += c * (bu[i] * bv[j]);
                    d.Pu += c * (bu1[i] * bv[j]);
                    d.Pv += c * (bu[i] * bv1[j]);
                    d.Puu += c * (bu2[i] * bv[j]);
                    d.Puv += c * (bu1[i] * bv1[j]);
                    d.Pvv += c * (bu[i] * bv2[j]);
                }
            return d;
        }

        // The box of the control points. The patch lies inside it (the convex hull property).
        public static void Bounds(V3[,] q, out V3 lo, out V3 hi)
        {
            lo = q[0, 0];
            hi = q[0, 0];
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                {
                    V3 c = q[i, j];
                    lo = new V3(Math.Min(lo.X, c.X), Math.Min(lo.Y, c.Y), Math.Min(lo.Z, c.Z));
                    hi = new V3(Math.Max(hi.X, c.X), Math.Max(hi.Y, c.Y), Math.Max(hi.Z, c.Z));
                }
        }

        // Does the ray o + t d, for t from 0 to tMax, pass through the box lo..hi?
        public static bool BoxHit(V3 lo, V3 hi, V3 o, V3 d, double tMax)
        {
            double t0 = 0, t1 = tMax;
            return Slab(lo.X, hi.X, o.X, d.X, ref t0, ref t1)
                && Slab(lo.Y, hi.Y, o.Y, d.Y, ref t0, ref t1)
                && Slab(lo.Z, hi.Z, o.Z, d.Z, ref t0, ref t1);
        }

        static bool Slab(double lo, double hi, double o, double d, ref double t0, ref double t1)
        {
            const double pad = 1e-9;
            lo -= pad;
            hi += pad;
            if (Math.Abs(d) < 1e-300) return o >= lo && o <= hi;
            double a = (lo - o) / d, b = (hi - o) / d;
            if (a > b) { double s = a; a = b; b = s; }
            t0 = Math.Max(t0, a);
            t1 = Math.Min(t1, b);
            return t0 <= t1;
        }

        // The control points of the two halves of a cubic, split at its middle (de Casteljau).
        static void SplitCubic(V3 p0, V3 p1, V3 p2, V3 p3, V3[] lo, V3[] hi)
        {
            V3 q0 = (p0 + p1) * 0.5, q1 = (p1 + p2) * 0.5, q2 = (p2 + p3) * 0.5;
            V3 r0 = (q0 + q1) * 0.5, r1 = (q1 + q2) * 0.5;
            V3 s = (r0 + r1) * 0.5;
            lo[0] = p0; lo[1] = q0; lo[2] = r0; lo[3] = s;
            hi[0] = s; hi[1] = r1; hi[2] = q2; hi[3] = p3;
        }

        // The net split at u = 1/2: lo covers u from 0 to 1/2, hi covers 1/2 to 1.
        public static void SplitU(V3[,] q, out V3[,] lo, out V3[,] hi)
        {
            lo = new V3[4, 4];
            hi = new V3[4, 4];
            var a = new V3[4];
            var b = new V3[4];
            for (int j = 0; j < 4; j++)
            {
                SplitCubic(q[0, j], q[1, j], q[2, j], q[3, j], a, b);
                for (int i = 0; i < 4; i++) { lo[i, j] = a[i]; hi[i, j] = b[i]; }
            }
        }

        // The net split at v = 1/2: lo covers v from 0 to 1/2, hi covers 1/2 to 1.
        public static void SplitV(V3[,] q, out V3[,] lo, out V3[,] hi)
        {
            lo = new V3[4, 4];
            hi = new V3[4, 4];
            var a = new V3[4];
            var b = new V3[4];
            for (int i = 0; i < 4; i++)
            {
                SplitCubic(q[i, 0], q[i, 1], q[i, 2], q[i, 3], a, b);
                for (int j = 0; j < 4; j++) { lo[i, j] = a[j]; hi[i, j] = b[j]; }
            }
        }

        // Newton on (u, v). The point P(u, v), seen across the ray, must lie on the ray: the two equations are the parts of
        // P - O that are perpendicular to the unit direction d. True when it converges on the surface, with the residual tiny.
        public static bool RefineOnRay(V3[,] q, V3 o, V3 d, ref double u, ref double v)
        {
            for (int it = 0; it < 40; it++)
            {
                Derivs x = Evaluate(q, u, v);
                V3 r = x.P - o;
                V3 f = r - d * V3.Dot(r, d);
                V3 a = x.Pu - d * V3.Dot(x.Pu, d);
                V3 b = x.Pv - d * V3.Dot(x.Pv, d);
                double aa = V3.Dot(a, a), ab = V3.Dot(a, b), bb = V3.Dot(b, b);
                double det = aa * bb - ab * ab;
                if (!(Math.Abs(det) > 1e-300)) return false;
                double ga = -V3.Dot(a, f), gb = -V3.Dot(b, f);
                double du = (bb * ga - ab * gb) / det;
                double dv = (aa * gb - ab * ga) / det;
                u += du;
                v += dv;
                if (!(Math.Abs(u) < 10 && Math.Abs(v) < 10)) return false;
                if (Math.Abs(du) + Math.Abs(dv) < 1e-14) break;
            }
            Derivs y = Evaluate(q, u, v);
            V3 e = y.P - o;
            e = e - d * V3.Dot(e, d);
            return e.Length <= 1e-10 * Math.Max(1.0, y.P.Length);
        }

        struct Piece
        {
            public V3[,] Net;
            public double U0, U1, V0, V1;
            public int Depth;
        }

        // The nearest hit of one patch, with t no more than tMax. The patch is cut into pieces (a quadtree, by de Casteljau),
        // and every piece the ray passes through is looked at. A piece that is small enough is searched by Newton, from its
        // middle, on the exact patch. Returns false when the ray misses the patch.
        public static bool NearestHit(V3[,] q, double diagonal, V3 o, V3 d, double tMax, out double tOut, out double uOut, out double vOut)
        {
            tOut = double.PositiveInfinity;
            uOut = 0;
            vOut = 0;
            bool found = false;
            var stack = new Stack<Piece>();
            stack.Push(new Piece { Net = q, U0 = 0, U1 = 1, V0 = 0, V1 = 1, Depth = 0 });
            while (stack.Count > 0)
            {
                Piece pc = stack.Pop();
                V3 lo, hi;
                Bounds(pc.Net, out lo, out hi);
                if (!BoxHit(lo, hi, o, d, Math.Min(tMax, tOut))) continue;

                if ((hi - lo).Length <= LeafFraction * diagonal || pc.Depth >= MaxDepth)
                {
                    double u = 0.5 * (pc.U0 + pc.U1), v = 0.5 * (pc.V0 + pc.V1);
                    if (!RefineOnRay(q, o, d, ref u, ref v)) continue;
                    if (u < -1e-9 || u > 1 + 1e-9 || v < -1e-9 || v > 1 + 1e-9) continue;
                    double t = V3.Dot(Evaluate(q, u, v).P - o, d);
                    if (t > 1e-9 && t <= tMax && t < tOut)
                    {
                        tOut = t;
                        uOut = u;
                        vOut = v;
                        found = true;
                    }
                    continue;
                }

                double um = 0.5 * (pc.U0 + pc.U1), vm = 0.5 * (pc.V0 + pc.V1);
                V3[,] uLo, uHi, ll, lh, hl, hh;
                SplitU(pc.Net, out uLo, out uHi);
                SplitV(uLo, out ll, out lh);
                SplitV(uHi, out hl, out hh);
                stack.Push(new Piece { Net = ll, U0 = pc.U0, U1 = um, V0 = pc.V0, V1 = vm, Depth = pc.Depth + 1 });
                stack.Push(new Piece { Net = lh, U0 = pc.U0, U1 = um, V0 = vm, V1 = pc.V1, Depth = pc.Depth + 1 });
                stack.Push(new Piece { Net = hl, U0 = um, U1 = pc.U1, V0 = pc.V0, V1 = vm, Depth = pc.Depth + 1 });
                stack.Push(new Piece { Net = hh, U0 = um, U1 = pc.U1, V0 = vm, V1 = pc.V1, Depth = pc.Depth + 1 });
            }
            return found;
        }

        // Everything measured at (u, v) of the patch, for a ray seen from eye. flip turns the top round.
        public static Hit MeasureAt(V3[,] q, double u, double v, bool flip, V3 eye)
        {
            Derivs x = Evaluate(q, u, v);
            V3 top = V3.Cross(x.Pv, x.Pu);
            double area = top.Length;
            var h = new Hit { Found = true, U = u, V = v, P = x.P, Area = area };
            if (!(area > 1e-300))
            {
                h.Found = false;   // no normal here: the parameters are degenerate
                return h;
            }
            V3 n = (flip ? -top : top) * (1.0 / area);
            double E = V3.Dot(x.Pu, x.Pu), F = V3.Dot(x.Pu, x.Pv), G = V3.Dot(x.Pv, x.Pv);
            double L = V3.Dot(x.Puu, n), M = V3.Dot(x.Puv, n), N = V3.Dot(x.Pvv, n);
            double det = E * G - F * F;   // equals area squared
            h.N = n;
            h.E = E;
            h.F = F;
            h.G = G;
            h.L = L;
            h.M = M;
            h.Nc = N;
            h.K = (L * N - M * M) / det;
            h.H = (E * N - 2 * F * M + G * L) / (2 * det);
            double root = Math.Sqrt(Math.Max(h.H * h.H - h.K, 0));
            h.K1 = h.H + root;
            h.K2 = h.H - root;
            h.KappaU = E > 0 ? L / E : 0;
            h.KappaV = G > 0 ? N / G : 0;
            h.FacesCamera = V3.Dot(n, eye - x.P) > 0;
            return h;
        }
    }

    // Measures added up over rays (or averaged, when multiplied by a factor).
    public struct Measures
    {
        public double Depth, K, H, K1, K2, KappaU, KappaV, Area;

        public void Add(Hit h)
        {
            Depth += h.T;
            K += h.K;
            H += h.H;
            K1 += h.K1;
            K2 += h.K2;
            KappaU += h.KappaU;
            KappaV += h.KappaV;
            Area += h.Area;
        }

        public static Measures operator *(Measures m, double s)
        {
            return new Measures
            {
                Depth = m.Depth * s, K = m.K * s, H = m.H * s, K1 = m.K1 * s, K2 = m.K2 * s,
                KappaU = m.KappaU * s, KappaV = m.KappaV * s, Area = m.Area * s
            };
        }
    }

    // A pinhole camera with the viewer's convention: eye, target, up, vertical field of view and aspect (width / height).
    public struct Camera
    {
        public V3 Position, Forward, Right, Up;
        public double TanHalfY, Aspect;

        public static Camera LookAt(V3 eye, V3 target, V3 up, double fovYDegrees, double aspect)
        {
            var c = new Camera();
            c.Position = eye;
            c.Forward = (target - eye).Normalized();
            c.Right = V3.Cross(c.Forward, up).Normalized();
            c.Up = V3.Cross(c.Right, c.Forward);
            c.TanHalfY = Math.Tan(fovYDegrees * Math.PI / 360.0);
            c.Aspect = aspect;
            return c;
        }

        // The unit direction of the ray through the image point (fx, fy), in pixels from the top-left corner.
        public V3 RayDirection(double fx, double fy, int width, int height)
        {
            double ndcX = 2 * fx / width - 1, ndcY = 1 - 2 * fy / height;
            return (Forward + Right * (ndcX * TanHalfY * Aspect) + Up * (ndcY * TanHalfY)).Normalized();
        }

        // The image position of a point, in pixels. False when the point is behind the camera.
        public bool Project(V3 x, int width, int height, out double fx, out double fy)
        {
            V3 d = x - Position;
            double z = V3.Dot(d, Forward);
            fx = 0;
            fy = 0;
            if (z <= 0) return false;
            double ndcX = V3.Dot(d, Right) / z / (TanHalfY * Aspect);
            double ndcY = V3.Dot(d, Up) / z / TanHalfY;
            fx = (ndcX + 1) * width / 2;
            fy = (1 - ndcY) * height / 2;
            return true;
        }
    }

    // The coverage and the measures of every pixel.
    public sealed class Frame
    {
        public readonly int Width, Height;
        public readonly double[] Coverage;     // the share of the pixel's sub-rays that hit the surface
        public readonly Measures[] Blended;    // the measures, averaged over the sub-rays and multiplied by the coverage

        public Frame(int width, int height)
        {
            Width = width;
            Height = height;
            Coverage = new double[width * height];
            Blended = new Measures[width * height];
        }

        public void Set(int x, int y, double coverage, Measures blended)
        {
            int i = y * Width + x;
            Coverage[i] = coverage;
            Blended[i] = blended;
        }

        // The measures over the covered part of the pixel alone (no fade into the background).
        public Measures Covered(int x, int y)
        {
            int i = y * Width + x;
            return Coverage[i] > 0 ? Blended[i] * (1.0 / Coverage[i]) : new Measures();
        }
    }

    // A surface as a set of patches, and the rays cast into it.
    public sealed class RayTracer
    {
        readonly V3[][,] nets;
        readonly V3[] lo, hi;
        readonly double[] diagonal;
        public readonly bool FlipNormals;   // the top is turned round, as the surface's flipNormals does

        public RayTracer(V3[][,] nets, bool flipNormals)
        {
            this.nets = nets;
            FlipNormals = flipNormals;
            lo = new V3[nets.Length];
            hi = new V3[nets.Length];
            diagonal = new double[nets.Length];
            for (int p = 0; p < nets.Length; p++)
            {
                Patch.Bounds(nets[p], out lo[p], out hi[p]);
                diagonal[p] = (hi[p] - lo[p]).Length;
            }
        }

        public int PatchCount { get { return nets.Length; } }

        // The nearest hit of one ray from o along the unit direction d, over all patches.
        public Hit Cast(V3 o, V3 d)
        {
            var best = new Hit();
            double tBest = double.PositiveInfinity;
            for (int p = 0; p < nets.Length; p++)
            {
                if (!Patch.BoxHit(lo[p], hi[p], o, d, tBest)) continue;
                double t, u, v;
                if (!Patch.NearestHit(nets[p], diagonal[p], o, d, tBest, out t, out u, out v)) continue;
                Hit h = Patch.MeasureAt(nets[p], u, v, FlipNormals, o);
                if (!h.Found) continue;
                h.Panel = p;
                h.T = t;
                best = h;
                tBest = t;
            }
            return best;
        }

        // One value per pixel. Each pixel has samplesPerEdge x samplesPerEdge sub-rays, spread evenly over it: the
        // coverage is the share that hit, and the measures are their average multiplied by that share.
        public Frame Render(Camera cam, int width, int height, int samplesPerEdge)
        {
            var frame = new Frame(width, height);
            int s = Math.Max(1, samplesPerEdge);
            double inv = 1.0 / (s * s);
            for (int y = 0; y < height; y++)
                for (int x = 0; x < width; x++)
                {
                    double hits = 0;
                    var sum = new Measures();
                    for (int j = 0; j < s; j++)
                        for (int i = 0; i < s; i++)
                        {
                            V3 dir = cam.RayDirection(x + (i + 0.5) / s, y + (j + 0.5) / s, width, height);
                            Hit h = Cast(cam.Position, dir);
                            if (!h.Found) continue;
                            hits++;
                            sum.Add(h);
                        }
                    frame.Set(x, y, hits * inv, sum * inv);
                }
            return frame;
        }
    }
}
