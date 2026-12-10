using System;
using System.Collections.Generic;
using UnityEngine;

// Control points and panels. Every point stores its own position and its tangents along x (tu) and z (tv).
// A panel is an axis-aligned rectangle between 4 points, stored as 4 indices: c00, c10, c01, c11
// (c00 = min x, min z; c10 = max x, min z; c01 = min x, max z; c11 = max x, max z).
// Every panel uses the same axes (u = +x, v = +z), so a stored tangent means the same thing in every panel,
// and two panels that share an edge read the same tangents there (C1, which includes G1).
// Moving one point changes only the panels that use it.
public class Surface_3D_NURBS_22 : MonoBehaviour
{
    public Vector3[] pos = new Vector3[0];
    public Vector3[] tu = new Vector3[0];
    public Vector3[] tv = new Vector3[0];
    public Vector3[] tuv = new Vector3[0];
    // 4 point indices per panel: c00, c10, c01, c11
    public int[] panels = new int[0];

    // Where each panel corner takes its two tangents from (4 entries per panel, in corner order).
    // src: 0 = the point's tu, 1 = the point's tv, 2 = the panel's own edge at that corner.
    // k: a signed scale. Across a side linked to a neighbour, the corners take the neighbour's tangent across
    // that side, turned so the surface continues across, and scaled by the ratio of the panels' sizes.
    public int[] srcU = new int[0];
    public int[] srcV = new int[0];
    public float[] kU = new float[0];
    public float[] kV = new float[0];

    // Scene and Inspector state
    public int[] selection = new int[0];   // up to 4 points, in click order
    public int handleIndex;                // the point the Scene handle moves
    public int handleMode;                 // 0 = position, 1 = tangent u, 2 = tangent v

    const float Eps = 1e-4f;

    public int PanelCount { get { return panels.Length / 4; } }

    public bool IsValid
    {
        get
        {
            return pos.Length >= 4 && tu.Length == pos.Length && tv.Length == pos.Length
                && tuv.Length == pos.Length && panels.Length % 4 == 0;
        }
    }

    // One panel: 4 points, side = size.
    public void ResetOnePanel(float size)
    {
        pos = new Vector3[] { Vector3.zero, new Vector3(size, 0f, 0f), new Vector3(0f, 0f, size), new Vector3(size, 0f, size) };
        tu = new Vector3[4];
        tv = new Vector3[4];
        tuv = new Vector3[4];
        for (int k = 0; k < 4; k++)
        {
            tu[k] = new Vector3(size, 0f, 0f);
            tv[k] = new Vector3(0f, 0f, size);
            tuv[k] = Vector3.zero;
        }
        panels = new int[] { 0, 1, 2, 3 };
        srcU = new int[] { 0, 0, 0, 0 };
        srcV = new int[] { 1, 1, 1, 1 };
        kU = new float[] { 1f, 1f, 1f, 1f };
        kV = new float[] { 1f, 1f, 1f, 1f };
        selection = new int[0];
        handleIndex = 0;
        offsets = new Vector3[0];
        flipNormals = false;
    }

    public bool IsUsed(int idx)
    {
        for (int k = 0; k < panels.Length; k++)
            if (panels[k] == idx) return true;
        return false;
    }

    // Scene click: adds the point to the selection, or removes it if it is already there.
    public bool ToggleSelected(int idx)
    {
        int at = Array.IndexOf(selection, idx);
        if (at >= 0)
        {
            int[] next = new int[selection.Length - 1];
            for (int i = 0, j = 0; i < selection.Length; i++)
                if (i != at) next[j++] = selection[i];
            selection = next;
            return true;
        }
        if (selection.Length >= 4) return false;
        Array.Resize(ref selection, selection.Length + 1);
        selection[selection.Length - 1] = idx;
        handleIndex = idx;
        return true;
    }

    public void ClearSelection()
    {
        selection = new int[0];
    }

    // Each point is an axis frame: tu and tv are its two directions (with their lengths), tuv its twist.
    // Moving a point keeps its frame. FitAxes sets the frame once from the edges of the point's own panels:
    // tu = average edge along x through the point, tv = average edge along z, tuv = average panel twist.
    // On an interior point this is the slope between its neighbours. Only this point's data changes,
    // so only the panels that use it change. Later moves of the neighbours do not change it.
    public bool FitAxes(int idx)
    {
        if (!IsValid || idx < 0 || idx >= pos.Length) return false;
        EnsureMap();
        Vector3 su = Vector3.zero, sv = Vector3.zero, sw = Vector3.zero;
        int nu = 0, nv = 0, nw = 0;
        for (int p = 0; p < PanelCount; p++)
        {
            Vector3[] P = CornerPos(p);
            for (int k = 0; k < 4; k++)
            {
                int i = 4 * p + k;
                if (panels[i] != idx) continue;
                // each corner adds its edges to the axis it reads, undoing its sign and scale
                if (srcU[i] < 2 && Math.Abs(kU[i]) > 1e-6f)
                {
                    Vector3 e = EdgeU(P, k) * (1f / kU[i]);
                    if (srcU[i] == 0) { su += e; nu++; } else { sv += e; nv++; }
                }
                if (srcV[i] < 2 && Math.Abs(kV[i]) > 1e-6f)
                {
                    Vector3 e = EdgeV(P, k) * (1f / kV[i]);
                    if (srcV[i] == 0) { su += e; nu++; } else { sv += e; nv++; }
                }
                if (srcU[i] < 2 && srcV[i] < 2 && Math.Abs(kU[i] * kV[i]) > 1e-9f)
                {
                    sw += (P[3] - P[1] - P[2] + P[0]) * (1f / (kU[i] * kV[i]));
                    nw++;
                }
            }
        }
        if (nu > 0) tu[idx] = su * (1f / nu);
        if (nv > 0) tv[idx] = sv * (1f / nv);
        if (nw > 0) tuv[idx] = sw * (1f / nw);
        return nu + nv > 0;
    }

    // ---- corner tangents ------------------------------------------------------------------------

    // Older data has no corner tangents yet: every corner then reads tu and tv as they are.
    void EnsureMap()
    {
        int n = panels.Length;
        if (srcU != null && srcV != null && kU != null && kV != null
            && srcU.Length == n && srcV.Length == n && kU.Length == n && kV.Length == n) return;
        srcU = new int[n];
        srcV = new int[n];
        kU = new float[n];
        kV = new float[n];
        for (int i = 0; i < n; i++) { srcU[i] = 0; srcV[i] = 1; kU[i] = 1f; kV[i] = 1f; }
    }

    Vector3[] CornerPos(int p)
    {
        return new Vector3[] { pos[panels[4 * p]], pos[panels[4 * p + 1]], pos[panels[4 * p + 2]], pos[panels[4 * p + 3]] };
    }

    // the panel edge along u (or v) through corner k; P = c00, c10, c01, c11
    static Vector3 EdgeU(Vector3[] P, int k) { return k < 2 ? P[1] - P[0] : P[3] - P[2]; }
    static Vector3 EdgeV(Vector3[] P, int k) { return (k == 0 || k == 2) ? P[2] - P[0] : P[3] - P[1]; }

    Vector3 CornerTangent(int idx, int src, float k, Vector3 ownEdge)
    {
        if (src == 2) return ownEdge;
        return (src == 0 ? tu[idx] : tv[idx]) * k;
    }

    // The Hermite data of panel p, from its corners' tangents.
    public Vector3[,] PanelHermite(int p)
    {
        EnsureMap();
        Vector3[] P = CornerPos(p);
        Vector3[] U = new Vector3[4], V = new Vector3[4], W = new Vector3[4];
        for (int k = 0; k < 4; k++)
        {
            int i = 4 * p + k, idx = panels[i];
            U[k] = CornerTangent(idx, srcU[i], kU[i], EdgeU(P, k));
            V[k] = CornerTangent(idx, srcV[i], kV[i], EdgeV(P, k));
            W[k] = (srcU[i] < 2 && srcV[i] < 2) ? tuv[idx] * (kU[i] * kV[i]) : Vector3.zero;
        }
        Vector3[,] H = new Vector3[4, 4];
        H[0, 0] = P[0]; H[1, 0] = P[1]; H[0, 1] = P[2]; H[1, 1] = P[3];
        H[2, 0] = U[0]; H[3, 0] = U[1]; H[2, 1] = U[2]; H[3, 1] = U[3];
        H[0, 2] = V[0]; H[1, 2] = V[1]; H[0, 3] = V[2]; H[1, 3] = V[3];
        H[2, 2] = W[0]; H[3, 2] = W[1]; H[2, 3] = W[2]; H[3, 3] = W[3];
        return H;
    }

    // The mesh of all panels.
    public void BuildMeshArrays(int n, out Vector3[] verts, out Vector3[] norms, out int[] tris)
    {
        Vector3[][,] nets = new Vector3[PanelCount][,];
        for (int p = 0; p < PanelCount; p++) nets[p] = PanelNetOf(p);
        PanelNet.BuildArraysFromBezier(nets, n, out verts, out norms, out tris);
        if (flipNormals)
        {
            // the top is turned round: negate the normals and reverse each triangle, so the two still agree
            for (int i = 0; i < norms.Length; i++) norms[i] = norms[i] * -1f;
            for (int t = 0; t + 2 < tris.Length; t += 3)
            {
                int swap = tris[t + 1];
                tris[t + 1] = tris[t + 2];
                tris[t + 2] = swap;
            }
        }
    }

    // Works out where the 4 corner tangents of a new panel come from (corners c00, c10, c01, c11).
    // Across a side that an existing panel already has, a corner takes that panel's tangent across the side.
    // Otherwise it takes the point's axis closest to its edge. A point no panel uses yet gets its axes from
    // this panel (setAxes). Returns how many corner tangents fall back to the panel's own edge (not smooth).
    int MapCorners(int[] corner, out int[] sU, out int[] sV, out float[] fU, out float[] fV, out bool[] setAxes)
    {
        EnsureMap();
        sU = new int[4]; sV = new int[4]; fU = new float[4]; fV = new float[4]; setAxes = new bool[4];
        Vector3[] P = { pos[corner[0]], pos[corner[1]], pos[corner[2]], pos[corner[3]] };
        int rough = 0;
        for (int k = 0; k < 4; k++)
        {
            int idx = corner[k];
            if (!IsUsed(idx))
            {
                setAxes[k] = true;
                sU[k] = 0; fU[k] = 1f;
                sV[k] = 1; fV[k] = 1f;
                continue;
            }
            // The u tangent runs ALONG the side to c[k ^ 1] and ACROSS the side to c[k ^ 2].
            // 1. along a shared side it must be exactly the neighbour's tangent there, or the two edges split (G0)
            // 2. otherwise, across a shared side it takes the neighbour's tangent, turned and scaled (G1)
            // 3. otherwise the point's own axis closest to the edge
            float uInto = (k & 1) == 0 ? 1f : -1f;
            bool uAlong = AlongFromNeighbour(idx, corner[k ^ 1], uInto, out sU[k], out fU[k]);
            bool uLinked = uAlong || FromNeighbour(idx, corner[k ^ 2], EdgeU(P, k), uInto, out sU[k], out fU[k]);
            if (!uLinked) BestAxis(idx, EdgeU(P, k), out sU[k], out fU[k]);

            // the v tangent runs along the side to c[k ^ 2] and across the side to c[k ^ 1]
            float vInto = k < 2 ? 1f : -1f;
            bool vAlong = AlongFromNeighbour(idx, corner[k ^ 2], vInto, out sV[k], out fV[k]);
            bool vLinked = vAlong || FromNeighbour(idx, corner[k ^ 1], EdgeV(P, k), vInto, out sV[k], out fV[k]);
            if (!vLinked) BestAxis(idx, EdgeV(P, k), out sV[k], out fV[k]);

            // both tangents on the same axis would pinch the corner (3 panels meeting in 3 directions):
            // the one that closes a shared edge stays; the other follows the panel's own edge.
            // If both close shared edges, both stay: the corner pinches but the surface has no crack.
            if (sU[k] < 2 && sU[k] == sV[k] && !(uAlong && vAlong))
            {
                bool changeU;
                if (vAlong) changeU = true;
                else if (uAlong) changeU = false;
                else changeU = !uLinked && vLinked;
                if (changeU) { sU[k] = 2; fU[k] = 1f; }
                else { sV[k] = 2; fV[k] = 1f; }
            }
            if (sU[k] == 2) rough++;
            if (sV[k] == 2) rough++;
        }
        return rough;
    }

    // If an existing panel has the side (idx, other), take its tangent across that side at idx: turned so the
    // surface continues across (what leaves the neighbour enters this panel), and scaled by the ratio of the
    // two panels' sizes across the side. into = +1 when this panel's parameter grows into it from that side.
    bool FromNeighbour(int idx, int other, Vector3 myAcross, float into, out int src, out float k)
    {
        src = 2;
        k = 1f;
        for (int p = 0; p < PanelCount; p++)
        {
            int b = 4 * p, m = -1, mo = -1;
            for (int q = 0; q < 4; q++)
            {
                if (panels[b + q] == idx) m = q;
                if (panels[b + q] == other) mo = q;
            }
            if (m < 0 || mo < 0) continue;

            Vector3[] P = CornerPos(p);
            int nSrc;
            float nK, outward;
            Vector3 nAcross;
            if ((m ^ 2) == mo)          // their left or right side: u is across it
            {
                nSrc = srcU[b + m];
                nK = kU[b + m];
                outward = (m & 1) == 1 ? 1f : -1f;
                nAcross = EdgeU(P, m);
            }
            else if ((m ^ 1) == mo)     // their bottom or top side: v is across it
            {
                nSrc = srcV[b + m];
                nK = kV[b + m];
                outward = m >= 2 ? 1f : -1f;
                nAcross = EdgeV(P, m);
            }
            else continue;              // a diagonal, not a side

            if (nSrc == 2) return false;  // the neighbour follows its own edge there: nothing to carry across
            float ratio = PanelNet.Length(myAcross) / Math.Max(1e-6f, PanelNet.Length(nAcross));
            src = nSrc;
            k = into * outward * nK * ratio;
            return true;
        }
        return false;
    }

    // If an existing panel has the side (idx, other), take its tangent ALONG that side at idx, exactly (same
    // axis, same size), so both panels draw the same edge curve. mySign = +1 when this panel's parameter grows
    // from idx toward other along the side.
    bool AlongFromNeighbour(int idx, int other, float mySign, out int src, out float k)
    {
        src = 2;
        k = 1f;
        for (int p = 0; p < PanelCount; p++)
        {
            int b = 4 * p, m = -1, mo = -1;
            for (int q = 0; q < 4; q++)
            {
                if (panels[b + q] == idx) m = q;
                if (panels[b + q] == other) mo = q;
            }
            if (m < 0 || mo < 0) continue;

            int nSrc;
            float nK, nSign;
            if ((m ^ 1) == mo)          // the side runs along their u
            {
                nSrc = srcU[b + m];
                nK = kU[b + m];
                nSign = (mo & 1) > (m & 1) ? 1f : -1f;
            }
            else if ((m ^ 2) == mo)     // the side runs along their v
            {
                nSrc = srcV[b + m];
                nK = kV[b + m];
                nSign = mo > m ? 1f : -1f;
            }
            else continue;              // a diagonal, not a side

            src = nSrc;
            k = nSrc == 2 ? 1f : mySign * nSign * nK;
            return true;
        }
        return false;
    }

    // Recomputes the corner tangents of every panel, in the order the panels were added, with the current
    // rules. Points and axes do not change. Use it on panels made before a rule changed (then Fit axes).
    public void RelinkPanels()
    {
        if (!IsValid) return;
        int[] all = panels;
        panels = new int[0];
        srcU = new int[0];
        srcV = new int[0];
        kU = new float[0];
        kV = new float[0];
        for (int p = 0; p < all.Length / 4; p++)
        {
            int[] c = { all[4 * p], all[4 * p + 1], all[4 * p + 2], all[4 * p + 3] };
            MapCorners(c, out int[] sU, out int[] sV, out float[] fU, out float[] fV, out bool[] setAxes);
            int old = panels.Length;
            Array.Resize(ref panels, old + 4);
            Array.Resize(ref srcU, old + 4);
            Array.Resize(ref srcV, old + 4);
            Array.Resize(ref kU, old + 4);
            Array.Resize(ref kV, old + 4);
            for (int s = 0; s < 4; s++)
            {
                panels[old + s] = c[s];
                srcU[old + s] = sU[s];
                srcV[old + s] = sV[s];
                kU[old + s] = fU[s];
                kV[old + s] = fV[s];
            }
        }
    }

    // No neighbour on that side: the point's axis closest to the edge (with its sign), or the panel's own edge.
    void BestAxis(int idx, Vector3 edge, out int src, out float k)
    {
        src = 2;
        k = 1f;
        float le = PanelNet.Length(edge);
        if (le < 1e-9f) return;
        float best = 0.7f;
        for (int a = 0; a < 2; a++)
        {
            Vector3 ax = a == 0 ? tu[idx] : tv[idx];
            float la = PanelNet.Length(ax);
            if (la < 1e-9f) continue;
            float cos = PanelNet.Dot(ax, edge) / (la * le);
            if (Math.Abs(cos) > best)
            {
                best = Math.Abs(cos);
                src = a;
                k = cos > 0f ? 1f : -1f;
            }
        }
    }

    // how many panels have the side (a, b)
    int SideCount(int a, int b)
    {
        int c = 0;
        for (int p = 0; p < PanelCount; p++)
        {
            int a00 = panels[4 * p], a10 = panels[4 * p + 1], a01 = panels[4 * p + 2], a11 = panels[4 * p + 3];
            if (SamePair(a, b, a00, a10) || SamePair(a, b, a10, a11) || SamePair(a, b, a11, a01) || SamePair(a, b, a01, a00))
                c++;
        }
        return c;
    }

    // +1 for each panel that walks the side b -> a (the opposite way: its top side is our top side),
    // -1 for each that walks it a -> b. A panel walks its corners c00 -> c10 -> c11 -> c01.
    int SideWalk(int a, int b)
    {
        int r = 0;
        for (int p = 0; p < PanelCount; p++)
        {
            int[] cyc = { panels[4 * p], panels[4 * p + 1], panels[4 * p + 3], panels[4 * p + 2] };
            for (int e = 0; e < 4; e++)
            {
                int x = cyc[e], y = cyc[(e + 1) % 4];
                if (x == b && y == a) r++;
                else if (x == a && y == b) r--;
            }
        }
        return r;
    }

    // Fits the selected points (the handle point and the selection).
    public int FitSelectedAxes()
    {
        int n = 0;
        if (FitAxes(handleIndex)) n++;
        for (int k = 0; k < selection.Length; k++)
            if (selection[k] != handleIndex && FitAxes(selection[k])) n++;
        return n;
    }

    // Fits every point. Each fit reads only positions, so the order does not matter.
    public void FitAllAxes()
    {
        for (int i = 0; i < pos.Length; i++) FitAxes(i);
    }

    // ---- G2 -----------------------------------------------------------------------------------
    //
    // Each panel is a 4 x 4 Bezier net. Its 4 corners come from the control points, as before. Its other 12 points
    // are the panel's Hermite net plus an offset, stored per panel (12 offsets). So moving a control point still
    // changes only the panels that use it. Across each shared side, for each of its 4 points along the side
    // (e = the edge point, a1, a2 = the panel's two rows in from the side, b1, b2 = the neighbour's):
    //   G0:  the two edges are the same points
    //   G1:  (b1 - e) = -alpha (a1 - e)
    //   G2:  (b2 - 2 b1 + e) = beta (e - 2 a1 + a2), with beta = alpha squared
    // alpha = the ratio of the two panels' sizes across the side.
    // FitForG2 solves all offsets together by least squares, with a small pull toward zero offset (the Hermite
    // surface). Below a pull of 0.5 the surface spikes, so the pull is fixed at 0.5.
    // Moving a control point later keeps the offsets; press Fit for G2 again to refresh them.

    public Vector3[] offsets = new Vector3[0];   // 12 per panel: the non-corner points of its net, in InnerIdx order

    const double G2Pull = 0.5;
    const double WeightG0 = 100.0, WeightG1 = 10.0, WeightG2 = 1.0;

    static readonly int[] GI = { 0, 3, 0, 3 }, GJ = { 0, 0, 3, 3 };   // Bezier grid position of corners c00, c10, c01, c11
    static readonly int[,] InnerIdx = BuildInnerIdx();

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

    struct JoinSide
    {
        public int a, b, p, q;
        public float alpha;
    }

    // Makes sure there is one offset per inner point of every panel (new panels start at zero).
    void EnsureOffsets()
    {
        int n = 12 * PanelCount;
        if (offsets != null && offsets.Length == n) return;
        var o = new Vector3[n];
        if (offsets != null) Array.Copy(offsets, o, Math.Min(offsets.Length, n));
        offsets = o;
    }

    // The panel's 4 x 4 Bezier net: its Hermite net plus its offsets.
    public Vector3[,] PanelNetOf(int p)
    {
        EnsureOffsets();
        Vector3[,] Q = PanelNet.Bezier(PanelHermite(p));
        for (int k = 0; k < 12; k++)
            Q[InnerIdx[k, 0], InnerIdx[k, 1]] += offsets[12 * p + k];
        return Q;
    }

    // ---- panel normals ------------------------------------------------------------------------
    // One arrow per panel, at its centre, along the panel's top: the normal the mesh uses, dv x du of the panel's net.
    // The Scene view draws them when showNormals is on. An arrow is normalArrowScale times the panel's size long.
    public bool showNormals = true;
    public float normalArrowScale = 0.35f;

    // The panel's centre and unit normal (local space), and the arrow length (local units).
    public void PanelNormal(int p, out Vector3 centre, out Vector3 normal, out float length)
    {
        Vector3[,] Q = PanelNetOf(p);
        centre = PanelNet.Eval(Q, 0.5f, 0.5f);
        normal = NormalAt(Q, 0.5f, 0.5f);

        // the panel's size: the average length of its 4 edges
        float size = (PanelNet.Length(Q[3, 0] - Q[0, 0]) + PanelNet.Length(Q[3, 3] - Q[0, 3])
            + PanelNet.Length(Q[0, 3] - Q[0, 0]) + PanelNet.Length(Q[3, 3] - Q[3, 0])) * 0.25f;
        length = size * normalArrowScale;
    }

    // ---- control mesh file (JSON) and the top of a closed shape --------------------------------------
    // The control mesh is a JSON file in the Shapes folder: its points and its panels (same style as the shape files).
    // Assigning the file loads it. The top of a panel is the side its normal points to.
    public TextAsset controlMeshFile;
    public string controlMeshName = "my_mesh";   // the file name used when exporting

    // flipNormals turns every top round. A closed shape always gets its top outside (see OrientClosedShape).
    public bool flipNormals;
    [System.NonSerialized] public string orientationReport = "";

    // Loads the control mesh from a JSON file. Returns false with a message when the file does not fit.
    public bool LoadControlMesh(TextAsset asset, out string message)
    {
        if (asset == null) { message = "No control mesh file assigned."; return false; }
        ControlMeshFile data = JsonUtility.FromJson<ControlMeshFile>(asset.text);
        return LoadControlMeshData(data, out message);
    }

    // Builds the surface from control mesh data: the points, the panels, the tangents from the panels' edges,
    // then the top is oriented. The G2 offsets are dropped, so press Fit for G2 after loading.
    public bool LoadControlMeshData(ControlMeshFile data, out string message)
    {
        message = "";
        if (data == null || data.points == null || data.panels == null)
        { message = "The file needs a points list and a panels list."; return false; }
        int N = data.points.Length;
        if (N < 4 || data.panels.Length == 0)
        { message = "The file needs at least 4 points and 1 panel."; return false; }
        for (int i = 0; i < N; i++)
            if (data.points[i] == null) { message = "Point " + i + " is empty."; return false; }

        var flat = new int[4 * data.panels.Length];
        for (int p = 0; p < data.panels.Length; p++)
        {
            int[] c = data.panels[p] != null ? data.panels[p].corners : null;
            if (c == null || c.Length != 4) { message = "Panel " + p + " must list 4 corner points."; return false; }
            for (int k = 0; k < 4; k++)
            {
                if (c[k] < 0 || c[k] >= N)
                { message = "Panel " + p + " uses point " + c[k] + ", but the file has " + N + " points."; return false; }
                for (int m = 0; m < k; m++)
                    if (c[m] == c[k]) { message = "Panel " + p + " uses point " + c[k] + " twice."; return false; }
                flat[4 * p + k] = c[k];
            }
        }

        pos = new Vector3[N];
        tu = new Vector3[N];
        tv = new Vector3[N];
        tuv = new Vector3[N];
        for (int i = 0; i < N; i++)
        {
            ControlMeshPoint q = data.points[i];
            pos[i] = new Vector3(q.x, q.y, q.z);
            tu[i] = new Vector3(1f, 0f, 0f);
            tv[i] = new Vector3(0f, 0f, 1f);
            tuv[i] = Vector3.zero;
        }
        panels = flat;
        selection = new int[0];
        handleIndex = 0;
        offsets = new Vector3[0];
        flipNormals = false;
        RelinkPanels();   // the corner tangents, from the neighbours across each side
        FitAllAxes();     // the axes, from the panels' edges
        OrientClosedShape();
        message = "Loaded " + N + " points and " + PanelCount + " panels. " + orientationReport;
        return true;
    }

    // The current control mesh as file data: the points (positions) and the panels (4 corners each).
    public ControlMeshFile ToControlMeshData(string name)
    {
        var data = new ControlMeshFile
        {
            name = name,
            points = new ControlMeshPoint[pos.Length],
            panels = new ControlMeshPanel[PanelCount]
        };
        for (int i = 0; i < pos.Length; i++)
            data.points[i] = new ControlMeshPoint { name = "P" + i, x = pos[i].x, y = pos[i].y, z = pos[i].z };
        for (int p = 0; p < PanelCount; p++)
            data.panels[p] = new ControlMeshPanel { corners = CornersOf(p) };
        return data;
    }

    // The top of a panel at (u, v): dv x du of its net, not normalised. Turned round when flipNormals is set.
    Vector3 TopVector(Vector3[,] Q, float u, float v)
    {
        const float h = 1e-3f;
        Vector3 du = (PanelNet.Eval(Q, u + h, v) - PanelNet.Eval(Q, u - h, v)) * (1f / (2f * h));
        Vector3 dv = (PanelNet.Eval(Q, u, v + h) - PanelNet.Eval(Q, u, v - h)) * (1f / (2f * h));
        Vector3 n = PanelNet.Cross(dv, du);
        return flipNormals ? n * -1f : n;
    }

    // The unit top normal of a panel at (u, v).
    Vector3 NormalAt(Vector3[,] Q, float u, float v)
    {
        Vector3 n = TopVector(Q, u, v);
        float l = PanelNet.Length(n);
        return l > 1e-9f ? n * (1f / l) : new Vector3(0f, 1f, 0f);
    }

    // corners c00, c10, c01, c11 sit at these (u, v) positions
    static readonly float[] SideU = { 0f, 1f, 0f, 1f }, SideV = { 0f, 0f, 1f, 1f };

    // Which side of a seam (from corner p0 to corner p1) the panel lies on, seen from its top. Its sign: the direction
    // from the seam into the panel, against (top x seam). Two panels of a consistent surface lie on opposite sides.
    float SeamSide(int panel, int p0, int p1, Vector3 seam)
    {
        int[] c = CornersOf(panel);
        int a = Array.IndexOf(c, p0), b = Array.IndexOf(c, p1);
        float u = (SideU[a] + SideU[b]) * 0.5f, v = (SideV[a] + SideV[b]) * 0.5f;
        Vector3[,] Q = PanelNetOf(panel);
        Vector3 mid = PanelNet.Eval(Q, u, v);
        // a point just inside the panel, from the middle of the side toward the panel's centre
        Vector3 inside = PanelNet.Eval(Q, u + (0.5f - u) * 0.05f, v + (0.5f - v) * 0.05f);
        Vector3 inward = inside - mid;
        return PanelNet.Dot(inward, PanelNet.Cross(NormalAt(Q, u, v), seam));
    }

    // True when every side of every panel is shared by exactly 2 panels: no open edge.
    public bool IsClosed()
    {
        if (PanelCount == 0) return false;
        var count = new Dictionary<long, int>();
        long N = pos.Length;
        for (int p = 0; p < PanelCount; p++)
        {
            int[] ring = { panels[4 * p], panels[4 * p + 1], panels[4 * p + 3], panels[4 * p + 2] };
            for (int e = 0; e < 4; e++)
            {
                long a = ring[e], b = ring[(e + 1) % 4];
                long key = Math.Min(a, b) * N + Math.Max(a, b);
                int seen;
                count.TryGetValue(key, out seen);
                count[key] = seen + 1;
            }
        }
        foreach (int c in count.Values)
            if (c != 2) return false;
        return true;
    }

    // How many shared sides have their two panels' tops disagreeing: both panels lie on the same side of the seam.
    // (The normals alone are not enough: at a 90 degree box corner they are perpendicular.)
    public int CountReversedSeams()
    {
        int reversed = 0;
        foreach (JoinSide J in SharedSides())
        {
            Vector3 seam = pos[J.q] - pos[J.p];
            if (SeamSide(J.a, J.p, J.q, seam) * SeamSide(J.b, J.p, J.q, seam) > 0f) reversed++;
        }
        return reversed;
    }

    // The enclosed volume of the surface, from the panels' tops: positive when the tops point outward.
    public float EnclosedVolume()
    {
        const int k = 8;
        double sum = 0.0;
        for (int p = 0; p < PanelCount; p++)
        {
            Vector3[,] Q = PanelNetOf(p);
            for (int i = 0; i < k; i++)
                for (int j = 0; j < k; j++)
                {
                    float u = (i + 0.5f) / k, v = (j + 0.5f) / k;
                    sum += PanelNet.Dot(PanelNet.Eval(Q, u, v), TopVector(Q, u, v));
                }
        }
        return (float)(sum / (3.0 * k * k));
    }

    // A closed shape always gets its top outside: if its enclosed volume is negative, every top is turned round.
    // An open shape keeps the top its panels were defined with (a flat sheet faces +y).
    // The result is kept in orientationReport and returned.
    public string OrientClosedShape()
    {
        if (PanelCount == 0) { orientationReport = ""; return orientationReport; }
        if (!IsClosed())
        {
            orientationReport = "Open shape: the top keeps the direction its panels were defined with.";
            return orientationReport;
        }
        int reversed = CountReversedSeams();
        if (reversed > 0)
        {
            orientationReport = "Closed, but " + reversed + " shared side(s) face opposite ways: check the panel order.";
            return orientationReport;
        }
        if (EnclosedVolume() < 0f)
        {
            flipNormals = !flipNormals;
            orientationReport = "Closed: the normals were turned outward.";
        }
        else
        {
            orientationReport = "Closed: the normals already point outward.";
        }
        return orientationReport;
    }

    int[] CornersOf(int p)
    {
        return new int[] { panels[4 * p], panels[4 * p + 1], panels[4 * p + 2], panels[4 * p + 3] };
    }

    // distance between the middle of side (p, q) and the middle of the opposite side of panel a
    float AcrossSize(int a, int p, int q)
    {
        int[] c = CornersOf(a);
        int r = -1, t = -1;
        foreach (int x in c)
            if (x != p && x != q) { if (r < 0) r = x; else t = x; }
        if (r < 0 || t < 0) return 0f;
        Vector3 m1 = (pos[p] + pos[q]) * 0.5f, m2 = (pos[r] + pos[t]) * 0.5f;
        return PanelNet.Length(m1 - m2);
    }

    // Every pair of panels that share a side, with the side's two corners and the size ratio.
    List<JoinSide> SharedSides()
    {
        var list = new List<JoinSide>();
        for (int a = 0; a < PanelCount; a++)
            for (int b = a + 1; b < PanelCount; b++)
            {
                int[] ca = CornersOf(a), cb = CornersOf(b);
                int[] ring = { ca[0], ca[1], ca[3], ca[2] };
                for (int e = 0; e < 4; e++)
                {
                    int p = ring[e], q = ring[(e + 1) % 4];
                    int bi = Array.IndexOf(cb, p), bj = Array.IndexOf(cb, q);
                    if (bi < 0 || bj < 0) continue;
                    if ((bi ^ bj) != 1 && (bi ^ bj) != 2) continue;   // a diagonal, not a side
                    float aa = AcrossSize(a, p, q), bb = AcrossSize(b, p, q);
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

    static void AddResidual(List<double> r, Vector3 v, double w)
    {
        r.Add(w * v.x); r.Add(w * v.y); r.Add(w * v.z);
    }

    // Every G0, G1 and G2 residual, and the pull toward zero offset. Linear in x (3 numbers per offset).
    double[] Residual(double[] x, Vector3[][,] baseNets, List<JoinSide> sides)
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
        foreach (JoinSide J in sides)
        {
            SideIdx(CornersOf(J.a), J.p, J.q, eA, a1I, a2I);
            SideIdx(CornersOf(J.b), J.p, J.q, eB, b1I, b2I);
            float al = J.alpha, be = J.alpha * J.alpha;
            for (int k = 0; k < 4; k++)
            {
                Vector3 E = nets[J.a][eA[k, 0], eA[k, 1]];
                Vector3 Eb = nets[J.b][eB[k, 0], eB[k, 1]];
                Vector3 a1 = nets[J.a][a1I[k, 0], a1I[k, 1]], a2 = nets[J.a][a2I[k, 0], a2I[k, 1]];
                Vector3 b1 = nets[J.b][b1I[k, 0], b1I[k, 1]], b2 = nets[J.b][b2I[k, 0], b2I[k, 1]];
                AddResidual(r, E - Eb, WeightG0);
                AddResidual(r, (b1 - E) + (a1 - E) * al, WeightG1);
                AddResidual(r, (b2 - b1 * 2f + E) - (E - a1 * 2f + a2) * be, WeightG2);
            }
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

    // Gaussian elimination with partial pivoting. Modifies A and b.
    static double[] SolveLinear(double[,] A, double[] b)
    {
        int n = b.Length;
        for (int c = 0; c < n; c++)
        {
            int piv = c;
            for (int r = c + 1; r < n; r++)
                if (Math.Abs(A[r, c]) > Math.Abs(A[piv, c])) piv = r;
            if (piv != c)
            {
                for (int k = 0; k < n; k++) { double t = A[c, k]; A[c, k] = A[piv, k]; A[piv, k] = t; }
                double tb = b[c]; b[c] = b[piv]; b[piv] = tb;
            }
            double d = A[c, c];
            if (Math.Abs(d) < 1e-300) continue;
            for (int r = c + 1; r < n; r++)
            {
                double f = A[r, c] / d;
                if (f == 0.0) continue;
                for (int k = c; k < n; k++) A[r, k] -= f * A[c, k];
                b[r] -= f * b[c];
            }
        }
        double[] x = new double[n];
        for (int r = n - 1; r >= 0; r--)
        {
            double s = b[r];
            for (int k = r + 1; k < n; k++) s -= A[r, k] * x[k];
            x[r] = Math.Abs(A[r, r]) < 1e-300 ? 0.0 : s / A[r, r];
        }
        return x;
    }

    // Solves the offsets of all panels together, so every shared side meets G0, G1 and G2 as closely as the
    // 16-point nets allow. Positions and axes do not change. before and after are the RMS residuals.
    public string FitForG2(out float before, out float after)
    {
        before = 0f;
        after = 0f;
        if (!IsValid || PanelCount == 0) return "No panels yet.";
        EnsureOffsets();
        List<JoinSide> sides = SharedSides();
        if (sides.Count == 0) return "No shared sides, so there is nothing to match.";

        int P = PanelCount, N = 36 * P;
        var baseNets = new Vector3[P][,];
        for (int p = 0; p < P; p++) baseNets[p] = PanelNet.Bezier(PanelHermite(p));

        double[] xNow = new double[N];
        for (int i = 0; i < 12 * P; i++)
        {
            xNow[3 * i] = offsets[i].x; xNow[3 * i + 1] = offsets[i].y; xNow[3 * i + 2] = offsets[i].z;
        }
        double[] zero = new double[N];
        double[] c = Residual(zero, baseNets, sides);
        int R = c.Length;

        // M = d(residual)/dx: the residual is affine in x, so one step per unknown is exact
        double[,] M = new double[R, N];
        for (int j = 0; j < N; j++)
        {
            double[] e = new double[N];
            e[j] = 1.0;
            double[] rj = Residual(e, baseNets, sides);
            for (int i = 0; i < R; i++) M[i, j] = rj[i] - c[i];
        }

        // minimise |M x + c|^2: (M^T M) x = -M^T c
        var A = new double[N, N];
        var g = new double[N];
        for (int i = 0; i < N; i++)
        {
            for (int j = i; j < N; j++)
            {
                double s = 0.0;
                for (int r = 0; r < R; r++) s += M[r, i] * M[r, j];
                A[i, j] = s;
                A[j, i] = s;
            }
            double t = 0.0;
            for (int r = 0; r < R; r++) t += M[r, i] * c[r];
            g[i] = -t;
        }
        for (int i = 0; i < N; i++) A[i, i] += 1e-9;
        double[] xs = SolveLinear(A, g);

        before = (float)RmsOf(Residual(xNow, baseNets, sides));
        after = (float)RmsOf(Residual(xs, baseNets, sides));
        for (int i = 0; i < 12 * P; i++)
            offsets[i] = new Vector3((float)xs[3 * i], (float)xs[3 * i + 1], (float)xs[3 * i + 2]);

        return "G2 fit over " + sides.Count + " shared side(s), all inner points together: residual "
            + before.ToString("0.0000") + " before, " + after.ToString("0.0000") + " after.";
    }

    // Lines up 2 selected points on one axis: the second point moves onto the same x (if the edge is
    // mostly along z) or the same z (if it is mostly along x). Only that point moves; its tangents stay.
    public bool AlignSelection(out string message)
    {
        message = "";
        if (!IsValid) { message = "No surface yet."; return false; }
        if (selection.Length != 2) { message = "Select 2 points to align."; return false; }

        Vector3 a = pos[selection[0]];
        Vector3 b = pos[selection[1]];
        Vector3 d = b - a;
        if (IsZero(d.x) || IsZero(d.z))
        {
            message = "These 2 points are already on one line along x or z.";
            return false;
        }

        Vector3 p = b;
        string moved;
        if (Math.Abs(d.x) >= Math.Abs(d.z))
        {
            p.z = a.z;
            moved = "z";
        }
        else
        {
            p.x = a.x;
            moved = "x";
        }
        pos[selection[1]] = p;
        message = "Aligned. The second point moved along " + moved + " to line up with the first.";
        return true;
    }

    // Adds a panel from the selection.
    //   1 point : a square with that point as a corner, side = nearby edge length (1 if there is none)
    //   2 points: a square on their edge, side = their distance (they must share an x or a z)
    //   3 points: the corner is the point nearest the other two; its two edges are lined up on x and z at the
    //             average length, and the 4th corner is completed. Any click order works.
    //   4 points: if any of them belongs to a panel, they are connected where they are (nothing moves), for
    //             example 2 points of one panel and 2 of another. Otherwise they are lined up into a rectangle
    //             around their centre (average width and depth). They can be anywhere.
    // With apply false it only checks and explains. Returns true if the panel can be (or was) added.
    public bool AddFromSelection(bool apply, out string message)
    {
        message = "";
        if (!IsValid) { message = "No surface yet."; return false; }
        int n = selection.Length;
        if (n == 0) { message = "Select 1 to 4 points in the Scene view."; return false; }

        Vector3[] P = new Vector3[4];
        int[] known = new int[4];
        int[] corner = null;
        Vector3[] cpos = null;
        float w = 0f, h = 0f;
        bool ok = false;

        if (n == 4)
        {
            for (int k = 0; k < 4; k++)
                for (int m = k + 1; m < 4; m++)
                    if (selection[k] == selection[m])
                    {
                        message = "The 4 points must be different.";
                        return false;
                    }

            // points that already belong to panels stay where they are: the new panel connects them as they are
            // (for example 2 points of one panel and 2 points of another, across an empty gap)
            bool anyUsed = false;
            for (int k = 0; k < 4; k++)
                if (IsUsed(selection[k])) anyUsed = true;
            if (anyUsed)
            {
                if (!ResolveQuad(selection, out corner, out message)) return false;
                if (apply)
                {
                    Commit(corner, null, 0f, 0f);
                    message = "Panel added: the 4 points were connected where they are.";
                }
                return true;
            }

            // free points: each goes to a quarter around the centre of the 4 (right/left, top/bottom)
            Vector3 centre = (pos[selection[0]] + pos[selection[1]] + pos[selection[2]] + pos[selection[3]]) * 0.25f;
            int[] slotOf = new int[4];
            int[] sIdx = new int[4];
            bool[] used = new bool[4];
            for (int k = 0; k < 4; k++)
            {
                Vector3 q = pos[selection[k]];
                int slot = (q.x >= centre.x ? 1 : 0) + (q.z >= centre.z ? 2 : 0);
                if (used[slot])
                {
                    message = "The 4 points must spread around their centre, one in each quarter. Move one of them.";
                    return false;
                }
                used[slot] = true;
                slotOf[k] = slot;
                sIdx[slot] = selection[k];
            }

            // the rectangle uses the average width and depth of the 4 points, centred on their centre
            float W = ((pos[sIdx[1]].x - pos[sIdx[0]].x) + (pos[sIdx[3]].x - pos[sIdx[2]].x)) * 0.5f;
            float H = ((pos[sIdx[2]].z - pos[sIdx[0]].z) + (pos[sIdx[3]].z - pos[sIdx[1]].z)) * 0.5f;
            if (W < Eps || H < Eps)
            {
                message = "The 4 points do not make a rectangle with a width and a depth.";
                return false;
            }

            // each point keeps its height
            Vector3[] newPos = new Vector3[4];
            Vector3[] oldPos = new Vector3[4];
            for (int s = 0; s < 4; s++)
            {
                float x = centre.x + ((s & 1) == 1 ? 0.5f : -0.5f) * W;
                float z = centre.z + ((s & 2) == 2 ? 0.5f : -0.5f) * H;
                newPos[s] = new Vector3(x, pos[sIdx[s]].y, z);
                oldPos[s] = pos[sIdx[s]];
                P[s] = newPos[s];
                known[s] = sIdx[s];
            }

            // move the 4 points, check the result, and put them back unless the panel is added
            for (int s = 0; s < 4; s++) pos[sIdx[s]] = newPos[s];
            ok = Resolve(P, known, out corner, out cpos, out w, out h, out message);
            if (!ok || !apply)
                for (int s = 0; s < 4; s++) pos[sIdx[s]] = oldPos[s];
        }
        else if (n == 3)
        {
            // the corner is the selected point with the shortest total distance to the other two
            int ci = 0;
            float best = float.MaxValue;
            for (int k = 0; k < 3; k++)
            {
                float sum = PanelNet.Length(pos[selection[k]] - pos[selection[(k + 1) % 3]])
                          + PanelNet.Length(pos[selection[k]] - pos[selection[(k + 2) % 3]]);
                if (sum < best) { best = sum; ci = k; }
            }
            int bi = selection[ci], ai = selection[(ci + 1) % 3], cI = selection[(ci + 2) % 3];
            Vector3 b = pos[bi];
            Vector3 da = pos[ai] - b, dc = pos[cI] - b;
            float L = (PanelNet.Length(da) + PanelNet.Length(dc)) * 0.5f;
            if (PanelNet.Length(da) < Eps || PanelNet.Length(dc) < Eps || L < Eps)
            {
                message = "Two of the points are on top of each other.";
                return false;
            }

            // a goes along its dominant axis, c along the other one, both at the average edge length
            bool aAlongX = Math.Abs(da.x) >= Math.Abs(da.z);
            Vector3 dirA = aAlongX ? new Vector3(Sgn(da.x), 0f, 0f) : new Vector3(0f, 0f, Sgn(da.z));
            Vector3 dirC = aAlongX ? new Vector3(0f, 0f, Sgn(dc.z)) : new Vector3(Sgn(dc.x), 0f, 0f);
            Vector3 newA = b + dirA * L;
            Vector3 newC = b + dirC * L;

            // move a and c onto the lines, check the result, and put them back unless the panel is added
            Vector3 oldA = pos[ai], oldC = pos[cI];
            pos[ai] = newA;
            pos[cI] = newC;
            P[0] = b; P[1] = newA; P[2] = newC; P[3] = newA + newC - b;
            known[0] = bi; known[1] = ai; known[2] = cI; known[3] = -1;
            ok = Resolve(P, known, out corner, out cpos, out w, out h, out message);
            if (!ok || !apply)
            {
                pos[ai] = oldA;
                pos[cI] = oldC;
            }
        }
        else if (n == 2)
        {
            Vector3 a = pos[selection[0]], b = pos[selection[1]];
            Vector3 d = b - a;
            bool alongX = IsZero(d.z) && !IsZero(d.x);
            bool alongZ = IsZero(d.x) && !IsZero(d.z);
            if (!alongX && !alongZ)
            {
                message = "The 2 points must lie on one line along x or along z. Press Align to line them up.";
                return false;
            }
            float L = alongX ? Math.Abs(d.x) : Math.Abs(d.z);
            Vector3 dir = alongX ? new Vector3(0f, 0f, 1f) : new Vector3(1f, 0f, 0f);

            // try the side away from a panel that already uses this edge first
            float first = 1f;
            int shared = PanelWithPoints(selection[0], selection[1]);
            if (shared >= 0)
            {
                Vector3 mid = (a + b) * 0.5f;
                first = PanelNet.Dot(mid - Centre(shared), dir) >= 0f ? 1f : -1f;
            }
            for (int attempt = 0; attempt < 2 && !ok; attempt++)
            {
                float sgn = attempt == 0 ? first : -first;
                Vector3 off = dir * (sgn * L);
                P[0] = a; P[1] = b; P[2] = a + off; P[3] = b + off;
                known[0] = selection[0]; known[1] = selection[1]; known[2] = -1; known[3] = -1;
                ok = Resolve(P, known, out corner, out cpos, out w, out h, out message);
            }
        }
        else // 1 point
        {
            Vector3 a = pos[selection[0]];
            float L = LocalSize(selection[0]);
            float[] sx = { 1f, -1f, 1f, -1f };
            float[] sz = { 1f, 1f, -1f, -1f };
            for (int q = 0; q < 4 && !ok; q++)
            {
                Vector3 ox = new Vector3(sx[q] * L, 0f, 0f);
                Vector3 oz = new Vector3(0f, 0f, sz[q] * L);
                P[0] = a; P[1] = a + ox; P[2] = a + oz; P[3] = a + ox + oz;
                known[0] = selection[0]; known[1] = -1; known[2] = -1; known[3] = -1;
                ok = Resolve(P, known, out corner, out cpos, out w, out h, out message);
            }
            if (!ok) message = "No free square next to this point: " + message;
        }

        if (!ok) return false;
        if (apply)
        {
            Commit(corner, cpos, w, h);
            message = "Panel added.";
        }
        else
        {
            message = "Ready: this panel can be added.";
        }
        return true;
    }

    // Checks that the 4 positions are the corners of an axis-aligned rectangle that is not a panel yet
    // and does not overlap one. known[k] is the point index at P[k], or -1 when it is not a point yet.
    bool Resolve(Vector3[] P, int[] known, out int[] corner, out Vector3[] cpos, out float w, out float h, out string msg)
    {
        corner = new int[4];
        cpos = new Vector3[4];
        w = 0f;
        h = 0f;
        msg = "";

        float minX = P[0].x, maxX = P[0].x, minZ = P[0].z, maxZ = P[0].z;
        for (int k = 1; k < 4; k++)
        {
            minX = Math.Min(minX, P[k].x); maxX = Math.Max(maxX, P[k].x);
            minZ = Math.Min(minZ, P[k].z); maxZ = Math.Max(maxZ, P[k].z);
        }
        w = maxX - minX;
        h = maxZ - minZ;
        if (w < Eps || h < Eps)
        {
            msg = "the points must form a rectangle with a width and a depth.";
            return false;
        }

        // slot = cx + 2 * cz, so slot 0 = c00, 1 = c10, 2 = c01, 3 = c11
        int[] slot = { -1, -1, -1, -1 };
        for (int k = 0; k < 4; k++)
        {
            int cx = IsNear(P[k].x, minX) ? 0 : (IsNear(P[k].x, maxX) ? 1 : -1);
            int cz = IsNear(P[k].z, minZ) ? 0 : (IsNear(P[k].z, maxZ) ? 1 : -1);
            if (cx < 0 || cz < 0 || slot[cx + 2 * cz] >= 0)
            {
                msg = "the points must be the 4 corners of a rectangle.";
                return false;
            }
            slot[cx + 2 * cz] = k;
        }

        for (int s = 0; s < 4; s++)
        {
            int k = slot[s];
            cpos[s] = P[k];
            corner[s] = known[k] >= 0 ? known[k] : FindAt(P[k]);
        }

        // one panel per side: a side that already joins two panels cannot take a third
        int[] ring = { corner[0], corner[1], corner[3], corner[2] };
        for (int e = 0; e < 4; e++)
        {
            int a = ring[e], b = ring[(e + 1) % 4];
            if (a >= 0 && b >= 0 && SideCount(a, b) >= 2)
            {
                msg = "one of its sides already joins two panels.";
                return false;
            }
        }

        if (corner[0] >= 0 && corner[1] >= 0 && corner[2] >= 0 && corner[3] >= 0 && PanelWithAll(corner) >= 0)
        {
            msg = "that panel already exists.";
            return false;
        }

        // seen from above, the new panel must not cover an existing one (sharing an edge or a corner is fine)
        if (OverlapsAnyPanel(new Vector3[] { cpos[0], cpos[1], cpos[3], cpos[2] }))
        {
            msg = "that panel would overlap an existing panel.";
            return false;
        }
        return true;
    }

    // Connects 4 points where they are, without moving them. Used when the points already belong to panels.
    // The points are put in order around their centre (seen from above), so they must form a convex shape.
    // The panel's u and v are chosen to agree with the panels it shares an edge with: our left edge is their
    // right edge, our bottom edge is their top edge, and so on. Then the shared edges read the same tangents.
    bool ResolveQuad(int[] ids, out int[] corner, out string msg)
    {
        corner = new int[4];
        msg = "";

        // the plane of the 4 points: centre, and the normal from the largest cross product (order not known yet)
        Vector3 c = (pos[ids[0]] + pos[ids[1]] + pos[ids[2]] + pos[ids[3]]) * 0.25f;
        Vector3 n = Vector3.zero;
        float big = 0f;
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                for (int k = 0; k < 4; k++)
                {
                    if (i == j || j == k || i == k) continue;
                    Vector3 cr = PanelNet.Cross(pos[ids[j]] - pos[ids[i]], pos[ids[k]] - pos[ids[i]]);
                    float l = PanelNet.Length(cr);
                    if (l > big) { big = l; n = cr; }
                }
        if (big < 1e-8f)
        {
            msg = "The 4 points are in a line: they do not span a panel.";
            return false;
        }
        n = n * (1f / big);

        // two directions in that plane
        Vector3 e1 = Vector3.zero;
        for (int k = 0; k < 4 && PanelNet.Length(e1) < 1e-6f; k++)
        {
            Vector3 d = pos[ids[k]] - c;
            e1 = d - n * PanelNet.Dot(d, n);
        }
        e1 = e1 * (1f / PanelNet.Length(e1));
        Vector3 e2 = PanelNet.Cross(n, e1);

        // order the 4 points around their centre, in their own plane
        int[] cyc = (int[])ids.Clone();
        double[] ang = new double[4];
        for (int k = 0; k < 4; k++)
        {
            Vector3 d = pos[cyc[k]] - c;
            ang[k] = Math.Atan2(PanelNet.Dot(d, e2), PanelNet.Dot(d, e1));
        }
        Array.Sort(ang, cyc);

        // convex in that plane, with no 3 points in a line
        for (int k = 0; k < 4; k++)
        {
            Vector3 a = pos[cyc[k]], b = pos[cyc[(k + 1) % 4]], q = pos[cyc[(k + 2) % 4]];
            if (PanelNet.Dot(PanelNet.Cross(b - a, q - b), n) <= 1e-8f)
            {
                msg = "The 4 points must form a convex shape in their own plane (no dent, no 3 points in a line).";
                return false;
            }
        }

        // one panel per side: a side that already joins two panels cannot take a third
        for (int e = 0; e < 4; e++)
            if (SideCount(cyc[e], cyc[(e + 1) % 4]) >= 2)
            {
                msg = "One of these sides already joins two panels. Each side links to one panel only.";
                return false;
            }

        // which way the panel faces: top side meets top side. A shared side must be walked the opposite way
        // to the panel already there; if the first direction does not do that, the panel is turned over.
        // With nothing shared, it faces up. Then c00 is the corner with the smallest x + y + z.
        int[] bestOrder = null;
        int bestScore = int.MinValue, sharedSides = 0;
        bool bestUp = false;
        for (int dir = 0; dir < 2; dir++)
        {
            int[] order = dir == 0 ? cyc : new int[] { cyc[0], cyc[3], cyc[2], cyc[1] };
            // the top this direction gives is dv x du, so the facing test uses the same normal the mesh uses
            Vector3 facing = dir == 0 ? n * -1f : n;
            bool up = facing.y + 1e-3f * facing.x + 1e-6f * facing.z > 0f;
            int score = 0, sides = 0;
            for (int e = 0; e < 4; e++)
            {
                int walk = SideWalk(order[e], order[(e + 1) % 4]);
                if (walk != 0) sides++;
                score += walk;
            }
            if (score > bestScore || (score == bestScore && up && !bestUp))
            {
                bestScore = score;
                bestUp = up;
                sharedSides = sides;
                int r0 = 0;
                float key = float.MaxValue;
                for (int r = 0; r < 4; r++)
                {
                    float kk = pos[order[r]].x + pos[order[r]].y + pos[order[r]].z;
                    if (kk < key - Eps) { key = kk; r0 = r; }
                }
                bestOrder = new int[] { order[r0], order[(r0 + 1) % 4], order[(r0 + 2) % 4], order[(r0 + 3) % 4] };
            }
        }
        int b00 = bestOrder[0], b10 = bestOrder[1], b11 = bestOrder[2], b01 = bestOrder[3];
        int turned = (sharedSides - bestScore) / 2;   // shared sides where top meets bottom anyway
        corner[0] = b00;
        corner[1] = b10;
        corner[2] = b01;
        corner[3] = b11;

        int shared = 0;
        for (int k = 0; k < 4; k++)
            if (IsPanelEdge(cyc[k], cyc[(k + 1) % 4])) shared++;

        if (PanelWithAll(corner) >= 0)
        {
            msg = "That panel already exists.";
            return false;
        }
        if (OverlapsAnyPanel(new Vector3[] { pos[b00], pos[b10], pos[b11], pos[b01] }))
        {
            msg = "That panel would overlap an existing panel in the same plane.";
            return false;
        }

        int rough = MapCorners(corner, out int[] mu, out int[] mv, out float[] ku2, out float[] kv2, out bool[] sa);
        msg = "Ready: connects the 4 points where they are (they do not move). Shares " + shared + " edge(s) with existing panels.";
        if (turned > 0)
            msg += " " + turned + " shared side(s) meet top to bottom (twisted).";
        if (rough > 0)
            msg += " " + rough + " corner tangent(s) meet panels in 3 directions and follow the panel's own edge there, so those corners are not smooth.";
        return true;
    }

    // true if points i and j are the two ends of an edge of some panel
    bool IsPanelEdge(int i, int j)
    {
        for (int p = 0; p < PanelCount; p++)
        {
            int a00 = panels[4 * p], a10 = panels[4 * p + 1], a01 = panels[4 * p + 2], a11 = panels[4 * p + 3];
            if (SamePair(i, j, a00, a10) || SamePair(i, j, a10, a11) || SamePair(i, j, a11, a01) || SamePair(i, j, a01, a00))
                return true;
        }
        return false;
    }

    static bool SamePair(int i, int j, int a, int b)
    {
        return (i == a && j == b) || (i == b && j == a);
    }

    // Does this convex quad (corners in order around it) cover a panel that lies in the same plane?
    // Panels in other planes (a wall standing on a floor, for example) only meet it along an edge, so they
    // are skipped. Sharing an edge or a corner does not count as covering.
    bool OverlapsAnyPanel(Vector3[] quad)
    {
        Vector3 n = QuadNormal(quad);
        if (PanelNet.Length(n) < 0.5f) return false;
        Vector3 c = (quad[0] + quad[1] + quad[2] + quad[3]) * 0.25f;
        float size = 0f;
        for (int k = 0; k < 4; k++) size = Math.Max(size, PanelNet.Length(quad[(k + 1) % 4] - quad[k]));

        // two directions in the quad's plane, to compare shapes in 2D (stored in x and z)
        Vector3 e1 = quad[1] - quad[0];
        e1 = e1 - n * PanelNet.Dot(e1, n);
        e1 = e1 * (1f / Math.Max(1e-9f, PanelNet.Length(e1)));
        Vector3 e2 = PanelNet.Cross(n, e1);

        Vector3[] other = new Vector3[4];
        Vector3[] a2 = new Vector3[4];
        Vector3[] b2 = new Vector3[4];
        for (int p = 0; p < PanelCount; p++)
        {
            other[0] = pos[panels[4 * p]];
            other[1] = pos[panels[4 * p + 1]];
            other[2] = pos[panels[4 * p + 3]];
            other[3] = pos[panels[4 * p + 2]];

            // only panels in the same plane: parallel, and at the same distance along the normal
            Vector3 np = QuadNormal(other);
            if (Math.Abs(PanelNet.Dot(np, n)) < 0.99f) continue;
            Vector3 oc = (other[0] + other[1] + other[2] + other[3]) * 0.25f;
            if (Math.Abs(PanelNet.Dot(oc - c, n)) > 0.01f * size + Eps) continue;

            for (int k = 0; k < 4; k++)
            {
                Vector3 da = quad[k] - c, db = other[k] - c;
                a2[k] = new Vector3(PanelNet.Dot(da, e1), 0f, PanelNet.Dot(da, e2));
                b2[k] = new Vector3(PanelNet.Dot(db, e1), 0f, PanelNet.Dot(db, e2));
            }
            if (!HasSeparatingAxis(a2, b2) && !HasSeparatingAxis(b2, a2)) return true;
        }
        return false;
    }

    // Unit normal of a quad (corners in order around it), by Newell's method. Zero if it has no area.
    static Vector3 QuadNormal(Vector3[] q)
    {
        float nx = 0f, ny = 0f, nz = 0f;
        for (int i = 0; i < 4; i++)
        {
            Vector3 a = q[i], b = q[(i + 1) % 4];
            nx += (a.y - b.y) * (a.z + b.z);
            ny += (a.z - b.z) * (a.x + b.x);
            nz += (a.x - b.x) * (a.y + b.y);
        }
        Vector3 n = new Vector3(nx, ny, nz);
        float l = PanelNet.Length(n);
        return l > 1e-9f ? n * (1f / l) : Vector3.zero;
    }

    // Separating axis test on x, z: true if one of A's edge normals separates A and B.
    static bool HasSeparatingAxis(Vector3[] A, Vector3[] B)
    {
        for (int i = 0; i < 4; i++)
        {
            Vector3 a = A[i], b = A[(i + 1) % 4];
            float nx = -(b.z - a.z), nz = b.x - a.x;
            float len = (float)Math.Sqrt(nx * nx + nz * nz);
            if (len < 1e-9f) continue;
            nx /= len;
            nz /= len;
            float minA = float.MaxValue, maxA = float.MinValue, minB = float.MaxValue, maxB = float.MinValue;
            for (int k = 0; k < 4; k++)
            {
                float pa = A[k].x * nx + A[k].z * nz;
                float pb = B[k].x * nx + B[k].z * nz;
                minA = Math.Min(minA, pa); maxA = Math.Max(maxA, pa);
                minB = Math.Min(minB, pb); maxB = Math.Max(maxB, pb);
            }
            if (Math.Min(maxA, maxB) - Math.Max(minA, minB) <= Eps) return true;
        }
        return false;
    }

    void Commit(int[] corner, Vector3[] cpos, float w, float h)
    {
        EnsureMap();
        int[] c = new int[4];
        for (int s = 0; s < 4; s++)
            c[s] = corner[s] >= 0 ? corner[s] : AddPoint(cpos[s], w, h);

        // corner tangents: from the neighbours across shared sides, or the points' own axes
        MapCorners(c, out int[] sU, out int[] sV, out float[] fU, out float[] fV, out bool[] setAxes);
        Vector3[] P = { pos[c[0]], pos[c[1]], pos[c[2]], pos[c[3]] };
        for (int k = 0; k < 4; k++)
            if (setAxes[k])
            {
                tu[c[k]] = EdgeU(P, k);
                tv[c[k]] = EdgeV(P, k);
                tuv[c[k]] = P[3] - P[1] - P[2] + P[0];
            }

        int old = panels.Length;
        Array.Resize(ref panels, old + 4);
        Array.Resize(ref srcU, old + 4);
        Array.Resize(ref srcV, old + 4);
        Array.Resize(ref kU, old + 4);
        Array.Resize(ref kV, old + 4);
        for (int s = 0; s < 4; s++)
        {
            panels[old + s] = c[s];
            srcU[old + s] = sU[s];
            srcV[old + s] = sV[s];
            kU[old + s] = fU[s];
            kV[old + s] = fV[s];
        }

        selection = new int[0];
        handleIndex = c[3];
    }

    // A new point. Its tangents are the panel's own edge vectors: along x = width, along z = depth.
    int AddPoint(Vector3 p, float w, float h)
    {
        int idx = pos.Length;
        Array.Resize(ref pos, idx + 1);
        Array.Resize(ref tu, idx + 1);
        Array.Resize(ref tv, idx + 1);
        Array.Resize(ref tuv, idx + 1);
        pos[idx] = p;
        tu[idx] = new Vector3(w, 0f, 0f);
        tv[idx] = new Vector3(0f, 0f, h);
        tuv[idx] = Vector3.zero;
        return idx;
    }

    int FindAt(Vector3 p)
    {
        for (int i = 0; i < pos.Length; i++)
            if (PanelNet.Length(pos[i] - p) < Eps) return i;
        return -1;
    }

    // the panel that has all 4 of these point indices, or -1
    int PanelWithAll(int[] ids)
    {
        for (int p = 0; p < PanelCount; p++)
        {
            bool all = true;
            for (int s = 0; s < 4 && all; s++)
            {
                bool found = false;
                for (int k = 0; k < 4; k++)
                    if (panels[4 * p + k] == ids[s]) found = true;
                all = found;
            }
            if (all) return p;
        }
        return -1;
    }

    // the panel that has both of these points, or -1
    int PanelWithPoints(int a, int b)
    {
        for (int p = 0; p < PanelCount; p++)
        {
            bool hasA = false, hasB = false;
            for (int k = 0; k < 4; k++)
            {
                if (panels[4 * p + k] == a) hasA = true;
                if (panels[4 * p + k] == b) hasB = true;
            }
            if (hasA && hasB) return p;
        }
        return -1;
    }

    Vector3 Centre(int p)
    {
        Vector3 c = Vector3.zero;
        for (int k = 0; k < 4; k++) c += pos[panels[4 * p + k]];
        return c * 0.25f;
    }

    void GetBounds(int p, out float minX, out float maxX, out float minZ, out float maxZ)
    {
        minX = maxX = pos[panels[4 * p]].x;
        minZ = maxZ = pos[panels[4 * p]].z;
        for (int k = 1; k < 4; k++)
        {
            Vector3 q = pos[panels[4 * p + k]];
            minX = Math.Min(minX, q.x); maxX = Math.Max(maxX, q.x);
            minZ = Math.Min(minZ, q.z); maxZ = Math.Max(maxZ, q.z);
        }
    }

    // average length of the edges that leave this point along x or z, over the panels that use it (1 if none)
    float LocalSize(int idx)
    {
        float sum = 0f;
        int count = 0;
        for (int p = 0; p < PanelCount; p++)
        {
            bool uses = false;
            for (int k = 0; k < 4; k++)
                if (panels[4 * p + k] == idx) uses = true;
            if (!uses) continue;
            for (int k = 0; k < 4; k++)
            {
                int o = panels[4 * p + k];
                if (o == idx) continue;
                Vector3 d = pos[o] - pos[idx];
                if (IsZero(d.x) || IsZero(d.z))
                {
                    sum += PanelNet.Length(d);
                    count++;
                }
            }
        }
        return count > 0 ? sum / count : 1f;
    }

    static bool IsZero(float v) { return Math.Abs(v) < Eps; }
    static float Sgn(float v) { return v < 0f ? -1f : 1f; }
    static bool IsNear(float a, float b) { return Math.Abs(a - b) < Eps; }
}




