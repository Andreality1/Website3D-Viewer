using System;

// JSON control mesh file, kept in the Shapes folder (same style as the shape files before).
// Points: a name and a position (x, y, z). Panels: 4 point indices each, in the order corner 00, 10, 01, 11
// (the same order as the panels in the scene: 10 runs along u, 01 along v).
// Example: { "name": "box", "points": [ { "name": "P0", "x": 0, "y": 0, "z": 0 }, ... ],
//            "panels": [ { "corners": [0, 1, 2, 3] }, ... ] }
[Serializable]
public class ControlMeshFile
{
    public string name;
    public ControlMeshPoint[] points;
    public ControlMeshPanel[] panels;
}

[Serializable]
public class ControlMeshPoint
{
    public string name;
    public float x;
    public float y;
    public float z;
}

[Serializable]
public class ControlMeshPanel
{
    public int[] corners;
}
