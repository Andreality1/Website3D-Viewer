#if UNITY_EDITOR
using System.IO;
using UnityEditor;
using UnityEngine;

// Inspector and Scene view for Surface_3D_NURBS_22.
// Scene view: the panels as nets. Click points to select them (up to 4, in click order).
// The Inspector says what the selection will build, and "Add panel from selection" builds it.
// The selected point (the last one clicked) has one handle: position, or one of its two tangents.
// Moving a point changes only the panels that use it. The mesh updates on every edit.
[CustomEditor(typeof(Surface_3D_NURBS_22))]
public class Surface_3D_NURBS_22_Editor : Editor
{
    public override void OnInspectorGUI()
    {
        Surface_3D_NURBS_22 s = (Surface_3D_NURBS_22)target;

        if (!s.IsValid)
        {
            EditorGUILayout.HelpBox("No surface yet. Reset to one panel to start.", MessageType.Info);
            if (GUILayout.Button("Reset to one panel")) Reset(s);
            return;
        }

        EditorGUILayout.HelpBox("Points: " + s.pos.Length + "\nPanels: " + s.PanelCount, MessageType.Info);

        EditorGUILayout.Space();
        EditorGUILayout.LabelField("Panel normals", EditorStyles.boldLabel);
        EditorGUI.BeginChangeCheck();
        bool showArrows = EditorGUILayout.Toggle("Show normal arrows", s.showNormals);
        float arrowScale = EditorGUILayout.Slider("Arrow length", s.normalArrowScale, 0.05f, 1f);
        if (EditorGUI.EndChangeCheck())
        {
            Undo.RecordObject(s, "Normal arrows");
            s.showNormals = showArrows;
            s.normalArrowScale = arrowScale;
            EditorUtility.SetDirty(s);
            SceneView.RepaintAll();
        }
        EditorGUILayout.HelpBox(
            "One arrow per panel, at its centre, along the direction its surface faces. " +
            "Each arrow is labelled with its panel number, P0, P1, ...",
            MessageType.None);

        EditorGUILayout.Space();
        EditorGUILayout.LabelField("Control mesh file (JSON)", EditorStyles.boldLabel);
        EditorGUI.BeginChangeCheck();
        TextAsset file = (TextAsset)EditorGUILayout.ObjectField("Control mesh file", s.controlMeshFile, typeof(TextAsset), false);
        if (EditorGUI.EndChangeCheck())
        {
            Undo.RecordObject(s, "Assign control mesh");
            s.controlMeshFile = file;
            EditorUtility.SetDirty(s);
            if (file != null) LoadFile(s);
        }
        if (GUILayout.Button("Load the assigned file")) LoadFile(s);
        EditorGUI.BeginChangeCheck();
        string exportName = EditorGUILayout.TextField("Export name", s.controlMeshName);
        if (EditorGUI.EndChangeCheck())
        {
            Undo.RecordObject(s, "Export name");
            s.controlMeshName = exportName;
            EditorUtility.SetDirty(s);
        }
        if (GUILayout.Button("Export the current control mesh (JSON)")) ExportControlMesh(s);
        if (GUILayout.Button("Import an OBJ file from another program")) ImportObj(s);
        if (GUILayout.Button("Import a control-point grid (shape file)")) ImportShapeGrid(s);
        EditorGUILayout.HelpBox(
            "A closed shape always faces outward: its top points outside and its bottom points inside. " +
            "An open sheet keeps the top it was defined with (up for a flat sheet).",
            MessageType.None);
        if (fileMessage.Length > 0) EditorGUILayout.HelpBox(fileMessage, MessageType.None);
        if (s.orientationReport.Length > 0) EditorGUILayout.HelpBox(s.orientationReport, MessageType.None);

        EditorGUILayout.Space();
        EditorGUILayout.LabelField("Add a panel from selected points", EditorStyles.boldLabel);
        EditorGUILayout.HelpBox(
            "1 point: a square with it as a corner.\n" +
            "2 points: a square on their edge (same side length).\n" +
            "3 points: they are lined up into a corner automatically, then the 4th corner is completed. Click order does not matter.\n" +
            "4 points: if any belongs to a panel, they are connected where they are (2 from one panel and 2 from another closes a gap). Otherwise they are lined up into a rectangle.\n" +
            "Click points in the Scene view. Click a selected point again to remove it.",
            MessageType.None);
        EditorGUILayout.LabelField("Selected: " + s.selection.Length + " of 4");

        string msg;
        bool can = s.AddFromSelection(false, out msg);
        EditorGUILayout.HelpBox(msg, can ? MessageType.Info : MessageType.Warning);

        if (s.selection.Length == 2 && GUILayout.Button("Align the 2 selected points"))
        {
            Undo.RecordObject(s, "Align points");
            string alignMsg;
            s.AlignSelection(out alignMsg);
            EditorUtility.SetDirty(s);
            UpdateMesh(s);
            Debug.Log(alignMsg);
        }

        GUI.enabled = can;
        if (GUILayout.Button("Add panel from selection"))
        {
            Undo.RecordObject(s, "Add panel");
            string ignored;
            s.AddFromSelection(true, out ignored);
            EditorUtility.SetDirty(s);
            UpdateMesh(s);
        }
        GUI.enabled = true;

        if (s.selection.Length > 0 && GUILayout.Button("Clear selection"))
        {
            Undo.RecordObject(s, "Clear selection");
            s.ClearSelection();
            EditorUtility.SetDirty(s);
        }

        EditorGUILayout.Space();
        EditorGUILayout.LabelField("Scene handle for the selected point", EditorStyles.boldLabel);
        EditorGUI.BeginChangeCheck();
        s.handleMode = GUILayout.Toolbar(s.handleMode, new[] { "Position", "Tangent u", "Tangent v", "Rotate axis" });
        if (EditorGUI.EndChangeCheck()) EditorUtility.SetDirty(s);

        EditorGUILayout.Space();
        EditorGUILayout.LabelField("Point axes (tangents)", EditorStyles.boldLabel);
        EditorGUILayout.HelpBox(
            "Each point is an axis. Moving a point keeps its axis. " +
            "Rotate axis tilts both tangents together. " +
            "Fit sets the axis once from the point's own panels, so the surface follows the slope. " +
            "Only the panels that use the point change.",
            MessageType.None);
        if (GUILayout.Button("Fit axes of the selected points"))
        {
            Undo.RecordObject(s, "Fit axes");
            s.FitSelectedAxes();
            EditorUtility.SetDirty(s);
            UpdateMesh(s);
        }
        if (GUILayout.Button("Relink panels (rebuild the joins, then fit all)"))
        {
            Undo.RecordObject(s, "Relink panels");
            s.RelinkPanels();
            s.FitAllAxes();
            EditorUtility.SetDirty(s);
            UpdateMesh(s);
        }
        if (GUILayout.Button("Fit for G2 (solve all inner points together)"))
        {
            Undo.RecordObject(s, "Fit for G2");
            string report = s.FitForG2(out float g2Before, out float g2After);
            EditorUtility.SetDirty(s);
            UpdateMesh(s);
            Debug.Log(report);
        }
        EditorGUILayout.HelpBox(
            "Sets the inner points of every panel so the shared sides match G0, G1 and G2. " +
            "Press it again after moving points or fitting axes, so the inner points follow the new surface.",
            MessageType.None);
        if (GUILayout.Button("Fit axes of all points"))
        {
            Undo.RecordObject(s, "Fit all axes");
            s.FitAllAxes();
            EditorUtility.SetDirty(s);
            UpdateMesh(s);
        }

        EditorGUILayout.Space();
        if (GUILayout.Button("Build surface")) UpdateMesh(s);
        if (GUILayout.Button("Reset to one panel")) Reset(s);
    }

    // The message of the last file action (load or export), shown in the Inspector.
    static string fileMessage = "";

    // Loads the assigned JSON control mesh and rebuilds the surface from it.
    static void LoadFile(Surface_3D_NURBS_22 s)
    {
        Undo.RecordObject(s, "Load control mesh");
        string msg;
        if (s.LoadControlMesh(s.controlMeshFile, out msg))
        {
            EditorUtility.SetDirty(s);
            UpdateMesh(s);
        }
        fileMessage = msg;
    }

    // Picks an OBJ file from anywhere on the computer, converts it to a control mesh (ControlMeshImporter),
    // saves it as JSON in Assets/Surface_3D_NURBS_22/Shapes and loads it into this object.
    static void ImportObj(Surface_3D_NURBS_22 s)
    {
        string path = EditorUtility.OpenFilePanel("Choose an OBJ file from another program", "", "obj");
        if (string.IsNullOrEmpty(path)) return;

        string name = Path.GetFileNameWithoutExtension(path);
        ControlMeshFile data;
        string importMessage;
        if (!ControlMeshImporter.FromObj(File.ReadAllText(path), name, out data, out importMessage))
        {
            fileMessage = importMessage;
            return;
        }

        string folder = "Assets/Surface_3D_NURBS_22/Shapes";
        if (!AssetDatabase.IsValidFolder(folder))
            AssetDatabase.CreateFolder("Assets/Surface_3D_NURBS_22", "Shapes");
        string assetPath = folder + "/" + name + ".json";
        File.WriteAllText(Path.Combine(Application.dataPath, "..", assetPath), JsonUtility.ToJson(data, true));
        AssetDatabase.ImportAsset(assetPath);

        Undo.RecordObject(s, "Import OBJ");
        s.controlMeshFile = AssetDatabase.LoadAssetAtPath<TextAsset>(assetPath);
        EditorUtility.SetDirty(s);
        LoadFile(s);
        fileMessage = importMessage + " Saved as " + assetPath + ". " + fileMessage;
    }

    // Picks a shape file of control points (folder 9 style) from anywhere on the computer, samples its surface into a
    // control mesh (ShapeGridImporter), saves it as JSON in Shapes and loads it into this object.
    static void ImportShapeGrid(Surface_3D_NURBS_22 s)
    {
        string path = EditorUtility.OpenFilePanel("Choose a shape file with control points", "", "json");
        if (string.IsNullOrEmpty(path)) return;

        string name = Path.GetFileNameWithoutExtension(path);
        ShapeGridFile grid = JsonUtility.FromJson<ShapeGridFile>(File.ReadAllText(path));
        ControlMeshFile data = null;
        string convertMessage = "";
        if (grid == null || !ShapeGridImporter.Convert(grid, 1, out data, out convertMessage))
        {
            fileMessage = grid == null ? "The file could not be read as a shape file." : convertMessage;
            return;
        }
        data.name = name;

        string folder = "Assets/Surface_3D_NURBS_22/Shapes";
        if (!AssetDatabase.IsValidFolder(folder))
            AssetDatabase.CreateFolder("Assets/Surface_3D_NURBS_22", "Shapes");
        string assetPath = folder + "/" + name + ".json";
        File.WriteAllText(Path.Combine(Application.dataPath, "..", assetPath), JsonUtility.ToJson(data, true));
        AssetDatabase.ImportAsset(assetPath);

        Undo.RecordObject(s, "Import shape grid");
        s.controlMeshFile = AssetDatabase.LoadAssetAtPath<TextAsset>(assetPath);
        EditorUtility.SetDirty(s);
        LoadFile(s);
        fileMessage = convertMessage + " Saved as " + assetPath + ". " + fileMessage;
    }

    // Writes the current control mesh to Assets/Surface_3D_NURBS_22/Shapes/<name>.json, as the shape files before.
    static void ExportControlMesh(Surface_3D_NURBS_22 s)
    {
        if (!s.IsValid) { fileMessage = "No surface to export."; return; }
        string name = string.IsNullOrEmpty(s.controlMeshName) ? "my_mesh" : s.controlMeshName;
        ControlMeshFile data = s.ToControlMeshData(name);

        string folder = "Assets/Surface_3D_NURBS_22/Shapes";
        if (!AssetDatabase.IsValidFolder(folder))
            AssetDatabase.CreateFolder("Assets/Surface_3D_NURBS_22", "Shapes");
        string path = folder + "/" + name + ".json";
        File.WriteAllText(Path.Combine(Application.dataPath, "..", path), JsonUtility.ToJson(data, true));
        AssetDatabase.ImportAsset(path);

        Undo.RecordObject(s, "Export control mesh");
        s.controlMeshFile = AssetDatabase.LoadAssetAtPath<TextAsset>(path);
        EditorUtility.SetDirty(s);
        fileMessage = "Exported " + path;
    }

    static void Reset(Surface_3D_NURBS_22 s)
    {
        Undo.RecordObject(s, "Reset surface");
        s.ResetOnePanel(1f);
        EditorUtility.SetDirty(s);
        UpdateMesh(s);
    }

    void OnSceneGUI()
    {
        Surface_3D_NURBS_22 s = (Surface_3D_NURBS_22)target;
        if (!s.IsValid) return;
        Transform t = s.transform;
        bool changed = false;

        // panels: 4 edges each
        Handles.color = new Color(0.85f, 0.35f, 0.19f);
        for (int p = 0; p < s.PanelCount; p++)
        {
            Vector3 c00 = t.TransformPoint(s.pos[s.panels[4 * p]]);
            Vector3 c10 = t.TransformPoint(s.pos[s.panels[4 * p + 1]]);
            Vector3 c01 = t.TransformPoint(s.pos[s.panels[4 * p + 2]]);
            Vector3 c11 = t.TransformPoint(s.pos[s.panels[4 * p + 3]]);
            Handles.DrawLine(c00, c10);
            Handles.DrawLine(c10, c11);
            Handles.DrawLine(c11, c01);
            Handles.DrawLine(c01, c00);
        }

        // normal arrows: one per panel, at its centre, along the direction its surface faces
        if (s.showNormals && Event.current.type == EventType.Repaint) DrawNormals(s, t);

        // dots: click to select
        for (int idx = 0; idx < s.pos.Length; idx++)
        {
            Vector3 wp = t.TransformPoint(s.pos[idx]);
            float size = HandleUtility.GetHandleSize(wp) * 0.09f;
            bool inSelection = System.Array.IndexOf(s.selection, idx) >= 0;
            Handles.color = inSelection ? Color.magenta : (idx == s.handleIndex ? Color.yellow : Color.cyan);
            if (Handles.Button(wp, Quaternion.identity, size, size, Handles.DotHandleCap))
            {
                Undo.RecordObject(s, "Select control point");
                if (!s.ToggleSelected(idx))
                    Debug.LogWarning("Select at most 4 points.");
                EditorUtility.SetDirty(s);
                changed = true;
            }
        }

        // selection order
        for (int k = 0; k < s.selection.Length; k++)
            Handles.Label(t.TransformPoint(s.pos[s.selection[k]]) + Vector3.up * 0.05f * HandleUtility.GetHandleSize(t.position), (k + 1).ToString());

        // one handle on the selected point
        int sel = s.handleIndex;
        DrawTip(t, s.pos[sel] + s.tu[sel] * (1f / 3f), Color.red);
        DrawTip(t, s.pos[sel] + s.tv[sel] * (1f / 3f), Color.green);

        EditorGUI.BeginChangeCheck();
        if (s.handleMode == 0)
        {
            Handles.color = Color.yellow;
            Vector3 moved = Handles.PositionHandle(t.TransformPoint(s.pos[sel]), Quaternion.identity);
            if (EditorGUI.EndChangeCheck())
            {
                Undo.RecordObject(s, "Move control point");
                s.pos[sel] = t.InverseTransformPoint(moved);
                EditorUtility.SetDirty(s);
                changed = true;
            }
        }
        else if (s.handleMode == 3)
        {
            // the point's axis frame: forward = tv, up = tv x tu (the surface normal); all in local space
            Vector3 u0 = s.tu[sel], v0 = s.tv[sel];
            Vector3 n0 = Vector3.Cross(v0, u0);
            if (v0.sqrMagnitude > 1e-12f && n0.sqrMagnitude > 1e-12f)
            {
                Quaternion localFrame = Quaternion.LookRotation(v0, n0);
                Quaternion worldFrame = t.rotation * localFrame;
                Quaternion turned = Handles.RotationHandle(worldFrame, t.TransformPoint(s.pos[sel]));
                if (EditorGUI.EndChangeCheck())
                {
                    Undo.RecordObject(s, "Rotate point axis");
                    Quaternion newLocal = Quaternion.Inverse(t.rotation) * turned;
                    Quaternion delta = newLocal * Quaternion.Inverse(localFrame);
                    s.tu[sel] = delta * s.tu[sel];
                    s.tv[sel] = delta * s.tv[sel];
                    s.tuv[sel] = delta * s.tuv[sel];
                    EditorUtility.SetDirty(s);
                    changed = true;
                }
            }
            else
            {
                EditorGUI.EndChangeCheck();
            }
        }
        else
        {
            bool u = s.handleMode == 1;
            Handles.color = u ? Color.red : Color.green;
            Vector3 tip = t.TransformPoint(s.pos[sel] + (u ? s.tu[sel] : s.tv[sel]) * (1f / 3f));
            Vector3 moved = Handles.PositionHandle(tip, Quaternion.identity);
            if (EditorGUI.EndChangeCheck())
            {
                Undo.RecordObject(s, u ? "Change tangent u" : "Change tangent v");
                Vector3 newT = (t.InverseTransformPoint(moved) - s.pos[sel]) * 3f;
                if (u) s.tu[sel] = newT; else s.tv[sel] = newT;
                EditorUtility.SetDirty(s);
                changed = true;
            }
        }

        if (changed) UpdateMesh(s);
    }

    // One arrow per panel: from its centre along the normal the mesh uses, labelled with its number.
    static void DrawNormals(Surface_3D_NURBS_22 s, Transform t)
    {
        Handles.color = new Color(1f, 0.9f, 0.2f);
        for (int p = 0; p < s.PanelCount; p++)
        {
            s.PanelNormal(p, out Vector3 centre, out Vector3 normal, out float length);
            Vector3 wc = t.TransformPoint(centre);
            Vector3 wTip = t.TransformPoint(centre + normal * length);
            float wl = Vector3.Distance(wc, wTip);
            if (wl < 1e-9f) continue;
            Vector3 wn = (wTip - wc) * (1f / wl);
            Handles.ArrowHandleCap(0, wc, Quaternion.LookRotation(wn), wl, EventType.Repaint);
            Handles.Label(wTip, "P" + p);
        }
    }

    static void DrawTip(Transform t, Vector3 local, Color color)
    {
        if (Event.current.type != EventType.Repaint) return;
        Handles.color = color;
        Vector3 wp = t.TransformPoint(local);
        Handles.DotHandleCap(0, wp, Quaternion.identity, HandleUtility.GetHandleSize(wp) * 0.06f, EventType.Repaint);
    }

    // Rebuilds the mesh from the panels. Two sides: a reversed copy is added so both faces show.
    static void UpdateMesh(Surface_3D_NURBS_22 s)
    {
        MeshFilter mf = s.GetComponent<MeshFilter>();
        if (mf == null) mf = Undo.AddComponent<MeshFilter>(s.gameObject);
        MeshRenderer mr = s.GetComponent<MeshRenderer>();
        if (mr == null) mr = Undo.AddComponent<MeshRenderer>(s.gameObject);
        if (mr.sharedMaterial == null) mr.sharedMaterial = NewMaterial(s.name);

        s.OrientClosedShape();   // a closed shape always faces outward
        s.BuildMeshArrays(8, out Vector3[] verts, out Vector3[] norms, out int[] tris);
        Mesh old = mf.sharedMesh;
        if (verts.Length == 0)
        {
            mf.sharedMesh = null;
            if (old != null) Object.DestroyImmediate(old);
            return;
        }

        int count = verts.Length;
        Vector3[] allVerts = new Vector3[count * 2];
        Vector3[] allNorms = new Vector3[count * 2];
        for (int i = 0; i < count; i++)
        {
            allVerts[i] = verts[i];
            allNorms[i] = norms[i];
            allVerts[count + i] = verts[i];
            allNorms[count + i] = -norms[i];
        }
        int[] allTris = new int[tris.Length * 2];
        for (int q = 0; q < tris.Length; q += 3)
        {
            allTris[q] = tris[q];
            allTris[q + 1] = tris[q + 1];
            allTris[q + 2] = tris[q + 2];
            allTris[tris.Length + q] = tris[q + 2] + count;
            allTris[tris.Length + q + 1] = tris[q + 1] + count;
            allTris[tris.Length + q + 2] = tris[q] + count;
        }

        Mesh mesh = new Mesh { name = s.name + " surface", indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
        mesh.vertices = allVerts;
        mesh.normals = allNorms;
        mesh.triangles = allTris;
        mesh.RecalculateBounds();
        mf.sharedMesh = mesh;
        if (old != null) Object.DestroyImmediate(old);
        EditorUtility.SetDirty(s);
    }

    static Material NewMaterial(string baseName)
    {
        Shader shader = Shader.Find("Standard");
        if (shader == null)
        {
            Debug.LogError("Shader not found: Standard");
            return null;
        }
        const string folder = "Assets/Surface_3D_NURBS_22/Generated";
        if (!AssetDatabase.IsValidFolder(folder))
            AssetDatabase.CreateFolder("Assets/Surface_3D_NURBS_22", "Generated");
        string path = AssetDatabase.GenerateUniqueAssetPath(folder + "/" + baseName + "_Surface.mat");
        Material mat = new Material(shader);
        AssetDatabase.CreateAsset(mat, path);
        return mat;
    }
}
#endif




