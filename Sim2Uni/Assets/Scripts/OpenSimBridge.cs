// Unity side of the OpenSim bridge. Pure renderer: no biomechanics here.
// Requires NativeWebSocket: Package Manager > Add from git URL:
//   https://github.com/endel/NativeWebSocket.git#upm
//
// Setup: put this on an always-active object. Assign `root` (the object that
// ARPlaceAndScale moves/scales), plus a bone material, and a vertex-colour
// material (e.g. a simple unlit shader) for muscles/GRFs.
using System;
using System.Collections;
using System.IO;
using NativeWebSocket;
using UnityEngine;
using UnityEngine.Networking;
using UnityEngine.Rendering;

[Serializable] class Header { public string type; }
[Serializable] class MeshInfo { public int body; public string file; public float[] scale; }
[Serializable] class ModelMsg
{
    public string[] bodies; public MeshInfo[] meshes; public string[] muscles;
    public int plates; public float t0, t1;
}
[Serializable] class FrameMsg
{
    public float t; public float[] b; public float[] m; public int[] mc;
    public float[] a; public float[] g;
}

public class OpenSimBridge : MonoBehaviour
{
    [Header("Connection (PC's LAN IP)")]
    public string host = "";              // set to the PC's LAN IP in the Inspector
    public int wsPort = 8765, httpPort = 8000;

    [Header("Rendering")]
    public Transform root;
    public Material boneMaterial, lineMaterial;
    public float muscleWidth = 0.006f, grfWidth = 0.012f;
    public float forceScale = 0.001f;           // metres of arrow per Newton
    public Color muscleLow = new Color(0.2f, 0.4f, 1f), muscleHigh = Color.red;
    public Color grfColor = Color.yellow;

    public float T0 { get; private set; }
    public float T1 { get; private set; }
    public float CurrentTime { get; private set; }

    WebSocket ws;
    Transform[] bodies;
    LineRenderer[] muscleLines, grfLines;
    Vector3[] buf = new Vector3[64];

    async void Start()
    {
        ws = new WebSocket($"ws://{host}:{wsPort}");
        ws.OnOpen += () => Debug.Log("OpenSim bridge connected");
        ws.OnError += e => Debug.LogError("WS error: " + e);
        ws.OnClose += c => Debug.Log("WS closed: " + c);
        ws.OnMessage += OnMessage;
        await ws.Connect();
    }

    void Update()
    {
#if !UNITY_WEBGL || UNITY_EDITOR
        ws?.DispatchMessageQueue();
#endif
    }

    async void OnDestroy() { if (ws != null) await ws.Close(); }

    // ---- commands to the PC -------------------------------------------------
    void Send(string json) { if (ws != null && ws.State == WebSocketState.Open) ws.SendText(json); }
    public void Play()  => Send("{\"cmd\":\"play\"}");
    public void Pause() => Send("{\"cmd\":\"pause\"}");
    public void Seek(float t) => Send("{\"cmd\":\"seek\",\"t\":" + t.ToString("F3", System.Globalization.CultureInfo.InvariantCulture) + "}");
    public void SetSpeed(float v) => Send("{\"cmd\":\"speed\",\"v\":" + v.ToString("F3", System.Globalization.CultureInfo.InvariantCulture) + "}");

    // ---- incoming -------------------------------------------------------------
    void OnMessage(byte[] bytes)
    {
        string json = System.Text.Encoding.UTF8.GetString(bytes);
        string type = JsonUtility.FromJson<Header>(json).type;
        if (type == "model") BuildModel(JsonUtility.FromJson<ModelMsg>(json));
        else if (type == "frame" && bodies != null) ApplyFrame(JsonUtility.FromJson<FrameMsg>(json));
    }

    void BuildModel(ModelMsg m)
    {
        // clear any previous rig
        foreach (Transform c in root) Destroy(c.gameObject);
        T0 = m.t0; T1 = m.t1;

        bodies = new Transform[m.bodies.Length];
        for (int i = 0; i < bodies.Length; i++)
        {
            var go = new GameObject(m.bodies[i]);
            go.transform.SetParent(root, false);
            bodies[i] = go.transform;
        }
        foreach (var mi in m.meshes) StartCoroutine(LoadMesh(mi));

        muscleLines = new LineRenderer[m.muscles.Length];
        for (int i = 0; i < muscleLines.Length; i++)
            muscleLines[i] = MakeLine(m.muscles[i], muscleWidth);

        grfLines = new LineRenderer[m.plates];
        for (int i = 0; i < grfLines.Length; i++)
        {
            grfLines[i] = MakeLine("GRF" + i, grfWidth);
            grfLines[i].startColor = grfLines[i].endColor = grfColor;
            grfLines[i].positionCount = 2;
        }
    }

    LineRenderer MakeLine(string name, float width)
    {
        var go = new GameObject(name);
        go.transform.SetParent(root, false);
        var lr = go.AddComponent<LineRenderer>();
        lr.useWorldSpace = false;          // follows AR placement + scale
        lr.material = lineMaterial;
        lr.widthMultiplier = width;
        lr.numCapVertices = 2;
        lr.shadowCastingMode = ShadowCastingMode.Off;
        return lr;
    }

    IEnumerator LoadMesh(MeshInfo mi)
    {
        using var req = UnityWebRequest.Get($"http://{host}:{httpPort}/{mi.file}");
        yield return req.SendWebRequest();
        if (req.result != UnityWebRequest.Result.Success)
        {
            Debug.LogWarning($"mesh {mi.file}: {req.error}");
            yield break;
        }
        byte[] d = req.downloadHandler.data;
        int nv = BitConverter.ToInt32(d, 0), nt = BitConverter.ToInt32(d, 4);
        var f = new float[nv * 3];
        Buffer.BlockCopy(d, 8, f, 0, nv * 12);
        var v = new Vector3[nv];
        for (int i = 0; i < nv; i++) v[i] = new Vector3(f[3 * i], f[3 * i + 1], f[3 * i + 2]);
        var idx = new int[nt * 3];
        Buffer.BlockCopy(d, 8 + nv * 12, idx, 0, nt * 12);

        var mesh = new Mesh { indexFormat = IndexFormat.UInt32 };
        mesh.vertices = v; mesh.triangles = idx;
        mesh.RecalculateNormals(); mesh.RecalculateBounds();

        var go = new GameObject(mi.file);
        go.transform.SetParent(bodies[mi.body], false);
        go.transform.localScale = new Vector3(mi.scale[0], mi.scale[1], mi.scale[2]);
        go.AddComponent<MeshFilter>().sharedMesh = mesh;
        go.AddComponent<MeshRenderer>().sharedMaterial = boneMaterial;
    }

    void ApplyFrame(FrameMsg f)
    {
        CurrentTime = f.t;
        for (int i = 0; i < bodies.Length; i++)
        {
            int o = i * 7;
            bodies[i].localPosition = new Vector3(f.b[o], f.b[o + 1], f.b[o + 2]);
            bodies[i].localRotation = new Quaternion(f.b[o + 3], f.b[o + 4], f.b[o + 5], f.b[o + 6]);
        }

        int p = 0;
        for (int k = 0; k < muscleLines.Length; k++)
        {
            int n = f.mc[k];
            if (buf.Length < n) buf = new Vector3[n * 2];
            for (int i = 0; i < n; i++, p += 3) buf[i] = new Vector3(f.m[p], f.m[p + 1], f.m[p + 2]);
            var lr = muscleLines[k];
            lr.positionCount = n;
            lr.SetPositions(buf);
            lr.startColor = lr.endColor = Color.Lerp(muscleLow, muscleHigh, Mathf.Clamp01(f.a[k]));
        }

        for (int k = 0; k < grfLines.Length; k++)
        {
            int o = k * 6;
            var pt = new Vector3(f.g[o], f.g[o + 1], f.g[o + 2]);
            var force = new Vector3(f.g[o + 3], f.g[o + 4], f.g[o + 5]);
            grfLines[k].enabled = force.magnitude > 5f;
            grfLines[k].SetPosition(0, pt);
            grfLines[k].SetPosition(1, pt + force * forceScale);
        }
    }
}
