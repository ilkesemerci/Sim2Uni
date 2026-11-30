#!/usr/bin/env python3
"""
OpenSim -> Unity AR bridge (hybrid step 1).

 - Computes poses / muscle paths with OpenSim for any time t (live per tick)
 - Streams frames as JSON over WebSocket (default :8765)
 - Serves converted bone meshes over HTTP (default :8000)
 - Accepts commands from the phone: play / pause / seek / speed / loop

Install:  pip install websockets numpy vtk      (+ the OpenSim python package)
Run:
  python opensim_bridge_server.py --model subject01.osim \
      --motion subject01_walk1_ik.mot --grf subject01_walk1_grf.mot \
      --geometry-dir "<OpenSim install>/Geometry" [--activations so_activation.sto]

Coordinate convention sent to Unity (all already converted):
  OpenSim (x fwd, y up, z right, right-handed) -> Unity (x, y, -z), left-handed.
"""

"""
Don't forget to run it in opensim env.
Set-ExecutionPolicy -Scope Process Bypass
cd <repo root>
.\osimenv\Scripts\Activate.ps1

The command for running.
python opensim_bridge_server.py `
  --model "<models dir>\Gait2392_Simbody\gait2392_simbody_scaled.osim" `
  --motion "<models dir>\Gait2392_Simbody\subject01_walk1_ik.mot" `
  --grf "<models dir>\Gait2392_Simbody\subject01_walk1_grf.mot" `
  --geometry-dir "<OpenSim install>\Geometry"
"""
import argparse, asyncio, functools, json, math, os, threading, time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
if hasattr(os, 'add_dll_directory') and os.path.isdir(r'C:\OpenSim 4.6\bin'):
    os.add_dll_directory(r'C:\OpenSim 4.6\bin')
import opensim as osim
import vtk
import websockets
from vtk.util.numpy_support import vtk_to_numpy


# ---------------------------------------------------------------- file helpers
def read_table(path):
    """Read an OpenSim .mot/.sto -> (labels, data[n, ncols], in_degrees)."""
    with open(path) as f:
        lines = f.read().splitlines()
    end = next(i for i, l in enumerate(lines) if l.strip().lower() == "endheader")
    in_deg = any(l.strip().lower().startswith("indegrees=yes") for l in lines[:end])
    labels = lines[end + 1].split()
    data = np.array([[float(x) for x in l.split()] for l in lines[end + 2:] if l.strip()])
    return labels, data, in_deg


def export_mesh(vtp_path, out_path):
    """vtp -> binary [int32 nv, int32 nt, float32 v[3nv], int32 idx[3nt]] in Unity axes."""
    r = vtk.vtkXMLPolyDataReader()
    r.SetFileName(vtp_path)
    r.Update()
    tri = vtk.vtkTriangleFilter()
    tri.SetInputData(r.GetOutput())
    tri.Update()
    pd = tri.GetOutput()
    v = vtk_to_numpy(pd.GetPoints().GetData()).astype(np.float32)
    f = vtk_to_numpy(pd.GetPolys().GetData()).reshape(-1, 4)[:, 1:].astype(np.int32)
    v[:, 2] *= -1            # z mirror (OpenSim -> Unity)
    f = f[:, [0, 2, 1]]      # mirroring flips winding; flip back. Remove if bones look inside-out.
    with open(out_path, "wb") as fh:
        fh.write(np.array([len(v), len(f)], dtype=np.int32).tobytes())
        fh.write(np.ascontiguousarray(v).tobytes())
        fh.write(np.ascontiguousarray(f).tobytes())


def r4(x):
    return round(float(x), 4)


# ---------------------------------------------------------------------- bridge
class Bridge:
    def __init__(self, a):
        self.a = a
        self.model = osim.Model(a.model)
        self.state = self.model.initSystem()
        self.cs = self.model.getCoordinateSet()

        bs = self.model.getBodySet()
        self.bodies = [bs.get(i) for i in range(bs.getSize())]
        ms = self.model.getMuscles()
        self.muscles = [ms.get(i) for i in range(ms.getSize())]

        # motion (generalized coordinates)
        labels, data, self.in_deg = read_table(a.motion)
        self.mt = data[:, 0]
        self.coords = []  # (coord object, column, is_rotational)
        for j, name in enumerate(labels[1:], start=1):
            if self.cs.contains(name):
                c = self.cs.get(name)
                self.coords.append((c, data[:, j], c.getMotionType() == osim.Coordinate.Rotational))
        self.t0, self.t1 = float(self.mt[0]), float(self.mt[-1])

        # ground reaction forces (optional)
        self.plates = []
        if a.grf:
            gl, gd, _ = read_table(a.grf)
            self.gt = gd[:, 0]
            for l in gl:
                if l.endswith("ground_force_vx"):
                    pre = l[:-2]
                    cols = [gl.index(pre + s) for s in ("px", "py", "pz", "vx", "vy", "vz")]
                    self.plates.append([gd[:, c] for c in cols])

        # muscle activations (optional, e.g. Static Optimization output .sto)
        self.act = {}
        if a.activations:
            al, ad, _ = read_table(a.activations)
            self.at = ad[:, 0]
            for j, n in enumerate(al[1:], start=1):
                self.act[n] = ad[:, j]

        self.meshes = self._export_meshes()
        self.clients = set()
        self.playing, self.loop, self.speed = True, True, 1.0
        self.t, self.dirty = self.t0, True

    # ------------------------------------------------------------- static data
    def _export_meshes(self):
        os.makedirs(self.a.mesh_dir, exist_ok=True)
        model_dir = os.path.dirname(os.path.abspath(self.a.model))
        search = [self.a.geometry_dir, model_dir, os.path.join(model_dir, "Geometry")]
        body_index = {b.getName(): i for i, b in enumerate(self.bodies)}
        out, missing = [], set()
        # walk every component; pick the Mesh ones and look up the body they are attached to
        for comp in self.model.getComponentsList():
            mesh = osim.Mesh.safeDownCast(comp)
            if mesh is None:
                continue
            fname = mesh.getFrame().getName()
            if fname not in body_index:          # e.g. the treadmill on ground
                continue
            vtp = mesh.get_mesh_file()
            stem = os.path.splitext(os.path.basename(vtp))[0]
            dst = os.path.join(self.a.mesh_dir, stem + ".bin")
            if not os.path.exists(dst):
                src = next((os.path.join(d, vtp) for d in search
                            if os.path.exists(os.path.join(d, vtp))), None)
                if src is None:
                    missing.add(vtp)
                    continue
                export_mesh(src, dst)
            s = mesh.get_scale_factors()
            out.append({"body": body_index[fname], "file": stem + ".bin",
                        "scale": [r4(s.get(0)), r4(s.get(1)), r4(s.get(2))]})
        if missing:
            print("WARNING: bone files not found in", search, "->", sorted(missing))
        print(f"{len(out)} meshes ready")
        return out

    def model_msg(self):
        return {"type": "model",
                "bodies": [b.getName() for b in self.bodies],
                "meshes": self.meshes,
                "muscles": [m.getName() for m in self.muscles],
                "plates": len(self.plates),
                "t0": self.t0, "t1": self.t1}

    # ------------------------------------------------------------- per-frame
    def set_pose(self, t):
        for c, col, rot in self.coords:
            v = float(np.interp(t, self.mt, col))
            if rot and self.in_deg:
                v = math.radians(v)
            c.setValue(self.state, v, False)
        self.model.assemble(self.state)          # enforce constraints (patella etc.)
        self.model.realizePosition(self.state)

    def frame(self, t):
        self.set_pose(t)
        b = []
        for body in self.bodies:
            T = body.getTransformInGround(self.state)
            p = T.p()
            q = T.R().convertRotationToQuaternion()      # Simbody order: w, x, y, z
            w, x, y, z = (q.get(i) for i in range(4))
            b += [r4(p.get(0)), r4(p.get(1)), r4(-p.get(2)),
                  r4(-x), r4(-y), r4(z), r4(w)]            # mirror z: q -> (-x,-y,z,w)
        m, mc, a = [], [], []
        for mu in self.muscles:
            path = mu.getGeometryPath().getCurrentPath(self.state)
            n = path.getSize()
            mc.append(n)
            for i in range(n):
                loc = path.get(i).getLocationInGround(self.state)
                m += [r4(loc.get(0)), r4(loc.get(1)), r4(-loc.get(2))]
            col = self.act.get(mu.getName())
            a.append(r4(np.interp(t, self.at, col)) if col is not None else 0.0)
        g = []
        for pl in self.plates:
            px, py, pz, vx, vy, vz = (float(np.interp(t, self.gt, c)) for c in pl)
            g += [r4(px), r4(py), r4(-pz), r4(vx), r4(vy), r4(-vz)]
        return {"type": "frame", "t": r4(t), "b": b, "m": m, "mc": mc, "a": a, "g": g}

    # ------------------------------------------------------------- networking
    def on_cmd(self, c):
        cmd = c.get("cmd")
        if cmd == "play":
            self.playing = True
        elif cmd == "pause":
            self.playing = False
        elif cmd == "seek":
            self.t = min(max(float(c["t"]), self.t0), self.t1)
            self.dirty = True
        elif cmd == "speed":
            self.speed = float(c["v"])
        elif cmd == "loop":
            self.loop = bool(c["v"])

    async def handler(self, ws):
        self.clients.add(ws)
        print("client connected:", ws.remote_address)
        await ws.send(json.dumps(self.model_msg()))
        self.dirty = True
        try:
            async for raw in ws:
                self.on_cmd(json.loads(raw))
        finally:
            self.clients.discard(ws)

    async def playback(self):
        last = time.perf_counter()
        while True:
            await asyncio.sleep(1.0 / self.a.fps)
            now = time.perf_counter()
            dt, last = now - last, now
            if not self.clients:
                continue
            if self.playing:
                self.t += dt * self.speed
                if self.t > self.t1:
                    self.t = self.t0 if self.loop else self.t1
                    self.playing = self.loop
            elif not self.dirty:
                continue
            self.dirty = False
            websockets.broadcast(self.clients, json.dumps(self.frame(self.t)))


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--motion", required=True, help="IK result .mot")
    ap.add_argument("--grf", help="ground reaction .mot")
    ap.add_argument("--activations", help="muscle activation .sto (Static Optimization / CMC)")
    ap.add_argument("--geometry-dir", required=True)
    ap.add_argument("--mesh-dir", default="mesh_cache")
    ap.add_argument("--fps", type=float, default=60)
    ap.add_argument("--ws-port", type=int, default=8765)
    ap.add_argument("--http-port", type=int, default=8000)
    a = ap.parse_args()

    bridge = Bridge(a)

    handler = functools.partial(SimpleHTTPRequestHandler, directory=a.mesh_dir)
    httpd = ThreadingHTTPServer(("0.0.0.0", a.http_port), handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()

    print(f"Ready. WebSocket :{a.ws_port}, HTTP :{a.http_port}")
    async with websockets.serve(bridge.handler, "0.0.0.0", a.ws_port):
        await bridge.playback()


if __name__ == "__main__":
    asyncio.run(main())