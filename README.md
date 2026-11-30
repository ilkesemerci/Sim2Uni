# Sim2Uni

A bridge between **OpenSim** and **Unity AR**: OpenSim computes the musculoskeletal poses, and the bones, muscles and ground reaction forces are streamed to a Unity AR app on a phone.

> Work in progress.

## Layout

| Path | What it is |
|------|------------|
| `opensim_bridge_server.py` | Python server. Runs the OpenSim model, streams frames as JSON over WebSocket (`:8765`) and serves the converted bone meshes over HTTP (`:8000`). Takes play / pause / seek / speed / loop commands from the phone. |
| `Sim2Uni/` | Unity project (URP, AR Foundation / ARKit). `Assets/Scripts/OpenSimBridge.cs` is the client; `Arplaceandscale.cs` places and scales the model in AR. |

## Running the bridge

Needs the OpenSim Python package, plus:

```
pip install websockets numpy vtk
```

```
python opensim_bridge_server.py --model <model>.osim \
    --motion <ik>.mot --grf <grf>.mot \
    --geometry-dir "<OpenSim install>/Geometry" [--activations <so_activation>.sto]
```

Then set the server's LAN IP in the `host` field of the `OpenSimBridge` component in Unity.

Coordinates are converted on the server: OpenSim (x fwd, y up, z right, right-handed) → Unity (x, y, −z, left-handed).
