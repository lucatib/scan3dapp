# Scan3D

![The Scan3D web app in three steps: calibrate, turn the piece, get the model](docs/images/hero.png)

Scan3D turns a phone into a 3D scanner. The goal is **STEP (B-Rep) solids that open as editable bodies in CAD tools such
as Autodesk Fusion**, not just point clouds or meshes. Today it produces meshes.

It comes as two apps:

- **Scan3D web app**: one installable web app (PWA) for **both Android and iPhone**. It scans with the camera, so it
  needs no LiDAR and no store.
- **Scan3D iPhone app**: an additional native app, **only for iPhone**, for what a web page cannot reach: the **LiDAR** and
  **TrueDepth** sensors. The web app links to it; the two exchange no data.

<p align="center"><img src="docs/images/scan.webp" width="720" alt="A toy duck turning on the printed mat, next to the 3D model reconstructed from it"></p>

*Left, what the camera sees; right, the model the web app made from it. The app and its reconstruction are real; the
duck and the camera are simulated.*

Website: [qbtapp.com/scan3d](https://qbtapp.com/scan3d/)

> **Status: work in progress.** Neither app has been tested on a real phone yet. The photo reconstruction was developed
> and tested on a phone with the [native Android app](docs/android-app.md), which is still in this repository.

| | Built from | State |
|---|---|---|
| **Web app** (Android, iPhone) | `Scanner.Web`, `Scanner.Web.Client` | Full scans pass on synthetic pictures; not yet run on a phone |
| **iPhone app** (LiDAR, TrueDepth) | `Scanner.App`, iOS target | Builds and starts in the iPhone simulator; its sensor modes have not run on a device |
| **Native Android app** | `Scanner.App`, Android target | Handheld scan tested on a Galaxy S23 Ultra; its printed-mat mode has not run on a device |
| **STEP export** | `Scanner.Brep` | Tested library, not yet wired into any app |

## How it works

The handheld scan of the native Android app, explained in [Reconstruction from photos](docs/reconstruction.md):

```
ARCore ─► photo + pose (every 0.5 s) ─► corners, sharpness ─► pose refinement (every 8 photos, background)
  │                                                                  │ refined poses
  └─► depth points ─► object box, table guess                        ▼
                           │                   live: 1 depth map per photo ─► live TSDF ─► lit surface over the camera
                           ▼                                                  (fused again after every refinement)
                  Finish: 8 depth maps (refined poses) ─► TSDF ─► space carving ─► mesh cut from the table
                                                                ─► flat base ─► photo-patch texture ─► model.obj
```

## Documentation

| Topic | What it covers |
|---|---|
| [Scan modes](docs/scan-modes.md) | Every mode, the phone it needs, where geometry and poses come from |
| [Web app](docs/web-app.md) | How it works, how to scan, how to run the server |
| [Printed mat](docs/printed-mat.md) | The dot mat for turntable scans: sizes and printing |
| [iPhone app](docs/iphone-app.md) | LiDAR and TrueDepth modes, how to scan, how to build |
| [Native Android app](docs/android-app.md) | Handheld and mat modes, how to scan, known limits, how to build |
| [Reconstruction from photos](docs/reconstruction.md) | The pipeline from photos to a textured mesh |
| [Session format](docs/session-format.md) | The files of a saved scan |
| [Development](docs/development.md) | Requirements, tests, libraries, repository layout |
| [Roadmap](docs/roadmap.md) | What is not implemented yet, and the design documents |

## Quick start

With the .NET SDK 10, start the web app on `http://localhost:5039`:

```bash
dotnet run --project src/Scanner.Web
```

A phone needs a trusted HTTPS address to open the camera. Run the tests:

```bash
dotnet test Scan3D.slnx
```

## License

[MIT](LICENSE) © 2026 Luca Tiburzio
