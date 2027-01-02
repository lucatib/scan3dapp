# Development

## Requirements

- **To build**: the **.NET SDK 10** (developed with 10.0.401). `Scanner.App` also needs the .NET MAUI workloads
  (`dotnet workload install maui-android maui-windows`) and the Android SDK.
- **Web app**: a current browser on Android or iPhone, and a trusted HTTPS address for the server: browsers open the camera only
  on a secure page. **Walk around · AR** needs Chrome on an ARCore phone.
- **iPhone app**: iOS 15 or later, and an iPhone with LiDAR or the front TrueDepth camera, depending on the mode. Building
  it needs a Mac with Xcode, or [GitHub's Macs](iphone-app.md#build).
- **Native Android app**: Android 7.0+ (API 24) on a phone that supports ARCore with the Depth API, with Google Play
  Services for AR (the app prompts for it). The ARCore binding is
  [`Vapolia.Google.ARCore`](https://www.nuget.org/packages/Vapolia.Google.ARCore) 1.47.1.

## Build and test

All projects build with warnings treated as errors. Libraries, web app and tests:

```bash
dotnet test Scan3D.slnx
```

Each app has its own build steps: [web app](web-app.md#run), [iPhone app](iphone-app.md#build), [native Android app](android-app.md#build).

## Libraries

Platform-independent, `net10.0`, unit tested.

| Project | Contents |
|---|---|
| `Scanner.Capture` | `DepthFrame` / `CameraIntrinsics` / `PhotoView`, ARCore pose and intrinsics conversions, depth back-projection, voxel point accumulator, support-plane fit, object isolation, PLY read/write, session writer/reader, binary frame codec, textured model OBJ/MTL read/write, `.scan` zip export, live-scan state machine |
| `Scanner.Core` | **Turntable**: printed-mat code, dot detection and pose (`TurntableMat`, `MatDetector`, `MatPose`, `MatTurntableScan`), camera calibration from it (`MatCalibration`), ICP and TrueDepth fusion (`RigidAligner`, `TurntableFusion`), LiDAR fusion posed by the dot ring (`LidarMatTurntable`). **Sensor mesh**: cutting the piece from a LiDAR mesh (`SensorMesh`). **Photogrammetry**: corners, guided matching, tracks, triangulation, bundle adjustment, pose refinement (`PoseRefiner`, `LivePoses`), plane-sweep stereo, depth-map cross-checking, photo sharpness, voxel reconstruction (`PhotoVoxelReconstruction`), live reconstruction (`LiveReconstruction`, `LivePhotogrammetry`). **Fusion and meshing**: sparse TSDF (8³ blocks), space carving, Surface Nets, mesh cleanup. **Texturing**: photo-patch texturing. **Segmentation**: sequential RANSAC for planes and cylinders with least-squares refinement. Synthetic SDF shapes and renderers for tests |
| `Scanner.Brep` | B-Rep model (vertices, edges, loops, faces, solid) with a validator, builders for **convex polyhedra** (from planes) and **tubes** (cylinder with optional coaxial hole), and a **STEP AP214 writer** (ISO 10303-21, millimetres) |
| `Scanner.Desktop` | `scan3d-process`: reprocesses a session or `.scan` file on a PC (the earlier point-cloud pipeline, not yet the voxel/texture one) |

## Repository layout

```
Scan3D.slnx                 Solution with the libraries, web app and tests (Scanner.App is built separately)
.github/workflows/ios.yml   Builds the iPhone app on GitHub's Macs
Directory.Build.props       Nullable, latest C#, TreatWarningsAsErrors for every project
src/
  Scanner.Capture/          Capture model, point clouds, sessions        (no dependencies)
  Scanner.Core/             Fusion, meshing, segmentation                (→ Capture)
  Scanner.Brep/             B-Rep model, builders, STEP writer           (→ Core)
  Scanner.Desktop/          scan3d-process, PC reprocessing tool         (→ Core)
  Scanner.Web/              Web backend: sessions, calibration, reconstruction (→ Core, Web.Client)
  Scanner.Web.Client/       Blazor WebAssembly app; camera, WebXR and viewer in wwwroot/js
  Scanner.App/              .NET MAUI app: iPhone app, native Android app (→ Capture, Core)
    Platforms/Android/      ARCore session, depth/camera readers, GLES renderers (camera, points, live surface,
                            textured model), the mat turntable camera
    Platforms/iOS/          ARKit LiDAR scan (mesh, depth, photos), TrueDepth and LiDAR depth capture, SceneKit preview
tests/
  Scanner.Capture.Tests/    xUnit
  Scanner.Core.Tests/       xUnit, incl. synthetic scans of known shapes
  Scanner.Brep.Tests/       xUnit, incl. a STEP syntax checker
  Scanner.Desktop.Tests/    xUnit
  Scanner.Web.Tests/        xUnit, incl. a synthetic scan through the web API
docs/
  *.md                      One page per topic, listed in the README
  superpowers/              Design specs and plans
  arcore-binding-notes.md   Notes on the ARCore .NET binding and its quirks
  images/                   Pictures for the README
  turntable-mat.svg         Printed mat, Ø 176 mm ring (fits A4, print at 100 %)
```

[← Back to the README](../README.md)
