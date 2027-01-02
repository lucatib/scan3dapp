# Native Android app

The Android target of `Scanner.App`. The handheld scan gives a **textured, closed mesh** in a few seconds, all on the
phone, with a live view of the surface while scanning.

- **Handheld · AR**: a crosshair and Start / Pause / Resume / Finish. Start picks the **target** under the crosshair
  (ARCore hit test). Depth frames are accumulated at ~5 Hz (5 mm voxels, 0.10–1.50 m, ARCore confidence) once three
  frames agree on the surface height, and are saved.
- **Turntable · printed mat** (`MatTurntableScan`): the mat is posed in every photo, a photo is kept every 5° of turn,
  and Finish runs the voxel reconstruction and texturing on them.
- **Preview**: the textured model (drag to rotate, pinch to zoom), or the point cloud when there is no model.

`Scanner.App` also builds for Windows, where its views only show a placeholder message.

The pipeline behind the handheld scan is in [Reconstruction from photos](reconstruction.md).

## Use

Objects with print or texture work best for every photo mode; shiny or transparent ones do not.

**Handheld · AR**:
1. Put the object on a table and open the app; grant camera permission and install ARCore services if asked.
2. Move the phone a little so ARCore tracks, aim the crosshair at the object and press **Start**.
3. Walk slowly around the object, keeping it in view, about 30–50 cm away. After about 10 s its surface appears over
   the camera image and grows as you go round. If the status line says the photos are blurred, move slower.
4. Press **Finish**. After a few seconds the textured model opens (drag to rotate, pinch to zoom).

Leaving the scan page before pressing Finish discards the unfinished session.

**Turntable · printed mat**: print the Ø 210 mm mat, put the piece inside the dashed circle and the phone on a stand
with the whole ring in view (about 30 cm away, looking down at 25–40°). The status says when the mat is found; press
**Start**, turn the mat slowly or in small steps through a full turn (the status counts the degrees covered), then
**Finish**.

## Known limits

Seen with the native Android app, the one tested on a phone:
- Shiny or transparent objects (a metal-and-glass jar) give the photos nothing to match.
- Moving fast blurs the photos, and coming very close makes the object fill the frame. Both are handled (blurred photos
  are skipped, close crops are scaled down) but cost detail.
- A thin fringe of floor can remain where few photos saw the table beside the object; the underside is untextured.
- The live surface appears about 10 s into the scan (it waits for three depth maps to agree).

## Build

Build a Release APK (the reconstruction is several times slower in Debug), then install it over the
existing app on a connected device (USB or Wi-Fi debugging):

```bash
dotnet build src/Scanner.App -f net10.0-android -c Release
```

```bash
adb install -r src/Scanner.App/bin/Release/net10.0-android/com.scan3d.scanner-Signed.apk
```

`install -r` updates in place and keeps the scans. `dotnet build -t:Run` in Release uninstalls the app first, which
**deletes every scan on the phone**. The app is debuggable in Release too, so sessions can be pulled for analysis:

```bash
adb exec-out run-as com.scan3d.scanner tar -cf - -C files sessions > sessions.tar
```

(`exec-out`, not `shell`: `adb shell` translates line endings and corrupts binary files.)

Windows placeholder build:

```bash
dotnet build src/Scanner.App -f net10.0-windows10.0.19041.0
```

[← Back to the README](../README.md)
