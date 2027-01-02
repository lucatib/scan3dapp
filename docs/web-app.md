# Web app

`Scanner.Web.Client` is the Blazor WebAssembly app that runs in the browser; `Scanner.Web` is the ASP.NET Core server that
serves it and does the reconstruction.

- **Turntable · printed mat** (`/scan`): the browser does not report the lens, so `MatCalibration` first finds the focal
  length and principal point from 6 or more photos of the mat at different tilts, checked on held-out ones. A turn of
  the mat then gives the mesh, shown with its size, RMS, views and time. The server uses finer settings than a phone
  (`MatTurntableScan.FineOptions`: up to 36 depth maps, 2 mm voxels, a smoothed surface).
- **Walk around · AR** (`/walk`): WebXR gives the camera image with its pose, and rough depth points where it can; the
  server refines the poses and reconstructs (`XrScan`). Without readable camera images it sends the user to the printed
  mat.
- **Diagnostics** (`/diagnostics`): what the browser offers, a camera preview with its frame count, and a 20 s WebXR test
  that counts the views carrying pose, readable RGB and CPU depth at the same time.
- **Photos** travel to the server as grayscale and stay in its memory only: a random key per session, at most 4 sessions,
  deleted after 30 idle minutes or with **Delete photos and session**. The resulting mesh is untextured.

The mat itself is described in [Printed mat](printed-mat.md).

## Use

Objects with print or texture work best for every photo mode; shiny or transparent ones do not.

Open the server's address on the phone; to install it, use the browser's **Add to Home Screen**.

**Turntable · printed mat**:
1. Choose the ring size, print the mat at 100 % and press **Start**.
2. With the mat still, take at least 6 photos from different heights, some low and some from nearly above, then press
   **Calibrate**. Keep the same lens, zoom and phone orientation from here on.
3. Put the phone on a stand with the whole ring in view and the piece inside the ring. Press **Start the turn**, turn the
   mat through a full turn, then press **Stop** and **Reconstruct**.

**Walk around · AR**: press **Start walking**, keep the piece under the crosshair while you go all the way round it, then
press **Finish** and **Reconstruct**.

## Run

```bash
dotnet run --project src/Scanner.Web
```

It listens on `http://localhost:5039`. `localhost` counts as secure, a phone needs a trusted HTTPS address.

[← Back to the README](../README.md)
