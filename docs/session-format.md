# Session format

`Scanner.App` saves each scan as a folder under its data directory (`<AppData>/sessions/<id>/`):

| Path | Contents |
|---|---|
| `manifest.json` | Format version (2), id, creation time, device model, frame/point/photo counts, target point, support-plane height and fitted plane coefficients/margin |
| `model.obj` + `model.mtl` | The textured model (metres, world frame, +Y up): one material per photo used, pointing at `photos/NNNNNN.jpg`, so the folder opens as a textured mesh in Blender, MeshLab and other OBJ viewers |
| `points.ply` | The model's vertices, or the isolated ARCore depth cloud when the photos gave no model |
| `frames/NNNNNN.frame` | Binary depth frame: `S3DF` magic, intrinsics, timestamp, camera→world matrix, depth as uint16 mm, optional confidence bytes (little-endian) |
| `photos/NNNNNN.jpg` + `.json` | Camera photo with its intrinsics, camera→world pose (on Android handheld, ARCore's, not refined), timestamp and display rotation |

The manifest `PhotoPointCount` is the number of model vertices (0 for a depth-only result); older sessions default to
zero and remain readable.

`ScanArchive.Export` zips a session folder into a portable `.scan` file. Version 1 sessions (without photos)
still load.

[← Back to the README](../README.md)
