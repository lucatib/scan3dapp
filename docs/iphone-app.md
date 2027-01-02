# iPhone app

The iOS target of `Scanner.App` (`Platforms/iOS`), for iOS 15 or later. It is not in the App Store.

- **Handheld · LiDAR**: ARKit's scene mesh is cut around the target, with depth frames and photos saved in the
  [session format](session-format.md) and the model textured from the photos.
- **Turntable · TrueDepth** (`TurntableFusion`): the phone stands still, screen towards the piece about 25 cm away. The table is
  the plane with nothing behind it in the first frame; it and everything beyond 12 cm of the target are cut away, so
  only the turning piece is left. Point-to-plane ICP (`RigidAligner`) aligns each frame to the points fused so far,
  starting from the last frame's motion; frames that fit badly are skipped. The model comes out upright, standing on
  y = 0, and a photo every 15° of turn textures it.
- **Turntable · LiDAR** (`LidarMatTurntable`): the phone stands still on the stand of the
  [motorised turntable](https://github.com/lucatib/scan3d_turntable), back towards the platter, whose black inserts are the mat's dot ring.
  AVFoundation's LiDAR depth camera gives synchronized depth and camera images; each image is posed from the ring
  (as the printed mat), so the depth goes straight into a TSDF in the platter's frame, the platter and everything
  beyond 10 cm of its axis cut away. A ring pose whose platter the depth puts more than 6 mm off y = 0 is refused (a
  misread ring). While the ring is hidden, ICP against the points fused so far carries the pose on from the last
  one, predicted by the turn rate; the next ring pose removes any drift. A photo every 10° (ring poses only)
  textures the model.
- **Preview**: the finished model in SceneKit.

## Use

**Handheld · LiDAR**: aim the crosshair at the piece on a table, press **Start**, walk around it, then **Finish**.

**Turntable · TrueDepth**: stand the phone about 25 cm from the piece, screen towards it, crosshair on the
piece; press **Start**, turn the piece one full turn without your hand in view (a turntable is best), then **Finish**.

**Turntable · LiDAR**: put the phone on the turntable's stand, back towards the platter, tilted so the
whole dot ring is in view (about 25 cm, 30° down), and the piece inside the groove. The status says when the ring is
found; press **Start**, run the turntable through a full turn (the status counts the degrees covered), then **Finish**.

## Build

Without a Mac, run the **iPhone app** workflow. It builds on GitHub's Macs, starts the app in the simulator and leaves the
artifact `Scan3D-iPhone-unsigned`, an `.ipa` to sign with your own Apple ID:

```bash
gh workflow run ios.yml
```

On a Mac the `net10.0-ios` target is added automatically. On Windows it needs a paired Mac and `-p:EnableIos=true`
(without a Mac, `-t:Compile` still type-checks the iOS code):

```bash
dotnet build src/Scanner.App -f net10.0-ios -p:EnableIos=true
```

[← Back to the README](../README.md)
