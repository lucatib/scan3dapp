# Reconstruction from photos

This is the pipeline of the native Android app's **Handheld · AR** mode, the one tested on a phone. The web app's
**Walk around · AR** follows the same approach on the server, with WebXR in place of ARCore and no live surface; the
printed-mat modes share the geometry step, with the poses read from the mat.

Most Android phones have no depth sensor: ARCore's depth is estimated from camera motion, and on real scans
it put the table up to 2 cm off and drifted over a loop around the object. So ARCore only **locates** the object;
the **photos** measure it.

| Role | Source |
|---|---|
| Where the object is (a box around it, the depth range to search, a first guess of the table) | ARCore depth points around the crosshair target |
| Camera poses | ARCore's pose of every photo as the **starting guess**, corrected from the photos themselves (bundle adjustment on matched corners, during the scan) |
| Geometry | Photo stereo (plane sweep) fused in a **TSDF voxel volume**, completed into a solid by **space carving** |
| Table | The lowest flat level of the photo surface with the object standing on it (ARCore only narrows the search to ±8 cm) |
| Appearance | **Photo patches**: every triangle is textured from the photo that sees it best |

The [diagram in the README](../README.md#how-it-works) shows the whole flow.

## During the scan

- **Photos**: up to 90, one every 0.5 s, from the largest CPU camera image up to 1920×1080 that supports depth. Each
  photo keeps a 960 px grayscale copy in memory, its **corners** (for pose refinement) and its **sharpness** (mean
  squared gradient). Photos under half the scan's median sharpness count as motion-blurred: they are not used for
  depth, poses or texture, and the status line asks to move slower.
- **Pose refinement** runs every 8 new photos on a background worker. Up to 48 sharp photos spread over the scan are
  matched to their 3 closest partners by angle (800 corners each, epipolar search guided by the ARCore poses),
  triangulated and bundle-adjusted in two rounds, with ARCore's camera centres as soft priors (scale and gravity stay
  ARCore's). A result that turns the photos by more than 3° (median) is rejected: ARCore is off by about 1°, and a
  blurred close pass once produced a 10° "correction". Photos between refinements take the correction of the nearest
  refined photo.
- **Live surface**: each new photo becomes a depth map of the object box (its crop at most 256 px, depth hypotheses
  about one pixel of disparity apart), is cross-checked against the recent maps and fused into a 3 mm TSDF. The surface
  is shown where at least 3 depth maps saw it, cut from the table, and drawn lit over the camera image in place of the
  ARCore points. After every pose refinement the stored maps are fused again with the new poses, so layers ARCore's
  drift put side by side merge. The overlay is drawn through the newest photo's correction, back in ARCore's frame.

## On Finish (about 3.4–4.6 s on a Galaxy S23 Ultra)

1. Take the photos of the last pose refinement (the only ones with bundle-adjusted poses); refine again only if the
   last photos went unrefined.
2. Crop to the live surface's extent plus 2.5 cm (or ARCore's box, at most ±12 cm around the target), compute 8 depth
   maps (crops at most 384 px), keep the pixels two other maps confirm, and fuse them in a 3 mm TSDF.
3. **Table**: going up from the lowest level within 8 cm of ARCore's table, the first with a real share of the surface
   and part of the object above it; if the photos saw no floor, ARCore's table.
4. **Space carving**: a voxel above the table that no depth map sees through, and that two see behind a surface of
   the object, is solid. Walls stand where the photos start seeing the table beside them, unmatched patches fill, the
   underside closes. The measured TSDF surface wins where it exists, except near the table, where it is floor.
5. Extract the mesh (Surface Nets), keep the sizeable parts above the table, and flatten the base onto the table.
6. **Texture**: each triangle takes the photo that sees it most head-on and closest, unoccluded; triangles no photo
   shows clearly take the best photo facing them. Saved as `model.obj` + `model.mtl` pointing at the session's JPEGs.

If the photos give no usable surface, the scan falls back to the ARCore depth cloud cut from the table.

[← Back to the README](../README.md)
