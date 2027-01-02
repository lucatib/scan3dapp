# Printed mat

The mat is a ring of 36 dots, filled or with a hole, read as a code in which any 7 neighbours in a row (either way round)
are unique. `MatDetector` finds the dots and which ones they are; `MatPose` turns them into the camera pose in the mat's
frame, in metres, so the scan has true scale. There are two sizes:

| Ring | Page | Where to get it | Used by |
|---|---|---|---|
| Ø 176 mm | 200 mm, fits A4 | Web app, or [turntable-mat.svg](turntable-mat.svg) | Web app (default) |
| Ø 210 mm | 240 mm, needs A3 | Web app, or the native Android app's share button | Web app, native Android app; also the ring on the motorised turntable |

Print at 100 % and check the ring with a ruler: the wrong size gives the wrong scale. The native Android app assumes
210 mm, although its share button says A4.

[← Back to the README](../README.md)
