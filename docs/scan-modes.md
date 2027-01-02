# Scan modes

Each way of scanning is its own mode, picked on the app's start page. The web app offers only what the browser can do; the
iPhone app lists all its modes on every iPhone, whatever sensors it has.

| App | Mode | Phone | Geometry from | Poses from |
|---|---|---|---|---|
| Web | **Turntable · printed mat** | Any iPhone or Android phone | Photo stereo in a TSDF, on the server | The dots of the printed mat, which also calibrate the camera |
| Web | **Walk around · AR** | Chrome on an ARCore phone | Photo stereo in a TSDF, on the server | WebXR, refined from the photos |
| iPhone | **Handheld · LiDAR** | iPhone with LiDAR | ARKit's scene mesh, cut around the target above the table | ARKit |
| iPhone | **Turntable · TrueDepth** | iPhone with the front TrueDepth camera | TrueDepth depth in a 1 mm TSDF | ICP of each depth frame against the piece fused so far |
| iPhone | **Turntable · LiDAR** | iPhone with LiDAR, on the [motorised turntable](https://github.com/lucatib/scan3d_turntable) | LiDAR depth in a 1.5 mm TSDF, in the platter's frame | The platter's dot ring; ICP while it is hidden |
| Native Android | **Handheld · AR** | Android with ARCore depth | Photo stereo in a TSDF, space carving, on the phone | ARCore, refined from the photos |
| Native Android | **Turntable · printed mat** | Android | Photo stereo in a TSDF, on the phone | The dots of the printed mat |

On an iPhone, the web app's start page also shows **LiDAR and TrueDepth · iPhone app**, a `scan3d://` link that opens the
iPhone app if it is installed.

[← Back to the README](../README.md)
