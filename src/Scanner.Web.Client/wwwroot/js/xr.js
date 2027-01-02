// A 20 second immersive-ar session that counts which views really carry pose, readable RGB and CPU depth.
import { stop as stopCamera } from './camera.js';

const SECONDS = 20;
let session = null;
let starting = false;

export async function probe() {
    let immersiveAr = false;
    try {
        immersiveAr = await navigator.xr?.isSessionSupported('immersive-ar') ?? false;
    } catch { /* a blocked feature policy rejects: not supported */ }
    return {
        secureContext: window.isSecureContext,
        standalone: matchMedia('(display-mode: standalone)').matches || navigator.standalone === true,
        getUserMedia: !!navigator.mediaDevices?.getUserMedia,
        webXr: !!navigator.xr,
        immersiveAr,
        ios: /iPhone|iPad/.test(navigator.userAgent) || (/Macintosh/.test(navigator.userAgent) && navigator.maxTouchPoints > 1),
        userAgent: navigator.userAgent,
    };
}

export function end() {
    session?.end().catch(() => { });
}

export function bind(button, overlay, dotnet) {
    // A plain listener, so requestSession runs inside the user's gesture.
    button.addEventListener('click', () => run(button.dataset.noDepth === '1', button.dataset.reject === '1', overlay, dotnet));
    overlay.addEventListener('click', event => { if (event.target.closest('[data-xr-end]')) end(); });
}

async function run(noDepth, reject, overlay, dotnet) {
    if (session || starting) return;
    starting = true;
    const stats = {
        done: false, error: null, enabledFeatures: [], depthUsage: null, depthFormat: null, depthSize: null,
        rawValueToMeters: null, normDepthFromNormView: null, rgbSize: null,
        frames: 0, views: 0, pose: 0, depth: 0, rgb: 0, poseAndRgb: 0, all: 0, seconds: 0,
    };
    const report = () => dotnet.invokeMethodAsync('OnXrStats', stats);
    const fail = async error => {
        stats.error = `${error.name}: ${error.message}`;
        stats.done = true;
        await report();
    };

    stopCamera(); // getUserMedia and XR are not assumed to share the camera
    try {
        if (reject) throw new DOMException('Simulated XR refusal', 'NotSupportedError');
        if (!navigator.xr) throw new DOMException('navigator.xr is missing', 'NotSupportedError');
        const options = { optionalFeatures: ['camera-access', 'dom-overlay'], domOverlay: { root: overlay } };
        if (!noDepth) {
            options.optionalFeatures.push('depth-sensing');
            options.depthSensing = {
                usagePreference: ['cpu-optimized', 'gpu-optimized'],
                dataFormatPreference: ['luminance-alpha', 'float32', 'unsigned-short'],
            };
        }
        session = await navigator.xr.requestSession('immersive-ar', options);
    } catch (error) {
        starting = false;
        await fail(error);
        return;
    }
    starting = false;

    const started = performance.now();
    const active = session;
    active.addEventListener('end', () => {
        session = null;
        stats.done = true;
        stats.seconds = (performance.now() - started) / 1000;
        report();
    });

    try {
        const gl = document.createElement('canvas').getContext('webgl2', { xrCompatible: true, alpha: true });
        await gl.makeXRCompatible();
        const layer = new XRWebGLLayer(active, gl);
        active.updateRenderState({ baseLayer: layer });
        const space = await active.requestReferenceSpace('local');
        const binding = window.XRWebGLBinding ? new XRWebGLBinding(active, gl) : null;
        const readBuffer = gl.createFramebuffer();
        const pixels = new Uint8Array(4 * 4 * 4);
        stats.enabledFeatures = [...(active.enabledFeatures ?? [])];
        try { // both throw when depth was not granted
            stats.depthUsage = active.depthUsage;
            stats.depthFormat = active.depthDataFormat;
        } catch { /* no depth */ }

        const readDepth = (frame, view) => {
            if (noDepth || stats.depthUsage !== 'cpu-optimized') return false;
            const info = frame.getDepthInformation(view);
            if (!info) return false;
            stats.depthSize = `${info.width}×${info.height}`;
            stats.rawValueToMeters = info.rawValueToMeters;
            stats.normDepthFromNormView = info.normDepthBufferFromNormView
                ? Array.from(info.normDepthBufferFromNormView.matrix) : null;
            for (const x of [0.25, 0.5, 0.75])
                for (const y of [0.25, 0.5, 0.75])
                    if (info.getDepthInMeters(x, y) > 0) return true;
            return false;
        };

        const readRgb = view => {
            if (!binding || !view.camera) return false;
            const texture = binding.getCameraImage(view.camera);
            if (!texture) return false;
            const { width, height } = view.camera;
            stats.rgbSize = `${width}×${height}`;
            while (gl.getError() !== gl.NO_ERROR) { /* drop older errors */ }
            gl.bindFramebuffer(gl.FRAMEBUFFER, readBuffer);
            gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, texture, 0);
            if (gl.checkFramebufferStatus(gl.FRAMEBUFFER) !== gl.FRAMEBUFFER_COMPLETE) return false;
            gl.readPixels(width >> 1, height >> 1, 4, 4, gl.RGBA, gl.UNSIGNED_BYTE, pixels);
            return gl.getError() === gl.NO_ERROR && pixels.some((v, i) => i % 4 !== 3 && v > 0);
        };

        const attempt = (read) => {
            try {
                return read();
            } catch (error) {
                console.warn(error);
                return false;
            }
        };

        let reported = 0;
        const onFrame = (time, frame) => {
            active.requestAnimationFrame(onFrame);
            stats.frames++;
            const viewer = frame.getViewerPose(space);
            // Without a pose there are no views to read; the frame still counts as one view with nothing.
            if (!viewer) stats.views++;
            for (const view of viewer?.views ?? []) {
                stats.views++;
                const pose = !viewer.emulatedPosition;
                const depth = attempt(() => readDepth(frame, view));
                const rgb = attempt(() => readRgb(view));
                if (pose) stats.pose++;
                if (depth) stats.depth++;
                if (rgb) stats.rgb++;
                if (pose && rgb) stats.poseAndRgb++;
                if (pose && rgb && depth) stats.all++;
            }
            gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
            gl.clearColor(0, 0, 0, 0); // transparent: the camera shows through
            gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
            if (time - reported > 500) {
                reported = time;
                stats.seconds = (performance.now() - started) / 1000;
                report();
            }
            if (performance.now() - started > SECONDS * 1000) end();
        };
        active.requestAnimationFrame(onFrame);
    } catch (error) {
        stats.error = `${error.name}: ${error.message}`;
        end();
    }
}
