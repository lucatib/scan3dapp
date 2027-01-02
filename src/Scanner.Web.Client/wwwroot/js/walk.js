// Walk-around scan with WebXR: every half second a grayscale photo with its pose, and a few depth points, go to the server.
import { stop as stopCamera } from './camera.js';

const MAX_SIDE = 960, INTERVAL = 500, MIN_MOVE = 0.015, NO_IMAGE_LIMIT = 5000;
const NO_RGB = 'This phone does not give camera images together with AR: use the printed-mat scan.';
let session = null;
let starting = false;

export function bind(button, overlay, dotnet) {
    // A plain listener, so requestSession runs inside the user's gesture.
    button.addEventListener('click', () => run(overlay, dotnet));
    overlay.addEventListener('click', event => { if (event.target.closest('[data-xr-end]')) end(); });
}

export function end() {
    session?.end().catch(() => { });
}

async function run(overlay, dotnet) {
    if (session || starting) return;
    starting = true;
    const walk = { id: null, key: null, running: false, views: 0, coveredDegrees: 0, depthPoints: 0, message: null, error: null };
    const report = () => dotnet.invokeMethodAsync('OnWalk', walk);
    const fail = error => walk.error ??= typeof error === 'string' ? error : `${error.name}: ${error.message}`;

    stopCamera();
    try {
        if (!navigator.xr) throw new DOMException('navigator.xr is missing', 'NotSupportedError');
        session = await navigator.xr.requestSession('immersive-ar', {
            requiredFeatures: ['camera-access', 'dom-overlay'],
            optionalFeatures: ['depth-sensing'],
            domOverlay: { root: overlay },
            depthSensing: {
                usagePreference: ['cpu-optimized', 'gpu-optimized'],
                dataFormatPreference: ['luminance-alpha', 'float32', 'unsigned-short'],
            },
        });
    } catch (error) {
        fail(error.name === 'NotSupportedError' ? NO_RGB : error);
        await report();
        return;
    } finally {
        starting = false;
    }

    const active = session;
    let pending = Promise.resolve();
    active.addEventListener('end', async () => {
        session = null;
        await pending; // the last photo still on its way
        walk.running = false;
        report();
    });

    try {
        const reply = await (await fetch('api/sessions', { method: 'POST' })).json();
        if (!reply.id) throw new Error(reply.error);
        walk.id = reply.id;
        walk.key = reply.key;

        const gl = document.createElement('canvas').getContext('webgl2', { xrCompatible: true, alpha: true });
        await gl.makeXRCompatible();
        const layer = new XRWebGLLayer(active, gl);
        active.updateRenderState({ baseLayer: layer });
        const space = await active.requestReferenceSpace('local');
        const binding = new XRWebGLBinding(active, gl);
        const camera = grayReader(gl);
        let depth = false;
        try { depth = active.depthUsage === 'cpu-optimized'; } catch { /* throws when depth was not granted */ }

        walk.running = true;
        walk.message = 'Keep the piece on the cross and walk slowly around it.';
        await report();

        const send = async (path, body) => {
            const response = await fetch(`api/sessions/${walk.id}/xr/${path}`, {
                method: 'POST', headers: { 'X-Session-Key': walk.key, 'Content-Type': 'application/octet-stream' }, body,
            });
            const answer = await response.json();
            if (!response.ok) throw new Error(answer.error);
            return answer;
        };

        let busy = false, last = -INTERVAL, lastPosition = null, blindSince = null;
        const onFrame = (time, frame) => {
            active.requestAnimationFrame(onFrame);
            const viewer = frame.getViewerPose(space);
            const view = viewer?.views[0];
            try {
                if (view && !viewer.emulatedPosition && !busy && time - last >= INTERVAL) {
                    const p = view.transform.position;
                    const moved = lastPosition ? Math.hypot(p.x - lastPosition.x, p.y - lastPosition.y, p.z - lastPosition.z) : 1;
                    if (moved >= MIN_MOVE) {
                        last = time;
                        const photo = view.camera ? camera(binding.getCameraImage(view.camera), view.camera) : null;
                        if (!photo) {
                            blindSince ??= time;
                            if (time - blindSince > NO_IMAGE_LIMIT) { fail(NO_RGB); end(); }
                        } else {
                            blindSince = null;
                            lastPosition = { x: p.x, y: p.y, z: p.z };
                            const query = photoQuery(photo, view);
                            const points = depth ? depthPoints(frame, view) : null;
                            busy = true;
                            pending = (async () => {
                                try {
                                    const answer = await send(`photos?${query}`, photo.gray);
                                    walk.views = answer.views;
                                    walk.coveredDegrees = answer.coveredDegrees;
                                    if (points?.length) walk.depthPoints = (await send('points', points)).points;
                                } catch (error) {
                                    fail(error);
                                    end();
                                }
                                busy = false;
                                if (session) report();
                            })();
                        }
                    }
                }
            } catch (error) {
                fail(error);
                end();
            }
            gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
            gl.clearColor(0, 0, 0, 0); // transparent: the camera shows through
            gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
        };
        active.requestAnimationFrame(onFrame);
    } catch (error) {
        fail(error);
        end();
    }
}

/** The camera of this photo: the image fills the view's frustum, so the projection matrix gives its pixels. */
export function photoQuery({ width, height }, view) {
    const p = view.projectionMatrix;
    return new URLSearchParams({
        width, height,
        fx: width / 2 * p[0], fy: height / 2 * p[5],
        cx: (1 - p[8]) * width / 2 - 0.5, cy: (1 + p[9]) * height / 2 - 0.5,
        pose: Array.from(view.transform.matrix).join(','),
    });
}

/** World points from a grid over the view, through the view's own projection rather than the depth buffer's layout. */
export function depthPoints(frame, view) {
    const info = frame.getDepthInformation(view);
    if (!info) return null;
    const p = view.projectionMatrix, m = view.transform.matrix, points = [];
    for (let j = 0; j < 40; j++)
        for (let i = 0; i < 24; i++) {
            const x = (i + 0.5) / 24, y = (j + 0.5) / 40; // from the top left
            const d = info.getDepthInMeters(x, y);
            if (!(d > 0.1 && d < 1.5)) continue;
            const cx = (2 * x - 1 + p[8]) * d / p[0], cy = (1 - 2 * y + p[9]) * d / p[5];
            for (let k = 0; k < 3; k++) points.push(m[k] * cx + m[4 + k] * cy - m[8 + k] * d + m[12 + k]);
        }
    return new Float32Array(points);
}

/** Draws the camera texture small and gray into a buffer of its own, first row on top, and reads it back. */
function grayReader(gl) {
    const program = gl.createProgram();
    for (const [type, source] of [[gl.VERTEX_SHADER, `#version 300 es
        out vec2 uv;
        void main() {
            vec2 p = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
            uv = vec2(p.x + 1.0, 1.0 - p.y) / 2.0;
            gl_Position = vec4(p, 0.0, 1.0);
        }`], [gl.FRAGMENT_SHADER, `#version 300 es
        precision highp float;
        in vec2 uv;
        uniform sampler2D image;
        uniform vec2 step;
        out vec4 colour;
        void main() {
            vec3 c = texture(image, uv + step * vec2(-1, -1)).rgb + texture(image, uv + step * vec2(1, -1)).rgb
                   + texture(image, uv + step * vec2(-1, 1)).rgb + texture(image, uv + step * vec2(1, 1)).rgb;
            colour = vec4(vec3(dot(c / 4.0, vec3(0.299, 0.587, 0.114))), 1.0);
        }`]]) {
        const shader = gl.createShader(type);
        gl.shaderSource(shader, source);
        gl.compileShader(shader);
        gl.attachShader(program, shader);
    }
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(`Shader: ${gl.getProgramInfoLog(program)}`);
    const target = gl.createFramebuffer(), colour = gl.createTexture();
    let size = '', rgba;

    return (texture, camera) => {
        if (!texture) return null;
        const scale = Math.min(1, MAX_SIDE / Math.max(camera.width, camera.height));
        const width = Math.round(camera.width * scale), height = Math.round(camera.height * scale);
        gl.bindFramebuffer(gl.FRAMEBUFFER, target);
        if (size !== `${width}x${height}`) {
            size = `${width}x${height}`;
            rgba = new Uint8Array(width * height * 4);
            gl.bindTexture(gl.TEXTURE_2D, colour);
            gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, width, height, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
            gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, colour, 0);
        }
        gl.viewport(0, 0, width, height);
        gl.disable(gl.DEPTH_TEST);
        gl.disable(gl.BLEND);
        gl.useProgram(program);
        gl.bindTexture(gl.TEXTURE_2D, texture);
        gl.uniform2f(gl.getUniformLocation(program, 'step'), 0.25 / width, 0.25 / height);
        gl.drawArrays(gl.TRIANGLES, 0, 3);
        gl.bindTexture(gl.TEXTURE_2D, null);
        gl.readPixels(0, 0, width, height, gl.RGBA, gl.UNSIGNED_BYTE, rgba);
        const gray = new Uint8Array(width * height);
        let seen = 0;
        for (let i = 0; i < gray.length; i++) seen |= gray[i] = rgba[4 * i];
        return seen ? { width, height, gray } : null;
    };
}
