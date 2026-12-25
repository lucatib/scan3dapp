// The video loop stays here; only chosen frames leave, as raw 8-bit grayscale.
const MAX_SIDE = 960;

let stream = null;
let video = null;
let frames = 0;
let generation = 0;
let interrupted = null;
const canvas = document.createElement('canvas');

function explain(error) {
    switch (error.name) {
        case 'NotAllowedError': return 'Camera permission denied: allow it in the site settings and try again.';
        case 'NotFoundError': return 'No camera found.';
        case 'NotReadableError': return 'Another app is using the camera: close it and try again.';
        default: return `${error.name}: ${error.message}`;
    }
}

function count(mine) {
    let last = -1;
    const tick = () => {
        if (mine !== generation) return;
        if (video.requestVideoFrameCallback) frames++;
        else if (video.currentTime !== last) { last = video.currentTime; frames++; }
        next();
    };
    const next = () => video.requestVideoFrameCallback ? video.requestVideoFrameCallback(tick) : requestAnimationFrame(tick);
    next();
}

export async function start(element) {
    stop();
    const mine = generation;
    try {
        if (!navigator.mediaDevices?.getUserMedia) return { ok: false, error: 'Camera not available: HTTPS is required.' };
        const opened = await navigator.mediaDevices.getUserMedia({
            audio: false,
            video: { facingMode: { ideal: 'environment' }, width: { ideal: 1280 }, height: { ideal: 960 } },
        });
        if (mine !== generation) { // stopped while the permission prompt was open
            opened.getTracks().forEach(t => t.stop());
            return { ok: false, error: 'Start cancelled.' };
        }
        stream = opened;
        video = element;
        video.muted = true;
        video.srcObject = stream;
        await video.play();
    } catch (error) {
        stop();
        return { ok: false, error: explain(error) };
    }
    stream.getVideoTracks()[0].addEventListener('ended', () => interrupted = 'Camera interrupted: restart it.');
    count(mine);
    return { ok: true, error: null };
}

function live() {
    const track = stream?.getVideoTracks()[0];
    return !!track && track.readyState === 'live' && !track.muted && !video.paused && video.videoWidth > 0;
}

export async function ensure(element) {
    if (video === element && live()) return { ok: true, error: null };
    return start(element);
}

export function stop() {
    generation++;
    stream?.getTracks().forEach(t => t.stop());
    stream = null;
    if (video) video.srcObject = null;
    frames = 0;
    interrupted = null;
}

function orientation() {
    return screen.orientation?.angle ?? window.orientation ?? 0;
}

export function state() {
    return {
        running: live(),
        frames,
        width: video?.videoWidth ?? 0,
        height: video?.videoHeight ?? 0,
        label: stream?.getVideoTracks()[0]?.label ?? '',
        orientation: orientation(),
        error: interrupted,
    };
}

export async function send(path, key) {
    if (!live()) return { ok: false, error: 'The camera is not running.' };
    const scale = Math.min(1, MAX_SIDE / Math.max(video.videoWidth, video.videoHeight));
    const width = Math.round(video.videoWidth * scale);
    const height = Math.round(video.videoHeight * scale);
    canvas.width = width;
    canvas.height = height;
    const context = canvas.getContext('2d', { willReadFrequently: true });
    context.drawImage(video, 0, 0, width, height);
    const rgba = context.getImageData(0, 0, width, height).data;
    const gray = new Uint8Array(width * height);
    for (let i = 0; i < gray.length; i++)
        gray[i] = (77 * rgba[4 * i] + 150 * rgba[4 * i + 1] + 29 * rgba[4 * i + 2]) >> 8;

    const query = `width=${width}&height=${height}&timestampMs=${performance.timeOrigin + performance.now()}&orientation=${orientation()}`;
    try {
        const response = await fetch(`${path}?${query}`, {
            method: 'POST',
            headers: { 'X-Session-Key': key, 'Content-Type': 'application/octet-stream' },
            body: gray,
        });
        const reply = await response.json();
        return response.ok ? { ...reply, ok: true } : { ok: false, error: reply.error };
    } catch (error) {
        return { ok: false, error: `Upload failed: ${error.message}` };
    }
}

// iOS pauses the video in the background.
document.addEventListener('visibilitychange', () => {
    if (!document.hidden && stream && video?.paused) video.play().catch(() => interrupted = 'Camera paused: restart it.');
});
