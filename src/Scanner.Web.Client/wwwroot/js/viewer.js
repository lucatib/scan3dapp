// Draws the OBJ smoothly shaded; drag to turn, wheel or pinch to zoom.
const vertex = `#version 300 es
in vec3 position, normal;
uniform float yaw, pitch, scale, aspect;
uniform vec3 centre;
out vec3 facing;
vec3 turn(vec3 p) {
    float c = cos(yaw), s = sin(yaw);
    p = vec3(c * p.x + s * p.z, p.y, c * p.z - s * p.x);
    c = cos(pitch); s = sin(pitch);
    return vec3(p.x, c * p.y - s * p.z, s * p.y + c * p.z);
}
void main() {
    vec3 p = turn((position - centre) * scale);
    facing = turn(normal);
    gl_Position = vec4(p.x / aspect, p.y, -p.z * 0.3, 1.0);
}`;
const fragment = `#version 300 es
precision highp float;
in vec3 facing;
out vec4 colour;
void main() {
    vec3 n = normalize(facing);
    float light = 0.25 + 0.75 * max(dot(n, normalize(vec3(0.3, 0.5, 1.0))), 0.0);
    colour = vec4(vec3(0.55, 0.75, 0.95) * light, 1.0);
}`;

const views = new WeakMap();

export async function show(canvas, url, key) {
    const response = await fetch(url, { headers: { 'X-Session-Key': key } });
    if (!response.ok) throw new Error('Mesh not available');
    const obj = await response.text();
    const vertices = [], faces = [];
    for (const line of obj.split('\n')) {
        const [kind, a, b, c] = line.split(' ');
        if (kind === 'v') vertices.push([+a, +b, +c]);
        else if (kind === 'f') faces.push([a - 1, b - 1, c - 1]);
    }
    const normals = vertices.map(() => [0, 0, 0]); // the average of the faces around each vertex, by area
    for (const face of faces) {
        const [p, q, r] = face.map(i => vertices[i]);
        const u = q.map((x, i) => x - p[i]), v = r.map((x, i) => x - p[i]);
        const normal = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        for (const i of face) for (let axis = 0; axis < 3; axis++) normals[i][axis] += normal[axis] * 1e6;
    }
    const points = faces.flat().flatMap(i => [...vertices[i], ...normals[i]]);
    const view = views.get(canvas) ?? create(canvas);
    view.obj = obj;
    const low = [Infinity, Infinity, Infinity], high = [-Infinity, -Infinity, -Infinity];
    for (const v of vertices)
        for (let i = 0; i < 3; i++) { low[i] = Math.min(low[i], v[i]); high[i] = Math.max(high[i], v[i]); }
    view.centre = low.map((v, i) => (v + high[i]) / 2);
    view.scale = 1.4 / Math.max(...high.map((v, i) => v - low[i]));
    view.count = points.length / 6;
    view.gl.bufferData(view.gl.ARRAY_BUFFER, new Float32Array(points), view.gl.STATIC_DRAW);
    view.draw();
}

export function save(canvas) {
    const link = document.createElement('a');
    link.href = URL.createObjectURL(new Blob([views.get(canvas).obj], { type: 'model/obj' }));
    link.download = 'scan3d.obj';
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 60000);
}

function create(canvas) {
    const gl = canvas.getContext('webgl2');
    const program = gl.createProgram();
    for (const [type, source] of [[gl.VERTEX_SHADER, vertex], [gl.FRAGMENT_SHADER, fragment]]) {
        const shader = gl.createShader(type);
        gl.shaderSource(shader, source);
        gl.compileShader(shader);
        gl.attachShader(program, shader);
    }
    gl.linkProgram(program);
    gl.useProgram(program);
    gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
    for (const [name, offset] of [['position', 0], ['normal', 12]]) {
        const attribute = gl.getAttribLocation(program, name);
        gl.enableVertexAttribArray(attribute);
        gl.vertexAttribPointer(attribute, 3, gl.FLOAT, false, 24, offset);
    }
    gl.enable(gl.DEPTH_TEST);
    const uniform = name => gl.getUniformLocation(program, name);

    const view = { gl, yaw: 0.6, pitch: 0.5, zoom: 1, scale: 1, centre: [0, 0, 0], count: 0 };
    view.draw = () => {
        canvas.width = canvas.clientWidth * devicePixelRatio;
        canvas.height = canvas.clientHeight * devicePixelRatio;
        gl.viewport(0, 0, canvas.width, canvas.height);
        gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
        gl.uniform1f(uniform('yaw'), view.yaw);
        gl.uniform1f(uniform('pitch'), view.pitch);
        gl.uniform1f(uniform('scale'), view.scale * view.zoom);
        gl.uniform1f(uniform('aspect'), canvas.width / canvas.height);
        gl.uniform3fv(uniform('centre'), view.centre);
        gl.drawArrays(gl.TRIANGLES, 0, view.count);
    };

    const pointers = new Map();
    canvas.addEventListener('pointerdown', e => { canvas.setPointerCapture(e.pointerId); pointers.set(e.pointerId, e); });
    for (const name of ['pointerup', 'pointercancel'])
        canvas.addEventListener(name, e => pointers.delete(e.pointerId));
    canvas.addEventListener('pointermove', e => {
        const before = pointers.get(e.pointerId);
        if (!before) return;
        if (pointers.size === 1) {
            view.yaw += (e.clientX - before.clientX) * 0.01;
            view.pitch = Math.max(-1.5, Math.min(1.5, view.pitch + (e.clientY - before.clientY) * 0.01));
        } else {
            const other = [...pointers.values()].find(p => p.pointerId !== e.pointerId);
            const span = p => Math.hypot(p.clientX - other.clientX, p.clientY - other.clientY);
            view.zoom *= span(e) / Math.max(1, span(before));
        }
        pointers.set(e.pointerId, e);
        view.draw();
    });
    canvas.addEventListener('wheel', e => { e.preventDefault(); view.zoom *= Math.exp(-e.deltaY * 0.001); view.draw(); }, { passive: false });
    new ResizeObserver(() => view.draw()).observe(canvas); // a turned phone
    views.set(canvas, view);
    return view;
}
