// SurfaceViewer: draws the surface scene made by ViewerData (C#) with WebGPU. No libraries.
// Mesh: shaded, zebra stripes (reflection lines: a kink in a stripe is a seam that is not smooth), or curvature colours.
// Lines: normal arrows (yellow), panel edges (dark grey), seams (green = smooth, red = the worst G2 jump on the shape).
// Triangle wireframe: dark lines, one per triangle edge. Mode 3 hides the surface (wireframe only).
// Even panels (PanelLayout.cs): each panel tinted its own colour, thick dark borders, and dots at corners where 3 (red),
// 5 (blue) or more (purple) panels meet. Three switches (dots, borders, colors) show or hide these parts. With the spheres switch on, hovering a rhombus shows its sphere. The all-spheres switch draws every sphere.
window.SurfaceViewer = (function () {
    var WGSL = `
struct Uniforms {
    viewProj : mat4x4<f32>,
    camPos : vec4<f32>,
    params : vec4<f32>,
};
@group(0) @binding(0) var<uniform> u : Uniforms;

struct MeshIn {
    @location(0) pos : vec3<f32>,
    @location(1) nrm : vec3<f32>,
    @location(2) curv : f32,
    @location(3) tint : vec3<f32>,
};

struct MeshOut {
    @builtin(position) clip : vec4<f32>,
    @location(0) wpos : vec3<f32>,
    @location(1) wnrm : vec3<f32>,
    @location(2) curv : f32,
    @location(3) tint : vec3<f32>,
};

@vertex
fn meshVs(v : MeshIn) -> MeshOut {
    var o : MeshOut;
    o.clip = u.viewProj * vec4<f32>(v.pos, 1.0);
    o.wpos = v.pos;
    o.wnrm = v.nrm;
    o.curv = v.curv;
    o.tint = v.tint;
    return o;
}

@fragment
fn meshFs(i : MeshOut, @builtin(front_facing) front : bool) -> @location(0) vec4<f32> {
    var n = normalize(i.wnrm);
    if (!front) {
        n = -n;
    }
    let viewDir = normalize(u.camPos.xyz - i.wpos);
    let modeVal = u.params.x;
    if (modeVal > 1.5) {
        let t = clamp(i.curv / u.params.y, -1.0, 1.0);
        var c = vec3<f32>(1.0, 1.0, 1.0);
        if (t < 0.0) {
            c = vec3<f32>(1.0 + t, 1.0 + t, 1.0);
        } else {
            c = vec3<f32>(1.0, 1.0 - t, 1.0 - t);
        }
        let shade = 0.35 + 0.65 * abs(dot(n, viewDir));
        return vec4<f32>(c * shade, 1.0);
    }
    if (modeVal > 0.5) {
        let r = reflect(-viewDir, n);
        let f = fract(r.y * 6.0);
        let band = step(0.5, f);
        return vec4<f32>(mix(vec3<f32>(0.04, 0.04, 0.05), vec3<f32>(0.97, 0.97, 0.99), band), 1.0);
    }
    let light = normalize(viewDir + vec3<f32>(0.0, 0.6, 0.0));
    let diff = max(dot(n, light), 0.0);
    // the diamonds' colors when the colors switch is on (params.w), else the plain grey
    var base = vec3<f32>(0.72, 0.76, 0.82);
    if (u.params.w > 0.5) {
        base = i.tint;
    }
    return vec4<f32>(base * (0.3 + 0.7 * diff), 1.0);
}

struct LineIn {
    @location(0) pos : vec3<f32>,
    @location(1) col : vec3<f32>,
};

struct LineOut {
    @builtin(position) clip : vec4<f32>,
    @location(0) col : vec3<f32>,
};

@vertex
fn lineVs(v : LineIn) -> LineOut {
    var o : LineOut;
    // pull each line a little toward the camera, so the surface it lies on does not hide it
    let toCam = normalize(u.camPos.xyz - v.pos);
    let p = v.pos + toCam * u.params.z;
    o.clip = u.viewProj * vec4<f32>(p, 1.0);
    o.col = v.col;
    return o;
}

@fragment
fn lineFs(i : LineOut) -> @location(0) vec4<f32> {
    return vec4<f32>(i.col, 1.0);
}

struct BallIn {
    @location(0) pos : vec3<f32>,
    @location(1) ball : vec4<f32>,
    @location(2) col : vec4<f32>,
};

struct BallOut {
    @builtin(position) clip : vec4<f32>,
    @location(0) wpos : vec3<f32>,
    @location(1) nrm : vec3<f32>,
    @location(2) col : vec4<f32>,
};

@vertex
fn sphereVs(v : BallIn) -> BallOut {
    var o : BallOut;
    let n = normalize(v.pos);
    let p = v.ball.xyz + n * v.ball.w;
    o.clip = u.viewProj * vec4<f32>(p, 1.0);
    o.wpos = p;
    o.nrm = n;
    o.col = v.col;
    return o;
}

@fragment
fn sphereFs(i : BallOut) -> @location(0) vec4<f32> {
    let viewDir = normalize(u.camPos.xyz - i.wpos);
    let facing = abs(dot(normalize(i.nrm), viewDir));
    // the edge of the ball is a little more solid than its middle, so the ball reads as a round shape
    let alpha = i.col.a * (0.5 + 0.5 * (1.0 - facing));
    let shade = 0.6 + 0.4 * facing;
    return vec4<f32>(i.col.rgb * shade, alpha);
}
`;

    var state = {
        canvas: null, device: null, context: null, format: null,
        depth: null, uniforms: null, meshPipe: null, linePipe: null,
        meshBind: null, lineBind: null, solidPipe: null, solidBind: null, solidSpherePipe: null, solidSphereBind: null, sphereTemplate: null, sphereIndex: null,
        mesh: null, edges: null, arrows: null, seams: null, wires: null,
        borders: null, dots: null, unpaired: null,
        spheres: null, scenePos: null, sceneTri: null, pick: -1, pickFill: null, pickInst: null, allInst: null,
        yaw: 0.7, pitch: 0.35, dist: 4, target: [0, 0, 0], size: 1,
        mode: 0, curvScale: 1, colors: true,
        show: { arrows: true, edges: true, seams: true, wires: false, borders: true, dots: true, spheres: false, allSpheres: false },
        dragging: false, lastX: 0, lastY: 0
    };

    function makeBuffer(array, usage) {
        var buffer = state.device.createBuffer({ size: array.byteLength, usage: usage | GPUBufferUsage.COPY_DST });
        state.device.queue.writeBuffer(buffer, 0, array);
        return buffer;
    }

    // flat: 6 numbers per segment (start x y z, end x y z). colourOf(i) gives the colour of segment i.
    function lineBuffer(flat, colourOf) {
        var n = flat.length / 6;
        if (n === 0) return null;
        var data = new Float32Array(n * 2 * 6);
        for (var i = 0; i < n; i++) {
            var c = colourOf(i);
            for (var k = 0; k < 2; k++) {
                var o = (i * 2 + k) * 6;
                data[o] = flat[i * 6 + k * 3];
                data[o + 1] = flat[i * 6 + k * 3 + 1];
                data[o + 2] = flat[i * 6 + k * 3 + 2];
                data[o + 3] = c[0];
                data[o + 4] = c[1];
                data[o + 5] = c[2];
            }
        }
        return { buffer: makeBuffer(data, GPUBufferUsage.VERTEX), count: n * 2 };
    }

    // ---- panel spheres: hover a rhombus to see it. Each rhombus has a solid, see-through ball around it. The ray from the
    // pointer meets the balls first, then the triangles of the balls it meets, and the nearest triangle names the rhombus.

    // the distance along the ray (origin o, direction d) to triangle t of the even mesh, or -1 when it misses
    function rayTriangle(o, d, t) {
        var P = state.scenePos, T = state.sceneTri;
        var a = T[t * 3] * 3, b = T[t * 3 + 1] * 3, c = T[t * 3 + 2] * 3;
        var e1 = [P[b] - P[a], P[b + 1] - P[a + 1], P[b + 2] - P[a + 2]];
        var e2 = [P[c] - P[a], P[c + 1] - P[a + 1], P[c + 2] - P[a + 2]];
        var p = cross(d, e2);
        var det = dot(e1, p);
        if (Math.abs(det) < 1e-12) return -1;
        var inv = 1 / det;
        var tv = [o[0] - P[a], o[1] - P[a + 1], o[2] - P[a + 2]];
        var u = dot(tv, p) * inv;
        if (u < 0 || u > 1) return -1;
        var q = cross(tv, e1);
        var v = dot(d, q) * inv;
        if (v < 0 || u + v > 1) return -1;
        var s = dot(e2, q) * inv;
        return s > 1e-6 ? s : -1;
    }

    // the rhombus under the pointer (its number), or -1. The ray comes from the same camera the drawing uses.
    function pickPanel(px, py, w, h) {
        var s = state, sp = s.spheres;
        var cp = Math.cos(s.pitch), sn = Math.sin(s.pitch);
        var eye = [s.target[0] + s.dist * cp * Math.sin(s.yaw), s.target[1] + s.dist * sn, s.target[2] + s.dist * cp * Math.cos(s.yaw)];
        var fwd = normalize([s.target[0] - eye[0], s.target[1] - eye[1], s.target[2] - eye[2]]);
        var right = normalize(cross(fwd, [0, 1, 0]));
        var up = cross(right, fwd);
        var t = Math.tan(Math.PI / 8);                  // half the vertical field of view (pi / 4)
        var k1 = ((px / w) * 2 - 1) * t * (w / h), k2 = (1 - (py / h) * 2) * t;
        var dir = normalize([
            fwd[0] + right[0] * k1 + up[0] * k2,
            fwd[1] + right[1] * k1 + up[1] * k2,
            fwd[2] + right[2] * k1 + up[2] * k2
        ]);
        var best = Infinity, owner = -1;
        for (var i = 0; i < sp.count; i++) {
            var ox = eye[0] - sp.centres[i * 3], oy = eye[1] - sp.centres[i * 3 + 1], oz = eye[2] - sp.centres[i * 3 + 2];
            var r = sp.radii[i];
            var b = ox * dir[0] + oy * dir[1] + oz * dir[2];
            var disc = b * b - (ox * ox + oy * oy + oz * oz - r * r);
            if (disc < 0 || -b + Math.sqrt(disc) < 0) continue;     // the ray misses this ball
            for (var tri = i * sp.perPanel; tri < (i + 1) * sp.perPanel; tri++) {
                var hit = rayTriangle(eye, dir, tri);
                if (hit > 0 && hit < best) { best = hit; owner = i; }
            }
        }
        return owner;
    }

    function setInfo(text) {
        var el = document.getElementById("sphere-info");
        if (el) el.textContent = text;
    }

    // shows rhombus idx: its triangles in a bright colour, and its own ball in orange (idx < 0 clears both)
    function setHover(idx) {
        if (idx === state.pick) return;
        state.pick = idx;
        if (state.pickFill) state.pickFill.buffer.destroy();
        if (state.pickInst) state.pickInst.buffer.destroy();
        state.pickFill = null;
        state.pickInst = null;
        if (idx < 0 || !state.spheres) { setInfo(""); return; }
        var sp = state.spheres, P = state.scenePos, T = state.sceneTri;
        var flat = [], cols = [];
        for (var tri = idx * sp.perPanel; tri < (idx + 1) * sp.perPanel; tri++) {
            for (var k = 0; k < 3; k++) {
                var v = T[tri * 3 + k] * 3;
                flat.push(P[v], P[v + 1], P[v + 2]);
            }
            cols.push(1.0, 0.85, 0.2);
        }
        state.pickFill = solidBuffer(flat, cols);
        var cx = sp.centres[idx * 3], cy = sp.centres[idx * 3 + 1], cz = sp.centres[idx * 3 + 2], r = sp.radii[idx];
        state.pickInst = { buffer: makeBuffer(new Float32Array([cx, cy, cz, r, 1.0, 0.5, 0.1, 0.5]), GPUBufferUsage.VERTEX), count: 1 };
        setInfo("Rhombus " + idx + ": centre (" + cx.toFixed(2) + ", " + cy.toFixed(2) + ", " + cz.toFixed(2) + "), radius "
            + r.toFixed(3) + ", " + sp.perPanel + " triangles");
    }

    // every rhombus's ball, one instance each (centre, radius, colour and opacity), when the all-spheres switch is on
    function buildAllSpheres() {
        if (state.allInst) state.allInst.buffer.destroy();
        state.allInst = null;
        if (!state.show.allSpheres || !state.spheres) return;
        var sp = state.spheres, n = sp.count, data = new Float32Array(n * 8);
        for (var i = 0; i < n; i++) {
            data[i * 8] = sp.centres[i * 3];
            data[i * 8 + 1] = sp.centres[i * 3 + 1];
            data[i * 8 + 2] = sp.centres[i * 3 + 2];
            data[i * 8 + 3] = sp.radii[i];
            data[i * 8 + 4] = 0.15;
            data[i * 8 + 5] = 0.6;
            data[i * 8 + 6] = 0.8;
            data[i * 8 + 7] = 0.2;
        }
        state.allInst = { buffer: makeBuffer(data, GPUBufferUsage.VERTEX), count: n };
    }

    // the sphere data from ViewerData (JSON), or null to clear it
    function setSpheres(text) {
        setHover(-1);
        state.spheres = text ? JSON.parse(text) : null;
        buildAllSpheres();
        return state.spheres ? "Spheres: " + state.spheres.count : "Spheres: none";
    }

    // one unit sphere: 16 rings of 24 segments (its points, then its triangles)
    function unitSpherePositions() {
        var R = 16, S = 24, out = [];
        for (var i = 0; i <= R; i++) {
            var th = Math.PI * i / R;
            for (var j = 0; j <= S; j++) {
                var ph = 2 * Math.PI * j / S;
                out.push(Math.sin(th) * Math.cos(ph), Math.cos(th), Math.sin(th) * Math.sin(ph));
            }
        }
        return out;
    }

    function unitSphereIndices() {
        var R = 16, S = 24, out = [];
        for (var i = 0; i < R; i++) {
            for (var j = 0; j < S; j++) {
                var a = i * (S + 1) + j, b = a + S + 1;
                out.push(a, b, a + 1, a + 1, b, b + 1);
            }
        }
        return out;
    }

    // draws every ball in an instance buffer: the unit sphere, moved and sized for each instance
    function drawSpheres(pass, inst) {
        pass.setPipeline(state.solidSpherePipe);
        pass.setBindGroup(0, state.solidSphereBind);
        pass.setVertexBuffer(0, state.sphereTemplate);
        pass.setVertexBuffer(1, inst.buffer);
        pass.setIndexBuffer(state.sphereIndex.buffer, "uint16");
        pass.drawIndexed(state.sphereIndex.count, inst.count);
    }

    // draws one list made by solidBuffer
    function drawSolid(pass, list) {
        pass.setPipeline(state.solidPipe);
        pass.setBindGroup(0, state.solidBind);
        pass.setVertexBuffer(0, list.buffer);
        pass.draw(list.count);
    }

    // flat: 9 numbers per triangle; cols: 3 per triangle
    function solidBuffer(flat, cols) {
        var n = flat.length / 9;
        if (n === 0) return null;
        var data = new Float32Array(n * 3 * 6);
        for (var t = 0; t < n; t++) {
            for (var k = 0; k < 3; k++) {
                var o = (t * 3 + k) * 6;
                data[o] = flat[t * 9 + k * 3];
                data[o + 1] = flat[t * 9 + k * 3 + 1];
                data[o + 2] = flat[t * 9 + k * 3 + 2];
                data[o + 3] = cols[t * 3];
                data[o + 4] = cols[t * 3 + 1];
                data[o + 5] = cols[t * 3 + 2];
            }
        }
        return { buffer: makeBuffer(data, GPUBufferUsage.VERTEX), count: n * 3 };
    }

    // 0 = smooth (green), 1 = the worst jump on this shape (red)
    function heatColour(t) {
        t = Math.max(0, Math.min(1, t));
        if (t < 0.5) {
            var k = t * 2;
            return [0.1 + 0.8 * k, 0.65 + 0.25 * k, 0.25 - 0.1 * k];
        }
        var j = (t - 0.5) * 2;
        return [0.9, 0.9 - 0.75 * j, 0.15];
    }

    function resize() {
        var dpr = window.devicePixelRatio || 1;
        var w = Math.max(1, Math.floor(state.canvas.clientWidth * dpr));
        var h = Math.max(1, Math.floor(state.canvas.clientHeight * dpr));
        if (state.canvas.width !== w || state.canvas.height !== h || !state.depth) {
            state.canvas.width = w;
            state.canvas.height = h;
            if (state.depth) state.depth.destroy();
            state.depth = state.device.createTexture({ size: [w, h], format: "depth24plus", usage: GPUTextureUsage.RENDER_ATTACHMENT });
        }
    }

    function draw() {
        var s = state;
        var aspect = s.canvas.width / s.canvas.height;
        var cp = Math.cos(s.pitch), sp = Math.sin(s.pitch);
        var eye = [
            s.target[0] + s.dist * cp * Math.sin(s.yaw),
            s.target[1] + s.dist * sp,
            s.target[2] + s.dist * cp * Math.cos(s.yaw)
        ];
        var vp = multiply(perspective(Math.PI / 4, aspect, s.dist * 0.01, s.dist * 100), lookAt(eye, s.target, [0, 1, 0]));
        var data = new Float32Array(24);
        data.set(vp, 0);
        data.set([eye[0], eye[1], eye[2], 0], 16);
        data.set([s.mode, s.curvScale, s.size * 0.0015, s.colors ? 1 : 0], 20);
        s.device.queue.writeBuffer(s.uniforms, 0, data);

        var encoder = s.device.createCommandEncoder();
        var pass = encoder.beginRenderPass({
            colorAttachments: [{
                view: s.context.getCurrentTexture().createView(),
                clearValue: { r: 0.93, g: 0.94, b: 0.96, a: 1 },
                loadOp: "clear",
                storeOp: "store"
            }],
            depthStencilAttachment: {
                view: s.depth.createView(),
                depthClearValue: 1.0,
                depthLoadOp: "clear",
                depthStoreOp: "store"
            }
        });
        if (s.mesh && s.mode !== 3) {
            pass.setPipeline(s.meshPipe);
            pass.setBindGroup(0, s.meshBind);
            pass.setVertexBuffer(0, s.mesh.vertices);
            pass.setIndexBuffer(s.mesh.indices, "uint32");
            pass.drawIndexed(s.mesh.count);
        }
        pass.setPipeline(s.linePipe);
        pass.setBindGroup(0, s.lineBind);
        if (s.show.edges && s.edges) { pass.setVertexBuffer(0, s.edges.buffer); pass.draw(s.edges.count); }
        if (s.show.arrows && s.arrows) { pass.setVertexBuffer(0, s.arrows.buffer); pass.draw(s.arrows.count); }
        if (s.show.seams && s.seams) { pass.setVertexBuffer(0, s.seams.buffer); pass.draw(s.seams.count); }
        if (s.show.wires && s.wires) { pass.setVertexBuffer(0, s.wires.buffer); pass.draw(s.wires.count); }
        // the even panels' lines and dots, each on its own switch; the unpaired triangles (orange) always show
        if (s.show.borders && s.borders) drawSolid(pass, s.borders);
        if (s.show.dots && s.dots) drawSolid(pass, s.dots);
        if (s.unpaired) drawSolid(pass, s.unpaired);
        // every rhombus's ball: solid and see-through, so the rhombus inside stays visible
        if (s.show.allSpheres && s.allInst) drawSpheres(pass, s.allInst);
        // the picked rhombus: its triangles in a bright colour, and its own ball in orange
        if ((s.show.spheres || s.show.allSpheres) && s.pickFill) drawSolid(pass, s.pickFill);
        if ((s.show.spheres || s.show.allSpheres) && s.pickInst) drawSpheres(pass, s.pickInst);
        pass.end();
        s.device.queue.submit([encoder.finish()]);
    }

    function frame() {
        if (state.device && state.canvas) {
            resize();
            draw();
        }
        requestAnimationFrame(frame);
    }

    function attachMouse() {
        var c = state.canvas;
        c.addEventListener("pointerdown", function (e) {
            state.dragging = true;
            state.lastX = e.clientX;
            state.lastY = e.clientY;
            c.setPointerCapture(e.pointerId);
        });
        c.addEventListener("pointerup", function () { state.dragging = false; });
        c.addEventListener("pointerleave", function () { setHover(-1); });
        c.addEventListener("pointermove", function (e) {
            if (!state.dragging) {
                // with the spheres switch on, the rhombus under the pointer is picked (the ray, the spheres, then the triangles)
                if ((state.show.spheres || state.show.allSpheres) && state.spheres && state.scenePos) {
                    var rect = c.getBoundingClientRect();
                    setHover(pickPanel(e.clientX - rect.left, e.clientY - rect.top, rect.width, rect.height));
                }
                return;
            }
            state.yaw -= (e.clientX - state.lastX) * 0.01;
            state.pitch = Math.max(-1.5, Math.min(1.5, state.pitch + (e.clientY - state.lastY) * 0.01));
            state.lastX = e.clientX;
            state.lastY = e.clientY;
        });
        c.addEventListener("wheel", function (e) {
            e.preventDefault();
            state.dist *= Math.exp(e.deltaY * 0.001);
        }, { passive: false });
    }

    // Starts WebGPU on the canvas. Returns "ok", or the reason it cannot run.
    async function init(canvasId) {
        if (!navigator.gpu) {
            return "WebGPU is not available in this browser. Use a current Chrome or Edge.";
        }
        var adapter = await navigator.gpu.requestAdapter();
        if (!adapter) {
            return "No WebGPU adapter was found on this computer.";
        }
        state.device = await adapter.requestDevice();
        state.canvas = document.getElementById(canvasId);
        state.context = state.canvas.getContext("webgpu");
        state.format = navigator.gpu.getPreferredCanvasFormat();
        state.context.configure({ device: state.device, format: state.format, alphaMode: "opaque" });

        var module = state.device.createShaderModule({ code: WGSL });
        state.uniforms = state.device.createBuffer({ size: 96, usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST });

        state.meshPipe = state.device.createRenderPipeline({
            layout: "auto",
            vertex: {
                module: module,
                entryPoint: "meshVs",
                buffers: [{
                    arrayStride: 40,
                    attributes: [
                        { shaderLocation: 0, offset: 0, format: "float32x3" },
                        { shaderLocation: 1, offset: 12, format: "float32x3" },
                        { shaderLocation: 2, offset: 24, format: "float32" },
                        { shaderLocation: 3, offset: 28, format: "float32x3" }
                    ]
                }]
            },
            fragment: { module: module, entryPoint: "meshFs", targets: [{ format: state.format }] },
            primitive: { topology: "triangle-list", cullMode: "none" },
            depthStencil: { format: "depth24plus", depthWriteEnabled: true, depthCompare: "less" }
        });

        state.linePipe = state.device.createRenderPipeline({
            layout: "auto",
            vertex: {
                module: module,
                entryPoint: "lineVs",
                buffers: [{
                    arrayStride: 24,
                    attributes: [
                        { shaderLocation: 0, offset: 0, format: "float32x3" },
                        { shaderLocation: 1, offset: 12, format: "float32x3" }
                    ]
                }]
            },
            fragment: { module: module, entryPoint: "lineFs", targets: [{ format: state.format }] },
            primitive: { topology: "line-list" },
            depthStencil: { format: "depth24plus", depthWriteEnabled: false, depthCompare: "less-equal" }
        });

        // flat coloured triangles drawn like the lines (pulled a little toward the camera): the even panels' borders
        // and corner dots
        state.solidPipe = state.device.createRenderPipeline({
            layout: "auto",
            vertex: {
                module: module,
                entryPoint: "lineVs",
                buffers: [{
                    arrayStride: 24,
                    attributes: [
                        { shaderLocation: 0, offset: 0, format: "float32x3" },
                        { shaderLocation: 1, offset: 12, format: "float32x3" }
                    ]
                }]
            },
            fragment: { module: module, entryPoint: "lineFs", targets: [{ format: state.format }] },
            primitive: { topology: "triangle-list", cullMode: "none" },
            depthStencil: { format: "depth24plus", depthWriteEnabled: false, depthCompare: "less-equal" }
        });

        state.meshBind = state.device.createBindGroup({
            layout: state.meshPipe.getBindGroupLayout(0),
            entries: [{ binding: 0, resource: { buffer: state.uniforms } }]
        });
        state.lineBind = state.device.createBindGroup({
            layout: state.linePipe.getBindGroupLayout(0),
            entries: [{ binding: 0, resource: { buffer: state.uniforms } }]
        });
        state.solidBind = state.device.createBindGroup({
            layout: state.solidPipe.getBindGroupLayout(0),
            entries: [{ binding: 0, resource: { buffer: state.uniforms } }]
        });

        // the balls: one unit sphere, drawn for every rhombus with its own centre, radius and colour. Translucent, with the
        // depth test but no depth writes, so the rhombi inside stay visible.
        state.sphereTemplate = makeBuffer(new Float32Array(unitSpherePositions()), GPUBufferUsage.VERTEX);
        var ballIndex = unitSphereIndices();
        state.sphereIndex = { buffer: makeBuffer(new Uint16Array(ballIndex), GPUBufferUsage.INDEX), count: ballIndex.length };
        state.solidSpherePipe = state.device.createRenderPipeline({
            layout: "auto",
            vertex: {
                module: module,
                entryPoint: "sphereVs",
                buffers: [
                    { arrayStride: 12, stepMode: "vertex", attributes: [{ shaderLocation: 0, offset: 0, format: "float32x3" }] },
                    { arrayStride: 32, stepMode: "instance", attributes: [
                        { shaderLocation: 1, offset: 0, format: "float32x4" },
                        { shaderLocation: 2, offset: 16, format: "float32x4" }
                    ] }
                ]
            },
            fragment: {
                module: module,
                entryPoint: "sphereFs",
                targets: [{
                    format: state.format,
                    blend: {
                        color: { srcFactor: "src-alpha", dstFactor: "one-minus-src-alpha", operation: "add" },
                        alpha: { srcFactor: "one", dstFactor: "one-minus-src-alpha", operation: "add" }
                    }
                }]
            },
            primitive: { topology: "triangle-list", cullMode: "none" },
            depthStencil: { format: "depth24plus", depthWriteEnabled: false, depthCompare: "less-equal" }
        });
        state.solidSphereBind = state.device.createBindGroup({
            layout: state.solidSpherePipe.getBindGroupLayout(0),
            entries: [{ binding: 0, resource: { buffer: state.uniforms } }]
        });

        attachMouse();
        requestAnimationFrame(frame);
        return "ok";
    }

    // Takes the scene JSON from ViewerData and fits the view to it.
    function setScene(text) {
        var d = JSON.parse(text);
        var P = d.positions, N = d.normals, C = d.curv;
        var count = P.length / 3;
        var min = [Infinity, Infinity, Infinity], max = [-Infinity, -Infinity, -Infinity];
        for (var i = 0; i < count; i++) {
            for (var k = 0; k < 3; k++) {
                min[k] = Math.min(min[k], P[i * 3 + k]);
                max[k] = Math.max(max[k], P[i * 3 + k]);
            }
        }
        var size = Math.hypot(max[0] - min[0], max[1] - min[1], max[2] - min[2]) || 1;
        state.size = size;
        state.target = [(min[0] + max[0]) / 2, (min[1] + max[1]) / 2, (min[2] + max[2]) / 2];
        state.dist = size * 1.4;
        state.curvScale = d.curvScale || 1;

        // 10 numbers per vertex: position, normal, curvature, colour (the even panels' tint, else the plain grey)
        var T = d.tint;
        var mv = new Float32Array(count * 10);
        for (i = 0; i < count; i++) {
            mv[i * 10] = P[i * 3];
            mv[i * 10 + 1] = P[i * 3 + 1];
            mv[i * 10 + 2] = P[i * 3 + 2];
            mv[i * 10 + 3] = N[i * 3];
            mv[i * 10 + 4] = N[i * 3 + 1];
            mv[i * 10 + 5] = N[i * 3 + 2];
            mv[i * 10 + 6] = C[i];
            mv[i * 10 + 7] = T ? T[i * 3] : 0.72;
            mv[i * 10 + 8] = T ? T[i * 3 + 1] : 0.76;
            mv[i * 10 + 9] = T ? T[i * 3 + 2] : 0.82;
        }
        var mi = new Uint32Array(d.tris);
        state.mesh = {
            vertices: makeBuffer(mv, GPUBufferUsage.VERTEX),
            indices: makeBuffer(mi, GPUBufferUsage.INDEX),
            count: mi.length
        };
        state.edges = lineBuffer(d.edges, function () { return [0.22, 0.22, 0.25]; });
        state.arrows = lineBuffer(d.arrows, function () { return [1.0, 0.85, 0.15]; });
        state.seams = lineBuffer(d.seamSegments, function (i) { return heatColour(d.seamHeat[i] || 0); });
        state.wires = lineBuffer(d.wires || [], function () { return [0.15, 0.15, 0.2]; });
        setHover(-1);
        state.scenePos = P;
        state.sceneTri = d.tris;
        state.spheres = null;
        buildAllSpheres();
        state.borders = solidBuffer(d.borders || [], d.borderCol || []);
        state.dots = solidBuffer(d.dots || [], d.dotCol || []);
        state.unpaired = solidBuffer(d.unpaired || [], d.unpairedCol || []);
        return "Scene: " + count + " vertices, " + (mi.length / 3) + " triangles.";
    }

    function setMode(m) { state.mode = m; }

    function setShow(name, on) {
        state.show[name] = on;
        if (name === "spheres" && !on && !state.show.allSpheres) setHover(-1);
        if (name === "allSpheres") buildAllSpheres();
        if (name === "allSpheres" && !on && !state.show.spheres) setHover(-1);
    }

    function setColors(on) { state.colors = on; }

    // Saves text as a file (used for the control mesh JSON).
    function download(name, text) {
        var url = URL.createObjectURL(new Blob([text], { type: "application/json" }));
        var a = document.createElement("a");
        a.href = url;
        a.download = name;
        a.click();
        setTimeout(function () { URL.revokeObjectURL(url); }, 1000);
    }

    function perspective(fovy, aspect, near, far) {
        var f = 1 / Math.tan(fovy / 2), nf = 1 / (near - far);
        return new Float32Array([
            f / aspect, 0, 0, 0,
            0, f, 0, 0,
            0, 0, far * nf, -1,
            0, 0, far * near * nf, 0
        ]);
    }

    function lookAt(eye, center, up) {
        var z = normalize([eye[0] - center[0], eye[1] - center[1], eye[2] - center[2]]);
        var x = normalize(cross(up, z));
        var y = cross(z, x);
        return new Float32Array([
            x[0], y[0], z[0], 0,
            x[1], y[1], z[1], 0,
            x[2], y[2], z[2], 0,
            -dot(x, eye), -dot(y, eye), -dot(z, eye), 1
        ]);
    }

    // column-major a * b
    function multiply(a, b) {
        var out = new Float32Array(16);
        for (var c = 0; c < 4; c++) {
            for (var r = 0; r < 4; r++) {
                var sum = 0;
                for (var k = 0; k < 4; k++) sum += a[k * 4 + r] * b[c * 4 + k];
                out[c * 4 + r] = sum;
            }
        }
        return out;
    }

    function normalize(v) {
        var l = Math.hypot(v[0], v[1], v[2]) || 1;
        return [v[0] / l, v[1] / l, v[2] / l];
    }

    function cross(a, b) {
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    }

    function dot(a, b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    return { init: init, setScene: setScene, setMode: setMode, setShow: setShow, setColors: setColors, setSpheres: setSpheres, download: download };
})();
