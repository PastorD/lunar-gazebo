"""EGL compute path for direct solar I/F. One OpenGL context per render thread."""

from __future__ import annotations

from threading import get_ident
from time import perf_counter_ns

import moderngl
import numpy as np
from numpy.typing import ArrayLike

from .photometry import MODELS, HapkeParameters, ShkuratovParameters

# Each work item evaluates one visible surface-light pair. The renderer can
# reuse these kernels with arbitrary sun directions across the solar disk.
_GLSL = """#version 430 core
layout(local_size_x = 128) in;

struct Hit {
    vec4 normalAlbedo;
    vec4 viewVisibility;
    vec4 sun;
};
layout(std430, binding=0) readonly buffer Hits { Hit hits[]; };
layout(std430, binding=1) writeonly buffer Radiance { float radiance[]; };
uniform uint count;
uniform int model;
uniform vec4 coeff;
uniform vec2 extra;

const float PI = 3.141592653589793;
const float EPS = 1e-12;

vec3 unitOrZero(vec3 x) {
    float q = dot(x, x);
    return q > 0.0 ? x * inversesqrt(q) : vec3(0.0);
}

// Shkuratov phase law and Akimov disk. Evaluate the distance from the
// nearest limb instead of subtracting nearly equal angles at grazing view.
float shkuratov(float u, float v, float g, float hc, float hs) {
    float x = (u + v) / max(2.0 * hc, EPS);
    float y = (u - v) / max(2.0 * hs, EPS);
    float cosBeta = min(length(vec2(x, y)), 1.0);
    float span = max(2.0 * atan(hc, hs), EPS);
    float delta = atan(min(u, v), x * hs + abs(y) * hc);
    float disk = hc * sin(PI * delta / span) *
                 pow(cosBeta, 1.0 + coeff.y * g / span) / v;
    float phase = (exp(-coeff.z * g) + extra.x * exp(-coeff.w * g)) / (1.0 + extra.x);
    return coeff.x * phase * max(disk, 0.0);
}

// sin(angle), E1, E2 and eta in Hapke's macroscopic roughness correction.
vec4 geometry(float u, float t, float chi) {
    float s = sqrt(max(1.0 - u * u, 0.0));
    float cotangent = u / max(t * s, EPS);
    float e1 = exp((-2.0 / PI) * cotangent);
    float e2 = exp((-1.0 / PI) * cotangent * cotangent);
    return vec4(s, e1, e2, chi * (u + s * t * e2 / (2.0 - e1)));
}

vec3 roughGeometry(float u, float v, vec3 n, vec3 sun, vec3 view) {
    if (extra.y == 0.0) return vec3(u, v, 1.0);
    float t = tan(radians(extra.y));
    float chi = inversesqrt(1.0 + PI * t * t);
    float hi = max(u, v), lo = min(u, v);
    vec4 a = geometry(hi, t, chi), b = geometry(lo, t, chi);
    vec3 ps = sun - n * u, pv = view - n * v;
    float denom = length(ps) * length(pv);
    float c = denom > EPS ? clamp(dot(ps, pv) / denom, -1.0, 1.0) : 1.0;
    float s = denom > EPS ? length(cross(ps, pv)) / denom : 0.0;
    float psi = atan(s, c);
    // tan(psi / 2) is unbounded at pi. This nonnegative form avoids
    // evaluating tan at a rounded angle on the wrong side of pi/2.
    float f = exp(-2.0 * s / max(1.0 + c, EPS));
    if (c <= -0.99999) f = 0.0;
    float d = max(2.0 - b.y - (psi / PI) * a.y, EPS);
    float halfTerm = 0.5 * (1.0 - c) * a.z;
    float hiEff = chi * (hi + a.x * t * (c * b.z + halfTerm) / d);
    float loEff = chi * (lo + b.x * t * (b.z - halfTerm) / d);
    vec2 eff = u >= v ? vec2(hiEff, loEff) : vec2(loEff, hiEff);
    float shadow = chi * eff.y * u / (a.w * b.w) /
                   max(1.0 - f + f * chi * hi / a.w, EPS);
    return vec3(eff, shadow);
}

float H(float x, float r0) {
    float term = log(1.0 + 1.0 / max(x, EPS));
    return 1.0 / (1.0 - coeff.x * x * (r0 + (0.5 - r0 * x) * term));
}

float hapke(float u, float v, vec3 n, vec3 sun, vec3 view, float hc, float hs) {
    vec3 e = roughGeometry(u, v, n, sun, view);
    float b = coeff.y, c = coeff.z;
    float d = 2.0 * b * clamp(dot(sun, view), -1.0, 1.0);
    float phase = (1.0 - b * b) * 0.5 * (
        (1.0 + c) / pow(1.0 + b*b - d, 1.5) + (1.0 - c) / pow(1.0 + b*b + d, 1.5)
    );
    float surge = coeff.w / (1.0 + hs / max(hc * extra.x, EPS));
    float gamma = sqrt(1.0 - coeff.x);
    float r0 = (1.0 - gamma) / (1.0 + gamma);
    float imsa = H(e.x, r0) * H(e.y, r0) - 1.0;
    return coeff.x * 0.25 * e.x / max(e.x + e.y, EPS) * e.z * ((1.0 + surge) * phase + imsa);
}

float evaluate(vec3 n, vec3 sun, vec3 view) {
    float u = min(dot(n, sun), 1.0);
    float v = min(dot(n, view), 1.0);
    if (u <= 0.0 || v <= 0.0) return 0.0;
    u = max(u, EPS);
    v = max(v, EPS);
    if (model == 0) return 0.12 * u;
    if (model == 1) return 0.24 * u / (u + v);
    // Chord lengths stay well conditioned near opposition and the terminator.
    float hc = 0.5 * length(sun + view), hs = 0.5 * length(sun - view);
    if (hc == 0.0) return 0.0;
    if (model == 5) return hapke(u, v, n, sun, view, hc, hs);
    float g = 2.0 * atan(hs, hc);
    if (model == 4) return shkuratov(u, v, g, hc, hs);
    float deg = degrees(g);
    if (model == 2) {
        return exp(-2.9811422 - 0.0112862 * deg - 0.8084603 * v + 1.3248888 * u);
    }
    return u / (u + v) * exp(-1.479654495 - 0.000083528 * deg * deg
        + 0.012964707 * deg - 0.237774774 * sqrt(deg) + 0.556075496 * v
        + 0.663671460 * u - 0.439918609 * u * u);
}

void main() {
    uint i = gl_GlobalInvocationID.x;
    if (i >= count) return;
    Hit h = hits[i];
    float scale = max(h.normalAlbedo.w, 0.0) * clamp(h.viewVisibility.w, 0.0, 1.0);
    radiance[i] = scale * evaluate(unitOrZero(h.normalAlbedo.xyz),
                                  unitOrZero(h.sun.xyz), unitOrZero(h.viewVisibility.xyz));
}
"""


def software_renderer(name: str) -> bool:
    """Recognize common CPU rasterizers even when GL_VENDOR reports Mesa."""
    return any(
        s in name.lower()
        for s in (
            "llvmpipe",
            "softpipe",
            "swrast",
            "software rasterizer",
            "swiftshader",
            "microsoft basic render",
            "gdi generic",
            "lavapipe",
        )
    )


def _coefficients(
    model: str, p: HapkeParameters | ShkuratovParameters | None
) -> tuple[tuple[float, ...], tuple[float, ...]]:
    if model not in MODELS:
        raise ValueError(f"Unknown model {model!r}, expected one of {MODELS}")
    if model == "hapke" and (p is None or isinstance(p, HapkeParameters)):
        p = p or HapkeParameters()
        return (p.w, p.b, p.c, p.b0), (p.h, p.roughness_deg)
    if model == "shkuratov" and (p is None or isinstance(p, ShkuratovParameters)):
        p = p or ShkuratovParameters()
        return (p.normal_albedo, p.nu, p.mu1, p.mu2), (p.m, 0.0)
    if p is not None:
        raise TypeError(f"Invalid parameter type for {model}")
    return (0.0,) * 4, (0.0,) * 2


def _pack(
    normals: ArrayLike, sun: ArrayLike, view: ArrayLike, albedo: ArrayLike, visibility: ArrayLike
) -> tuple[np.ndarray, tuple[int, ...]]:
    n, s, v = (np.asarray(x) for x in (normals, sun, view))
    if any(x.ndim == 0 or x.shape[-1] != 3 for x in (n, s, v)):
        raise ValueError("Expected a direction with shape (..., 3)")
    shape = np.broadcast_shapes(
        n.shape[:-1], s.shape[:-1], v.shape[:-1], np.shape(albedo), np.shape(visibility)
    )
    data = np.empty((*shape, 12), dtype=np.float32)
    data[..., :3], data[..., 3] = n, albedo
    data[..., 4:7], data[..., 7] = v, visibility
    data[..., 8:11], data[..., 11] = s, 0.0
    return data.reshape(-1, 12), shape


class GPUPhotometry:
    """Reusable, thread-affine OpenGL 4.3 compute evaluator with float32 I/O."""

    def __init__(self, require_hardware: bool = True) -> None:
        self._owner = get_ident()
        try:
            self._ctx = moderngl.create_standalone_context(require=430, backend="egl")  # ty: ignore[invalid-argument-type]  # ModernGL types each context keyword as a dict.
        except Exception as exc:
            raise RuntimeError(
                f"OpenGL 4.3 via EGL is unavailable. Check your driver or use --backend cpu. {exc}"
            ) from exc
        self.renderer = self._ctx.info["GL_RENDERER"]
        self.vendor = self._ctx.info["GL_VENDOR"]
        self.version = self._ctx.info["GL_VERSION"]
        self.software = software_renderer(self.renderer)
        self._capacity = 0
        self._limit = min(1 << 20, self._ctx.info["GL_MAX_SHADER_STORAGE_BLOCK_SIZE"] // 48)
        self._shader = None
        try:
            if require_hardware and self.software:
                raise RuntimeError(
                    f"GPU required, EGL selected {self.renderer}. Use --backend gl to allow software execution."
                )
            self._shader = self._ctx.compute_shader(_GLSL)
        except Exception:
            self.close()
            raise

    def _check(self) -> None:
        if self._ctx is None:
            raise RuntimeError("Photometry context is closed")
        if get_ident() != self._owner:
            raise RuntimeError("Use the photometry context on the thread that created it")

    def __enter__(self) -> GPUPhotometry:
        self._check()
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def close(self) -> None:
        """Release the shader and its buffers on the owning thread."""
        if self._ctx is not None:
            self._check()
            with self._ctx:
                if self._capacity:
                    self._input.release()
                    self._output.release()
                if self._shader is not None:
                    self._shader.release()
            self._ctx.release()
            self._ctx = None

    def _reserve(self, count: int) -> None:
        assert self._ctx is not None
        if self._capacity < count:
            if self._capacity:
                self._input.release()
                self._output.release()
            self._capacity = min(self._limit, 1 << (count - 1).bit_length())
            self._input = self._ctx.buffer(reserve=self._capacity * 48, dynamic=True)
            self._output = self._ctx.buffer(reserve=self._capacity * 4, dynamic=True)

    def shade(
        self,
        normals: ArrayLike,
        sun: ArrayLike,
        view: ArrayLike,
        model: str = "hapke",
        *,
        relative_albedo: ArrayLike = 1.0,
        visibility: ArrayLike = 1.0,
        parameters: HapkeParameters | ShkuratovParameters | None = None,
    ) -> np.ndarray:
        """Apply the same model conventions and broadcasting as photometry.shade."""
        return self._run(normals, sun, view, model, relative_albedo, visibility, parameters, None)

    def profile(
        self,
        normals: ArrayLike,
        sun: ArrayLike,
        view: ArrayLike,
        model: str = "hapke",
        *,
        relative_albedo: ArrayLike = 1.0,
        visibility: ArrayLike = 1.0,
        parameters: HapkeParameters | ShkuratovParameters | None = None,
    ) -> tuple[np.ndarray, dict[str, float]]:
        """Return I/F and milliseconds for separately synchronized benchmark stages."""
        stages = {"pack": 0.0, "upload": 0.0, "dispatch": 0.0, "readback": 0.0}
        values = self._run(
            normals, sun, view, model, relative_albedo, visibility, parameters, stages
        )
        return values, stages

    def _run(
        self,
        normals: ArrayLike,
        sun: ArrayLike,
        view: ArrayLike,
        model: str,
        albedo: ArrayLike,
        visibility: ArrayLike,
        parameters: HapkeParameters | ShkuratovParameters | None,
        stages: dict[str, float] | None,
    ) -> np.ndarray:
        self._check()
        start = perf_counter_ns()
        coefficients = _coefficients(model, parameters)
        data, shape = _pack(normals, sun, view, albedo, visibility)
        values = np.empty(len(data), dtype=np.float32)
        if stages is not None:
            stages["pack"] = (perf_counter_ns() - start) * 1e-6
        if not len(data):
            return values.reshape(shape)
        assert self._ctx is not None and self._shader is not None
        with self._ctx:
            self._reserve(min(self._limit, len(data)))
            self._input.bind_to_storage_buffer(0)
            self._output.bind_to_storage_buffer(1)
            shader = self._shader
            shader["model"].value = MODELS.index(model)
            shader["coeff"].value, shader["extra"].value = coefficients  # ty: ignore[invalid-assignment]  # GL vector uniforms accept tuples.
            for offset in range(0, len(data), self._limit):
                chunk = data[offset : offset + self._limit]
                if stages is not None:
                    start = perf_counter_ns()
                self._input.write(chunk)
                if stages is not None:
                    self._ctx.finish()
                    end = perf_counter_ns()
                    stages["upload"] += (end - start) * 1e-6
                    start = end
                shader["count"].value = len(chunk)
                shader.run(group_x=(len(chunk) + 127) // 128)
                self._ctx.memory_barrier(moderngl.BUFFER_UPDATE_BARRIER_BIT)
                if stages is not None:
                    self._ctx.finish()
                    end = perf_counter_ns()
                    stages["dispatch"] += (end - start) * 1e-6
                    start = end
                self._output.read_into(values[offset : offset + len(chunk)], size=4 * len(chunk))
                if stages is not None:
                    stages["readback"] += (perf_counter_ns() - start) * 1e-6
        return values.reshape(shape)
