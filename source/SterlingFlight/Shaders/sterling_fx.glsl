// Sterling Orbital webcast camera effects. SterlingFlight injects this before main() of a composite shader it generates
// from the game's own composite.frag at load; it uses that shader's globals: offscreenTexture (HDR scene),
// tonemapperIndex, tonemapExposure.
// tonemapperIndex bits: 0-7 game tonemapper, 8-10 mode (1 lens, 2 IR, 4 black-hot), 11-15 frame counter,
// 16-23 highlight threshold (log2 * 16 + 128), 24-31 flare intensity * 64.

uint sfxMode() { return (tonemapperIndex >> 8) & 7u; }
float sfxFrame() { return float((tonemapperIndex >> 11) & 31u); }
float sfxThreshold() { return exp2((float((tonemapperIndex >> 16) & 0xFFu) - 128.0) / 16.0); }
float sfxIntensity() { return float((tonemapperIndex >> 24) & 0xFFu) / 64.0; }
float sfxLuma(vec3 c) { return dot(c, vec3(0.2126, 0.7152, 0.0722)); }
float sfxHash(vec2 p) { return fract(sin(dot(p, vec2(12.9898, 78.233))) * 43758.5453); }

// exposed HDR colour above the highlight threshold (soft knee), zero elsewhere
vec3 sfxBright(vec2 uv)
{
    if (uv.x < 0.0 || uv.y < 0.0 || uv.x > 1.0 || uv.y > 1.0) return vec3(0.0);
    vec3 c = textureLod(offscreenTexture, uv, 0.0).rgb * tonemapExposure;
    float l = sfxLuma(c), t = sfxThreshold();
    float k = clamp((l - t) / t, 0.0, 1.0);
    return c * (k * k);
}

// soft lens ghost disc (slightly brighter rim), q in aspect-corrected units
float sfxDisc(vec2 q, float size)
{
    float r = length(q) / size;
    return smoothstep(1.0, 0.8, r) * (0.5 + 0.5 * smoothstep(0.35, 0.95, r));
}

// Lens flare from ONE light: the engine plume position the mod projects for this camera
// (sfxLightX/Y in uv, sfxLightR = plume core radius in uv; 0 = no burning engine in view).
// Its strength is the real scene brightness around that point, so a hidden plume gives no flare,
// and the ghosts are smooth shapes, not copies of the engine cluster.
vec3 sfxLens(vec3 color, vec2 uv)
{
    if (sfxLightR <= 0.0) return color;
    vec2 size = vec2(textureSize(offscreenTexture, 0));
    float aspect = size.x / size.y;
    vec2 L = vec2(sfxLightX, sfxLightY);

    vec3 E = sfxBright(L) * 2.0;
    for (int i = 0; i < 8; i++)
    {
        float a = float(i) * 0.7853982;
        float rr = (i % 2 == 0) ? 0.5 : 1.0;
        E += sfxBright(L + vec2(cos(a) / aspect, sin(a)) * sfxLightR * rr);
    }
    E /= 10.0;
    float e = 1.0 - exp(-sfxLuma(E) / (4.0 * sfxThreshold()));
    if (e <= 0.001) return color;
    vec3 hue = normalize(E + 1e-4) * 1.7320508;          // the plume's own colour

    // ghosts along the line from the light through the frame centre
    const float gpos[5]  = float[](0.38, 0.72, 1.28, 1.62, 2.15);
    const float gsize[5] = float[](0.012, 0.030, 0.020, 0.050, 0.085);
    const vec3  gtint[5] = vec3[](vec3(1.00, 0.70, 0.40), vec3(0.40, 0.75, 0.90), vec3(0.75, 0.55, 1.00),
                                  vec3(0.50, 0.90, 0.60), vec3(0.90, 0.80, 0.60));
    vec2 d = vec2(0.5) - L;
    vec3 ghosts = vec3(0.0);
    for (int i = 0; i < 5; i++)
    {
        vec2 q = (uv - (L + d * gpos[i])) * vec2(aspect, 1.0);
        ghosts += gtint[i] * sfxDisc(q, gsize[i]) * (i == 4 ? 0.5 : 1.0);
    }

    // anamorphic streak through the light + soft glow around it
    vec2 q0 = (uv - L) * vec2(aspect, 1.0);
    float streak = exp(-abs(q0.y) / (0.0025 + sfxLightR * 0.15)) * exp(-abs(q0.x) / 0.45);
    float glow = exp(-length(q0) / (sfxLightR * 2.5 + 0.01));

    vec3 flare = ghosts * 0.10 + vec3(0.45, 0.62, 1.0) * streak * 0.30 + hue * glow * 0.25;
    return color + flare * e * sfxIntensity() / max(tonemapExposure, 1e-4);
}

vec3 sfxPre(vec3 color, vec2 uv)
{
    if ((sfxMode() & 1u) != 0u) color = sfxLens(color, uv);
    return color;
}

// after tonemapping (SDR only): infrared sensor look, lens vignette
vec3 sfxPost(vec3 c, vec2 uv)
{
    uint m = sfxMode();
    if ((m & 2u) != 0u)
    {
        vec2 texel = 1.0 / vec2(textureSize(offscreenTexture, 0));
        float t = sfxThreshold();
        float v = 0.0, wsum = 0.0;
        for (int y = -1; y <= 1; y++)
        for (int x = -1; x <= 1; x++)
        {
            vec3 h = textureLod(offscreenTexture, uv + vec2(x, y) * texel * 1.5, 0.0).rgb * tonemapExposure;
            vec3 l = h / (1.0 + h);
            float sky = clamp((l.b - max(l.r, l.g)) * 5.0, 0.0, 1.0);   // blue sky reads cold
            float body = sfxLuma(l) * (1.0 - 0.85 * sky);
            float hot = smoothstep(t * 0.25, t, sfxLuma(h));           // plume reads hot
            float w = (x == 0 && y == 0) ? 4.0 : 1.0;
            v += (body * 0.5 + hot) * w;
            wsum += w;
        }
        v = clamp(v / wsum, 0.0, 1.0);
        v += (sfxHash(gl_FragCoord.xy + sfxFrame() * 13.7) - 0.5) * 0.05;   // sensor noise, moving
        v *= 0.97 + 0.03 * sin(gl_FragCoord.y * 3.14159);                  // faint line pattern
        if ((m & 4u) != 0u) v = 1.0 - v;
        c = vec3(clamp(v, 0.0, 1.0));
    }
    if ((m & 1u) != 0u)
    {
        vec2 d = uv - 0.5;
        c *= 1.0 - dot(d, d) * 0.45;
    }
    return c;
}
