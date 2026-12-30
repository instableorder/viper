// The debug views `lines` and `triangle-size`: over what the ground, the city, the cockpit and models look like, the mesh they are
// drawn with. Only in the shaders built with TRIANGLES.
#ifndef VIPER_TRIANGLES_GLSL
#define VIPER_TRIANGLES_GLSL

#ifdef TRIANGLES
#extension GL_EXT_fragment_shader_barycentric : require

vec4 with_triangles(vec4 color) {
    // How far a pixel is from each of the three edges goes evenly across the picture.
    vec3 at = gl_BaryCoordNoPerspEXT;
    vec3 across = dFdx(at);
    vec3 down = dFdy(at);
    float pixels = 0.5 / max(abs(across.x * down.y - down.x * across.y), 1.0e-9);
    if (frame.params.x == VIPER_VIEW_LINES) {
        vec3 away = at / max(sqrt(across * across + down * down), vec3(1.0e-9));
        float line = 1.0 - smoothstep(0.5, 1.3, min(away.x, min(away.y, away.z)));
        // Where the lines would touch each other they fade, or far ground would be one flat colour.
        line *= smoothstep(8.0, 60.0, pixels);
        color.rgb = mix(color.rgb, vec3(0.0, 0.7, 0.9), 0.85 * line);
    } else if (frame.params.x == VIPER_VIEW_SIZES) {
        float size = clamp(log2(max(pixels, 1.0)) / 7.0, 0.0, 1.0);  // red: a pixel or less, yellow: 11, green: 128 and more
        vec3 tint = vec3(min(2.0 - 2.0 * size, 1.0), min(2.0 * size, 1.0), 0.0);
        color.rgb = (0.25 + 1.5 * dot(color.rgb, vec3(0.2126, 0.7152, 0.0722))) * tint;
    }
    return color;
}
#else
vec4 with_triangles(vec4 color) { return color; }
#endif

#endif
