#pragma once

// Shader sources, embedded so the renderer doesn't depend on the working directory.

namespace QuantaRenderer::Shaders
{
	// Meshes lit by the sun, with shadows. raylib's DrawMesh fills in mvp, matModel, matNormal and colDiffuse.
	inline const char* kLitVertex = R"(#version 330

in vec3 vertexPosition;
in vec3 vertexNormal;

uniform mat4 mvp;
uniform mat4 matModel;
uniform mat4 matNormal;

out vec3 fragPosition;
out vec3 fragNormal;

void main()
{
    fragPosition = vec3(matModel * vec4(vertexPosition, 1.0));
    fragNormal = normalize(vec3(matNormal * vec4(vertexNormal, 0.0)));
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
)";

	// The lit vertex shader for DrawMeshInstanced: the model matrix comes per instance, and raylib sets mvp to view * projection.
	inline const char* kLitInstancedVertex = R"(#version 330

in vec3 vertexPosition;
in vec3 vertexNormal;
in mat4 instanceTransform;

uniform mat4 mvp;

out vec3 fragPosition;
out vec3 fragNormal;

void main()
{
    vec4 world = instanceTransform * vec4(vertexPosition, 1.0);
    fragPosition = world.xyz;
    fragNormal = normalize(transpose(inverse(mat3(instanceTransform))) * vertexNormal);
    gl_Position = mvp * world;
}
)";

	// Depth only, for the shadow map, with DrawMeshInstanced.
	inline const char* kDepthInstancedVertex = R"(#version 330

in vec3 vertexPosition;
in mat4 instanceTransform;

uniform mat4 mvp;

void main()
{
    gl_Position = mvp * instanceTransform * vec4(vertexPosition, 1.0);
}
)";

	inline const char* kDepthFragment = R"(#version 330

out vec4 finalColor;

void main()
{
    finalColor = vec4(1.0);
}
)";

	inline const char* kLitFragment = R"(#version 330

in vec3 fragPosition;
in vec3 fragNormal;

uniform vec4 colDiffuse;

uniform vec3 lightDir;          // the direction the light travels, normalised
uniform vec3 viewPos;

uniform mat4 lightVP;           // the light's view-projection, for the shadow map
uniform sampler2D shadowMap;
uniform int shadowMapResolution;
uniform int shadowsEnabled;
uniform float shadowArea;       // metres the shadow map covers (its width)
uniform float shadowDepthRange; // metres between the shadow map's near and far planes
uniform float shadowSoftness;   // penumbra width per metre between occluder and receiver (the sun's angular size)

out vec4 finalColor;

// Penumbras are searched for up to this far from the occluder, in metres.
const float kMaxOccluderDistance = 4.0;
const float kBaseBias = 0.0003;

// Sample offsets spread evenly over a unit disk.
const vec2 kPoisson[16] = vec2[](
    vec2(-0.94201624, -0.39906216), vec2( 0.94558609, -0.76890725),
    vec2(-0.09418410, -0.92938870), vec2( 0.34495938,  0.29387760),
    vec2(-0.91588581,  0.45771432), vec2(-0.81544232, -0.87912464),
    vec2(-0.38277543,  0.27676845), vec2( 0.97484398,  0.75648379),
    vec2( 0.44323325, -0.97511554), vec2( 0.53742981, -0.47373420),
    vec2(-0.26496911, -0.41893023), vec2( 0.79197514,  0.19090188),
    vec2(-0.24188840,  0.99706507), vec2(-0.81409955,  0.91437590),
    vec2( 0.19984126,  0.78641367), vec2( 0.14383161, -0.14100790)
);

// Is the shadow map depth at uv in front of the receiver? The bias grows with the sample's
// distance, because a slanted receiver's own depth changes across the kernel.
float Occluded(vec2 uv, vec2 offset, float receiver, float depthPerUV)
{
    float bias = kBaseBias + length(offset) * depthPerUV;
    return (receiver - bias > texture(shadowMap, uv + offset).r) ? 1.0 : 0.0;
}

// 1 = lit, 0 = in shadow. Percentage-closer soft shadows: the penumbra widens with the
// distance between the occluder and the receiver, so shadows are sharp at contacts.
float ShadowFactor(vec3 n, vec3 l)
{
    if (shadowsEnabled == 0)
        return 1.0;

    // Offsetting along the normal avoids shadow acne better than a depth bias alone.
    vec4 p = lightVP * vec4(fragPosition + n * 0.02, 1.0);
    p.xyz = p.xyz / p.w * 0.5 + 0.5;

    // Outside the shadow map: no data, so lit.
    if (p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0 || p.z > 1.0)
        return 1.0;

    float texel = 1.0 / float(shadowMapResolution);

    // How fast this surface's depth (as the light sees it) changes per unit of shadow map uv.
    float ndl = clamp(dot(n, l), 0.05, 1.0);
    float tanTheta = min(sqrt(1.0 - ndl * ndl) / ndl, 10.0);
    float depthPerUV = tanTheta * shadowArea / shadowDepthRange;

    // A random rotation of the sample pattern per pixel: noise instead of visible repeating patterns.
    float angle = 6.2831853 * fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
    mat2 rotation = mat2(cos(angle), sin(angle), -sin(angle), cos(angle));

    // 1. Blocker search: the average depth of whatever is between this point and the light.
    float searchUV = max(shadowSoftness * kMaxOccluderDistance / shadowArea, 2.0 * texel);

    float blockerDepth = 0.0;
    float blockers = 0.0;
    for (int i = 0; i < 16; i++)
    {
        vec2 offset = rotation * kPoisson[i] * searchUV;
        float depth = texture(shadowMap, p.xy + offset).r;
        if (p.z - kBaseBias - length(offset) * depthPerUV > depth)
        {
            blockerDepth += depth;
            blockers += 1.0;
        }
    }

    if (blockers == 0.0)
        return 1.0;

    blockerDepth /= blockers;

    // 2. Penumbra width: proportional to the distance from the blockers, in metres.
    float occluderDistance = (p.z - blockerDepth) * shadowDepthRange;
    float filterUV = clamp(shadowSoftness * occluderDistance / shadowArea, 1.5 * texel, searchUV);

    // 3. Filter over the penumbra.
    float occluded = 0.0;
    for (int i = 0; i < 16; i++)
        occluded += Occluded(p.xy, rotation * kPoisson[i] * filterUV, p.z, depthPerUV);

    return 1.0 - occluded / 16.0;
}

void main()
{
    vec3 n = normalize(gl_FrontFacing ? fragNormal : -fragNormal);
    vec3 l = -lightDir;
    vec3 v = normalize(viewPos - fragPosition);

    vec3 albedo = pow(colDiffuse.rgb, vec3(2.2));       // sRGB colour -> linear

    // Facing away from the light: unlit anyway, so skip the shadow lookups.
    float diffuse = max(dot(n, l), 0.0);
    float lit = diffuse > 0.0 ? diffuse * ShadowFactor(n, l) : 0.0;

    // Ambient: cool from the sky above, darker and warmer from the ground below.
    vec3 ambient = mix(vec3(0.08, 0.07, 0.06), vec3(0.22, 0.25, 0.32), n.y * 0.5 + 0.5);
    vec3 lightColor = vec3(1.25, 1.2, 1.1);

    vec3 h = normalize(l + v);
    float specular = pow(max(dot(n, h), 0.0), 48.0) * 0.25;

    vec3 color = albedo * (ambient + lightColor * lit) + lightColor * specular * lit;

    finalColor = vec4(pow(color, vec3(1.0 / 2.2)), colDiffuse.a);   // linear -> screen
}
)";
}
