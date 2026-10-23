#include "Renderer.h"
#include "Shaders.h"

#include <raymath.h>
#include <rlgl.h>

#include <cmath>

namespace QuantaRenderer
{
	namespace
	{
		// The light's camera sits this far from the origin, against the light's direction.
		constexpr float kLightDistance = 40.0f;

		// Depth range of the shadow map. Tight around the scene, for depth precision.
		constexpr double kShadowNear = 1.0;
		constexpr double kShadowFar = 100.0;

		// A framebuffer with only a depth texture: no colour is needed for shadows.
		// From raylib's shaders_shadowmap_rendering example.
		RenderTexture2D LoadShadowMap(int resolution)
		{
			RenderTexture2D target = {};

			target.id = rlLoadFramebuffer();
			target.texture.width = resolution;
			target.texture.height = resolution;

			if (target.id > 0)
			{
				rlEnableFramebuffer(target.id);

				target.depth.id = rlLoadTextureDepth(resolution, resolution, false);
				target.depth.width = resolution;
				target.depth.height = resolution;
				target.depth.format = 19;   // 24-bit depth
				target.depth.mipmaps = 1;

				rlFramebufferAttach(target.id, target.depth.id, RL_ATTACHMENT_DEPTH, RL_ATTACHMENT_TEXTURE2D, 0);
				rlFramebufferComplete(target.id);

				rlDisableFramebuffer();
			}

			return target;
		}
	}

	void Renderer::Load()
	{
		if (loaded)
			return;

		// Unit shapes: the transform's scale gives them their size.
		cube = GenMeshCube(1.0f, 1.0f, 1.0f);
		sphere = GenMeshSphere(1.0f, 16, 32);
		plane = GenMeshPlane(1.0f, 1.0f, 1, 1);
		cylinder = GenMeshCylinder(1.0f, 1.0f, 32);  // radius 1, from y = 0 to y = 1, with end caps

		litShader = LoadShaderFromMemory(Shaders::kLitVertex, Shaders::kLitFragment);
		lightDirLoc = GetShaderLocation(litShader, "lightDir");
		viewPosLoc = GetShaderLocation(litShader, "viewPos");
		lightVPLoc = GetShaderLocation(litShader, "lightVP");
		shadowMapLoc = GetShaderLocation(litShader, "shadowMap");
		shadowMapResolutionLoc = GetShaderLocation(litShader, "shadowMapResolution");
		shadowsEnabledLoc = GetShaderLocation(litShader, "shadowsEnabled");
		shadowAreaLoc = GetShaderLocation(litShader, "shadowArea");
		shadowDepthRangeLoc = GetShaderLocation(litShader, "shadowDepthRange");
		shadowSoftnessLoc = GetShaderLocation(litShader, "shadowSoftness");

		// These never change, and a shader keeps its uniform values.
		const int slot = kShadowMapSlot;
		const int resolution = kShadowMapResolution;
		const float depthRange = (float)(kShadowFar - kShadowNear);
		SetShaderValue(litShader, shadowMapLoc, &slot, SHADER_UNIFORM_INT);
		SetShaderValue(litShader, shadowMapResolutionLoc, &resolution, SHADER_UNIFORM_INT);
		SetShaderValue(litShader, shadowDepthRangeLoc, &depthRange, SHADER_UNIFORM_FLOAT);

		litMaterial = LoadMaterialDefault();
		litMaterial.shader = litShader;

		depthMaterial = LoadMaterialDefault();

		shadowMap = LoadShadowMap(kShadowMapResolution);
		lightViewProjection = MatrixIdentity();

		loaded = true;
	}

	void Renderer::Unload()
	{
		if (!loaded)
			return;

		if (shadowMap.id > 0)
			rlUnloadFramebuffer(shadowMap.id);   // also deletes its depth texture

		// The materials only own their maps array; the shader is unloaded on its own,
		// and the default texture belongs to raylib.
		MemFree(litMaterial.maps);
		MemFree(depthMaterial.maps);
		UnloadShader(litShader);

		UnloadMesh(cube);
		UnloadMesh(sphere);
		UnloadMesh(plane);

		loaded = false;
	}

	Vector3 Renderer::LightDirection(const ViewSettings& settings)
	{
		const float yaw = settings.lightYaw * DEG2RAD;
		const float elevation = settings.lightElevation * DEG2RAD;

		// Where the light comes from; it travels the opposite way.
		const Vector3 towardLight =
		{
			cosf(elevation) * sinf(yaw),
			sinf(elevation),
			cosf(elevation) * cosf(yaw)
		};

		return Vector3Negate(Vector3Normalize(towardLight));
	}

	const Mesh* Renderer::GetMesh(ShapeKind kind) const
	{
		switch (kind)
		{
		case ShapeKind::Box:    return &cube;
		case ShapeKind::Sphere: return &sphere;
		case ShapeKind::Plane:  return &plane;
		default:                return nullptr;   // TODO: capsules need their own mesh, scale can't make one
		}
	}

	void Renderer::DrawShapes(const RenderList& list, Material& material)
	{
		for (const ShapeItem& shape : list.shapes)
		{
			material.maps[MATERIAL_MAP_DIFFUSE].color = shape.color;

			if (shape.kind == ShapeKind::Capsule)
			{
				DrawCapsule(shape, material);
				continue;
			}

			const Mesh* mesh = GetMesh(shape.kind);
			if (mesh == nullptr)
				continue;

			DrawMesh(*mesh, material, shape.transform);
		}

		for (const MeshItem& item : list.meshes)
		{
			material.maps[MATERIAL_MAP_DIFFUSE].color = item.color;
			DrawMesh(*item.mesh, material, item.transform);
		}
	}

	void Renderer::DrawCapsule(const ShapeItem& shape, Material& material)
	{
		const float r = shape.radius;
		const float h = shape.halfHeight;

		// raymath applies the left matrix first. The cylinder mesh spans y = 0..1: centre it, then
		// scale it to the radius and the full straight length, then place it.
		const Matrix cylinderTransform = MatrixMultiply(
			MatrixMultiply(MatrixTranslate(0.0f, -0.5f, 0.0f), MatrixScale(r, 2.0f * h, r)),
			shape.transform);
		DrawMesh(cylinder, material, cylinderTransform);

		// The ends.
		for (float end : { h, -h })
		{
			const Matrix endTransform = MatrixMultiply(
				MatrixMultiply(MatrixScale(r, r, r), MatrixTranslate(0.0f, end, 0.0f)),
				shape.transform);
			DrawMesh(sphere, material, endTransform);
		}
	}

	void Renderer::RenderShadows(const RenderList& list, const ViewSettings& settings)
	{
		if (!loaded || !settings.shadows || shadowMap.id == 0)
			return;

		const Vector3 dir = LightDirection(settings);

		// An orthographic camera looking along the light: a sun's rays are parallel.
		Camera3D light = {};
		light.target = { 0.0f, 0.0f, 0.0f };
		light.position = Vector3Scale(dir, -kLightDistance);
		light.up = fabsf(dir.y) > 0.99f ? Vector3{ 0.0f, 0.0f, 1.0f } : Vector3{ 0.0f, 1.0f, 0.0f };
		light.fovy = settings.shadowArea;   // for an orthographic camera: the height of the view, in metres
		light.projection = CAMERA_ORTHOGRAPHIC;

		const double previousNear = rlGetCullDistanceNear();
		const double previousFar = rlGetCullDistanceFar();

		BeginTextureMode(shadowMap);
		ClearBackground(WHITE);
		rlSetClipPlanes(kShadowNear, kShadowFar);

		BeginMode3D(light);
		const Matrix lightView = rlGetMatrixModelview();
		const Matrix lightProjection = rlGetMatrixProjection();

		DrawShapes(list, depthMaterial);
		EndMode3D();

		rlSetClipPlanes(previousNear, previousFar);
		EndTextureMode();

		lightViewProjection = MatrixMultiply(lightView, lightProjection);
	}

	void Renderer::RenderLabels(const RenderList& list, const Camera3D& camera)
	{
		const Vector3 forward = Vector3Subtract(camera.target, camera.position);

		for (const LabelItem& label : list.labels)
		{
			// Only in front of the camera: behind it, the projection would mirror it onto the screen.
			if (Vector3DotProduct(Vector3Subtract(label.position, camera.position), forward) <= 0.0f)
				continue;

			const Vector2 screen = GetWorldToScreen(label.position, camera);
			const int fontSize = 20;
			const int width = MeasureText(label.text.c_str(), fontSize);

			DrawText(label.text.c_str(), (int)screen.x - width / 2, (int)screen.y - fontSize / 2, fontSize, label.color);
		}
	}

	void Renderer::Render(const RenderList& list, const Camera3D& camera, const ViewSettings& settings)
	{
		if (!loaded)
			return;

		const Vector3 dir = LightDirection(settings);
		const int shadows = (settings.shadows && shadowMap.id > 0) ? 1 : 0;

		SetShaderValue(litShader, lightDirLoc, &dir, SHADER_UNIFORM_VEC3);
		SetShaderValue(litShader, viewPosLoc, &camera.position, SHADER_UNIFORM_VEC3);
		SetShaderValue(litShader, shadowsEnabledLoc, &shadows, SHADER_UNIFORM_INT);
		SetShaderValue(litShader, shadowAreaLoc, &settings.shadowArea, SHADER_UNIFORM_FLOAT);
		SetShaderValue(litShader, shadowSoftnessLoc, &settings.shadowSoftness, SHADER_UNIFORM_FLOAT);
		SetShaderValueMatrix(litShader, lightVPLoc, lightViewProjection);

		// Draw what raylib has batched so far (grid, lines) before changing texture bindings.
		rlDrawRenderBatchActive();

		rlActiveTextureSlot(kShadowMapSlot);
		rlEnableTexture(shadowMap.depth.id);
		rlActiveTextureSlot(0);

		DrawShapes(list, litMaterial);

		// Unbind, or next frame's shadow pass would write to a texture that is still bound for reading.
		rlActiveTextureSlot(kShadowMapSlot);
		rlDisableTexture();
		rlActiveTextureSlot(0);
	}
}
