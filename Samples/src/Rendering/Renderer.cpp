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
		sphere = GenMeshSphere(1.0f, 12, 24);
		plane = GenMeshPlane(1.0f, 1.0f, 1, 1);
		cylinder = GenMeshCylinder(1.0f, 1.0f, 32);  // radius 1, from y = 0 to y = 1, with end caps
		lowSphere = GenMeshSphere(1.0f, 6, 8);
		lowCylinder = GenMeshCylinder(1.0f, 1.0f, 8);

		LoadLitShader(litShader, litLocations, Shaders::kLitVertex);
		LoadLitShader(litInstancedShader, litInstancedLocations, Shaders::kLitInstancedVertex);
		depthInstancedShader = LoadShaderFromMemory(Shaders::kDepthInstancedVertex, Shaders::kDepthFragment);

		litMaterial = LoadMaterialDefault();
		litMaterial.shader = litShader;

		litInstancedMaterial = LoadMaterialDefault();
		litInstancedMaterial.shader = litInstancedShader;

		depthMaterial = LoadMaterialDefault();

		depthInstancedMaterial = LoadMaterialDefault();
		depthInstancedMaterial.shader = depthInstancedShader;

		shadowMap = LoadShadowMap(kShadowMapResolution);
		lightViewProjection = MatrixIdentity();

		loaded = true;
	}

	void Renderer::LoadLitShader(Shader& shader, LitLocations& locations, const char* vertexSource)
	{
		shader = LoadShaderFromMemory(vertexSource, Shaders::kLitFragment);

		locations.lightDir = GetShaderLocation(shader, "lightDir");
		locations.viewPos = GetShaderLocation(shader, "viewPos");
		locations.lightVP = GetShaderLocation(shader, "lightVP");
		locations.shadowMap = GetShaderLocation(shader, "shadowMap");
		locations.shadowMapResolution = GetShaderLocation(shader, "shadowMapResolution");
		locations.shadowsEnabled = GetShaderLocation(shader, "shadowsEnabled");
		locations.shadowArea = GetShaderLocation(shader, "shadowArea");
		locations.shadowDepthRange = GetShaderLocation(shader, "shadowDepthRange");
		locations.shadowSoftness = GetShaderLocation(shader, "shadowSoftness");

		// These never change, and a shader keeps its uniform values.
		const int slot = kShadowMapSlot;
		const int resolution = kShadowMapResolution;
		const float depthRange = (float)(kShadowFar - kShadowNear);
		SetShaderValue(shader, locations.shadowMap, &slot, SHADER_UNIFORM_INT);
		SetShaderValue(shader, locations.shadowMapResolution, &resolution, SHADER_UNIFORM_INT);
		SetShaderValue(shader, locations.shadowDepthRange, &depthRange, SHADER_UNIFORM_FLOAT);
	}

	void Renderer::Unload()
	{
		if (!loaded)
			return;

		if (shadowMap.id > 0)
			rlUnloadFramebuffer(shadowMap.id);   // also deletes its depth texture

		// The materials only own their maps array; the shaders are unloaded on their own,
		// and the default texture belongs to raylib.
		MemFree(litMaterial.maps);
		MemFree(litInstancedMaterial.maps);
		MemFree(depthMaterial.maps);
		MemFree(depthInstancedMaterial.maps);
		UnloadShader(litShader);
		UnloadShader(litInstancedShader);
		UnloadShader(depthInstancedShader);

		UnloadMesh(cube);
		UnloadMesh(sphere);
		UnloadMesh(plane);
		UnloadMesh(cylinder);
		UnloadMesh(lowSphere);
		UnloadMesh(lowCylinder);

		batches.clear();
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
		default:                return nullptr;   // Capsules are a cylinder and two spheres: see CapsuleTransforms
		}
	}

	void Renderer::CapsuleTransforms(const ShapeItem& shape, Matrix outTransforms[3])
	{
		const float r = shape.radius;
		const float h = shape.halfHeight;

		// raymath applies the left matrix first. The cylinder mesh spans y = 0..1: centre it, then
		// scale it to the radius and the full straight length, then place it.
		outTransforms[0] = MatrixMultiply(
			MatrixMultiply(MatrixTranslate(0.0f, -0.5f, 0.0f), MatrixScale(r, 2.0f * h, r)),
			shape.transform);

		// The ends.
		outTransforms[1] = MatrixMultiply(MatrixMultiply(MatrixScale(r, r, r), MatrixTranslate(0.0f, h, 0.0f)), shape.transform);
		outTransforms[2] = MatrixMultiply(MatrixMultiply(MatrixScale(r, r, r), MatrixTranslate(0.0f, -h, 0.0f)), shape.transform);
	}

	void Renderer::BuildBatches(const RenderList& list)
	{
		for (Batch& batch : batches)
			batch.transforms.clear();

		auto add = [this](const Mesh* mesh, Color color, const Matrix& transform)
		{
			for (Batch& batch : batches)
			{
				if (batch.mesh == mesh && ColorIsEqual(batch.color, color))
				{
					batch.transforms.push_back(transform);
					return;
				}
			}

			batches.push_back({ mesh, color, { transform } });
		};

		for (const ShapeItem& shape : list.shapes)
		{
			const Mesh* sphereMesh = shape.lowPoly ? &lowSphere : &sphere;

			if (shape.kind == ShapeKind::Capsule)
			{
				Matrix parts[3];
				CapsuleTransforms(shape, parts);
				add(shape.lowPoly ? &lowCylinder : &cylinder, shape.color, parts[0]);
				add(sphereMesh, shape.color, parts[1]);
				add(sphereMesh, shape.color, parts[2]);
				continue;
			}

			if (shape.kind == ShapeKind::Sphere)
			{
				add(sphereMesh, shape.color, shape.transform);
				continue;
			}

			if (const Mesh* mesh = GetMesh(shape.kind))
				add(mesh, shape.color, shape.transform);
		}
	}

	void Renderer::DrawShapes(const RenderList& list, Material& material, Material& instancedMaterial)
	{
		// One instanced draw per mesh and colour. Everything opaque first, meshes included, then the translucent shapes,
		// so they blend over all that's behind them.
		BuildBatches(list);

		for (int pass = 0; pass < 2; pass++)
		{
			const bool translucentPass = pass == 1;

			// Translucent shapes don't write depth: they mustn't hide each other or anything drawn after them.
			if (translucentPass)
			{
				rlDrawRenderBatchActive();
				rlDisableDepthMask();
			}

			for (const Batch& batch : batches)
			{
				if (batch.transforms.empty() || (batch.color.a < 255) != translucentPass)
					continue;

				instancedMaterial.maps[MATERIAL_MAP_DIFFUSE].color = batch.color;
				DrawMeshInstanced(*batch.mesh, instancedMaterial, batch.transforms.data(), (int)batch.transforms.size());
			}

			for (const MeshItem& item : list.meshes)
			{
				if ((item.color.a < 255) != translucentPass)
					continue;

				material.maps[MATERIAL_MAP_DIFFUSE].color = item.color;

				if (item.doubleSided)
					rlDisableBackfaceCulling();

				DrawMesh(*item.mesh, material, item.transform);

				if (item.doubleSided)
					rlEnableBackfaceCulling();
			}

			if (translucentPass)
			{
				rlDrawRenderBatchActive();
				rlEnableDepthMask();
			}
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

		DrawShapes(list, depthMaterial, depthInstancedMaterial);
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

	void Renderer::SetLitUniforms(const Shader& shader, const LitLocations& locations, const Camera3D& camera, const ViewSettings& settings)
	{
		const Vector3 dir = LightDirection(settings);
		const int shadows = (settings.shadows && shadowMap.id > 0) ? 1 : 0;

		SetShaderValue(shader, locations.lightDir, &dir, SHADER_UNIFORM_VEC3);
		SetShaderValue(shader, locations.viewPos, &camera.position, SHADER_UNIFORM_VEC3);
		SetShaderValue(shader, locations.shadowsEnabled, &shadows, SHADER_UNIFORM_INT);
		SetShaderValue(shader, locations.shadowArea, &settings.shadowArea, SHADER_UNIFORM_FLOAT);
		SetShaderValue(shader, locations.shadowSoftness, &settings.shadowSoftness, SHADER_UNIFORM_FLOAT);
		SetShaderValueMatrix(shader, locations.lightVP, lightViewProjection);
	}

	void Renderer::Render(const RenderList& list, const Camera3D& camera, const ViewSettings& settings)
	{
		if (!loaded)
			return;

		SetLitUniforms(litShader, litLocations, camera, settings);
		SetLitUniforms(litInstancedShader, litInstancedLocations, camera, settings);

		// Draw what raylib has batched so far (grid, lines) before changing texture bindings.
		rlDrawRenderBatchActive();

		rlActiveTextureSlot(kShadowMapSlot);
		rlEnableTexture(shadowMap.depth.id);
		rlActiveTextureSlot(0);

		DrawShapes(list, litMaterial, litInstancedMaterial);

		// Unbind, or next frame's shadow pass would write to a texture that is still bound for reading.
		rlActiveTextureSlot(kShadowMapSlot);
		rlDisableTexture();
		rlActiveTextureSlot(0);
	}
}
