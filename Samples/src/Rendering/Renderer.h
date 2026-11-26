#pragma once

#include <Rendering/RenderList.h>
#include <Application/ViewSettings.h>

#include <raylib.h>

#include <vector>

namespace QuantaRenderer
{
	// Draws a RenderList with meshes and labels.
	class Renderer
	{
	public:
		void Load();
		void Unload();

		// Draws the depth of every shape, seen from the sun, into the shadow map.
		void RenderShadows(const RenderList& list, const ViewSettings& settings);

		// Draws the shapes lit and shadowed. Call inside BeginMode3D.
		void Render(const RenderList& list, const Camera3D& camera, const ViewSettings& settings);

		// Renders labels.
		void RenderLabels(const RenderList& list, const Camera3D& camera);

	private:
		// The uniform locations of a lit shader.
		struct LitLocations
		{
			int lightDir = -1;
			int viewPos = -1;
			int lightVP = -1;
			int shadowMap = -1;
			int shadowMapResolution = -1;
			int shadowsEnabled = -1;
			int shadowArea = -1;
			int shadowDepthRange = -1;
			int shadowSoftness = -1;
		};

		// The shapes of one mesh and colour, drawn with one instanced call.
		struct Batch
		{
			const Mesh* mesh;
			Color color;
			std::vector<Matrix> transforms;
		};

		void LoadLitShader(Shader& shader, LitLocations& locations, const char* vertexSource);
		void SetLitUniforms(const Shader& shader, const LitLocations& locations, const Camera3D& camera, const ViewSettings& settings);

		void BuildBatches(const RenderList& list);
		void DrawShapes(const RenderList& list, Material& material, Material& instancedMaterial);
		const Mesh* GetMesh(ShapeKind kind) const;

		// A capsule as a cylinder and two end spheres.
		static void CapsuleTransforms(const ShapeItem& shape, Matrix outTransforms[3]);

		static Vector3 LightDirection(const ViewSettings& settings);

		static constexpr int kShadowMapResolution = 2048;
		static constexpr int kShadowMapSlot = 15;   // texture slot, above the 12 that raylib's materials may use

		bool loaded = false;

		Mesh cube = {};
		Mesh sphere = {};
		Mesh plane = {};
		Mesh cylinder = {};
		Mesh lowSphere = {};
		Mesh lowCylinder = {};

		// Single draws (surface meshes) and instanced draws (shapes).
		Shader litShader = {};
		Shader litInstancedShader = {};
		Shader depthInstancedShader = {};
		LitLocations litLocations;
		LitLocations litInstancedLocations;

		Material litMaterial = {};
		Material litInstancedMaterial = {};
		Material depthMaterial = {};            // default shader: the shadow pass only needs depth
		Material depthInstancedMaterial = {};

		// Reused every frame, so the transforms aren't reallocated.
		std::vector<Batch> batches;

		RenderTexture2D shadowMap = {};
		Matrix lightViewProjection = {};
	};
}
