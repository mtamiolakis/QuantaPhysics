#pragma once

#include <Rendering/RenderList.h>
#include <Application/ViewSettings.h>

#include <raylib.h>

namespace QuantaRenderer
{
	// Draws a RenderList with meshes, a lit shader and sun shadows.
	//
	// Per frame:
	//   RenderShadows(list, settings);      before BeginDrawing (it draws into the shadow map)
	//   BeginDrawing(); ... BeginMode3D(camera);
	//   Render(list, camera, settings);     inside BeginMode3D
	class Renderer
	{
	public:
		// Needs the window (GL context): call after InitWindow, and Unload before CloseWindow.
		void Load();
		void Unload();

		// Draws the depth of every shape, seen from the sun, into the shadow map.
		void RenderShadows(const RenderList& list, const ViewSettings& settings);

		// Draws the shapes lit and shadowed. Call inside BeginMode3D.
		void Render(const RenderList& list, const Camera3D& camera, const ViewSettings& settings);

	private:
		void DrawShapes(const RenderList& list, Material& material);
		const Mesh* GetMesh(ShapeKind kind) const;

		static Vector3 LightDirection(const ViewSettings& settings);

		static constexpr int kShadowMapResolution = 2048;
		static constexpr int kShadowMapSlot = 15;   // texture slot, above the 12 that raylib's materials may use

		bool loaded = false;

		Mesh cube = {};
		Mesh sphere = {};
		Mesh plane = {};

		Shader litShader = {};
		Material litMaterial = {};
		Material depthMaterial = {};   // default shader: the shadow pass only needs depth

		RenderTexture2D shadowMap = {};
		Matrix lightViewProjection = {};

		int lightDirLoc = -1;
		int viewPosLoc = -1;
		int lightVPLoc = -1;
		int shadowMapLoc = -1;
		int shadowMapResolutionLoc = -1;
		int shadowsEnabledLoc = -1;
		int shadowAreaLoc = -1;
		int shadowDepthRangeLoc = -1;
		int shadowSoftnessLoc = -1;
	};
}
