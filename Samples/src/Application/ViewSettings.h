#pragma once

#include <raylib.h>
#include <Quanta/DebugDraw/DebugDrawSettings.h>

namespace QuantaRenderer
{
	struct ViewSettings
	{
		Color background = { 30, 32, 36, 255 };

		// Sun light: where it comes from, in degrees.
		float lightYaw = 35.0f;			// around the vertical axis
		float lightElevation = 55.0f;	// above the horizon

		bool shadows = true;
		float shadowArea = 70.0f;		// width of the square the shadow map covers, in metres, centred on the origin
		float shadowSoftness = 0.03f;	// penumbra width per metre between occluder and receiver; 0 = hard

		bool debugView = false; // Debug view, from the engine (PhysicsWorld::DebugDraw)
		bool hideScene = false; // When debug view enabled, hides the scene, submitted by the demos
		Quanta::DebugDrawSettings debugDraw;
	};
}
