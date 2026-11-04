#pragma once

#include <raylib.h>

namespace QuantaRenderer
{
	struct ViewSettings
	{
		Color background = { 30, 32, 36, 255 };

		// Sun light: where it comes from, in degrees.
		float lightYaw = 35.0f;			// around the vertical axis
		float lightElevation = 55.0f;	// above the horizon

		bool shadows = true;
		float shadowArea = 30.0f;		// width of the square the shadow map covers, in metres, centred on the origin
		float shadowSoftness = 0.05f;	// penumbra width per metre between occluder and receiver; 0 = hard

		// Debug views
		bool showBroadPhaseBounds = false;	// every broad phase proxy's bounds, active and static
		bool showBroadPhaseTree = false;	// the broad phase trees' internal nodes, coloured by depth
	};
}
