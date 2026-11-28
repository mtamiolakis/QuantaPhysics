#pragma once

#include <Quanta/Math/Math.h>
#include "DebugColors.h"

#include <cstdint>

namespace Quanta
{
	// What a shape's color shows. One at a time.
	enum class DebugColorMode : uint8_t
	{
		State,              // Static, kinematic, awake, sleeping, trigger, softbody
		Sleep,              // Awake, sleep candidate, sleeping
		Island,             // A color per sleep island
		Body,               // A color per body: compounds read as one
		Layer,              // A color per collision layer
		Material,           // A color per surface material
		Speed,              // Heat map by linear speed, up to maxSpeed
		Mass,               // Heat map by mass, up to maxMass
		ConstraintColour    // The solver graph colour of the body's constraints
	};

	// What PhysicsWorld::DebugDraw draws, and in which colors.
	struct DebugDrawSettings
	{
		// ------ Categories ------
		bool shapes = true;             // Collider shapes, colored by colorMode
		bool bounds = false;            // Collider bounds
		bool centersOfMass = false;     // Mass frames as axes
		bool velocities = false;        // Linear velocity arrows
		bool contacts = false;          // Contact points
		bool contactNormals = false;
		bool contactImpulses = false;   // Normal impulse arrows
		bool joints = true;             // Anchors and frames
		bool jointLimits = false;
		bool softParticles = false;
		bool softConstraints = false;   // Distance, volume and bend constraints
		bool broadPhaseTree = false;    // BVH nodes

		// ------ Colors ------
		DebugColorMode colorMode = DebugColorMode::State;
		DebugColors colors = DebugColors::Default();

		// ------ Sizes ------
		float axisLength = 0.25f;       // Mass and joint frames
		float vectorScale = 0.1f;       // Velocities and impulses: metres per unit
		float pointSize = 0.03f;        // Contact points and particles

		// Heat map ranges: these values and above are drawn fully hot.
		float maxSpeed = 10.0f;         // m/s
		float maxMass = 100.0f;         // kg

		// ------ Culling ------
		bool cull = false;              // Draw only what overlaps cullBounds
		Math::Bounds cullBounds = Math::Bounds::Zero();

		static DebugDrawSettings Default() { return DebugDrawSettings(); }
	};
}