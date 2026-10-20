#pragma once

#include <raylib.h>
#include <Quanta.h>

namespace QuantaRenderer
{
	struct ApplicationContext
	{
		float dt = 0;		// Update's dt
		float fixedDt= 0;	// Fixed Update's dt

		Camera camera = {};	// Set by the application

		Quanta::PhysicsWorld* physicsWorld = nullptr;

		bool hasSelection = false;
		Quanta::ColliderHandle selectedCollider = {};
	};
}