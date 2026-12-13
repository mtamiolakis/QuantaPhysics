#pragma once

#include <raylib.h>
#include <Quanta.h>
#include <Application/CameraController.h>

namespace QuantaRenderer::Demos { class Demo; }

namespace QuantaRenderer
{
	struct ApplicationContext
	{
		float dt = 0;		// Update's dt
		float fixedDt = 1.0f / 60;	// Fixed Update's dt. The application steps with this; the Physics World panel edits it.

		CameraController camera;

		// Where the camera starts. Reset before a demo is created; the demo may set it in
		// its constructor, and the application then moves the camera there.
		CameraView cameraView = {};

		Demos::Demo* demo = nullptr;		// The current demo, set by the application
		const char* demoName = "";			// Its name in the demo registry
		bool restartDemoRequested = false;	// Set by the UI; the application recreates the demo next frame

		Quanta::PhysicsWorld* physicsWorld = nullptr;
		float stepMilliseconds = 0.0f;	// PhysicsWorld::TimeStep alone, smoothed. Written by PhysicsDemo; 0 without a world.

		bool hasSelection = false;
		Quanta::ColliderHandle selectedCollider = {};
	};
}