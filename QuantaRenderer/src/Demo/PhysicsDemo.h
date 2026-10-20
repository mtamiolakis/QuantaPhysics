#pragma once

#include "Demo.h"

#include <Application/Application.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	class PhysicsDemo : public Demo
	{
	protected:
		bool simulate;
		Quanta::PhysicsWorld physicsWorld;

	public:
		PhysicsDemo(const Quanta::PhysicsWorldMemoryAllocationOptions& worldAllocOptions, const Quanta::PhysicsWorldOptions& worldOptions)
			: Demo(), physicsWorld(worldAllocOptions, worldOptions), simulate(false)
		{
			// Setup Application context.
			Application::context.physicsWorld = &physicsWorld;
		}

		virtual ~PhysicsDemo()
		{
			Application::context.physicsWorld = nullptr;
			Application::context.hasSelection = false;
		}

		virtual void FixedUpdate() override
		{
			if (simulate)
			{
				Step(Application::context.fixedDt);
			}
		}

		virtual void Step(const float dt)
		{
			physicsWorld.TimeStep(dt);
		}

		virtual bool OnInputEvent(const InputEvent& event) override
		{
			// Raycast towards the scene.
			// If a collider is hit we mark the event handled
			// and set the collider in the ApplicationContext.
			if (event.IsMouse() && event.button == MOUSE_BUTTON_LEFT)
			{
				// Get screen to 
				Quanta::ColliderHandle hitObject;

				if (RayCast(Ray(), hitObject))
				{
					Application::context.selectedCollider = hitObject;
					Application::context.hasSelection = true;

					return true;
				}
			}

			// Exit selected collider
			if (event.key == KEY_ESCAPE && event.type == InputEventType::KeyPressed && Application::context.hasSelection)
			{
				Application::context.hasSelection = false;
				return true;
			}

			return false;
		}

		// Raycasts to the scene with physics.
		// Returns true on collision and the collider it hit.
		bool RayCast(Ray r, Quanta::ColliderHandle& handle)
		{
			return false;
		}
	};

}
