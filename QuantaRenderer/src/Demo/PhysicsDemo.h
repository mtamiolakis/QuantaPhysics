#pragma once

#include "Demo.h"

#include <Application/Application.h>
#include <Rendering/RenderList.h>
#include <Quanta.h>

#include <raymath.h>
#include <imgui.h>

namespace QuantaRenderer::Demos
{
	class PhysicsDemo : public Demo
	{
	protected:
		bool simulate;
		bool stepOnce = false;	// Step a single fixed update while paused
		Quanta::PhysicsWorld physicsWorld;

	public:
		PhysicsDemo(const Quanta::PhysicsWorldMemoryAllocationOptions& worldAllocOptions, const Quanta::PhysicsWorldOptions& worldOptions)
			: Demo(), simulate(false), physicsWorld(worldAllocOptions, worldOptions)
		{
			// Setup Application context.
			Application::context.physicsWorld = &physicsWorld;
		}

		virtual ~PhysicsDemo()
		{
			Application::context.physicsWorld = nullptr;
			Application::context.hasSelection = false;
			Application::context.selectedCollider = {};
		}

		virtual void FixedUpdate() override
		{
			if (simulate || stepOnce)
			{
				Step(Application::context.fixedDt);
				stepOnce = false;
			}
		}

		virtual void Step(const float dt)
		{
			physicsWorld.TimeStep(dt);
		}

		virtual void DrawGUI() override
		{
			ImGui::Checkbox("Simulate", &simulate);

			ImGui::SameLine();
			ImGui::BeginDisabled(simulate);
			if (ImGui::Button("Step"))
				stepOnce = true;
			ImGui::EndDisabled();
		}

		virtual bool OnInputEvent(const InputEvent& event) override
		{
			// Raycast towards the scene.
			// If a collider is hit we mark the event handled
			// and set the collider in the ApplicationContext.
			if (event.type == InputEventType::MouseButtonPressed && event.button == MOUSE_BUTTON_LEFT)
			{
				Quanta::ColliderHandle hitObject;

				if (RayCast(GetScreenToWorldRay(event.position, Application::context.camera), hitObject))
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

	protected:
		// Model matrix of a shape at the pose, with its size as scale.
		static Matrix PoseToMatrix(const Quanta::Math::Pose& pose, const Vector3& scale)
		{
			const Quanta::Math::Quaternion& q = pose.rotation;

			const Matrix s = MatrixScale(scale.x, scale.y, scale.z);
			const Matrix r = QuaternionToMatrix({ q.x, q.y, q.z, q.w });
			const Matrix t = MatrixTranslate(pose.position.x, pose.position.y, pose.position.z);

			// raymath applies the left matrix first: scale, then rotate, then move.
			return MatrixMultiply(MatrixMultiply(s, r), t);
		}

		// A box collider, drawn at its current world pose.
		void SubmitBox(RenderList& list, Quanta::ColliderHandle collider, const Quanta::Math::Vector3& extents, Color color) const
		{
			const Quanta::Math::Pose& pose = physicsWorld.colliders.worldPose[collider];
			const Vector3 size = { 2.0f * extents.x, 2.0f * extents.y, 2.0f * extents.z };

			list.shapes.push_back({ ShapeKind::Box, PoseToMatrix(pose, size), color });
		}

		// A sphere collider, drawn at its current world pose.
		void SubmitSphere(RenderList& list, Quanta::ColliderHandle collider, float radius, Color color) const
		{
			const Quanta::Math::Pose& pose = physicsWorld.colliders.worldPose[collider];

			list.shapes.push_back({ ShapeKind::Sphere, PoseToMatrix(pose, { radius, radius, radius }), color });
		}
	};

}
