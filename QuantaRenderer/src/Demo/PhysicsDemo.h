#pragma once

#include "Demo.h"

#include <Application/Application.h>
#include <Rendering/RenderList.h>
#include <Quanta.h>

#include <unordered_map>

#include <raymath.h>
#include <imgui.h>

namespace QuantaRenderer::Demos
{
	class PhysicsDemo : public Demo
	{
	protected:
		bool simulate = true;
		bool stepOnce = false;	// Step a single fixed update while paused
		Quanta::PhysicsWorld physicsWorld;

		// GPU meshes of the triangle mesh shapes drawn so far, by shape handle. Freed with the demo.
		mutable std::unordered_map<int, Mesh> colliderMeshes;

		// A non-convex shape as a raylib mesh: unindexed (no 16-bit index limit) and flat shaded.
		const Mesh& GetColliderMesh(Quanta::ShapeHandle shapeHandle) const
		{
			const auto found = colliderMeshes.find(shapeHandle.GetRawValue());
			if (found != colliderMeshes.end())
				return found->second;

			Mesh mesh = {};

			physicsWorld.shapes.VisitNonConvex(shapeHandle, [&](const auto& shape)
				{
					int triangleCount = 0;
					for (uint32_t t = 0; t < shape.TriangleCount(); t++)
						triangleCount += shape.HasTriangle(t) ? 1 : 0;

					mesh.triangleCount = triangleCount;
					mesh.vertexCount = 3 * triangleCount;

					// raylib frees these with its own allocator when the mesh is unloaded.
					mesh.vertices = (float*)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
					mesh.normals = (float*)MemAlloc(mesh.vertexCount * 3 * sizeof(float));

					int written = 0;
					for (uint32_t t = 0; t < shape.TriangleCount(); t++)
					{
						if (!shape.HasTriangle(t))
							continue;

						Quanta::Math::Vector3 corners[3];
						shape.GetTriangle(t, corners[0], corners[1], corners[2]);
						const Quanta::Math::Vector3 normal = shape.TriangleNormal(t);

						for (int k = 0; k < 3; k++)
						{
							float* v = mesh.vertices + 9 * written + 3 * k;
							float* n = mesh.normals + 9 * written + 3 * k;

							v[0] = corners[k].x; v[1] = corners[k].y; v[2] = corners[k].z;
							n[0] = normal.x;     n[1] = normal.y;     n[2] = normal.z;
						}
						written++;
					}
				});

			UploadMesh(&mesh, false);
			return colliderMeshes.emplace(shapeHandle.GetRawValue(), mesh).first->second;
		}

		// Frees the drawn copy of a removed shape: its handle may be reused by the next shape added.
		void ReleaseColliderMesh(Quanta::ShapeHandle shapeHandle)
		{
			const auto found = colliderMeshes.find(shapeHandle.GetRawValue());
			if (found == colliderMeshes.end())
				return;

			UnloadMesh(found->second);
			colliderMeshes.erase(found);
		}

	public:
		PhysicsDemo(const Quanta::PhysicsWorldMemoryAllocationOptions& worldAllocOptions, const Quanta::PhysicsWorldOptions& worldOptions)
			: Demo(), simulate(false), physicsWorld(worldAllocOptions, worldOptions)
		{
			// Setup Application context.
			Application::context.physicsWorld = &physicsWorld;
		}

		virtual ~PhysicsDemo()
		{
			for (auto& [shape, mesh] : colliderMeshes)
				UnloadMesh(mesh);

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

		virtual void SetSimulating(bool simulating) override
		{
			simulate = simulating;
		}

		virtual void Step(const float dt)
		{
			physicsWorld.TimeStep(dt);
		}

		virtual void DrawHelpGUI()
		{
			// Draw camera controls
			Application::context.camera.DrawHelpGUI();
		}
		
		virtual void DrawGUI() override
		{
			DrawHelpGUI();

			ImGui::SeparatorText("Simulation");
			ImGui::BeginDisabled(simulate);
			if (ImGui::Button("Step", ImVec2(150, 20)))
				stepOnce = true;
			ImGui::EndDisabled();

			ImGui::Spacing();

			if (simulate)
			{
				if (ImGui::Button("Pause [P]", ImVec2(150, 20)))
				{
					simulate = false;
				}
			}
			else
			{
				if (ImGui::Button("Simulate [P]", ImVec2(150, 20)))
				{
					simulate = true;
				}
			}
		}

		virtual bool OnInputEvent(const InputEvent& event) override
		{
			// Raycast towards the scene.
			// If a collider is hit we mark the event handled
			// and set the collider in the ApplicationContext.
			if (event.type == InputEventType::MouseButtonPressed && event.button == MOUSE_BUTTON_LEFT)
			{
				Quanta::ColliderHandle hitObject;

				if (RayCast(GetScreenToWorldRay(event.position, Application::context.camera.Get()), hitObject))
				{
					Application::context.selectedCollider = hitObject;
					Application::context.hasSelection = true;

					return true;
				}

				// Clicking empty space clears the selection, but leaves the click to anything else that wants it.
				Application::context.hasSelection = false;
			}

			// Exit selected collider
			if (event.key == KEY_ESCAPE && event.type == InputEventType::KeyPressed && Application::context.hasSelection)
			{
				Application::context.hasSelection = false;
				return true;
			}

			// Do Pause/Play
			if (event.key == KEY_P)
			{
				if (event.type == InputEventType::KeyPressed)
				{
					simulate = !simulate;
					return true;
				}
			}

			return false;
		}

		// Raycasts to the scene with physics.
		// Returns true on collision and the collider it hit.
		bool RayCast(Ray r, Quanta::ColliderHandle& handle)
		{
			// raylib's ray (from the mouse) to the engine's: unlimited length, direction normalised by the constructor.
			const Quanta::Math::Ray ray(
				Quanta::Math::Vector3(r.position.x, r.position.y, r.position.z),
				Quanta::Math::Vector3(r.direction.x, r.direction.y, r.direction.z));

			// Every layer, triggers included: anything visible can be picked.
			Quanta::RaycastResult hit;
			if (!physicsWorld.Raycast(ray, Quanta::LayerMask::All(), true, hit))
				return false;

			handle = hit.collider;
			return true;
		}

	protected:
		// Model matrix of a shape at the pose, with its size as scale.
		static Matrix PoseToMatrix(const Quanta::Math::Pose& pose, const Quanta::Math::Vector3& scale)
		{
			const Quanta::Math::Quaternion& q = pose.rotation;

			const Matrix s = MatrixScale(scale.x, scale.y, scale.z);
			const Matrix r = QuaternionToMatrix({ q.x, q.y, q.z, q.w });
			const Matrix t = MatrixTranslate(pose.position.x, pose.position.y, pose.position.z);

			// raymath applies the left matrix first: scale, then rotate, then move.
			return MatrixMultiply(MatrixMultiply(s, r), t);
		}

		void SubmitColliderShape(RenderList& list, Quanta::ColliderHandle colliderHandle , Color color) const
		{
			const Quanta::Math::Pose& pose = physicsWorld.colliders.worldPose[colliderHandle];
			const Quanta::Collider& collider = physicsWorld.colliders.colliders[colliderHandle];

			switch (collider.shape.GetShapeType())
			{
			case Quanta::ShapeType::Box:
			{
				const Quanta::Box& shape = physicsWorld.shapes.Get<Quanta::Box>(collider.shape);
				
				list.shapes.push_back({ ShapeKind::Box, PoseToMatrix(pose, 2.0f * shape.halfExtents), color });
				break;
			}
			case Quanta::ShapeType::Sphere:
			{
				const Quanta::Sphere& shape = physicsWorld.shapes.Get<Quanta::Sphere>(collider.shape);

				list.shapes.push_back({ ShapeKind::Sphere, PoseToMatrix(pose, { shape.radius, shape.radius, shape.radius }), color });
				break;
			}
			case Quanta::ShapeType::Capsule:
			{
				const Quanta::Capsule& shape = physicsWorld.shapes.Get<Quanta::Capsule>(collider.shape);

				// The pose only: the renderer builds the capsule from its radius and length.
				ShapeItem item = { ShapeKind::Capsule, PoseToMatrix(pose, Quanta::Math::Vector3(1.0f, 1.0f, 1.0f)), color };
				item.radius = shape.radius;
				item.halfHeight = shape.halfHeight;
				list.shapes.push_back(item);
				break;
			}
			case Quanta::ShapeType::TriangleMesh:
			case Quanta::ShapeType::HeightField:
			{
				// Built and uploaded the first time it's drawn, then reused.
				const Mesh& mesh = GetColliderMesh(collider.shape);
				list.meshes.push_back({ &mesh, PoseToMatrix(pose, Quanta::Math::Vector3(1.0f, 1.0f, 1.0f)), color });
				// TODO: If we later remove and re-add triangle shapes on a demo, we must make sure to clear the mesh from the map,
				// otherwise, the old mesh will be drawn for the new handles.
				break;
			}
			}
		}

		void SubmitRigidbodyColliderShapes(RenderList& list, Quanta::RigidbodyHandle rbHandle, Color color) const
		{
			const std::vector<Quanta::ColliderHandle>& colliders = physicsWorld.rigidbodies.GetAttachedColliders(rbHandle);
			for (int i = 0; i < colliders.size(); i++)
			{
				SubmitColliderShape(list, colliders[i], color);
			}
		}

		void SubmitLabel(RenderList& list, Quanta::Math::Vector3 position, std::string text, Color color) const
		{
			list.labels.push_back(LabelItem{ *reinterpret_cast<Vector3*>(&position), text, color });
		}
	};

}
