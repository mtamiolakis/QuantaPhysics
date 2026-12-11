#pragma once

#include "Demo.h"

#include <Application/Application.h>
#include <Rendering/RenderList.h>
#include <Quanta.h>
#include <Quanta/Softbodies/Softbody.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <unordered_map>

#include <raymath.h>
#include <imgui.h>

namespace QuantaRenderer::Demos
{
	class PhysicsDemo : public Demo
	{
	public:
		PhysicsDemo(const Quanta::PhysicsWorldConfiguration& config, const Quanta::PhysicsWorldOptions& worldOptions)
			: Demo(), simulate(false), physicsWorld(config, worldOptions)
		{
			// Setup Application context.
			Application::context.physicsWorld = &physicsWorld;
		}

		virtual ~PhysicsDemo()
		{
			for (auto& [shape, mesh] : colliderMeshes)
				UnloadMesh(mesh);
			for (auto& [shape, mesh] : softMeshes)
				UnloadMesh(mesh);

			Application::context.physicsWorld = nullptr;
			Application::context.stepMilliseconds = 0.0f;
			Application::context.hasSelection = false;
			Application::context.selectedCollider = {};
		}

		void FixedUpdate() final
		{
			if (!simulate && !stepOnce)
				return;

			const float dt = Application::context.fixedDt;

			if (grabbing)
				MoveGrabAnchor();

			PreStep(dt);

			const auto start = std::chrono::steady_clock::now();
			physicsWorld.TimeStep(dt);
			lastStepMilliseconds = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - start).count();
			stepMilliseconds = stepMilliseconds > 0.0f ? stepMilliseconds + 0.05f * (lastStepMilliseconds - stepMilliseconds) : lastStepMilliseconds;
			Application::context.stepMilliseconds = stepMilliseconds;

			PostStep(dt);
			stepOnce = false;
		}

		void SetSimulating(bool simulating) override
		{
			simulate = simulating;
		}

		bool OnInputEvent(const InputEvent& event) final
		{
			// The demo first, so it can take a click or a key before the base.
			if (OnDemoInput(event))
				return true;

			if (event.button == MOUSE_BUTTON_LEFT && event.type == InputEventType::MouseButtonPressed)
			{
				// Ctrl + click selects the collider under the mouse; clicking empty space clears the selection.
				if (IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL))
				{
					Quanta::ColliderHandle hitObject;
					if (RayCast(GetScreenToWorldRay(event.position, Application::context.camera.Get()), hitObject))
					{
						Application::context.selectedCollider = hitObject;
						Application::context.hasSelection = true;
						return true;
					}

					Application::context.hasSelection = false;
					return false;
				}

				// A plain click grabs. Handling the press captures the button, so its release comes back here.
				return BeginGrab(event.position);
			}

			if (event.button == MOUSE_BUTTON_LEFT && event.type == InputEventType::MouseButtonReleased && grabbing)
			{
				EndGrab();
				return true;
			}

			// The wheel pulls the held point towards the camera or pushes it away, by a share of the distance so it feels the same near and far.
			// The camera only takes the wheel while the right button is held.
			if (event.type == InputEventType::MouseWheel && grabbing)
			{
				grabDistance = std::max(kMinGrabDistance, grabDistance * std::pow(kGrabWheelFactor, event.wheel));
				return true;
			}

			// Exit selected collider
			if (event.key == KEY_ESCAPE && event.type == InputEventType::KeyPressed && Application::context.hasSelection)
			{
				Application::context.hasSelection = false;
				return true;
			}

			// Pause/Play
			if (event.key == KEY_P && event.type == InputEventType::KeyPressed)
			{
				simulate = !simulate;
				return true;
			}

			// Throw a ball from the camera toward the mouse.
			if (event.key == KEY_B && event.type == InputEventType::KeyPressed)
			{
				ThrowBall();
				return true;
			}

			return false;
		}

		void Submit(RenderList& list) final
		{
			SubmitDemo(list);

			for (const ThrownBall& ball : thrownBalls)
				SubmitRigidbodyColliderShapes(list, ball.body, kThrownBallColor);
		}

		void DrawDebug() final
		{
			DrawDemoDebug();
			DrawGrab();
		}

		void DrawGUI() final
		{
			DrawDescription();

			ImGui::SeparatorText("Mouse");
			ImGui::Text("LMB - Grab a body\nWheel - Nearer/farther while grabbing\nCtrl+LMB - Select a collider\nEsc - Clear the selection");
			ImGui::Spacing();

			Application::context.camera.DrawHelpGUI();

			ImGui::SeparatorText("Simulation");
			ImGui::BeginDisabled(simulate);
			if (ImGui::Button("Step", ImVec2(150, 20)))
				stepOnce = true;
			ImGui::EndDisabled();

			ImGui::Spacing();

			if (ImGui::Button(simulate ? "Pause [P]" : "Simulate [P]", ImVec2(150, 20)))
				simulate = !simulate;

			ImGui::SeparatorText("Grabbing");
			ImGui::BeginDisabled(grabbing);
			ImGui::SliderFloat("Grab compliance", &grabCompliance, 0.0001f, 0.1f, "%.4f", ImGuiSliderFlags_Logarithmic);
			ImGui::SetItemTooltip("Low: the body follows the mouse closely. High: a softer, springy pull. Applies to the next grab.");
			ImGui::EndDisabled();

			ImGui::SeparatorText("Throwing");
			ImGui::TextDisabled("B - Throw a ball toward the mouse");
			ImGui::SliderFloat("Ball radius", &throwRadius, 0.05f, 1.0f, "%.2f m");
			ImGui::SliderFloat("Ball mass", &throwMass, 0.1f, 1000.0f, "%.1f kg", ImGuiSliderFlags_Logarithmic);
			ImGui::SliderFloat("Ball speed", &throwSpeed, 1.0f, 100.0f, "%.0f m/s");
			ImGui::BeginDisabled(thrownBalls.empty());
			if (ImGui::Button("Clear balls", ImVec2(150, 20)))
				ClearThrownBalls();
			ImGui::EndDisabled();
			ImGui::SameLine();
			ImGui::Text("%d / %d", (int)thrownBalls.size(), kMaxThrownBalls);

			DrawDemoGUI();
		}

	protected:
		bool simulate = true;
		bool stepOnce = false;	// Step a single fixed update while paused
		Quanta::PhysicsWorld physicsWorld;

		// ---- Hooks: empty by default, so overrides have nothing to call ----

		// Before and after the world steps, e.g. spawning or moving kinematic bodies.
		virtual void PreStep(float dt) {}
		virtual void PostStep(float dt) {}

		// The demo's bodies and shapes, drawn before the thrown balls.
		virtual void SubmitDemo(RenderList& list) {}

		// Before the base's selection, grabbing and keys. Return true to take the event.
		virtual bool OnDemoInput(const InputEvent& event) { return false; }

		// Overlays inside BeginMode3D, drawn before the grab line.
		virtual void DrawDemoDebug() {}

		// The top of the panel, above the mouse and camera help.
		virtual void DrawDescription() {}

		// The demo's own panels, below the simulation and grabbing controls.
		virtual void DrawDemoGUI() {}

		// ---- Grabbing: a plain left drag pulls the body under the mouse, with a distance joint to a world point ----

		// Whether this rigidbody is the one being pulled.
		bool IsGrabbed(Quanta::RigidbodyHandle body) const { return grabbing && grabbedRigidbody == body; }

		// Whether a particle of this softbody is the one being pulled.
		bool IsGrabbed(Quanta::SoftbodyHandle body) const { return grabbing && grabbedSoftbody == body; }

		// Lets go. Removing the held body also ends the grab, on the next step.
		void EndGrab()
		{
			if (!grabbing)
				return;

			if (GrabStillHeld())
				physicsWorld.RemoveJoint(grabJoint);

			ForgetGrab();
		}

		// ---- Picking and drawing helpers ----

		// Raycasts to the scene with physics, triggers included: anything visible can be picked.
		// Returns true on a hit, with the collider it hit.
		bool RayCast(Ray r, Quanta::ColliderHandle& handle)
		{
			Quanta::RaycastResult hit;
			if (!physicsWorld.Raycast(ToEngineRay(r), Quanta::LayerMask::All(), true, hit))
				return false;

			handle = hit.GetCollider();
			return true;
		}

		// GPU meshes of the triangle mesh shapes drawn so far, by shape handle. Freed with the demo.
		mutable std::unordered_map<int, Mesh> colliderMeshes;

		mutable std::unordered_map<int, Mesh> softMeshes;   // Softbody triangle shapes, rewritten every frame
		mutable std::vector<Quanta::Math::Vector3> softPointNormals;   // Scratch: area-weighted normal per shape point

		// Each face as a fan of triangles with the face's normal, so it's drawn flat shaded.
		static void BuildHullMesh(const Quanta::ConvexHullShapeRef& hull, Mesh& mesh)
		{
			int triangleCount = 0;
			for (int f = 0; f < hull.GetFaceCount(); f++)
				triangleCount += hull.GetFaceVertexCount(f) - 2;

			mesh.triangleCount = triangleCount;
			mesh.vertexCount = 3 * triangleCount;
			mesh.vertices = (float*)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
			mesh.normals = (float*)MemAlloc(mesh.vertexCount * 3 * sizeof(float));

			int face[256];
			int written = 0;
			for (int f = 0; f < hull.GetFaceCount(); f++)
			{
				const Quanta::Math::Vector3 normal = hull.GetFaceNormal(f);
				const int count = hull.GetFaceVertices(f, face, 256);

				// Fan from the first corner.
				for (int i = 1; i + 1 < count; i++)
				{
					const Quanta::Math::Vector3 corners[3] = { hull.GetVertex(face[0]), hull.GetVertex(face[i]), hull.GetVertex(face[i + 1]) };
					for (int k = 0; k < 3; k++)
					{
						float* v = mesh.vertices + 9 * written + 3 * k;
						float* n = mesh.normals + 9 * written + 3 * k;
						v[0] = corners[k].x; v[1] = corners[k].y; v[2] = corners[k].z;
						n[0] = normal.x;     n[1] = normal.y;     n[2] = normal.z;
					}
					written++;
				}
			}
		}

		// A shape as a raylib mesh: unindexed (no 16-bit index limit) and flat shaded.
		const Mesh& GetColliderMesh(Quanta::ShapeHandle shapeHandle)
		{
			const auto found = colliderMeshes.find(shapeHandle.GetRawValue());
			if (found != colliderMeshes.end())
				return found->second;

			Mesh mesh = {};

			if (shapeHandle.GetShapeType() == Quanta::ShapeType::ConvexHull)
			{
				BuildHullMesh(physicsWorld.GetConvexHullShapeRef(shapeHandle), mesh);
				UploadMesh(&mesh, false);
				return colliderMeshes.emplace(shapeHandle.GetRawValue(), mesh).first->second;
			}

			if (shapeHandle.GetShapeType() == Quanta::ShapeType::TriangleMesh)
			{
				Quanta::TriangleMeshShapeRef shape = physicsWorld.GetTriangleMeshShapeRef(shapeHandle);

				int triangleCount = shape.GetTriangleCount();

				mesh.triangleCount = triangleCount;
				mesh.vertexCount = 3 * triangleCount;

				// raylib frees these with its own allocator when the mesh is unloaded.
				mesh.vertices = (float*)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
				mesh.normals = (float*)MemAlloc(mesh.vertexCount * 3 * sizeof(float));

				int written = 0;
				for (int t = 0; t < triangleCount; t++)
				{
					Quanta::Math::Vector3 corners[3];
					shape.GetTriangle(t, corners[0], corners[1], corners[2]);
					const Quanta::Math::Vector3 normal = shape.GetTriangleNormal(t);

					for (int k = 0; k < 3; k++)
					{
						float* v = mesh.vertices + 9 * written + 3 * k;
						float* n = mesh.normals + 9 * written + 3 * k;

						v[0] = corners[k].x; v[1] = corners[k].y; v[2] = corners[k].z;
						n[0] = normal.x;     n[1] = normal.y;     n[2] = normal.z;
					}
					written++;
				}
			}

			if (shapeHandle.GetShapeType() == Quanta::ShapeType::HeightField)
			{
				Quanta::HeightFieldShapeRef shape = physicsWorld.GetHeightFieldShapeRef(shapeHandle);

				int triangleCount = 0;
				for (int t = 0; t < shape.GetTriangleCount(); t++)
					triangleCount += shape.HasTriangle(t) ? 1 : 0;

				mesh.triangleCount = triangleCount;
				mesh.vertexCount = 3 * triangleCount;

				// raylib frees these with its own allocator when the mesh is unloaded.
				mesh.vertices = (float*)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
				mesh.normals = (float*)MemAlloc(mesh.vertexCount * 3 * sizeof(float));

				// Every triangle but the holes: 'triangleCount' counts only those written.
				int written = 0;
				for (int t = 0; t < shape.GetTriangleCount(); t++)
				{
					if (!shape.HasTriangle(t))
						continue;

					Quanta::Math::Vector3 corners[3];
					shape.GetTriangle(t, corners[0], corners[1], corners[2]);
					const Quanta::Math::Vector3 normal = shape.GetTriangleNormal(t);

					for (int k = 0; k < 3; k++)
					{
						float* v = mesh.vertices + 9 * written + 3 * k;
						float* n = mesh.normals + 9 * written + 3 * k;

						v[0] = corners[k].x; v[1] = corners[k].y; v[2] = corners[k].z;
						n[0] = normal.x;     n[1] = normal.y;     n[2] = normal.z;
					}
					written++;
				}
			}

			UploadMesh(&mesh, false);
			return colliderMeshes.emplace(shapeHandle.GetRawValue(), mesh).first->second;
		}

		// A low poly capsule from a to b: the capsule's y axis turned onto the segment.
		static ShapeItem SegmentCapsule(const Quanta::Math::Vector3& a, const Quanta::Math::Vector3& b, float radius, Color color)
		{
			const Quanta::Math::Vector3 along = b - a;
			const float length = along.Length();
			const Vector3 direction = length > 1e-6f ? Vector3{ along.x / length, along.y / length, along.z / length } : Vector3{ 0.0f, 1.0f, 0.0f };

			const Quaternion turn = QuaternionFromVector3ToVector3({ 0.0f, 1.0f, 0.0f }, direction);
			const Quanta::Math::Vector3 middle = 0.5f * (a + b);

			ShapeItem item = { ShapeKind::Capsule, MatrixMultiply(QuaternionToMatrix(turn), MatrixTranslate(middle.x, middle.y, middle.z)), color };
			item.radius = radius;
			item.halfHeight = 0.5f * length;
			item.lowPoly = true;
			return item;
		}

		// A softbody triangles shape as a flat shaded mesh in world space, rewritten every frame. Built again only when
		// its triangle count changes. Drawn as the collision surface: each triangle moved out by the thickness along its normal.
		// Double-sided shapes get each triangle twice: the back one reversed, moved the other way, with a flipped normal.
		const Mesh& UpdateSoftTriangleMesh(const Quanta::ShapeHandle shapeHandle)
		{
			auto shape = physicsWorld.GetSoftbodyTrianglesShapeRef(shapeHandle);
			auto particlesPos = shape.GetParticlePositions();

			const int triangleCount = (int)shape.GetTriangleCount();
			const bool doubleSided = shape.IsDoubleSided();
			const int drawnCount = doubleSided ? 2 * triangleCount : triangleCount;
			const float thickness = shape.GetRadius();

			Mesh& mesh = softMeshes[shapeHandle.GetRawValue()];
			if (mesh.triangleCount != drawnCount)
			{
				if (mesh.vboId != nullptr)
					UnloadMesh(mesh);

				mesh = {};
				mesh.triangleCount = drawnCount;
				mesh.vertexCount = 3 * drawnCount;

				// raylib frees these with its own allocator when the mesh is unloaded.
				mesh.vertices = (float*)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
				mesh.normals = (float*)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
				UploadMesh(&mesh, true);   // Dynamic: rewritten every frame
			}

			// Writes one drawn triangle.
			auto writeTriangle = [&](int drawn, const Quanta::Math::Vector3* corners, const Quanta::Math::Vector3& normal)
				{
					for (int k = 0; k < 3; k++)
					{
						float* v = mesh.vertices + 9 * drawn + 3 * k;
						float* n = mesh.normals + 9 * drawn + 3 * k;

						v[0] = corners[k].x; v[1] = corners[k].y; v[2] = corners[k].z;
						n[0] = normal.x;     n[1] = normal.y;     n[2] = normal.z;
					}
				};

			// Each point's normal: the sum of its triangles' area-weighted normals. Moving every corner along its point's
			// normal keeps neighboring triangles joined, where moving each triangle along its own normal leaves gaps at folds.
			softPointNormals.assign(shape.GetParticleCount(), Quanta::Math::Vector3(0.0f, 0.0f, 0.0f));
			for (int t = 0; t < triangleCount; t++)
			{
				int v0, v1, v2;
				shape.GetTriangleParticles(t, v0, v1, v2);

				const Quanta::Math::Vector3& a = particlesPos[v0];
				const Quanta::Math::Vector3& b = particlesPos[v1];
				const Quanta::Math::Vector3& c = particlesPos[v2];

				const Quanta::Math::Vector3 cross = Quanta::Math::Vector3::Cross(b - a, c - a);
				softPointNormals[v0] += cross;
				softPointNormals[v1] += cross;
				softPointNormals[v2] += cross;
			}

			for (Quanta::Math::Vector3& n : softPointNormals)
			{
				const float length = n.Length();
				n = length > 1e-12f ? n / length : Quanta::Math::Vector3(0.0f, 1.0f, 0.0f);
			}

			for (int t = 0; t < triangleCount; t++)
			{
				int v0, v1, v2;
				shape.GetTriangleParticles(t, v0, v1, v2);

				const Quanta::Math::Vector3 corners[3] =
				{
					particlesPos[v0], particlesPos[v1], particlesPos[v2]
				};

				Quanta::Math::Vector3 normal = Quanta::Math::Vector3::Cross(corners[1] - corners[0], corners[2] - corners[0]);
				const float length = normal.Length();
				normal = length > 1e-12f ? normal / length : Quanta::Math::Vector3(0.0f, 1.0f, 0.0f);

				// Each corner moved out by the thickness along its point's normal.
				const Quanta::Math::Vector3 offset[3] =
				{
					thickness * softPointNormals[v0], thickness * softPointNormals[v1], thickness * softPointNormals[v2]
				};

				const Quanta::Math::Vector3 front[3] = { corners[0] + offset[0], corners[1] + offset[1], corners[2] + offset[2] };
				writeTriangle(t, front, normal);

				// The back: the same corners wound the other way, moved and facing the other way.
				if (doubleSided)
				{
					const Quanta::Math::Vector3 back[3] = { corners[0] - offset[0], corners[2] - offset[2], corners[1] - offset[1] };
					writeTriangle(triangleCount + t, back, -normal);
				}
			}

			const int bytes = mesh.vertexCount * 3 * (int)sizeof(float);
			UpdateMeshBuffer(mesh, 0, mesh.vertices, bytes, 0);   // Positions
			UpdateMeshBuffer(mesh, 2, mesh.normals, bytes, 0);    // Normals
			return mesh;
		}

		// Frees the drawn copy of a removed shape: its handle may be reused by the next shape added.
		void ReleaseColliderMesh(Quanta::ShapeHandle shapeHandle)
		{
			const auto found = colliderMeshes.find(shapeHandle.GetRawValue());
			if (found != colliderMeshes.end())
			{
				UnloadMesh(found->second);
				colliderMeshes.erase(found);
			}

			const auto soft = softMeshes.find(shapeHandle.GetRawValue());
			if (soft != softMeshes.end())
			{
				UnloadMesh(soft->second);
				softMeshes.erase(soft);
			}
		}

		// The same point as a raylib vector, for raylib's drawing functions.
		static ::Vector3 ToRaylib(const Quanta::Math::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}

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

		void SubmitColliderShape(RenderList& list, Quanta::ColliderHandle colliderHandle, Color color)
		{
			auto colliderRef = physicsWorld.GetColliderRef(colliderHandle);
			const Quanta::Math::Pose& pose = colliderRef.GetWorldPose();
			auto shapeHandle = colliderRef.GetShape();

			switch (shapeHandle.GetShapeType())
			{
			case Quanta::ShapeType::Sphere:
			{
				const Quanta::SphereShapeRef shape = physicsWorld.GetSphereShapeRef(shapeHandle);

				list.shapes.push_back({ ShapeKind::Sphere, PoseToMatrix(pose, { shape.GetRadius(), shape.GetRadius(), shape.GetRadius() }), color});
				break;
			}
			case Quanta::ShapeType::Capsule:
			{
				const Quanta::CapsuleShapeRef shape = physicsWorld.GetCapsuleShapeRef(shapeHandle);

				// The pose only: the renderer builds the capsule from its radius and length.
				ShapeItem item = { ShapeKind::Capsule, PoseToMatrix(pose, Quanta::Math::Vector3(1.0f, 1.0f, 1.0f)), color };
				item.radius = shape.GetRadius();
				item.halfHeight = shape.GetHeight() * .5f;
				list.shapes.push_back(item);
				break;
			}
			case Quanta::ShapeType::Box:
			{
				const Quanta::BoxShapeRef shape = physicsWorld.GetBoxShapeRef(shapeHandle);

				list.shapes.push_back({ ShapeKind::Box, PoseToMatrix(pose, shape.GetExtents()), color });
				break;
			}
			case Quanta::ShapeType::ConvexHull:
			case Quanta::ShapeType::TriangleMesh:
			case Quanta::ShapeType::HeightField:
			{
				// Built and uploaded the first time it's drawn, then reused.
				const Mesh& mesh = GetColliderMesh(shapeHandle);
				list.meshes.push_back({ &mesh, PoseToMatrix(pose, Quanta::Math::Vector3(1.0f, 1.0f, 1.0f)), color });
				// A demo that removes one of these shapes calls ReleaseColliderMesh, or a new shape reusing the handle draws the old mesh.
				break;
			}
			case Quanta::ShapeType::SoftbodyParticles:
			{
				const Quanta::SoftbodyParticlesShapeRef shape = physicsWorld.GetSoftbodyParticlesShapeRef(shapeHandle);
				auto particlesPos = shape.GetParticlePositions();
				const float r = shape.GetRadius();

				for (int p = 0; p < shape.GetParticleCount(); p++)
				{
					ShapeItem item = { ShapeKind::Sphere, PoseToMatrix(Quanta::Math::Pose(particlesPos[p], Quanta::Math::Quaternion::Identity()),{ r, r, r }), color };
					item.lowPoly = true;
					list.shapes.push_back(item);
				}
				break;
			}
			case Quanta::ShapeType::SoftbodySegments:
			{
				const Quanta::SoftbodySegmentsShapeRef shape = physicsWorld.GetSoftbodySegmentsShapeRef(shapeHandle);
				auto particlesPos = shape.GetParticlePositions();

				for (int s = 0; s < shape.GetSegmentCount(); s++)
				{
					int v0, v1;
					shape.GetSegmentParticles(s, v0, v1);
					const Quanta::Math::Vector3 b = particlesPos[v1];
					const Quanta::Math::Vector3 a = particlesPos[v0];
					list.shapes.push_back(SegmentCapsule(a, b, shape.GetRadius(), color));
				}
				break;
			}
			case Quanta::ShapeType::SoftbodyTriangles:
			{
				const Mesh& mesh = UpdateSoftTriangleMesh(shapeHandle);
				list.meshes.push_back({ &mesh, MatrixIdentity(), color });   // Already in world space
				break;
			}
			}
		}

		void SubmitRigidbodyColliderShapes(RenderList& list, Quanta::RigidbodyHandle rbHandle, Color color)
		{
			const auto colliders = physicsWorld.GetRigidbodyRef(rbHandle).GetAttachedColliders();
			for (auto collider : colliders)
			{
				SubmitColliderShape(list, collider, color);
			}
		}

		void SubmitSoftbodyColliderShapes(RenderList& list, Quanta::SoftbodyHandle sbHandle, Color color)
		{
			const auto colliders = physicsWorld.GetSoftbodyRef(sbHandle).GetAttachedColliders();
			for (auto collider : colliders)
			{
				SubmitColliderShape(list, collider, color);
			}
		}

		void SubmitLabel(RenderList& list, Quanta::Math::Vector3 position, std::string text, Color color) const
		{
			list.labels.push_back(LabelItem{ ToRaylib(position), text, color });
		}

	private:
		static constexpr float kGrabWheelFactor = 1.05f;   // Distance change per wheel notch
		static constexpr float kMinGrabDistance = 0.2f;   // m from the camera

		float stepMilliseconds = 0.0f;
		float lastStepMilliseconds = 0.0f;

		// ---- Throwing: B throws a ball from the camera toward the mouse ----

		static constexpr int kMaxThrownBalls = 100;   // The oldest goes when another is thrown
		static constexpr float kThrowStartDistance = 2.0f;   // m from the camera to the ball's surface
		static constexpr Color kThrownBallColor = { 230, 70, 70, 255 };

		// A thrown ball and its own shape, removed with it.
		struct ThrownBall
		{
			Quanta::RigidbodyHandle body;
			Quanta::ShapeHandle shape;
		};

		std::vector<ThrownBall> thrownBalls;   // Oldest first
		float throwRadius = 0.3f;
		float throwMass = 10.0f;
		float throwSpeed = 30.0f;

		void ThrowBall()
		{
			using namespace Quanta;

			if ((int)thrownBalls.size() >= kMaxThrownBalls)
			{
				RemoveThrownBall(thrownBalls.front());
				thrownBalls.erase(thrownBalls.begin());
			}

			// Starts a little ahead of the camera, so it's seen leaving rather than filling the view.
			const Ray ray = GetScreenToWorldRay(GetMousePosition(), Application::context.camera.Get());
			const Math::Vector3 direction = Math::Vector3(ray.direction.x, ray.direction.y, ray.direction.z).Normalized();
			const Math::Vector3 start = Math::Vector3(ray.position.x, ray.position.y, ray.position.z) + (throwRadius + kThrowStartDistance) * direction;

			RigidbodyDescription desc = {};
			desc.SetMass(throwMass);

			ThrownBall ball;
			ball.body = physicsWorld.AddRigidbody(desc, Math::Pose(start, Math::Quaternion::Identity()));
			ball.shape = physicsWorld.AddSphereShape(SphereDescription(throwRadius));
			physicsWorld.AddCollider(ColliderDescription(ball.body, ball.shape, Math::Pose::Identity()));
			physicsWorld.GetRigidbodyRef(ball.body).SetLinearVelocity(throwSpeed * direction);

			thrownBalls.push_back(ball);
		}

		// Removing the body removes its collider; the shape is the ball's own, so it goes too.
		void RemoveThrownBall(const ThrownBall& ball)
		{
			if (physicsWorld.RigidbodyExists(ball.body))
				physicsWorld.RemoveRigidbody(ball.body);

			physicsWorld.RemoveShape(ball.shape);
		}

		void ClearThrownBalls()
		{
			for (const ThrownBall& ball : thrownBalls)
				RemoveThrownBall(ball);

			thrownBalls.clear();
		}

		float grabCompliance = 0.005f;              // 0: rigid; higher: a softer, springy pull
		bool grabbing = false;
		Quanta::JointHandle grabJoint = -1;
		float grabDistance = 0.0f;                 // From the camera, kept while grabbing
		Quanta::Math::Vector3 grabTarget = {};     // The joint's world end, under the mouse

		Quanta::RigidbodyHandle grabbedRigidbody = -1;
		Quanta::Math::Vector3 grabAnchor = {};     // Relative to the rigidbody's origin
		Quanta::SoftbodyHandle grabbedSoftbody = -1;
		int grabbedParticle = -1;

		static Quanta::Math::Ray ToEngineRay(const Ray& r)
		{
			// Unlimited length, direction normalized by the constructor.
			return Quanta::Math::Ray(
				Quanta::Math::Vector3(r.position.x, r.position.y, r.position.z),
				Quanta::Math::Vector3(r.direction.x, r.direction.y, r.direction.z));
		}

		// Joins the dynamic rigidbody or the free particle under the mouse to a world point there. False on nothing to grab.
		bool BeginGrab(Vector2 screen)
		{
			using namespace Quanta;

			const Ray mouseRay = GetScreenToWorldRay(screen, Application::context.camera.Get());

			RaycastResult hit;
			if (!physicsWorld.Raycast(ToEngineRay(mouseRay), LayerMask::All(), false, hit))
				return false;

			const Math::Vector3 point = hit.worldPosition;

			if (hit.GetColliderOwnerType() == OwnerType::Rigidbody)
			{
				// Kinematic bodies don't respond to joints.
				const RigidbodyHandle body = hit.GetRigidbody();
				const RigidbodyRef bodyRef = physicsWorld.GetRigidbodyRef(body);
				if (bodyRef.IsKinematic())
					return false;

				grabAnchor = bodyRef.GetPose().WorldToLocal(point);

				DistanceJointDescription desc(body, grabAnchor, point, 0.0f);
				desc.compliance = grabCompliance;
				grabJoint = physicsWorld.AddDistanceJoint(desc);
				grabbedRigidbody = body;
			}
			else if (hit.GetColliderOwnerType() == OwnerType::Softbody)
			{
				const SoftbodyHandle body = hit.GetSoftbody();
				const int particle = NearestFreeParticle(body, point);
				if (particle < 0)
					return false;

				DistanceJointDescription desc(body, particle, point, 0.0f);
				desc.compliance = grabCompliance;
				grabJoint = physicsWorld.AddDistanceJoint(desc);
				grabbedSoftbody = body;
				grabbedParticle = particle;
			}
			else
			{
				return false;   // a static collider
			}

			grabDistance = hit.distance;
			grabTarget = point;
			grabbing = true;
			return true;
		}

		// The particle nearest to 'point' that isn't pinned (inverse mass 0), or -1.
		int NearestFreeParticle(Quanta::SoftbodyHandle body, const Quanta::Math::Vector3& point)
		{
			const Quanta::SoftbodyRef bodyRef = physicsWorld.GetSoftbodyRef(body);
			const Quanta::Collections::StridedSpan particlesPos = bodyRef.GetParticlePositions();

			int nearest = -1;
			float nearestDistanceSqr = std::numeric_limits<float>::max();
			for (int i = 0; i < bodyRef.GetParticleCount(); i++)
			{
				if (bodyRef.GetParticleRef(i).IsPinned())
					continue;

				const float distanceSqr = (particlesPos[i] - point).LengthSqr();
				if (distanceSqr < nearestDistanceSqr)
				{
					nearestDistanceSqr = distanceSqr;
					nearest = i;
				}
			}

			return nearest;
		}

		// False once the demo removed the held body: removing a body removes its joints, our handle with them.
		bool GrabStillHeld()
		{
			Quanta::Collections::Span<Quanta::JointHandle> joints;

			if (grabbedRigidbody.IsValid())
			{
				if (!physicsWorld.RigidbodyExists(grabbedRigidbody))
					return false;
				Quanta::RigidbodyRef rbRef = physicsWorld.GetRigidbodyRef(grabbedRigidbody);
				joints = rbRef.GetAttachedJoints();
			}
			else
			{
				if (!physicsWorld.SoftbodyExists(grabbedSoftbody))
					return false;
				Quanta::SoftbodyRef sbRef = physicsWorld.GetSoftbodyRef(grabbedSoftbody);
				joints = sbRef.GetAttachedJoints();
			}

			return std::find(joints.begin(), joints.end(), grabJoint) != joints.end();
		}

		void ForgetGrab()
		{
			grabbing = false;
			grabJoint = -1;
			grabbedRigidbody = -1;
			grabbedSoftbody = -1;
			grabbedParticle = -1;
		}

		// Moves the joint's world end to the point under the mouse, at the distance it was grabbed at.
		void MoveGrabAnchor()
		{
			if (!GrabStillHeld())
			{
				ForgetGrab();
				return;
			}

			const Ray ray = GetScreenToWorldRay(GetMousePosition(), Application::context.camera.Get());
			grabTarget = Quanta::Math::Vector3(
				ray.position.x + grabDistance * ray.direction.x,
				ray.position.y + grabDistance * ray.direction.y,
				ray.position.z + grabDistance * ray.direction.z);

			// The constructor puts the world in end B.
			physicsWorld.GetDistanceJointRef(grabJoint).SetConnectedAnchor(grabTarget);
		}

		Quanta::Math::Vector3 GrabbedPoint()
		{
			if (grabbedRigidbody.IsValid())
				return physicsWorld.GetRigidbodyRef(grabbedRigidbody).GetPose().LocalToWorld(grabAnchor);

			return physicsWorld.GetSoftbodyRef(grabbedSoftbody).GetParticleRef(grabbedParticle).GetPosition();
		}

		void DrawGrab()
		{
			if (!grabbing || !GrabStillHeld())
				return;

			DrawLine3D(ToRaylib(GrabbedPoint()), ToRaylib(grabTarget), GREEN);
			DrawSphere(ToRaylib(grabTarget), 0.04f, GREEN);
		}
	};

}
