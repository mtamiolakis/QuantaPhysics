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

			return false;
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

		// Before the base's selection, grabbing and keys. Return true to take the event.
		virtual bool OnDemoInput(const InputEvent& event) { return false; }

		// Overlays inside BeginMode3D, drawn before the grab line.
		virtual void DrawDemoDebug() {}

		// The top of the panel, above the mouse and camera help.
		virtual void DrawDescription() {}

		// The demo's own panels, below the simulation and grabbing controls.
		virtual void DrawDemoGUI() {}

		// ---- Step timing ----

		// The physics step alone (not PreStep or PostStep), smoothed over the last ~20 steps. Holds its value while paused.
		float StepMilliseconds() const { return stepMilliseconds; }

		// The last physics step alone, unsmoothed.
		float LastStepMilliseconds() const { return lastStepMilliseconds; }

		void ResetStepTiming()
		{
			stepMilliseconds = 0.0f;
			lastStepMilliseconds = 0.0f;
		}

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
				physicsWorld.Remove(grabJoint);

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

			handle = hit.collider;
			return true;
		}

		// GPU meshes of the triangle mesh shapes drawn so far, by shape handle. Freed with the demo.
		mutable std::unordered_map<int, Mesh> colliderMeshes;

		mutable std::unordered_map<int, Mesh> softMeshes;   // Softbody triangle shapes, rewritten every frame
		mutable std::vector<Quanta::Math::Vector3> softPointNormals;   // Scratch: area-weighted normal per shape point

		// Each face as a fan of triangles with the face's normal, so it's drawn flat shaded.
		static void BuildHullMesh(const Quanta::ConvexHull& hull, Mesh& mesh)
		{
			int triangleCount = 0;
			for (const uint16_t first : hull.faceEdges)
			{
				int count = 0;
				uint16_t e = first;
				do
				{
					count++;
					e = hull.edges[e].next;
				} while (e != first);

				triangleCount += count - 2;
			}

			mesh.triangleCount = triangleCount;
			mesh.vertexCount = 3 * triangleCount;

			// raylib frees these with its own allocator when the mesh is unloaded.
			mesh.vertices = (float*)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
			mesh.normals = (float*)MemAlloc(mesh.vertexCount * 3 * sizeof(float));

			int written = 0;
			for (int f = 0; f < hull.FaceCount(); f++)
			{
				const Quanta::Math::Vector3& normal = hull.planes[f].normal;
				const uint16_t first = hull.faceEdges[f];

				for (uint16_t e = hull.edges[first].next; hull.edges[e].next != first; e = hull.edges[e].next)
				{
					const Quanta::Math::Vector3 corners[3] = { hull.EdgeStart(first), hull.EdgeStart(e), hull.EdgeStart(hull.edges[e].next) };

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

		// A non-convex shape as a raylib mesh: unindexed (no 16-bit index limit) and flat shaded.
		const Mesh& GetColliderMesh(Quanta::ShapeHandle shapeHandle) const
		{
			const auto found = colliderMeshes.find(shapeHandle.GetRawValue());
			if (found != colliderMeshes.end())
				return found->second;

			Mesh mesh = {};

			if (shapeHandle.GetShapeType() == Quanta::ShapeType::ConvexHull)
			{
				BuildHullMesh(physicsWorld.shapes.Get<Quanta::ConvexHull>(shapeHandle), mesh);
				UploadMesh(&mesh, false);
				return colliderMeshes.emplace(shapeHandle.GetRawValue(), mesh).first->second;
			}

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

		// The current particles of the softbody a collider belongs to.
		const std::vector<Quanta::Particle>& SoftParticles(const Quanta::Collider& collider) const
		{
			return physicsWorld.softbodies.GetInternalSoftbody(collider.owner.GetOwnerHandle()).particles;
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
		const Mesh& UpdateSoftTriangleMesh(const Quanta::Collider& collider) const
		{
			const auto& shape = physicsWorld.shapes.Get<Quanta::SoftbodyTrianglesShape>(collider.shape);
			const std::vector<Quanta::Particle>& particles = SoftParticles(collider);
			const int triangleCount = (int)shape.TriangleCount();
			const bool doubleSided = shape.IsDoubleSided();
			const int drawnCount = doubleSided ? 2 * triangleCount : triangleCount;
			const float thickness = shape.GetRadius();

			Mesh& mesh = softMeshes[collider.shape.GetRawValue()];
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
			// normal keeps neighbouring triangles joined, where moving each triangle along its own normal leaves gaps at folds.
			softPointNormals.assign(shape.PointCount(), Quanta::Math::Vector3(0.0f, 0.0f, 0.0f));
			for (int t = 0; t < triangleCount; t++)
			{
				uint32_t v0, v1, v2;
				shape.TriangleCorners((uint32_t)t, v0, v1, v2);

				const Quanta::Math::Vector3& a = particles[shape.PointParticle(v0)].pos;
				const Quanta::Math::Vector3& b = particles[shape.PointParticle(v1)].pos;
				const Quanta::Math::Vector3& c = particles[shape.PointParticle(v2)].pos;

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
				uint32_t v0, v1, v2;
				shape.TriangleCorners((uint32_t)t, v0, v1, v2);

				const Quanta::Math::Vector3 corners[3] =
				{
					particles[shape.PointParticle(v0)].pos, particles[shape.PointParticle(v1)].pos, particles[shape.PointParticle(v2)].pos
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
			if (found == colliderMeshes.end())
				return;

			UnloadMesh(found->second);
			colliderMeshes.erase(found);

			const auto soft = softMeshes.find(shapeHandle.GetRawValue());
			if (soft != softMeshes.end())
			{
				UnloadMesh(soft->second);
				softMeshes.erase(soft);
			}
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
			case Quanta::ShapeType::ConvexHull:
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
			case Quanta::ShapeType::SoftbodyParticles:
			{
				const auto& shape = physicsWorld.shapes.Get<Quanta::SoftbodyParticlesShape>(collider.shape);
				const std::vector<Quanta::Particle>& particles = SoftParticles(collider);
				const float r = shape.GetRadius();

				for (uint32_t p = 0; p < shape.PointCount(); p++)
				{
					ShapeItem item = { ShapeKind::Sphere, PoseToMatrix(Quanta::Math::Pose(particles[shape.PointParticle(p)].pos, Quanta::Math::Quaternion::Identity()),{ r, r, r }), color };
					item.lowPoly = true;
					list.shapes.push_back(item);
				}
				break;
			}
			case Quanta::ShapeType::SoftbodySegments:
			{
				const auto& shape = physicsWorld.shapes.Get<Quanta::SoftbodySegmentsShape>(collider.shape);
				const std::vector<Quanta::Particle>& particles = SoftParticles(collider);

				for (uint32_t s = 0; s < shape.SegmentCount(); s++)
				{
					uint32_t v0, v1;
					shape.SegmentEnds(s, v0, v1);
					const Quanta::Math::Vector3 a = particles[shape.PointParticle(v0)].pos;
					const Quanta::Math::Vector3 b = particles[shape.PointParticle(v1)].pos;
					list.shapes.push_back(SegmentCapsule(a, b, shape.GetRadius(), color));
				}
				break;
			}
			case Quanta::ShapeType::SoftbodyTriangles:
			{
				const Mesh& mesh = UpdateSoftTriangleMesh(collider);
				list.meshes.push_back({ &mesh, MatrixIdentity(), color });   // Already in world space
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

		void SubmitSoftbodyColliderShapes(RenderList& list, Quanta::SoftbodyHandle sbHandle, Color color) const
		{
			const std::vector<Quanta::ColliderHandle>& colliders = physicsWorld.softbodies.GetAttachedColliders(sbHandle);
			for (int i = 0; i < colliders.size(); i++)
			{
				SubmitColliderShape(list, colliders[i], color);
			}
		}

		void SubmitLabel(RenderList& list, Quanta::Math::Vector3 position, std::string text, Color color) const
		{
			list.labels.push_back(LabelItem{ *reinterpret_cast<Vector3*>(&position), text, color });
		}

	private:
		static constexpr float kGrabWheelFactor = 1.05f;   // Distance change per wheel notch
		static constexpr float kMinGrabDistance = 0.2f;   // m from the camera

		float stepMilliseconds = 0.0f;
		float lastStepMilliseconds = 0.0f;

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
			// Unlimited length, direction normalised by the constructor.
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

			if (hit.owner.GetOwnerType() == OwnerType::Rigidbody)
			{
				// Kinematic bodies don't respond to joints.
				const RigidbodyHandle body = hit.owner.GetOwnerHandle();
				const RigidbodyRef bodyRef = physicsWorld.GetReference(body);
				if (bodyRef.IsKinematic())
					return false;

				grabAnchor = bodyRef.GetPose().WorldToLocal(point);

				DistanceJointDescription desc(body, grabAnchor, point, 0.0f);
				desc.compliance = grabCompliance;
				grabJoint = physicsWorld.Add(desc);
				grabbedRigidbody = body;
			}
			else if (hit.owner.GetOwnerType() == OwnerType::Softbody)
			{
				const SoftbodyHandle body = hit.owner.GetOwnerHandle();
				const int particle = NearestFreeParticle(body, point);
				if (particle < 0)
					return false;

				DistanceJointDescription desc(body, particle, point, 0.0f);
				desc.compliance = grabCompliance;
				grabJoint = physicsWorld.Add(desc);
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
			const Quanta::SoftbodyRef bodyRef = physicsWorld.GetReference(body);
			const Quanta::Particle* particles = bodyRef.GetInternalParticles();

			int nearest = -1;
			float nearestDistanceSqr = std::numeric_limits<float>::max();
			for (int i = 0; i < bodyRef.ParticleCount(); i++)
			{
				if (particles[i].invMass == 0.0f)
					continue;

				const float distanceSqr = (particles[i].pos - point).LengthSqr();
				if (distanceSqr < nearestDistanceSqr)
				{
					nearestDistanceSqr = distanceSqr;
					nearest = i;
				}
			}

			return nearest;
		}

		// False once the demo removed the held body: removing a body removes its joints, our handle with them.
		bool GrabStillHeld() const
		{
			const std::vector<Quanta::JointHandle>* joints = nullptr;

			if (grabbedRigidbody.IsValid())
			{
				if (!physicsWorld.rigidbodies.RigidbodyExists(grabbedRigidbody))
					return false;
				joints = &physicsWorld.rigidbodies.GetAttachedJoints(grabbedRigidbody);
			}
			else
			{
				if (!physicsWorld.softbodies.SoftbodyExists(grabbedSoftbody))
					return false;
				joints = &physicsWorld.softbodies.GetAttachedJoints(grabbedSoftbody);
			}

			return std::find(joints->begin(), joints->end(), grabJoint) != joints->end();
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
			physicsWorld.GetJointReference<Quanta::DistanceJointRef>(grabJoint).SetAnchorB(grabTarget);
		}

		Quanta::Math::Vector3 GrabbedPoint()
		{
			if (grabbedRigidbody.IsValid())
				return physicsWorld.GetReference(grabbedRigidbody).GetPose().LocalToWorld(grabAnchor);

			return physicsWorld.GetReference(grabbedSoftbody).GetInternalParticles()[grabbedParticle].pos;
		}

		void DrawGrab()
		{
			if (!grabbing || !GrabStillHeld())
				return;

			const Quanta::Math::Vector3 held = GrabbedPoint();
			DrawLine3D({ held.x, held.y, held.z }, { grabTarget.x, grabTarget.y, grabTarget.z }, GREEN);
			DrawSphere({ grabTarget.x, grabTarget.y, grabTarget.z }, 0.04f, GREEN);
		}
	};

}
