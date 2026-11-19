#include "Overlaps.h"

#include <Quanta/Softbodies/Softbody.h>
#include <Quanta/Shapes/SoftbodyParticlesShapeDescription.h>
#include <Quanta/Shapes/SoftbodyTrianglesShapeDescription.h>

#include <Demo/Common/DemoUtilities.h>

#include <imgui.h>
#include <raylib.h>

#include <algorithm>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>

namespace QuantaRenderer::Demos
{
	namespace
	{
		namespace qm = Quanta::Math;

		const qm::Vector3 kFloorPos(0.0f, -1.0f, 0.0f);
		const char* kFloorPath = "./resources/Terrain.glb";
		const float kFloorScale = 1.0f;

		// The ball floats in the middle, the static shapes stand in a ring around it.
		const qm::Vector3 kBallCenter(0.0f, 1.8f, 0.0f);
		const char* kBallPath = "./resources/Ball.msh";
		constexpr float kBallDiameter = 2.0f;
		constexpr float kBallMass = 1.0f;

		constexpr float kRingRadius = 4.0f;
		constexpr float kFloorSize = 16.0f;

		// The probe's path: a Lissajous curve that crosses the ring, the ball and the floor's surface.
		constexpr float kPathRadius = 4.8f;
		constexpr float kPathBaseHeight = 1.4f;
		constexpr float kPathBob = 1.2f;

		const char* kProbeNames[] = { "Sphere", "Box", "Capsule" };
		const char* kBallColliderNames[] = { "All particles", "Surface particles", "Surface triangles" };

		const Color kFloorColor = GRAY;
		const Color kSceneColor = RAYWHITE;
		const Color kTriggerColor = MAGENTA;
		const Color kHitColor = RED;

		::Vector3 ToRaylib(const qm::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}

		// Imports a .msh file at a scale and converts it to a softbody description, centred on its bounds.
		bool ImportSoftbody(const char* path, float scale, float mass, Quanta::SoftbodyDescription& outDesc, qm::Vector3& outSize)
		{
			Quanta::Utilities::MshImportOptions importOptions = {};
			importOptions.scaleFactor = scale;

			Quanta::Utilities::TetrahedralMesh mesh = {};
			std::string error;
			if (!Quanta::Utilities::ImportTetrahedralMeshFromMshFile(path, importOptions, mesh, &error) || mesh.VertexCount() == 0)
			{
				printf("[Overlaps] Couldn't import %s: %s\n", path, error.c_str());
				return false;
			}

			// The conversion wants one mass per submesh: the total is split evenly between them.
			const int subMeshCount = (int)mesh.SubMeshCount();
			const Quanta::Utilities::SoftbodyConversionOptions conversionOptions
			{
				std::vector<float>(subMeshCount, mass / (float)subMeshCount),
				Quanta::Utilities::SoftbodyConversionOptions::MassDistribution::Uniform,
				Quanta::Utilities::SoftbodyConversionOptions::SubMeshConnection::Weld
			};

			outDesc = {};
			if (!Quanta::Utilities::ConvertTetrahedralMeshToSoftbody(mesh, outDesc, conversionOptions) || outDesc.particles.empty())
			{
				printf("[Overlaps] Couldn't convert %s to a softbody\n", path);
				return false;
			}

			// Centred on its bounds. Moving it doesn't change the constraints' rest lengths and volumes.
			qm::Vector3 min(FLT_MAX, FLT_MAX, FLT_MAX);
			qm::Vector3 max(-FLT_MAX, -FLT_MAX, -FLT_MAX);
			for (const Quanta::ParticleDescription& particle : outDesc.particles)
			{
				min.x = std::fmin(min.x, particle.position.x); max.x = std::fmax(max.x, particle.position.x);
				min.y = std::fmin(min.y, particle.position.y); max.y = std::fmax(max.y, particle.position.y);
				min.z = std::fmin(min.z, particle.position.z); max.z = std::fmax(max.z, particle.position.z);
			}

			const qm::Vector3 center = 0.5f * (min + max);
			for (Quanta::ParticleDescription& particle : outDesc.particles)
				particle.position = particle.position - center;

			outSize = max - min;
			return true;
		}

		const char* ShapeName(Quanta::ShapeType type)
		{
			switch (type)
			{
			case Quanta::ShapeType::Sphere:  return "Sphere";
			case Quanta::ShapeType::Box:     return "Box";
			case Quanta::ShapeType::Capsule: return "Capsule";
			case Quanta::ShapeType::SoftbodyParticles: return "Softbody particles";
			case Quanta::ShapeType::SoftbodySegments: return "Softbody segments";
			case Quanta::ShapeType::SoftbodyTriangles: return "Softbody triangles";
			default:                         return "?";
			}
		}
	}

	Overlaps::Overlaps()
		: PhysicsDemo(Quanta::PhysicsWorldMemoryAllocationOptions::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { 9.0f, 7.0f, 11.0f };
		Application::context.cameraView.target = { 0.0f, 1.5f, 0.0f };

		// No gravity: the softbody ball floats in place. Everything else is static.
		physicsWorld.options.gravity = Math::Vector3::Zero();

		SpawnScene();

		ballLoaded = LoadBall();
		if (ballLoaded)
		{
			ball = physicsWorld.Add(ballDescription, Math::Pose(kBallCenter, Math::Quaternion::Identity()));

			// The surface, for the surface collider and the 'surface only' filter, and the particles' radius from its edges.
			const SoftbodyRef ref = physicsWorld.GetReference(ball);
			std::vector<uint32_t> surfaceTriangles;
			ref.ComputeSurfaceTriangles(surfaceTriangles);
			ref.ComputeTriangleParticles(surfaceTriangles, ballSurfaceParticles);   // In index order: sorted
			ballParticleRadius = 0.5f * ref.ComputeAverageEdgeLength(surfaceTriangles);

			SetBallCollider(ballColliderType);
		}

		simulate = true;
	}

	void Overlaps::SpawnScene()
	{
		using namespace Quanta;

		// Static colliders: no body, the pose is the world pose. Rotated, so the tests see every orientation.
		auto addStatic = [&](const auto& shape, const Math::Vector3& position, const Math::Vector3& euler, bool isTrigger)
		{
			const ShapeHandle handle = physicsWorld.Add(shape);
			const Math::Pose pose(position, Math::Quaternion::Euler(euler.x, euler.y, euler.z));
			sceneColliders.push_back({ physicsWorld.Add(ColliderDescription(handle, pose, 0, 0, isTrigger)), isTrigger, isTrigger? kTriggerColor : kSceneColor });
		};

		// A ring of eight shapes around the ball, alternating types.
		for (int i = 0; i < 8; i++)
		{
			const float angle = 2.0f * 3.14159265f * i / 8.0f;
			const Math::Vector3 position(kRingRadius * std::cos(angle), 1.2f + 0.4f * (i % 2), kRingRadius * std::sin(angle));
			const Math::Vector3 euler(15.0f * i, 40.0f * i, 25.0f * (i % 3));

			switch (i % 3)
			{
			case 0: addStatic(SphereDescription(0.6f), position, euler, false); break;
			case 1: addStatic(BoxDescription(Math::Vector3(1.2f, 0.8f, 1.0f)), position, euler, false); break;
			case 2: addStatic(CapsuleDescription(0.35f, 1.2f), position, euler, false); break;
			}
		}

		SpawnFloor();

		// A trigger, to check the 'hit triggers' option.
		addStatic(BoxDescription(Math::Vector3(1.0f, 1.0f, 1.0f)), Math::Vector3(0.0f, 0.6f, kRingRadius + 1.6f), Math::Vector3(0.0f, 45.0f, 0.0f), true);
	}

	void Overlaps::SpawnFloor()
	{
		using namespace Quanta;
		namespace qm = Quanta::Math;

		Model floorModel = LoadModel(kFloorPath);


		TriangleMeshDescription desc;

		for (int m = 0; m < floorModel.meshCount; m++)
		{
			Mesh& mesh = floorModel.meshes[m];

			const uint32_t first = (uint32_t)desc.vertices.size();

			for (int v = 0; v < mesh.vertexCount; v++)
			{
				desc.vertices.push_back(kFloorScale * qm::Vector3(mesh.vertices[3 * v], mesh.vertices[3 * v + 1], mesh.vertices[3 * v + 2]));
			}

			for (int i = 0; i < 3 * mesh.triangleCount; i++)
			{
				desc.indices.push_back(first + (mesh.indices != nullptr ? (uint32_t)mesh.indices[i] : (uint32_t)i));
			}

			desc.activeEdgeAngle = 10.0f * qm::kDegToRad;

			desc.Weld();
		}

		const ShapeHandle handle = physicsWorld.Add(desc);
		const Math::Pose pose(kFloorPos, qm::Quaternion::Identity());
		sceneColliders.push_back({ physicsWorld.Add(ColliderDescription(handle, pose, 0, 0, false)), false, kFloorColor });
	}

	bool Overlaps::LoadBall()
	{
		// Rest lengths and volumes are computed at conversion, so the mesh has to be scaled on import:
		// once at scale 1 to measure it, then again at the scale that gives the wanted diameter.
		qm::Vector3 size;
		if (!ImportSoftbody(kBallPath, 1.0f, kBallMass, ballDescription, size))
			return false;

		const float largest = std::fmax(size.x, std::fmax(size.y, size.z));
		if (largest <= 0.0f)
			return false;

		return ImportSoftbody(kBallPath, kBallDiameter / largest, kBallMass, ballDescription, size);
	}

	void Overlaps::SetBallCollider(BallCollider type)
	{
		using namespace Quanta;

		ballColliderType = type;

		if (!ballLoaded)
			return;

		// Replace the collider and its shape: a dynamic shape belongs to one collider.
		if (ballCollider.IsValid())
		{
			physicsWorld.Remove(ballCollider);
			physicsWorld.Remove(ballShape);
		}

		switch (type)
		{
		case BallCollider::AllParticles:
			ballShape = physicsWorld.Add(SoftbodyParticlesShapeDescription(ball, ballParticleRadius));
			break;
		case BallCollider::SurfaceParticles:
			ballShape = physicsWorld.Add(SoftbodyParticlesShapeDescription(ball, ballSurfaceParticles, ballParticleRadius));
			break;
		case BallCollider::SurfaceTriangles:
			ballShape = physicsWorld.Add(SoftbodyTrianglesShapeDescription(ball));   // The surface, with the automatic thickness
			break;
		}

		ballCollider = physicsWorld.Add(ColliderDescription(ball, ballShape));
	}

	float Overlaps::ColliderRadius() const
	{
		if (!ballLoaded)
			return 0.0f;

		// The radius the shape uses: the particles' radius, or the triangles' thickness.
		float radius = 0.0f;
		physicsWorld.shapes.VisitDynamic(ballShape, [&](const auto& shape) { radius = shape.GetRadius(); });
		return radius;
	}

	float Overlaps::QueryParticleRadius() const
	{
		return useColliderRadius ? ColliderRadius() : particleRadius;
	}

	void Overlaps::Update()
	{
		const float dt = Application::context.dt;

		if (followPath)
		{
			pathTime += pathSpeed * dt;
			probePosition = qm::Vector3(
				kPathRadius * std::sin(0.7f * pathTime),
				kPathBaseHeight + kPathBob * std::sin(1.3f * pathTime),
				kPathRadius * std::sin(0.4f * pathTime));
		}

		if (spinProbe)
			probeEuler.y = std::fmod(probeEuler.y + spinSpeed * dt, 360.0f);
	}

	qm::Pose Overlaps::ProbePose() const
	{
		return qm::Pose(probePosition, qm::Quaternion::Euler(probeEuler.x, probeEuler.y, probeEuler.z));
	}

	void Overlaps::RunQueries()
	{
		using namespace Quanta;

		hits.clear();
		overlappedParticles.clear();

		const Math::Pose pose = ProbePose();
		const LayerMask mask = LayerMask::All();

		const auto start = std::chrono::high_resolution_clock::now();

		// The ball's particles inside the probe, through its reference (what a grab would pin).
		// Independent of its collider: every particle of the body, with the radius given here.
		auto queryBall = [&](const auto& shape)
		{
			if (!ballLoaded || !queryParticles)
				return;

			const SoftbodyRef ref = physicsWorld.GetReference(ball);
			ref.QueryParticles(shape, pose, QueryParticleRadius(), overlappedParticles);

			// The query has no surface option: keep only the surface particles here.
			if (surfaceOnly)
			{
				overlappedParticles.erase(std::remove_if(overlappedParticles.begin(), overlappedParticles.end(),
					[&](uint32_t p) { return !std::binary_search(ballSurfaceParticles.begin(), ballSurfaceParticles.end(), p); }),
					overlappedParticles.end());
			}
		};

		// The world query: every collider the probe overlaps.
		switch (probeType)
		{
		case ProbeType::Sphere:
		{
			const Sphere shape{ SphereDescription(probeRadius) };   // Braces: with parentheses this declares a function
			physicsWorld.OverlapSphere(shape, pose, mask, hitTriggers, hits);
			queryBall(shape);
			break;
		}
		case ProbeType::Box:
		{
			const Box shape{ BoxDescription(2.0f * probeHalfExtents) };   // The description takes the full size
			physicsWorld.OverlapBox(shape, pose, mask, hitTriggers, hits);
			queryBall(shape);
			break;
		}
		case ProbeType::Capsule:
		{
			const Capsule shape{ CapsuleDescription(probeRadius, probeHeight) };
			physicsWorld.OverlapCapsule(shape, pose, mask, hitTriggers, hits);
			queryBall(shape);
			break;
		}
		}

		const auto end = std::chrono::high_resolution_clock::now();
		const float microseconds = std::chrono::duration<float, std::micro>(end - start).count();

		// Smoothed, so the number is readable.
		queryMicroseconds += 0.1f * (microseconds - queryMicroseconds);
	}

	bool Overlaps::IsHit(Quanta::ColliderHandle handle) const
	{
		return std::find(hits.begin(), hits.end(), handle) != hits.end();
	}

	void Overlaps::Submit(RenderList& list)
	{
		// Query here, so the colours match the bodies as they're drawn this frame.
		RunQueries();

		for (const SceneCollider& collider : sceneColliders)
		{
			SubmitColliderShape(list, collider.handle, IsHit(collider.handle) ? kHitColor : collider.defaultColor);
		}

		// The ball is drawn as a wireframe in DrawDebug.
	}

	void Overlaps::DrawProbe(Color color) const
	{
		const qm::Pose pose = ProbePose();

		switch (probeType)
		{
		case ProbeType::Sphere:
			DrawSphereWires(ToRaylib(pose.position), probeRadius, 10, 16, color);
			break;

		case ProbeType::Box:
		{
			// The 8 corners in the world, then the 12 edges between corners that differ in one axis.
			const qm::Vector3& h = probeHalfExtents;
			::Vector3 corners[8];
			for (int i = 0; i < 8; i++)
			{
				const qm::Vector3 local((i & 1) ? h.x : -h.x, (i & 2) ? h.y : -h.y, (i & 4) ? h.z : -h.z);
				corners[i] = ToRaylib(pose.LocalToWorld(local));
			}

			for (int i = 0; i < 8; i++)
				for (int bit = 1; bit < 8; bit <<= 1)
					if ((i & bit) == 0)
						DrawLine3D(corners[i], corners[i | bit], color);
			break;
		}

		case ProbeType::Capsule:
		{
			const float halfHeight = 0.5f * probeHeight;
			const qm::Vector3 a = pose.LocalToWorld(qm::Vector3(0.0f, -halfHeight, 0.0f));
			const qm::Vector3 b = pose.LocalToWorld(qm::Vector3(0.0f, halfHeight, 0.0f));
			DrawCapsuleWires(ToRaylib(a), ToRaylib(b), probeRadius, 16, 6, color);
			break;
		}
		}
	}

	void Overlaps::DrawBallWireframe(Color color) const
	{
		// GetReference isn't const in the engine, but this only reads.
		const Quanta::SoftbodyRef ref = const_cast<Quanta::PhysicsWorld&>(physicsWorld).GetReference(ball);

		const Quanta::Particle* particles = ref.GetInternalParticles();
		const Quanta::DistanceConstraint* edges = ref.GetInternalDistanceConstraints();
		const int edgeCount = ref.DistanceConstraintCount();

		for (int i = 0; i < edgeCount; i++)
			DrawLine3D(ToRaylib(particles[edges[i].a].pos), ToRaylib(particles[edges[i].b].pos), color);
	}

	void Overlaps::DrawDemoDebug()
	{
		if (ballLoaded)
		{
			// Red while the world query reports the ball.
			DrawBallWireframe(IsHit(ballCollider) ? Fade(kHitColor, 0.7f) : Fade(SKYBLUE, 0.6f));

			// The particles inside the probe. GetReference isn't const in the engine, but this only reads.
			const Quanta::Particle* particles = const_cast<Quanta::PhysicsWorld&>(physicsWorld).GetReference(ball).GetInternalParticles();
			for (uint32_t p : overlappedParticles)
				DrawSphere(ToRaylib(particles[p].pos), 0.04f, YELLOW);
		}

		DrawProbe(hits.empty() ? LIME : kHitColor);
	}

	void Overlaps::DrawDemoGUI()
	{
		ImGui::SeparatorText("Probe");

		int type = (int)probeType;
		for (int i = 0; i < IM_ARRAYSIZE(kProbeNames); i++)
		{
			if (i > 0)
				ImGui::SameLine();
			ImGui::RadioButton(kProbeNames[i], &type, i);
		}
		probeType = (ProbeType)type;

		if (probeType == ProbeType::Box)
		{
			ImGui::DragFloat3("Half extents", &probeHalfExtents.x, 0.01f, 0.05f, 3.0f, "%.2f");
		}
		else
		{
			ImGui::SliderFloat("Radius", &probeRadius, 0.05f, 2.0f, "%.2f m");
			if (probeType == ProbeType::Capsule)
				ImGui::SliderFloat("Height", &probeHeight, 0.0f, 4.0f, "%.2f m");
		}

		if (probeType != ProbeType::Sphere)
		{
			ImGui::DragFloat3("Rotation", &probeEuler.x, 1.0f, -360.0f, 360.0f, "%.0f deg");
			ImGui::Checkbox("Spin", &spinProbe);
			ImGui::SameLine();
			ImGui::SliderFloat("##spin", &spinSpeed, 0.0f, 180.0f, "%.0f deg/s");
		}

		ImGui::SeparatorText("Motion");

		ImGui::Checkbox("Follow path", &followPath);
		if (followPath)
			ImGui::SliderFloat("Path speed", &pathSpeed, 0.0f, 2.0f, "%.2f");
		else
			ImGui::DragFloat3("Position", &probePosition.x, 0.02f, -10.0f, 10.0f, "%.2f");

		ImGui::SeparatorText("World query");

		ImGui::Checkbox("Hit triggers", &hitTriggers);
		ImGui::SetItemTooltip("The purple box is a trigger.");

		ImGui::Text("Overlapping: %d collider%s", (int)hits.size(), hits.size() == 1 ? "" : "s");
		for (Quanta::ColliderHandle c : hits)
		{
			const Quanta::Collider& col = physicsWorld.colliders.colliders[c];
			if (col.owner.GetOwnerType() == Quanta::OwnerType::Softbody)
				ImGui::BulletText("%d  Softbody", (int)c);
			else
				ImGui::BulletText("%d  %s%s", (int)c, ShapeName(col.shape.GetShapeType()), col.GetIsTrigger() ? " (trigger)" : "");
		}

		ImGui::SeparatorText("Softbody");

		ImGui::BeginDisabled(!ballLoaded);

		int colliderType = (int)ballColliderType;
		if (ImGui::Combo("Collider", &colliderType, kBallColliderNames, IM_ARRAYSIZE(kBallColliderNames)))
			SetBallCollider((BallCollider)colliderType);
		ImGui::SetItemTooltip("What the ball's collider is made of: spheres on its particles, or its surface triangles. The world query tests these.");

		const bool trianglesCollider = ballColliderType == BallCollider::SurfaceTriangles;
		ImGui::Text("Collider %s: %.3f m", trianglesCollider ? "thickness" : "particle radius", ColliderRadius());

		ImGui::Checkbox("Query particles", &queryParticles);
		ImGui::SetItemTooltip("Which particles are inside the probe: what a grab would pin. Uses every particle of the body, not the collider.");
		if (queryParticles)
		{
			ImGui::Checkbox("Use collider radius", &useColliderRadius);
			if (!useColliderRadius)
			{
				ImGui::SliderFloat("Particle radius", &particleRadius, 0.0f, 0.3f, "%.3f m");
				ImGui::SetItemTooltip("0 tests the particle centres only.");
			}
			ImGui::Checkbox("Surface only", &surfaceOnly);
			ImGui::Text("Particles inside: %d", (int)overlappedParticles.size());

			// Querying the same particles with the same radius as the collider must agree with the world query.
			// Not for the triangles collider: the world query tests its triangles, which reach between the particles.
			const bool sameParticles = surfaceOnly == (ballColliderType == BallCollider::SurfaceParticles);
			if (trianglesCollider)
			{
				ImGui::TextDisabled("The triangles collider tests its surface, not particles: the world query can hit between them.");
			}
			else if (ballLoaded && useColliderRadius && sameParticles)
			{
				const bool worldHit = IsHit(ballCollider);
				const bool particlesHit = !overlappedParticles.empty();
				if (worldHit != particlesHit)
					ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.30f, 1.0f), "World query (%s) and particles (%s) differ: they should match.", worldHit ? "hit" : "no hit", particlesHit ? "hit" : "no hit");
				else
					ImGui::TextDisabled("Agrees with the world query.");
			}
			else
			{
				ImGui::TextDisabled("Use the collider radius, and 'Surface only' to match the collider, to compare with the world query.");
			}
		}

		ImGui::EndDisabled();

		if (!ballLoaded)
			ImGui::TextDisabled("Couldn't load %s.", kBallPath);

		ImGui::Spacing();
		ImGui::Text("Query time: %.1f us", queryMicroseconds);

		ImGui::Spacing();
		ImGui::TextDisabled("Red: overlapped by the probe. Yellow dots: particles inside it. Purple: Trigger Collider");
	}
}
