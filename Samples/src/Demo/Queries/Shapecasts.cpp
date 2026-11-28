#include "Shapecasts.h"

#include <Quanta/Softbodies/Softbody.h>

#include <Demo/Common/DemoUtilities.h>

#include <imgui.h>
#include <raylib.h>

#include <cfloat>
#include <cmath>
#include <cstdio>
#include <string>

namespace QuantaRenderer::Demos
{
	namespace
	{
		namespace qm = Quanta::Math;

		const float kShapecastSphereRadius = 0.2f;
		const float kShapecastCapsuleRadius = 0.2f;
		const float kShapecastCaspuleHeight = 0.5f;
		const qm::Vector3 kShapecastBoxSize = { .4f, .4f, .4f };

		// The body sits here, so the rays can come from below as well as above.
		const qm::Vector3 kBodyCenter(0.0f, 2.5f, 0.0f);

		// The box: 2 m wide, turning around a tilted axis so every face comes round.
		const qm::Vector3 kBoxSize(2.0f, 2.0f, 2.0f);
		const qm::Vector3 kBoxAngularVelocity(0.3f, 0.8f, 0.2f);   // radians per second

		// The ball: scaled to about the box's size.
		const char* kBallPath = "./resources/Ball.msh";
		constexpr float kBallDiameter = 2.0f;
		constexpr float kBallMass = 1.0f;
		constexpr float kBallThickness = 0.05f;   // the soft collider's thickness: the particles' radius

		// A ring of rays around the body, and a few from above and below.
		constexpr int kRingRays = 24;
		constexpr float kRingRadius = 6.0f;
		constexpr float kRingHeightSpread = 0.8f;   // ring rays alternate this far above and below the centre
		constexpr int kVerticalRays = 4;
		constexpr float kVerticalDistance = 4.0f;   // rays from above and below start this far from the centre
		constexpr float kVerticalSpread = 0.6f;     // and this far to the side of the axis

		// Long enough to pass the body, so a miss shows where the ray went.
		constexpr float kRayLength = 12.0f;

		constexpr float kFloorSize = 20.0f;
		constexpr float kPi = 3.14159265f;

		const char* kShapecastTypeNames[] = { "Sphere", "Capsule", "Box" };
		const char* kCollisionTypeNames[] = { "Particles", "Surface particles", "Surface triangles" };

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
				printf("[Raycasts] Couldn't import %s: %s\n", path, error.c_str());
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
				printf("[Raycasts] Couldn't convert %s to a softbody\n", path);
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
	}

	Shapecasts::Shapecasts()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { 8.0f, 6.0f, 10.0f };
		Application::context.cameraView.target = { 0.0f, 2.5f, 0.0f };

		// No gravity: the softbody ball floats in place. The box is kinematic and isn't affected anyway.
		physicsWorld.options.gravity = Math::Vector3::Zero();

		//floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize);

		ballLoaded = LoadBall();

		SetBodyType(BodyType::Rigid);

		// Start turning straight away.
		simulate = true;
	}

	bool Shapecasts::LoadBall()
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

	void Shapecasts::SetBodyType(BodyType type)
	{
		if (type == BodyType::Soft && !ballLoaded)
			return;   // no ball to show: stay as we are

		// Remove whichever body is there now. Removing a softbody also removes its collider.
		if (hasBox)
		{
			physicsWorld.Remove(box);
			hasBox = false;
		}

		if (hasBall)
		{
			physicsWorld.Remove(ball);
			hasBall = false;
		}

		bodyType = type;

		if (type == BodyType::Rigid)
			SpawnBox();
		else
		{
			ballCollisionType = 0;
			SpawnBall();
		}
	}

	void Shapecasts::SpawnBox()
	{
		using namespace Quanta;

		// Kinematic: contacts don't move it; it only turns at the velocity it's given.
		const BoxDescription shape = BoxDescription(kBoxSize);
		const float mass = 1.0f;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);
		desc.SetKinematic(true);

		box = physicsWorld.Add(desc, Math::Pose(kBodyCenter, Math::Quaternion::Identity()));
		physicsWorld.Add(ColliderDescription(box, physicsWorld.Add(shape), Math::Pose::Identity()));
		physicsWorld.GetReference(box).SetAngularVelocity(kBoxAngularVelocity);

		hasBox = true;
	}

	void Shapecasts::SpawnBall()
	{
		using namespace Quanta;

		ball = physicsWorld.Add(ballDescription, Math::Pose(kBodyCenter, Math::Quaternion::Identity()));

		ballShape = physicsWorld.Add(SoftbodyParticlesShapeDescription(ball, 0.02f));

		ballCollider = physicsWorld.Add(ColliderDescription(ball, ballShape));

		hasBall = true;
	}

	void Shapecasts::SetBallCollisionType(int type)
	{
		ballCollisionType = type;

		if (!hasBall)
			return;

		// A softbody has one collider: replace it with one of the new type.
		physicsWorld.Remove(ballCollider);
		physicsWorld.Remove(ballShape);

		const float particleRadius = 0.02f;
		const float triangleThickness = 0.01f;

		if (type == 0)
		{
			ballShape = physicsWorld.Add(Quanta::SoftbodyParticlesShapeDescription(ball, particleRadius));
		}
		else if (type == 1)
		{
			auto bodyRef = physicsWorld.GetReference(ball);

			std::vector<uint32_t> surfTri;
			bodyRef.ComputeSurfaceTriangles(surfTri);
			std::vector<uint32_t> surfPart;
			bodyRef.ComputeTriangleParticles(surfTri, surfPart);

			ballShape = physicsWorld.Add(Quanta::SoftbodyParticlesShapeDescription(ball, surfPart, particleRadius));
		}
		else if (type == 2)
		{
			ballShape = physicsWorld.Add(Quanta::SoftbodyTrianglesShapeDescription(ball, triangleThickness));
		}

		ballCollider = physicsWorld.Add(Quanta::ColliderDescription(ball, ballShape));
	}

	void Shapecasts::Update()
	{
		if (sweep)
			sweepAngle = std::fmod(sweepAngle + sweepSpeed * Application::context.dt, 2.0f * kPi);
	}

	void Shapecasts::DoShapecasts()
	{
		casts.clear();
		hitCount = 0;

		const qm::Vector3 target = kBodyCenter + qm::Vector3(0.0f, aimOffset, 0.0f);

		auto cast = [&](const qm::Vector3& origin, const qm::Vector3& toward)
			{
				CastShape entry;
				entry.ray = qm::Ray(origin, toward - origin, kRayLength);   // the constructor normalises the direction

				if (shapeCastType == 0)
					entry.hit = physicsWorld.Spherecast(Quanta::SphereDescription(kShapecastSphereRadius), entry.ray, Quanta::LayerMask::All(), false, entry.result);
				else if (shapeCastType == 1)
					entry.hit = physicsWorld.Capsulecast(Quanta::CapsuleDescription(kShapecastCapsuleRadius, kShapecastCaspuleHeight), qm::Quaternion::Identity(), entry.ray, Quanta::LayerMask::All(), false, entry.result);
				else
					entry.hit = physicsWorld.Boxcast(Quanta::BoxDescription(kShapecastBoxSize), qm::Quaternion::Identity(), entry.ray, Quanta::LayerMask::All(), false, entry.result);

				if (entry.hit)
					hitCount++;

				casts.push_back(entry);
			};

		// The ring: all around the body, alternating above and below its centre so the rays come in at angles.
		for (int i = 0; i < kRingRays; i++)
		{
			const float angle = sweepAngle + 2.0f * kPi * i / kRingRays;
			const float height = (i % 2 == 0 ? 1.0f : -1.0f) * kRingHeightSpread;

			const qm::Vector3 origin(kRingRadius * std::cos(angle), kBodyCenter.y + height, kRingRadius * std::sin(angle));
			cast(origin, target);
		}

		// From above and below, slightly off the axis, so they hit the top and bottom away from the middle.
		for (int i = 0; i < kVerticalRays; i++)
		{
			const float angle = sweepAngle + 2.0f * kPi * i / kVerticalRays;
			const qm::Vector3 side(kVerticalSpread * std::cos(angle), 0.0f, kVerticalSpread * std::sin(angle));

			cast(kBodyCenter + side + qm::Vector3(0.0f, kVerticalDistance, 0.0f), target + side);
			cast(kBodyCenter + side - qm::Vector3(0.0f, 0.5f * kVerticalDistance, 0.0f), target + side);   // below: stays above the floor
		}
	}

	void Shapecasts::Submit(RenderList& list)
	{
		//SubmitColliderShape(list, floor, GRAY);

		if (hasBox)
			SubmitRigidbodyColliderShapes(list, box, ORANGE);

		if (hasBall)
			SubmitSoftbodyColliderShapes(list, ball, ORANGE);

		// The renderer can't draw softbodies yet: the ball is drawn as a wireframe in DrawDebug.
	}

	void Shapecasts::DrawDemoDebug()
	{
		DoShapecasts();

		for (const CastShape& cast : casts)
		{
			const ::Vector3 origin = ToRaylib(cast.ray.origin);

			DrawSphere(origin, 0.05f, DARKGRAY);

			if (!cast.hit)
			{
				// A miss: the whole ray, faded.
				const qm::Vector3 end = cast.ray.origin + cast.ray.distance * cast.ray.direction;
				DrawLine3D(origin, ToRaylib(end), Fade(LIGHTGRAY, 0.5f));
				continue;
			}


			const qm::Vector3& shapeHit = cast.ray.origin + cast.result.distance * cast.ray.direction;

			const qm::Vector3& point = cast.result.worldPosition;
			const qm::Vector3 normalEnd = point + 0.4f * cast.result.worldNormal;

			DrawLine3D(origin, ToRaylib(shapeHit), LIME);                  // the ray, up to the hit position

			// The shape
			if (shapeCastType == 0)
			{
				DrawSphereWires(ToRaylib(shapeHit), kShapecastSphereRadius, 6, 10, RED);
			}
			else if (shapeCastType == 1)
			{
				const qm::Vector3 half(0.0f, 0.5f * kShapecastCaspuleHeight, 0.0f);
				DrawCapsuleWires(ToRaylib(shapeHit - half), ToRaylib(shapeHit + half), kShapecastCapsuleRadius, 6, 10, RED);
			}
			else
			{
				DrawCubeWires(ToRaylib(shapeHit), kShapecastBoxSize.x, kShapecastBoxSize.y, kShapecastBoxSize.z, RED);
			}

			DrawSphere(ToRaylib(point), 0.06f, RED);                    // the hit point
			DrawLine3D(ToRaylib(point), ToRaylib(normalEnd), YELLOW);   // the surface normal
		}
	}

	void Shapecasts::DrawDemoGUI()
	{
		ImGui::SeparatorText("Shapecast");

		ImGui::Combo("Shapecast type", &shapeCastType, kShapecastTypeNames, IM_ARRAYSIZE(kShapecastTypeNames));

		ImGui::SeparatorText("Body");

		int type = (int)bodyType;
		bool typeChanged = ImGui::RadioButton("Rigid box", &type, (int)BodyType::Rigid);
		ImGui::SameLine();

		ImGui::BeginDisabled(!ballLoaded);
		typeChanged |= ImGui::RadioButton("Soft ball", &type, (int)BodyType::Soft);
		ImGui::EndDisabled();

		if (!ballLoaded)
			ImGui::SetItemTooltip("Couldn't load %s.", kBallPath);

		if (typeChanged && type != (int)bodyType)
			SetBodyType((BodyType)type);

		if (bodyType == BodyType::Soft)
		{
			int collisionType = ballCollisionType;
			if (ImGui::Combo("Collision type", &collisionType, kCollisionTypeNames, IM_ARRAYSIZE(kCollisionTypeNames)))
				SetBallCollisionType(collisionType);
			ImGui::SetItemTooltip("Rays test what collisions use: particles as spheres, or the surface triangles.");
		}

		ImGui::SeparatorText("Rays");

		ImGui::Checkbox("Sweep around the body", &sweep);
		ImGui::SliderFloat("Sweep speed", &sweepSpeed, 0.0f, 2.0f, "%.2f rad/s");
		ImGui::SliderFloat("Aim offset", &aimOffset, -2.0f, 2.0f, "%.2f m");
		ImGui::SetItemTooltip("How far above or below the body's centre the rays aim. Beyond about 1 m most rays miss.");

		ImGui::Text("Hits: %d of %d rays", hitCount, (int)casts.size());

		ImGui::Spacing();
		ImGui::TextDisabled("Green: ray up to its hit. Red: hit point. Yellow: surface normal. Grey: a miss.");
	}
}
