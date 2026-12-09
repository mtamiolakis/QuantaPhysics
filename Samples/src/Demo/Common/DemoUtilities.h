#pragma once

#include <Quanta.h>

#include <cfloat>
#include <cmath>
#include <vector>

namespace QuantaRenderer::Demos::Utilities
{
	constexpr const float kFloorHeight = 0.5f;

	// Adds any convex shape description, for sample code that is generic over the shape type.
	inline Quanta::ShapeHandle AddShape(Quanta::PhysicsWorld* physicsWorld, const Quanta::BoxDescription& desc) { return physicsWorld->AddBoxShape(desc); }
	inline Quanta::ShapeHandle AddShape(Quanta::PhysicsWorld* physicsWorld, const Quanta::SphereDescription& desc) { return physicsWorld->AddSphereShape(desc); }
	inline Quanta::ShapeHandle AddShape(Quanta::PhysicsWorld* physicsWorld, const Quanta::CapsuleDescription& desc) { return physicsWorld->AddCapsuleShape(desc); }
	inline Quanta::ShapeHandle AddShape(Quanta::PhysicsWorld* physicsWorld, const Quanta::ConvexHullDescription& desc) { return physicsWorld->AddConvexHullShape(desc); }

	// Adds a box as floor 
	inline Quanta::ColliderHandle SpawnFloor(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Vector3 position, float width, float length, int layer, Quanta::SurfaceMaterialHandle material)
	{
		// Static floor: a collider without a body.
		const Quanta::ShapeHandle floorShape = physicsWorld->AddBoxShape(Quanta::BoxDescription(Quanta::Math::Vector3(width, kFloorHeight, length)));

		return physicsWorld->AddCollider(Quanta::ColliderDescription(floorShape, Quanta::Math::Pose(Quanta::Math::Vector3(position.x, position.y - kFloorHeight * 0.5f, position.z), Quanta::Math::Quaternion::Identity()), material, layer, false));
	}

	// Adds a box as floor 
	inline Quanta::ColliderHandle SpawnFloor(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Vector3 position, float width, float length, int layer)
	{
		return SpawnFloor(physicsWorld, position, width, length, layer, 0);
	}

	// Adds a box as floor 
	inline Quanta::ColliderHandle SpawnFloor(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Vector3 position, float width, float length)
	{
		return SpawnFloor(physicsWorld, position, width, length, 0);
	}

	inline Quanta::RigidbodyHandle SpawnCube(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, Quanta::Math::Vector3 size, int layer, Quanta::SurfaceMaterialHandle material)
	{
		using namespace Quanta;

		const BoxDescription shape = BoxDescription(size);
		const float mass = 1.0f;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);

		const RigidbodyHandle body = physicsWorld->AddRigidbody(desc, pose);
		physicsWorld->AddCollider(ColliderDescription(body, physicsWorld->AddBoxShape(shape), Math::Pose::Identity(), material, layer, false));
		return body;
	}

	inline Quanta::RigidbodyHandle SpawnCube(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, Quanta::Math::Vector3 size, int layer)
	{
		return SpawnCube(physicsWorld, pose, size, layer, 0);
	}

	inline Quanta::RigidbodyHandle SpawnCube(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, Quanta::Math::Vector3 size)
	{
		return SpawnCube(physicsWorld, pose, size, 0);
	}

	inline Quanta::RigidbodyHandle SpawnUnitCube(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose)
	{
		return SpawnCube(physicsWorld, pose, Quanta::Math::Vector3::One());
	}

	inline Quanta::RigidbodyHandle SpawnSphere(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, float radius, int layer, Quanta::SurfaceMaterialHandle material)
	{
		using namespace Quanta;

		const SphereDescription shape = SphereDescription(radius);
		const float mass = 1.0f;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);

		const RigidbodyHandle body = physicsWorld->AddRigidbody(desc, pose);
		physicsWorld->AddCollider(ColliderDescription(body, physicsWorld->AddSphereShape(shape), Math::Pose::Identity(), material, layer, false));
		return body;
	}


	inline Quanta::RigidbodyHandle SpawnSphere(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, float radius, int layer)
	{
		return SpawnSphere(physicsWorld, pose, radius, layer, 0);
	}

	inline Quanta::RigidbodyHandle SpawnSphere(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, float radius)
	{
		return SpawnSphere(physicsWorld, pose, radius, 0);
	}

	inline Quanta::RigidbodyHandle SpawnUnitSphere(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose)
	{
		return SpawnSphere(physicsWorld, pose, 1.0f);
	}

	inline Quanta::RigidbodyHandle SpawnCapsule(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, float radius, float height, int layer, Quanta::SurfaceMaterialHandle material)
	{
		using namespace Quanta;

		const CapsuleDescription shape = CapsuleDescription(radius, height);
		const float mass = 1.0f;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);

		const RigidbodyHandle body = physicsWorld->AddRigidbody(desc, pose);
		physicsWorld->AddCollider(ColliderDescription(body, physicsWorld->AddCapsuleShape(shape), Math::Pose::Identity(), material, layer, false));
		return body;
	}

	inline Quanta::RigidbodyHandle SpawnCapsule(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, float radius, float height, int layer)
	{
		return SpawnCapsule(physicsWorld, pose, radius, height, layer, 0);
	}

	inline Quanta::RigidbodyHandle SpawnCapsule(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, float radius, float height)
	{
		return SpawnCapsule(physicsWorld, pose, radius, height, 0);
	}

	inline Quanta::RigidbodyHandle SpawnUnitCapsule(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose)
	{
		return SpawnCapsule(physicsWorld, pose, 0.5f, 2.0f);
	}

	// A dynamic body with a convex hull collider built from all the meshes of a model file, scaled.
	// Returns an invalid handle if the hull couldn't be built.
	inline Quanta::RigidbodyHandle SpawnConvexHull(Quanta::PhysicsWorld* physicsWorld, const char* path, const Quanta::Math::Pose& pose,
		float scale = 1.0f, float mass = 1.0f, int layer = 0, Quanta::SurfaceMaterialHandle material = 0)
	{
		using namespace Quanta;

		Model model = LoadModel(path);

		std::vector<Math::Vector3> points;
		for (int m = 0; m < model.meshCount; m++)
		{
			const Mesh& mesh = model.meshes[m];
			for (int v = 0; v < mesh.vertexCount; v++)
				points.push_back(scale * Math::Vector3(mesh.vertices[3 * v], mesh.vertices[3 * v + 1], mesh.vertices[3 * v + 2]));
		}

		UnloadModel(model);

		// The hull is centered on its center of mass: 'center' puts it back where the model has it.
		ConvexHullBuilder builder;
		ConvexHullDescription desc;
		Math::Vector3 center;
		if (points.empty() || !Succeeded(builder.Build(points, desc, center)))
		{
			printf("Couldn't build a convex hull from %s\n", path);
			return {};
		}

		RigidbodyDescription rb = {};
		rb.SetMass(mass);

		const RigidbodyHandle body = physicsWorld->AddRigidbody(rb, pose);
		physicsWorld->AddCollider(ColliderDescription(body, physicsWorld->AddConvexHullShape(desc), Math::Pose(center, Math::Quaternion::Identity()), material, layer, false));
		return body;
	}

	// Spawns a triangle mesh from a given model file.
	inline Quanta::ColliderHandle SpawnTriangleMesh(Quanta::PhysicsWorld* physicsWorld, const char* path, float scale, Quanta::Math::Vector3 position,
		float activeEdgeAngle = 10.0f * Quanta::Math::kDegToRad, int layer = 0, Quanta::SurfaceMaterialHandle material = 0)
	{
		using namespace Quanta;

		Model model = LoadModel(path);

		TriangleMeshDescription desc;
		desc.activeEdgeAngle = activeEdgeAngle;

		for (int m = 0; m < model.meshCount; m++)
		{
			const Mesh& mesh = model.meshes[m];
			const uint32_t first = (uint32_t)desc.vertices.size();

			for (int v = 0; v < mesh.vertexCount; v++)
				desc.vertices.push_back(scale * Math::Vector3(mesh.vertices[3 * v], mesh.vertices[3 * v + 1], mesh.vertices[3 * v + 2]));

			for (int i = 0; i < 3 * mesh.triangleCount; i++)
				desc.indices.push_back(first + (mesh.indices != nullptr ? (uint32_t)mesh.indices[i] : (uint32_t)i));
		}

		UnloadModel(model);

		if (desc.vertices.empty())
		{
			printf("Couldn't load a triangle mesh from %s\n", path);
			return {};
		}

		desc.Weld();

		const ShapeHandle shape = physicsWorld->AddTriangleMeshShape(desc);
		return physicsWorld->AddCollider(ColliderDescription(shape, Math::Pose(position, Math::Quaternion::Identity()), material, layer, false));
	}

	// Spawns a heightfield from an image. 'holesPath' is an optional, additional mask image for specifying holes.
	inline Quanta::ColliderHandle SpawnHeightField(Quanta::PhysicsWorld* physicsWorld, const char* path, float cellSize, float height, Quanta::Math::Vector3 position,
		const char* holesPath = nullptr, float activeEdgeAngle = 10.0f * Quanta::Math::kDegToRad, int layer = 0, Quanta::SurfaceMaterialHandle material = 0)
	{
		using namespace Quanta;

		Image image = LoadImage(path);
		if (image.data == nullptr || image.width < 2 || image.height < 2)
		{
			printf("Couldn't load a height map from %s\n", path);
			UnloadImage(image);
			return {};
		}

		// RGBA8 whatever the file's format: a 16-bit map is cut to 8 bits here.
		::Color* pixels = LoadImageColors(image);

		HeightFieldDescription desc;
		desc.countX = (uint32_t)image.width;
		desc.countZ = (uint32_t)image.height;
		desc.scale = Math::Vector3(cellSize, height, cellSize);
		desc.activeEdgeAngle = activeEdgeAngle;
		desc.heights.resize((size_t)desc.countX * desc.countZ);

		for (size_t i = 0; i < desc.heights.size(); i++)
			desc.heights[i] = (float)pixels[i].r / 255.0f;

		UnloadImageColors(pixels);
		UnloadImage(image);

		if (holesPath != nullptr)
		{
			Image mask = LoadImage(holesPath);
			const uint32_t cellsX = desc.countX - 1;
			const uint32_t cellsZ = desc.countZ - 1;

			const bool perCell = (uint32_t)mask.width == cellsX && (uint32_t)mask.height == cellsZ;
			const bool perSample = (uint32_t)mask.width == desc.countX && (uint32_t)mask.height == desc.countZ;

			if (mask.data != nullptr && (perCell || perSample))
			{
				::Color* maskPixels = LoadImageColors(mask);
				desc.holes.resize((size_t)cellsX * cellsZ);

				for (uint32_t z = 0; z < cellsZ; z++)
					for (uint32_t x = 0; x < cellsX; x++)
						desc.holes[z * cellsX + x] = maskPixels[z * (uint32_t)mask.width + x].r < 128 ? 1 : 0;

				UnloadImageColors(maskPixels);
			}
			else
			{
				printf("Couldn't use the hole mask %s: it must be %ux%u or %ux%u\n", holesPath, cellsX, cellsZ, desc.countX, desc.countZ);
			}

			UnloadImage(mask);
		}

		const ShapeHandle shape = physicsWorld->AddHeightFieldShape(desc);
		return physicsWorld->AddCollider(ColliderDescription(shape, Math::Pose(position, Math::Quaternion::Identity()), material, layer, false));
	}

	// A dynamic body with one collider of 'shape', its inertia from the shape and mass.
	template <typename TShape>
	inline Quanta::RigidbodyHandle SpawnShapeBody(Quanta::PhysicsWorld* physicsWorld, const TShape& shape, const Quanta::Math::Pose& pose, float mass, int layer, Quanta::SurfaceMaterialHandle material)
	{
		using namespace Quanta;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);

		const RigidbodyHandle body = physicsWorld->AddRigidbody(desc, pose);
		physicsWorld->AddCollider(ColliderDescription(body, AddShape(physicsWorld, shape), Math::Pose::Identity(), material, layer, false));
		return body;
	}

	// Spawns a grid of dynamic bodies sharing one shape: countX x countZ per layer, countY layers. Centered on 'origin' in x and z,
	// rising from it in y. 'spacing' is the distance between neighbours' centers on each axis. 'center' is the collider's local position.
	inline std::vector<Quanta::RigidbodyHandle> SpawnGrid(Quanta::PhysicsWorld* physicsWorld, Quanta::ShapeHandle shape, const Quanta::Math::Vector3& center,
		const Quanta::Math::Vector3& origin, int countX, int countY, int countZ, const Quanta::Math::Vector3& spacing,
		float mass = 1.0f, int layer = 0, Quanta::SurfaceMaterialHandle material = 0)
	{
		using namespace Quanta;

		std::vector<RigidbodyHandle> bodies;
		bodies.reserve((size_t)countX * countY * countZ);

		// Offsets so the grid is centered in x and z.
		const float startX = origin.x - 0.5f * spacing.x * (float)(countX - 1);
		const float startZ = origin.z - 0.5f * spacing.z * (float)(countZ - 1);

		for (int y = 0; y < countY; y++)
		{
			for (int z = 0; z < countZ; z++)
			{
				for (int x = 0; x < countX; x++)
				{
					const Math::Vector3 position(startX + spacing.x * (float)x, origin.y + spacing.y * (float)y, startZ + spacing.z * (float)z);

					RigidbodyDescription desc = {};
					desc.SetMass(mass);

					const RigidbodyHandle body = physicsWorld->AddRigidbody(desc, Math::Pose(position, Math::Quaternion::Identity()));
					physicsWorld->AddCollider(ColliderDescription(body, shape, Math::Pose(center, Math::Quaternion::Identity()), material, layer, false));
					bodies.push_back(body);
				}
			}
		}

		return bodies;
	}

	// ------ Ragdoll ------

	// The bodies and joints of a ragdoll spawned by SpawnRagdoll. Left and right are the ragdoll's own.
	struct Ragdoll
	{
		enum Part
		{
			Pelvis, Abdomen, Chest, Head,
			UpperArmLeft, ForearmLeft,
			UpperArmRight, ForearmRight,
			ThighLeft, ShinLeft, FootLeft,
			ThighRight, ShinRight, FootRight,
			PartCount
		};

		enum Joint
		{
			Waist, Spine, Neck,
			ShoulderLeft, ElbowLeft,
			ShoulderRight, ElbowRight,
			HipLeft, KneeLeft, AnkleLeft,
			HipRight, KneeRight, AnkleRight,
			JointCount
		};

		Quanta::RigidbodyHandle parts[PartCount];
		Quanta::JointHandle joints[JointCount];   // ball joints, except the elbows, knees and ankles (hinges)
	};

	// Spawns a ragdoll standing at 'root': its feet on the root's origin, facing the root's +z, its left along +x.
	// Approximately 1.8 m tall at scale 1.
	inline Ragdoll SpawnRagdoll(Quanta::PhysicsWorld* physicsWorld, const Quanta::Math::Pose& root, float scale, float totalMass, int layer, Quanta::SurfaceMaterialHandle material)
	{
		using namespace Quanta;
		using Math::Vector3;
		using Math::Quaternion;

		Ragdoll ragdoll = {};

		// Fractions of the total mass (sum 1, both sides together for the limbs).
		constexpr float kPelvisMass = 0.14f, kAbdomenMass = 0.14f, kChestMass = 0.22f, kHeadMass = 0.08f;
		constexpr float kUpperArmMass = 0.028f, kForearmMass = 0.022f;   // the forearm includes the hand
		constexpr float kThighMass = 0.10f, kShinMass = 0.0465f, kFootMass = 0.0145f;

		const Quaternion upright = Quaternion::Identity();          // a capsule along y
		const Quaternion sideways = Quaternion::FromEulerDegrees(0.0f, 0.0f, 90.0f);   // a capsule along x; also a joint frame with x pointing up
		const Quaternion down = Quaternion::FromEulerDegrees(0.0f, 0.0f, -90.0f);      // a joint frame with x pointing down

		// Sizes and positions below are for scale 1, in the ragdoll's frame (feet at the origin).
		auto part = [&](Ragdoll::Part id, const auto& shape, const Vector3& center, const Quaternion& rotation, float massFraction)
			{
				const Math::Pose pose = root.LocalToWorld(Math::Pose(scale * center, rotation));
				ragdoll.parts[id] = SpawnShapeBody(physicsWorld, shape, pose, massFraction * totalMass, layer, material);
			};
		auto capsule = [&](float radius, float height) { return CapsuleDescription(scale * radius, scale * height); };   // height: the straight part
		auto frame = [&](const Vector3& point, const Quaternion& rotation) { return root.LocalToWorld(Math::Pose(scale * point, rotation)); };

		// Both bodies get the same world frame, so each joint starts satisfied at its neutral pose.
		auto anchorOf = [&](RigidbodyHandle body, const Math::Pose& worldFrame) { return physicsWorld->GetRigidbodyRef(body).GetPose().WorldToLocal(worldFrame); };

		// The frame's x axis is the twist axis: swing tilts it, twist turns about it.
		auto ball = [&](Ragdoll::Joint id, Ragdoll::Part a, Ragdoll::Part b, const Math::Pose& worldFrame, float swing, float twist)
			{
				BallJointDescription desc(ragdoll.parts[a], anchorOf(ragdoll.parts[a], worldFrame), ragdoll.parts[b], anchorOf(ragdoll.parts[b], worldFrame));
				desc.SetSwingLimit(swing);
				desc.SetTwistLimit(-twist, twist);
				desc.freeDamping = 2.0f;   // Settles swinging limbs and the head
				ragdoll.joints[id] = physicsWorld->AddBallJoint(desc);
			};

		// The frame's x axis is the hinge axis; the angle is b's turn relative to a, 0 as placed.
		auto hinge = [&](Ragdoll::Joint id, Ragdoll::Part a, Ragdoll::Part b, const Math::Pose& worldFrame, float minAngle, float maxAngle)
			{
				HingeJointDescription desc(ragdoll.parts[a], anchorOf(ragdoll.parts[a], worldFrame), ragdoll.parts[b], anchorOf(ragdoll.parts[b], worldFrame));
				desc.SetLimits(minAngle, maxAngle);
				desc.freeDamping = 2.0f;
				ragdoll.joints[id] = physicsWorld->AddHingeJoint(desc);
			};

		// ---- Torso and head ----
		part(Ragdoll::Pelvis, capsule(0.12f, 0.14f), Vector3(0.0f, 0.98f, 0.0f), sideways, kPelvisMass);
		part(Ragdoll::Abdomen, capsule(0.11f, 0.12f), Vector3(0.0f, 1.18f, 0.0f), sideways, kAbdomenMass);
		part(Ragdoll::Chest, capsule(0.13f, 0.17f), Vector3(0.0f, 1.40f, 0.0f), sideways, kChestMass);
		part(Ragdoll::Head, SphereDescription(scale * 0.11f), Vector3(0.0f, 1.67f, 0.0f), upright, kHeadMass);

		// The spine bends a little at each segment, the neck more. The twist axes run up the body.
		ball(Ragdoll::Waist, Ragdoll::Pelvis, Ragdoll::Abdomen, frame(Vector3(0.0f, 1.10f, 0.0f), sideways), 0.3f, 0.3f);
		ball(Ragdoll::Spine, Ragdoll::Abdomen, Ragdoll::Chest, frame(Vector3(0.0f, 1.29f, 0.0f), sideways), 0.3f, 0.3f);
		ball(Ragdoll::Neck, Ragdoll::Chest, Ragdoll::Head, frame(Vector3(0.0f, 1.55f, 0.0f), sideways), 0.6f, 0.7f);

		// ---- Limbs: left (+x) then right (-x) ----
		struct Side
		{
			float x;
			Ragdoll::Part upperArm, forearm, thigh, shin, foot;
			Ragdoll::Joint shoulder, elbow, hip, knee, ankle;
		};

		const Side sides[2] =
		{
			{  1.0f, Ragdoll::UpperArmLeft, Ragdoll::ForearmLeft, Ragdoll::ThighLeft, Ragdoll::ShinLeft, Ragdoll::FootLeft,
			   Ragdoll::ShoulderLeft, Ragdoll::ElbowLeft, Ragdoll::HipLeft, Ragdoll::KneeLeft, Ragdoll::AnkleLeft },
			{ -1.0f, Ragdoll::UpperArmRight, Ragdoll::ForearmRight, Ragdoll::ThighRight, Ragdoll::ShinRight, Ragdoll::FootRight,
			   Ragdoll::ShoulderRight, Ragdoll::ElbowRight, Ragdoll::HipRight, Ragdoll::KneeRight, Ragdoll::AnkleRight },
		};

		for (const Side& s : sides)
		{
			const float armX = s.x * 0.24f;
			const float legX = s.x * 0.10f;

			// Arm, hanging at the side: shoulder at the chest's corner, then the elbow; the forearm runs to the fingertips.
			part(s.upperArm, capsule(0.045f, 0.21f), Vector3(armX, 1.33f, 0.0f), upright, kUpperArmMass);
			part(s.forearm, capsule(0.04f, 0.25f), Vector3(armX, 1.015f, 0.0f), upright, kForearmMass);

			// A cone of about 45 degrees: wider lets a bent arm fold the forearm into the chest.
			ball(s.shoulder, Ragdoll::Chest, s.upperArm, frame(Vector3(armX, 1.48f, 0.0f), down), 0.8f, 0.4f);

			// The elbow's axis runs across the body (x): it bends the forearm forward (+z), a negative angle about +x.
			hinge(s.elbow, s.upperArm, s.forearm, frame(Vector3(armX, 1.18f, 0.0f), upright), -2.4f, 0.05f);

			// Leg: hip, knee, ankle, a box foot pointing forward.
			part(s.thigh, capsule(0.07f, 0.28f), Vector3(legX, 0.71f, 0.0f), upright, kThighMass);
			part(s.shin, capsule(0.055f, 0.31f), Vector3(legX, 0.29f, 0.0f), upright, kShinMass);
			part(s.foot, BoxDescription(scale * Vector3(0.10f, 0.07f, 0.24f)), Vector3(legX, 0.035f, 0.05f), upright, kFootMass);

			ball(s.hip, Ragdoll::Pelvis, s.thigh, frame(Vector3(legX, 0.92f, 0.0f), down), 1.0f, 0.3f);

			// The knee bends the other way to the elbow: the shin goes back (-z), a positive angle about +x.
			hinge(s.knee, s.thigh, s.shin, frame(Vector3(legX, 0.50f, 0.0f), upright), -0.05f, 2.4f);

			// The ankle tips the foot up and down about the same axis.
			hinge(s.ankle, s.shin, s.foot, frame(Vector3(legX, 0.08f, 0.0f), upright), -0.6f, 0.6f);
		}

		return ragdoll;
	}

	// ------ Softbodies ------

	// Imports a .msh file at a scale and builds a softbody description from it, as positioned in the file.
	// 'outBuild', if given, gets the builder's output (surface triangles in shapeIndices, and surfaceParticles), and 'outSize' the size of its bounds.
	inline bool ImportSoftbody(const char* path, float scale, const Quanta::VolumetricBuildOptions& buildOptions, Quanta::SoftbodyDescription& outDesc,
		Quanta::SoftbodyBuildOutput* outBuild = nullptr, Quanta::Math::Vector3* outSize = nullptr)
	{
		Quanta::Utilities::MshImportOptions importOptions = {};
		importOptions.scaleFactor = scale;

		Quanta::Utilities::TetrahedralMesh mesh = {};
		Quanta::Utilities::MshImportReport report;
		if (!Quanta::Utilities::ImportTetrahedralMeshFromMshFile(path, importOptions, mesh, &report))
		{
			printf("Couldn't import %s: %s\n", path, report.error.c_str());
			return false;
		}

		Quanta::SoftbodyBuildOutput build;
		outDesc = {};
		if (Quanta::VolumetricSoftbodyBuilder::Build(mesh, buildOptions, outDesc, &build) != Quanta::VolumetricBuildResult::Success)
		{
			printf("Couldn't convert %s to a softbody\n", path);
			return false;
		}

		if (outBuild != nullptr)
			*outBuild = std::move(build);

		if (outSize != nullptr)
		{
			Quanta::Math::Vector3 min(FLT_MAX, FLT_MAX, FLT_MAX);
			Quanta::Math::Vector3 max(-FLT_MAX, -FLT_MAX, -FLT_MAX);
			for (const Quanta::ParticleDescription& particle : outDesc.particles)
			{
				min.x = std::fmin(min.x, particle.position.x); max.x = std::fmax(max.x, particle.position.x);
				min.y = std::fmin(min.y, particle.position.y); max.y = std::fmax(max.y, particle.position.y);
				min.z = std::fmin(min.z, particle.position.z); max.z = std::fmax(max.z, particle.position.z);
			}

			*outSize = max - min;
		}

		return true;
	}

	inline bool ImportSoftbody(const char* path, float scale, float mass, Quanta::SoftbodyDescription& outDesc,
		Quanta::SoftbodyBuildOutput* outBuild = nullptr, Quanta::Math::Vector3* outSize = nullptr)
	{
		Quanta::VolumetricBuildOptions buildOptions;
		buildOptions.mass = mass;
		return ImportSoftbody(path, scale, buildOptions, outDesc, outBuild, outSize);
	}

	// The average edge length of the triangles (3 particle indices each), at the description's rest positions.
	inline float AverageEdgeLength(const Quanta::SoftbodyDescription& desc, const std::vector<uint32_t>& triangles)
	{
		if (triangles.empty())
			return 0.0f;

		float sum = 0.0f;
		for (size_t t = 0; t + 2 < triangles.size(); t += 3)
		{
			const Quanta::Math::Vector3& a = desc.particles[triangles[t]].position;
			const Quanta::Math::Vector3& b = desc.particles[triangles[t + 1]].position;
			const Quanta::Math::Vector3& c = desc.particles[triangles[t + 2]].position;
			sum += Quanta::Math::Vector3::Distance(a, b) + Quanta::Math::Vector3::Distance(b, c) + Quanta::Math::Vector3::Distance(c, a);
		}

		return sum / (float)triangles.size();
	}

	// Imports a .msh file and spawns it as a softbody at 'pose', with one collider of the given softbody shape type:
	// ShapeType::SoftbodyParticles (spheres on the particles) or ShapeType::SoftbodyTriangles (the surface).
	// A radius of 0 or less uses SoftContactRadius. Returns an invalid handle if the import fails.
	inline Quanta::SoftbodyHandle SpawnSoftbody(Quanta::PhysicsWorld* physicsWorld, const char* path, const Quanta::Math::Pose& pose,
		Quanta::ShapeType shapeType, float scale, float mass,
		float contactRadius, bool selfCollision = false)
	{
		using namespace Quanta;

		SoftbodyDescription desc;
		SoftbodyBuildOutput build;
		if (!ImportSoftbody(path, scale, mass, desc, &build))
			return {};

		const SoftbodyHandle body = physicsWorld->AddSoftbody(desc, pose);

		ShapeHandle shape;
		switch (shapeType)
		{
		case ShapeType::SoftbodyParticles:
			shape = physicsWorld->AddSoftbodyParticlesShape(SoftbodyParticlesShapeDescription(body, contactRadius, selfCollision));
			break;
		case ShapeType::SoftbodyTriangles:
			shape = physicsWorld->AddSoftbodyTrianglesShape(SoftbodyTrianglesShapeDescription(body, build.shapeIndices, contactRadius, selfCollision));
			break;
		default:
			printf("SpawnSoftbody: %s needs particles or triangles as its collision shape\n", path);
			physicsWorld->RemoveSoftbody(body);
			return {};
		}

		physicsWorld->AddCollider(ColliderDescription(body, shape));
		return body;
	}
}