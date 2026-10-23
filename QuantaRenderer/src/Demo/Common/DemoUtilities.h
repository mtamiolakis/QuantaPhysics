#pragma once

#include <Quanta.h>

namespace QuantaRenderer::Demos::Utilities
{
	constexpr const float kFloorHeight = 0.2f;

	// Adds a box as floor 
	inline Quanta::ColliderHandle SpawnFloor(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Vector3 position, float width, float length, int layer, Quanta::SurfaceMaterialHandle material)
	{
		// Static floor: a collider without a body.
		const Quanta::ShapeHandle floorShape = physicsWorld->Add(Quanta::Box::FromSize(Quanta::Math::Vector3(width, kFloorHeight, length)));

		return physicsWorld->Add(Quanta::RigidColliderDescription(floorShape, Quanta::Math::Pose(Quanta::Math::Vector3(position.x, position.y - kFloorHeight, position.z), Quanta::Math::Quaternion::Identity()), material, layer, false));
	}

	// Adds a box as floor 
	inline Quanta::ColliderHandle SpawnFloor(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Vector3 position, float width, float length, int layer)
	{
		return SpawnFloor(physicsWorld, position, width, length, 0, 0);
	}

	// Adds a box as floor 
	inline Quanta::ColliderHandle SpawnFloor(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Vector3 position, float width, float length)
	{
		return SpawnFloor(physicsWorld, position, width, length, 0);
	}

	inline Quanta::RigidbodyHandle SpawnCube(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, Quanta::Math::Vector3 size, int layer, Quanta::SurfaceMaterialHandle material)
	{
		using namespace Quanta;

		const Box shape = Box::FromSize(size);
		const float mass = 1.0f;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(mass * shape.ComputeUnitInertiaTensor(), Math::Quaternion::Identity());

		const RigidbodyHandle body = physicsWorld->Add(desc, pose);
		physicsWorld->Add(RigidColliderDescription(body, physicsWorld->Add(shape), Math::Pose::Identity(), material, layer, false));
		return body;
	}

	inline Quanta::RigidbodyHandle SpawnCube(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, Quanta::Math::Vector3 size, int layer)
	{
		return SpawnCube(physicsWorld, pose, size, 0, 0);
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

		const Sphere shape = Sphere(radius);
		const float mass = 1.0f;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(mass * shape.ComputeUnitInertiaTensor(), Math::Quaternion::Identity());

		const RigidbodyHandle body = physicsWorld->Add(desc, pose);
		physicsWorld->Add(RigidColliderDescription(body, physicsWorld->Add(shape), Math::Pose::Identity(), material, layer, false));
		return body;
	}


	inline Quanta::RigidbodyHandle SpawnSphere(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, float radius, int layer)
	{
		return SpawnSphere(physicsWorld, pose, radius, 0, 0);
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

		const Capsule shape = Capsule(radius, height);
		const float mass = 1.0f;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(mass * shape.ComputeUnitInertiaTensor(), Math::Quaternion::Identity());

		const RigidbodyHandle body = physicsWorld->Add(desc, pose);
		physicsWorld->Add(RigidColliderDescription(body, physicsWorld->Add(shape), Math::Pose::Identity(), material, layer, false));
		return body;
	}

	inline Quanta::RigidbodyHandle SpawnCapsule(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, float radius, float height, int layer)
	{
		return SpawnCapsule(physicsWorld, pose, radius, height, 0, 0);
	}

	inline Quanta::RigidbodyHandle SpawnCapsule(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, float radius, float height)
	{
		return SpawnCapsule(physicsWorld, pose, radius, height, 0);
	}

	inline Quanta::RigidbodyHandle SpawnUnitCapsule(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose)
	{
		return SpawnCapsule(physicsWorld, pose, 0.5f, 2.0f);
	}

	// Imports a .msh file at a scale and converts it to a softbody description, centred on its bounds.
	inline bool ImportSoftbody(const char* path, float scale, float mass, Quanta::SoftbodyDescription& outDesc)
	{
		Quanta::Utilities::MshImportOptions importOptions = {};
		importOptions.scaleFactor = scale;

		Quanta::Utilities::TetrahedralMesh mesh = {};
		std::string error;
		if (!Quanta::Utilities::ImportTetrahedralMeshFromMshFile(path, importOptions, mesh, &error) || mesh.VertexCount() == 0)
		{
			printf("Couldn't import %s: %s\n", path, error.c_str());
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
			printf("Couldn't convert %s to a softbody\n", path);
			return false;
		}

		return true;
	}
}