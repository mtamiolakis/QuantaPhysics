#pragma once

#include <Quanta.h>

namespace QuantaRenderer::Demos::Utilities
{
	// Adds a box as floor 
	inline Quanta::ColliderHandle SpawnFloor(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Vector3 position, float width, float length)
	{
		static float kFloorHeight = .1f;

		// Static floor: a collider without a body.
		const Quanta::ShapeHandle floorShape = physicsWorld->Add(Quanta::Box::FromSize(Quanta::Math::Vector3(width, kFloorHeight, length)));
		
		return physicsWorld->Add(Quanta::RigidColliderDescription(floorShape, Quanta::Math::Pose(Quanta::Math::Vector3(position.x, position.y - kFloorHeight, position.z), Quanta::Math::Quaternion::Identity())));
	}

	inline Quanta::RigidbodyHandle SpawnCube(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, Quanta::Math::Vector3 size)
	{
		using namespace Quanta;

		const Box shape = Box::FromSize(size);
		const float mass = 1.0f;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(mass * shape.ComputeUnitInertiaTensor(), Math::Quaternion::Identity());

		const RigidbodyHandle body = physicsWorld->Add(desc, pose);
		physicsWorld->Add(RigidColliderDescription(body, physicsWorld->Add(shape), Math::Pose::Identity()));
		return body;
	}

	inline Quanta::RigidbodyHandle SpawnUnitCube(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose)
	{
		return SpawnCube(physicsWorld, pose, Quanta::Math::Vector3::One());
	}

	inline Quanta::RigidbodyHandle SpawnSphere(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, float radius)
	{
		using namespace Quanta;

		const Sphere shape = Sphere(radius);
		const float mass = 1.0f;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(mass * shape.ComputeUnitInertiaTensor(), Math::Quaternion::Identity());

		const RigidbodyHandle body = physicsWorld->Add(desc, pose);
		physicsWorld->Add(RigidColliderDescription(body, physicsWorld->Add(shape), Math::Pose::Identity()));
		return body;
	}

	inline Quanta::RigidbodyHandle SpawnUnitSphere(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose)
	{
		return SpawnSphere(physicsWorld, pose, 1.0f);
	}

	inline Quanta::RigidbodyHandle SpawnCapsule(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose, float radius, float height)
	{
		using namespace Quanta;

		const Capsule shape = Capsule(radius, height);
		const float mass = 1.0f;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(mass * shape.ComputeUnitInertiaTensor(), Math::Quaternion::Identity());

		const RigidbodyHandle body = physicsWorld->Add(desc, pose);
		physicsWorld->Add(RigidColliderDescription(body, physicsWorld->Add(shape), Math::Pose::Identity()));
		return body;
	}

	inline Quanta::RigidbodyHandle SpawnUnitCapsule(Quanta::PhysicsWorld* physicsWorld, Quanta::Math::Pose pose)
	{
		return SpawnCapsule(physicsWorld, pose, 0.5f, 2.0f);
	}
}