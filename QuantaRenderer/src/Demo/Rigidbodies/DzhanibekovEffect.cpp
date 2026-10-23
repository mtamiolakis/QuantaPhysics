#include "DzhanibekovEffect.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// The box size used for towers.
		const Quanta::Math::Pose kSpawnPose = Quanta::Math::Pose(Quanta::Math::Vector3(0.0f, 5.0f, 0.0f), Quanta::Math::Quaternion::Euler(0.0f, -90.0f, 0.0f));
		constexpr float kMass = 1.0f;

		constexpr float kBigCapsuleRadius = 1.0f;
		constexpr float kBigCapsuleHeight = 5.0f;

		constexpr float kSmallCapsuleRadius = 0.5f;
		constexpr float kSmallCapsuleHeight = 2.5f;

		// The width&length of the floor box
		constexpr float kFloorSize = 30.0f;
	}

	DzhanibekovEffect::DzhanibekovEffect()
		: PhysicsDemo(Quanta::PhysicsWorldMemoryAllocationOptions::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts: beside the row.
		Application::context.cameraView.position = { 0.0f , 10.0f, 20.0f };
		Application::context.cameraView.target = { 0.0f, kSpawnPose.position.y, 0.0f };

		// Disable gravity, enable gyroscopic term
		physicsWorld.options.gravity = Quanta::Math::Vector3::Zero();
		physicsWorld.options.useGyroscopicTerm = true;

		// Floor
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize);

		// Object
		
		// Capsule Descriptions
		const Capsule bigCapsule = Capsule(kBigCapsuleRadius, kBigCapsuleHeight);
		const Capsule smallCapsule = Capsule(kSmallCapsuleRadius, kSmallCapsuleHeight);

		// Rigidbody
		RigidbodyDescription desc = {};
		desc.SetMass(kMass);

		// Spawn body
		body = physicsWorld.Add(desc, kSpawnPose);

		// Add colliders
		physicsWorld.Add(RigidColliderDescription(body, physicsWorld.Add(bigCapsule), Quanta::Math::Pose::Identity(), 0, 0, false));
		physicsWorld.Add(RigidColliderDescription(body, physicsWorld.Add(smallCapsule), Quanta::Math::Pose(Quanta::Math::Vector3(0.0f, 0.0f, -kSmallCapsuleRadius-kSmallCapsuleHeight/2.0f), Quanta::Math::Quaternion::Euler(90.0f, 0.0f, 0.0f)), 0, 0, false));
	
		// Apply automatic mass properties
		physicsWorld.RecalculateMassProperties(body);

		// Add initial velocity
		RigidbodyRef ref = physicsWorld.GetReference(body);
		ref.SetAngularVelocity(Quanta::Math::Vector3(15.0f, 0.0f, 0.0f));
	}

	void DzhanibekovEffect::Submit(RenderList& list)
	{
		// Floor
		SubmitColliderShape(list, floor, GRAY);

		// Object
		SubmitRigidbodyColliderShapes(list, body, ORANGE);
	}
}