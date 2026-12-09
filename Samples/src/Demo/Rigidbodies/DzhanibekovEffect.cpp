#include "DzhanibekovEffect.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// The box size used for towers.
		const Quanta::Math::Pose kSpawnPose = Quanta::Math::Pose(Quanta::Math::Vector3(0.0f, 5.0f, 0.0f), Quanta::Math::Quaternion::FromEulerDegrees(0.0f, -90.0f, 0.0f));
		constexpr float kMass = 1.0f;

		constexpr float kBigCapsuleRadius = 1.0f;
		constexpr float kBigCapsuleHeight = 5.0f;

		constexpr float kSmallCapsuleRadius = 0.5f;
		constexpr float kSmallCapsuleHeight = 2.5f;

		// The width&length of the floor box
		constexpr float kFloorSize = 30.0f;
	}

	DzhanibekovEffect::DzhanibekovEffect()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts: beside the row.
		Application::context.cameraView.position = { 0.0f , 10.0f, 20.0f };
		Application::context.cameraView.target = { 0.0f, kSpawnPose.position.y, 0.0f };

		// Disable gravity, enable gyroscopic term
		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.gravity = Quanta::Math::Vector3::Zero();
		options.useGyroscopicTerm = true;
		physicsWorld.SetWorldOptions(options);

		// Floor
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize);

		// Object
		
		// Capsule Descriptions
		const CapsuleDescription bigCapsule = CapsuleDescription(kBigCapsuleRadius, kBigCapsuleHeight);
		const CapsuleDescription smallCapsule = CapsuleDescription(kSmallCapsuleRadius, kSmallCapsuleHeight);

		// Rigidbody
		RigidbodyDescription desc = {};
		desc.SetMass(kMass);

		// Spawn body
		body = physicsWorld.AddRigidbody(desc, kSpawnPose);

		// Add colliders
		physicsWorld.AddCollider(ColliderDescription(body, physicsWorld.AddCapsuleShape(bigCapsule), Quanta::Math::Pose::Identity(), 0, 0, false));
		physicsWorld.AddCollider(ColliderDescription(body, physicsWorld.AddCapsuleShape(smallCapsule), Quanta::Math::Pose(Quanta::Math::Vector3(0.0f, 0.0f, -kSmallCapsuleRadius-kSmallCapsuleHeight/2.0f), Quanta::Math::Quaternion::FromEulerDegrees(90.0f, 0.0f, 0.0f)), 0, 0, false));
	
		// Add initial velocity
		RigidbodyRef ref = physicsWorld.GetRigidbodyRef(body);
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