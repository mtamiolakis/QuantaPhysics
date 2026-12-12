#include "DzhanibekovEffect.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// The body: a long capsule with a short one sticking out of its side.
		const Quanta::Math::Pose kSpawnPose = Quanta::Math::Pose(Quanta::Math::Vector3(0.0f, 5.0f, 0.0f), Quanta::Math::Quaternion::FromEulerDegrees(0.0f, -90.0f, 0.0f));
		constexpr float kMass = 1.0f;

		constexpr float kBigCapsuleRadius = 1.0f;
		constexpr float kBigCapsuleHeight = 5.0f;

		constexpr float kSmallCapsuleRadius = 0.5f;
		constexpr float kSmallCapsuleHeight = 2.5f;

		// Width and length of the floor.
		constexpr float kFloorSize = 30.0f;
	}

	DzhanibekovEffect::DzhanibekovEffect()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts.
		Application::context.cameraView.position = { 0.0f , 10.0f, 20.0f };
		Application::context.cameraView.target = { 0.0f, kSpawnPose.position.y, 0.0f };

		// No gravity, and the gyroscopic term on: without it the spin would never flip.
		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.gravity = Quanta::Math::Vector3::Zero();
		options.useGyroscopicTerm = true;
		physicsWorld.SetWorldOptions(options);

		// Floor
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize);

		// The body: two capsules on one rigidbody.
		const CapsuleDescription bigCapsule = CapsuleDescription(kBigCapsuleRadius, kBigCapsuleHeight);
		const CapsuleDescription smallCapsule = CapsuleDescription(kSmallCapsuleRadius, kSmallCapsuleHeight);

		RigidbodyDescription desc = {};
		desc.SetMass(kMass);

		body = physicsWorld.AddRigidbody(desc, kSpawnPose);

		physicsWorld.AddCollider(ColliderDescription(body, physicsWorld.AddCapsuleShape(bigCapsule), Quanta::Math::Pose::Identity(), 0, 0, false));
		physicsWorld.AddCollider(ColliderDescription(body, physicsWorld.AddCapsuleShape(smallCapsule), Quanta::Math::Pose(Quanta::Math::Vector3(0.0f, 0.0f, -kSmallCapsuleRadius-kSmallCapsuleHeight/2.0f), Quanta::Math::Quaternion::FromEulerDegrees(90.0f, 0.0f, 0.0f)), 0, 0, false));

		// A spin about the intermediate axis, the unstable one.
		physicsWorld.GetRigidbodyRef(body).SetAngularVelocity(Quanta::Math::Vector3(15.0f, 0.0f, 0.0f));
	}

	void DzhanibekovEffect::SubmitDemo(RenderList& list)
	{
		// Floor
		SubmitColliderShape(list, floor, GRAY);

		// Object
		SubmitRigidbodyColliderShapes(list, body, ORANGE);
	}

	void DzhanibekovEffect::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A body spinning in zero gravity about its intermediate principal axis. That spin is unstable: "
			"the body flips over, spins on, and flips back, again and again. It needs the gyroscopic term, on here in the world options.");
	}
}