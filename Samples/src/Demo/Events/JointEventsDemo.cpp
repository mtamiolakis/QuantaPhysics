#include "JointEventsDemo.h"

#include <Demo/Common/DemoUtilities.h>

#include <imgui.h>
#include <raylib.h>

#include <algorithm>

namespace QuantaRenderer::Demos
{
	namespace qm = Quanta::Math;

	namespace
	{
		constexpr float kFloorSize = 20.0f;

		::Vector3 ToRaylib(const qm::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}
	}

	JointEventsDemo::JointEventsDemo()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { 0.0f, 2.5f, 10.0f };
		Application::context.cameraView.target = { 0.0f, 1.0f, 0.0f };

		auto options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 12;
		physicsWorld.SetWorldOptions(options);

		staticColliders.push_back(physicsWorld.GetColliderRef(Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize)));

		SpawnDistanceJoint();
		SpawnSliderJoint();
		SpawnHingeJoint();
	}

	JointEventsDemo::~JointEventsDemo()
	{}

	void JointEventsDemo::SpawnDistanceJoint()
	{
		using namespace Quanta;

		// Kinematic body of the joint
		RigidbodyHandle bodyA = Utilities::SpawnSphere(&physicsWorld, qm::Pose({ -2.0f, 2.5f, 0.f }, qm::Quaternion::Identity()), .5f);
		RigidbodyHandle bodyB = Utilities::SpawnSphere(&physicsWorld, qm::Pose({ -2.0f, 1.0f, 0.f }, qm::Quaternion::Identity()), .5f);

		RigidbodyRef bodyARef = physicsWorld.GetRigidbodyRef(bodyA);
		bodyARef.SetKinematic(true);

		rigidbodies.push_back(bodyARef);
		rigidbodies.push_back(physicsWorld.GetRigidbodyRef(bodyB));

		DistanceJointDescription jointDesc = DistanceJointDescription(bodyA, qm::Vector3::Zero(), bodyB, qm::Vector3::Zero(), 1.5f);
		jointDesc.breakForce = 70.0f;
		joints.insert(std::pair<int, bool>(distanceJoint = physicsWorld.AddDistanceJoint(jointDesc), false));
	}

	void JointEventsDemo::SpawnSliderJoint()
	{
		using namespace Quanta;

		const qm::Vector3 cubePosition(0.0f, 2.5f, 0.0f);
		const qm::Vector3 capsulePosition(0.0f, 1.5f, 0.0f);

		// Kinematic body of the joint
		RigidbodyHandle bodyA = Utilities::SpawnCube(&physicsWorld, qm::Pose(cubePosition, qm::Quaternion::Identity()), qm::Vector3(0.5f, 0.5f, 0.5f));
		RigidbodyHandle bodyB = Utilities::SpawnCapsule(&physicsWorld, qm::Pose(capsulePosition, qm::Quaternion::Identity()), 0.2f, 1.0f);

		RigidbodyRef bodyARef = physicsWorld.GetRigidbodyRef(bodyA);
		bodyARef.SetKinematic(true);

		rigidbodies.push_back(bodyARef);
		rigidbodies.push_back(physicsWorld.GetRigidbodyRef(bodyB));

		const qm::Quaternion slideDown = qm::Quaternion::FromEulerDegrees(0.0f, 0.0f, -90.0f);
		const qm::Pose anchorA(qm::Vector3::Zero(), slideDown);
		const qm::Pose anchorB(cubePosition - capsulePosition, slideDown);

		SliderJointDescription jointDesc(bodyA, anchorA, bodyB, anchorB);
		jointDesc.SetLimits(0.0f, .5f);
		jointDesc.SetMotorPosition(0.0f, 13.0f); // Just so that it keeps the capsule from falling hard and breaking the joint
		jointDesc.freeDamping = 5.0f;
		jointDesc.breakForce = 300.0f;
		joints.insert(std::pair<int, bool>(sliderJoint = physicsWorld.AddSliderJoint(jointDesc), false));
	}

	void JointEventsDemo::SpawnHingeJoint()
	{
		using namespace Quanta;

		const qm::Vector3 postSize(0.2f, 2.6f, 0.2f);
		const qm::Vector3 doorSize(1.0f, 2.0f, 0.08f);
		const float doorGap = 0.02f;

		const qm::Vector3 postCenter(2.0f, 0.5f * postSize.y, 0.0f);
		const qm::Vector3 hinge(postCenter.x + 0.5f * postSize.x + doorGap, postCenter.y, postCenter.z);
		const qm::Vector3 doorCenter(hinge.x + 0.5f * doorSize.x, hinge.y, hinge.z);

		// Kinematic body of the joint
		RigidbodyHandle post = Utilities::SpawnCube(&physicsWorld, qm::Pose(postCenter, qm::Quaternion::Identity()), postSize);
		RigidbodyHandle door = Utilities::SpawnCube(&physicsWorld, qm::Pose(doorCenter, qm::Quaternion::Identity()), doorSize);

		RigidbodyRef postRef = physicsWorld.GetRigidbodyRef(post);
		postRef.SetKinematic(true);

		rigidbodies.push_back(postRef);
		rigidbodies.push_back(physicsWorld.GetRigidbodyRef(door));

		const qm::Quaternion upright = qm::Quaternion::FromEulerDegrees(0.0f, 0.0f, 90.0f);
		const qm::Pose postAnchor(hinge - postCenter, upright);
		const qm::Pose doorAnchor(hinge - doorCenter, upright);

		HingeJointDescription jointDesc(post, postAnchor, door, doorAnchor);
		jointDesc.SetLimits(-1.7f, 1.7f);

		jointDesc.SetMotorPosition(0.0f, 5.0f);
		jointDesc.freeDamping = 15.0f;

		jointDesc.breakForce = 250.0f;
		jointDesc.breakTorque = 220.0f;
		joints.insert(std::pair<int, bool>(hingeJoint = physicsWorld.AddHingeJoint(jointDesc), false));
	}

	void JointEventsDemo::PostStep(float)
	{
		// Store contact events
		const Quanta::JointEvents events = physicsWorld.GetJointEvents();
		for (const Quanta::JointBreakEvent& e : events.breaks)
		{
			// Actually remove joint
			physicsWorld.RemoveJoint(e.joint);
			
			// Mark broken
			joints[e.joint] = true;
		}
	}

	void JointEventsDemo::Submit(RenderList& list)
	{
		for (auto& col : staticColliders)
			SubmitColliderShape(list, col.GetHandle(), GRAY);
		
		int rbId = 0;
		for (auto& rb : rigidbodies)
		{
			bool hasJoint = false;
			
			for(auto joint : rb.GetAttachedJoints())
				if (joints.find(joint) != joints.end() && joints[joint] == false)
				{
					hasJoint = true;
					break;
				}

			SubmitRigidbodyColliderShapes(list, rb.GetHandle(), hasJoint ? GREEN : ORANGE);
		
			// Only the kinematic parts
			if (rbId%2 == 0)
			{
				qm::Vector3 labelPos = rb.GetPosition();
				labelPos.y = 3.5f;
				SubmitLabel(list, labelPos, hasJoint ? "Joint not broken\n(pull to break)" : "Joint broken", hasJoint? DARKGREEN : RED);
			}

			rbId++;
		}

	}

	void JointEventsDemo::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("With a transparent green color is a trigger collider. Bodies entering the trigger appear on the label on top of it and are colored red.");
	}

	void JointEventsDemo::DrawDemoDebug()
	{
		// Distance Joint
		if (!joints[distanceJoint])
		{
			Quanta::DistanceJointRef jointRef = physicsWorld.GetDistanceJointRef(distanceJoint);
			Quanta::RigidbodyRef bodyA = physicsWorld.GetRigidbodyRef(jointRef.GetEnd().rigidbody);
			Quanta::RigidbodyRef bodyB = physicsWorld.GetRigidbodyRef(jointRef.GetConnectedEnd().rigidbody);

			DrawLine3D(ToRaylib(bodyA.GetPosition()), ToRaylib(bodyB.GetPosition()), ORANGE);
		}
	}
}
