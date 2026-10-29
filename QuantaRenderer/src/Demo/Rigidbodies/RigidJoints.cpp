#include "RigidJoints.h"

#include <Demo/Common/DemoUtilities.h>

#include <imgui.h>
#include <raylib.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		namespace qm = Quanta::Math;

		constexpr float kFloorSize = 50.0f;

		// ---- The exhibitions: one per joint type, in a row along x ----
		constexpr float kExhibitSpacing = 3.0f;
		constexpr float kHolderHeight = 3.4f;              // the holders' centres
		constexpr float kLabelHeight = 4.4f;
		const qm::Vector3 kHolderSize(0.4f, 0.4f, 0.4f);

		// Distance: a box on a rod, starting level with the holder so it swings toward the camera and back.
		constexpr float kPendulumLength = 1.4f;
		const qm::Vector3 kPendulumSize(0.35f, 0.35f, 0.35f);

		// Fixed: a beam welded to the holder's side, held out level.
		const qm::Vector3 kBeamSize(1.0f, 0.2f, 0.2f);

		// Ball: an arm hanging from the holder, pushed into its swing cone and twist limit.
		const qm::Vector3 kArmSize(0.2f, 1.2f, 0.2f);
		const qm::Vector3 kArmVelocity(2.0f, 0.0f, 1.5f);
		const qm::Vector3 kArmSpin(0.0f, 3.0f, 0.0f);
		constexpr float kArmSwing = 0.8f;                  // radians, both ways
		constexpr float kArmTwist = 0.5f;

		// Hinge: a door on a vertical post, pushed open into its limits.
		const qm::Vector3 kPostSize(0.2f, 2.6f, 0.2f);
		const qm::Vector3 kDoorSize(1.0f, 2.0f, 0.08f);
		constexpr float kDoorGap = 0.02f;                  // between the post and the door
		constexpr float kDoorLimit = 1.7f;                 // radians, both ways
		const qm::Vector3 kDoorSpin(0.0f, -2.0f, 0.0f);

		// Slider: a shaft through a tilted port, sliding down to its limit.
		constexpr float kPortHeight = 2.6f;
		constexpr float kPortTilt = 30.0f;                 // degrees from vertical, around z
		const qm::Vector3 kPortSize(0.35f, 0.15f, 0.35f);
		constexpr float kShaftRadius = 0.04f;
		constexpr float kShaftLength = 1.8f;
		constexpr float kShaftLimit = 0.6f;                // m, both ways

		// ---- The rope bridge: planks joined by ropes, hanging between two concrete blocks ----
		const qm::Vector3 kBridgeCenter(-16.0f, 0.0f, 0.0f);
		const qm::Vector3 kBlockSize(1.2f, 3.0f, 2.0f);
		constexpr float kBlockSpacing = 8.0f;              // between the blocks' centres
		const qm::Vector3 kPlankSize(0.4f, 0.08f, 1.6f);
		constexpr int kPlankCount = 14;
		constexpr float kRopeSlack = 0.02f;                // each rope's length beyond the gap it spans
		constexpr float kRopeInset = 0.1f;                 // from the planks' sides
		const qm::Vector3 kDropBoxSize(0.7f, 0.7f, 0.7f);
		constexpr float kDropBoxMass = 5.0f;
		constexpr float kDropBoxHeight = 7.0f;

		// ---- The ragdoll pile ----
		const qm::Vector3 kPileCenter(13.0f, 0.0f, 0.0f);
		constexpr int kRagdollCount = 10;
		constexpr float kRagdollFirstHeight = 1.0f;        // the lowest ragdoll's centre, lying
		constexpr float kRagdollSpacing = 0.6f;            // between the lying ragdolls, upward
		constexpr float kRagdollCenterHeight = 0.9f;       // standing, its middle above its feet
		constexpr float kRagdollMass = 70.0f;              // kg, split over its parts

		const Color kHolderColor = { 120, 120, 130, 255 };
		const Color kDistanceColor = { 220, 150, 60, 255 };
		const Color kWeldColor = { 90, 160, 220, 255 };
		const Color kBallColor = { 200, 110, 200, 255 };
		const Color kDoorColor = { 170, 120, 80, 255 };
		const Color kShaftColor = { 200, 200, 210, 255 };
		const Color kConcreteColor = { 150, 150, 145, 255 };
		const Color kPlankColor = { 150, 105, 60, 255 };
		const Color kDropBoxColor = { 200, 70, 60, 255 };
		const Color kGrabbedColor = { 120, 210, 120, 255 };
		const Color kRagdollColors[] =
		{
			{ 230, 190, 150, 255 }, { 120, 170, 220, 255 }, { 220, 120, 120, 255 }, { 140, 200, 120, 255 }, { 220, 200, 100, 255 },
		};

		::Vector3 ToRaylib(const qm::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}
	}

	RigidJoints::RigidJoints()
		: PhysicsDemo(Quanta::PhysicsWorldMemoryAllocationOptions::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { -2.0f, 9.0f, 24.0f };
		Application::context.cameraView.target = { -2.0f, 2.5f, 0.0f };

		physicsWorld.options.solverSubsteps = 24; // For better stability.

		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize);

		// The exhibitions, centred on x = 0.
		SpawnDistanceExhibit(Math::Vector3(-2.0f * kExhibitSpacing, kHolderHeight, 0.0f));
		SpawnFixedExhibit(Math::Vector3(-1.0f * kExhibitSpacing, kHolderHeight, 0.0f));
		SpawnBallExhibit(Math::Vector3(0.0f, kHolderHeight, 0.0f));
		SpawnHingeExhibit(Math::Vector3(1.0f * kExhibitSpacing, kHolderHeight, 0.0f));
		SpawnSliderExhibit(Math::Vector3(2.0f * kExhibitSpacing, kHolderHeight, 0.0f));

		SpawnBridge();
		DropBox();

		SpawnRagdollPile();

		// The drag cursor: kinematic and without colliders, so it only moves where it's told and never touches anything.
		RigidbodyDescription cursorDesc = {};
		cursorDesc.SetMass(1.0f);
		cursorDesc.SetCenterOfMass(Math::Vector3::Zero());
		cursorDesc.SetInertiaTensor(Math::Vector3::One(), Math::Quaternion::Identity());
		cursorDesc.SetKinematic(true);
		cursor = physicsWorld.Add(cursorDesc, Math::Pose(Math::Vector3(0.0f, -10.0f, 0.0f), Math::Quaternion::Identity()));
		cursorTarget = Math::Vector3(0.0f, -10.0f, 0.0f);

		simulate = true;
	}

	// ---- Scene building ----

	template <typename TShape>
	Quanta::RigidbodyHandle RigidJoints::SpawnBody(const TShape& shape, const qm::Pose& pose, float mass, bool kinematic, Color color)
	{
		using namespace Quanta;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(mass * shape.ComputeUnitInertiaTensor(), Math::Quaternion::Identity());
		desc.SetKinematic(kinematic);

		const RigidbodyHandle body = physicsWorld.Add(desc, pose);
		physicsWorld.Add(RigidColliderDescription(body, physicsWorld.Add(shape), Math::Pose::Identity()));
		bodies.push_back({ body, color });
		return body;
	}

	qm::Pose RigidJoints::AnchorOf(Quanta::RigidbodyHandle body, const qm::Pose& worldFrame)
	{
		return body.IsValid() ? physicsWorld.GetReference(body).GetPose().WorldToLocal(worldFrame) : worldFrame;
	}

	void RigidJoints::AddDistance(Quanta::RigidbodyHandle a, const qm::Vector3& worldA, Quanta::RigidbodyHandle b, const qm::Vector3& worldB, float minDistance, float maxDistance)
	{
		const qm::Vector3 anchorA = AnchorOf(a, qm::Pose(worldA, qm::Quaternion::Identity())).position;
		const qm::Vector3 anchorB = AnchorOf(b, qm::Pose(worldB, qm::Quaternion::Identity())).position;

		Quanta::DistanceJointDescription desc(a, anchorA, b, anchorB, maxDistance);
		desc.SetRange(minDistance, maxDistance);
		physicsWorld.Add(desc);

		jointVisuals.push_back({ a, anchorA, b, anchorB, JointKind::Distance });
	}

	void RigidJoints::AddFixed(Quanta::RigidbodyHandle a, Quanta::RigidbodyHandle b, const qm::Vector3& worldPoint)
	{
		const qm::Pose world(worldPoint, qm::Quaternion::Identity());
		const qm::Pose anchorA = AnchorOf(a, world);
		const qm::Pose anchorB = AnchorOf(b, world);

		physicsWorld.Add(Quanta::FixedJointDescription(a, anchorA, b, anchorB));
		jointVisuals.push_back({ a, anchorA.position, b, anchorB.position, JointKind::Fixed });
	}

	// The frame's x axis is the twist axis: swing tilts it about the frame's y and z, twist turns about it.
	void RigidJoints::AddBall(Quanta::RigidbodyHandle a, Quanta::RigidbodyHandle b, const qm::Pose& worldFrame, float swingY, float swingZ, float twist)
	{
		const qm::Pose anchorA = AnchorOf(a, worldFrame);
		const qm::Pose anchorB = AnchorOf(b, worldFrame);

		Quanta::BallJointDescription desc(a, anchorA, b, anchorB);
		desc.SetSwingLimits(-swingY, swingY, -swingZ, swingZ);
		desc.SetTwistLimit(-twist, twist);
		physicsWorld.Add(desc);

		jointVisuals.push_back({ a, anchorA.position, b, anchorB.position, JointKind::Ball });
	}

	// The frame's x axis is the hinge axis. The angle is b's turn relative to a's, 0 as placed.
	void RigidJoints::AddHinge(Quanta::RigidbodyHandle a, Quanta::RigidbodyHandle b, const qm::Pose& worldFrame, float minAngle, float maxAngle)
	{
		const qm::Pose anchorA = AnchorOf(a, worldFrame);
		const qm::Pose anchorB = AnchorOf(b, worldFrame);

		Quanta::HingeJointDescription desc(a, anchorA, b, anchorB);
		desc.SetLimits(minAngle, maxAngle);
		physicsWorld.Add(desc);

		jointVisuals.push_back({ a, anchorA.position, b, anchorB.position, JointKind::Hinge, anchorA.rotation });
	}

	// The frame's x axis is the slide axis. The distance along it is 0 as placed.
	void RigidJoints::AddSlider(Quanta::RigidbodyHandle a, Quanta::RigidbodyHandle b, const qm::Pose& worldFrame, float minDistance, float maxDistance)
	{
		const qm::Pose anchorA = AnchorOf(a, worldFrame);
		const qm::Pose anchorB = AnchorOf(b, worldFrame);

		Quanta::SliderJointDescription desc(a, anchorA, b, anchorB);
		desc.SetLimits(minDistance, maxDistance);
		physicsWorld.Add(desc);

		jointVisuals.push_back({ a, anchorA.position, b, anchorB.position, JointKind::Slider, anchorA.rotation });
	}

	void RigidJoints::SpawnDistanceExhibit(const qm::Vector3& center)
	{
		using namespace Quanta;

		const RigidbodyHandle holder = SpawnBody(Box::FromSize(kHolderSize), qm::Pose(center, qm::Quaternion::Identity()), 1.0f, true, kHolderColor);

		// The rod hangs from the holder's bottom; the box starts level with it, toward the camera.
		const qm::Vector3 hook = center - qm::Vector3(0.0f, 0.5f * kHolderSize.y, 0.0f);
		const qm::Vector3 boxCenter = hook + qm::Vector3(0.0f, 0.0f, kPendulumLength);
		const RigidbodyHandle box = SpawnBody(Box::FromSize(kPendulumSize), qm::Pose(boxCenter, qm::Quaternion::Identity()), 1.0f, false, kDistanceColor);

		AddDistance(box, boxCenter, holder, hook, kPendulumLength, kPendulumLength);

		labels.push_back({ qm::Vector3(center.x, kLabelHeight, center.z), "Distance Joint" });
	}

	void RigidJoints::SpawnFixedExhibit(const qm::Vector3& center)
	{
		using namespace Quanta;

		const RigidbodyHandle holder = SpawnBody(Box::FromSize(kHolderSize), qm::Pose(center, qm::Quaternion::Identity()), 1.0f, true, kHolderColor);

		// Welded to the holder's +x face.
		const qm::Vector3 face = center + qm::Vector3(0.5f * kHolderSize.x, 0.0f, 0.0f);
		const qm::Vector3 beamCenter = face + qm::Vector3(0.5f * kBeamSize.x, 0.0f, 0.0f);
		const RigidbodyHandle beam = SpawnBody(Box::FromSize(kBeamSize), qm::Pose(beamCenter, qm::Quaternion::Identity()), 1.0f, false, kWeldColor);

		AddFixed(beam, holder, face);

		labels.push_back({ qm::Vector3(center.x, kLabelHeight, center.z), "Fixed Joint" });
	}

	void RigidJoints::SpawnBallExhibit(const qm::Vector3& center)
	{
		using namespace Quanta;

		const RigidbodyHandle holder = SpawnBody(Box::FromSize(kHolderSize), qm::Pose(center, qm::Quaternion::Identity()), 1.0f, true, kHolderColor);

		const qm::Vector3 socket = center - qm::Vector3(0.0f, 0.5f * kHolderSize.y, 0.0f);
		const qm::Vector3 armCenter = socket - qm::Vector3(0.0f, 0.5f * kArmSize.y, 0.0f);
		const RigidbodyHandle arm = SpawnBody(Box::FromSize(kArmSize), qm::Pose(armCenter, qm::Quaternion::Identity()), 1.0f, false, kBallColor);

		// The frame's x axis runs down the arm (x turned down by 90 degrees about z).
		AddBall(arm, holder, qm::Pose(socket, qm::Quaternion::Euler(0.0f, 0.0f, -90.0f)), kArmSwing, kArmSwing, kArmTwist);

		// A push and a twist, so it swings into its limits.
		const RigidbodyRef armRef = physicsWorld.GetReference(arm);
		armRef.SetLinearVelocity(kArmVelocity);
		armRef.SetAngularVelocity(kArmSpin);

		labels.push_back({ qm::Vector3(center.x, kLabelHeight, center.z), "Ball Joint" });
	}

	void RigidJoints::SpawnHingeExhibit(const qm::Vector3& center)
	{
		using namespace Quanta;

		// The post stands on the floor below the holders' height.
		const qm::Vector3 postCenter(center.x, 0.5f * kPostSize.y, center.z);
		const RigidbodyHandle post = SpawnBody(Box::FromSize(kPostSize), qm::Pose(postCenter, qm::Quaternion::Identity()), 1.0f, true, kHolderColor);

		// The door: closed along +x from the post's edge, its bottom off the floor.
		const float hingeX = center.x + 0.5f * kPostSize.x + kDoorGap;
		const qm::Vector3 doorCenter(hingeX + 0.5f * kDoorSize.x, postCenter.y, center.z);
		const RigidbodyHandle door = SpawnBody(Box::FromSize(kDoorSize), qm::Pose(doorCenter, qm::Quaternion::Identity()), 1.0f, false, kDoorColor);

		// The hinge axis: vertical along the door's edge (x turned up by 90 degrees about z).
		AddHinge(door, post, qm::Pose(qm::Vector3(hingeX, postCenter.y, center.z), qm::Quaternion::Euler(0.0f, 0.0f, 90.0f)), -kDoorLimit, kDoorLimit);

		// A push, so it swings open into a limit.
		physicsWorld.GetReference(door).SetAngularVelocity(kDoorSpin);

		labels.push_back({ qm::Vector3(center.x, kLabelHeight, center.z), "Hinge Joint" });
	}

	void RigidJoints::SpawnSliderExhibit(const qm::Vector3& center)
	{
		using namespace Quanta;

		const qm::Vector3 portCenter(center.x, kPortHeight, center.z);
		const qm::Quaternion tilt = qm::Quaternion::Euler(0.0f, 0.0f, kPortTilt);
		const RigidbodyHandle port = SpawnBody(Box::FromSize(kPortSize), qm::Pose(portCenter, tilt), 1.0f, true, kHolderColor);

		// The shaft: centred in the port, along its axis (a capsule's axis is its local y).
		const RigidbodyHandle shaft = SpawnBody(Capsule(kShaftRadius, kShaftLength), qm::Pose(portCenter, tilt), 1.0f, false, kShaftColor);

		// The slide axis: along the shaft, pointing out of the port (y turned onto x, then tilted with the port).
		AddSlider(shaft, port, qm::Pose(portCenter, qm::Quaternion::Euler(0.0f, 0.0f, kPortTilt + 90.0f)), -kShaftLimit, kShaftLimit);

		labels.push_back({ qm::Vector3(center.x, kLabelHeight, center.z), "Slider Joint" });
	}

	void RigidJoints::SpawnBridge()
	{
		using namespace Quanta;

		// The blocks: kinematic, standing on the floor either side.
		const float blockHalfX = 0.5f * kBlockSize.x;
		const qm::Vector3 leftCenter = kBridgeCenter + qm::Vector3(-0.5f * kBlockSpacing, 0.5f * kBlockSize.y, 0.0f);
		const qm::Vector3 rightCenter = kBridgeCenter + qm::Vector3(0.5f * kBlockSpacing, 0.5f * kBlockSize.y, 0.0f);
		const RigidbodyHandle leftBlock = SpawnBody(Box::FromSize(kBlockSize), qm::Pose(leftCenter, qm::Quaternion::Identity()), 1.0f, true, kConcreteColor);
		const RigidbodyHandle rightBlock = SpawnBody(Box::FromSize(kBlockSize), qm::Pose(rightCenter, qm::Quaternion::Identity()), 1.0f, true, kConcreteColor);

		// The planks start in a straight line between the blocks' inner faces, flush with their tops, evenly spaced.
		// The ropes are a little longer than the gaps, so the bridge sags when it starts.
		const float innerLeft = leftCenter.x + blockHalfX;
		const float innerRight = rightCenter.x - blockHalfX;
		const float gap = (innerRight - innerLeft - kPlankCount * kPlankSize.x) / (kPlankCount + 1);
		const float ropeLength = gap + kRopeSlack;
		const float deckY = kBlockSize.y - 0.5f * kPlankSize.y;
		const float ropeZ[] = { -0.5f * kPlankSize.z + kRopeInset, 0.5f * kPlankSize.z - kRopeInset };

		RigidbodyHandle previous = leftBlock;
		float previousEdge = innerLeft;   // x of the previous body's right side

		for (int i = 0; i < kPlankCount; i++)
		{
			const float leftEdge = previousEdge + gap;
			const qm::Vector3 plankCenter(leftEdge + 0.5f * kPlankSize.x, deckY, kBridgeCenter.z);
			const RigidbodyHandle plank = SpawnBody(Box::FromSize(kPlankSize), qm::Pose(plankCenter, qm::Quaternion::Identity()), 1.0f, false, kPlankColor);

			// Two ropes, one at each side of the deck: slack up to their length, never pushing.
			for (float z : ropeZ)
				AddDistance(previous, qm::Vector3(previousEdge, deckY, kBridgeCenter.z + z), plank, qm::Vector3(leftEdge, deckY, kBridgeCenter.z + z), 0.0f, ropeLength);

			previous = plank;
			previousEdge = leftEdge + kPlankSize.x;
		}

		for (float z : ropeZ)
			AddDistance(previous, qm::Vector3(previousEdge, deckY, kBridgeCenter.z + z), rightBlock, qm::Vector3(innerRight, deckY, kBridgeCenter.z + z), 0.0f, ropeLength);

		labels.push_back({ kBridgeCenter + qm::Vector3(0.0f, kBlockSize.y + 2.0f, 0.0f), "Rope Bridge (Distance Joints)" });
	}

	void RigidJoints::DropBox()
	{
		// Each new box a little off the last, so they don't land on each other exactly.
		const float offset = 0.6f * (float)((droppedBoxes % 5) - 2);
		const qm::Vector3 position = kBridgeCenter + qm::Vector3(offset, kDropBoxHeight, 0.0f);
		SpawnBody(Quanta::Box::FromSize(kDropBoxSize), qm::Pose(position, qm::Quaternion::Euler(0.0f, 15.0f * droppedBoxes, 0.0f)), kDropBoxMass, false, kDropBoxColor);

		droppedBoxes++;
	}

	void RigidJoints::SpawnRagdollPile()
	{
		for (int i = 0; i < kRagdollCount; i++)
			DropRagdoll(i, kRagdollFirstHeight + i * kRagdollSpacing);

		labels.push_back({ kPileCenter + qm::Vector3(0.0f, kRagdollFirstHeight + kRagdollCount * kRagdollSpacing + 1.0f, 0.0f), "Ragdolls (Ball + Hinge Joints)" });
	}

	void RigidJoints::DropRagdoll(int index, float height)
	{
		// Lying down (stood up along y, then tipped onto its back), turned a different way each time, a little off centre.
		const qm::Quaternion rotation = qm::Quaternion::Euler(0.0f, 47.0f * index, 0.0f) * qm::Quaternion::Euler(-90.0f, 0.0f, 0.0f);
		const qm::Vector3 jitter(0.25f * (float)((index % 3) - 1), 0.0f, 0.25f * (float)(((index * 7) % 3) - 1));
		const qm::Vector3 center = kPileCenter + jitter + qm::Vector3(0.0f, height, 0.0f);

		const qm::Pose root(center - rotation.Rotate(qm::Vector3(0.0f, kRagdollCenterHeight, 0.0f)), rotation);
		SpawnRagdoll(root, kRagdollColors[index % IM_ARRAYSIZE(kRagdollColors)]);

		droppedRagdolls++;
	}

	void RigidJoints::SpawnRagdoll(const qm::Pose& root, Color color)
	{
		using namespace Quanta;

		const Utilities::Ragdoll ragdoll = Utilities::SpawnRagdoll(&physicsWorld, root, 1.0f, kRagdollMass, 0, 0);

		for (const RigidbodyHandle part : ragdoll.parts)
			bodies.push_back({ part, color });

		// Draw its joints, read back through their references: ball joints, except the hinges at the elbows, knees and ankles.
		for (const JointHandle handle : ragdoll.joints)
		{
			if (const BallJointRef joint = physicsWorld.GetJointReference<BallJointRef>(handle); joint.IsValid())
			{
				jointVisuals.push_back({ joint.GetBody(), joint.GetAnchor().position, joint.GetConnectedBody(), joint.GetConnectedAnchor().position, JointKind::Ball });
			}
			else if (const HingeJointRef joint = physicsWorld.GetJointReference<HingeJointRef>(handle); joint.IsValid())
			{
				const qm::Pose anchor = joint.GetAnchor();
				jointVisuals.push_back({ joint.GetBody(), anchor.position, joint.GetConnectedBody(), joint.GetConnectedAnchor().position, JointKind::Hinge, anchor.rotation });
			}
		}
	}

	// ---- Dragging ----

	qm::Vector3 RigidJoints::MouseTarget() const
	{
		// The point under the mouse at the grab distance from the camera.
		const Ray ray = GetScreenToWorldRay(GetMousePosition(), Application::context.camera.Get());
		return qm::Vector3(
			ray.position.x + dragDistance * ray.direction.x,
			ray.position.y + dragDistance * ray.direction.y,
			ray.position.z + dragDistance * ray.direction.z);
	}

	void RigidJoints::BeginDrag()
	{
		using namespace Quanta;

		const Ray mouseRay = GetScreenToWorldRay(GetMousePosition(), Application::context.camera.Get());
		const Math::Ray ray(
			Math::Vector3(mouseRay.position.x, mouseRay.position.y, mouseRay.position.z),
			Math::Vector3(mouseRay.direction.x, mouseRay.direction.y, mouseRay.direction.z));

		RaycastResult hit;
		if (!physicsWorld.Raycast(ray, LayerMask::All(), false, hit))
			return;

		// Only dynamic rigidbodies: the floor is static, and kinematic bodies don't respond to joints.
		if (hit.owner.GetOwnerType() != OwnerType::Rigidbody)
			return;

		const RigidbodyHandle body = hit.owner.GetOwnerHandle();
		const RigidbodyRef bodyRef = physicsWorld.GetReference(body);
		if (bodyRef.IsKinematic())
			return;

		dragBody = body;
		dragAnchor = bodyRef.GetPose().WorldToLocal(hit.worldPosition);
		dragDistance = hit.distance;

		// The cursor starts exactly at the grabbed point, so the joint starts at rest.
		cursorTarget = hit.worldPosition;
		physicsWorld.GetReference(cursor).SetPosition(hit.worldPosition);

		DistanceJointDescription desc(body, dragAnchor, cursor, Math::Vector3::Zero(), 0.0f);
		desc.compliance = dragCompliance;
		dragJoint = physicsWorld.Add(desc);

		dragging = true;
	}

	void RigidJoints::EndDrag()
	{
		if (!dragging)
			return;

		physicsWorld.Remove(dragJoint);
		dragging = false;
	}

	void RigidJoints::Update()
	{
		// Hold G to drag the body under the mouse; release to let go.
		if (!ImGui::GetIO().WantCaptureKeyboard)
		{
			if (IsKeyPressed(KEY_G))
				BeginDrag();
			if (IsKeyReleased(KEY_G))
				EndDrag();
		}

		if (dragging)
			cursorTarget = MouseTarget();
	}

	void RigidJoints::Step(const float dt)
	{
		// Move the kinematic cursor by velocity, so the solver sees it travel through the substeps
		// and the dragged body is pulled smoothly instead of jumping.
		const Quanta::RigidbodyRef cursorRef = physicsWorld.GetReference(cursor);
		cursorRef.SetLinearVelocity((cursorTarget - cursorRef.GetPosition()) * (1.0f / dt));
		cursorRef.SetAngularVelocity(qm::Vector3::Zero());

		PhysicsDemo::Step(dt);
	}

	// ---- Drawing ----

	void RigidJoints::Submit(RenderList& list)
	{
		SubmitColliderShape(list, floor, GRAY);

		for (const Body& body : bodies)
		{
			const bool grabbed = dragging && body.handle == dragBody;
			SubmitRigidbodyColliderShapes(list, body.handle, grabbed ? kGrabbedColor : body.color);
		}

		for (const Label& label : labels)
			SubmitLabel(list, label.position, label.text, WHITE);
	}

	void RigidJoints::DrawDebug()
	{
		auto worldAnchor = [&](Quanta::RigidbodyHandle body, const qm::Vector3& anchor)
			{
				return body.IsValid() ? physicsWorld.GetReference(body).GetPose().LocalToWorld(anchor) : anchor;
			};

		if (showJoints)
		{
			for (const JointVisual& joint : jointVisuals)
			{
				const qm::Vector3 a = worldAnchor(joint.bodyA, joint.anchorA);
				const qm::Vector3 b = worldAnchor(joint.bodyB, joint.anchorB);

				// Distance joints: a line between the anchors. Welds and ball joints: a dot where the anchors meet (a red gap means stretching).
				switch (joint.kind)
				{
				case JointKind::Distance:
					DrawLine3D(ToRaylib(a), ToRaylib(b), YELLOW);
					DrawSphere(ToRaylib(a), 0.03f, YELLOW);
					DrawSphere(ToRaylib(b), 0.03f, YELLOW);
					break;
				case JointKind::Fixed:
					DrawSphere(ToRaylib(a), 0.05f, SKYBLUE);
					DrawLine3D(ToRaylib(a), ToRaylib(b), RED);
					break;
				case JointKind::Ball:
					DrawSphereWires(ToRaylib(a), 0.06f, 6, 8, MAGENTA);
					DrawLine3D(ToRaylib(a), ToRaylib(b), RED);
					break;
				case JointKind::Hinge:
				{
					// The hinge axis through the anchor.
					const qm::Vector3 axis = (physicsWorld.GetReference(joint.bodyA).GetPose().rotation * joint.frameA).Rotate(qm::Vector3(1.0f, 0.0f, 0.0f));
					DrawLine3D(ToRaylib(a - 0.3f * axis), ToRaylib(a + 0.3f * axis), ORANGE);
					DrawSphere(ToRaylib(a), 0.03f, ORANGE);
					DrawLine3D(ToRaylib(a), ToRaylib(b), RED);
					break;
				}
				case JointKind::Slider:
				{
					// The slide axis through the holder's anchor, and both anchors: they may be apart, but only along the axis.
					const qm::Vector3 axis = (physicsWorld.GetReference(joint.bodyA).GetPose().rotation * joint.frameA).Rotate(qm::Vector3(1.0f, 0.0f, 0.0f));
					DrawLine3D(ToRaylib(b - 1.0f * axis), ToRaylib(b + 1.0f * axis), SKYBLUE);
					DrawSphere(ToRaylib(a), 0.04f, SKYBLUE);
					DrawSphere(ToRaylib(b), 0.04f, BLUE);
					break;
				}
				}

				if (!joint.bodyB.IsValid())
					DrawCubeWires(ToRaylib(b), 0.15f, 0.15f, 0.15f, DARKGRAY);   // the world anchor
			}
		}

		if (dragging)
		{
			const qm::Vector3 grabbed = worldAnchor(dragBody, dragAnchor);
			DrawLine3D(ToRaylib(grabbed), ToRaylib(cursorTarget), GREEN);
			DrawSphere(ToRaylib(cursorTarget), 0.06f, GREEN);
		}
	}

	void RigidJoints::DrawHelpGUI()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Middle: one exhibition per joint type, each joining a dynamic body to a static kinematic holder (grey). "
			"Distance: a box on a rod. Fixed: a beam welded level. Ball: an arm swinging into its cone and twist limits. "
			"Hinge: a door swinging into its limits. Slider: a shaft sliding through a tilted port down to its limit.");
		ImGui::TextWrapped("Left: a rope bridge of planks joined by slack distance joints, hanging between two kinematic concrete blocks, with a box dropped on it. "
			"Right: a pile of ragdolls (ball joints at the neck, spine, shoulders and hips; hinges at the elbows, knees and ankles).");

		ImGui::TextWrapped("Click a body to inspect and edit its joints (limits, motors) in the Inspector.");

		ImGui::SeparatorText("Dragging");
		ImGui::BulletText("Hold G over a body to drag it with the mouse");

		PhysicsDemo::DrawHelpGUI();
	}

	void RigidJoints::DrawGUI()
	{
		PhysicsDemo::DrawGUI();

		ImGui::SeparatorText("Dragging");

		ImGui::BeginDisabled(dragging);
		ImGui::SliderFloat("Drag compliance", &dragCompliance, 0.01f, 0.1f, "%.5f", ImGuiSliderFlags_Logarithmic);
		ImGui::SetItemTooltip("0: the body follows the mouse rigidly. Higher: a softer, springy pull. Applies to the next grab.");
		ImGui::EndDisabled();

		ImGui::Text(dragging ? "Dragging body %d" : "Not dragging", (int)dragBody);

		ImGui::SeparatorText("Spawning");

		if (ImGui::Button("Drop a box on the bridge"))
			DropBox();
		ImGui::SameLine();
		ImGui::Text("%d dropped", droppedBoxes);

		if (ImGui::Button("Drop a ragdoll on the pile"))
			DropRagdoll(droppedRagdolls, kRagdollFirstHeight + kRagdollCount * kRagdollSpacing + 1.0f);
		ImGui::SameLine();
		ImGui::Text("%d ragdolls", droppedRagdolls);

		ImGui::SeparatorText("Visualization");
		ImGui::Checkbox("Show joints", &showJoints);
		ImGui::TextDisabled("Yellow: distance joints. Blue dot: a weld. Magenta: a ball joint. Orange: a hinge axis. Light blue: a slider axis. A red line means a joint is stretching.");
	}
}
