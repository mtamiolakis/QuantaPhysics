#include "MagnetCrane.h"

#include <Demo/Common/DemoUtilities.h>

#include <algorithm>

namespace QuantaRenderer::Demos
{
	namespace qm = Quanta::Math;

	namespace
	{
		constexpr float kFloorSize = 30.0f;
		const qm::Vector3 kCableTop(0.0f, 4.0f, 0.0f);       // Where the cable leaves the beam, relative to the crane
		const qm::Vector3 kMagnetTop(0.0f, 0.1f, 0.0f);      // Where it holds the magnet, relative to the magnet
	}

	MagnetCrane::MagnetCrane()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		Application::context.cameraView.position = { 0.0f, 6.0f, 16.0f };
		Application::context.cameraView.target = { 0.0f, 2.0f, 0.0f };

		floor = Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize);

		SpawnCrane();
		SpawnBoxes();

		simulate = true;
	}

	void MagnetCrane::PreStep(float dt)
	{
		// Keys held from before the camera started flying are ignored while it flies.
		if (!IsMouseButtonDown(MOUSE_BUTTON_RIGHT))
		{
			const float moveSpeed = 3.0f;   // m/s
			const float hoistSpeed = 2.0f;   // m/s

			cranePos += moveSpeed * dt * ((held[MoveRight] ? 1.0f : 0.0f) - (held[MoveLeft] ? 1.0f : 0.0f));
			cableLength += hoistSpeed * dt * ((held[HoistDown] ? 1.0f : 0.0f) - (held[HoistUp] ? 1.0f : 0.0f));

			cranePos = std::clamp(cranePos, -5.0f, 5.0f);
			cableLength = std::clamp(cableLength, 0.5f, 3.0f);
		}

		craneRef.MoveKinematic(qm::Pose(qm::Vector3(cranePos, 0.0f, 0.0f), qm::Quaternion::Identity()), dt);

		// The magnet hangs cableLength below the beam.
		const qm::Vector3 magnetTarget = qm::Vector3(cranePos, 0.0f, 0.0f) + kCableTop - qm::Vector3(0.0f, cableLength, 0.0f) - kMagnetTop;
		magnetRef.MoveKinematic(qm::Pose(magnetTarget, qm::Quaternion::Identity()), dt);

		// The field follows the magnet.
		if (magnetEnabled)
			forceField.SetPosition(magnetRef.GetPosition());
	}

	void MagnetCrane::SpawnCrane()
	{
		using namespace Quanta;

		// The crane: one kinematic body of seven boxes on layer 1, which the magnet's field doesn't affect.
		RigidbodyDescription rbDesc = RigidbodyDescription();
		rbDesc.SetKinematic(true);
		RigidbodyHandle craneRb = physicsWorld.AddRigidbody(rbDesc, qm::Pose::Identity());
		craneRef = physicsWorld.GetRigidbodyRef(craneRb);

		BoxDescription legDesc({ 0.5f, 4.0f, 0.5f });
		BoxDescription horizontalBeamDesc({ 0.5, 0.5f, 5.0f });
		BoxDescription horizontalConnBeamDesc({ 7.0, 0.5f, 0.5f });
		ShapeHandle legShape = physicsWorld.AddBoxShape(legDesc);
		ShapeHandle horizontalBeamShape = physicsWorld.AddBoxShape(horizontalBeamDesc);
		ShapeHandle horizontalConnectingBeamShape = physicsWorld.AddBoxShape(horizontalConnBeamDesc);

		ColliderDescription legFLCol(craneRb, legShape, qm::Pose({ -3.25f, 2.0f, -2.25f }, qm::Quaternion::Identity()), 0, 1, false);
		ColliderDescription legFRCol(craneRb, legShape, qm::Pose({ -3.25f, 2.0f, 2.25f }, qm::Quaternion::Identity()), 0, 1, false);
		ColliderDescription legRLCol(craneRb, legShape, qm::Pose({ 3.25f, 2.0f, -2.25f }, qm::Quaternion::Identity()), 0, 1, false);
		ColliderDescription legRRCol(craneRb, legShape, qm::Pose({ 3.25f, 2.0f, 2.25f }, qm::Quaternion::Identity()), 0, 1, false);

		ColliderDescription horizontalBeamFCol(craneRb, horizontalBeamShape, qm::Pose({ -3.25f, 4.25f, 0.0f }, qm::Quaternion::Identity()), 0, 1, false);
		ColliderDescription horizontalBeamRCol(craneRb, horizontalBeamShape, qm::Pose({ 3.25, 4.25f, 0.0f }, qm::Quaternion::Identity()), 0, 1, false);
		ColliderDescription horizontalBeamCol(craneRb, horizontalConnectingBeamShape, qm::Pose({ 0.0f, 4.25f, 0.0f }, qm::Quaternion::Identity()), 0, 1, false);

		physicsWorld.AddCollider(legFLCol);
		physicsWorld.AddCollider(legFRCol);
		physicsWorld.AddCollider(legRLCol);
		physicsWorld.AddCollider(legRRCol);
		physicsWorld.AddCollider(horizontalBeamFCol);
		physicsWorld.AddCollider(horizontalBeamRCol);
		physicsWorld.AddCollider(horizontalBeamCol);

		// The magnet: kinematic, so the crates it holds can't push it (fields have no reaction force)
		RigidbodyDescription magnetRbDesc;
		magnetRbDesc.SetKinematic(true);
		const qm::Vector3 magnetStart = kCableTop - qm::Vector3(0.0f, cableLength, 0.0f) - kMagnetTop;
		RigidbodyHandle magnetRb = physicsWorld.AddRigidbody(magnetRbDesc, qm::Pose(magnetStart, qm::Quaternion::Identity()));
		magnetRef = physicsWorld.GetRigidbodyRef(magnetRb);

		BoxDescription magnetShapeDesc({ .5f, .2f, .5f });
		ShapeHandle magnetShape = physicsWorld.AddBoxShape(magnetShapeDesc);
		ColliderDescription magnetCol(magnetRb, magnetShape, qm::Pose::Identity(), 0, 1, false);
		physicsWorld.AddCollider(magnetCol);
	}

	void MagnetCrane::SpawnBoxes()
	{
		for (int i = 0; i < 6; i++)
		{
			// Alternating metal crates (layer 2, which the field affects) and wooden ones (layer 3).
			const qm::Pose pose(qm::Vector3(-1.35f + i * 0.55f, 0.5f, 0.0f), qm::Quaternion::Identity());
			crates.push_back(Utilities::SpawnCube(&physicsWorld, pose, qm::Vector3(0.5f, 0.5f, 0.5f), i % 2 == 0 ? 2 : 3));
		}
	}

	void MagnetCrane::SubmitDemo(RenderList& list)
	{
		SubmitColliderShape(list, floor, DARKBROWN);

		// Crane
		SubmitRigidbodyColliderShapes(list, craneRef.GetHandle(), ORANGE);

		// Magnet
		SubmitRigidbodyColliderShapes(list, magnetRef.GetHandle(), GRAY);

		// Crates: metal gray, wooden beige.
		for (size_t i = 0; i < crates.size(); i++)
			SubmitRigidbodyColliderShapes(list, crates[i], i % 2 == 0 ? GRAY : BEIGE);
	}

	int MagnetCrane::ControlIndex(int key)
	{
		switch (key)
		{
		case KEY_W: return HoistUp;
		case KEY_S: return HoistDown;
		case KEY_A: return MoveLeft;
		case KEY_D: return MoveRight;
		default:    return -1;
		}
	}

	bool MagnetCrane::OnDemoInput(const InputEvent& event)
	{
		// The camera takes these keys first while it flies (right mouse held), so they only get here otherwise.
		if (event.type != InputEventType::KeyPressed && event.type != InputEventType::KeyReleased)
			return false;

		if (event.key == KEY_SPACE)
		{
			if (event.type == InputEventType::KeyReleased)
			{
				magnetEnabled = !magnetEnabled;

				if (magnetEnabled)
				{
					Quanta::ForceFieldDescription magnetField(
						Quanta::FieldRegion::Sphere(magnetRef.GetPosition(), 2.5f),
						Quanta::FieldEffect::RadialAcceleration(-40.0f),
						Quanta::FieldFalloff::Linear,
						Quanta::LayerMask::Only(2));

					forceField = physicsWorld.GetForceFieldRef(physicsWorld.AddForceField(magnetField));
				}
				else
				{
					physicsWorld.RemoveForceField(forceField.GetHandle());
				}
			}

			return true;   // Take the press too, so the release comes back here
		}

		const int index = ControlIndex(event.key);
		if (index < 0)
			return false;

		held[index] = event.type == InputEventType::KeyPressed;
		return true;
	}

	void MagnetCrane::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A kinematic crane with a magnet: a sphere force field with radial acceleration toward the magnet, fading out to its edge. "
			"Its layer mask holds only layer 2, so it pulls the metal (gray) crates and leaves the wooden (beige) ones.");
	}

	void MagnetCrane::DrawDemoGUI()
	{
		ImGui::SeparatorText("Crane Controls");
		ImGui::Text("A/D - Move left/right\nW/S - Lift/lower the magnet\nSpace - Magnet on/off");
		ImGui::TextDisabled("Not while the camera flies (right mouse held).");
		ImGui::Text("Magnet: %s", magnetEnabled ? "on" : "off");
	}

	void MagnetCrane::DrawDemoDebug()
	{
		// Rope, from the beam to the magnet's top
		const qm::Vector3 a = craneRef.GetPose().LocalToWorld(kCableTop);
		const qm::Vector3 b = magnetRef.GetPose().LocalToWorld(kMagnetTop);

		DrawLine3D(ToRaylib(a), ToRaylib(b), YELLOW);
	}
}
