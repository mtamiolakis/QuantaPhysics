#include "Ramps.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// The box dropped on the ramp.
		const Quanta::Math::Vector3 kBoxSize(1.0f, 1.0f, 1.0f);

		// The ramp width, length, height
		const Quanta::Math::Vector3 kRampSize(12.0f, 0.1f, 4.0f);

		constexpr float kRampAngle = 30.0f;   // degrees

		// Width and length of the floor.
		constexpr float kFloorSize = 35.0f;
	}

	Ramps::Ramps()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts.
		Application::context.cameraView.position = { -40.0f , 15.0f, 15.0f };
		Application::context.cameraView.target = { 0.0f, 5.0f, 0.0f };

		// Floor
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize);

		// Static and kinetic friction per ramp. At 30 degrees, tan = 0.58: a box starts sliding when static friction is below that.
		const std::pair<float, float> kFrictions[] =
		{
			{ 0.05f, 0.03f },   // ice: slides fast
			{ 0.30f, 0.20f },   // slides, more slowly
			{ 0.50f, 0.30f },   // wood: slides just past the threshold
			{ 0.70f, 0.40f },   // holds, but slides on once nudged (kinetic is below tan 30)
			{ 1.00f, 0.80f },   // rubber: holds, and stops again if nudged
		};

		// Ramps side by side along z.
		for (int i = 0; i < 5; i++)
		{
			const float z = (i - 2.0f) * (kRampSize.z + 1.0f);
			SpawnRampAndBox(Math::Pose(Math::Vector3(0.0f, 0.0f, z), Math::Quaternion::Identity()), kRampAngle, kFrictions[i].first, kFrictions[i].second);
		}

		// A label with the ramp angle.
		labels.push_back(RampLabel{Math::Vector3(6.0f, 12.0f, 0.0f), TextFormat("Ramp Angle: %.1f°", kRampAngle)});
	}

	void Ramps::SubmitDemo(RenderList& list)
	{
		// Floor
		SubmitColliderShape(list, floor, GRAY);

		// Ramps
		for (int i = 0; i < ramps.size(); i++)
		{
			SubmitColliderShape(list, ramps[i], GRAY);
		}

		// Boxes
		for (int i = 0; i < boxes.size(); i++)
		{
			SubmitRigidbodyColliderShapes(list, boxes[i], ORANGE);
		}

		// Labels
		for (int i = 0; i < labels.size(); i++)
		{
			SubmitLabel(list, labels[i].position, labels[i].text, WHITE);
		}
	}

	void Ramps::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Five ramps at 30 degrees, each with a box and its own friction. Static friction decides whether a box starts sliding "
			"(below tan 30 = 0.58), kinetic friction how fast it slides once moving. Grab a box that holds and nudge it.");
	}

	void Ramps::SpawnRampAndBox(const Quanta::Math::Pose& spawnPose, float rampAngle, float staticFriction, float kineticFriction)
	{
		using namespace Quanta;

		// One material for both the ramp and the box: with equal values, the labeled numbers are what acts on the box.
		const SurfaceMaterialHandle material = physicsWorld.AddSurfaceMaterial(SurfaceMaterialDescription(staticFriction, kineticFriction, 0.0f, 0.0f));

		const float angle = rampAngle * Math::kDegToRad;
		const float halfLength = 0.5f * kRampSize.x;
		const float halfThickness = 0.5f * kRampSize.y;

		// The ramp: tilted around z so its +x end is the high one, with its low end on the floor.
		const Math::Pose rampLocal(
			Math::Vector3(0.0f, halfLength * sinf(angle) + halfThickness * cosf(angle), 0.0f),
			Math::Quaternion::FromEulerDegrees(0.0f, 0.0f, rampAngle));
		const Math::Pose rampPose = spawnPose * rampLocal;

		const ShapeHandle rampShape = physicsWorld.AddBoxShape(BoxDescription(kRampSize));
		ramps.push_back(physicsWorld.AddCollider(ColliderDescription(rampShape, rampPose, material)));

		// The box: at the high end, resting on the surface (with a small gap) and aligned with it.
		const float margin = 0.1f;
		const Math::Vector3 boxLocal(halfLength - 0.5f * kBoxSize.x - margin, halfThickness + 0.5f * kBoxSize.y + 0.005f, 0.0f);
		const Math::Pose boxPose(rampPose.LocalToWorld(boxLocal), rampPose.rotation);

		boxes.push_back(Utilities::SpawnCube(&physicsWorld, boxPose, kBoxSize, 0, material));

		// The label: above the high end, straight up in world space.
		const Math::Vector3 highEnd = rampPose.LocalToWorld(Math::Vector3(halfLength, 0.0f, 0.0f));
		labels.push_back({ highEnd + Math::Vector3(0.0f, kBoxSize.y + 1.0f, 0.0f),
			TextFormat("static %.2f\nkinetic %.2f", staticFriction, kineticFriction) });
	}
}