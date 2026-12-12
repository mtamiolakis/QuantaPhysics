#include "Planetoids.h"

#include <cmath>

namespace QuantaRenderer::Demos
{
	namespace qm = Quanta::Math;

	namespace
	{
		const qm::Quaternion kStandUp = qm::Quaternion::FromEulerDegrees(-90.0f, 0.0f, 0.0f);
	}

	Planetoids::Planetoids()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 6;
		physicsWorld.SetWorldOptions(options);

		Application::context.cameraView.position = { 0.0f, 15.0f, 30.0f };
		Application::context.cameraView.target = { 0.0f, 5.0f, 0.0f };

		staticColliders.push_back(Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), 30.0f, 30.0f));

		SpawnPlanet(qm::Vector3(-5.0f, 9.0f, 0.0f), 1.5f, 5.0f);
		SpawnPlanet(qm::Vector3(5.0f, 9.0f, 0.0f), 1.0f, 4.0f);

		SpawnBodies(qm::Vector3(-5.0f, 9.0f, 0.0f), 3.5f, 10);
		SpawnFlipRoom();


		QuantaRenderer::Demos::Utilities::SkinnedSoftbodyOptions bodyOpts = {};
		bodyOpts.distanceCompliance = .5f;
		bodyOpts.volumeCompliance = 0.0f;
		softbodies.resize(1);
		Utilities::SpawnSkinnedSoftbody(physicsWorld, "./resources/Jelly.msh", "./resources/Jelly.glb", 0.3f, 1.0f,
			qm::Pose(qm::Vector3(5.0f, 11.0f, 0.0f), kStandUp), Color{ 230, 90, 140, 255 }, softbodies[0], bodyOpts);
	}

	Planetoids::~Planetoids()
	{
		for (Utilities::SkinnedSoftbody& softbody : softbodies)
			UnloadModel(softbody.model);
	}

	void Planetoids::SpawnPlanet(const qm::Vector3& center, float radius, float reach)
	{
		using namespace Quanta;

		Planet planet;
		const ShapeHandle shape = physicsWorld.AddSphereShape(SphereDescription(radius));
		planet.collider = physicsWorld.AddCollider(ColliderDescription(shape, qm::Pose(center, qm::Quaternion::Identity()), 0, 0, false));

		// Replaces world gravity near the planet with a pull towards its center.
		const ForceFieldHandle field = physicsWorld.AddForceField(ForceFieldDescription(FieldRegion::Sphere(center, reach), FieldEffect::RadialGravity(-gravity)));
		planet.field = physicsWorld.GetForceFieldRef(field);

		planets.push_back(planet);
	}

	void Planetoids::SpawnBodies(const qm::Vector3& center, float distance, int count)
	{
		// A ring of cubes around the planet, alternating light and heavy: they fall in together.
		for (int i = 0; i < count; i++)
		{
			const float angle = 2.0f * qm::kPi * i / count;
			const qm::Vector3 position = center + distance * qm::Vector3(std::cos(angle), std::sin(angle), 0.0f);

			const Quanta::RigidbodyHandle body = Utilities::SpawnCube(&physicsWorld, qm::Pose(position, qm::Quaternion::Identity()), qm::Vector3(0.4f, 0.4f, 0.4f));

			const bool heavy = i % 2 == 1;
			physicsWorld.GetRigidbodyRef(body).SetMass(heavy ? 10.0f : 0.5f);
			(heavy ? heavyBodies : lightBodies).push_back(body);
		}
	}

	void Planetoids::SpawnFlipRoom()
	{
		using namespace Quanta;

		// A ceiling to land on, and gravity pointing up. Priority 1 wins wherever it overlaps a planet.
		const qm::Vector3 top = flipRoom.GetPose().position + qm::Vector3(0.0f, 0.5f * flipRoom.GetExtents().y + 0.1f, 0.0f);
		const ShapeHandle ceiling = physicsWorld.AddBoxShape(BoxDescription(qm::Vector3(flipRoom.GetExtents().x, 0.2f, flipRoom.GetExtents().z)));
		staticColliders.push_back(physicsWorld.AddCollider(ColliderDescription(ceiling, qm::Pose(top, qm::Quaternion::Identity()), 0, 0, false)));

		physicsWorld.AddForceField(ForceFieldDescription(flipRoom, FieldEffect::Gravity(qm::Vector3(0.0f, gravity, 0.0f), 1)));

		for (int i = 0; i < 3; i++)
			flippedBodies.push_back(Utilities::SpawnCube(&physicsWorld, qm::Pose(qm::Vector3(-0.8f + 0.8f * i, 0.2f, 0.0f), qm::Quaternion::Identity()), qm::Vector3(0.4f, 0.4f, 0.4f)));
	}

	void Planetoids::SubmitDemo(RenderList& list)
	{
		bool first = true;
		for (const auto col : staticColliders)
		{
			SubmitColliderShape(list, col, first ? GRAY : BROWN);
			first = false;
		}

		for (const Planet& planet : planets)
			SubmitColliderShape(list, planet.collider, BROWN);

		for (const auto rb : lightBodies)
			SubmitRigidbodyColliderShapes(list, rb, SKYBLUE);

		for (const auto rb : heavyBodies)
			SubmitRigidbodyColliderShapes(list, rb, DARKBLUE);

		for (const auto rb : flippedBodies)
			SubmitRigidbodyColliderShapes(list, rb, ORANGE);

		for (Utilities::SkinnedSoftbody& softbody : softbodies)
			Utilities::SubmitSkinned(softbody, physicsWorld, list);
	}

	void Planetoids::DrawDemoDebug()
	{
		for (const Planet& planet : planets)
		{
			const Quanta::FieldRegion region = planet.field.GetRegion();
			const qm::Vector3& c = region.GetPose().position;
			DrawSphereWires(ToRaylib(c), region.GetRadius(), 8, 12, Fade(SKYBLUE, 0.3f));
		}

		const qm::Vector3& c = flipRoom.GetPose().position;
		const qm::Vector3 size = flipRoom.GetExtents();
		DrawCubeWires(ToRaylib(c), size.x, size.y, size.z, Fade(ORANGE, 0.5f));
	}

	void Planetoids::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Each planet has a sphere field with radial gravity: inside it, bodies are pulled to the planet instead of down. "
			"Light (pale) and heavy (dark) cubes fall in together, and the ones flung out fall to the floor. "
			"In the cubic brown room gravity points up, so its cubes land on the ceiling.");
	}

	void Planetoids::DrawDemoGUI()
	{
		ImGui::SeparatorText("Planets");
		if (ImGui::SliderFloat("Gravity (m/s^2)", &gravity, 0.0f, 30.0f))
		{
			for (const Planet& planet : planets)
				planet.field.SetEffect(Quanta::FieldEffect::RadialGravity(-gravity));
		}
	}
}
