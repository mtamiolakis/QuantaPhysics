#include "ContactEventsDemo.h"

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

		const char* kSoftbodyPath = "./resources/QLow.msh";
		const char* kSoftbodyMeshPath = "./resources/Q.glb";

		const char* kClothPath = "./resources/ClothLargeLow.glb";
		const char* kClothMeshPath = "./resources/ClothLarge.glb";
	}

	bool ContactEventsDemo::IsTouching(const Quanta::ColliderHandle colA, const Quanta::ColliderHandle colB) const
	{
		return touching.count(Quanta::ColliderPair(colA, colB)) > 0;
	}

	bool ContactEventsDemo::IsTouchingAnyOtherThan(const Quanta::ColliderHandle collider, const Quanta::ColliderHandle ignored) const
	{
		return std::any_of(touching.begin(), touching.end(), [&](const Quanta::ColliderPair& pair)
			{
				return (pair.First() == collider || pair.Second() == collider) && pair.Other(collider) != ignored;
			});
	}

	Color ContactEventsDemo::ContactColor(Quanta::Collections::Span<Quanta::ColliderHandle> colliders) const
	{
		const Quanta::ColliderHandle floor = staticColliders[0].GetHandle();

		bool isTouchingStatic = false;
		for (const Quanta::ColliderHandle collider : colliders)
		{
			if (IsTouchingAnyOtherThan(collider, floor))
				return RED;

			isTouchingStatic |= IsTouching(collider, floor);
		}

		return isTouchingStatic ? MAGENTA : ORANGE;
	}

	ContactEventsDemo::ContactEventsDemo()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { 0.0f, 2.5f, 5.0f };
		Application::context.cameraView.target = { 0.0f, 0.8f, 0.0f };

		staticColliders.push_back(physicsWorld.GetColliderRef(Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize)));

		SpawnSoftbody();
		SpawnCloth();
		SpawnRigidbody();
	}

	ContactEventsDemo::~ContactEventsDemo()
	{
		for (auto& sb : softbodies) UnloadModel(sb.model);
		for (auto& c : cloths) UnloadModel(c.model);
	}

	void ContactEventsDemo::SpawnSoftbody()
	{
		using namespace Quanta;

		Utilities::SkinnedSoftbody softbody;
		if (Utilities::SpawnSkinnedSoftbody(physicsWorld, kSoftbodyPath, kSoftbodyMeshPath, .5f, 1.0f, qm::Pose({ 0.0f, 1.0f, 0.0f }, qm::Quaternion::Identity()), ::ORANGE, softbody))
		{
			softbodies.push_back(softbody);
			physicsWorld.GetColliderRef(physicsWorld.GetSoftbodyRef(softbody.body).GetAttachedColliders()[0]).SetContactEventsEnabled(true);
		}
	}

	void ContactEventsDemo::SpawnCloth()
	{
		using namespace Quanta;

		Utilities::SkinnedCloth cloth;
		Utilities::SkinnedClothOptions options;
		options.contactRadius = 0.07f;
		options.selfCollision = true;
		options.collider = Utilities::ClothCollider::Particles;

		if (Utilities::SpawnSkinnedCloth(physicsWorld, kClothPath, kClothMeshPath, 1.0f, qm::Pose({ 0.0f, 2.0f, 0.0f }, qm::Quaternion::Identity()), ::ORANGE, cloth, options))
		{
			physicsWorld.GetColliderRef(cloth.collider).SetContactEventsEnabled(true);
			cloths.push_back(cloth);
		}
	}

	void ContactEventsDemo::SpawnRigidbody()
	{
		using namespace Quanta;

		const RigidbodyRef capsule = physicsWorld.GetRigidbodyRef(Utilities::SpawnCapsule(&physicsWorld, qm::Pose({ 0.0f, 3.0f, 0.0f }, qm::Quaternion::Identity()), .25f, 1.0f));
		capsule.SetMass(.5f);
		physicsWorld.GetColliderRef(capsule.GetAttachedColliders()[0]).SetContactEventsEnabled(true);
		rigidbodies.push_back(capsule);
	}

	void ContactEventsDemo::PostStep(float)
	{
		// Only colliders with contact events on report them: each body here turned them on when spawned.
		const Quanta::ContactEvents events = physicsWorld.GetContactEvents();
		for (const Quanta::ContactBeginEvent& e : events.begin)
			touching.insert(Quanta::ColliderPair(e.GetColliderA(), e.GetColliderB()));
		for (const Quanta::ContactEndEvent& e : events.end)
			touching.erase(Quanta::ColliderPair(e.GetColliderA(), e.GetColliderB()));
	}

	void ContactEventsDemo::SubmitDemo(RenderList& list)
	{
		for (auto& col : staticColliders)
			SubmitColliderShape(list, col.GetHandle(), GRAY);

		for (auto& rb : rigidbodies)
			SubmitRigidbodyColliderShapes(list, rb.GetHandle(), ContactColor(rb.GetAttachedColliders()));

		for (auto& sb : softbodies)
		{
			sb.color = ContactColor(physicsWorld.GetSoftbodyRef(sb.body).GetAttachedColliders());
			Utilities::SubmitSkinned(sb, physicsWorld, list);
		}

		for (auto& sb : cloths)
		{
			sb.color = ContactColor(physicsWorld.GetSoftbodyRef(sb.body).GetAttachedColliders());
			Utilities::SubmitSkinned(sb, physicsWorld, list, true);
		}
	}

	void ContactEventsDemo::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A rigid capsule drops on a softbody and a cloth. Each turns on contact events, and the demo tracks which pairs touch from their begin and end events.");
		ImGui::TextWrapped("Red: touching another body. Magenta: touching only the floor. Orange: touching nothing.");
	}
}
