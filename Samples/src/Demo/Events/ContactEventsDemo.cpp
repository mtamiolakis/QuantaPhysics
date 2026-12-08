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

	bool ContactEventsDemo::IsTouchingAny(Quanta::ColliderHandle collider) const
	{
		return std::any_of(touching.begin(), touching.end(),
			[&](const Quanta::ColliderPair& pair) { return pair.First() == collider || pair.Second() == collider; });
	}

	// Is the collider touching any collider other than 'ignored'
	bool ContactEventsDemo::IsTouchingAnyOtherThan(const Quanta::ColliderHandle collider, const Quanta::ColliderHandle ignored) const
	{
		return std::any_of(touching.begin(), touching.end(), [&](const Quanta::ColliderPair& pair)
			{
				return (pair.First() == collider || pair.Second() == collider) && pair.Other(collider) != ignored;
			});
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
		
		rigidbodies.push_back(physicsWorld.GetRigidbodyRef(Utilities::SpawnCapsule(&physicsWorld, qm::Pose({ 0.0f, 3.0f, 0.0f }, qm::Quaternion::Identity()), .25f, 1.0f)));
		physicsWorld.GetRigidbodyRef(rigidbodies[rigidbodies.size() - 1].GetHandle()).SetMass(.5f);
		physicsWorld.GetColliderRef(physicsWorld.GetRigidbodyRef(rigidbodies[rigidbodies.size() - 1].GetHandle()).GetAttachedColliders()[0]).SetContactEventsEnabled(true);
	}

	void ContactEventsDemo::PostStep(float)
	{
		// Store contact events
		const Quanta::ContactEvents events = physicsWorld.GetContactEvents();
		for (const Quanta::ContactBeginEvent& e : events.begin)
			touching.insert(Quanta::ColliderPair(e.GetColliderA(), e.GetColliderB()));
		for (const Quanta::ContactEndEvent& e : events.end)
			touching.erase(Quanta::ColliderPair(e.GetColliderA(), e.GetColliderB()));

	}

	void ContactEventsDemo::Submit(RenderList& list)
	{
		for(auto& col : staticColliders)
			SubmitColliderShape(list, col.GetHandle(), GRAY);
		
		for(auto& rb : rigidbodies)
		{
			bool isTouchingBody = false;
			bool isTouchingStatic = false;

			for (auto col : rb.GetAttachedColliders())
			{
				if (IsTouchingAnyOtherThan(col, staticColliders[0].GetHandle()))
				{
					isTouchingBody = true;
				}

				if (IsTouching(col, staticColliders[0].GetHandle()))
				{
					isTouchingStatic = true;
				}

				// Early exit
				if (isTouchingBody && isTouchingStatic)
					break;
			}


			SubmitRigidbodyColliderShapes(list, rb.GetHandle(), isTouchingBody ? RED : isTouchingStatic ? MAGENTA : ORANGE);
		}

		// Change skined meshes colors and update
		for (auto& sb : softbodies)
		{
			bool isTouchingBody = false;
			bool isTouchingStatic = false;

			auto sbRef = physicsWorld.GetSoftbodyRef(sb.body);

			for (auto col : sbRef.GetAttachedColliders())
			{
				if (IsTouchingAnyOtherThan(col, staticColliders[0].GetHandle()))
				{
					isTouchingBody = true;
				}

				if (IsTouching(col, staticColliders[0].GetHandle()))
				{
					isTouchingStatic = true;
				}

				// Early exit
				if (isTouchingBody && isTouchingStatic)
					break;
			}

			sb.color = isTouchingBody ? RED : isTouchingStatic ? MAGENTA : ORANGE;

			Utilities::SubmitSkinned(sb, physicsWorld, list);
		}

		// Change skined meshes colors and update
		for (auto& sb : cloths)
		{
			bool isTouchingBody = false;
			bool isTouchingStatic = false;

			auto sbRef = physicsWorld.GetSoftbodyRef(sb.body);

			for (auto col : sbRef.GetAttachedColliders())
			{
				if (IsTouchingAnyOtherThan(col, staticColliders[0].GetHandle()))
				{
					isTouchingBody = true;
				}

				if (IsTouching(col, staticColliders[0].GetHandle()))
				{
					isTouchingStatic = true;
				}

				// Early exit
				if (isTouchingBody && isTouchingStatic)
					break;
			}

			sb.color = isTouchingBody ? RED : isTouchingStatic ? MAGENTA : ORANGE;

			Utilities::SubmitSkinned(sb, physicsWorld, list, true);
		}

	}

	void ContactEventsDemo::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A rigid capsule drops on a softball and a cloth. Objects colliding together appear in red. Object colliding with the floor only, appear in magenta, while the ones who are not colliding appear in orange.");
	}
}
