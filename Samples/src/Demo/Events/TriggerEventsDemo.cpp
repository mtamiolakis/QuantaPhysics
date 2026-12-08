#include "TriggerEventsDemo.h"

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

	TriggerEventsDemo::TriggerEventsDemo()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { 0.0f, 2.5f, 5.0f };
		Application::context.cameraView.target = { 0.0f, 0.8f, 0.0f };


		Quanta::ShapeHandle triggerShape = physicsWorld.AddBoxShape(Quanta::BoxDescription(2.0f, 2.0f, 2.0f));
		ColliderHandle triggerCol = physicsWorld.AddCollider(ColliderDescription(triggerShape, qm::Pose::Identity()));
		ColliderRef triggerColRef = physicsWorld.GetColliderRef(triggerCol);
		triggerColRef.SetTrigger(true);

		staticColliders.push_back(triggerColRef);
		staticColliders.push_back(physicsWorld.GetColliderRef(Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize)));

		SpawnSoftbody();
		SpawnCloth();
		SpawnRigidbody();
	}

	TriggerEventsDemo::~TriggerEventsDemo()
	{
		for (auto& sb : softbodies) UnloadModel(sb.model);
		for (auto& c : cloths) UnloadModel(c.model);
	}

	bool TriggerEventsDemo::IsInTrigger(const Quanta::ColliderHandle trigger, const Quanta::ColliderHandle collider) const
	{
		return triggering.count(Quanta::ColliderPair(trigger, collider)) > 0;
	}

	void TriggerEventsDemo::SpawnSoftbody()
	{
		using namespace Quanta;

		Utilities::SkinnedSoftbody softbody;
		if (Utilities::SpawnSkinnedSoftbody(physicsWorld, kSoftbodyPath, kSoftbodyMeshPath, .5f, 1.0f, qm::Pose({ 0.0f, 1.0f, 0.0f }, qm::Quaternion::Identity()), ::ORANGE, softbody))
		{
			softbodies.push_back(softbody);
			physicsWorld.GetColliderRef(physicsWorld.GetSoftbodyRef(softbody.body).GetAttachedColliders()[0]).SetContactEventsEnabled(true);
		}
	}

	void TriggerEventsDemo::SpawnCloth()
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

	void TriggerEventsDemo::SpawnRigidbody()
	{
		using namespace Quanta;

		rigidbodies.push_back(physicsWorld.GetRigidbodyRef(Utilities::SpawnCapsule(&physicsWorld, qm::Pose({ 0.0f, 3.0f, 0.0f }, qm::Quaternion::Identity()), .25f, 1.0f)));
		physicsWorld.GetRigidbodyRef(rigidbodies[rigidbodies.size() - 1].GetHandle()).SetMass(.5f);
		physicsWorld.GetColliderRef(physicsWorld.GetRigidbodyRef(rigidbodies[rigidbodies.size() - 1].GetHandle()).GetAttachedColliders()[0]).SetContactEventsEnabled(true);
	}

	void TriggerEventsDemo::PostStep(float)
	{
		// Store contact events
		const Quanta::TriggerEvents events = physicsWorld.GetTriggerEvents();
		for (const Quanta::TriggerBeginEvent& e : events.begin)
			triggering.insert(Quanta::ColliderPair(e.GetTrigger(), e.GetVisitor()));
		for (const Quanta::TriggerEndEvent& e : events.end)
			triggering.erase(Quanta::ColliderPair(e.GetTrigger(), e.GetVisitor()));
	}

	void TriggerEventsDemo::Submit(RenderList& list)
	{
		bool first = true;
		for (auto& col : staticColliders)
		{
			SubmitColliderShape(list, col.GetHandle(), first ? Fade(GREEN, 0.3f) : GRAY);

			first = false;
		}

		int rigidbodiesInTrigger = 0;

		for (auto& rb : rigidbodies)
		{
			Color c = ORANGE;
			for (auto& col : rb.GetAttachedColliders())
			{
				if (IsInTrigger(staticColliders[0].GetHandle(), col))
				{
					rigidbodiesInTrigger++;
					c = DARKGREEN;
					break;
				}
			}

			SubmitRigidbodyColliderShapes(list, rb.GetHandle(), c);
		}

		int softbodiesInTrigger = 0;
		// Change skined meshes colors and update
		for (auto& sb : softbodies)
		{
			sb.color = ORANGE;
			for (auto& col : physicsWorld.GetSoftbodyRef(sb.body).GetAttachedColliders())
			{
				if (IsInTrigger(staticColliders[0].GetHandle(), col))
				{
					softbodiesInTrigger++;
					sb.color = DARKGREEN;
					break;
				}
			}

			Utilities::SubmitSkinned(sb, physicsWorld, list);
		}

		int clothsInTrigger = 0;
		// Change skined meshes colors and update
		for (auto& sb : cloths)
		{
			sb.color = ORANGE;
			for (auto& col : physicsWorld.GetSoftbodyRef(sb.body).GetAttachedColliders())
			{
				if (IsInTrigger(staticColliders[0].GetHandle(), col))
				{
					clothsInTrigger++;
					sb.color = DARKGREEN;
					break;
				}
			}

			Utilities::SubmitSkinned(sb, physicsWorld, list, true);
		}

		qm::Vector3 labelPos = staticColliders[0].GetWorldPose().position;
		std::string labelString(TextFormat("Inside: \nRigidbodies: %d\nSoftbodies: %d\n Cloths: %d", rigidbodiesInTrigger, softbodiesInTrigger, clothsInTrigger));
		labelPos.y += 2.0f;
		SubmitLabel(list, labelPos,labelString, YELLOW);

	}

	void TriggerEventsDemo::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("With a transparent green color is a trigger collider. Bodies entering the trigger appear on the label on top of it and are colored red.");
	}
}
