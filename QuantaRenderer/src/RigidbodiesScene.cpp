#include "RigidbodiesScene.h"
#include <stdio.h>
#include <cmath>

#include <raylib.h>
#include <rlgl.h>
#include <raygui.h>

#include "GUIUtilities.h"

#include <Quanta.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>

namespace Quanta::Sandbox
{
	namespace
	{
		constexpr float kPi = 3.14159265358979323846f;

		// Height the bodies are spawned at, and the distance between two of them.
		constexpr float kSpawnHeight = 4.0f;
		constexpr float kSpacing = 3.0f;

		// Change in speed (m/s) a random linear impulse gives, and the size of a random angular impulse.
		constexpr float kImpulseSpeed = 1.0f;
		constexpr float kAngularImpulse = 0.5f;

		const char* const kImpulseModeNames[3] = { "Linear", "Angular", "At point" };

		// The chain: number of rigid links, the length of the joint between two links,
		// the height of the world anchor it hangs from and how far behind the row of bodies it is.
		constexpr int kChainLinkCount = 3;
		constexpr float kChainJointLength = 0.2f;
		constexpr float kChainAnchorHeight = 10.0f;
		constexpr float kChainDepth = -5.0f;

		::Vector3 ToRaylib(const Math::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}

		// A vector with every component between -scale and scale.
		Math::Vector3 RandomVector(float scale)
		{
			return Math::Vector3(
				scale * (float)GetRandomValue(-1000, 1000) / 1000.0f,
				scale * (float)GetRandomValue(-1000, 1000) / 1000.0f,
				scale * (float)GetRandomValue(-1000, 1000) / 1000.0f);
		}

		// Inertia of a solid shape about its center of mass, along its local axes.
		Math::Vector3 BoxInertia(float mass, const Math::Vector3& size)
		{
			return Math::Vector3(
				mass / 12.0f * (size.y * size.y + size.z * size.z),
				mass / 12.0f * (size.x * size.x + size.z * size.z),
				mass / 12.0f * (size.x * size.x + size.y * size.y));
		}

		Math::Vector3 SphereInertia(float mass, float radius)
		{
			const float inertia = 0.4f * mass * radius * radius;
			return Math::Vector3(inertia, inertia, inertia);
		}

		// Height is along the local Y axis.
		Math::Vector3 CylinderInertia(float mass, float radius, float height)
		{
			const float side = mass / 12.0f * (3.0f * radius * radius + height * height);
			return Math::Vector3(side, 0.5f * mass * radius * radius, side);
		}

		// Height is the distance between the centers of the two half spheres, along the local Y axis.
		Math::Vector3 CapsuleInertia(float mass, float radius, float height)
		{
			const float cylinderVolume = kPi * radius * radius * height;
			const float sphereVolume = 4.0f / 3.0f * kPi * radius * radius * radius;

			const float cylinderMass = mass * cylinderVolume / (cylinderVolume + sphereVolume);
			const float sphereMass = mass - cylinderMass;

			const float axis = 0.5f * cylinderMass * radius * radius + 0.4f * sphereMass * radius * radius;
			const float side =
				cylinderMass * (height * height / 12.0f + radius * radius / 4.0f) +
				sphereMass * (0.4f * radius * radius + height * height / 4.0f + 3.0f * height * radius / 8.0f);

			return Math::Vector3(side, axis, side);
		}

		// Height is along the local Y axis. The center of mass is a quarter of the height above the base.
		Math::Vector3 ConeInertia(float mass, float radius, float height)
		{
			const float side = 3.0f / 80.0f * mass * (4.0f * radius * radius + height * height);
			return Math::Vector3(side, 0.3f * mass * radius * radius, side);
		}
	}

	RigidbodiesScene::RigidbodiesScene()
		: SceneBase()
	{}

	RigidbodiesScene::~RigidbodiesScene()
	{
		if (isLoaded)
		{
			Unload();
		}
	}

	std::string RigidbodiesScene::GetSceneName() const
	{
		return "Rigidbodies";
	}

	void RigidbodiesScene::Load()
	{
		printf("[%s] Loading Scene...\n", GetSceneName().c_str());

		SceneBase::Load();

		// Setup camera object
		this->camera = {};
		this->camera.position = { 0.0f, 6.0f, 16.0f };
		this->camera.up = { 0.0f, 1.0f, 0.0f };
		this->camera.target = { 0.0f, kSpawnHeight, 0.0f };
		this->camera.fovy = 45.0f;
		this->camera.projection = CAMERA_PERSPECTIVE;

		// reset variables
		spawnedBodies = {};
		drawnJoints = {};
		hangingSoftbody = {};
		paused = true;
		impulseMode = 0;

		// Load physics
		physicsWorld = new PhysicsWorld();

		// There are no collisions yet, so the free bodies fall forever.
		// A light gravity keeps them in view for a while and still lets the chain hang. It can be changed from the GUI.
		physicsWorld->options.gravity = Math::Vector3(0.0f, -1.0f, 0.0f);
		physicsWorld->options.worldBounds.min = Math::Vector3(-20.0f, 0.0f, -20.0f);
		physicsWorld->options.worldBounds.max = Math::Vector3(20.0f, 20.0f, 20.0f);

		// Five basic shapes next to each other, each with a different initial velocity and spin.
		// Angular velocities are in radians per second.
		float x = -2.0f * kSpacing;

		AddBody(ShapeType::Box, Math::Vector3(1.5f, 1.0f, 0.75f), 2.0f, Math::Vector3(x, kSpawnHeight, 0.0f),
			Math::Vector3(0.0f, 0.2f, 0.0f), Math::Vector3(0.0f, 2.0f, 0.0f), RED);
		x += kSpacing;

		AddBody(ShapeType::Sphere, Math::Vector3(0.75f, 0.0f, 0.0f), 1.0f, Math::Vector3(x, kSpawnHeight, 0.0f),
			Math::Vector3(0.0f, -0.2f, 0.0f), Math::Vector3(1.5f, 0.0f, 1.5f), BLUE);
		x += kSpacing;

		AddBody(ShapeType::Capsule, Math::Vector3(0.4f, 1.2f, 0.0f), 1.5f, Math::Vector3(x, kSpawnHeight, 0.0f),
			Math::Vector3(0.0f, 0.0f, 0.3f), Math::Vector3(0.0f, 0.0f, 3.0f), DARKGREEN);
		x += kSpacing;

		AddBody(ShapeType::Cylinder, Math::Vector3(0.6f, 1.4f, 0.0f), 3.0f, Math::Vector3(x, kSpawnHeight, 0.0f),
			Math::Vector3(0.0f, 0.0f, -0.3f), Math::Vector3(2.0f, 0.5f, 0.0f), PURPLE);
		x += kSpacing;

		AddBody(ShapeType::Cone, Math::Vector3(0.7f, 1.6f, 0.0f), 1.0f, Math::Vector3(x, kSpawnHeight, 0.0f),
			Math::Vector3(0.0f, 0.3f, 0.0f), Math::Vector3(1.0f, 1.0f, 1.0f), ORANGE);

		// A chain of rigidbodies behind them, to test the joints.
		AddChain();

		printf("[%s] Added %d rigidbodies and %d joints\n", GetSceneName().c_str(), (int)spawnedBodies.size(), (int)drawnJoints.size());
	}

	void RigidbodiesScene::AddChain()
	{
		const Math::Vector3 linkSize(0.3f, 1.0f, 0.3f);

		// Every link is attached at the middle of its top and bottom faces.
		const Math::Vector3 topAnchor(0.0f, 0.5f * linkSize.y, 0.0f);
		const Math::Vector3 bottomAnchor(0.0f, -0.5f * linkSize.y, 0.0f);

		const Math::Vector3 worldAnchor(0.0f, kChainAnchorHeight, kChainDepth);

		// World-space height where the top of the next hanging object goes.
		float nextTopHeight = worldAnchor.y - kChainJointLength;

		RigidbodyHandle previousLink(0);

		for (int i = 0; i < kChainLinkCount; i++)
		{
			const Math::Vector3 position(worldAnchor.x, nextTopHeight - 0.5f * linkSize.y, worldAnchor.z);

			const RigidbodyHandle link = AddBody(ShapeType::Box, linkSize, 1.0f, position,
				Math::Vector3::Zero(), Math::Vector3::Zero(), DARKBLUE);

			if (i == 0)
			{
				// Rigid - World: the first link hangs from a fixed point.
				const LinkJointDescription description(link, topAnchor, worldAnchor, kChainJointLength);
				const JointHandle joint = physicsWorld->Add(description);

				drawnJoints.push_back(DrawnJoint{ link, topAnchor, DrawnJoint::Target::World, worldAnchor, RigidbodyHandle(0), 0,
					description, joint, false });
			}
			else
			{
				// Rigid - Rigid: every other link hangs from the link above it.
				const LinkJointDescription description(previousLink, bottomAnchor, link, topAnchor, kChainJointLength);
				const JointHandle joint = physicsWorld->Add(description);

				drawnJoints.push_back(DrawnJoint{ previousLink, bottomAnchor, DrawnJoint::Target::Rigidbody, topAnchor, link, 0,
					description, joint, false });
			}

			previousLink = link;
			nextTopHeight -= linkSize.y + kChainJointLength;
		}

		// A small torus softbody hangs from the last link.
		Quanta::Utilities::MshImportOptions importOptions = {};
		importOptions.scaleFactor = 0.4f;

		const Quanta::Utilities::TetrahedralMesh mesh = SceneBase::ImportTetMesh("./resources/Torus.msh", importOptions);

		// Invalid mesh, nothing to add.
		if (mesh.VertexCount() <= 0)
			return;

		const Quanta::Utilities::SoftbodyConversionOptions convertOptions
		{
			std::vector<float>{1.0f},
			Quanta::Utilities::SoftbodyConversionOptions::MassDistribution::Uniform,
			Quanta::Utilities::SoftbodyConversionOptions::SubMeshConnection::Weld
		};

		const SoftbodyDescription desc = SceneBase::ConvertToSoftbody(mesh, convertOptions);

		// Invalid description, nothing to add.
		if (desc.particles.size() <= 0)
			return;

		// The softbody hangs from its highest particle.
		int topParticle = 0;
		for (int i = 1; i < desc.particles.size(); i++)
		{
			if (desc.particles[i].position.y > desc.particles[topParticle].position.y)
				topParticle = i;
		}

		const Math::Bounds bounds = desc.ComputeBounds();
		const Math::Pose spawnPose(Math::Vector3(worldAnchor.x, nextTopHeight - bounds.max.y, worldAnchor.z), Math::Quaternion::Identity());

		const SoftbodyHandle softbody = physicsWorld->Add(desc, spawnPose);
		hangingSoftbody = physicsWorld->GetReference(softbody);

		// Soft - Rigid: the softbody's top particle is linked to the bottom of the last link.
		Math::Vector3 rigidAnchor = bottomAnchor;
		const LinkJointDescription description(softbody, topParticle, previousLink, rigidAnchor, kChainJointLength);
		const JointHandle joint = physicsWorld->Add(description);

		drawnJoints.push_back(DrawnJoint{ previousLink, bottomAnchor, DrawnJoint::Target::Softbody, Math::Vector3::Zero(), RigidbodyHandle(0), topParticle,
			description, joint, false });
	}

	void RigidbodiesScene::BreakNextJoint()
	{
		// From the bottom of the chain upwards, so one more piece drops with every press.
		for (int i = (int)drawnJoints.size() - 1; i >= 0; i--)
		{
			DrawnJoint& joint = drawnJoints[i];
			if (joint.broken)
				continue;

			physicsWorld->Remove(joint.handle);
			joint.broken = true;

			printf("[%s] Broke joint %d (%d of %d intact)\n", GetSceneName().c_str(), i, IntactJointCount(), (int)drawnJoints.size());
			return;
		}

		printf("[%s] No joints left to break\n", GetSceneName().c_str());
	}

	void RigidbodiesScene::RestoreJoints()
	{
		int restored = 0;

		for (int i = 0; i < drawnJoints.size(); i++)
		{
			DrawnJoint& joint = drawnJoints[i];
			if (!joint.broken)
				continue;

			// A removed joint is gone, so it is added again from its description and gets a new handle.
			joint.handle = physicsWorld->Add(joint.description);
			joint.broken = false;
			restored++;
		}

		printf("[%s] Restored %d joints\n", GetSceneName().c_str(), restored);
	}

	int RigidbodiesScene::IntactJointCount() const
	{
		int count = 0;
		for (int i = 0; i < drawnJoints.size(); i++)
		{
			if (!drawnJoints[i].broken)
				count++;
		}

		return count;
	}

	RigidbodyHandle RigidbodiesScene::AddBody(ShapeType shape, const Math::Vector3& size, float mass, const Math::Vector3& position,
		const Math::Vector3& linearVelocity, const Math::Vector3& angularVelocity, Color color)
	{
		// The shapes below are all centered on their center of mass, with their principal axes along the local axes.
		Math::Vector3 inertia = Math::Vector3::One();
		switch (shape)
		{
		case ShapeType::Box:      inertia = BoxInertia(mass, size); break;
		case ShapeType::Sphere:   inertia = SphereInertia(mass, size.x); break;
		case ShapeType::Capsule:  inertia = CapsuleInertia(mass, size.x, size.y); break;
		case ShapeType::Cylinder: inertia = CylinderInertia(mass, size.x, size.y); break;
		case ShapeType::Cone:     inertia = ConeInertia(mass, size.x, size.y); break;
		}

		RigidbodyDescription desc = {};
		desc.SetMass(mass);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(inertia, Math::Quaternion::Identity());
		desc.linearVelocity = linearVelocity;
		desc.angularVelocity = angularVelocity;

		const RigidbodyHandle handle = physicsWorld->Add(desc, Math::Pose(position, Math::Quaternion::Identity()));

		spawnedBodies.push_back(SpawnedBody{ handle, shape, size, color });

		return handle;
	}

	void RigidbodiesScene::Unload()
	{
		printf("[%s] Unloading Scene...\n", GetSceneName().c_str());

		SceneBase::Unload();

		// The handles and references belong to the world that is about to be deleted.
		spawnedBodies = {};
		drawnJoints = {};
		hangingSoftbody = {};

		if (physicsWorld != nullptr)
		{
			delete physicsWorld;
			physicsWorld = nullptr;
		}
	}

	void RigidbodiesScene::Start()
	{
		printf("[%s] Scene Start\n", GetSceneName().c_str());
	}

	void RigidbodiesScene::FixedUpdate(float fixedDt)
	{
		if (!paused)
		{
			physicsWorld->TimeStep(fixedDt);
		}
	}

	void RigidbodiesScene::Update(float dt)
	{
		if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT))
		{
			Vector2 mouseDelta = GetMouseDelta();
			alpha -= mouseDelta.x * sensitivity;
			beta += mouseDelta.y * sensitivity;

			// Restrict beta so the camera doesn't flip upside down
			if (beta > 1.5f) beta = 1.5f;
			if (beta < 0.1f) beta = 0.1f;
		}

		// Zoom camera with Mouse Wheel
		radius -= GetMouseWheelMove() * zoomSpeed;
		if (radius < 2.0f) radius = 2.0f; // Minimum zoom

		// Calculate new camera position using spherical coordinates
		camera.position.x = camera.target.x + radius * cosf(beta) * sinf(alpha);
		camera.position.y = camera.target.y + radius * sinf(beta);
		camera.position.z = camera.target.z + radius * cosf(beta) * cosf(alpha);

		// SpaceBar: kick every body with a random impulse.
		if (IsKeyPressed(KEY_SPACE))
		{
			ApplyRandomImpulses();
		}

		// C: break one joint of the chain. G: restore the broken ones.
		if (IsKeyPressed(KEY_C))
		{
			BreakNextJoint();
		}

		if (IsKeyPressed(KEY_G))
		{
			RestoreJoints();
		}

		// U: remove the softbody that hangs from the chain.
		if (IsKeyPressed(KEY_U))
		{
			RemoveSoftbody();
		}
	}

	void RigidbodiesScene::RemoveSoftbody()
	{
		if (!hangingSoftbody.IsValid())
		{
			printf("[%s] The softbody is already removed\n", GetSceneName().c_str());
			return;
		}

		// Removing a body also removes the joints attached to it.
		physicsWorld->Remove(hangingSoftbody.GetHandle());
		hangingSoftbody = {};

		// The joint to the softbody no longer exists and can't be restored: stop tracking it.
		for (int i = (int)drawnJoints.size() - 1; i >= 0; i--)
		{
			if (drawnJoints[i].target == DrawnJoint::Target::Softbody)
			{
				drawnJoints.erase(drawnJoints.begin() + i);
			}
		}

		printf("[%s] Removed the softbody (%d softbodies left in the active set)\n", GetSceneName().c_str(),
			(int)physicsWorld->softbodies.GetActiveSet().Size());
	}

	void RigidbodiesScene::ApplyRandomImpulses()
	{
		for (int i = 0; i < spawnedBodies.size(); i++)
		{
			const RigidbodyRef body = physicsWorld->GetReference(spawnedBodies[i].handle);
			if (!body.IsValid())
				continue;

			// Scaled by the mass, so every body gets a similar change in speed.
			const Math::Vector3 impulse = body.GetMass() * RandomVector(kImpulseSpeed);

			switch (impulseMode)
			{
			case 0:
				body.ApplyLinearImpulse(impulse);
				break;

			case 1:
				body.ApplyAngularImpulse(RandomVector(kAngularImpulse));
				break;

			case 2:
				// A random point near the body, given in its local frame.
				body.ApplyImpulseAtPoint(impulse, body.GetPose().LocalToWorld(RandomVector(0.5f)));
				break;
			}
		}

		printf("[%s] Applied random impulses: %s\n", GetSceneName().c_str(), kImpulseModeNames[impulseMode]);

		// The next press tests the next impulse function.
		impulseMode = (impulseMode + 1) % 3;
	}

	void RigidbodiesScene::DrawBody(const SpawnedBody& body) const
	{
		const Math::Pose pose = physicsWorld->GetReference(body.handle).GetPose();

		// Rotation as an axis and an angle, which is what rlRotatef expects.
		const Math::Quaternion& q = pose.rotation;
		const float w = q.w > 1.0f ? 1.0f : (q.w < -1.0f ? -1.0f : q.w);
		const float angle = 2.0f * acosf(w);
		const float s = sqrtf(1.0f - w * w);

		// Everything drawn between push and pop is placed at the body's pose.
		rlPushMatrix();
		rlTranslatef(pose.position.x, pose.position.y, pose.position.z);
		if (s > 1e-4f)
		{
			rlRotatef(angle * RAD2DEG, q.x / s, q.y / s, q.z / s);
		}

		const ::Vector3 origin = { 0.0f, 0.0f, 0.0f };

		switch (body.shape)
		{
		case ShapeType::Box:
			DrawCubeWires(origin, body.size.x, body.size.y, body.size.z, body.color);
			break;

		case ShapeType::Sphere:
			DrawSphereWires(origin, body.size.x, 8, 12, body.color);
			break;

		case ShapeType::Capsule:
			DrawCapsuleWires({ 0.0f, -0.5f * body.size.y, 0.0f }, { 0.0f, 0.5f * body.size.y, 0.0f }, body.size.x, 12, 6, body.color);
			break;

		case ShapeType::Cylinder:
			// Drawn from its base upwards, so start half the height below the center.
			DrawCylinderWires({ 0.0f, -0.5f * body.size.y, 0.0f }, body.size.x, body.size.x, body.size.y, 12, body.color);
			break;

		case ShapeType::Cone:
			// A cone's center of mass is a quarter of its height above the base.
			DrawCylinderWires({ 0.0f, -0.25f * body.size.y, 0.0f }, 0.0f, body.size.x, body.size.y, 12, body.color);
			break;
		}

		// Local axes, so the rotation is easy to follow: X red, Y green, Z blue.
		const float axisLength = 0.5f;
		DrawLine3D(origin, { axisLength, 0.0f, 0.0f }, RED);
		DrawLine3D(origin, { 0.0f, axisLength, 0.0f }, GREEN);
		DrawLine3D(origin, { 0.0f, 0.0f, axisLength }, BLUE);

		rlPopMatrix();
	}

	void RigidbodiesScene::Render(float dt)
	{
		ClearBackground(RAYWHITE);

		BeginMode3D(camera);

		// Draw rigidbodies.
		for (int i = 0; i < spawnedBodies.size(); i++)
		{
			DrawBody(spawnedBodies[i]);
		}

		// Draw the softbody hanging from the chain.
		if (hangingSoftbody.IsValid())
		{
			SceneBase::DrawSoftbodyWireframe(hangingSoftbody);
		}

		// Draw joints: a line from the anchor on the rigidbody to what it is linked to.
		for (int i = 0; i < drawnJoints.size(); i++)
		{
			const DrawnJoint& joint = drawnJoints[i];

			// The world anchor stays visible, also when its joint is broken.
			if (joint.target == DrawnJoint::Target::World)
			{
				DrawSphere(ToRaylib(joint.targetPoint), 0.08f, BLACK);
			}

			// A broken joint has no line.
			if (joint.broken)
				continue;

			const Math::Vector3 start = physicsWorld->GetReference(joint.body).GetPose().LocalToWorld(joint.anchor);
			Math::Vector3 end = joint.targetPoint;

			if (joint.target == DrawnJoint::Target::Rigidbody)
			{
				end = physicsWorld->GetReference(joint.targetBody).GetPose().LocalToWorld(joint.targetPoint);
			}
			else
			{
				if (!hangingSoftbody.IsValid())
					continue;

				end = hangingSoftbody.GetInternalParticlePositions()[joint.targetParticle];
			}

			DrawLine3D(ToRaylib(start), ToRaylib(end), BLACK);
		}

		DrawGrid(200, 1.0f);

		EndMode3D();
	}

	void RigidbodiesScene::RenderGUI(float dt)
	{
		Quanta::Sandbox::GUIUtilities::VerticalLayout layout = Quanta::Sandbox::GUIUtilities::VerticalLayout(10, 50, { 5.0f, 5.0f, 5.0f, 5.0f }, 360, 5, 100);
		layout.rowHeight = 20.0f;

		GUIUtilities::GUIElements::GuiSliderBarInt(layout, "Substeps", &physicsWorld->options.solverSubsteps, 0, 32);

		GUIUtilities::GUIElements::GuiVector3(layout, "Gravity", reinterpret_cast<::Vector3*>(&physicsWorld->options.gravity));

		layout.Space(10.0f);

		if (GUIUtilities::GUIElements::GuiButton(layout, paused ? "Simulate" : "Pause"))
		{
			this->paused = !this->paused;
		}

		GuiLabel(layout.Next(), TextFormat("SpaceBar: random impulse (%s)", kImpulseModeNames[impulseMode]));
		GuiLabel(layout.Next(), TextFormat("C: break a joint, G: restore (%d of %d intact)", IntactJointCount(), (int)drawnJoints.size()));
		GuiLabel(layout.Next(), hangingSoftbody.IsValid() ? "U: remove the softbody" : "U: softbody removed");

		layout.Space(10.0f);

		if (GUIUtilities::GUIElements::GuiButton(layout, "Reset"))
		{
			this->paused = true;
			this->Unload();
			this->Load();
		}

		// Outline box
		GuiGroupBox(layout.GetLayoutRect(), "Solver Properties");
	}
}
