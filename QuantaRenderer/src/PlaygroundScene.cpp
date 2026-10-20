#include "PlaygroundScene.h"
#include <stdio.h>
#include <cmath>
#include <cfloat>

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
		// Speed of the probe while a key is held, in meters per second.
		constexpr float kProbeSpeed = 4.0f;

		// Bodies that fall below this height have left the floor, and are removed.
		constexpr float kFallenHeight = -10.0f;

		// The floor: its top is at height 0.
		const Math::Vector3 kFloorExtents(30.0f, 0.5f, 20.0f);

		// Ramps are thin boxes.
		constexpr float kRampHalfThickness = 0.15f;

		// Colors of the bounds: in a pair with another collider, static, or neither.
		const Color kPairBoundsColor = RED;
		const Color kStaticBoundsColor = GRAY;
		const Color kFreeBoundsColor = DARKGREEN;

		// Contacts: the points on the two surfaces, the line between them and the normal.
		const Color kContactPointColor = MAGENTA;
		const Color kContactDepthColor = RED;
		const Color kContactNormalColor = DARKBLUE;
		constexpr float kContactNormalLength = 0.4f;

		const Color kJointColor = BLACK;

		// The colors of the materials, so a lane's ramp and box look alike.
		const Color kDefaultColor = ORANGE;
		const Color kIceColor = SKYBLUE;
		const Color kRubberColor = BROWN;
		const Color kStaticColor = { 150, 150, 160, 255 };

		::Vector3 ToRaylib(const Math::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}

		Math::Vector3 FromRaylib(const ::Vector3& v)
		{
			return Math::Vector3(v.x, v.y, v.z);
		}

		// Drawn around the origin: the caller places it with the rlgl matrix.
		void DrawShapeSolid(const Sphere& sphere, Color color)
		{
			DrawSphereEx({ 0.0f, 0.0f, 0.0f }, sphere.radius, 10, 14, color);
		}

		void DrawShapeSolid(const Box& box, Color color)
		{
			DrawCube({ 0.0f, 0.0f, 0.0f }, 2.0f * box.extents.x, 2.0f * box.extents.y, 2.0f * box.extents.z, color);
		}

		void DrawShapeSolid(const Capsule& capsule, Color color)
		{
			// A capsule without a cylindrical part is a sphere, and can't be drawn from two identical end points.
			if (capsule.halfHeight < 1e-4f)
			{
				DrawSphereEx({ 0.0f, 0.0f, 0.0f }, capsule.radius, 10, 14, color);
				return;
			}

			DrawCapsule({ 0.0f, -capsule.halfHeight, 0.0f }, { 0.0f, capsule.halfHeight, 0.0f }, capsule.radius, 12, 6, color);
		}

		void DrawShapeWires(const Sphere& sphere, Color color)
		{
			DrawSphereWires({ 0.0f, 0.0f, 0.0f }, sphere.radius, 6, 10, color);
		}

		void DrawShapeWires(const Box& box, Color color)
		{
			DrawCubeWires({ 0.0f, 0.0f, 0.0f }, 2.0f * box.extents.x, 2.0f * box.extents.y, 2.0f * box.extents.z, color);
		}

		void DrawShapeWires(const Capsule& capsule, Color color)
		{
			if (capsule.halfHeight < 1e-4f)
			{
				DrawSphereWires({ 0.0f, 0.0f, 0.0f }, capsule.radius, 6, 10, color);
				return;
			}

			DrawCapsuleWires({ 0.0f, -capsule.halfHeight, 0.0f }, { 0.0f, capsule.halfHeight, 0.0f }, capsule.radius, 12, 4, color);
		}

		// Everything drawn until the matching rlPopMatrix() is placed at the pose.
		void PushPose(const Math::Pose& pose)
		{
			// Rotation as an axis and an angle, which is what rlRotatef expects.
			const Math::Quaternion& q = pose.rotation;
			const float w = q.w > 1.0f ? 1.0f : (q.w < -1.0f ? -1.0f : q.w);
			const float angle = 2.0f * acosf(w);
			const float s = sqrtf(1.0f - w * w);

			rlPushMatrix();
			rlTranslatef(pose.position.x, pose.position.y, pose.position.z);
			if (s > 1e-4f)
			{
				rlRotatef(angle * RAD2DEG, q.x / s, q.y / s, q.z / s);
			}
		}

		// Sets the flag at 'index', growing the list when needed.
		void SetFlag(std::vector<bool>& flags, int index)
		{
			if (index < 0)
				return;

			if (index >= (int)flags.size())
				flags.resize(index + 1, false);

			flags[index] = true;
		}

		bool GetFlag(const std::vector<bool>& flags, int index)
		{
			return index >= 0 && index < (int)flags.size() && flags[index];
		}
	}

	PlaygroundScene::PlaygroundScene()
		: SceneBase()
	{}

	PlaygroundScene::~PlaygroundScene()
	{
		if (isLoaded)
		{
			Unload();
		}
	}

	std::string PlaygroundScene::GetSceneName() const
	{
		return "Playground";
	}

	void PlaygroundScene::Load()
	{
		printf("[%s] Loading Scene...\n", GetSceneName().c_str());

		SceneBase::Load();

		// Setup camera object
		this->camera = {};
		this->camera.up = { 0.0f, 1.0f, 0.0f };
		this->camera.target = { 0.0f, 1.0f, 0.0f };
		this->camera.fovy = 45.0f;
		this->camera.projection = CAMERA_PERSPECTIVE;

		radius = 38.0f;
		alpha = 0.0f;
		beta = 0.65f;
		paused = true;

		// Load physics
		physicsWorld = new PhysicsWorld();

		physicsWorld->options.gravity = Math::Vector3(0.0f, -9.81f, 0.0f);
		physicsWorld->options.worldBounds.min = Math::Vector3(-50.0f, -50.0f, -50.0f);
		physicsWorld->options.worldBounds.max = Math::Vector3(50.0f, 50.0f, 50.0f);

		CreateMaterials();

		worldColliders = {};
		contactViews = {};
		bodyInContact = {};
		colliderInPair = {};

		AddFloor();
		AddProbe();

		// The exhibits: where each stands, and what it shows. Nothing is spawned until its key is pressed.
		for (int i = 0; i < kExhibitCount; i++)
		{
			exhibits[i] = Exhibit{};
		}

		exhibits[kRampAngles] = { "Ramp angles", "Same material, 10, 25 and 40 degrees: the boxes hold until the slope passes atan(static friction) = 31 deg", Math::Vector3(-8.0f, 0.0f, -12.0f) };
		exhibits[kRampMaterials] = { "Ramp materials", "35 degree ramps of ice, the default material and rubber: ice slides fast, default slides slowly, rubber holds. Ice flies off the floor", Math::Vector3(-22.0f, 0.0f, -12.0f) };
		exhibits[kBounce] = { "Bounce", "Balls dropped from 5 m with restitution 0, 0.5 and 0.9", Math::Vector3(4.0f, 0.0f, -12.0f) };
		exhibits[kRolling] = { "Rolling", "Balls rolling at 4 m/s with rolling resistance 0, 0.03 and 0.15", Math::Vector3(-14.0f, 0.0f, 14.0f) };
		exhibits[kTowers] = { "Tower and wall", "A tower of 8 boxes and a wall of bricks: push them with the probe", Math::Vector3(-19.0f, 0.0f, 4.0f) };
		exhibits[kPyramids] = { "Pyramids", "A flat pyramid of 21 boxes and a square one of 30", Math::Vector3(-6.0f, 0.0f, 4.0f) };
		exhibits[kChains] = { "Chain and bridge", "A chain with a wrecking ball swinging into a stack, and a rope bridge loaded with boxes", Math::Vector3(9.0f, 0.0f, 4.0f) };
		exhibits[kDominoes] = { "Dominoes", "A row of 16 dominoes, the first one tipped over", Math::Vector3(17.0f, 0.0f, -12.0f) };
	}

	void PlaygroundScene::Unload()
	{
		printf("[%s] Unloading Scene...\n", GetSceneName().c_str());

		SceneBase::Unload();

		// The handles belong to the world that is about to be deleted.
		for (int i = 0; i < kExhibitCount; i++)
		{
			exhibits[i] = Exhibit{};
		}

		worldColliders = {};
		contactViews = {};
		bodyInContact = {};
		colliderInPair = {};

		if (physicsWorld != nullptr)
		{
			delete physicsWorld;
			physicsWorld = nullptr;
		}
	}

	void PlaygroundScene::Start()
	{
		printf("[%s] Scene Start\n", GetSceneName().c_str());
	}

	// ------ Building -------

	void PlaygroundScene::CreateMaterials()
	{
		// Arguments: static friction, kinetic friction, restitution, rolling resistance.
		iceMaterial = physicsWorld->Add(SurfaceMaterialDescription(0.05f, 0.03f, 0.0f, 0.0f));
		rubberMaterial = physicsWorld->Add(SurfaceMaterialDescription(1.0f, 0.9f, 0.0f, 0.0f));
		bouncyMaterial = physicsWorld->Add(SurfaceMaterialDescription(0.6f, 0.5f, 0.5f, 0.0f));
		superBallMaterial = physicsWorld->Add(SurfaceMaterialDescription(0.6f, 0.5f, 0.9f, 0.0f));
		lowRollingMaterial = physicsWorld->Add(SurfaceMaterialDescription(0.6f, 0.5f, 0.0f, 0.03f));
		highRollingMaterial = physicsWorld->Add(SurfaceMaterialDescription(0.6f, 0.5f, 0.0f, 0.15f));
	}

	void PlaygroundScene::AddStaticCollider(std::vector<SceneCollider>& into, const AnyShape& shape, const Math::Pose& worldPose, SurfaceMaterialHandle material, Color color)
	{
		const ShapeHandle shapeHandle = std::visit([&](const auto& s) { return physicsWorld->Add(s); }, shape);
		const ColliderHandle handle = physicsWorld->Add(RigidColliderDescription(shapeHandle, worldPose, material));

		into.push_back(SceneCollider{ handle, shapeHandle, shape, color, true, RigidbodyHandle(0) });
	}

	RigidbodyHandle PlaygroundScene::SpawnBody(Exhibit& exhibit, const AnyShape& shape, float mass, const Math::Pose& pose, SurfaceMaterialHandle material, Color color)
	{
		const Math::Vector3 unitInertia = std::visit([](const auto& s) { return s.ComputeUnitInertiaTensor(); }, shape);

		RigidbodyDescription desc = {};
		desc.SetMass(mass);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(mass * unitInertia, Math::Quaternion::Identity());

		const RigidbodyHandle body = physicsWorld->Add(desc, pose);

		// The shape is centered on the body.
		const ShapeHandle shapeHandle = std::visit([&](const auto& s) { return physicsWorld->Add(s); }, shape);
		const ColliderHandle handle = physicsWorld->Add(RigidColliderDescription(body, shapeHandle, Math::Pose::Identity(), material));

		exhibit.bodies.push_back(body);
		exhibit.bodyColliders.push_back(SceneCollider{ handle, shapeHandle, shape, color, false, body });

		return body;
	}

	void PlaygroundScene::AddLink(Exhibit& exhibit, RigidbodyHandle bodyA, const Math::Vector3& anchorA, RigidbodyHandle bodyB, const Math::Vector3& anchorB, float length)
	{
		physicsWorld->Add(LinkJointDescription(bodyA, anchorA, bodyB, anchorB, length));
		exhibit.joints.push_back(SceneJoint{ bodyA, anchorA, false, bodyB, anchorB });
	}

	void PlaygroundScene::AddWorldLink(Exhibit& exhibit, RigidbodyHandle body, const Math::Vector3& anchor, const Math::Vector3& worldAnchor, float length)
	{
		physicsWorld->Add(LinkJointDescription(body, anchor, worldAnchor, length));
		exhibit.joints.push_back(SceneJoint{ body, anchor, true, RigidbodyHandle(0), worldAnchor });
	}

	Math::Pose PlaygroundScene::AddRamp(Exhibit& exhibit, const Math::Vector3& center, float angle, float halfLength, float halfWidth, SurfaceMaterialHandle material, Color color)
	{
		// Tilted around Z: the +X end is the high one. Raised so the low end's bottom corner is just above the floor.
		const float radians = angle * DEG2RAD;
		const float height = halfLength * sinf(radians) + kRampHalfThickness * cosf(radians) + 0.02f;

		const Math::Pose pose(Math::Vector3(center.x, height, center.z), Math::Quaternion::Euler(0.0f, 0.0f, angle));
		AddStaticCollider(exhibit.staticColliders, Box(Math::Vector3(halfLength, kRampHalfThickness, halfWidth)), pose, material, color);

		return pose;
	}

	Math::Pose PlaygroundScene::PoseOnRamp(const Math::Pose& ramp, float rampHalfThickness, float boxHalfHeight, float along) const
	{
		// Up from the ramp's surface, and up the slope.
		const Math::Vector3 up = ramp.rotation.Rotate(Math::Vector3(0.0f, 1.0f, 0.0f));
		const Math::Vector3 uphill = ramp.rotation.Rotate(Math::Vector3(1.0f, 0.0f, 0.0f));

		// A centimetre above the surface, so it settles onto it instead of starting inside it.
		const Math::Vector3 position = ramp.position + (rampHalfThickness + boxHalfHeight + 0.01f) * up + along * uphill;

		return Math::Pose(position, ramp.rotation);
	}

	void PlaygroundScene::AddFloor()
	{
		AddStaticCollider(worldColliders, Box(kFloorExtents),
			Math::Pose(Math::Vector3(0.0f, -kFloorExtents.y, 0.0f), Math::Quaternion::Identity()), 0, LIGHTGRAY);
	}

	void PlaygroundScene::AddProbe()
	{
		// Kinematic: gravity and contacts don't move it, only the velocity the keys give it. Whatever it touches is pushed away.
		const Sphere sphere{ 0.6f };

		RigidbodyDescription desc = {};
		desc.SetMass(1.0f);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(sphere.ComputeUnitInertiaTensor(), Math::Quaternion::Identity());
		desc.SetKinematic(true);

		// Starts above the floor, in front of the exhibits.
		probeBody = physicsWorld->Add(desc, Math::Pose(Math::Vector3(0.0f, 1.0f, 9.0f), Math::Quaternion::Identity()));

		const ShapeHandle shapeHandle = physicsWorld->Add(sphere);
		const ColliderHandle handle = physicsWorld->Add(RigidColliderDescription(probeBody, shapeHandle, Math::Pose::Identity()));

		worldColliders.push_back(SceneCollider{ handle, shapeHandle, sphere, DARKGRAY, false, probeBody });
	}

	void PlaygroundScene::MoveProbe()
	{
		// Along the world axes: X with left and right, Z with up and down, Y with page up and page down.
		Math::Vector3 direction = Math::Vector3::Zero();

		if (IsKeyDown(KEY_RIGHT)) direction.x += 1.0f;
		if (IsKeyDown(KEY_LEFT)) direction.x -= 1.0f;
		if (IsKeyDown(KEY_DOWN)) direction.z += 1.0f;
		if (IsKeyDown(KEY_UP)) direction.z -= 1.0f;
		if (IsKeyDown(KEY_PAGE_UP)) direction.y += 1.0f;
		if (IsKeyDown(KEY_PAGE_DOWN)) direction.y -= 1.0f;

		// The solver moves the body, so the probe only moves while the simulation runs.
		physicsWorld->GetReference(probeBody).SetLinearVelocity(kProbeSpeed * direction);
	}

	// ------ Exhibits -------

	void PlaygroundScene::SpawnRampAngles(Exhibit& exhibit)
	{
		const float angles[3] = { 10.0f, 25.0f, 40.0f };
		const float halfBox = 0.4f;

		for (int i = 0; i < 3; i++)
		{
			const Math::Vector3 center = exhibit.spot + Math::Vector3(0.0f, 0.0f, (i - 1) * 3.5f);
			const Math::Pose ramp = AddRamp(exhibit, center, angles[i], 3.0f, 1.2f, 0, kStaticColor);

			SpawnBody(exhibit, Box(Math::Vector3(halfBox, halfBox, halfBox)), 1.0f, PoseOnRamp(ramp, kRampHalfThickness, halfBox, 1.8f), 0, kDefaultColor);

			exhibit.labels.push_back({ ramp.position + Math::Vector3(3.5f, 1.0f, 0.0f), TextFormat("%.0f deg", angles[i]) });
		}
	}

	void PlaygroundScene::SpawnRampMaterials(Exhibit& exhibit)
	{
		// The ramp and the box of a lane share their material, so the lane shows that material's own friction.
		const SurfaceMaterialHandle materials[3] = { iceMaterial, 0, rubberMaterial };
		const Color colors[3] = { kIceColor, kDefaultColor, kRubberColor };
		const char* names[3] = { "ice", "default", "rubber" };
		const float halfBox = 0.4f;

		for (int i = 0; i < 3; i++)
		{
			const Math::Vector3 center = exhibit.spot + Math::Vector3(0.0f, 0.0f, (i - 1) * 3.5f);
			const Math::Pose ramp = AddRamp(exhibit, center, 35.0f, 3.0f, 1.2f, materials[i], Fade(colors[i], 0.6f));

			SpawnBody(exhibit, Box(Math::Vector3(halfBox, halfBox, halfBox)), 1.0f, PoseOnRamp(ramp, kRampHalfThickness, halfBox, 1.8f), materials[i], colors[i]);

			exhibit.labels.push_back({ ramp.position + Math::Vector3(3.5f, 1.5f, 0.0f), names[i] });
		}
	}

	void PlaygroundScene::SpawnBounce(Exhibit& exhibit)
	{
		// The floor has no restitution, and the higher of the two is used, so each ball shows its own.
		const SurfaceMaterialHandle materials[3] = { 0, bouncyMaterial, superBallMaterial };
		const Color colors[3] = { kDefaultColor, LIME, VIOLET };
		const char* names[3] = { "0", "0.5", "0.9" };

		for (int i = 0; i < 3; i++)
		{
			const Math::Vector3 position = exhibit.spot + Math::Vector3((i - 1) * 2.0f, 5.0f, 0.0f);
			SpawnBody(exhibit, Sphere{ 0.4f }, 1.0f, Math::Pose(position, Math::Quaternion::Identity()), materials[i], colors[i]);

			exhibit.labels.push_back({ Math::Vector3(position.x, 0.2f, position.z + 1.0f), names[i] });
		}
	}

	void PlaygroundScene::SpawnRolling(Exhibit& exhibit)
	{
		// The floor has no rolling resistance, and the higher of the two is used, so each ball shows its own.
		const SurfaceMaterialHandle materials[3] = { 0, lowRollingMaterial, highRollingMaterial };
		const Color colors[3] = { kDefaultColor, GOLD, MAROON };
		const char* names[3] = { "0", "0.03", "0.15" };

		const float ballRadius = 0.35f;
		const float speed = 4.0f;

		for (int i = 0; i < 3; i++)
		{
			// Each ball starts at the -X end of its lane, already rolling towards +X without slipping.
			const Math::Vector3 position(-26.0f, ballRadius + 0.005f, exhibit.spot.z + (i - 1) * 2.5f);
			const RigidbodyHandle ball = SpawnBody(exhibit, Sphere{ ballRadius }, 1.0f, Math::Pose(position, Math::Quaternion::Identity()), materials[i], colors[i]);

			const RigidbodyRef ref = physicsWorld->GetReference(ball);
			ref.SetLinearVelocity(Math::Vector3(speed, 0.0f, 0.0f));
			ref.SetAngularVelocity(Math::Vector3(0.0f, 0.0f, -speed / ballRadius));

			exhibit.labels.push_back({ Math::Vector3(-27.5f, 0.5f, position.z), names[i] });
		}
	}

	void PlaygroundScene::SpawnTowers(Exhibit& exhibit)
	{
		// A tower of boxes, a hair apart so they settle onto each other.
		const float half = 0.5f;
		const Math::Vector3 towerBase = exhibit.spot + Math::Vector3(-4.0f, 0.0f, 0.0f);

		for (int i = 0; i < 8; i++)
		{
			const Math::Vector3 position = towerBase + Math::Vector3(0.0f, half + i * (2.0f * half + 0.005f), 0.0f);
			SpawnBody(exhibit, Box(Math::Vector3(half, half, half)), 1.0f, Math::Pose(position, Math::Quaternion::Identity()), 0, (i % 2 == 0) ? kDefaultColor : GOLD);
		}

		exhibit.labels.push_back({ towerBase + Math::Vector3(0.0f, 9.0f, 0.0f), "tower" });

		// A wall of bricks, every other row shifted by half a brick.
		const Math::Vector3 brick(0.5f, 0.25f, 0.25f);
		const Math::Vector3 wallBase = exhibit.spot + Math::Vector3(1.0f, 0.0f, 0.0f);

		for (int row = 0; row < 6; row++)
		{
			const bool shifted = row % 2 == 1;
			const int count = shifted ? 5 : 6;

			for (int i = 0; i < count; i++)
			{
				const float x = (i - 2.5f) * (2.0f * brick.x + 0.01f) + (shifted ? brick.x : 0.0f);
				const Math::Vector3 position = wallBase + Math::Vector3(x, brick.y + row * (2.0f * brick.y + 0.005f), 0.0f);

				SpawnBody(exhibit, Box(brick), 1.0f, Math::Pose(position, Math::Quaternion::Identity()), 0, ((row + i) % 2 == 0) ? MAROON : RED);
			}
		}

		exhibit.labels.push_back({ wallBase + Math::Vector3(0.0f, 4.0f, 0.0f), "wall" });
	}

	void PlaygroundScene::SpawnPyramids(Exhibit& exhibit)
	{
		const float half = 0.4f;
		const float spacing = 2.0f * half + 0.02f;

		// A flat pyramid: 6 boxes at the bottom, one less in every row above.
		const Math::Vector3 flatBase = exhibit.spot + Math::Vector3(0.0f, 0.0f, -2.0f);
		for (int row = 0; row < 6; row++)
		{
			const int count = 6 - row;
			for (int i = 0; i < count; i++)
			{
				const float x = (i - 0.5f * (count - 1)) * spacing;
				const Math::Vector3 position = flatBase + Math::Vector3(x, half + row * (2.0f * half + 0.005f), 0.0f);

				SpawnBody(exhibit, Box(Math::Vector3(half, half, half)), 1.0f, Math::Pose(position, Math::Quaternion::Identity()), 0, (row % 2 == 0) ? kDefaultColor : GOLD);
			}
		}

		// A square pyramid: 4 x 4 at the bottom, then 3 x 3, 2 x 2 and 1.
		const Math::Vector3 squareBase = exhibit.spot + Math::Vector3(0.0f, 0.0f, 3.0f);
		for (int layer = 0; layer < 4; layer++)
		{
			const int count = 4 - layer;
			for (int i = 0; i < count; i++)
			{
				for (int j = 0; j < count; j++)
				{
					const float x = (i - 0.5f * (count - 1)) * spacing;
					const float z = (j - 0.5f * (count - 1)) * spacing;
					const Math::Vector3 position = squareBase + Math::Vector3(x, half + layer * (2.0f * half + 0.005f), z);

					SpawnBody(exhibit, Box(Math::Vector3(half, half, half)), 1.0f, Math::Pose(position, Math::Quaternion::Identity()), 0, (layer % 2 == 0) ? SKYBLUE : BLUE);
				}
			}
		}
	}

	void PlaygroundScene::SpawnChains(Exhibit& exhibit)
	{
		// ---- A chain of capsules with a heavy ball at its end, starting level so it swings down ----
		// The links are joined at the centers of their end spheres, a little more than two radii apart,
		// so neighbouring links can never overlap there whatever the angle between them.
		const Math::Vector3 anchor = exhibit.spot + Math::Vector3(-5.0f, 10.0f, -2.0f);
		const Capsule link(0.12f, 0.5f);
		const float jointLength = 2.0f * link.radius + 0.06f;
		const int linkCount = 8;

		// Lying along +X: the capsule's local +Y axis points to +X.
		const Math::Quaternion level = Math::Quaternion::Euler(0.0f, 0.0f, -90.0f);
		const Math::Vector3 back(0.0f, -link.halfHeight, 0.0f);
		const Math::Vector3 front(0.0f, link.halfHeight, 0.0f);

		RigidbodyHandle previous = RigidbodyHandle(0);
		float x = anchor.x + jointLength + link.halfHeight;

		for (int i = 0; i < linkCount; i++)
		{
			const RigidbodyHandle body = SpawnBody(exhibit, link, 0.5f, Math::Pose(Math::Vector3(x, anchor.y, anchor.z), level), 0, (i % 2 == 0) ? DARKGRAY : GRAY);

			if (i == 0)
				AddWorldLink(exhibit, body, back, anchor, jointLength);
			else
				AddLink(exhibit, previous, front, body, back, jointLength);

			previous = body;
			x += 2.0f * link.halfHeight + jointLength;
		}

		// The wrecking ball, joined to the last link's front sphere.
		const Sphere ball{ 0.45f };
		const float ballJointLength = link.radius + ball.radius + 0.06f;
		x += ballJointLength - jointLength - link.halfHeight;

		const RigidbodyHandle wreckingBall = SpawnBody(exhibit, ball, 4.0f, Math::Pose(Math::Vector3(x, anchor.y, anchor.z), Math::Quaternion::Identity()), 0, BLACK);
		AddLink(exhibit, previous, front, wreckingBall, Math::Vector3::Zero(), ballJointLength);

		// A stack under the anchor, in the ball's way.
		const float half = 0.4f;
		for (int i = 0; i < 4; i++)
		{
			const Math::Vector3 position(anchor.x, half + i * (2.0f * half + 0.005f), anchor.z);
			SpawnBody(exhibit, Box(Math::Vector3(half, half, half)), 1.0f, Math::Pose(position, Math::Quaternion::Identity()), 0, kDefaultColor);
		}

		exhibit.labels.push_back({ anchor + Math::Vector3(0.0f, 0.8f, 0.0f), "chain" });

		// ---- A rope bridge: planks joined at their corners, with some slack, between two pairs of posts ----
		const Math::Vector3 plank(0.35f, 0.06f, 0.9f);
		const float bridgeHeight = 3.0f;
		const float gap = 0.15f;            // Between neighbouring planks when straight
		const float ropeLength = 0.17f;     // Longer than the gap, so the bridge sags
		const int plankCount = 12;
		const float cornerZ = 0.7f;

		const Math::Vector3 start = exhibit.spot + Math::Vector3(-3.0f, bridgeHeight, 4.0f);

		// The world points the two end planks hang from, and the posts that hold them.
		const Math::Vector3 startAnchor = start + Math::Vector3(-plank.x - gap, 0.0f, 0.0f);
		const Math::Vector3 endAnchor = start + Math::Vector3((plankCount - 1) * (2.0f * plank.x + gap) + plank.x + gap, 0.0f, 0.0f);

		const Box post(Math::Vector3(0.15f, 0.5f * (bridgeHeight + 0.5f), 0.15f));
		for (int side = -1; side <= 1; side += 2)
		{
			AddStaticCollider(exhibit.staticColliders, post, Math::Pose(Math::Vector3(startAnchor.x - 0.3f, post.extents.y, start.z + side * (cornerZ + 0.4f)), Math::Quaternion::Identity()), 0, kStaticColor);
			AddStaticCollider(exhibit.staticColliders, post, Math::Pose(Math::Vector3(endAnchor.x + 0.3f, post.extents.y, start.z + side * (cornerZ + 0.4f)), Math::Quaternion::Identity()), 0, kStaticColor);
		}

		previous = RigidbodyHandle(0);
		for (int i = 0; i < plankCount; i++)
		{
			const Math::Vector3 position = start + Math::Vector3(i * (2.0f * plank.x + gap), 0.0f, 0.0f);
			const RigidbodyHandle body = SpawnBody(exhibit, Box(plank), 0.5f, Math::Pose(position, Math::Quaternion::Identity()), 0, (i % 2 == 0) ? BEIGE : BROWN);

			for (int side = -1; side <= 1; side += 2)
			{
				const Math::Vector3 backCorner(-plank.x, 0.0f, side * cornerZ);
				const Math::Vector3 frontCorner(plank.x, 0.0f, side * cornerZ);

				if (i == 0)
					AddWorldLink(exhibit, body, backCorner, startAnchor + Math::Vector3(0.0f, 0.0f, side * cornerZ), ropeLength);
				else
					AddLink(exhibit, previous, frontCorner, body, backCorner, ropeLength);

				if (i == plankCount - 1)
					AddWorldLink(exhibit, body, frontCorner, endAnchor + Math::Vector3(0.0f, 0.0f, side * cornerZ), ropeLength);
			}

			previous = body;
		}

		// Some boxes dropped onto the bridge.
		for (int i = 0; i < 3; i++)
		{
			const Math::Vector3 position = start + Math::Vector3(2.0f + i * 2.0f, 2.0f + i * 0.5f, (i - 1) * 0.3f);
			SpawnBody(exhibit, Box(Math::Vector3(0.3f, 0.3f, 0.3f)), 1.0f, Math::Pose(position, Math::Quaternion::Identity()), 0, kDefaultColor);
		}

		exhibit.labels.push_back({ start + Math::Vector3(4.0f, 1.5f, 0.0f), "bridge" });
	}

	void PlaygroundScene::SpawnDominoes(Exhibit& exhibit)
	{
		const Math::Vector3 domino(0.1f, 0.6f, 0.3f);
		const float spacing = 0.7f;
		const int count = 16;

		const float startX = exhibit.spot.x - 0.5f * (count - 1) * spacing;

		for (int i = 0; i < count; i++)
		{
			Math::Vector3 position(startX + i * spacing, domino.y + 0.005f, exhibit.spot.z);
			Math::Quaternion rotation = Math::Quaternion::Identity();

			// The first one leans towards the others, raised so it doesn't start inside the floor.
			if (i == 0)
			{
				rotation = Math::Quaternion::Euler(0.0f, 0.0f, -20.0f);
				position.y += 0.1f;
			}

			SpawnBody(exhibit, Box(domino), 0.5f, Math::Pose(position, rotation), 0, (i % 2 == 0) ? DARKBLUE : BLUE);
		}
	}

	void PlaygroundScene::SpawnExhibit(int index)
	{
		RemoveExhibit(index);

		Exhibit& exhibit = exhibits[index];

		switch (index)
		{
		case kRampAngles: SpawnRampAngles(exhibit); break;
		case kRampMaterials: SpawnRampMaterials(exhibit); break;
		case kBounce: SpawnBounce(exhibit); break;
		case kRolling: SpawnRolling(exhibit); break;
		case kTowers: SpawnTowers(exhibit); break;
		case kPyramids: SpawnPyramids(exhibit); break;
		case kChains: SpawnChains(exhibit); break;
		case kDominoes: SpawnDominoes(exhibit); break;
		default: return;
		}

		exhibit.spawned = true;

		printf("[%s] Spawned %s: %d bodies, %d joints\n", GetSceneName().c_str(), exhibit.name.c_str(), (int)exhibit.bodies.size(), (int)exhibit.joints.size());
	}

	void PlaygroundScene::RemoveBody(Exhibit& exhibit, RigidbodyHandle body)
	{
		// Removing a body also removes its colliders and joints, but not the shapes the colliders used.
		physicsWorld->Remove(body);

		for (int i = (int)exhibit.bodyColliders.size() - 1; i >= 0; i--)
		{
			if (exhibit.bodyColliders[i].body == body)
			{
				physicsWorld->Remove(exhibit.bodyColliders[i].shapeHandle);
				exhibit.bodyColliders.erase(exhibit.bodyColliders.begin() + i);
			}
		}

		// The scene's copies of the joints the world just removed.
		for (int i = (int)exhibit.joints.size() - 1; i >= 0; i--)
		{
			const SceneJoint& joint = exhibit.joints[i];
			if (joint.bodyA == body || (!joint.toWorld && joint.bodyB == body))
			{
				exhibit.joints.erase(exhibit.joints.begin() + i);
			}
		}

		for (int i = (int)exhibit.bodies.size() - 1; i >= 0; i--)
		{
			if (exhibit.bodies[i] == body)
			{
				exhibit.bodies.erase(exhibit.bodies.begin() + i);
			}
		}
	}

	void PlaygroundScene::RemoveExhibit(int index)
	{
		Exhibit& exhibit = exhibits[index];

		while (!exhibit.bodies.empty())
		{
			RemoveBody(exhibit, exhibit.bodies.back());
		}

		for (const SceneCollider& collider : exhibit.staticColliders)
		{
			physicsWorld->Remove(collider.handle);
			physicsWorld->Remove(collider.shapeHandle);
		}

		exhibit.staticColliders.clear();
		exhibit.joints.clear();
		exhibit.labels.clear();
		exhibit.spawned = false;
	}

	void PlaygroundScene::RemoveAllExhibits()
	{
		for (int i = 0; i < kExhibitCount; i++)
		{
			RemoveExhibit(i);
		}
	}

	void PlaygroundScene::RemoveFallenBodies()
	{
		for (Exhibit& exhibit : exhibits)
		{
			for (int i = (int)exhibit.bodies.size() - 1; i >= 0; i--)
			{
				const RigidbodyHandle body = exhibit.bodies[i];

				if (physicsWorld->GetReference(body).GetPose().position.y < kFallenHeight)
				{
					RemoveBody(exhibit, body);
				}
			}
		}
	}

	int PlaygroundScene::CountBodies() const
	{
		int count = 0;
		for (const Exhibit& exhibit : exhibits)
		{
			count += (int)exhibit.bodies.size();
		}

		return count;
	}

	// ------ Reading the world -------

	void PlaygroundScene::UpdateContactViews()
	{
		contactViews.clear();
		bodyInContact.clear();

		for (const RigidContactManifold& contact : physicsWorld->narrowPhase.GetRigidContacts())
		{
			// A body removed since the last step: its contacts can't be placed any more.
			const bool aRemoved = contact.ownerA.GetOwnerType() == OwnerType::Rigidbody &&
				!physicsWorld->rigidbodies.RigidbodyExists(RigidbodyHandle(contact.ownerA.GetOwnerHandle()));
			const bool bRemoved = contact.ownerB.GetOwnerType() == OwnerType::Rigidbody &&
				!physicsWorld->rigidbodies.RigidbodyExists(RigidbodyHandle(contact.ownerB.GetOwnerHandle()));

			if (aRemoved || bRemoved)
				continue;

			// The points are stored in each body's mass frame, so they move with the bodies. A static collider's are in world space.
			Math::Pose massPoseA = Math::Pose::Identity();
			Math::Pose massPoseB = Math::Pose::Identity();

			if (contact.ownerA.GetOwnerType() == OwnerType::Rigidbody)
			{
				massPoseA = physicsWorld->GetReference(RigidbodyHandle(contact.ownerA.GetOwnerHandle())).GetRigidbodyPose();
				SetFlag(bodyInContact, contact.ownerA.GetOwnerHandle());
			}

			if (contact.ownerB.GetOwnerType() == OwnerType::Rigidbody)
			{
				massPoseB = physicsWorld->GetReference(RigidbodyHandle(contact.ownerB.GetOwnerHandle())).GetRigidbodyPose();
				SetFlag(bodyInContact, contact.ownerB.GetOwnerHandle());
			}

			for (int i = 0; i < contact.pointCount; i++)
			{
				ContactView view = {};
				view.pointA = massPoseA.LocalToWorld(contact.points[i].localPointA);
				view.pointB = massPoseB.LocalToWorld(contact.points[i].localPointB);
				view.normal = contact.normal;

				contactViews.push_back(view);
			}
		}
	}

	void PlaygroundScene::UpdatePairFlags()
	{
		colliderInPair.clear();

		for (const BroadPhasePair& pair : physicsWorld->broadPhase.GetPairs())
		{
			SetFlag(colliderInPair, (int)pair.colA);
			SetFlag(colliderInPair, (int)pair.colB);
		}
	}

	// ------ Scene -------

	void PlaygroundScene::FixedUpdate(float fixedDt)
	{
		if (paused)
			return;

		physicsWorld->TimeStep(fixedDt);

		RemoveFallenBodies();
	}

	void PlaygroundScene::Update(float dt)
	{
		// Right mouse button: orbit. Wheel: zoom.
		if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT))
		{
			Vector2 mouseDelta = GetMouseDelta();
			alpha -= mouseDelta.x * sensitivity;
			beta += mouseDelta.y * sensitivity;

			// Restrict beta so the camera doesn't flip upside down
			if (beta > 1.5f) beta = 1.5f;
			if (beta < 0.05f) beta = 0.05f;
		}

		radius -= GetMouseWheelMove() * zoomSpeed;
		if (radius < 3.0f) radius = 3.0f;

		// WASD: move the point the camera looks at, along the floor, relative to where the camera faces.
		const Math::Vector3 forward(-sinf(alpha), 0.0f, -cosf(alpha));
		const Math::Vector3 right(cosf(alpha), 0.0f, -sinf(alpha));

		Math::Vector3 pan = Math::Vector3::Zero();
		if (IsKeyDown(KEY_W)) pan = pan + forward;
		if (IsKeyDown(KEY_S)) pan = pan - forward;
		if (IsKeyDown(KEY_D)) pan = pan + right;
		if (IsKeyDown(KEY_A)) pan = pan - right;

		const Math::Vector3 target = FromRaylib(camera.target) + (panSpeed * dt) * pan;
		camera.target = ToRaylib(target);

		// Calculate new camera position using spherical coordinates
		camera.position.x = camera.target.x + radius * cosf(beta) * sinf(alpha);
		camera.position.y = camera.target.y + radius * sinf(beta);
		camera.position.z = camera.target.z + radius * cosf(beta) * cosf(alpha);

		// 1 to 8: spawn an exhibit, or spawn it again. Shift with 1 to 8: remove it. C: remove all of them.
		const bool shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
		for (int i = 0; i < kExhibitCount; i++)
		{
			if (IsKeyPressed(KEY_ONE + i))
			{
				if (shift)
					RemoveExhibit(i);
				else
					SpawnExhibit(i);
			}
		}

		if (IsKeyPressed(KEY_C))
			RemoveAllExhibits();

		// Space: simulate or pause.
		if (IsKeyPressed(KEY_SPACE))
			paused = !paused;

		// Arrows, page up and page down: move the probe.
		MoveProbe();
	}

	// ------ Drawing -------

	void PlaygroundScene::DrawCollider(const SceneCollider& collider, bool highlighted) const
	{
		// The shape is drawn where the engine has the collider. Brighter while it is in contact, when contacts are shown.
		const Math::Pose& pose = physicsWorld->colliders.worldPose[collider.handle];
		const Color fill = highlighted ? ColorBrightness(collider.color, 0.45f) : collider.color;

		PushPose(pose);
		std::visit([&](const auto& shape) { DrawShapeSolid(shape, fill); }, collider.shape);
		std::visit([&](const auto& shape) { DrawShapeWires(shape, ColorBrightness(collider.color, -0.45f)); }, collider.shape);
		rlPopMatrix();
	}

	void PlaygroundScene::DrawJoint(const SceneJoint& joint) const
	{
		const Math::Vector3 a = physicsWorld->GetReference(joint.bodyA).GetPose().LocalToWorld(joint.anchorA);
		const Math::Vector3 b = joint.toWorld ? joint.anchorB : physicsWorld->GetReference(joint.bodyB).GetPose().LocalToWorld(joint.anchorB);

		DrawLine3D(ToRaylib(a), ToRaylib(b), kJointColor);
		DrawSphere(ToRaylib(a), 0.04f, kJointColor);
		DrawSphere(ToRaylib(b), 0.04f, kJointColor);
	}

	void PlaygroundScene::DrawContact(const ContactView& contact) const
	{
		// A dot on each surface, and the line between them: its length is how deep the two overlap.
		DrawSphere(ToRaylib(contact.pointA), 0.04f, kContactPointColor);
		DrawSphere(ToRaylib(contact.pointB), 0.04f, kContactPointColor);
		DrawLine3D(ToRaylib(contact.pointA), ToRaylib(contact.pointB), kContactDepthColor);

		// The normal, from the middle of the contact, pointing from A towards B.
		const Math::Vector3 middle = 0.5f * (contact.pointA + contact.pointB);
		const Math::Vector3 tip = middle + kContactNormalLength * contact.normal;

		DrawLine3D(ToRaylib(middle), ToRaylib(tip), kContactNormalColor);
	}

	void PlaygroundScene::DrawBounds() const
	{
		// Read straight from the broad phase: these are the bounds it pairs with, grown by the contact offset and the speculative margin.
		physicsWorld->broadPhase.ForEachProxy([&](const Math::Bounds& bounds, ColliderHandle collider, bool isStatic)
		{
			Color color = isStatic ? kStaticBoundsColor : kFreeBoundsColor;
			if (GetFlag(colliderInPair, (int)collider))
				color = kPairBoundsColor;

			const Math::Vector3 center = bounds.Center();
			const Math::Vector3 halfSize = bounds.Extents();
			DrawCubeWires(ToRaylib(center), 2.0f * halfSize.x, 2.0f * halfSize.y, 2.0f * halfSize.z, color);
		});
	}

	void PlaygroundScene::DrawLabel(const Math::Vector3& position, const std::string& text, int fontSize, Color color) const
	{
		// Only in front of the camera: behind it, the projection would place it mirrored on the screen.
		const Math::Vector3 toLabel = position - FromRaylib(camera.position);
		const Math::Vector3 view = FromRaylib(camera.target) - FromRaylib(camera.position);
		if (Math::Vector3::Dot(toLabel, view) <= 0.0f)
			return;

		const Vector2 screen = GetWorldToScreen(ToRaylib(position), camera);
		const int width = MeasureText(text.c_str(), fontSize);

		DrawText(text.c_str(), (int)screen.x - width / 2, (int)screen.y - fontSize / 2, fontSize, color);
	}

	void PlaygroundScene::Render(float dt)
	{
		ClearBackground(RAYWHITE);

		UpdateContactViews();
		UpdatePairFlags();

		BeginMode3D(camera);

		// The floor, with a grid drawn a hair above it so the two don't flicker.
		for (const SceneCollider& collider : worldColliders)
		{
			DrawCollider(collider, false);
		}

		rlPushMatrix();
		rlTranslatef(0.0f, 0.005f, 0.0f);
		DrawGrid(60, 1.0f);
		rlPopMatrix();

		for (const Exhibit& exhibit : exhibits)
		{
			for (const SceneCollider& collider : exhibit.staticColliders)
			{
				DrawCollider(collider, false);
			}

			for (const SceneCollider& collider : exhibit.bodyColliders)
			{
				DrawCollider(collider, showContacts && GetFlag(bodyInContact, (int)collider.body));
			}

			if (showJoints)
			{
				for (const SceneJoint& joint : exhibit.joints)
				{
					DrawJoint(joint);
				}
			}
		}

		if (showContacts)
		{
			for (const ContactView& contact : contactViews)
			{
				DrawContact(contact);
			}
		}

		if (showBounds)
		{
			DrawBounds();
		}

		EndMode3D();

		// Labels over the exhibits.
		if (showLabels)
		{
			for (int i = 0; i < kExhibitCount; i++)
			{
				const Exhibit& exhibit = exhibits[i];
				const Color color = exhibit.spawned ? DARKGRAY : LIGHTGRAY;

				DrawLabel(exhibit.spot + Math::Vector3(0.0f, 0.3f, 0.0f), TextFormat("%d  %s", i + 1, exhibit.name.c_str()), 20, color);

				for (const SceneLabel& label : exhibit.labels)
				{
					DrawLabel(label.position, label.text, 16, DARKGRAY);
				}
			}
		}
	}

	void PlaygroundScene::RenderGUI(float dt)
	{
		Quanta::Sandbox::GUIUtilities::VerticalLayout layout = Quanta::Sandbox::GUIUtilities::VerticalLayout(10, 50, { 5.0f, 5.0f, 5.0f, 5.0f }, 420, 5, 100);
		layout.rowHeight = 20.0f;

		// ---- Simulation ----
		if (GUIUtilities::GUIElements::GuiButton(layout, paused ? "Simulate (Space)" : "Pause (Space)"))
		{
			this->paused = !this->paused;
		}

		if (GUIUtilities::GUIElements::GuiButton(layout, "Reset"))
		{
			this->Unload();
			this->Load();
			return;
		}

		GUIUtilities::GUIElements::GuiSliderBarInt(layout, "Substeps", &physicsWorld->options.solverSubsteps, 1, 32);
		GUIUtilities::GUIElements::GuiVector3(layout, "Gravity", reinterpret_cast<::Vector3*>(&physicsWorld->options.gravity));

		layout.Space(8.0f);

		// ---- What is drawn ----
		{
			Rectangle row = layout.Next();
			const float boxSize = row.height;

			GuiCheckBox({ row.x, row.y, boxSize, boxSize }, "Bounds", &showBounds);
			GuiCheckBox({ row.x + 100.0f, row.y, boxSize, boxSize }, "Contacts", &showContacts);
			GuiCheckBox({ row.x + 200.0f, row.y, boxSize, boxSize }, "Joints", &showJoints);
			GuiCheckBox({ row.x + 300.0f, row.y, boxSize, boxSize }, "Labels", &showLabels);
		}

		layout.Space(8.0f);

		// ---- Exhibits: one row each, with buttons to spawn, remove and look at it ----
		const int labelColor = GuiGetStyle(LABEL, TEXT_COLOR_NORMAL);

		for (int i = 0; i < kExhibitCount; i++)
		{
			Exhibit& exhibit = exhibits[i];
			const Rectangle row = layout.Next();

			GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, ColorToInt(exhibit.spawned ? DARKGREEN : GRAY));
			GuiLabel({ row.x, row.y, 200.0f, row.height }, TextFormat("%d  %s", i + 1, exhibit.name.c_str()));
			GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, labelColor);

			if (GuiButton({ row.x + 190.0f, row.y, 70.0f, row.height }, exhibit.spawned ? "Respawn" : "Spawn"))
				SpawnExhibit(i);

			if (GuiButton({ row.x + 265.0f, row.y, 70.0f, row.height }, "Remove"))
				RemoveExhibit(i);

			if (GuiButton({ row.x + 340.0f, row.y, 70.0f, row.height }, "View"))
			{
				camera.target = ToRaylib(exhibit.spot + Math::Vector3(0.0f, 1.5f, 0.0f));
				radius = 16.0f;
			}
		}

		{
			const Rectangle row = layout.Next();

			if (GuiButton({ row.x, row.y, 200.0f, row.height }, "Spawn all"))
			{
				for (int i = 0; i < kExhibitCount; i++)
					SpawnExhibit(i);
			}

			if (GuiButton({ row.x + 210.0f, row.y, 200.0f, row.height }, "Remove all (C)"))
				RemoveAllExhibits();
		}

		layout.Space(8.0f);

		// ---- What the spawned exhibits show ----
		for (int i = 0; i < kExhibitCount; i++)
		{
			if (exhibits[i].spawned)
			{
				GuiLabel(layout.Next(), TextFormat("%d: %s", i + 1, exhibits[i].description.c_str()));
			}
		}

		layout.Space(8.0f);

		// ---- Keys ----
		GuiLabel(layout.Next(), "1-8: spawn an exhibit, Shift + 1-8: remove it, C: remove all");
		GuiLabel(layout.Next(), "Right mouse: orbit, wheel: zoom, WASD: move the view");
		GuiLabel(layout.Next(), "Arrows, PgUp, PgDn: move the dark probe sphere (while simulating)");

		layout.Space(8.0f);

		// ---- What the last step found ----
		const int pairCount = (int)physicsWorld->broadPhase.GetPairs().size();
		const int contactCount = (int)physicsWorld->narrowPhase.GetRigidContacts().size();

		GuiLabel(layout.Next(), TextFormat("Bodies: %d    Pairs: %d    Contacts: %d (%d points)", CountBodies(), pairCount, contactCount, (int)contactViews.size()));

		if (showBounds)
		{
			GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, ColorToInt(kPairBoundsColor));
			GuiLabel(layout.Next(), "Red bounds: in a broad phase pair. Green: free. Gray: static");
			GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, labelColor);
		}

		if (showContacts)
		{
			GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, ColorToInt(kContactNormalColor));
			GuiLabel(layout.Next(), "Bright: in contact. Dots: contact points. Blue: normal from A to B");
			GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, labelColor);
		}

		// Outline box
		GuiGroupBox(layout.GetLayoutRect(), "Physics Playground");
	}
}
