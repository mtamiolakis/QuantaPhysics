#include "CollisionsScene.h"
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
		// The reference values come from a grid of sample points over a region around the shape.
		// The region is larger than the shape, so bounds that are too small are noticed too.
		constexpr int kSamplesPerAxis = 80;
		constexpr float kRegionScale = 1.25f;

		// Largest accepted relative difference between a shape's inertia and the sampled one.
		constexpr float kInertiaTolerance = 0.03f;

		// Largest accepted difference between a collider's pose and the expected one: a distance and an angle in radians.
		constexpr float kPositionTolerance = 1e-3f;
		constexpr float kRotationTolerance = 5e-3f;

		// Largest accepted difference between a contact found by the engine and the one the scene expects.
		constexpr float kContactTolerance = 1e-3f;

		// Speed of the probe while a key is held, in meters per second.
		constexpr float kProbeSpeed = 3.0f;

		// Spawned bodies that fall below this height have left the floor, and are removed.
		constexpr float kFallenHeight = -10.0f;

		// Each set is spawned above its own spot on the floor, so the sets don't land on each other.
		constexpr float kSpawnSpots[5] = { -8.0f, -4.0f, 0.0f, 4.0f, 8.0f };

		// Colors of a collider's bounds and of the line between the two colliders of a pair.
		const Color kNoPairColor = LIGHTGRAY;
		const Color kOverlappingColor = RED;
		const Color kSameBodyColor = GOLD;

		// Contacts: the points on the two surfaces, the line between them (how deep they overlap) and the normal.
		const Color kContactPointColor = MAGENTA;
		const Color kContactDepthColor = RED;
		const Color kContactNormalColor = DARKBLUE;
		constexpr float kContactNormalLength = 0.5f;

		// How opaque a collider is filled while it is in contact.
		constexpr float kInContactFill = 0.35f;

		::Vector3 ToRaylib(const Math::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}

		float RandomRange(float min, float max)
		{
			return min + (max - min) * (float)GetRandomValue(0, 10000) / 10000.0f;
		}

		Math::Quaternion RandomRotation()
		{
			return Math::Quaternion::Euler(RandomRange(-180.0f, 180.0f), RandomRange(-180.0f, 180.0f), RandomRange(-180.0f, 180.0f));
		}

		// The functions below describe each shape on their own, without the shape's ComputeBounds() and
		// ComputeUnitInertiaTensor(), so they can be used to check those two.

		// Half the size of a box that contains the shape.
		Math::Vector3 Reach(const Sphere& sphere)
		{
			return Math::Vector3(sphere.radius, sphere.radius, sphere.radius);
		}

		Math::Vector3 Reach(const Box& box)
		{
			return box.extents;
		}

		Math::Vector3 Reach(const Capsule& capsule)
		{
			return Math::Vector3(capsule.radius, capsule.halfHeight + capsule.radius, capsule.radius);
		}

		// Is a point, given in the shape's local space, inside the shape?
		bool Contains(const Sphere& sphere, const Math::Vector3& p)
		{
			return p.LengthSqr() <= sphere.radius * sphere.radius;
		}

		bool Contains(const Box& box, const Math::Vector3& p)
		{
			return std::abs(p.x) <= box.extents.x && std::abs(p.y) <= box.extents.y && std::abs(p.z) <= box.extents.z;
		}

		bool Contains(const Capsule& capsule, const Math::Vector3& p)
		{
			// Distance to the closest point of the segment between the centers of the two half spheres.
			const float closestY = p.y < -capsule.halfHeight ? -capsule.halfHeight : (p.y > capsule.halfHeight ? capsule.halfHeight : p.y);
			const float dy = p.y - closestY;

			return p.x * p.x + dy * dy + p.z * p.z <= capsule.radius * capsule.radius;
		}

		// Drawn around the origin: the caller places it with the rlgl matrix.
		void DrawShapeWires(const Sphere& sphere, Color color)
		{
			DrawSphereWires({ 0.0f, 0.0f, 0.0f }, sphere.radius, 8, 12, color);
		}

		void DrawShapeWires(const Box& box, Color color)
		{
			DrawCubeWires({ 0.0f, 0.0f, 0.0f }, 2.0f * box.extents.x, 2.0f * box.extents.y, 2.0f * box.extents.z, color);
		}

		void DrawShapeWires(const Capsule& capsule, Color color)
		{
			// A capsule without a cylindrical part is a sphere, and can't be drawn from two identical end points.
			if (capsule.halfHeight < 1e-4f)
			{
				DrawSphereWires({ 0.0f, 0.0f, 0.0f }, capsule.radius, 8, 12, color);
				return;
			}

			DrawCapsuleWires({ 0.0f, -capsule.halfHeight, 0.0f }, { 0.0f, capsule.halfHeight, 0.0f }, capsule.radius, 12, 6, color);
		}

		// Filled, see-through versions of the shapes. Drawn around the origin like the wires.
		void DrawShapeSolid(const Sphere& sphere, Color color)
		{
			DrawSphere({ 0.0f, 0.0f, 0.0f }, sphere.radius, Fade(color, kInContactFill));
		}

		void DrawShapeSolid(const Box& box, Color color)
		{
			DrawCube({ 0.0f, 0.0f, 0.0f }, 2.0f * box.extents.x, 2.0f * box.extents.y, 2.0f * box.extents.z, Fade(color, kInContactFill));
		}

		void DrawShapeSolid(const Capsule& capsule, Color color)
		{
			if (capsule.halfHeight < 1e-4f)
			{
				DrawSphere({ 0.0f, 0.0f, 0.0f }, capsule.radius, Fade(color, kInContactFill));
				return;
			}

			DrawCapsule({ 0.0f, -capsule.halfHeight, 0.0f }, { 0.0f, capsule.halfHeight, 0.0f }, capsule.radius, 12, 6, Fade(color, kInContactFill));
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

		// Calls func(point) for every point of the sample grid that is inside the shape. The points are in the shape's local space.
		// Returns the distance between two neighbouring points on each axis.
		template <typename T, typename Func>
		Math::Vector3 ForEachSampleInside(const T& shape, Func&& func)
		{
			const Math::Vector3 regionHalfSize = kRegionScale * Reach(shape);
			const Math::Vector3 cellSize = (2.0f * regionHalfSize) / (float)kSamplesPerAxis;

			for (int iz = 0; iz < kSamplesPerAxis; iz++)
			{
				for (int iy = 0; iy < kSamplesPerAxis; iy++)
				{
					for (int ix = 0; ix < kSamplesPerAxis; ix++)
					{
						// The center of the cell.
						const Math::Vector3 p(
							-regionHalfSize.x + ((float)ix + 0.5f) * cellSize.x,
							-regionHalfSize.y + ((float)iy + 0.5f) * cellSize.y,
							-regionHalfSize.z + ((float)iz + 0.5f) * cellSize.z);

						if (Contains(shape, p))
						{
							func(p);
						}
					}
				}
			}

			return cellSize;
		}

		struct Measurement
		{
			Math::Bounds bounds;
			Math::Vector3 unitInertia;
			Math::Vector3 cellSize;     // Distance between two sample points on each axis: the accuracy of 'bounds'
		};

		// Measures the local bounds and the inertia tensor (for a mass of 1) of a shape from the sample points inside it.
		template <typename T>
		Measurement Measure(const T& shape)
		{
			Math::Vector3 min(FLT_MAX, FLT_MAX, FLT_MAX);
			Math::Vector3 max(-FLT_MAX, -FLT_MAX, -FLT_MAX);

			// Sums of x^2, y^2 and z^2 over the points inside the shape.
			double sumXX = 0.0, sumYY = 0.0, sumZZ = 0.0;
			int insideCount = 0;

			const Math::Vector3 cellSize = ForEachSampleInside(shape, [&](const Math::Vector3& p)
			{
				insideCount++;

				sumXX += (double)p.x * p.x;
				sumYY += (double)p.y * p.y;
				sumZZ += (double)p.z * p.z;

				if (p.x < min.x) min.x = p.x;
				if (p.y < min.y) min.y = p.y;
				if (p.z < min.z) min.z = p.z;
				if (p.x > max.x) max.x = p.x;
				if (p.y > max.y) max.y = p.y;
				if (p.z > max.z) max.z = p.z;
			});

			Measurement measurement = {};
			measurement.bounds = Math::Bounds::Zero();
			measurement.unitInertia = Math::Vector3::Zero();
			measurement.cellSize = cellSize;

			if (insideCount == 0)
				return measurement;

			// The sample points are cell centers, so the shape reaches about half a cell further than the outermost ones.
			measurement.bounds = Math::Bounds::FromMinMax(min - 0.5f * cellSize, max + 0.5f * cellSize);

			// Every sample point carries the same share of the unit mass.
			measurement.unitInertia = Math::Vector3(
				(float)((sumYY + sumZZ) / insideCount),
				(float)((sumXX + sumZZ) / insideCount),
				(float)((sumXX + sumYY) / insideCount));

			return measurement;
		}

		// Do the bounds fit the shape placed at the pose? They must contain every sample point inside the shape,
		// and not be larger than that by more than the distance between two sample points.
		template <typename T>
		bool WorldBoundsFit(const T& shape, const Math::Pose& pose, const Math::Bounds& bounds)
		{
			Math::Vector3 min(FLT_MAX, FLT_MAX, FLT_MAX);
			Math::Vector3 max(-FLT_MAX, -FLT_MAX, -FLT_MAX);

			const Math::Vector3 cellSize = ForEachSampleInside(shape, [&](const Math::Vector3& p)
			{
				const Math::Vector3 world = pose.LocalToWorld(p);

				if (world.x < min.x) min.x = world.x;
				if (world.y < min.y) min.y = world.y;
				if (world.z < min.z) min.z = world.z;
				if (world.x > max.x) max.x = world.x;
				if (world.y > max.y) max.y = world.y;
				if (world.z > max.z) max.z = world.z;
			});

			// The grid is rotated with the shape, so a cell can reach up to its diagonal along a world axis.
			const float slack = cellSize.Length();
			const float epsilon = 1e-4f;

			return
				bounds.min.x <= min.x + epsilon && bounds.min.x >= min.x - slack &&
				bounds.min.y <= min.y + epsilon && bounds.min.y >= min.y - slack &&
				bounds.min.z <= min.z + epsilon && bounds.min.z >= min.z - slack &&
				bounds.max.x >= max.x - epsilon && bounds.max.x <= max.x + slack &&
				bounds.max.y >= max.y - epsilon && bounds.max.y <= max.y + slack &&
				bounds.max.z >= max.z - epsilon && bounds.max.z <= max.z + slack;
		}

		float RelativeError(float value, float reference)
		{
			if (std::abs(reference) < 1e-9f)
				return std::abs(value);

			return std::abs(value - reference) / std::abs(reference);
		}

		float PositionError(const Math::Pose& a, const Math::Pose& b)
		{
			return Math::Vector3::Distance(a.position, b.position);
		}

		// The angle between the two rotations, in radians.
		float RotationError(const Math::Pose& a, const Math::Pose& b)
		{
			float dot = std::abs(Math::Quaternion::Dot(a.rotation.Normalized(), b.rotation.Normalized()));
			if (dot > 1.0f) dot = 1.0f;

			return 2.0f * acosf(dot);
		}

		bool PosesMatch(const Math::Pose& a, const Math::Pose& b)
		{
			return PositionError(a, b) <= kPositionTolerance && RotationError(a, b) <= kRotationTolerance;
		}

		// Does the list hold exactly these colliders, in any order?
		bool HoldsExactly(const std::vector<ColliderHandle>& list, const std::vector<ColliderHandle>& expected)
		{
			if (list.size() != expected.size())
				return false;

			for (int i = 0; i < expected.size(); i++)
			{
				bool found = false;
				for (int j = 0; j < list.size(); j++)
				{
					if ((int)list[j] == (int)expected[i])
						found = true;
				}

				if (!found)
					return false;
			}

			return true;
		}
	}

	CollisionsScene::CollisionsScene()
		: SceneBase()
	{}

	CollisionsScene::~CollisionsScene()
	{
		if (isLoaded)
		{
			Unload();
		}
	}

	std::string CollisionsScene::GetSceneName() const
	{
		return "Collisions";
	}

	void CollisionsScene::Load()
	{
		printf("[%s] Loading Scene...\n", GetSceneName().c_str());

		SceneBase::Load();

		// Setup camera object
		this->camera = {};
		this->camera.position = { 0.0f, 10.0f, 20.0f };
		this->camera.up = { 0.0f, 1.0f, 0.0f };
		this->camera.target = { 0.0f, 1.5f, -2.0f };
		this->camera.fovy = 45.0f;
		this->camera.projection = CAMERA_PERSPECTIVE;

		// reset variables
		sceneColliders = {};
		checks = {};
		spawnedBodies = {};
		lastSpawnedSet = {};
		pairStates = {};
		overlappingPairCount = 0;
		sameBodyPairCount = 0;
		checkedStepCount = 0;
		wrongStepCount = 0;
		contactViews = {};
		inContact = {};
		deepestContact = 0.0f;
		preStepMassPoses = {};
		checkedContactStepCount = 0;
		wrongContactStepCount = 0;
		lastContactMismatch = {};
		previousContactStepMatched = true;
		paused = true;

		// Load physics
		physicsWorld = new PhysicsWorld();

		physicsWorld->options.gravity = Math::Vector3(0.0f, -9.81f, 0.0f);
		physicsWorld->options.worldBounds.min = Math::Vector3(-50.0f, -50.0f, -50.0f);
		physicsWorld->options.worldBounds.max = Math::Vector3(50.0f, 50.0f, 50.0f);

		AddStaticWorld();
		AddProbe();

		// Checks of the shapes, the handles and the collections. Each works in a world of its own, so nothing shows up in the scene.
		CheckShape("Sphere", Sphere{ 0.75f });
		CheckShape("Box", Box(Math::Vector3(0.75f, 0.5f, 0.375f)));
		CheckShape("Thin box", Box(Math::Vector3(0.2f, 1.0f, 0.2f)));
		CheckShape("Capsule", Capsule(0.4f, 1.2f));
		CheckShape("Capsule, no height", Capsule(0.6f, 0.0f));
		CheckShape("Thin capsule", Capsule(0.15f, 2.0f));

		TestShapeHandles();
		TestShapeCollection();
		TestWorldBounds();
		TestColliders();

		printf("[%s] %d of %d checks passed\n", GetSceneName().c_str(), PassedCheckCount(), (int)checks.size());
	}

	void CollisionsScene::Expect(bool passed, const std::string& description)
	{
		checks.push_back(Check{ description, passed });

		printf("[%s] %s: %s\n", GetSceneName().c_str(), passed ? "PASS" : "FAIL", description.c_str());
	}

	int CollisionsScene::PassedCheckCount() const
	{
		int count = 0;
		for (int i = 0; i < checks.size(); i++)
		{
			if (checks[i].passed)
				count++;
		}

		return count;
	}

	// ------ Building the scene -------

	void CollisionsScene::AddSceneCollider(const AnyShape& shape, RigidbodyHandle body, const Math::Pose& localPose, Color color)
	{
		const ShapeHandle shapeHandle = std::visit([&](const auto& s) { return physicsWorld->Add(s); }, shape);
		const ColliderHandle handle = physicsWorld->Add(RigidColliderDescription(body, shapeHandle, localPose));

		sceneColliders.push_back(SceneCollider{ handle, shape, color, false, body, localPose });
	}

	void CollisionsScene::AddStaticSceneCollider(const AnyShape& shape, const Math::Pose& worldPose, Color color)
	{
		const ShapeHandle shapeHandle = std::visit([&](const auto& s) { return physicsWorld->Add(s); }, shape);
		const ColliderHandle handle = physicsWorld->Add(RigidColliderDescription(shapeHandle, worldPose));

		sceneColliders.push_back(SceneCollider{ handle, shape, color, true, RigidbodyHandle(0), worldPose });
	}

	void CollisionsScene::AddStaticWorld()
	{
		// The floor: a large flat box whose top is at height 0.
		AddStaticSceneCollider(Box(Math::Vector3(12.0f, 0.5f, 10.0f)),
			Math::Pose(Math::Vector3(0.0f, -0.5f, -2.0f), Math::Quaternion::Identity()), GRAY);

		// Obstacles at the back, for the sets that test bodies against static shapes:
		// a sphere, a capsule lying on its side, and a ramp.
		AddStaticSceneCollider(Sphere{ 1.0f },
			Math::Pose(Math::Vector3(-4.0f, 1.0f, -6.0f), Math::Quaternion::Identity()), DARKGRAY);

		AddStaticSceneCollider(Capsule(0.4f, 3.0f),
			Math::Pose(Math::Vector3(4.0f, 0.4f, -6.0f), Math::Quaternion::Euler(0.0f, 0.0f, 90.0f)), DARKGRAY);

		AddStaticSceneCollider(Box(Math::Vector3(2.5f, 0.2f, 1.5f)),
			Math::Pose(Math::Vector3(0.0f, 1.5f, -9.0f), Math::Quaternion::Euler(0.0f, 0.0f, 20.0f)), DARKGRAY);
	}

	void CollisionsScene::AddProbe()
	{
		// Kinematic: gravity and contacts don't move it, only the velocity the keys give it. Whatever it touches is pushed away.
		const Sphere sphere{ 0.6f };

		RigidbodyDescription desc = {};
		desc.SetMass(1.0f);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(sphere.ComputeUnitInertiaTensor(), Math::Quaternion::Identity());
		desc.SetKinematic(true);

		// Starts above the floor, so it isn't in contact with it until it is moved down.
		probeBody = physicsWorld->Add(desc, Math::Pose(Math::Vector3(0.0f, 1.0f, 5.0f), Math::Quaternion::Identity()));

		AddSceneCollider(sphere, probeBody, Math::Pose::Identity(), BLACK);
	}

	void CollisionsScene::MoveProbe()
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

	RigidbodyHandle CollisionsScene::SpawnBody(const AnyShape& shape, float mass, const Math::Pose& pose, Color color)
	{
		const Math::Vector3 unitInertia = std::visit([](const auto& s) { return s.ComputeUnitInertiaTensor(); }, shape);

		RigidbodyDescription desc = {};
		desc.SetMass(mass);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(mass * unitInertia, Math::Quaternion::Identity());

		const RigidbodyHandle body = physicsWorld->Add(desc, pose);

		// The shape is centered on the body.
		AddSceneCollider(shape, body, Math::Pose::Identity(), color);
		spawnedBodies.push_back(body);

		return body;
	}

	void CollisionsScene::SpawnSpheres()
	{
		// Sphere - sphere and sphere - floor: three spheres dropped on top of each other, slightly off center so they roll apart.
		const float x = kSpawnSpots[0];

		SpawnBody(Sphere{ 0.5f }, 1.0f, Math::Pose(Math::Vector3(x, 2.0f, 0.0f), Math::Quaternion::Identity()), BLUE);
		SpawnBody(Sphere{ 0.5f }, 1.0f, Math::Pose(Math::Vector3(x + 0.3f, 3.2f, 0.0f), Math::Quaternion::Identity()), SKYBLUE);
		SpawnBody(Sphere{ 0.4f }, 0.5f, Math::Pose(Math::Vector3(x - 0.2f, 4.4f, 0.1f), Math::Quaternion::Identity()), DARKBLUE);

		lastSpawnedSet = "1: spheres on spheres";
	}

	void CollisionsScene::SpawnSpheresOnStatics()
	{
		// Sphere - static sphere and sphere - static capsule: one sphere dropped on each obstacle, a little off its top.
		SpawnBody(Sphere{ 0.4f }, 1.0f, Math::Pose(Math::Vector3(-3.8f, 3.5f, -6.0f), Math::Quaternion::Identity()), BLUE);
		SpawnBody(Sphere{ 0.4f }, 1.0f, Math::Pose(Math::Vector3(4.5f, 3.0f, -5.8f), Math::Quaternion::Identity()), SKYBLUE);

		lastSpawnedSet = "2: spheres on the static sphere and capsule";
	}

	void CollisionsScene::SpawnBoxStack()
	{
		// Box - box and box - floor: a stack of three boxes, the upper ones turned so they land on edges and corners first.
		const float x = kSpawnSpots[1];
		const Box box(Math::Vector3(0.5f, 0.5f, 0.5f));

		SpawnBody(box, 1.0f, Math::Pose(Math::Vector3(x, 0.6f, 0.0f), Math::Quaternion::Identity()), RED);
		SpawnBody(box, 1.0f, Math::Pose(Math::Vector3(x, 2.0f, 0.0f), Math::Quaternion::Euler(0.0f, 30.0f, 0.0f)), MAROON);
		SpawnBody(box, 1.0f, Math::Pose(Math::Vector3(x + 0.2f, 3.5f, 0.0f), Math::Quaternion::Euler(20.0f, 0.0f, 35.0f)), ORANGE);

		lastSpawnedSet = "3: a stack of boxes";
	}

	void CollisionsScene::SpawnCapsules()
	{
		// Capsule - floor, capsule - capsule: one lying down, one dropped across it, and one standing up.
		const float x = kSpawnSpots[2];
		const Capsule capsule(0.3f, 1.4f);

		SpawnBody(capsule, 1.0f, Math::Pose(Math::Vector3(x, 1.0f, 0.0f), Math::Quaternion::Euler(0.0f, 0.0f, 90.0f)), DARKGREEN);
		SpawnBody(capsule, 1.0f, Math::Pose(Math::Vector3(x, 2.5f, 0.0f), Math::Quaternion::Euler(90.0f, 0.0f, 0.0f)), GREEN);
		SpawnBody(capsule, 1.0f, Math::Pose(Math::Vector3(x + 1.5f, 1.5f, 0.0f), Math::Quaternion::Identity()), LIME);

		lastSpawnedSet = "4: capsules lying, crossed and standing";
	}

	void CollisionsScene::SpawnMixed()
	{
		// Every pair of shape types: a box, a capsule on it, and a sphere on top.
		const float x = kSpawnSpots[3];

		SpawnBody(Box(Math::Vector3(0.8f, 0.4f, 0.6f)), 2.0f, Math::Pose(Math::Vector3(x, 1.0f, 0.0f), Math::Quaternion::Identity()), RED);
		SpawnBody(Capsule(0.3f, 1.2f), 1.0f, Math::Pose(Math::Vector3(x, 2.2f, 0.0f), Math::Quaternion::Euler(0.0f, 30.0f, 90.0f)), DARKGREEN);
		SpawnBody(Sphere{ 0.4f }, 0.5f, Math::Pose(Math::Vector3(x + 0.1f, 3.5f, 0.1f), Math::Quaternion::Identity()), BLUE);

		lastSpawnedSet = "5: a box, a capsule and a sphere";
	}

	void CollisionsScene::SpawnOnRamp()
	{
		// Each shape dropped onto the tilted static box. There is no friction yet, so they slide down it.
		SpawnBody(Sphere{ 0.4f }, 1.0f, Math::Pose(Math::Vector3(-1.5f, 4.0f, -9.0f), Math::Quaternion::Identity()), BLUE);
		SpawnBody(Box(Math::Vector3(0.4f, 0.4f, 0.4f)), 1.0f, Math::Pose(Math::Vector3(0.0f, 4.0f, -9.0f), Math::Quaternion::Euler(0.0f, 0.0f, 20.0f)), RED);
		SpawnBody(Capsule(0.25f, 1.0f), 1.0f, Math::Pose(Math::Vector3(1.5f, 4.0f, -9.0f), Math::Quaternion::Euler(90.0f, 0.0f, 0.0f)), DARKGREEN);

		lastSpawnedSet = "6: shapes on the ramp";
	}

	void CollisionsScene::SpawnRain()
	{
		// A random mix of shapes over the middle of the floor, in random orientations.
		const Color colors[3] = { BLUE, RED, DARKGREEN };

		for (int i = 0; i < 10; i++)
		{
			const int kind = GetRandomValue(0, 2);
			const Math::Pose pose(Math::Vector3(RandomRange(-6.0f, 6.0f), RandomRange(5.0f, 10.0f), RandomRange(-2.0f, 3.0f)), RandomRotation());

			if (kind == 0)
				SpawnBody(Sphere{ RandomRange(0.3f, 0.6f) }, 1.0f, pose, colors[kind]);
			else if (kind == 1)
				SpawnBody(Box(Math::Vector3(RandomRange(0.2f, 0.6f), RandomRange(0.2f, 0.6f), RandomRange(0.2f, 0.6f))), 1.0f, pose, colors[kind]);
			else
				SpawnBody(Capsule(RandomRange(0.2f, 0.4f), RandomRange(0.4f, 1.4f)), 1.0f, pose, colors[kind]);
		}

		lastSpawnedSet = "7: a rain of random shapes";
	}

	void CollisionsScene::RemoveSpawnedBody(RigidbodyHandle body)
	{
		// Removing a body also removes its colliders.
		physicsWorld->Remove(body);

		for (int i = (int)sceneColliders.size() - 1; i >= 0; i--)
		{
			if (!sceneColliders[i].isStatic && (int)sceneColliders[i].body == (int)body)
			{
				sceneColliders.erase(sceneColliders.begin() + i);
			}
		}

		for (int i = (int)spawnedBodies.size() - 1; i >= 0; i--)
		{
			if ((int)spawnedBodies[i] == (int)body)
			{
				spawnedBodies.erase(spawnedBodies.begin() + i);
			}
		}
	}

	void CollisionsScene::ClearSpawnedBodies()
	{
		const int count = (int)spawnedBodies.size();

		while (!spawnedBodies.empty())
		{
			RemoveSpawnedBody(spawnedBodies.back());
		}

		printf("[%s] Removed %d spawned bodies\n", GetSceneName().c_str(), count);
	}

	void CollisionsScene::RemoveFallenBodies()
	{
		for (int i = (int)spawnedBodies.size() - 1; i >= 0; i--)
		{
			const RigidbodyHandle body = spawnedBodies[i];

			if (physicsWorld->GetReference(body).GetPose().position.y < kFallenHeight)
			{
				RemoveSpawnedBody(body);
			}
		}
	}

	// ------ Checks made on load -------

	void CollisionsScene::CheckShape(const std::string& name, const AnyShape& shape)
	{
		// Every shape type has the same functions, so one generic lambda calls them on whichever shape is stored.
		const Math::Bounds bounds = std::visit([](const auto& s) { return s.ComputeBounds(Math::Pose::Identity()); }, shape);
		const Math::Vector3 unitInertia = std::visit([](const auto& s) { return s.ComputeUnitInertiaTensor(); }, shape);
		const Measurement measured = std::visit([](const auto& s) { return Measure(s); }, shape);

		// Bounds: every side must be within one sample cell of the measured one.
		const bool boundsPassed =
			std::abs(bounds.min.x - measured.bounds.min.x) <= measured.cellSize.x &&
			std::abs(bounds.min.y - measured.bounds.min.y) <= measured.cellSize.y &&
			std::abs(bounds.min.z - measured.bounds.min.z) <= measured.cellSize.z &&
			std::abs(bounds.max.x - measured.bounds.max.x) <= measured.cellSize.x &&
			std::abs(bounds.max.y - measured.bounds.max.y) <= measured.cellSize.y &&
			std::abs(bounds.max.z - measured.bounds.max.z) <= measured.cellSize.z;

		// Inertia: the worst of the three components.
		float inertiaError = RelativeError(unitInertia.x, measured.unitInertia.x);
		inertiaError = std::fmax(inertiaError, RelativeError(unitInertia.y, measured.unitInertia.y));
		inertiaError = std::fmax(inertiaError, RelativeError(unitInertia.z, measured.unitInertia.z));

		Expect(boundsPassed, name + ": bounds match the sampled shape");
		Expect(inertiaError <= kInertiaTolerance, name + TextFormat(": inertia matches the sampled shape (error %.2f%%)", 100.0f * inertiaError));
	}

	void CollisionsScene::TestShapeHandles()
	{
		const int indices[] = { 0, 1, 12345, 1000000 };

		bool roundTrip = true;
		for (int type = 0; type < (int)ShapeType::Count; type++)
		{
			for (int index : indices)
			{
				const ShapeHandle handle((ShapeType)type, index);

				if (handle.GetShapeTypeIndex() != type || handle.GetIndex() != index)
					roundTrip = false;
			}
		}

		Expect(roundTrip, "A handle gives back the type and index it was made from");

		Expect(ShapeHandle(ShapeType::Sphere, 0).GetRawValue() != ShapeHandle(ShapeType::Box, 0).GetRawValue(),
			"Handles of two shape types with the same index are different");
	}

	void CollisionsScene::TestShapeCollection()
	{
		PhysicsWorld world;

		const ShapeHandle a = world.Add(Sphere{ 0.5f });
		const ShapeHandle b = world.Add(Sphere{ 1.0f });
		const ShapeHandle c = world.Add(Sphere{ 1.5f });

		Expect(a.GetShapeType() == ShapeType::Sphere && b.GetShapeType() == ShapeType::Sphere && c.GetShapeType() == ShapeType::Sphere,
			"Added spheres get handles of the Sphere type");

		Expect(a.GetIndex() == 0 && b.GetIndex() == 1 && c.GetIndex() == 2,
			"Three added spheres get the indices 0, 1, 2");

		world.Remove(b);
		const ShapeHandle d = world.Add(Sphere{ 2.0f });

		Expect(d.GetIndex() == 1, "A removed shape's index is reused by the next shape of that type");

		world.Remove(a);
		world.Remove(c);
		const ShapeHandle e = world.Add(Sphere{ 2.5f });
		const ShapeHandle f = world.Add(Sphere{ 3.0f });

		Expect(e.GetIndex() == 0 && f.GetIndex() == 2, "Freed indices are reused oldest first");

		const ShapeHandle g = world.Add(Sphere{ 3.5f });

		Expect(g.GetIndex() == 3, "With no free index left, a new one is used");

		const ShapeHandle box = world.Add(Box(Math::Vector3(0.5f, 0.5f, 0.5f)));
		const ShapeHandle capsule = world.Add(Capsule(0.25f, 1.0f));

		Expect(box.GetShapeType() == ShapeType::Box && box.GetIndex() == 0,
			"The first box gets index 0: every shape type has its own indices");

		Expect(capsule.GetShapeType() == ShapeType::Capsule && capsule.GetIndex() == 0,
			"The first capsule gets index 0: every shape type has its own indices");

		world.Remove(box);
		const ShapeHandle secondBox = world.Add(Box(Math::Vector3(1.0f, 1.0f, 1.0f)));

		Expect(secondBox.GetShapeType() == ShapeType::Box && secondBox.GetIndex() == 0 && g.GetIndex() == 3,
			"Removing a box frees a box index and leaves the spheres alone");
	}

	void CollisionsScene::TestWorldBounds()
	{
		PhysicsWorld world;

		// Away from the origin and turned around all three axes, so a mistake in either part shows.
		const Math::Pose pose(Math::Vector3(1.0f, 2.0f, 3.0f), Math::Quaternion::Euler(30.0f, 45.0f, 60.0f));

		// Long shapes, whose bounds change a lot when they are turned.
		const Sphere sphere{ 0.5f };
		const Box box(Math::Vector3(0.8f, 0.3f, 0.15f));
		const Capsule capsule(0.2f, 1.4f);

		// Through the collection, which is how the colliders get their bounds.
		Expect(WorldBoundsFit(sphere, pose, world.shapes.ComputeBounds(world.Add(sphere), pose)),
			"The bounds of a moved and rotated sphere fit the sampled shape");

		Expect(WorldBoundsFit(box, pose, world.shapes.ComputeBounds(world.Add(box), pose)),
			"The bounds of a moved and rotated box fit the sampled shape");

		Expect(WorldBoundsFit(capsule, pose, world.shapes.ComputeBounds(world.Add(capsule), pose)),
			"The bounds of a moved and rotated capsule fit the sampled shape");
	}

	void CollisionsScene::TestColliders()
	{
		PhysicsWorld world;

		// No gravity: the bodies only move by their own velocities, and never come near each other.
		world.options.gravity = Math::Vector3::Zero();

		const ShapeHandle sphere = world.Add(Sphere{ 0.5f });
		const ShapeHandle box = world.Add(Box(Math::Vector3(0.5f, 0.25f, 0.25f)));

		// Bodies whose center of mass is away from their origin and whose inertia axes are tilted:
		// the case where a collider's pose in the body's frame and in the solver's mass frame differ the most.
		RigidbodyDescription desc = {};
		desc.SetMass(2.0f);
		desc.SetCenterOfMass(Math::Vector3(0.3f, 0.5f, -0.2f));
		desc.SetInertiaTensor(Math::Vector3(0.3f, 0.1f, 0.2f), Math::Quaternion::Euler(20.0f, 40.0f, 10.0f));
		desc.linearVelocity = Math::Vector3(1.0f, 0.0f, 0.5f);
		desc.angularVelocity = Math::Vector3(1.0f, 2.0f, 0.5f);

		const Math::Pose spawnA(Math::Vector3(0.0f, 5.0f, 0.0f), Math::Quaternion::Euler(10.0f, 70.0f, 30.0f));
		const Math::Pose spawnB(Math::Vector3(8.0f, 5.0f, 0.0f), Math::Quaternion::Identity());

		const RigidbodyHandle bodyA = world.Add(desc, spawnA);
		const RigidbodyHandle bodyB = world.Add(desc, spawnB);

		// Collider poses, relative to their body's origin.
		const Math::Pose localA0(Math::Vector3(0.0f, 1.0f, 0.0f), Math::Quaternion::Euler(0.0f, 0.0f, 90.0f));
		const Math::Pose localA1(Math::Vector3(-0.5f, 0.0f, 0.25f), Math::Quaternion::Identity());
		const Math::Pose localB0(Math::Vector3(0.2f, 0.0f, 0.0f), Math::Quaternion::Euler(45.0f, 0.0f, 0.0f));
		const Math::Pose staticPose(Math::Vector3(-8.0f, 1.0f, 2.0f), Math::Quaternion::Euler(0.0f, 30.0f, 0.0f));

		const ColliderHandle a0 = world.Add(RigidColliderDescription(bodyA, box, localA0));
		const ColliderHandle a1 = world.Add(RigidColliderDescription(bodyA, sphere, localA1));
		const ColliderHandle b0 = world.Add(RigidColliderDescription(bodyB, sphere, localB0));
		const ColliderHandle s0 = world.Add(RigidColliderDescription(box, staticPose));

		// ------ Adding -------
		Expect((int)a0 == 0 && (int)a1 == 1 && (int)b0 == 2 && (int)s0 == 3,
			"Four added colliders get the indices 0, 1, 2, 3");

		{
			const Collider& colliderA0 = world.colliders.colliders[a0];
			const Collider& colliderS0 = world.colliders.colliders[s0];

			Expect(colliderA0.owner.GetOwnerType() == OwnerType::Rigidbody && colliderA0.owner.GetOwnerHandle() == (int)bodyA &&
				colliderS0.owner.GetOwnerType() == OwnerType::None,
				"A collider stores its owner: its body, or none for a static collider");

			Expect(colliderA0.shape.GetRawValue() == box.GetRawValue() && colliderS0.shape.GetRawValue() == box.GetRawValue(),
				"A collider stores the shape it was given");
		}

		Expect(HoldsExactly(world.rigidbodies.GetAttachedColliders(bodyA), { a0, a1 }) &&
			HoldsExactly(world.rigidbodies.GetAttachedColliders(bodyB), { b0 }),
			"Every body lists the colliders attached to it");

		Expect(PosesMatch(world.colliders.worldPose[a0], world.GetReference(bodyA).GetPose() * localA0) &&
			PosesMatch(world.colliders.worldPose[a1], world.GetReference(bodyA).GetPose() * localA1) &&
			PosesMatch(world.colliders.worldPose[b0], world.GetReference(bodyB).GetPose() * localB0),
			"A new collider is placed at its body's pose combined with its local pose");

		Expect(PosesMatch(world.colliders.worldPose[s0], staticPose),
			"A new static collider is placed at the pose it was given");

		// ------ Stepping -------
		for (int i = 0; i < 25; i++)
		{
			world.TimeStep(0.02f);
		}

		Expect(!PosesMatch(world.GetReference(bodyA).GetPose(), spawnA),
			"The body moved during the steps (otherwise the next check proves nothing)");

		Expect(PosesMatch(world.colliders.worldPose[a0], world.GetReference(bodyA).GetPose() * localA0) &&
			PosesMatch(world.colliders.worldPose[a1], world.GetReference(bodyA).GetPose() * localA1) &&
			PosesMatch(world.colliders.worldPose[b0], world.GetReference(bodyB).GetPose() * localB0),
			"After 25 steps the colliders are still at their body's pose combined with their local pose");

		Expect(PosesMatch(world.colliders.worldPose[s0], staticPose),
			"After 25 steps the static collider has not moved");

		// ------ Removing a collider -------
		world.Remove(a1);

		Expect(HoldsExactly(world.rigidbodies.GetAttachedColliders(bodyA), { a0 }),
			"A removed collider is taken out of its body's list");

		const ColliderHandle a2 = world.Add(RigidColliderDescription(bodyA, sphere, localA1));

		Expect((int)a2 == (int)a1, "A removed collider's index is reused by the next collider");

		Expect(HoldsExactly(world.rigidbodies.GetAttachedColliders(bodyA), { a0, a2 }),
			"The new collider is in its body's list");

		// ------ Removing a body -------
		// Body A is the first body of its set, so removing it moves body B into its place.
		world.Remove(bodyA);

		Expect(HoldsExactly(world.rigidbodies.GetAttachedColliders(bodyB), { b0 }) &&
			world.colliders.colliders[b0].owner.GetOwnerHandle() == (int)bodyB,
			"Removing a body leaves the colliders of the other bodies with their own body");

		// Body A's two colliders must be gone: their indices are the next two handed out.
		const ColliderHandle s1 = world.Add(RigidColliderDescription(sphere, staticPose));
		const ColliderHandle s2 = world.Add(RigidColliderDescription(sphere, staticPose));

		Expect(((int)s1 == (int)a0 && (int)s2 == (int)a2) || ((int)s1 == (int)a2 && (int)s2 == (int)a0),
			"Removing a body removes its colliders: their indices are reused");

		for (int i = 0; i < 5; i++)
		{
			world.TimeStep(0.02f);
		}

		Expect(PosesMatch(world.colliders.worldPose[b0], world.GetReference(bodyB).GetPose() * localB0),
			"After its body was moved in memory, a collider still follows it");
	}

	// ------ Checks made while the simulation runs -------

	int CollisionsScene::FindSceneCollider(ColliderHandle handle) const
	{
		for (int i = 0; i < sceneColliders.size(); i++)
		{
			if ((int)sceneColliders[i].handle == (int)handle)
				return i;
		}

		return -1;
	}

	Math::Bounds CollisionsScene::ComputeColliderBounds(const SceneCollider& collider) const
	{
		return physicsWorld->shapes.ComputeBounds(physicsWorld->colliders.colliders[collider.handle].shape,
			physicsWorld->colliders.worldPose[collider.handle]);
	}

	std::vector<CollisionsScene::ScenePair> CollisionsScene::FindExpectedPairs() const
	{
		std::vector<Math::Bounds> bounds;
		for (int i = 0; i < sceneColliders.size(); i++)
		{
			bounds.push_back(ComputeColliderBounds(sceneColliders[i]));
		}

		std::vector<ScenePair> pairs;
		for (int i = 0; i < sceneColliders.size(); i++)
		{
			for (int j = i + 1; j < sceneColliders.size(); j++)
			{
				const SceneCollider& a = sceneColliders[i];
				const SceneCollider& b = sceneColliders[j];

				// Two static colliders never make a pair.
				if (a.isStatic && b.isStatic)
					continue;

				// Two colliders of one body are left out: whether the broad phase reports those is checked nowhere.
				if (!a.isStatic && !b.isStatic && (int)a.body == (int)b.body)
					continue;

				if (bounds[i].Overlaps(bounds[j]))
				{
					pairs.push_back(ScenePair{ i, j });
				}
			}
		}

		return pairs;
	}

	bool CollisionsScene::WorldPairsMatch(const std::vector<ScenePair>& expected) const
	{
		const std::vector<BroadPhasePair>& worldPairs = physicsWorld->broadPhase.GetPairs();
		std::vector<bool> found(expected.size(), false);

		for (int p = 0; p < worldPairs.size(); p++)
		{
			const int a = FindSceneCollider(worldPairs[p].colA);
			const int b = FindSceneCollider(worldPairs[p].colB);

			// A pair with a collider the scene doesn't know: a removed one, for example.
			if (a < 0 || b < 0)
				return false;

			const SceneCollider& colliderA = sceneColliders[a];
			const SceneCollider& colliderB = sceneColliders[b];

			if (!colliderA.isStatic && !colliderB.isStatic && (int)colliderA.body == (int)colliderB.body)
				continue;

			// It must be one of the expected pairs, in either order, and not reported twice.
			bool matched = false;
			for (int e = 0; e < expected.size(); e++)
			{
				const bool same = (expected[e].a == a && expected[e].b == b) || (expected[e].a == b && expected[e].b == a);

				if (same && !found[e])
				{
					found[e] = true;
					matched = true;
					break;
				}
			}

			if (!matched)
				return false;
		}

		// Every expected pair must have been reported.
		for (int e = 0; e < found.size(); e++)
		{
			if (!found[e])
				return false;
		}

		return true;
	}

	void CollisionsScene::UpdatePairStates()
	{
		const std::vector<BroadPhasePair>& worldPairs = physicsWorld->broadPhase.GetPairs();

		pairStates.assign(sceneColliders.size(), PairState::None);
		overlappingPairCount = 0;
		sameBodyPairCount = 0;

		for (int p = 0; p < worldPairs.size(); p++)
		{
			const int a = FindSceneCollider(worldPairs[p].colA);
			const int b = FindSceneCollider(worldPairs[p].colB);

			// The pairs are from the last step. A collider removed since then is no longer in the scene.
			if (a < 0 || b < 0)
				continue;

			const SceneCollider& colliderA = sceneColliders[a];
			const SceneCollider& colliderB = sceneColliders[b];

			if (!colliderA.isStatic && !colliderB.isStatic && (int)colliderA.body == (int)colliderB.body)
			{
				sameBodyPairCount++;

				// Overlapping another body's collider is the stronger state, so it is kept.
				if (pairStates[a] == PairState::None) pairStates[a] = PairState::SameBody;
				if (pairStates[b] == PairState::None) pairStates[b] = PairState::SameBody;
			}
			else
			{
				overlappingPairCount++;

				pairStates[a] = PairState::Overlapping;
				pairStates[b] = PairState::Overlapping;
			}
		}
	}

	bool CollisionsScene::OwnerMatches(const OwnerHandle& owner, const SceneCollider& collider) const
	{
		if (collider.isStatic)
			return owner.GetOwnerType() == OwnerType::None;

		return owner.GetOwnerType() == OwnerType::Rigidbody && owner.GetOwnerHandle() == (int)collider.body;
	}

	Math::Pose CollisionsScene::GetMassPose(const SceneCollider& collider) const
	{
		if (collider.isStatic)
			return Math::Pose::Identity();

		return physicsWorld->GetReference(collider.body).GetRigidbodyPose();
	}

	int CollisionsScene::FindColliderOfOwner(const OwnerHandle& owner, const Math::Vector3& worldPoint) const
	{
		int nearest = -1;
		float nearestDistance = FLT_MAX;

		for (int i = 0; i < sceneColliders.size(); i++)
		{
			if (!OwnerMatches(owner, sceneColliders[i]))
				continue;

			// Distance from the point to the collider's bounds: 0 when it is inside them.
			const Math::Bounds bounds = ComputeColliderBounds(sceneColliders[i]);
			const float distance = Math::Vector3::Distance(worldPoint, bounds.Clamp(worldPoint));

			if (distance < nearestDistance)
			{
				nearest = i;
				nearestDistance = distance;
			}
		}

		return nearest;
	}

	std::vector<CollisionsScene::ExpectedContact> CollisionsScene::FindExpectedSphereContacts() const
	{
		std::vector<ExpectedContact> expected;

		for (int i = 0; i < sceneColliders.size(); i++)
		{
			for (int j = i + 1; j < sceneColliders.size(); j++)
			{
				const SceneCollider& a = sceneColliders[i];
				const SceneCollider& b = sceneColliders[j];

				// The narrow phase skips the same pairs as the broad phase, and two colliders of one body.
				if (a.isStatic && b.isStatic)
					continue;

				if (!a.isStatic && !b.isStatic && (int)a.body == (int)b.body)
					continue;

				const Sphere* sphereA = std::get_if<Sphere>(&a.shape);
				const Sphere* sphereB = std::get_if<Sphere>(&b.shape);

				if (sphereA == nullptr || sphereB == nullptr)
					continue;

				// The narrow phase uses the colliders' poses from the end of the last step, which are the current ones.
				const Math::Vector3 centerA = physicsWorld->colliders.worldPose[a.handle].position;
				const Math::Vector3 centerB = physicsWorld->colliders.worldPose[b.handle].position;

				const float distance = Math::Vector3::Distance(centerA, centerB);
				const float radiusSum = sphereA->radius + sphereB->radius;

				// Touching counts as a contact, with a depth of 0.
				if (distance > radiusSum || distance < 1e-6f)
					continue;

				const Math::Vector3 normal = (centerB - centerA) / distance;

				expected.push_back(ExpectedContact{ i, j, normal,
					centerA + sphereA->radius * normal,
					centerB - sphereB->radius * normal });
			}
		}

		return expected;
	}

	bool CollisionsScene::WorldSphereContactsMatch(const std::vector<ExpectedContact>& expected, std::string& mismatch) const
	{
		const std::vector<RigidContactManifold>& contacts = physicsWorld->narrowPhase.GetRigidContacts();
		std::vector<bool> found(expected.size(), false);

		for (int c = 0; c < contacts.size(); c++)
		{
			const RigidContactManifold& contact = contacts[c];

			if (contact.pointCount < 1)
			{
				mismatch = "A contact has no points";
				return false;
			}

			// The points are stored in each body's mass frame from before the step. Find that frame through any collider of the owner.
			int anyA = -1;
			int anyB = -1;
			for (int i = 0; i < sceneColliders.size(); i++)
			{
				if (anyA < 0 && OwnerMatches(contact.ownerA, sceneColliders[i])) anyA = i;
				if (anyB < 0 && OwnerMatches(contact.ownerB, sceneColliders[i])) anyB = i;
			}

			if (anyA < 0 || anyB < 0)
			{
				mismatch = "A contact names a body the scene doesn't know";
				return false;
			}

			const Math::Vector3 worldA = preStepMassPoses[anyA].LocalToWorld(contact.points[0].localPointA);
			const Math::Vector3 worldB = preStepMassPoses[anyB].LocalToWorld(contact.points[0].localPointB);

			// Which of the owner's colliders: the one nearest to the point.
			const int indexA = FindColliderOfOwner(contact.ownerA, worldA);
			const int indexB = FindColliderOfOwner(contact.ownerB, worldB);

			if (indexA < 0 || indexB < 0)
			{
				mismatch = "A contact's collider couldn't be found";
				return false;
			}

			// Only contacts between two spheres are checked: those are the ones the scene works out itself.
			if (std::get_if<Sphere>(&sceneColliders[indexA].shape) == nullptr || std::get_if<Sphere>(&sceneColliders[indexB].shape) == nullptr)
				continue;

			if (contact.pointCount != 1)
			{
				mismatch = TextFormat("A contact between two spheres has %d points instead of 1", contact.pointCount);
				return false;
			}

			// The expected contact between the same two colliders, in the order the world reports them.
			int match = -1;
			bool swapped = false;

			for (int e = 0; e < expected.size() && match < 0; e++)
			{
				if (found[e])
					continue;

				if (expected[e].a == indexA && expected[e].b == indexB)
				{
					match = e;
				}
				else if (expected[e].a == indexB && expected[e].b == indexA)
				{
					match = e;
					swapped = true;
				}
			}

			if (match < 0)
			{
				mismatch = "The world has a contact between two spheres the scene didn't expect to touch";
				return false;
			}

			found[match] = true;

			const ExpectedContact& e = expected[match];
			const Math::Vector3 normal = swapped ? -e.normal : e.normal;
			const Math::Vector3 pointA = swapped ? e.pointB : e.pointA;
			const Math::Vector3 pointB = swapped ? e.pointA : e.pointB;

			if (Math::Vector3::Distance(contact.normal, normal) > kContactTolerance)
			{
				mismatch = "A contact's normal does not point from its first sphere towards its second";
				return false;
			}

			if (Math::Vector3::Distance(worldA, pointA) > kContactTolerance || Math::Vector3::Distance(worldB, pointB) > kContactTolerance)
			{
				mismatch = "A contact's points are not on the surfaces of its two spheres";
				return false;
			}
		}

		for (int e = 0; e < found.size(); e++)
		{
			if (!found[e])
			{
				mismatch = "Two spheres overlap but the world has no contact for them";
				return false;
			}
		}

		return true;
	}

	void CollisionsScene::UpdateContactViews()
	{
		contactViews.clear();
		inContact.assign(sceneColliders.size(), false);
		deepestContact = 0.0f;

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
			const Math::Pose massPoseA = contact.ownerA.GetOwnerType() == OwnerType::Rigidbody
				? physicsWorld->GetReference(RigidbodyHandle(contact.ownerA.GetOwnerHandle())).GetRigidbodyPose()
				: Math::Pose::Identity();
			const Math::Pose massPoseB = contact.ownerB.GetOwnerType() == OwnerType::Rigidbody
				? physicsWorld->GetReference(RigidbodyHandle(contact.ownerB.GetOwnerHandle())).GetRigidbodyPose()
				: Math::Pose::Identity();

			for (int i = 0; i < contact.pointCount; i++)
			{
				ContactView view = {};
				view.pointA = massPoseA.LocalToWorld(contact.points[i].localPointA);
				view.pointB = massPoseB.LocalToWorld(contact.points[i].localPointB);
				view.normal = contact.normal;
				view.depth = Math::Vector3::Dot(view.pointA - view.pointB, view.normal);

				// The contact names owners, not colliders: take the owner's collider nearest to the point.
				view.colliderA = FindColliderOfOwner(contact.ownerA, view.pointA);
				view.colliderB = FindColliderOfOwner(contact.ownerB, view.pointB);

				if (view.colliderA >= 0) inContact[view.colliderA] = true;
				if (view.colliderB >= 0) inContact[view.colliderB] = true;

				deepestContact = std::fmax(deepestContact, view.depth);

				contactViews.push_back(view);
			}
		}
	}

	void CollisionsScene::MeasureColliderPoseError(float& positionError, float& rotationError) const
	{
		positionError = 0.0f;
		rotationError = 0.0f;

		for (int i = 0; i < sceneColliders.size(); i++)
		{
			const SceneCollider& collider = sceneColliders[i];

			// A static collider stays at the pose it was given. Any other is at its local pose, seen from its body.
			const Math::Pose expected = collider.isStatic
				? collider.localPose
				: physicsWorld->GetReference(collider.body).GetPose() * collider.localPose;

			const Math::Pose& actual = physicsWorld->colliders.worldPose[collider.handle];

			positionError = std::fmax(positionError, PositionError(actual, expected));
			rotationError = std::fmax(rotationError, RotationError(actual, expected));
		}
	}

	// ------ Scene -------

	void CollisionsScene::Unload()
	{
		printf("[%s] Unloading Scene...\n", GetSceneName().c_str());

		SceneBase::Unload();

		// The handles belong to the world that is about to be deleted.
		sceneColliders = {};
		spawnedBodies = {};
		checks = {};

		if (physicsWorld != nullptr)
		{
			delete physicsWorld;
			physicsWorld = nullptr;
		}
	}

	void CollisionsScene::Start()
	{
		printf("[%s] Scene Start\n", GetSceneName().c_str());
	}

	void CollisionsScene::FixedUpdate(float fixedDt)
	{
		if (paused)
			return;

		// The step finds its pairs and contacts first, from the poses the colliders have right now.
		// So what to expect has to be worked out before stepping.
		const std::vector<ScenePair> expectedPairs = FindExpectedPairs();
		const std::vector<ExpectedContact> expectedContacts = FindExpectedSphereContacts();

		// The contacts store their points in the bodies' frames from before the step, so keep those too.
		preStepMassPoses.clear();
		for (int i = 0; i < sceneColliders.size(); i++)
		{
			preStepMassPoses.push_back(GetMassPose(sceneColliders[i]));
		}

		physicsWorld->TimeStep(fixedDt);

		checkedStepCount++;
		if (!WorldPairsMatch(expectedPairs))
		{
			wrongStepCount++;
		}

		checkedContactStepCount++;
		std::string mismatch;
		const bool contactsMatched = WorldSphereContactsMatch(expectedContacts, mismatch);

		if (!contactsMatched)
		{
			wrongContactStepCount++;
			lastContactMismatch = mismatch;

			if (previousContactStepMatched)
			{
				printf("[%s] Sphere contacts differ from the expected ones from step %d: %s\n", GetSceneName().c_str(), checkedContactStepCount, mismatch.c_str());
			}
		}

		previousContactStepMatched = contactsMatched;

		// After the checks: removing bodies changes the lists they compare.
		RemoveFallenBodies();
	}

	void CollisionsScene::Update(float dt)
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

		// 1 to 7: spawn a set of bodies.
		if (IsKeyPressed(KEY_ONE)) SpawnSpheres();
		if (IsKeyPressed(KEY_TWO)) SpawnSpheresOnStatics();
		if (IsKeyPressed(KEY_THREE)) SpawnBoxStack();
		if (IsKeyPressed(KEY_FOUR)) SpawnCapsules();
		if (IsKeyPressed(KEY_FIVE)) SpawnMixed();
		if (IsKeyPressed(KEY_SIX)) SpawnOnRamp();
		if (IsKeyPressed(KEY_SEVEN)) SpawnRain();

		// X: remove the last spawned body. C: remove them all.
		if (IsKeyPressed(KEY_X) && !spawnedBodies.empty())
		{
			RemoveSpawnedBody(spawnedBodies.back());
		}

		if (IsKeyPressed(KEY_C))
		{
			ClearSpawnedBodies();
		}

		// Arrows, page up and page down: move the probe.
		MoveProbe();
	}

	// ------ Drawing -------

	void CollisionsScene::DrawSceneCollider(const SceneCollider& collider, PairState pairState, bool isInContact) const
	{
		// The shape is drawn where the engine has the collider, not where the scene expects it.
		// It is filled while it is in contact with another collider.
		const Math::Pose& pose = physicsWorld->colliders.worldPose[collider.handle];

		PushPose(pose);
		std::visit([&](const auto& shape) { DrawShapeWires(shape, collider.color); }, collider.shape);
		if (isInContact)
		{
			std::visit([&](const auto& shape) { DrawShapeSolid(shape, collider.color); }, collider.shape);
		}
		rlPopMatrix();

		// The collider's bounds in world space, the way the broad phase gets them.
		// Their color shows what the broad phase's pairs say about this collider.
		Color boundsColor = kNoPairColor;
		if (pairState == PairState::Overlapping) boundsColor = kOverlappingColor;
		if (pairState == PairState::SameBody) boundsColor = kSameBodyColor;

		const Math::Bounds bounds = ComputeColliderBounds(collider);
		const Math::Vector3 center = bounds.Center();
		const Math::Vector3 halfSize = bounds.Extents();
		DrawCubeWires(ToRaylib(center), 2.0f * halfSize.x, 2.0f * halfSize.y, 2.0f * halfSize.z, boundsColor);

		if (collider.isStatic)
			return;

		// The axes of the collider's body, at the body's origin: X red, Y green, Z blue.
		PushPose(physicsWorld->GetReference(collider.body).GetPose());

		const ::Vector3 origin = { 0.0f, 0.0f, 0.0f };
		const float axisLength = 0.5f;
		DrawLine3D(origin, { axisLength, 0.0f, 0.0f }, RED);
		DrawLine3D(origin, { 0.0f, axisLength, 0.0f }, GREEN);
		DrawLine3D(origin, { 0.0f, 0.0f, axisLength }, BLUE);

		rlPopMatrix();
	}

	void CollisionsScene::DrawContact(const ContactView& contact) const
	{
		// A dot on each surface, and the line between them: its length is how deep the two overlap.
		DrawSphere(ToRaylib(contact.pointA), 0.05f, kContactPointColor);
		DrawSphere(ToRaylib(contact.pointB), 0.05f, kContactPointColor);
		DrawLine3D(ToRaylib(contact.pointA), ToRaylib(contact.pointB), kContactDepthColor);

		// The normal, from the middle of the contact, pointing from A towards B.
		const Math::Vector3 middle = 0.5f * (contact.pointA + contact.pointB);
		const Math::Vector3 tip = middle + kContactNormalLength * contact.normal;

		DrawLine3D(ToRaylib(middle), ToRaylib(tip), kContactNormalColor);
		DrawSphere(ToRaylib(tip), 0.03f, kContactNormalColor);
	}

	void CollisionsScene::Render(float dt)
	{
		ClearBackground(RAYWHITE);

		BeginMode3D(camera);

		UpdatePairStates();
		UpdateContactViews();

		for (int i = 0; i < sceneColliders.size(); i++)
		{
			DrawSceneCollider(sceneColliders[i], pairStates[i], inContact[i]);
		}

		for (int i = 0; i < contactViews.size(); i++)
		{
			DrawContact(contactViews[i]);
		}

		// A line between the two colliders of every pair the broad phase found.
		const std::vector<BroadPhasePair>& worldPairs = physicsWorld->broadPhase.GetPairs();
		for (int p = 0; p < worldPairs.size(); p++)
		{
			const int a = FindSceneCollider(worldPairs[p].colA);
			const int b = FindSceneCollider(worldPairs[p].colB);

			if (a < 0 || b < 0)
				continue;

			const SceneCollider& colliderA = sceneColliders[a];
			const SceneCollider& colliderB = sceneColliders[b];

			const bool sameBody = !colliderA.isStatic && !colliderB.isStatic && (int)colliderA.body == (int)colliderB.body;

			DrawLine3D(
				ToRaylib(physicsWorld->colliders.worldPose[colliderA.handle].position),
				ToRaylib(physicsWorld->colliders.worldPose[colliderB.handle].position),
				sameBody ? kSameBodyColor : kOverlappingColor);
		}

		DrawGrid(40, 1.0f);

		EndMode3D();
	}

	void CollisionsScene::RenderGUI(float dt)
	{
		Quanta::Sandbox::GUIUtilities::VerticalLayout layout = Quanta::Sandbox::GUIUtilities::VerticalLayout(10, 50, { 5.0f, 5.0f, 5.0f, 5.0f }, 540, 5, 100);
		layout.rowHeight = 20.0f;

		GUIUtilities::GUIElements::GuiSliderBarInt(layout, "Substeps", &physicsWorld->options.solverSubsteps, 0, 32);
		GUIUtilities::GUIElements::GuiVector3(layout, "Gravity", reinterpret_cast<::Vector3*>(&physicsWorld->options.gravity));

		layout.Space(10.0f);

		if (GUIUtilities::GUIElements::GuiButton(layout, paused ? "Simulate" : "Pause"))
		{
			this->paused = !this->paused;
		}

		if (GUIUtilities::GUIElements::GuiButton(layout, "Reset"))
		{
			this->paused = true;
			this->Unload();
			this->Load();
		}

		layout.Space(10.0f);

		// The keys.
		GuiLabel(layout.Next(), "1: spheres on spheres            2: spheres on the static sphere and capsule");
		GuiLabel(layout.Next(), "3: a stack of boxes              4: capsules lying, crossed and standing");
		GuiLabel(layout.Next(), "5: a box, a capsule and a sphere 6: shapes on the ramp");
		GuiLabel(layout.Next(), "7: a rain of random shapes       X: remove the last body, C: remove all");
		GuiLabel(layout.Next(), "Arrows, PgUp, PgDn: move the black sphere (while simulating)");
		GuiLabel(layout.Next(), TextFormat("Last spawned: %s  (%d bodies)", lastSpawnedSet.empty() ? "nothing yet" : lastSpawnedSet.c_str(), (int)spawnedBodies.size()));

		layout.Space(10.0f);

		const int labelColor = GuiGetStyle(LABEL, TEXT_COLOR_NORMAL);

		// What the last step found.
		GuiLabel(layout.Next(), TextFormat("Pairs: %d between bodies, %d within one body", overlappingPairCount, sameBodyPairCount));
		GuiLabel(layout.Next(), TextFormat("Contacts: %d (%d points), deepest overlap %.4f m",
			(int)physicsWorld->narrowPhase.GetRigidContacts().size(), (int)contactViews.size(), deepestContact));

		GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, ColorToInt(kOverlappingColor));
		GuiLabel(layout.Next(), "Red bounds: in a pair with another body. Gold: only with its own body");
		GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, ColorToInt(kContactNormalColor));
		GuiLabel(layout.Next(), "Filled: in contact. Dots: contact points. Blue line: normal from A to B");
		GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, labelColor);

		layout.Space(10.0f);

		// Checked every step.
		GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, ColorToInt(wrongStepCount == 0 ? DARKGREEN : RED));
		GuiLabel(layout.Next(), TextFormat("%s  Pairs match the overlapping bounds (%d of %d steps wrong)",
			wrongStepCount == 0 ? "PASS" : "FAIL", wrongStepCount, checkedStepCount));

		GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, ColorToInt(wrongContactStepCount == 0 ? DARKGREEN : RED));
		GuiLabel(layout.Next(), TextFormat("%s  Sphere contacts match the expected ones (%d of %d steps wrong)",
			wrongContactStepCount == 0 ? "PASS" : "FAIL", wrongContactStepCount, checkedContactStepCount));
		if (wrongContactStepCount > 0)
		{
			GuiLabel(layout.Next(), TextFormat("      Last difference: %s", lastContactMismatch.c_str()));
		}

		// Checked every frame.
		float positionError = 0.0f;
		float rotationError = 0.0f;
		MeasureColliderPoseError(positionError, rotationError);

		const bool followsBodies = positionError <= kPositionTolerance && rotationError <= kRotationTolerance;

		GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, ColorToInt(followsBodies ? DARKGREEN : RED));
		GuiLabel(layout.Next(), TextFormat("%s  Colliders are at their bodies (off by %.5f m, %.5f rad)",
			followsBodies ? "PASS" : "FAIL", positionError, rotationError));
		GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, labelColor);

		// Checked on load.
		const int passedCount = PassedCheckCount();

		GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, ColorToInt(passedCount == (int)checks.size() ? DARKGREEN : RED));
		GuiLabel(layout.Next(), TextFormat("Checks passed on load: %d of %d", passedCount, (int)checks.size()));
		GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, labelColor);

		if (GUIUtilities::GUIElements::GuiButton(layout, showAllChecks ? "Show the failed checks only" : "Show all checks"))
		{
			showAllChecks = !showAllChecks;
		}

		// One line per check, green or red.
		for (int i = 0; i < checks.size(); i++)
		{
			if (checks[i].passed && !showAllChecks)
				continue;

			GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, ColorToInt(checks[i].passed ? DARKGREEN : RED));
			GuiLabel(layout.Next(), TextFormat("%s  %s", checks[i].passed ? "PASS" : "FAIL", checks[i].description.c_str()));
		}
		GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, labelColor);

		// Outline box
		GuiGroupBox(layout.GetLayoutRect(), "Collision Tests");
	}
}
