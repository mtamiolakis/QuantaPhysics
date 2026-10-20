#include "SoftContactsScene.h"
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
		constexpr float kProbeSpeed = 2.0f;
		constexpr float kProbeRadius = 0.4f;

		// Bodies that fall below this height have left the floor.
		constexpr float kFallenHeight = -10.0f;

		// The floor: its top is at height 0. The softbodies rest on the world bounds' floor, at the same height.
		const Math::Vector3 kFloorExtents(25.0f, 0.5f, 12.0f);

		// Ramps are thin boxes.
		constexpr float kRampHalfThickness = 0.15f;

		// Colors of the bounds: in a pair, a softbody's, a rigidbody's, a static collider's.
		const Color kPairBoundsColor = RED;
		const Color kSoftBoundsColor = PURPLE;
		const Color kRigidBoundsColor = DARKGREEN;
		const Color kStaticBoundsColor = GRAY;

		// Colors of the lines between the colliders of a pair, by what they join. Indexed by PairKind.
		const Color kPairColors[3] = { DARKGREEN, ORANGE, MAGENTA };
		const char* kPairNames[3] = { "rigid - rigid", "rigid - soft", "soft - soft" };

		// Contacts: the points on the two surfaces, the line between them and the normal.
		const Color kContactPointColor = MAGENTA;
		const Color kContactDepthColor = RED;
		const Color kContactNormalColor = DARKBLUE;
		constexpr float kContactNormalLength = 0.3f;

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
	}

	SoftContactsScene::SoftContactsScene()
		: SceneBase()
	{}

	SoftContactsScene::~SoftContactsScene()
	{
		if (isLoaded)
		{
			Unload();
		}
	}

	std::string SoftContactsScene::GetSceneName() const
	{
		return "Soft Contacts";
	}

	void SoftContactsScene::Load()
	{
		printf("[%s] Loading Scene...\n", GetSceneName().c_str());

		SceneBase::Load();

		// Setup camera object
		this->camera = {};
		this->camera.up = { 0.0f, 1.0f, 0.0f };
		this->camera.target = { 0.0f, 1.0f, 0.0f };
		this->camera.fovy = 45.0f;
		this->camera.projection = CAMERA_PERSPECTIVE;

		radius = 30.0f;
		alpha = 0.0f;
		beta = 0.5f;
		paused = true;

		// Load physics. The softbodies rest on the floor collider through their particle contacts.
		// The world bounds' floor is well below it, only to catch a softbody that falls through.
		physicsWorld = new PhysicsWorld();

		physicsWorld->options.gravity = Math::Vector3(0.0f, -9.81f, 0.0f);
		physicsWorld->options.worldBounds.min = Math::Vector3(-50.0f, -5.0f, -50.0f);
		physicsWorld->options.worldBounds.max = Math::Vector3(50.0f, 50.0f, 50.0f);

		CreateMaterials();

		// The meshes, scaled to about a metre or two. Jelly and Torus are made with Z up: turned so Y is up.
		const Math::Quaternion zUpToYUp = Math::Quaternion::Euler(-90.0f, 0.0f, 0.0f);

		LoadMesh(kBall, "./resources/Ball.msh", 0.5f, 1.0f, Math::Quaternion::Identity());
		LoadMesh(kJelly, "./resources/Jelly.msh", 0.4f, 2.0f, zUpToYUp);
		LoadMesh(kTorus, "./resources/Torus.msh", 0.5f, 1.0f, zUpToYUp);
		LoadMesh(kLiver, "./resources/Liver.msh", 1.5f, 3.0f, Math::Quaternion::Identity());

		worldColliders = {};
		contactViews = {};

		AddFloor();
		AddProbe();

		ApplySoftMaterial();

		for (int i = 0; i < kExhibitCount; i++)
		{
			exhibits[i] = Exhibit{};
		}

		exhibits[kSoftOnStatic] = { "Soft on static", "Soft balls dropped onto a static sphere and a static capsule", Math::Vector3(-12.0f, 0.0f, 0.0f) };
		exhibits[kSoftOnRamp] = { "Soft on ramps", "Jellies dropped onto 25 degree ramps of ice (slides) and rubber (holds)", Math::Vector3(-6.0f, 0.0f, 0.0f) };
		exhibits[kRigidOnSoft] = { "Rigid on soft", "A box, a sphere and a capsule dropped onto a soft torus", Math::Vector3(0.0f, 0.0f, 0.0f) };
		exhibits[kLiverAndProbe] = { "Liver and probe", "A liver hanging from links: push it with the probe (WASD, Q and E)", Math::Vector3(6.0f, 0.0f, 0.0f) };
		exhibits[kSoftOnSoft] = { "Soft on soft", "A ball dropped onto a jelly, and a torus onto the ball", Math::Vector3(12.0f, 0.0f, 0.0f) };
	}

	void SoftContactsScene::Unload()
	{
		printf("[%s] Unloading Scene...\n", GetSceneName().c_str());

		SceneBase::Unload();

		// The handles belong to the world that is about to be deleted.
		for (int i = 0; i < kExhibitCount; i++)
		{
			exhibits[i] = Exhibit{};
		}

		for (int i = 0; i < kMeshCount; i++)
		{
			meshes[i] = SoftbodyDescription();
			meshEdgeLength[i] = 0.0f;
		}

		worldColliders = {};
		contactViews = {};

		if (physicsWorld != nullptr)
		{
			delete physicsWorld;
			physicsWorld = nullptr;
		}
	}

	void SoftContactsScene::Start()
	{
		printf("[%s] Scene Start\n", GetSceneName().c_str());
	}

	// ------ Building -------

	bool SoftContactsScene::LoadMesh(MeshIndex index, const std::string& path, float scale, float mass, const Math::Quaternion& rotation)
	{
		Quanta::Utilities::MshImportOptions importOptions = {};
		importOptions.scaleFactor = scale;

		const Quanta::Utilities::TetrahedralMesh tetMesh = ImportTetMesh(path, importOptions);
		if (tetMesh.VertexCount() == 0)
		{
			meshes[index] = SoftbodyDescription();
			return false;
		}

		// The conversion wants one mass per submesh: the total is split evenly between them.
		const int subMeshCount = (int)tetMesh.SubMeshCount();
		Quanta::Utilities::SoftbodyConversionOptions conversionOptions
		{
			std::vector<float>(subMeshCount, mass / (float)subMeshCount),
			Quanta::Utilities::SoftbodyConversionOptions::MassDistribution::Uniform,
			Quanta::Utilities::SoftbodyConversionOptions::SubMeshConnection::Weld
		};

		SoftbodyDescription desc = ConvertToSoftbody(tetMesh, conversionOptions);
		if (desc.particles.empty())
		{
			meshes[index] = SoftbodyDescription();
			return false;
		}

		// Turned upright, then moved so the center of its bounds is at the origin.
		// The constraints keep their rest lengths and volumes, which don't change when the mesh is moved or turned.
		Math::Vector3 min(FLT_MAX, FLT_MAX, FLT_MAX);
		Math::Vector3 max(-FLT_MAX, -FLT_MAX, -FLT_MAX);

		for (ParticleDescription& particle : desc.particles)
		{
			particle.position = rotation.Rotate(particle.position);

			min.x = std::fmin(min.x, particle.position.x); max.x = std::fmax(max.x, particle.position.x);
			min.y = std::fmin(min.y, particle.position.y); max.y = std::fmax(max.y, particle.position.y);
			min.z = std::fmin(min.z, particle.position.z); max.z = std::fmax(max.z, particle.position.z);
		}

		const Math::Vector3 center = 0.5f * (min + max);
		for (ParticleDescription& particle : desc.particles)
		{
			particle.position = particle.position - center;
		}

		// The average edge length: how far apart neighbouring particles are.
		float edgeSum = 0.0f;
		for (const DistanceConstraintDescription& edge : desc.distanceConstraints)
		{
			edgeSum += edge.restDistance;
		}

		meshEdgeLength[index] = desc.distanceConstraints.empty() ? 0.05f : edgeSum / (float)desc.distanceConstraints.size();

		printf("[%s] %s: %d particles, average edge length %.3f m\n", GetSceneName().c_str(), path.c_str(), (int)desc.particles.size(), meshEdgeLength[index]);

		meshes[index] = desc;
		return true;
	}

	float SoftContactsScene::MeshBottom(MeshIndex mesh) const
	{
		float bottom = 0.0f;
		for (const ParticleDescription& particle : meshes[mesh].particles)
		{
			bottom = std::fmin(bottom, particle.position.y);
		}

		return -bottom;
	}

	void SoftContactsScene::CreateMaterials()
	{
		// Arguments: static friction, kinetic friction, restitution, rolling resistance.
		// Friction is combined as the square root of the product with the softbody's material (material 0: 0.6, 0.5).
		floorMaterial = physicsWorld->Add(SurfaceMaterialDescription(0.6f, 0.5f, 0.0f, 0.0f));
		steelMaterial = physicsWorld->Add(SurfaceMaterialDescription(0.3f, 0.2f, 0.0f, 0.0f));
		woodMaterial = physicsWorld->Add(SurfaceMaterialDescription(0.5f, 0.4f, 0.0f, 0.0f));
		iceMaterial = physicsWorld->Add(SurfaceMaterialDescription(0.05f, 0.03f, 0.0f, 0.0f));
		rubberMaterial = physicsWorld->Add(SurfaceMaterialDescription(1.0f, 0.9f, 0.0f, 0.0f));
	}

	void SoftContactsScene::AddStaticCollider(std::vector<SceneCollider>& into, const AnyShape& shape, const Math::Pose& worldPose, SurfaceMaterialHandle material, Color color)
	{
		const ShapeHandle shapeHandle = std::visit([&](const auto& s) { return physicsWorld->Add(s); }, shape);
		const ColliderHandle handle = physicsWorld->Add(RigidColliderDescription(shapeHandle, worldPose, material));

		into.push_back(SceneCollider{ handle, shapeHandle, shape, color, true, RigidbodyHandle(0) });
	}

	Math::Pose SoftContactsScene::AddRamp(Exhibit& exhibit, const Math::Vector3& center, float angle, float halfLength, float halfWidth, SurfaceMaterialHandle material, Color color)
	{
		const float radians = angle * DEG2RAD;
		const float height = halfLength * sinf(radians) + kRampHalfThickness * cosf(radians) + 0.02f;

		const Math::Pose ramp(Math::Vector3(center.x, height, center.z), Math::Quaternion::Euler(0.0f, 0.0f, angle));
		AddStaticCollider(exhibit.staticColliders, Box(Math::Vector3(halfLength, kRampHalfThickness, halfWidth)), ramp, material, color);

		return ramp;
	}

	RigidbodyHandle SoftContactsScene::SpawnBody(Exhibit& exhibit, const AnyShape& shape, float mass, const Math::Pose& pose, SurfaceMaterialHandle material, Color color)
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

	void SoftContactsScene::SpawnSoftbody(Exhibit& exhibit, MeshIndex mesh, const Math::Vector3& position, Color color)
	{
		if (meshes[mesh].particles.empty())
			return;

		// Every particle collides, as a sphere of a share of the mesh's edge length. Only particle collisions exist so far,
		// and no self collision.
		const float particleRadius = particleRadiusScale * meshEdgeLength[mesh];

		const SoftbodyHandle handle = physicsWorld->Add(meshes[mesh], Math::Pose(position, Math::Quaternion::Identity()));
		const ColliderHandle collider = physicsWorld->Add(SoftColliderDescription(handle, SoftbodyCollisionType::SurfaceParticles, 0.05f, false));

		physicsWorld->GetReference(handle).SetMaterial(0, softMaterial);

		exhibit.softbodies.push_back(SceneSoftbody{ handle, collider, color, particleRadius });
	}

	void SoftContactsScene::AddFloor()
	{
		AddStaticCollider(worldColliders, Box(kFloorExtents),
			Math::Pose(Math::Vector3(0.0f, -kFloorExtents.y, 0.0f), Math::Quaternion::Identity()), floorMaterial, LIGHTGRAY);
	}

	void SoftContactsScene::AddProbe()
	{
		// Kinematic: gravity and contacts don't move it, only the velocity the keys give it. Whatever it touches is pushed away.
		const Sphere sphere{ kProbeRadius };

		RigidbodyDescription desc = {};
		desc.SetMass(1.0f);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(sphere.ComputeUnitInertiaTensor(), Math::Quaternion::Identity());
		desc.SetKinematic(true);

		// Above where the liver lies.
		probeBody = physicsWorld->Add(desc, Math::Pose(Math::Vector3(6.0f, 3.0f, 0.0f), Math::Quaternion::Identity()));

		const ShapeHandle shapeHandle = physicsWorld->Add(sphere);
		const ColliderHandle handle = physicsWorld->Add(RigidColliderDescription(probeBody, shapeHandle, Math::Pose::Identity(), steelMaterial));

		worldColliders.push_back(SceneCollider{ handle, shapeHandle, sphere, DARKGRAY, false, probeBody });
	}

	void SoftContactsScene::GetCameraFloorAxes(Math::Vector3& forward, Math::Vector3& right) const
	{
		// The camera orbits its target at the yaw 'alpha', so it looks along -(sin alpha, 0, cos alpha).
		forward = Math::Vector3(-sinf(alpha), 0.0f, -cosf(alpha));
		right = Math::Vector3(cosf(alpha), 0.0f, -sinf(alpha));
	}

	void SoftContactsScene::MoveProbe()
	{
		// W and S: away from and towards the camera, A and D: left and right as the camera sees it. Q and E: down and up.
		Math::Vector3 forward;
		Math::Vector3 right;
		GetCameraFloorAxes(forward, right);

		Math::Vector3 direction = Math::Vector3::Zero();

		if (IsKeyDown(KEY_W)) direction = direction + forward;
		if (IsKeyDown(KEY_S)) direction = direction - forward;
		if (IsKeyDown(KEY_D)) direction = direction + right;
		if (IsKeyDown(KEY_A)) direction = direction - right;
		if (IsKeyDown(KEY_E)) direction.y += 1.0f;
		if (IsKeyDown(KEY_Q)) direction.y -= 1.0f;

		// Diagonals no faster than straight moves.
		const float length = direction.Length();
		if (length > 1e-6f)
			direction = direction / length;

		// The solver moves the body, so the probe only moves while the simulation runs.
		physicsWorld->GetReference(probeBody).SetLinearVelocity(kProbeSpeed * direction);
	}

	// ------ Exhibits -------

	void SoftContactsScene::SpawnSoftOnStatic(Exhibit& exhibit)
	{
		// A static sphere and a static capsule lying on the floor, a soft ball above each.
		const Math::Vector3 sphereCenter = exhibit.spot + Math::Vector3(-1.5f, 0.8f, 0.0f);
		const Math::Vector3 capsuleCenter = exhibit.spot + Math::Vector3(1.5f, 0.4f, 0.0f);

		AddStaticCollider(exhibit.staticColliders, Sphere{ 0.8f }, Math::Pose(sphereCenter, Math::Quaternion::Identity()), steelMaterial, kStaticColor);
		AddStaticCollider(exhibit.staticColliders, Capsule(0.4f, 2.0f), Math::Pose(capsuleCenter, Math::Quaternion::Euler(90.0f, 0.0f, 0.0f)), steelMaterial, kStaticColor);

		SpawnSoftbody(exhibit, kBall, sphereCenter + Math::Vector3(0.2f, 2.5f, 0.0f), SKYBLUE);
		SpawnSoftbody(exhibit, kBall, capsuleCenter + Math::Vector3(0.0f, 2.5f, 0.0f), BLUE);
	}

	void SoftContactsScene::SpawnSoftOnRamp(Exhibit& exhibit)
	{
		// Two 25 degree ramps side by side, a jelly dropped onto the upper half of each.
		// Combined with the jelly's material: ice gives friction 0.17 (below tan 25 = 0.47, it slides), rubber 0.77 (it holds).
		const Math::Pose ice = AddRamp(exhibit, exhibit.spot + Math::Vector3(0.0f, 0.0f, -1.6f), 25.0f, 2.5f, 1.2f, iceMaterial, SKYBLUE);
		const Math::Pose rubber = AddRamp(exhibit, exhibit.spot + Math::Vector3(0.0f, 0.0f, 1.6f), 25.0f, 2.5f, 1.2f, rubberMaterial, BROWN);

		SpawnSoftbody(exhibit, kJelly, ice.position + Math::Vector3(1.0f, 2.5f, 0.0f), LIME);
		SpawnSoftbody(exhibit, kJelly, rubber.position + Math::Vector3(1.0f, 2.5f, 0.0f), DARKGREEN);

		exhibit.labels.push_back({ ice.position + Math::Vector3(3.0f, 0.5f, 0.0f), "ice" });
		exhibit.labels.push_back({ rubber.position + Math::Vector3(3.0f, 0.5f, 0.0f), "rubber" });
	}

	void SoftContactsScene::SpawnRigidOnSoft(Exhibit& exhibit)
	{
		// A soft torus lying on the floor, and three rigid bodies above it.
		SpawnSoftbody(exhibit, kTorus, exhibit.spot + Math::Vector3(0.0f, MeshBottom(kTorus) + 0.01f, 0.0f), GOLD);

		SpawnBody(exhibit, Box(Math::Vector3(0.3f, 0.3f, 0.3f)), 1.0f, Math::Pose(exhibit.spot + Math::Vector3(-0.5f, 2.0f, 0.0f), Math::Quaternion::Euler(20.0f, 30.0f, 0.0f)), woodMaterial, ORANGE);
		SpawnBody(exhibit, Sphere{ 0.3f }, 1.0f, Math::Pose(exhibit.spot + Math::Vector3(0.5f, 2.8f, 0.2f), Math::Quaternion::Identity()), woodMaterial, RED);
		SpawnBody(exhibit, Capsule(0.15f, 0.8f), 0.5f, Math::Pose(exhibit.spot + Math::Vector3(0.0f, 3.6f, -0.4f), Math::Quaternion::Euler(0.0f, 0.0f, 80.0f)), woodMaterial, MAROON);
	}

	void SoftContactsScene::SpawnLiverAndProbe(Exhibit& exhibit)
	{
		// The liver, hanging with its lowest point about a metre above the floor, from links to points above its top.
		SpawnSoftbody(exhibit, kLiver, exhibit.spot + Math::Vector3(0.0f, MeshBottom(kLiver) + 1.0f, 0.0f), { 160, 50, 50, 255 });
		SuspendSoftbody(exhibit, 8, 0.4f);

		// Put the probe back, beside the liver at its height, towards the camera.
		const RigidbodyRef probe = physicsWorld->GetReference(probeBody);
		probe.SetPosition(exhibit.spot + Math::Vector3(0.0f, MeshBottom(kLiver) + 1.0f, 2.0f));
		probe.SetLinearVelocity(Math::Vector3::Zero());
	}

	void SoftContactsScene::SuspendSoftbody(Exhibit& exhibit, int count, float length)
	{
		if (exhibit.softbodies.empty())
			return;

		const SceneSoftbody& softbody = exhibit.softbodies.back();
		const SoftbodyRef body = physicsWorld->GetReference(softbody.handle);
		const Math::Vector3* positions = body.GetInternalParticlePositions();
		const int particleCount = body.ParticleCount();

		// The candidates: the upper surface, seen from above. The body's footprint is cut into columns,
		// and the highest particle of each column is a candidate. So they cover the whole top, not only its highest part.
		Math::Vector3 min(FLT_MAX, FLT_MAX, FLT_MAX);
		Math::Vector3 max(-FLT_MAX, -FLT_MAX, -FLT_MAX);
		for (int i = 0; i < particleCount; i++)
		{
			min.x = std::fmin(min.x, positions[i].x); max.x = std::fmax(max.x, positions[i].x);
			min.y = std::fmin(min.y, positions[i].y); max.y = std::fmax(max.y, positions[i].y);
			min.z = std::fmin(min.z, positions[i].z); max.z = std::fmax(max.z, positions[i].z);
		}

		const int columns = 12;
		const float cellX = std::fmax(max.x - min.x, 1e-3f) / columns;
		const float cellZ = std::fmax(max.z - min.z, 1e-3f) / columns;

		std::vector<int> highestInColumn(columns * columns, -1);
		for (int i = 0; i < particleCount; i++)
		{
			const int cx = std::min(columns - 1, (int)((positions[i].x - min.x) / cellX));
			const int cz = std::min(columns - 1, (int)((positions[i].z - min.z) / cellZ));
			int& highest = highestInColumn[cz * columns + cx];

			if (highest < 0 || positions[i].y > positions[highest].y)
				highest = i;
		}

		std::vector<int> candidates;
		for (int i : highestInColumn)
		{
			if (i >= 0)
				candidates.push_back(i);
		}

		if (candidates.empty())
			return;

		// Spread over the top: start with the highest particle, then keep taking the candidate that is farthest
		// (seen from above) from all the ones taken so far.
		std::vector<int> chosen;
		int highest = candidates[0];
		for (int i : candidates)
		{
			if (positions[i].y > positions[highest].y)
				highest = i;
		}
		chosen.push_back(highest);

		while ((int)chosen.size() < count && (int)chosen.size() < (int)candidates.size())
		{
			int best = -1;
			float bestDistance = -1.0f;

			for (int i : candidates)
			{
				float nearest = FLT_MAX;
				for (int c : chosen)
				{
					const float dx = positions[i].x - positions[c].x;
					const float dz = positions[i].z - positions[c].z;
					nearest = std::fmin(nearest, dx * dx + dz * dz);
				}

				if (nearest > bestDistance)
				{
					bestDistance = nearest;
					best = i;
				}
			}

			chosen.push_back(best);
		}

		// A link from each to the point straight above it, all at one height: 'length' above the body's top, like hooks on a ceiling.
		const float ceiling = max.y + length;

		for (int particle : chosen)
		{
			const Math::Vector3 anchor(positions[particle].x, ceiling, positions[particle].z);

			physicsWorld->Add(LinkJointDescription(softbody.handle, particle, anchor, ceiling - positions[particle].y));
			exhibit.particleLinks.push_back(SceneParticleLink{ softbody.handle, particle, anchor });
		}
	}

	void SoftContactsScene::SpawnSoftOnSoft(Exhibit& exhibit)
	{
		// A jelly on the floor, a ball dropped onto it, and a torus dropped onto the ball.
		const float jellyBottom = MeshBottom(kJelly);
		SpawnSoftbody(exhibit, kJelly, exhibit.spot + Math::Vector3(0.0f, jellyBottom + 0.01f, 0.0f), LIME);
		SpawnSoftbody(exhibit, kBall, exhibit.spot + Math::Vector3(0.1f, 2.0f * jellyBottom + 1.5f, 0.0f), SKYBLUE);
		SpawnSoftbody(exhibit, kTorus, exhibit.spot + Math::Vector3(-0.1f, 2.0f * jellyBottom + 3.5f, 0.0f), GOLD);
	}

	void SoftContactsScene::SpawnExhibit(int index)
	{
		RemoveExhibit(index);

		Exhibit& exhibit = exhibits[index];

		switch (index)
		{
		case kSoftOnStatic: SpawnSoftOnStatic(exhibit); break;
		case kSoftOnRamp: SpawnSoftOnRamp(exhibit); break;
		case kRigidOnSoft: SpawnRigidOnSoft(exhibit); break;
		case kLiverAndProbe: SpawnLiverAndProbe(exhibit); break;
		case kSoftOnSoft: SpawnSoftOnSoft(exhibit); break;
		default: return;
		}

		exhibit.spawned = true;

		printf("[%s] Spawned %s: %d softbodies, %d rigidbodies\n", GetSceneName().c_str(), exhibit.name.c_str(), (int)exhibit.softbodies.size(), (int)exhibit.bodies.size());
	}

	void SoftContactsScene::RemoveExhibit(int index)
	{
		Exhibit& exhibit = exhibits[index];

		// Removing a body also removes its colliders and joints, but not the shapes rigid colliders used.
		for (const RigidbodyHandle body : exhibit.bodies)
		{
			physicsWorld->Remove(body);
		}

		for (const SceneCollider& collider : exhibit.bodyColliders)
		{
			physicsWorld->Remove(collider.shapeHandle);
		}

		for (const SceneSoftbody& softbody : exhibit.softbodies)
		{
			physicsWorld->Remove(softbody.handle);
		}

		for (const SceneCollider& collider : exhibit.staticColliders)
		{
			physicsWorld->Remove(collider.handle);
			physicsWorld->Remove(collider.shapeHandle);
		}

		exhibit.bodies.clear();
		exhibit.bodyColliders.clear();
		exhibit.softbodies.clear();
		exhibit.particleLinks.clear();
		exhibit.staticColliders.clear();
		exhibit.labels.clear();
		exhibit.spawned = false;
	}

	void SoftContactsScene::RemoveAllExhibits()
	{
		for (int i = 0; i < kExhibitCount; i++)
		{
			RemoveExhibit(i);
		}
	}

	void SoftContactsScene::ApplySoftMaterial()
	{
		for (const Exhibit& exhibit : exhibits)
		{
			for (const SceneSoftbody& softbody : exhibit.softbodies)
			{
				physicsWorld->GetReference(softbody.handle).SetMaterial(0, softMaterial);
			}
		}
	}

	// ------ Reading the world -------

	OwnerType SoftContactsScene::GetOwnerType(ColliderHandle collider) const
	{
		return physicsWorld->colliders.colliders[collider].owner.GetOwnerType();
	}

	void SoftContactsScene::UpdateContactViews()
	{
		contactViews.clear();

		for (const RigidContactManifold& contact : physicsWorld->narrowPhase.GetRigidContacts())
		{
			// The points are stored in each body's mass frame, so they move with the bodies. A static collider's are in world space.
			const Math::Pose massPoseA = contact.ownerA.GetOwnerType() == OwnerType::Rigidbody
				? physicsWorld->GetReference(RigidbodyHandle(contact.ownerA.GetOwnerHandle())).GetRigidbodyPose()
				: Math::Pose::Identity();
			const Math::Pose massPoseB = contact.ownerB.GetOwnerType() == OwnerType::Rigidbody
				? physicsWorld->GetReference(RigidbodyHandle(contact.ownerB.GetOwnerHandle())).GetRigidbodyPose()
				: Math::Pose::Identity();

			for (int i = 0; i < contact.pointCount; i++)
			{
				contactViews.push_back(ContactView{
					massPoseA.LocalToWorld(contact.points[i].localPointA),
					massPoseB.LocalToWorld(contact.points[i].localPointB),
					contact.normal });
			}
		}

		// Particle contacts: from the point on the rigid surface to the particle, and the normal from the surface towards the particle.
		for (const RigidParticleContact& contact : physicsWorld->narrowPhase.GetRigidParticleContacts())
		{
			const SoftbodyRef body = physicsWorld->GetReference(contact.softbody);
			if (!body.IsValid())
				continue;

			const Math::Pose massPose = contact.rigidOwner.GetOwnerType() == OwnerType::Rigidbody
				? physicsWorld->GetReference(RigidbodyHandle(contact.rigidOwner.GetOwnerHandle())).GetRigidbodyPose()
				: Math::Pose::Identity();

			contactViews.push_back(ContactView{
				massPose.LocalToWorld(contact.localPointRigid),
				body.GetInternalParticlePositions()[contact.particle],
				contact.normal });
		}
	}

	void SoftContactsScene::UpdatePairCounts()
	{
		pairCounts[0] = pairCounts[1] = pairCounts[2] = 0;

		for (const BroadPhasePair& pair : physicsWorld->broadPhase.GetPairs())
		{
			const bool softA = GetOwnerType(pair.colA) == OwnerType::Softbody;
			const bool softB = GetOwnerType(pair.colB) == OwnerType::Softbody;

			const PairKind kind = softA && softB ? PairKind::SoftSoft : (softA || softB ? PairKind::RigidSoft : PairKind::RigidRigid);
			pairCounts[(int)kind]++;
		}
	}

	// ------ Scene -------

	void SoftContactsScene::FixedUpdate(float fixedDt)
	{
		if (paused)
			return;

		physicsWorld->TimeStep(fixedDt);

		// Rigidbodies that fell off the floor are removed. (Softbodies can't: the world bounds hold them.)
		for (Exhibit& exhibit : exhibits)
		{
			for (int i = (int)exhibit.bodies.size() - 1; i >= 0; i--)
			{
				const RigidbodyHandle body = exhibit.bodies[i];
				if (physicsWorld->GetReference(body).GetPose().position.y >= kFallenHeight)
					continue;

				physicsWorld->Remove(body);

				for (int c = (int)exhibit.bodyColliders.size() - 1; c >= 0; c--)
				{
					if (exhibit.bodyColliders[c].body == body)
					{
						physicsWorld->Remove(exhibit.bodyColliders[c].shapeHandle);
						exhibit.bodyColliders.erase(exhibit.bodyColliders.begin() + c);
					}
				}

				exhibit.bodies.erase(exhibit.bodies.begin() + i);
			}
		}
	}

	void SoftContactsScene::Update(float dt)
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
		if (radius < 2.0f) radius = 2.0f;

		// Arrow keys: move the point the camera looks at, along the floor, relative to where the camera faces.
		Math::Vector3 forward;
		Math::Vector3 right;
		GetCameraFloorAxes(forward, right);

		Math::Vector3 pan = Math::Vector3::Zero();
		if (IsKeyDown(KEY_UP)) pan = pan + forward;
		if (IsKeyDown(KEY_DOWN)) pan = pan - forward;
		if (IsKeyDown(KEY_RIGHT)) pan = pan + right;
		if (IsKeyDown(KEY_LEFT)) pan = pan - right;

		camera.target = ToRaylib(FromRaylib(camera.target) + (panSpeed * dt) * pan);

		// Calculate new camera position using spherical coordinates
		camera.position.x = camera.target.x + radius * cosf(beta) * sinf(alpha);
		camera.position.y = camera.target.y + radius * sinf(beta);
		camera.position.z = camera.target.z + radius * cosf(beta) * cosf(alpha);

		// 1 to 5: spawn an exhibit, or spawn it again. Shift with 1 to 5: remove it. C: remove all of them.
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

		// WASD, Q and E: move the probe.
		MoveProbe();
	}

	// ------ Drawing -------

	void SoftContactsScene::DrawCollider(const SceneCollider& collider) const
	{
		const Math::Pose& pose = physicsWorld->colliders.worldPose[collider.handle];

		PushPose(pose);
		std::visit([&](const auto& shape) { DrawShapeSolid(shape, collider.color); }, collider.shape);
		std::visit([&](const auto& shape) { DrawShapeWires(shape, ColorBrightness(collider.color, -0.45f)); }, collider.shape);
		rlPopMatrix();
	}

	void SoftContactsScene::DrawSoftbody(const SceneSoftbody& softbody) const
	{
		const SoftbodyRef body = physicsWorld->GetReference(softbody.handle);
		if (!body.IsValid())
			return;

		// The edges of its tetrahedra: the distance constraints.
		const Math::Vector3* positions = body.GetInternalParticlePositions();
		const DistanceConstraint* constraints = body.GetInternalDistanceConstraints();
		const int constraintCount = body.DistanceConstraintCount();

		for (int i = 0; i < constraintCount; i++)
		{
			DrawLine3D(ToRaylib(positions[constraints[i].a]), ToRaylib(positions[constraints[i].b]), softbody.color);
		}

		if (showParticles)
		{
			const int particleCount = body.ParticleCount();
			const Color particleColor = ColorBrightness(softbody.color, -0.5f);

			for (int i = 0; i < particleCount; i++)
			{
				DrawCube(ToRaylib(positions[i]), 0.02f, 0.02f, 0.02f, particleColor);
			}
		}
	}

	void SoftContactsScene::DrawBounds() const
	{
		// Read straight from the broad phase: these are the bounds it pairs with.
		// Colored by what the collider belongs to, red when it is in a pair.
		std::vector<bool> inPair;
		for (const BroadPhasePair& pair : physicsWorld->broadPhase.GetPairs())
		{
			const int largest = std::max((int)pair.colA, (int)pair.colB);
			if (largest >= (int)inPair.size())
				inPair.resize(largest + 1, false);

			inPair[(int)pair.colA] = true;
			inPair[(int)pair.colB] = true;
		}

		physicsWorld->broadPhase.ForEachProxy([&](const Math::Bounds& bounds, ColliderHandle collider, bool isStatic)
		{
			Color color = isStatic ? kStaticBoundsColor : kRigidBoundsColor;
			if (GetOwnerType(collider) == OwnerType::Softbody)
				color = kSoftBoundsColor;

			if ((int)collider < (int)inPair.size() && inPair[(int)collider])
				color = kPairBoundsColor;

			const Math::Vector3 center = bounds.Center();
			const Math::Vector3 halfSize = bounds.Extents();
			DrawCubeWires(ToRaylib(center), 2.0f * halfSize.x, 2.0f * halfSize.y, 2.0f * halfSize.z, color);
		});
	}

	void SoftContactsScene::DrawPairs() const
	{
		// A line between the centers of the two bounds of every pair, colored by what the pair joins.
		std::vector<Math::Vector3> centers;
		physicsWorld->broadPhase.ForEachProxy([&](const Math::Bounds& bounds, ColliderHandle collider, bool isStatic)
		{
			if ((int)collider >= (int)centers.size())
				centers.resize((int)collider + 1, Math::Vector3::Zero());

			centers[(int)collider] = bounds.Center();
		});

		for (const BroadPhasePair& pair : physicsWorld->broadPhase.GetPairs())
		{
			const bool softA = GetOwnerType(pair.colA) == OwnerType::Softbody;
			const bool softB = GetOwnerType(pair.colB) == OwnerType::Softbody;
			const PairKind kind = softA && softB ? PairKind::SoftSoft : (softA || softB ? PairKind::RigidSoft : PairKind::RigidRigid);

			DrawLine3D(ToRaylib(centers[(int)pair.colA]), ToRaylib(centers[(int)pair.colB]), kPairColors[(int)kind]);
		}
	}

	void SoftContactsScene::DrawContact(const ContactView& contact) const
	{
		// A dot on each surface, and the line between them: its length is how deep the two overlap.
		DrawSphere(ToRaylib(contact.pointA), 0.03f, kContactPointColor);
		DrawSphere(ToRaylib(contact.pointB), 0.03f, kContactPointColor);
		DrawLine3D(ToRaylib(contact.pointA), ToRaylib(contact.pointB), kContactDepthColor);

		// The normal, from the middle of the contact, pointing from A towards B.
		const Math::Vector3 middle = 0.5f * (contact.pointA + contact.pointB);
		DrawLine3D(ToRaylib(middle), ToRaylib(middle + kContactNormalLength * contact.normal), kContactNormalColor);
	}

	void SoftContactsScene::DrawLabel(const Math::Vector3& position, const std::string& text, int fontSize, Color color) const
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

	void SoftContactsScene::Render(float dt)
	{
		ClearBackground(RAYWHITE);

		UpdatePairCounts();
		if (showContacts)
			UpdateContactViews();

		BeginMode3D(camera);

		// The floor, with a grid drawn a hair above it so the two don't flicker.
		for (const SceneCollider& collider : worldColliders)
		{
			DrawCollider(collider);
		}

		rlPushMatrix();
		rlTranslatef(0.0f, 0.005f, 0.0f);
		DrawGrid(50, 1.0f);
		rlPopMatrix();

		for (const Exhibit& exhibit : exhibits)
		{
			for (const SceneCollider& collider : exhibit.staticColliders)
				DrawCollider(collider);

			for (const SceneCollider& collider : exhibit.bodyColliders)
				DrawCollider(collider);

			for (const SceneSoftbody& softbody : exhibit.softbodies)
				DrawSoftbody(softbody);

			// The links a softbody hangs from: a line from its particle up to the anchor, and a hook at the anchor.
			for (const SceneParticleLink& link : exhibit.particleLinks)
			{
				const SoftbodyRef body = physicsWorld->GetReference(link.softbody);
				if (!body.IsValid())
					continue;

				const Math::Vector3& particle = body.GetInternalParticlePositions()[link.particle];
				DrawLine3D(ToRaylib(particle), ToRaylib(link.anchor), BLACK);
				DrawSphere(ToRaylib(link.anchor), 0.04f, DARKGRAY);
				DrawSphere(ToRaylib(particle), 0.03f, BLACK);
			}
		}

		if (showContacts)
		{
			for (const ContactView& contact : contactViews)
				DrawContact(contact);
		}

		if (showPairs)
			DrawPairs();

		if (showBounds)
			DrawBounds();

		EndMode3D();

		// Labels over the exhibits.
		if (showLabels)
		{
			for (int i = 0; i < kExhibitCount; i++)
			{
				const Exhibit& exhibit = exhibits[i];
				DrawLabel(exhibit.spot + Math::Vector3(0.0f, 0.3f, 3.0f), TextFormat("%d  %s", i + 1, exhibit.name.c_str()), 20, exhibit.spawned ? DARKGRAY : LIGHTGRAY);

				for (const SceneLabel& label : exhibit.labels)
				{
					DrawLabel(label.position, label.text, 16, DARKGRAY);
				}
			}
		}
	}

	void SoftContactsScene::RenderGUI(float dt)
	{
		Quanta::Sandbox::GUIUtilities::VerticalLayout layout = Quanta::Sandbox::GUIUtilities::VerticalLayout(10, 50, { 5.0f, 5.0f, 5.0f, 5.0f }, 420, 5, 120);
		layout.rowHeight = 20.0f;

		// ---- Simulation ----
		if (GUIUtilities::GUIElements::GuiButton(layout, paused ? "Simulate (Space)" : "Pause (Space)"))
		{
			paused = !paused;
		}

		if (GUIUtilities::GUIElements::GuiButton(layout, "Reset"))
		{
			this->Unload();
			this->Load();
			return;
		}

		GUIUtilities::GUIElements::GuiSliderBarInt(layout, "Substeps", &physicsWorld->options.solverSubsteps, 1, 32);

		// ---- Softbody material, applied to all softbodies right away ----
		bool materialChanged = false;
		materialChanged |= GUIUtilities::GUIElements::GuiSliderBarFloat(layout, "Dist compliance", &softMaterial.distanceConstraintCompliance, 0.0f, 0.05f);
		materialChanged |= GUIUtilities::GUIElements::GuiSliderBarFloat(layout, "Vol compliance", &softMaterial.volumeConstraintCompliance, 0.0f, 0.05f);

		// Collision radius of the particles, as a share of the mesh's edge length. Used by softbodies spawned after it changes.
		GUIUtilities::GUIElements::GuiSliderBarFloat(layout, "Radius / edge (spawn)", &particleRadiusScale, 0.1f, 1.0f);

		if (materialChanged)
			ApplySoftMaterial();

		layout.Space(8.0f);

		// ---- What is drawn ----
		{
			const Rectangle row = layout.Next();
			const float boxSize = row.height;

			GuiCheckBox({ row.x, row.y, boxSize, boxSize }, "Bounds", &showBounds);
			GuiCheckBox({ row.x + 85.0f, row.y, boxSize, boxSize }, "Pairs", &showPairs);
			GuiCheckBox({ row.x + 160.0f, row.y, boxSize, boxSize }, "Contacts", &showContacts);
			GuiCheckBox({ row.x + 255.0f, row.y, boxSize, boxSize }, "Particles", &showParticles);
			GuiCheckBox({ row.x + 350.0f, row.y, boxSize, boxSize }, "Labels", &showLabels);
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
				camera.target = ToRaylib(exhibit.spot + Math::Vector3(0.0f, 1.0f, 0.0f));
				radius = 10.0f;
			}
		}

		layout.Space(8.0f);

		for (int i = 0; i < kExhibitCount; i++)
		{
			if (exhibits[i].spawned)
				GuiLabel(layout.Next(), TextFormat("%d: %s", i + 1, exhibits[i].description.c_str()));
		}

		layout.Space(8.0f);

		// ---- What the broad phase and narrow phase found ----
		for (int i = 0; i < 3; i++)
		{
			GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, ColorToInt(kPairColors[i]));
			GuiLabel(layout.Next(), TextFormat("Pairs %s: %d", kPairNames[i], pairCounts[i]));
		}
		GuiSetStyle(LABEL, TEXT_COLOR_NORMAL, labelColor);

		GuiLabel(layout.Next(), TextFormat("Rigid contacts: %d    Particle contacts: %d",
			(int)physicsWorld->narrowPhase.GetRigidContacts().size(), (int)physicsWorld->narrowPhase.GetRigidParticleContacts().size()));

		// The particle radius each spawned mesh gets with the current setting.
		GuiLabel(layout.Next(), TextFormat("Particle radius: ball %.3f, jelly %.3f, torus %.3f, liver %.3f m",
			particleRadiusScale * meshEdgeLength[kBall], particleRadiusScale * meshEdgeLength[kJelly],
			particleRadiusScale * meshEdgeLength[kTorus], particleRadiusScale * meshEdgeLength[kLiver]));
		GuiLabel(layout.Next(), "Softbody surface material: 0 (soft colliders have no material yet)");

		if (showBounds)
			GuiLabel(layout.Next(), "Bounds: purple soft, green rigid, gray static, red in a pair");

		layout.Space(8.0f);

		// ---- Keys ----
		GuiLabel(layout.Next(), "1-5: spawn, Shift + 1-5: remove, C: remove all");
		GuiLabel(layout.Next(), "Right mouse: orbit, wheel: zoom, arrow keys: move the view");
		GuiLabel(layout.Next(), "WASD: move the probe as the camera sees it, Q / E: down / up (while simulating)");

		// Outline box
		GuiGroupBox(layout.GetLayoutRect(), "Soft Contacts");
	}
}
