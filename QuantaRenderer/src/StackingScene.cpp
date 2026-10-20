#include "StackingScene.h"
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
		constexpr float kProbeSpeed = 3.0f;
		constexpr float kProbeRadius = 0.5f;

		// The floor: its top is at height 0.
		const Math::Vector3 kFloorExtents(40.0f, 0.5f, 25.0f);

		// The two rows of "spawn all" are this far from the middle. Further apart than the tallest stack, so one can't fall onto the other.
		constexpr float kRowDistance = 8.0f;

		// Boxes of a stack start this far apart, so they settle onto each other instead of starting inside each other.
		constexpr float kStackGap = 0.005f;

		// Mass per cubic meter, when the masses come from the volumes.
		constexpr float kDensity = 1.0f;

		// The heights of the straight stacks, left to right.
		const int kStackHeights[] = { 1, 2, 3, 4, 6, 8, 10, 12 };

		// Contacts: the points on the two surfaces, the line between them and the normal.
		const Color kContactPointColor = MAGENTA;
		const Color kContactDepthColor = RED;
		const Color kContactNormalColor = DARKBLUE;
		constexpr float kContactNormalLength = 0.3f;

		// Above these, a stack's label turns orange: it is moving. Above the larger ones, red: it is falling.
		constexpr float kDriftWarning = 0.02f;
		constexpr float kTiltWarning = 2.0f;
		constexpr float kDriftFailure = 0.25f;
		constexpr float kTiltFailure = 15.0f;

		::Vector3 ToRaylib(const Math::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}

		Math::Vector3 FromRaylib(const ::Vector3& v)
		{
			return Math::Vector3(v.x, v.y, v.z);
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

		// Alternating colors up a stack, so the boxes can be told apart.
		Color StackColor(int index)
		{
			const Color colors[4] = { ORANGE, GOLD, SKYBLUE, BLUE };
			return colors[index % 4];
		}
	}

	StackingScene::StackingScene()
		: SceneBase()
	{}

	StackingScene::~StackingScene()
	{
		if (isLoaded)
		{
			Unload();
		}
	}

	std::string StackingScene::GetSceneName() const
	{
		return "Stacking";
	}

	void StackingScene::Load()
	{
		printf("[%s] Loading Scene...\n", GetSceneName().c_str());

		SceneBase::Load();

		// Setup camera object
		this->camera = {};
		this->camera.up = { 0.0f, 1.0f, 0.0f };
		this->camera.target = { 0.0f, 3.0f, 0.0f };
		this->camera.fovy = 45.0f;
		this->camera.projection = CAMERA_PERSPECTIVE;

		Spawn(spawnMode);
	}

	void StackingScene::Unload()
	{
		printf("[%s] Unloading Scene...\n", GetSceneName().c_str());

		SceneBase::Unload();

		// The handles belong to the world that is about to be deleted.
		boxes = {};
		stacks = {};
		contactViews = {};

		if (physicsWorld != nullptr)
		{
			delete physicsWorld;
			physicsWorld = nullptr;
		}
	}

	void StackingScene::Start()
	{
		printf("[%s] Scene Start\n", GetSceneName().c_str());
	}

	// ------ Building -------

	void StackingScene::CreateWorld()
	{
		// A new world each time: the stacks start exactly the same way on every reset.
		if (physicsWorld != nullptr)
		{
			delete physicsWorld;
			physicsWorld = nullptr;
		}

		boxes = {};
		stacks = {};
		contactViews = {};
		simulatedTime = 0.0f;
		paused = true;

		physicsWorld = new PhysicsWorld();

		physicsWorld->options.gravity = Math::Vector3(0.0f, -9.81f, 0.0f);
		physicsWorld->options.worldBounds.min = Math::Vector3(-50.0f, -50.0f, -50.0f);
		physicsWorld->options.worldBounds.max = Math::Vector3(50.0f, 50.0f, 50.0f);
		physicsWorld->options.solverSubsteps = substeps;

		material = physicsWorld->Add(SurfaceMaterialDescription(staticFriction, kineticFriction, 0.0f, 0.0f));

		AddFloor();
		AddProbe();

		switch (spawnMode)
		{
		case SpawnMode::Stack:
			SpawnStraightStack(0.0f, 0.0f, stackHeight);
			break;
		case SpawnMode::Tower:
			SpawnShrinkingTower(TextFormat("%d steps, ratio %.2f", towerSteps, towerRatio), 0.0f, 0.0f, ShrinkingHalfSizes(towerSteps, towerRatio));
			break;
		case SpawnMode::All:
			SpawnAll();
			break;
		}
	}

	std::vector<float> StackingScene::ShrinkingHalfSizes(int steps, float ratio)
	{
		std::vector<float> halfSizes;

		float half = 1.0f;
		for (int i = 0; i < steps; i++)
		{
			halfSizes.push_back(half);
			half *= ratio;
		}

		return halfSizes;
	}

	void StackingScene::SpawnAll()
	{
		// A stack that falls over reaches about its own height away. So two neighbours are placed the taller one's height apart,
		// plus a margin, and the two rows are further apart than the tallest stack.
		const float margin = 1.5f;

		// ---- Back row: straight stacks of equal cubes, growing taller to the right ----
		const int stackCount = (int)(sizeof(kStackHeights) / sizeof(kStackHeights[0]));

		std::vector<float> stackX(stackCount, 0.0f);
		for (int i = 1; i < stackCount; i++)
		{
			stackX[i] = stackX[i - 1] + (float)std::max(kStackHeights[i - 1], kStackHeights[i]) + margin;
		}

		for (int i = 0; i < stackCount; i++)
		{
			SpawnStraightStack(stackX[i] - 0.5f * stackX.back(), -kRowDistance, kStackHeights[i]);
		}

		// ---- Front row: towers of shrinking cubes ----
		struct TowerSetup
		{
			const char* name;
			std::vector<float> halfSizes;
		};

		const TowerSetup towers[] = {
			{ "3 steps", { 0.8f, 0.5f, 0.25f } },
			{ "5 steps", { 1.0f, 0.8f, 0.6f, 0.4f, 0.2f } },
			{ "Large ratio", { 1.0f, 0.35f, 0.12f } },
			{ "8 steps", ShrinkingHalfSizes(8, 0.85f) },
		};

		const int towerCount = (int)(sizeof(towers) / sizeof(towers[0]));

		// A tower's height is the sum of its cube sizes.
		std::vector<float> heights;
		for (const TowerSetup& tower : towers)
		{
			float height = 0.0f;
			for (float half : tower.halfSizes)
				height += 2.0f * half;

			heights.push_back(height);
		}

		std::vector<float> towerX(towerCount, 0.0f);
		for (int i = 1; i < towerCount; i++)
		{
			towerX[i] = towerX[i - 1] + std::max(heights[i - 1], heights[i]) + margin;
		}

		for (int i = 0; i < towerCount; i++)
		{
			SpawnShrinkingTower(towers[i].name, towerX[i] - 0.5f * towerX.back(), kRowDistance, towers[i].halfSizes);
		}
	}

	void StackingScene::Spawn(SpawnMode mode)
	{
		spawnMode = mode;
		CreateWorld();

		// Look at what was spawned, from far enough to see all of it.
		if (mode == SpawnMode::All)
		{
			camera.target = { 0.0f, 3.0f, 0.0f };
			radius = 70.0f;
		}
		else
		{
			float height = (float)stackHeight;
			if (mode == SpawnMode::Tower)
			{
				height = 0.0f;
				for (float half : ShrinkingHalfSizes(towerSteps, towerRatio))
					height += 2.0f * half;
			}

			camera.target = { 0.0f, 0.5f * height, 0.0f };
			radius = std::max(12.0f, 2.5f * height);
		}
	}

	void StackingScene::AddFloor()
	{
		const ShapeHandle shape = physicsWorld->Add(Box(kFloorExtents));
		floorCollider = physicsWorld->Add(RigidColliderDescription(shape,
			Math::Pose(Math::Vector3(0.0f, -kFloorExtents.y, 0.0f), Math::Quaternion::Identity()), material));
	}

	void StackingScene::AddProbe()
	{
		// Kinematic: gravity and contacts don't move it, only the velocity the keys give it. Whatever it touches is pushed away.
		const Sphere sphere{ kProbeRadius };

		RigidbodyDescription desc = {};
		desc.SetMass(1.0f);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(sphere.ComputeUnitInertiaTensor(), Math::Quaternion::Identity());
		desc.SetKinematic(true);

		// Starts between the two rows, in front of a single stack, above the floor.
		probeBody = physicsWorld->Add(desc, Math::Pose(Math::Vector3(0.0f, 1.0f, 4.0f), Math::Quaternion::Identity()));

		const ShapeHandle shape = physicsWorld->Add(sphere);
		probeCollider = physicsWorld->Add(RigidColliderDescription(probeBody, shape, Math::Pose::Identity()));
	}

	void StackingScene::MoveProbe()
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

	RigidbodyHandle StackingScene::SpawnBox(const Math::Vector3& extents, const Math::Vector3& position, Color color)
	{
		const Box box(extents);
		const float mass = equalMasses ? 1.0f : kDensity * 8.0f * extents.x * extents.y * extents.z;

		RigidbodyDescription desc = {};
		desc.SetMass(mass);
		desc.SetCenterOfMass(Math::Vector3::Zero());
		desc.SetInertiaTensor(mass * box.ComputeUnitInertiaTensor(), Math::Quaternion::Identity());

		const RigidbodyHandle body = physicsWorld->Add(desc, Math::Pose(position, Math::Quaternion::Identity()));

		const ShapeHandle shape = physicsWorld->Add(box);
		const ColliderHandle collider = physicsWorld->Add(RigidColliderDescription(body, shape, Math::Pose::Identity(), material));

		boxes.push_back(SceneBox{ body, collider, extents, color });

		return body;
	}

	void StackingScene::SpawnStraightStack(float x, float z, int height)
	{
		const float half = 0.5f;

		Stack stack;
		stack.name = TextFormat("%d high", height);

		for (int i = 0; i < height; i++)
		{
			const Math::Vector3 position(x, half + i * (2.0f * half + kStackGap), z);
			stack.bodies.push_back(SpawnBox(Math::Vector3(half, half, half), position, StackColor(i)));
		}

		stack.topStart = physicsWorld->GetReference(stack.bodies.back()).GetPose().position;
		stacks.push_back(stack);
	}

	void StackingScene::SpawnShrinkingTower(const std::string& name, float x, float z, const std::vector<float>& halfSizes)
	{
		Stack stack;
		stack.name = name;

		// Each cube centered on the one below, resting on its top.
		float bottom = 0.0f;
		for (int i = 0; i < (int)halfSizes.size(); i++)
		{
			const float half = halfSizes[i];
			const Math::Vector3 position(x, bottom + half, z);

			stack.bodies.push_back(SpawnBox(Math::Vector3(half, half, half), position, StackColor(i)));

			bottom += 2.0f * half + kStackGap;
		}

		stack.topStart = physicsWorld->GetReference(stack.bodies.back()).GetPose().position;
		stacks.push_back(stack);
	}

	void StackingScene::ApplyFriction()
	{
		physicsWorld->Update(material, SurfaceMaterialDescription(staticFriction, kineticFriction, 0.0f, 0.0f));
	}

	// ------ Reading the world -------

	void StackingScene::UpdateStacks()
	{
		for (Stack& stack : stacks)
		{
			const Math::Pose top = physicsWorld->GetReference(stack.bodies.back()).GetPose();

			// Sideways only: settling a few millimetres downwards is not drift.
			const Math::Vector3 moved = top.position - stack.topStart;
			stack.drift = sqrtf(moved.x * moved.x + moved.z * moved.z);
			stack.largestDrift = std::fmax(stack.largestDrift, stack.drift);

			const Math::Vector3 up = top.rotation.Rotate(Math::Vector3(0.0f, 1.0f, 0.0f));
			const float upDot = std::fmax(-1.0f, std::fmin(1.0f, up.y));
			stack.tilt = acosf(upDot) * RAD2DEG;

			// A box lying on a side can have its up axis level again, so falling is also told by height.
			stack.fallen = stack.fallen || moved.y < -0.5f;
		}
	}

	void StackingScene::UpdateContactViews()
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
	}

	// ------ Scene -------

	void StackingScene::FixedUpdate(float fixedDt)
	{
		if (paused)
			return;

		physicsWorld->TimeStep(fixedDt);
		simulatedTime += fixedDt;
	}

	void StackingScene::Update(float dt)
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

		camera.target = ToRaylib(FromRaylib(camera.target) + (panSpeed * dt) * pan);

		// Calculate new camera position using spherical coordinates
		camera.position.x = camera.target.x + radius * cosf(beta) * sinf(alpha);
		camera.position.y = camera.target.y + radius * sinf(beta);
		camera.position.z = camera.target.z + radius * cosf(beta) * cosf(alpha);

		// Space: simulate or pause. R: build the same again. 1: one stack, 2: one tower, 3: all of them.
		if (IsKeyPressed(KEY_SPACE))
			paused = !paused;

		if (IsKeyPressed(KEY_R))
			CreateWorld();

		if (IsKeyPressed(KEY_ONE))
			Spawn(SpawnMode::Stack);

		if (IsKeyPressed(KEY_TWO))
			Spawn(SpawnMode::Tower);

		if (IsKeyPressed(KEY_THREE))
			Spawn(SpawnMode::All);

		// Arrows, page up and page down: move the probe.
		MoveProbe();
	}

	// ------ Drawing -------

	void StackingScene::DrawBox(const SceneBox& box) const
	{
		const Math::Pose& pose = physicsWorld->colliders.worldPose[box.collider];
		const ::Vector3 origin = { 0.0f, 0.0f, 0.0f };

		PushPose(pose);
		DrawCube(origin, 2.0f * box.extents.x, 2.0f * box.extents.y, 2.0f * box.extents.z, box.color);
		DrawCubeWires(origin, 2.0f * box.extents.x, 2.0f * box.extents.y, 2.0f * box.extents.z, ColorBrightness(box.color, -0.45f));
		rlPopMatrix();
	}

	void StackingScene::DrawLabel(const Math::Vector3& position, const std::string& text, int fontSize, Color color) const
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

	void StackingScene::Render(float dt)
	{
		ClearBackground(RAYWHITE);

		UpdateStacks();
		if (showContacts)
			UpdateContactViews();

		BeginMode3D(camera);

		// The floor, with a grid drawn a hair above it so the two don't flicker.
		DrawCube({ 0.0f, -kFloorExtents.y, 0.0f }, 2.0f * kFloorExtents.x, 2.0f * kFloorExtents.y, 2.0f * kFloorExtents.z, LIGHTGRAY);

		rlPushMatrix();
		rlTranslatef(0.0f, 0.005f, 0.0f);
		DrawGrid(50, 1.0f);
		rlPopMatrix();

		// The probe.
		DrawSphere(ToRaylib(physicsWorld->colliders.worldPose[probeCollider].position), kProbeRadius, DARKGRAY);

		for (const SceneBox& box : boxes)
		{
			DrawBox(box);
		}

		if (showContacts)
		{
			for (const ContactView& contact : contactViews)
			{
				// A dot on each surface, the line between them, and the normal from the middle.
				DrawSphere(ToRaylib(contact.pointA), 0.03f, kContactPointColor);
				DrawSphere(ToRaylib(contact.pointB), 0.03f, kContactPointColor);
				DrawLine3D(ToRaylib(contact.pointA), ToRaylib(contact.pointB), kContactDepthColor);

				const Math::Vector3 middle = 0.5f * (contact.pointA + contact.pointB);
				DrawLine3D(ToRaylib(middle), ToRaylib(middle + kContactNormalLength * contact.normal), kContactNormalColor);
			}
		}

		EndMode3D();

		// Above every stack: its name, and how its top box moved.
		if (showLabels)
		{
			for (const Stack& stack : stacks)
			{
				Color color = DARKGREEN;
				if (stack.drift > kDriftWarning || stack.tilt > kTiltWarning) color = ORANGE;
				if (stack.fallen || stack.drift > kDriftFailure || stack.tilt > kTiltFailure) color = RED;

				const Math::Vector3 above = stack.topStart + Math::Vector3(0.0f, 1.2f, 0.0f);

				DrawLabel(above + Math::Vector3(0.0f, 0.5f, 0.0f), stack.name, 18, DARKGRAY);
				DrawLabel(above, stack.fallen ? "fallen" : TextFormat("%.1f cm  %.1f deg", 100.0f * stack.drift, stack.tilt), 16, color);
			}
		}
	}

	void StackingScene::RenderGUI(float dt)
	{
		Quanta::Sandbox::GUIUtilities::VerticalLayout layout = Quanta::Sandbox::GUIUtilities::VerticalLayout(10, 50, { 5.0f, 5.0f, 5.0f, 5.0f }, 400, 5, 120);
		layout.rowHeight = 20.0f;

		// ---- Simulation ----
		if (GUIUtilities::GUIElements::GuiButton(layout, paused ? "Simulate (Space)" : "Pause (Space)"))
		{
			paused = !paused;
		}

		if (GUIUtilities::GUIElements::GuiButton(layout, "Reset (R)"))
		{
			CreateWorld();
		}

		GuiLabel(layout.Next(), TextFormat("Time: %.1f s", simulatedTime));

		layout.Space(8.0f);

		// ---- What to spawn: each replaces what is there, so nothing else can knock it over ----
		GUIUtilities::GUIElements::GuiSliderBarInt(layout, "Stack height", &stackHeight, 1, 30);
		if (GUIUtilities::GUIElements::GuiButton(layout, "Spawn stack (1)"))
			Spawn(SpawnMode::Stack);

		GUIUtilities::GUIElements::GuiSliderBarInt(layout, "Tower steps", &towerSteps, 2, 12);
		GUIUtilities::GUIElements::GuiSliderBarFloat(layout, "Tower ratio", &towerRatio, 0.2f, 0.95f);
		if (GUIUtilities::GUIElements::GuiButton(layout, "Spawn shrinking tower (2)"))
			Spawn(SpawnMode::Tower);

		if (GUIUtilities::GUIElements::GuiButton(layout, "Spawn all, spread out (3)"))
			Spawn(SpawnMode::All);

		layout.Space(8.0f);

		// ---- Friction: applied right away ----
		const float previousStatic = staticFriction;
		const float previousKinetic = kineticFriction;

		GUIUtilities::GUIElements::GuiSliderBarFloat(layout, "Static friction", &staticFriction, 0.0f, 1.5f);
		GUIUtilities::GUIElements::GuiSliderBarFloat(layout, "Kinetic friction", &kineticFriction, 0.0f, 1.5f);

		if (staticFriction != previousStatic || kineticFriction != previousKinetic)
		{
			ApplyFriction();
		}

		// ---- Applied on the next reset, so the stacks start the same way ----
		GUIUtilities::GUIElements::GuiSliderBarInt(layout, "Substeps (reset)", &substeps, 1, 64);

		{
			const Rectangle row = layout.Next();
			const float boxSize = row.height;

			GuiCheckBox({ row.x, row.y, boxSize, boxSize }, "Equal masses (reset)", &equalMasses);
			GuiCheckBox({ row.x + 200.0f, row.y, boxSize, boxSize }, "Contacts", &showContacts);
			GuiCheckBox({ row.x + 300.0f, row.y, boxSize, boxSize }, "Labels", &showLabels);
		}

		layout.Space(8.0f);

		// ---- How the stacks are doing ----
		int moving = 0;
		int fallen = 0;
		for (const Stack& stack : stacks)
		{
			if (stack.fallen || stack.drift > kDriftFailure || stack.tilt > kTiltFailure)
				fallen++;
			else if (stack.drift > kDriftWarning || stack.tilt > kTiltWarning)
				moving++;
		}

		GuiLabel(layout.Next(), TextFormat("Stacks: %d steady, %d moving, %d falling or fallen", (int)stacks.size() - moving - fallen, moving, fallen));
		GuiLabel(layout.Next(), "Labels: sideways drift of the top box and its tilt");
		GuiLabel(layout.Next(), TextFormat("Green: under %.0f cm and %.0f deg. Red: over %.0f cm or %.0f deg", 100.0f * kDriftWarning, kTiltWarning, 100.0f * kDriftFailure, kTiltFailure));

		layout.Space(8.0f);

		// ---- Keys ----
		GuiLabel(layout.Next(), "Spawn all: back row, stacks of 1 to 12 cubes. Front row, shrinking towers");
		GuiLabel(layout.Next(), "Space: simulate or pause, R: spawn the same again");
		GuiLabel(layout.Next(), "Right mouse: orbit, wheel: zoom, WASD: move the view");
		GuiLabel(layout.Next(), "Arrows, PgUp, PgDn: move the probe sphere (while simulating)");

		// Outline box
		GuiGroupBox(layout.GetLayoutRect(), "Stacking");
	}
}
