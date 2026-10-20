#pragma once
#include "SceneBase.h"
#include <Quanta.h>

#include <raylib.h>

#include <string>
#include <vector>

namespace Quanta::Sandbox
{

// Stacks of boxes for testing friction and stacking: straight stacks of growing height, and towers of shrinking cubes.
// Above every stack, how far its top box drifted sideways and how much it tilts.
class StackingScene : public SceneBase
{
private:
	// A box body, with what the scene needs to draw it.
	struct SceneBox
	{
		RigidbodyHandle body;
		ColliderHandle collider;
		Math::Vector3 extents;
		Color color;
	};

	// One stack, and how its top box moved since it was spawned.
	struct Stack
	{
		std::string name;
		std::vector<RigidbodyHandle> bodies;    // Bottom first

		Math::Vector3 topStart;                 // Where the top box started
		float drift = 0.0f;                     // Sideways distance of the top box from its start, now
		float largestDrift = 0.0f;              // The largest drift so far
		float tilt = 0.0f;                      // Angle between the top box's up axis and the world's, in degrees
		bool fallen = false;                    // The top box is far below where it started
	};

	// One point of a contact of the last substep, in world space, ready to draw.
	struct ContactView
	{
		Math::Vector3 pointA;
		Math::Vector3 pointB;
		Math::Vector3 normal;
	};

	// Orbital camera
	float radius = 30.0f;       // Distance from the target
	float alpha = 0.0f;         // Horizontal angle (yaw)
	float beta = 0.45f;         // Vertical angle (pitch)

	float sensitivity = 0.005f; // Mouse sensitivity
	float zoomSpeed = 1.0f;     // Mouse wheel zoom speed
	float panSpeed = 10.0f;     // Meters per second while WASD is held

	Camera camera;

	bool paused = true;
	Quanta::PhysicsWorld* physicsWorld = nullptr;

	// Simulated time since the last reset.
	float simulatedTime = 0.0f;

	// The material of the floor and every box. Its values are set from the sliders.
	SurfaceMaterialHandle material = 0;
	float staticFriction = 0.6f;
	float kineticFriction = 0.5f;

	// What a reset builds: one straight stack, one shrinking tower, or all of them spread out.
	enum class SpawnMode
	{
		Stack,
		Tower,
		All
	};

	SpawnMode spawnMode = SpawnMode::All;

	// The single stack and tower the sliders describe.
	int stackHeight = 8;
	int towerSteps = 5;
	float towerRatio = 0.75f;   // Each cube's size relative to the one below

	// Settings that take effect on the next reset.
	int substeps = 4;
	bool equalMasses = false;   // Every box weighs 1 kg, instead of a mass from its volume

	// What is drawn.
	bool showContacts = false;
	bool showLabels = true;

	ColliderHandle floorCollider = ColliderHandle(0);
	RigidbodyHandle probeBody = RigidbodyHandle(0);
	ColliderHandle probeCollider = ColliderHandle(0);

	std::vector<SceneBox> boxes;
	std::vector<Stack> stacks;
	std::vector<ContactView> contactViews;

	// ------ Building -------

	void CreateWorld();
	void AddFloor();
	void AddProbe();
	void MoveProbe();

	// A dynamic box with a collider of the scene's material. Its mass comes from its volume, unless equalMasses is set.
	RigidbodyHandle SpawnBox(const Math::Vector3& extents, const Math::Vector3& position, Color color);

	// A straight stack of equal cubes, a hair apart so they settle onto each other.
	void SpawnStraightStack(float x, float z, int height);

	// A tower of cubes, each one smaller than the one below. 'halfSizes' from the bottom up.
	void SpawnShrinkingTower(const std::string& name, float x, float z, const std::vector<float>& halfSizes);

	// The half sizes of a tower of 'steps' cubes, starting at 1 and shrinking by 'ratio' per step.
	static std::vector<float> ShrinkingHalfSizes(int steps, float ratio);

	// Every stack and tower, each far enough from its neighbours that it can't reach them when it falls.
	void SpawnAll();

	// Builds a new world with what the mode asks for.
	void Spawn(SpawnMode mode);

	// Writes the sliders' friction values into the material. Contacts pick them up from the next substep.
	void ApplyFriction();

	// ------ Reading the world -------

	void UpdateStacks();
	void UpdateContactViews();

	// ------ Drawing -------

	void DrawBox(const SceneBox& box) const;
	void DrawLabel(const Math::Vector3& position, const std::string& text, int fontSize, Color color) const;

public:
	StackingScene();

	~StackingScene();

	std::string GetSceneName() const override;

	void Load() override;
	void Unload() override;
	void Start() override;
	void FixedUpdate(float fixedDt) override;
	void Update(float dt) override;
	void Render(float dt) override;
	void RenderGUI(float dt) override;
};

}
