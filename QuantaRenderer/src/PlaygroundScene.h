#pragma once
#include "SceneBase.h"
#include <Quanta.h>

#include <raylib.h>

#include <string>
#include <variant>
#include <vector>

namespace Quanta::Sandbox
{

// A physics playground: exhibits that are spawned and removed with the keys, each showing one part of the rigidbody simulation.
class PlaygroundScene : public SceneBase
{
private:
	using AnyShape = std::variant<Sphere, Box, Capsule>;

	// A collider of the scene, with what the scene needs to draw it.
	struct SceneCollider
	{
		ColliderHandle handle;
		ShapeHandle shapeHandle;    // Each collider has a shape of its own, removed together with it
		AnyShape shape;
		Color color;

		bool isStatic;
		RigidbodyHandle body;       // Only used when not static
	};

	// A link joint, as the scene needs it to draw it. The anchors are relative to the bodies' origins.
	struct SceneJoint
	{
		RigidbodyHandle bodyA;
		Math::Vector3 anchorA;

		bool toWorld;               // Connected to a point in the world instead of a second body
		RigidbodyHandle bodyB;      // Only used when not connected to the world
		Math::Vector3 anchorB;      // A world point when connected to the world
	};

	// A text drawn over a point of the world.
	struct SceneLabel
	{
		Math::Vector3 position;
		std::string text;
	};

	// One exhibit: what it spawned, so it can be removed again.
	struct Exhibit
	{
		std::string name;
		std::string description;
		Math::Vector3 spot;         // Where it stands. The camera can be moved there.

		bool spawned = false;

		std::vector<RigidbodyHandle> bodies;
		std::vector<SceneCollider> bodyColliders;     // The colliders of its bodies
		std::vector<SceneCollider> staticColliders;   // Ramps, posts: removed with the exhibit
		std::vector<SceneJoint> joints;
		std::vector<SceneLabel> labels;
	};

	// One point of a contact of the last substep, in world space, ready to draw.
	struct ContactView
	{
		Math::Vector3 pointA;       // On A's surface
		Math::Vector3 pointB;       // On B's surface
		Math::Vector3 normal;       // From A towards B
	};

	// Indices of the exhibits, in the order of their keys.
	enum ExhibitIndex
	{
		kRampAngles,
		kRampMaterials,
		kBounce,
		kRolling,
		kTowers,
		kPyramids,
		kChains,
		kDominoes,
		kExhibitCount
	};

	// Orbital camera
	float radius = 38.0f;       // Distance from the target
	float alpha = 0.0f;         // Horizontal angle (yaw)
	float beta = 0.65f;         // Vertical angle (pitch)

	float sensitivity = 0.005f; // Mouse sensitivity
	float zoomSpeed = 1.0f;     // Mouse wheel zoom speed
	float panSpeed = 12.0f;     // Meters per second while WASD is held

	Camera camera;

	bool paused = true;
	Quanta::PhysicsWorld* physicsWorld = nullptr;

	// What is drawn.
	bool showBounds = false;
	bool showContacts = false;
	bool showJoints = true;
	bool showLabels = true;

	// The surface materials of the exhibits. Made once, shared by all exhibits.
	SurfaceMaterialHandle iceMaterial = 0;
	SurfaceMaterialHandle rubberMaterial = 0;
	SurfaceMaterialHandle bouncyMaterial = 0;
	SurfaceMaterialHandle superBallMaterial = 0;
	SurfaceMaterialHandle lowRollingMaterial = 0;
	SurfaceMaterialHandle highRollingMaterial = 0;

	// The floor and the probe: always there.
	std::vector<SceneCollider> worldColliders;
	RigidbodyHandle probeBody = RigidbodyHandle(0);

	Exhibit exhibits[kExhibitCount];

	// Read from the world every frame, before drawing.
	std::vector<ContactView> contactViews;
	std::vector<bool> bodyInContact;        // Indexed by the rigidbody handle
	std::vector<bool> colliderInPair;       // Indexed by the collider handle

	// ------ Building -------

	// Adds a static collider of the shape, with a shape of its own, and remembers it in 'into'.
	void AddStaticCollider(std::vector<SceneCollider>& into, const AnyShape& shape, const Math::Pose& worldPose, SurfaceMaterialHandle material, Color color);

	// A dynamic body with one collider of the shape, its inertia taken from the shape. Remembered by the exhibit.
	RigidbodyHandle SpawnBody(Exhibit& exhibit, const AnyShape& shape, float mass, const Math::Pose& pose, SurfaceMaterialHandle material, Color color);

	// A link between two bodies, or between a body and a world point. The anchors are relative to the bodies' origins.
	void AddLink(Exhibit& exhibit, RigidbodyHandle bodyA, const Math::Vector3& anchorA, RigidbodyHandle bodyB, const Math::Vector3& anchorB, float length);
	void AddWorldLink(Exhibit& exhibit, RigidbodyHandle body, const Math::Vector3& anchor, const Math::Vector3& worldAnchor, float length);

	// A ramp tilted around the Z axis, raised so its lower end is just above the floor. Returns its pose.
	Math::Pose AddRamp(Exhibit& exhibit, const Math::Vector3& center, float angle, float halfLength, float halfWidth, SurfaceMaterialHandle material, Color color);

	// The pose of a box resting on a ramp, 'along' meters up the slope from the ramp's center.
	Math::Pose PoseOnRamp(const Math::Pose& ramp, float rampHalfThickness, float boxHalfHeight, float along) const;

	void AddFloor();
	void AddProbe();
	void MoveProbe();
	void CreateMaterials();

	// ------ Exhibits -------

	void SpawnRampAngles(Exhibit& exhibit);
	void SpawnRampMaterials(Exhibit& exhibit);
	void SpawnBounce(Exhibit& exhibit);
	void SpawnRolling(Exhibit& exhibit);
	void SpawnTowers(Exhibit& exhibit);
	void SpawnPyramids(Exhibit& exhibit);
	void SpawnChains(Exhibit& exhibit);
	void SpawnDominoes(Exhibit& exhibit);

	// Removes the exhibit if it is there, and spawns it again.
	void SpawnExhibit(int index);

	// Removes everything the exhibit spawned.
	void RemoveExhibit(int index);

	void RemoveAllExhibits();

	// Removes one body of an exhibit, with its colliders, shapes and joints.
	void RemoveBody(Exhibit& exhibit, RigidbodyHandle body);

	// Removes the bodies that fell off the floor.
	void RemoveFallenBodies();

	int CountBodies() const;

	// ------ Reading the world -------

	// Reads the world's contacts into contactViews and bodyInContact, with the bodies' current poses.
	void UpdateContactViews();

	// Marks the colliders that are in one of the broad phase's pairs.
	void UpdatePairFlags();

	// ------ Drawing -------

	void DrawCollider(const SceneCollider& collider, bool highlighted) const;
	void DrawJoint(const SceneJoint& joint) const;
	void DrawContact(const ContactView& contact) const;
	void DrawBounds() const;
	void DrawLabel(const Math::Vector3& position, const std::string& text, int fontSize, Color color) const;

public:
	PlaygroundScene();

	~PlaygroundScene();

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
