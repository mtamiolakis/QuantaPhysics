#pragma once
#include "SceneBase.h"
#include <Quanta.h>

#include <raylib.h>

#include <string>
#include <variant>
#include <vector>

namespace Quanta::Sandbox
{

class CollisionsScene : public SceneBase
{
private:
	using AnyShape = std::variant<Sphere, Box, Capsule>;

	// A collider of the scene's world, with what the scene needs to draw it and to check where the engine puts it.
	struct SceneCollider
	{
		ColliderHandle handle;
		AnyShape shape;
		Color color;

		bool isStatic;
		RigidbodyHandle body;       // Only used when not static
		Math::Pose localPose;       // Relative to the body's origin. For a static collider: its world pose
	};

	// The result of one check, shown in the GUI.
	struct Check
	{
		std::string description;
		bool passed;
	};

	// What the broad phase's pairs say about a collider. Decides the color of its bounds.
	enum class PairState
	{
		None,           // In no pair
		SameBody,       // Only paired with colliders of its own body
		Overlapping     // Paired with a collider of another body, or with a static collider
	};

	// Two colliders, as indices into sceneColliders.
	struct ScenePair
	{
		int a;
		int b;
	};

	// One point of a contact of the last step, in world space, ready to draw.
	struct ContactView
	{
		int colliderA;              // Index in sceneColliders, -1 when it isn't one of them
		int colliderB;

		Math::Vector3 pointA;       // On A's surface
		Math::Vector3 pointB;       // On B's surface
		Math::Vector3 normal;       // From A towards B
		float depth;                // How far they overlap now, along the normal
	};

	// A contact the scene expects the narrow phase to find, worked out by the scene itself.
	struct ExpectedContact
	{
		int a;                      // Indices in sceneColliders
		int b;

		Math::Vector3 normal;       // From A towards B
		Math::Vector3 pointA;       // On A's surface, in world space
		Math::Vector3 pointB;       // On B's surface, in world space
	};

	// Orbital camera variables
	float radius = 22.0f;       // Distance from target
	float alpha = 0.0f;         // Horizontal angle (yaw)
	float beta = 0.5f;          // Vertical angle (pitch)

	float sensitivity = 0.005f; // Mouse sensitivity
	float zoomSpeed = 0.5f;     // Mouse wheel zoom speed

	Camera camera;

	bool paused = true;
	Quanta::PhysicsWorld* physicsWorld = nullptr;

	std::vector<SceneCollider> sceneColliders;
	std::vector<Check> checks;

	// The GUI lists only the failed checks, unless this is set.
	bool showAllChecks = false;

	// The bodies spawned with the number keys, oldest first.
	std::vector<RigidbodyHandle> spawnedBodies;

	// The name of the last set that was spawned, shown in the GUI.
	std::string lastSpawnedSet;

	// The kinematic sphere that is moved with the keyboard, to push the other bodies.
	RigidbodyHandle probeBody = RigidbodyHandle(0);

	// The broad phase's pairs of the last step, sorted out per collider. Parallel to sceneColliders.
	std::vector<PairState> pairStates;
	int overlappingPairCount = 0;       // Pairs between colliders of different bodies
	int sameBodyPairCount = 0;          // Pairs between two colliders of one body

	// How many steps were compared with the pairs the scene expected, and how many of them differed.
	int checkedStepCount = 0;
	int wrongStepCount = 0;

	// The world's contacts, read again every frame. inContact is parallel to sceneColliders.
	std::vector<ContactView> contactViews;
	std::vector<bool> inContact;
	float deepestContact = 0.0f;        // The largest overlap of the contacts right now

	// The mass frame of every collider's body just before the last step (identity for a static collider).
	// The contacts store their points in that frame. Parallel to sceneColliders.
	std::vector<Math::Pose> preStepMassPoses;

	// How many steps were compared with the contacts the scene expected, how many differed, and why the last one did.
	int checkedContactStepCount = 0;
	int wrongContactStepCount = 0;
	std::string lastContactMismatch;
	bool previousContactStepMatched = true;     // So a run of wrong steps is printed once

	// Records the result of a check and prints it.
	void Expect(bool passed, const std::string& description);

	int PassedCheckCount() const;

	// ------ Building the scene -------

	// Adds the shape to the world and a collider of it to the body. 'localPose' is relative to the body's origin.
	void AddSceneCollider(const AnyShape& shape, RigidbodyHandle body, const Math::Pose& localPose, Color color);

	// Adds the shape to the world and a collider of it that belongs to no body.
	void AddStaticSceneCollider(const AnyShape& shape, const Math::Pose& worldPose, Color color);

	// The floor and the fixed obstacles the spawned bodies fall onto.
	void AddStaticWorld();

	// The kinematic sphere that is moved with the keyboard.
	void AddProbe();

	// Sets the probe's velocity from the keys that are held down.
	void MoveProbe();

	// A dynamic body with one collider of the shape, its inertia taken from the shape. Remembered as spawned.
	RigidbodyHandle SpawnBody(const AnyShape& shape, float mass, const Math::Pose& pose, Color color);

	// The sets of bodies the number keys spawn. Each tests a few pairs of shapes.
	void SpawnSpheres();
	void SpawnSpheresOnStatics();
	void SpawnBoxStack();
	void SpawnCapsules();
	void SpawnMixed();
	void SpawnOnRamp();
	void SpawnRain();

	// Removes a spawned body together with its collider.
	void RemoveSpawnedBody(RigidbodyHandle body);

	// Removes every spawned body.
	void ClearSpawnedBodies();

	// Removes the spawned bodies that fell off the floor.
	void RemoveFallenBodies();

	// ------ Checks made on load, each in a world of its own -------

	// Checks the shape's bounds and inertia against a sampled reference.
	void CheckShape(const std::string& name, const AnyShape& shape);

	// Checks that a handle gives back the type and index it was made from.
	void TestShapeHandles();

	// Checks which slots the shape collection hands out when shapes are added and removed.
	void TestShapeCollection();

	// Checks the bounds of rotated shapes against a sampled reference.
	void TestWorldBounds();

	// Checks adding, moving and removing colliders.
	void TestColliders();

	// ------ Checks made while the simulation runs -------

	// The index in sceneColliders of the collider with this handle, or -1.
	int FindSceneCollider(ColliderHandle handle) const;

	// The bounds of a collider at the pose the engine has it at: what the broad phase holds for it.
	Math::Bounds ComputeColliderBounds(const SceneCollider& collider) const;

	// The pairs the scene expects from the broad phase: colliders of different bodies whose bounds overlap.
	std::vector<ScenePair> FindExpectedPairs() const;

	// Do the world's pairs contain exactly the expected ones? Pairs between two colliders of one body are ignored.
	bool WorldPairsMatch(const std::vector<ScenePair>& expected) const;

	// Reads the world's pairs into pairStates and the two pair counts.
	void UpdatePairStates();

	// Is the contact's owner the owner of this collider?
	bool OwnerMatches(const OwnerHandle& owner, const SceneCollider& collider) const;

	// The pose of the collider's body's mass frame right now. Identity for a static collider.
	Math::Pose GetMassPose(const SceneCollider& collider) const;

	// The collider of this owner nearest to the point. A body can have several colliders, and static colliders all have the same owner.
	int FindColliderOfOwner(const OwnerHandle& owner, const Math::Vector3& worldPoint) const;

	// The contacts between two spheres, worked out by the scene.
	std::vector<ExpectedContact> FindExpectedSphereContacts() const;

	// Do the world's contacts between two spheres match the expected ones? Contacts with other shapes are not checked.
	// Their points are read with the poses from before the step.
	bool WorldSphereContactsMatch(const std::vector<ExpectedContact>& expected, std::string& mismatch) const;

	// Reads the world's contacts into contactViews, inContact and deepestContact, with the bodies' current poses.
	void UpdateContactViews();

	// How far the engine's collider poses are from where the scene expects them: at their body's pose combined with their local pose.
	void MeasureColliderPoseError(float& positionError, float& rotationError) const;

	// ------ Drawing -------

	void DrawSceneCollider(const SceneCollider& collider, PairState pairState, bool isInContact) const;

	void DrawContact(const ContactView& contact) const;

public:
	CollisionsScene();

	~CollisionsScene();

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
