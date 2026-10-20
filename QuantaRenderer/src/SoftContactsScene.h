#pragma once
#include "SceneBase.h"
#include <Quanta.h>

#include <raylib.h>

#include <string>
#include <variant>
#include <vector>

namespace Quanta::Sandbox
{

// Exhibits for testing contacts between softbodies and rigidbodies, and between softbodies.
// Each is spawned and removed with a key. Bounds come straight from the broad phase.
class SoftContactsScene : public SceneBase
{
private:
	using AnyShape = std::variant<Sphere, Box, Capsule>;

	// A rigid collider of the scene, with what the scene needs to draw it.
	struct SceneCollider
	{
		ColliderHandle handle;
		ShapeHandle shapeHandle;    // Each collider has a shape of its own, removed together with it
		AnyShape shape;
		Color color;

		bool isStatic;
		RigidbodyHandle body;       // Only used when not static
	};

	// A softbody of the scene and its collider.
	struct SceneSoftbody
	{
		SoftbodyHandle handle;
		ColliderHandle collider;
		Color color;
		float particleRadius;       // The collider's thickness: how far from a particle a surface is touched
	};

	// A text drawn over a point of the world.
	struct SceneLabel
	{
		Math::Vector3 position;
		std::string text;
	};

	// A link joint holding one particle of a softbody at a point in the world, as the scene needs it to draw it.
	struct SceneParticleLink
	{
		SoftbodyHandle softbody;
		int particle;
		Math::Vector3 anchor;
	};

	// One exhibit: what it spawned, so it can be removed again.
	struct Exhibit
	{
		std::string name;
		std::string description;
		Math::Vector3 spot;

		bool spawned = false;

		std::vector<RigidbodyHandle> bodies;
		std::vector<SceneCollider> bodyColliders;
		std::vector<SceneCollider> staticColliders;
		std::vector<SceneSoftbody> softbodies;
		std::vector<SceneParticleLink> particleLinks;   // Removed by the world together with their softbody
		std::vector<SceneLabel> labels;
	};

	// The meshes the softbodies are made from, loaded once.
	enum MeshIndex
	{
		kBall,
		kJelly,
		kTorus,
		kLiver,
		kMeshCount
	};

	enum ExhibitIndex
	{
		kSoftOnStatic,
		kSoftOnRamp,
		kRigidOnSoft,
		kLiverAndProbe,
		kSoftOnSoft,
		kExhibitCount
	};

	// What kind of colliders a broad phase pair joins. Decides its color, and is counted in the GUI.
	enum class PairKind
	{
		RigidRigid,
		RigidSoft,
		SoftSoft
	};

	// One point of a rigid contact of the last substep, in world space, ready to draw.
	struct ContactView
	{
		Math::Vector3 pointA;
		Math::Vector3 pointB;
		Math::Vector3 normal;
	};

	// Orbital camera
	float radius = 30.0f;       // Distance from the target
	float alpha = 0.0f;         // Horizontal angle (yaw)
	float beta = 0.5f;          // Vertical angle (pitch)

	float sensitivity = 0.005f; // Mouse sensitivity
	float zoomSpeed = 1.0f;     // Mouse wheel zoom speed
	float panSpeed = 10.0f;     // Meters per second while the arrow keys are held

	Camera camera;

	bool paused = true;
	Quanta::PhysicsWorld* physicsWorld = nullptr;

	// What is drawn.
	bool showBounds = true;
	bool showPairs = false;
	bool showContacts = false;
	bool showParticles = false;
	bool showLabels = true;

	// The softbodies' material, applied to all of them.
	SoftPhysicsMaterialDescription softMaterial = SoftPhysicsMaterialDescription::Default();

	// The surface materials of the rigid colliders. Softbody colliders can't have one yet: they use material 0.
	SurfaceMaterialHandle floorMaterial = 0;
	SurfaceMaterialHandle steelMaterial = 0;    // The probe and the obstacles: smooth
	SurfaceMaterialHandle woodMaterial = 0;     // The rigid bodies dropped onto the torus
	SurfaceMaterialHandle iceMaterial = 0;
	SurfaceMaterialHandle rubberMaterial = 0;

	// The softbody descriptions, scaled and centered, ready to be spawned. Empty when a mesh couldn't be loaded.
	SoftbodyDescription meshes[kMeshCount];

	// The average edge length of each mesh. A particle's collision radius is a share of it, so the particles of
	// a fine mesh are small and those of a coarse one large: just enough to close most of the gaps between them.
	float meshEdgeLength[kMeshCount] = {};
	float particleRadiusScale = 0.4f;   // Collision radius / average edge length. Applied to softbodies spawned after it is changed.

	// The floor and the probe: always there.
	std::vector<SceneCollider> worldColliders;
	RigidbodyHandle probeBody = RigidbodyHandle(0);

	Exhibit exhibits[kExhibitCount];

	// Read from the world every frame, before drawing.
	std::vector<ContactView> contactViews;
	int pairCounts[3] = { 0, 0, 0 };    // Indexed by PairKind

	// ------ Building -------

	// Imports the mesh, scaled, converts it to a softbody of the given mass, and moves its center to the origin.
	// 'rotation' turns meshes made with another up axis upright.
	bool LoadMesh(MeshIndex index, const std::string& path, float scale, float mass, const Math::Quaternion& rotation);

	void CreateMaterials();

	void AddStaticCollider(std::vector<SceneCollider>& into, const AnyShape& shape, const Math::Pose& worldPose, SurfaceMaterialHandle material, Color color);
	RigidbodyHandle SpawnBody(Exhibit& exhibit, const AnyShape& shape, float mass, const Math::Pose& pose, SurfaceMaterialHandle material, Color color);

	// A ramp tilted around Z, its +X end high and its low end just above the floor. Returns its pose.
	Math::Pose AddRamp(Exhibit& exhibit, const Math::Vector3& center, float angle, float halfLength, float halfWidth, SurfaceMaterialHandle material, Color color);

	// A softbody of the mesh with its center at 'position', with a collider. Nothing is spawned if the mesh didn't load.
	void SpawnSoftbody(Exhibit& exhibit, MeshIndex mesh, const Math::Vector3& position, Color color);

	// The lowest point of a loaded mesh below its center: how high to place it so it rests on the floor.
	float MeshBottom(MeshIndex mesh) const;

	// Hangs the exhibit's last spawned softbody from 'count' particles of its upper surface, each by a link to a point straight above it,
	// all at 'length' above the body's top. The particles are spread over the whole top, so it hangs evenly.
	void SuspendSoftbody(Exhibit& exhibit, int count, float length);

	// The camera's forward and right directions along the floor: the probe and the view move relative to them.
	void GetCameraFloorAxes(Math::Vector3& forward, Math::Vector3& right) const;

	void AddFloor();
	void AddProbe();
	void MoveProbe();

	// ------ Exhibits -------

	void SpawnSoftOnStatic(Exhibit& exhibit);
	void SpawnSoftOnRamp(Exhibit& exhibit);
	void SpawnRigidOnSoft(Exhibit& exhibit);
	void SpawnLiverAndProbe(Exhibit& exhibit);
	void SpawnSoftOnSoft(Exhibit& exhibit);

	void SpawnExhibit(int index);
	void RemoveExhibit(int index);
	void RemoveAllExhibits();

	// Writes softMaterial into every softbody.
	void ApplySoftMaterial();

	// ------ Reading the world -------

	// What a collider belongs to: a softbody, a rigidbody, or nothing (static).
	OwnerType GetOwnerType(ColliderHandle collider) const;

	void UpdateContactViews();
	void UpdatePairCounts();

	// ------ Drawing -------

	void DrawCollider(const SceneCollider& collider) const;
	void DrawSoftbody(const SceneSoftbody& softbody) const;
	void DrawBounds() const;
	void DrawPairs() const;
	void DrawContact(const ContactView& contact) const;
	void DrawLabel(const Math::Vector3& position, const std::string& text, int fontSize, Color color) const;

public:
	SoftContactsScene();

	~SoftContactsScene();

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
