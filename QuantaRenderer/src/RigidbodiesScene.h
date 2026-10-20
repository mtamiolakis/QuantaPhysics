#pragma once
#include "SceneBase.h"
#include <Quanta.h>

#include <raylib.h>

#include <vector>

namespace Quanta::Sandbox
{

class RigidbodiesScene : public SceneBase
{
private:
	// The shape a rigidbody is drawn with. The solver has no shapes yet, this is only for visualization.
	enum class ShapeType
	{
		Box, Sphere, Capsule, Cylinder, Cone
	};

	struct SpawnedBody
	{
		RigidbodyHandle handle;
		ShapeType shape;

		// Box: full size on each axis.
		// Sphere: x = radius.
		// Capsule, Cylinder, Cone: x = radius, y = height (along the local Y axis).
		Math::Vector3 size;

		Color color;
	};

	// Orbital camera variables
	float radius = 16.0f;       // Distance from target
	float alpha = 0.0f;         // Horizontal angle (yaw)
	float beta = 0.3f;          // Vertical angle (pitch)

	float sensitivity = 0.005f; // Mouse sensitivity
	float zoomSpeed = 0.5f;     // Mouse wheel zoom speed

	Camera camera;

	bool paused = true;
	Quanta::PhysicsWorld* physicsWorld = nullptr;

	std::vector<SpawnedBody> spawnedBodies;

	// A joint to draw: a line from an anchor on a rigidbody to the thing it is linked to.
	struct DrawnJoint
	{
		enum class Target
		{
			World, Rigidbody, Softbody
		};

		RigidbodyHandle body;
		Math::Vector3 anchor;           // Local anchor on 'body'

		Target target;
		Math::Vector3 targetPoint;      // World: the world anchor. Rigidbody: the local anchor on 'targetBody'.
		RigidbodyHandle targetBody;     // Only used for a Rigidbody target
		int targetParticle;             // Only used for a Softbody target: a particle of 'hangingSoftbody'

		// Used to break and restore the joint.
		LinkJointDescription description;   // What the joint was created from, to be able to add it again
		JointHandle handle;                 // Only valid while the joint is not broken
		bool broken;
	};

	// The joints of the chain, from the world anchor down to the softbody.
	std::vector<DrawnJoint> drawnJoints;

	// Removes the lowest joint of the chain that is still intact.
	void BreakNextJoint();

	// Adds every broken joint back.
	void RestoreJoints();

	int IntactJointCount() const;

	// The softbody that hangs from the end of the chain.
	SoftbodyRef hangingSoftbody;

	// Removes the hanging softbody from the world, together with the joints attached to it.
	void RemoveSoftbody();

	// Adds a chain of rigidbodies hanging from a world anchor, with a softbody hanging from its last link.
	void AddChain();

	// Which impulse function the next SpaceBar press tests: 0 = linear, 1 = angular, 2 = at a point.
	int impulseMode = 0;

	// Applies a random impulse to every body, then moves on to the next impulse function.
	void ApplyRandomImpulses();

	RigidbodyHandle AddBody(ShapeType shape, const Math::Vector3& size, float mass, const Math::Vector3& position,
		const Math::Vector3& linearVelocity, const Math::Vector3& angularVelocity, Color color);

	void DrawBody(const SpawnedBody& body) const;

public:
	RigidbodiesScene();

	~RigidbodiesScene();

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
