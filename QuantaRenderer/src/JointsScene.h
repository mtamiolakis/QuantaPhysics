#pragma once
#include "SceneBase.h"
#include <Quanta.h>

#include <raylib.h>

#include <vector>

namespace Quanta::Sandbox
{

class JointsScene : public SceneBase
{
private:
	// Orbital camera variables
	float radius = 14.0f;       // Distance from target
	float alpha = 0.0f;         // Horizontal angle (yaw)
	float beta = 0.3f;          // Vertical angle (pitch)

	float sensitivity = 0.005f; // Mouse sensitivity
	float zoomSpeed = 0.5f;     // Mouse wheel zoom speed

	Camera camera;

	bool paused = true;
	Quanta::PhysicsWorld* physicsWorld = nullptr;

	// The links of the chain, from top to bottom.
	std::vector<SoftbodyRef> spawnedBodies;

	// Used to draw the joints.
	Math::Vector3 worldAnchor;       // Where the topmost torus hangs from
	int topParticleIndex = 0;        // The particle a torus hangs from
	int bottomParticleIndex = 0;     // The particle the next torus hangs from

public:
	JointsScene();

	~JointsScene();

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
