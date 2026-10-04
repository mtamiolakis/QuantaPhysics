#pragma once

#include "SceneBase.h"
#include <Quanta.h>

#include <raylib.h>

namespace Quanta::Sandbox
{

	class BenchmarkScene : public SceneBase
	{
	private:
		// Orbital camera variables
		float radius = 10.0f;       // Distance from target
		float alpha = 0.0f;         // Horizontal angle (yaw)
		float beta = 0.5f;          // Vertical angle (pitch)

		float sensitivity = 0.005f; // Mouse sensitivity
		float zoomSpeed = 0.5f;     // Mouse wheel zoom speed

		Camera camera;

		bool paused = true;
		Quanta::PhysicsWorld* physicsWorld;
		std::vector<SoftbodyRef> spawnedBodies;

	public:
		BenchmarkScene();

		~BenchmarkScene();

		std::string GetSceneName() override;

		void Load() override;
		void Unload() override;
		void Start() override;
		void FixedUpdate(float fixedDt) override;
		void Update(float dt) override;
		void Render(float dt) override;
		void RenderGUI(float dt) override;

		bool LoadAndAddModel(const std::string& modelPath, const Quanta::Utilities::MshImportOptions& importOptions, Quanta::Utilities::SoftbodyConversionOptions softbodyOptions, Math::Pose spawnPose);
	};

};
