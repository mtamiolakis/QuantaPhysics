#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// Ramp sliding, showcasing friction between surfaces.
	class Ramps : public PhysicsDemo
	{
	public:
		Ramps();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	private:
		struct RampLabel
		{
			Quanta::Math::Vector3 position;
			std::string text;
		};

		Quanta::ColliderHandle floor;

		std::vector<Quanta::ColliderHandle> ramps = {};
		std::vector<Quanta::RigidbodyHandle> boxes = {};
		std::vector<RampLabel> labels = {};

		void SpawnRampAndBox(const Quanta::Math::Pose& spawnPose, float rampAngle, float staticFriction, float kineticFriction);
	};

}
