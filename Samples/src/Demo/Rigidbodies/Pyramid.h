#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{

	// A pyramid of boxes, showcasing stable stacking.
	class Pyramid : public PhysicsDemo
	{
	public:
		Pyramid();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	private:
		Quanta::ColliderHandle floor;

		std::vector<Quanta::RigidbodyHandle> boxes = {};

		void SpawnPyramid(const Quanta::Math::Pose& spawnPose, int baseSize);
	};

}
