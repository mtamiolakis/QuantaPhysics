#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{

	// Pyramid of Cubes, showcasing contact stability.
	class Pyramid : public PhysicsDemo
	{
	public:
		Pyramid();

		void Submit(RenderList& list) const override;

	private:
		Quanta::ColliderHandle floor;

		std::vector<Quanta::RigidbodyHandle> boxes = {};

		void SpawnPyramid(const Quanta::Math::Pose& spawnPose, int baseSize);
	};

}
