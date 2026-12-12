#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{

	// A tower of cubes, showcasing stable stacking.
	class Stacking : public PhysicsDemo
	{
	public:
		Stacking();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	private:
		Quanta::ColliderHandle floor;

		std::vector<Quanta::RigidbodyHandle> boxes = {};

		void SpawnTower(const Quanta::Math::Pose& spawnPose, int towerHeight);
	};

}
