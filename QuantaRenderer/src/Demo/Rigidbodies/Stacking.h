#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{

	// Cube Stacking, showcasing contact stability.
	class Stacking : public PhysicsDemo
	{
	public:
		Stacking();

		void Submit(RenderList& list) const override;

	private:
		Quanta::ColliderHandle floor;

		std::vector<Quanta::RigidbodyHandle> boxes = {};

		void SpawnTower(const Quanta::Math::Pose& spawnPose, int towerHeight);
	};

}
