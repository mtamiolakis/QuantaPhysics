#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{

	// Three layers of boxes and platforms, each colliding only with its own layer and the floor's.
	class CollisionFiltering : public PhysicsDemo
	{
	public:
		CollisionFiltering();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	private:
		Quanta::ColliderHandle floor;

		Quanta::ColliderHandle layer1Floor;
		Quanta::ColliderHandle layer2Floor;
		Quanta::ColliderHandle layer3Floor;

		std::vector<Quanta::RigidbodyHandle> layer1Onlyboxes = {};
		std::vector<Quanta::RigidbodyHandle> layer2Onlyboxes = {};
		std::vector<Quanta::RigidbodyHandle> layer3Onlyboxes = {};

		void SpawnBoxesInGrid(std::vector<Quanta::RigidbodyHandle>& list, const Quanta::Math::Pose& spawnPose, int layer);
	};

}
