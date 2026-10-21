#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{

	// Cube Stacking, showcasing contact stability.
	class CollisionFiltering : public PhysicsDemo
	{
	public:
		CollisionFiltering();

		void Submit(RenderList& list) const override; 

		void DrawHelpGUI() override;

	private:
		Quanta::ColliderHandle floor;

		Quanta::ColliderHandle layer1Floor;
		Quanta::ColliderHandle layer2Floor;
		Quanta::ColliderHandle layer3Floor;

		std::vector<Quanta::RigidbodyHandle> layer1Onlyboxes = {};
		std::vector<Quanta::RigidbodyHandle> layer2Onlyboxes = {};
		std::vector<Quanta::RigidbodyHandle> layer3Onlyboxes = {};

		void SpawnBoxesInGrid(std::vector<Quanta::RigidbodyHandle>& list, Quanta::Math::Pose& spawnPose, int layer);
	};

}
