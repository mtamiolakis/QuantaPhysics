#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{

	// Towers of cubes, beams and capsules, showcasing stable stacking.
	class Stacking : public PhysicsDemo
	{
	public:
		Stacking();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	private:
		Quanta::ColliderHandle floor;

		std::vector<Quanta::RigidbodyHandle> boxes = {};
		std::vector<Quanta::RigidbodyHandle> beams = {};
		std::vector<Quanta::RigidbodyHandle> logs = {};

		void SpawnTower(const Quanta::Math::Pose& spawnPose, int towerHeight);
		void SpawnBeamTower(const Quanta::Math::Pose& spawnPose, int layers);
		void SpawnLogTower(const Quanta::Math::Pose& spawnPose, int layers);
	};

}
