#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{

	// Showcasing CovnexHulls
	class ConvexHull : public PhysicsDemo
	{
	public:
		ConvexHull();

		void Submit(RenderList& list) override;

		void SpawnRocks(int gridHeight);

		void RemoveRocks();

		void DrawDescription() override;

		void DrawDemoGUI() override;

	private:
		Quanta::ColliderHandle floor;

		int gridHeight = 10;
		Quanta::Math::Vector3 convexCenter;
		Quanta::ShapeHandle convexShape;

		bool showMesh = true;

		std::vector<Quanta::RigidbodyHandle> bodies = {};
	};

}
