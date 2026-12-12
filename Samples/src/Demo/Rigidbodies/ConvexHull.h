#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{

	// Rocks with convex hull shapes, dropped in grids on a triangle mesh terrain.
	class ConvexHull : public PhysicsDemo
	{
	public:
		ConvexHull();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

		void DrawDemoGUI() override;

	private:
		Quanta::ColliderHandle floor;

		int gridHeight = 10;                  // Layers of rocks per spawn
		Quanta::Math::Vector3 convexCenter;   // The hull's center in the model, the collider's local position
		Quanta::ShapeHandle convexShape;      // Shared by every rock

		bool showMesh = true;

		std::vector<Quanta::RigidbodyHandle> bodies = {};

		// Drops a 15 x 15 grid of rocks, 'layers' high.
		void SpawnRocks(int layers);

		void RemoveRocks();
	};

}
