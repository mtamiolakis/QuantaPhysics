#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// Rocks with a convex hull shape, dropped on a height field terrain.
	class HeightField : public PhysicsDemo
	{
	public:
		HeightField();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

		void DrawDemoGUI() override;

	private:
		Quanta::ColliderHandle terrain;

		Quanta::ShapeHandle rockShape;
		Quanta::Math::Vector3 rockCenter;   // The hull's center in the model, the collider's local position

		int layers = 4;
		std::vector<Quanta::RigidbodyHandle> bodies;

		void Spawn();

		void RemoveAll();
	};
}
