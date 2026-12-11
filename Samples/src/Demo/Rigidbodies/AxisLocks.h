#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// A bucket of shapes locked to the XY plane, and a shelf of boxes with one lock each to drag around.
	class AxisLocks : public PhysicsDemo
	{
	public:
		AxisLocks();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	private:
		std::vector<Quanta::ColliderHandle> statics = {};
		std::vector<Quanta::RigidbodyHandle> planeBodies = {};
		std::vector<Quanta::RigidbodyHandle> shelfBodies = {};
		std::vector<std::string> shelfLabels = {};
	};
}
