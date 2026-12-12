#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// Balls dropped on the floor, showcasing restitution (bounciness).
	class Restitution : public PhysicsDemo
	{
	public:
		Restitution();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	private:
		Quanta::ColliderHandle floor;

		std::vector<Quanta::RigidbodyHandle> balls = {};
		std::vector<std::string> labels = {};   // Drawn above each ball
	};

}
