#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// Balls rolling, showcasing rolling resistance between surfaces.
	class RollingResistance : public PhysicsDemo
	{
	public:
		RollingResistance();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	private:
		struct Label
		{
			Quanta::Math::Vector3 position;
			std::string text;
		};

		Quanta::ColliderHandle floor;

		std::vector<Quanta::RigidbodyHandle> balls = {};
		std::vector<Label> labels = {};
	};

}
