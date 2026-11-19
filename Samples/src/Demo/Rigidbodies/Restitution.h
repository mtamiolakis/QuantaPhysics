#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// Balls rolling, showcasing rolling resistance between surfaces.
	class Restitution : public PhysicsDemo
	{
	public:
		Restitution();

		void Submit(RenderList& list) override;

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
