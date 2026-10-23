#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{

	// Cube Stacking, showcasing contact stability.
	class DzhanibekovEffect : public PhysicsDemo
	{
	public:
		DzhanibekovEffect();

		void Submit(RenderList& list) override;

	private:
		Quanta::ColliderHandle floor;

		Quanta::RigidbodyHandle body = 0;
	};

}
