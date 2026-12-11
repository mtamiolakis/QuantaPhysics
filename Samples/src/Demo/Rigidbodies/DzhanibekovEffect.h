#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{

	// A T-shaped body spinning in zero gravity, flipping over and back (the Dzhanibekov effect).
	class DzhanibekovEffect : public PhysicsDemo
	{
	public:
		DzhanibekovEffect();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	private:
		Quanta::ColliderHandle floor;

		Quanta::RigidbodyHandle body = 0;
	};

}
