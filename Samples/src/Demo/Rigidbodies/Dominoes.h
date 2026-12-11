#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{

	// A line of dominoes toppling, showcasing contact stability.
	class Dominoes : public PhysicsDemo
	{
	public:
		Dominoes();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	private:
		Quanta::ColliderHandle floor;

		std::vector<Quanta::RigidbodyHandle> dominoes = {};
	};

}