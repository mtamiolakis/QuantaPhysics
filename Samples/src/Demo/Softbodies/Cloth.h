#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// A stack of cloths dropped on a rigid ball, colliding with it, the floor and each other.
	class Cloth : public PhysicsDemo
	{
	public:
		Cloth();
		~Cloth();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	private:
		Quanta::ColliderHandle floor;
		Quanta::RigidbodyHandle ball;
		std::vector<Utilities::SkinnedCloth> cloths;
	};
}