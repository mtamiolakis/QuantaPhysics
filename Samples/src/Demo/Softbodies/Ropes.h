#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// A rope pinned at one end, one pinned at both ends with balls on it, a loop on a bar, a box of noodles, and a crate hung by four ropes.
	class Ropes : public PhysicsDemo
	{
	public:
		Ropes();
		~Ropes();

		void SubmitDemo(RenderList& list) override;
		void DrawDescription() override;

	private:
		Quanta::ColliderHandle floor;
		Quanta::ColliderHandle bar;
		Quanta::RigidbodyHandle balls[2];
		Utilities::SkinnedRope ropes[3];
		std::vector<Quanta::ColliderHandle> walls;
		std::vector<Utilities::SkinnedRope> noodles;
		Quanta::RigidbodyHandle crate;
		Utilities::SkinnedRope crateRopes[4];
	};
}
