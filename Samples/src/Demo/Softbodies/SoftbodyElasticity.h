#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// Two jellies side by side, one with distance & volume constraints and one with elasticity constraints.
	class SoftbodyElasticity : public PhysicsDemo
	{
	public:
		SoftbodyElasticity();
		~SoftbodyElasticity();

		void SubmitDemo(RenderList& list) override;
		void DrawDescription() override;

	private:
		Quanta::ColliderHandle floor;
		Utilities::SkinnedSoftbody volumeJelly;
		Utilities::SkinnedSoftbody elasticityJelly;
	};
}
