#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// A rigid ball dropped on a stack of two soft ones: each changes colour while it touches another body, and their contacts are drawn.
	class JointEventsDemo : public PhysicsDemo
	{
	public:
		JointEventsDemo();

		~JointEventsDemo();

		void Submit(RenderList& list) override;

		void DrawDescription() override;

		void DrawDemoDebug() override;

	protected:
		void PostStep(float dt) override;

	private:

		std::vector<Quanta::ColliderRef> staticColliders;
		std::vector<Quanta::RigidbodyRef> rigidbodies;

		// <handle, broken>
		std::unordered_map<int, bool> joints;
		Quanta::JointHandle distanceJoint;
		Quanta::JointHandle sliderJoint;
		Quanta::JointHandle hingeJoint;

		void SpawnDistanceJoint();
		void SpawnSliderJoint();
		void SpawnHingeJoint();
	};
}
