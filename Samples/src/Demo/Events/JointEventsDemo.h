#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// Three breakable joints (distance, slider, hinge), each holding a body to a kinematic one. Pull a body hard enough and its joint breaks.
	class JointEventsDemo : public PhysicsDemo
	{
	public:
		JointEventsDemo();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

		void DrawDemoDebug() override;

	protected:
		void PostStep(float dt) override;

	private:
		std::vector<Quanta::ColliderRef> staticColliders;
		std::vector<Quanta::RigidbodyRef> rigidbodies;

		// Each breakable joint, and whether it broke.
		std::unordered_map<int, bool> joints;
		Quanta::JointHandle distanceJoint;
		Quanta::JointHandle sliderJoint;
		Quanta::JointHandle hingeJoint;

		void SpawnDistanceJoint();
		void SpawnSliderJoint();
		void SpawnHingeJoint();
	};
}
