#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// A box trigger that a rigid capsule, a softbody and a cloth fall through: each turns green while inside, and a label counts them.
	class TriggerEventsDemo : public PhysicsDemo
	{
	public:
		TriggerEventsDemo();

		~TriggerEventsDemo();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	protected:
		void PostStep(float dt) override;

	private:
		std::unordered_set<Quanta::ColliderPair, Quanta::ColliderPair::Hash> triggering;

		std::vector<Quanta::ColliderRef> staticColliders;
		std::vector<Quanta::RigidbodyRef> rigidbodies;
		std::vector<QuantaRenderer::Demos::Utilities::SkinnedSoftbody> softbodies;
		std::vector<QuantaRenderer::Demos::Utilities::SkinnedCloth> cloths;

		bool IsInTrigger(const Quanta::ColliderHandle trigger, const Quanta::ColliderHandle collider) const;

		void SpawnSoftbody();
		void SpawnCloth();
		void SpawnRigidbody();
	};
}
