#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// A rigid ball dropped on a stack of two soft ones: each changes colour while it touches another body, and their contacts are drawn.
	class TriggerEventsDemo : public PhysicsDemo
	{
	public:
		TriggerEventsDemo();

		~TriggerEventsDemo();

		void Submit(RenderList& list) override;

		void DrawDescription() override;

	protected:
		void PostStep(float dt) override;

	private:

		std::unordered_set<Quanta::ColliderPair, Quanta::ColliderPair::Hash> triggering;

		std::vector<Quanta::ColliderRef> staticColliders;
		std::vector<Quanta::RigidbodyRef> rigidbodies;
		std::vector<QuantaRenderer::Demos::Utilities::SkinnedSoftbody> softbodies;
		std::vector< QuantaRenderer::Demos::Utilities::SkinnedCloth> cloths;

		bool IsInTrigger(const Quanta::ColliderHandle trigger, const Quanta::ColliderHandle collider) const;

		void SpawnSoftbody();
		void SpawnCloth();
		void SpawnRigidbody();
	};
}
