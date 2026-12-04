#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// A rigid ball dropped on a stack of two soft ones: each changes colour while it touches another body, and their contacts are drawn.
	class ContactEventsDemo : public PhysicsDemo
	{
	public:
		ContactEventsDemo();

		~ContactEventsDemo();

		void Submit(RenderList& list) override;

		void DrawDescription() override;

		// Are the two colliders touching
		bool IsTouching(const Quanta::ColliderHandle colA, const Quanta::ColliderHandle colB) const;

		// Is the collider touching any other collider
		bool IsTouchingAny(const Quanta::ColliderHandle col) const;

		// Is the collider touching any collider other than 'ignored'
		bool IsTouchingAnyOtherThan(Quanta::ColliderHandle collider, Quanta::ColliderHandle ignored) const;
	
	protected:
		void PostStep(float dt) override;

	private:
		
		std::unordered_set<Quanta::ColliderPair, Quanta::ColliderPair::Hash> touching;

		std::vector<Quanta::ColliderRef> staticColliders;
		std::vector<Quanta::RigidbodyRef> rigidbodies;
		std::vector<QuantaRenderer::Demos::Utilities::SkinnedSoftbody> softbodies;
		std::vector< QuantaRenderer::Demos::Utilities::SkinnedCloth> cloths;

		void SpawnSoftbody();
		void SpawnCloth();
		void SpawnRigidbody();
	};
}
