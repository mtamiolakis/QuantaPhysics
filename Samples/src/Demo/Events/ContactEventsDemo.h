#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// A rigid capsule dropped on a softbody and a cloth: each changes color by what it touches, tracked with contact events.
	class ContactEventsDemo : public PhysicsDemo
	{
	public:
		ContactEventsDemo();

		~ContactEventsDemo();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	protected:
		void PostStep(float dt) override;

	private:
		// The touching pairs: added on a contact's begin event, removed on its end event.
		std::unordered_set<Quanta::ColliderPair, Quanta::ColliderPair::Hash> touching;

		std::vector<Quanta::ColliderRef> staticColliders;
		std::vector<Quanta::RigidbodyRef> rigidbodies;
		std::vector<QuantaRenderer::Demos::Utilities::SkinnedSoftbody> softbodies;
		std::vector<QuantaRenderer::Demos::Utilities::SkinnedCloth> cloths;

		// Whether the two colliders are touching.
		bool IsTouching(const Quanta::ColliderHandle colA, const Quanta::ColliderHandle colB) const;

		// Whether the collider is touching any collider other than 'ignored'.
		bool IsTouchingAnyOtherThan(Quanta::ColliderHandle collider, Quanta::ColliderHandle ignored) const;

		// Red if any of the colliders touches another body, magenta if only the floor, orange if nothing.
		Color ContactColor(Quanta::Collections::Span<Quanta::ColliderHandle> colliders) const;

		void SpawnSoftbody();
		void SpawnCloth();
		void SpawnRigidbody();
	};
}
