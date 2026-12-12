#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// Three hammocks, cloths pinned at their corners, with balls, cubes and rocks dropped on them: two way coupling.
	class Hammock : public PhysicsDemo
	{
	public:
		Hammock();
		~Hammock();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

	private:
		Quanta::ColliderHandle floor;
		std::vector<Quanta::RigidbodyHandle> rigidbodies;
		std::vector<Utilities::SkinnedCloth> hammocks;

		void SpawnHammock(const Quanta::Math::Vector3& position, Color color);
	};
}