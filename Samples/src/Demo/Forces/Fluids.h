#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// A wind tunnel and a pool: fluid fields of air and water.
	class Fluids : public PhysicsDemo
	{
	public:
		Fluids();
		~Fluids();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

		void DrawDemoGUI() override;

		void DrawDemoDebug() override;

	private:
		std::vector<Quanta::ColliderHandle> staticColliders;
		std::vector<Quanta::RigidbodyHandle> rigidbodies;
		std::vector<Utilities::SkinnedSoftbody> softbodies;
		Utilities::SkinnedCloth flag;

		Quanta::FieldRegion tunnel = Quanta::FieldRegion::Box(Quanta::Math::Pose(Quanta::Math::Vector3(-6.0f, 2.0f, 0.0f), Quanta::Math::Quaternion::Identity()), Quanta::BoxDescription(8.0f, 4.0f, 4.0f));
		Quanta::FieldRegion pool = Quanta::FieldRegion::Box(Quanta::Math::Pose(Quanta::Math::Vector3(6.0f, 0.75f, 0.0f), Quanta::Math::Quaternion::Identity()), Quanta::BoxDescription(4.0f, 1.5f, 4.0f));
		Quanta::FluidFlow wind = Quanta::FluidFlow::Air(Quanta::Math::Vector3(8.0f, 0.0f, 0.0f));
		Quanta::FluidFlow water = Quanta::FluidFlow::Water();

		Quanta::ForceFieldRef windField;
		Quanta::ForceFieldRef waterField;
		bool waterBuoyancy = true;

		void SpawnTunnel();
		void SpawnPool();
	};
}
