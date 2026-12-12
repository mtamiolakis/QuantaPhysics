#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// Small planets, each with a radial gravity field that replaces world gravity near it, and a room where gravity points up.
	class Planetoids : public PhysicsDemo
	{
	public:
		Planetoids();
		~Planetoids();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

		void DrawDemoGUI() override;

		void DrawDemoDebug() override;

	private:
		struct Planet
		{
			Quanta::ColliderHandle collider;
			Quanta::ForceFieldRef field;
		};

		std::vector<Quanta::ColliderHandle> staticColliders;
		std::vector<Planet> planets;
		std::vector<Quanta::RigidbodyHandle> lightBodies;
		std::vector<Quanta::RigidbodyHandle> heavyBodies;
		std::vector<Quanta::RigidbodyHandle> flippedBodies;
		std::vector<Utilities::SkinnedSoftbody> softbodies;

		Quanta::FieldRegion flipRoom = Quanta::FieldRegion::Box(Quanta::Math::Pose(Quanta::Math::Vector3(0.0f, 1.5f, 0.0f), Quanta::Math::Quaternion::Identity()), Quanta::BoxDescription(3.0f, 3.0f, 3.0f));
		float gravity = 9.81f;   // m/s^2 at every planet's surface

		void SpawnPlanet(const Quanta::Math::Vector3& center, float radius, float reach);
		void SpawnBodies(const Quanta::Math::Vector3& center, float distance, int count);
		void SpawnFlipRoom();
	};
}
