#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// Space fires a ball from the camera that explodes after a short fuse.
	class Demolition : public PhysicsDemo
	{
	public:
		Demolition();
		~Demolition();

		void SubmitDemo(RenderList& list) override;

		bool OnDemoInput(const InputEvent& event) override;

		void DrawDescription() override;

		void DrawDemoGUI() override;

	protected:
		void PreStep(float dt) override;

	private:
		struct Bomb
		{
			Quanta::RigidbodyHandle body;
			float fuse;   // s left
		};

		std::vector<Quanta::ColliderHandle> staticColliders;
		std::vector<Quanta::RigidbodyHandle> bricks;
		std::vector<Bomb> bombs;
		std::vector<Utilities::SkinnedSoftbody> softbodies;
		Utilities::SkinnedCloth curtain;

		Quanta::ShapeHandle bombShape;
		Quanta::Explosion explosion = Quanta::Explosion(Quanta::Math::Vector3::Zero(), 1.5f, 3.0f, 60.0f);
		float fuseTime = 1.0f;       // s
		float launchSpeed = 15.0f;   // m/s

		void SpawnWall(const Quanta::Math::Vector3& base, int columns, int rows);
		void Fire();
	};
}
