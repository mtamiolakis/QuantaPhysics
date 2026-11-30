#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// A crane with a radial force field that pulls the metal crates.
	class MagnetCrane : public PhysicsDemo
	{
	public:
		MagnetCrane();

		void Submit(RenderList& list) override;

		bool OnDemoInput(const InputEvent& event) override;

		void DrawDescription() override;

		void DrawDemoGUI() override;

		void DrawDemoDebug() override;

	protected:
		void PreStep(float dt) override;

	private:
		// Held crane controls: W/S hoist, A/D move
		enum Control { MoveLeft, MoveRight, HoistUp, HoistDown, ControlCount };
		bool held[ControlCount] = {};

		static int ControlIndex(int key);

		Quanta::RigidbodyRef craneRef;
		Quanta::RigidbodyRef magnetRef;
		Quanta::ForceFieldRef forceField;

		bool magnetEnabled = false;
		float cranePos = 0.0f;
		float cableLength = 1.9f;

		std::vector<Quanta::ColliderRef> staticColliders;
		std::vector<Quanta::RigidbodyRef> rigidbodies;
		std::vector<Quanta::SoftbodyRef> softbodies;

		void SpawnCrane();

		void SpawnBoxes();
	};
}
