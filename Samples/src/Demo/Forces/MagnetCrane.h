#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// A kinematic crane whose magnet is a radial force field: it pulls the metal crates (layer 2) and leaves the wooden ones.
	class MagnetCrane : public PhysicsDemo
	{
	public:
		MagnetCrane();

		void SubmitDemo(RenderList& list) override;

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

		Quanta::ColliderHandle floor;
		std::vector<Quanta::RigidbodyHandle> crates;   // Even indices: metal (layer 2), odd: wooden (layer 3)

		void SpawnCrane();

		void SpawnBoxes();
	};
}
