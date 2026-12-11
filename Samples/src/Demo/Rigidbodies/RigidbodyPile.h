#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// Boxes, spheres and capsules dropped through a grid of static pegs into a walled arena.
	// Every body stays active and the pegs add many static colliders. Each spawn builds the same scene (fixed seed).
	class RigidbodyPile : public PhysicsDemo
	{
	public:
		RigidbodyPile();

		void SubmitDemo(RenderList& list) override;
		void DrawDescription() override;
		void DrawDemoGUI() override;

	private:
		Quanta::ColliderHandle floor;
		std::vector<Quanta::ColliderHandle> walls;
		std::vector<Quanta::ColliderHandle> pegs;
		std::vector<Quanta::RigidbodyHandle> bodies;   // body i has shape i % 3: box, sphere, capsule

		Quanta::ShapeHandle bodyShapes[3] = {};
		Quanta::ShapeHandle pegShape = {};

		int bodyCount = 15000;
		int pegGridSize = 0;                          // pegs per side

		bool drawBodies = true;

		void SpawnArena();

		// Removes the bodies and pegs, and spawns them again from the settings.
		void Respawn();

		void SpawnPegs(int gridSize);
		void SpawnBodies(int count);
		void RemoveBodiesAndPegs();
	};
}
