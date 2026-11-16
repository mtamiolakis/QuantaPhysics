#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// Boxes, spheres and capsules dropped through a grid of static pegs into a walled arena.
	// A broad phase benchmark: every body stays active and the pegs add many static colliders. Each spawn builds the
	// same scene (fixed seed) and averages its timings over a fixed number of steps, so runs can be compared.
	class RigidbodyPile : public PhysicsDemo
	{
	public:
		RigidbodyPile();

		void Step(const float dt) override;
		void Submit(RenderList& list) override;
		void DrawHelpGUI() override;
		void DrawGUI() override;

	private:
		// Timings of a benchmark run: sums while it runs, averages once it's done.
		struct RunStats
		{
			int steps = 0;
			double stepMilliseconds = 0.0;
			double broadPhaseMilliseconds = 0.0;
			double updateCollidersMilliseconds = 0.0;
			double pairs = 0.0;
		};

		Quanta::ColliderHandle floor;
		std::vector<Quanta::ColliderHandle> walls;
		std::vector<Quanta::ColliderHandle> pegs;
		std::vector<Quanta::RigidbodyHandle> bodies;   // body i has shape i % 3: box, sphere, capsule

		Quanta::ShapeHandle bodyShapes[3] = {};
		Quanta::ShapeHandle pegShape = {};

		int bodyCount = 15000;
		int pegGridSize = 0;                          // pegs per side

		RunStats run;
		bool measuring = false;
		RunStats lastRun;
		bool hasLastRun = false;
		int lastRunBodies = 0;
		int lastRunPegs = 0;

		// Smoothed, so they're readable.
		float stepMilliseconds = 0.0f;
		float broadPhaseMilliseconds = 0.0f;

		bool drawBodies = true;

		void SpawnArena();

		// Removes the bodies and pegs, spawns them again from the settings, and starts a benchmark run.
		void Respawn();

		void SpawnPegs(int gridSize);
		void SpawnBodies(int count);
		void RemoveBodiesAndPegs();
	};
}
