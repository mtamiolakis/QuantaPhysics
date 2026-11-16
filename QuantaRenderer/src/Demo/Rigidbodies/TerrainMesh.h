#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <random>
#include <vector>

namespace QuantaRenderer::Demos
{
	// A static triangle mesh terrain with spheres dropped on it.
	class TerrainMesh : public PhysicsDemo
	{
	public:
		TerrainMesh();
		~TerrainMesh();

		void Submit(RenderList& list) override;
		void DrawDescription() override;
		void DrawDemoDebug() override;
		void DrawDemoGUI() override;

	private:
		Model terrainModel = {};
		Quanta::ShapeHandle terrainShape = {};
		Quanta::ColliderHandle terrain;

		std::vector<Quanta::RigidbodyHandle> spheres;

		// Spawn settings.
		int gridSize = 10;                  // spheres per side
		float sphereRadius = 0.5f;
		float dropHeight = 6.0f;            // above the terrain's top

		std::mt19937 random{ 12345 };       // seeded: the same drops every run

		bool showTerrain = true;
		bool showActiveEdges = false;

		// Drops a grid of spheres over the terrain.
		void DropSpheres();

		void RemoveSpheres();
	};
}
