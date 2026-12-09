#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <Quanta/Utilities/TetrahedralMeshEmbedding.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// The U-shaped triangle mesh ramp with softbody tori standing up like wheels, rolling down.
	class SoftbodyMeshRamp : public PhysicsDemo
	{
	public:
		SoftbodyMeshRamp();
		~SoftbodyMeshRamp();

		void Submit(RenderList& list) override;
		void DrawDescription() override;
		void DrawDemoDebug() override;
		void DrawDemoGUI() override;

	private:
		// A spawned torus and its own copy of the surface mesh, deformed every frame.
		struct Instance
		{
			Quanta::SoftbodyHandle body;
			Quanta::ShapeHandle shape;
			Model model;
		};

		Model rampModel = {};
		Quanta::ShapeHandle rampShape = {};
		Quanta::ColliderHandle ramp;

		// The torus, loaded once: the description every spawn is added from, and its surface mesh's embedding (one per mesh).
		bool torusValid = false;
		Quanta::SoftbodyDescription torusDesc;
		Quanta::SoftbodyBuildOutput torusBuild;   // The surface triangles in shapeIndices
		std::vector<Quanta::Utilities::TetrahedralMeshEmbedding> torusEmbeddings;

		std::vector<Instance> instances;

		bool showRamp = true;
		bool showRenderMesh = true;
		bool showActiveEdges = false;

		// Imports the torus's tetrahedral mesh and binds its surface mesh to it.
		void LoadTorus();

		// A torus at the start, stood up like a wheel.
		void SpawnTorus();

		void RemoveTori();
	};
}
