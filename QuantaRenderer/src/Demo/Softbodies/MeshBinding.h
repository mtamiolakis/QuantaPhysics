#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <Quanta/Utilities/TetrahedralMeshEmbedding.h>

namespace QuantaRenderer::Demos
{
	// Cube Stacking, showcasing contact stability.
	class MeshBinding : public PhysicsDemo
	{
	public:
		MeshBinding();

		~MeshBinding();

		void Submit(RenderList& list) override;

		void DrawDescription() override;

		void DrawDemoDebug() override;

		void DrawDemoGUI() override;

	private:
		Quanta::ColliderHandle floor;

		Quanta::SoftbodyHandle softbody;

		Model surfaceMeshModel;

		bool showRenderMesh = true;
		bool showSimulationMesh = false;

		std::vector<Quanta::Utilities::TetrahedralMeshEmbedding> embeddings; // One per mesh
	};

}
