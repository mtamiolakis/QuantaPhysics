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

		void DrawHelpGUI() override;

		void DrawDebug() override;

	private:
		Quanta::ColliderHandle floor;

		Quanta::SoftbodyHandle softbody;

		Model surfaceMeshModel;

		std::vector<Quanta::Utilities::TetrahedralMeshEmbedding> embeddings; // One per mesh
	};

}
