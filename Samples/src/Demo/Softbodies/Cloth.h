#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// Cloths dropping on a rigid ball.
	class Cloth : public PhysicsDemo
	{
	public:
		Cloth();

		~Cloth();

		void Submit(RenderList& list) override;

		void DrawDescription() override;

		void DrawDemoGUI() override;

	private:
		std::vector<Quanta::ColliderHandle> staticColliders;
		std::vector<Quanta::RigidbodyHandle> rigidbodies;
		std::vector<Quanta::SoftbodyHandle> softbodies;

		std::vector<Quanta::SoftbodyHandle> cloths; // Cloth simulation handles
		std::vector<Model> surfaceMeshModels; // High res surface mesh models for cloth rendering
		std::vector<std::vector<Quanta::Utilities::TriangleMeshEmbedding>> clothEmbeddings; // Mesh embeddings for cloth rendering (each cloth may haver multiple meshes)

		void SpawnCloth(const char* clothSimPath, const char* clothRenderMeshPath, Quanta::Math::Pose spawnPose);
	};
}
