#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/SkinnedSoftbody.h>
#include <Quanta.h>

namespace QuantaRenderer::Demos
{
	// A softbody simulated as a coarse tetrahedral mesh and drawn with a detailed surface mesh bound to its tetrahedra.
	class MeshBinding : public PhysicsDemo
	{
	public:
		MeshBinding();
		~MeshBinding();

		void SubmitDemo(RenderList& list) override;

		void DrawDescription() override;

		void DrawDemoDebug() override;

		void DrawDemoGUI() override;

	private:
		Quanta::ColliderHandle floor;
		Utilities::SkinnedSoftbody softbody;

		bool showRenderMesh = true;
		bool showSimulationMesh = false;
	};
}