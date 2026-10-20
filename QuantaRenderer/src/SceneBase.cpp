#include "SceneBase.h"
#include <Quanta.h>
#include <raylib.h>

namespace Quanta::Sandbox
{



	SceneBase::SceneBase()
		:isLoaded(false)
	{

	}

	SceneBase::~SceneBase()
	{}

	std::string SceneBase::GetSceneName() const
	{
		return "Untitled";
	}

	void SceneBase::Load()
	{
		isLoaded = true;
	}

	void SceneBase::Unload()
	{
		isLoaded = false;
	}

	void SceneBase::DrawSoftbodyParticles(const SoftbodyRef& body) const
	{
		int particleCount = body.ParticleCount();

		Vector3* it = reinterpret_cast<::Vector3*>(body.GetInternalParticlePositions());

		for (int i = 0; i < particleCount; i++)
		{
			DrawSphereEx(*it++, 0.01f, 3, 5, RED);
		}
	}

	void SceneBase::DrawSoftbodyWireframe(const SoftbodyRef& body) const
	{
		int distanceConstraintCount = body.DistanceConstraintCount();

		DistanceConstraint* it = body.GetInternalDistanceConstraints();
		Vector3* partIt = reinterpret_cast<::Vector3*>(body.GetInternalParticlePositions());

		for (int i = 0; i < distanceConstraintCount; i++)
		{
			DrawLine3D(partIt[it->a], partIt[it->b], RED);
			it++;
		}

	}

	void SceneBase::DrawSolverTimeStep(const float currTimeStep, const float targetTimeStep) const
	{
		const float load = currTimeStep / targetTimeStep;

		Color c;
		if (load < 0.25f) c = LIME;
		else if (load < 0.50f) c = YELLOW;
		else if (load < 0.80f) c = ORANGE;
		else if (load < 1.00f) c = RED;
		else c = MAROON;

		DrawText(TextFormat("Physics: %.1f ms", currTimeStep), GetScreenWidth() - 180, 30, 20, c);
	}

	Quanta::Utilities::TetrahedralMesh SceneBase::ImportTetMesh(const std::string& modelPath, const Quanta::Utilities::MshImportOptions& importOptions) const
	{
		printf("[%s] Importing Model: %s\n", GetSceneName().c_str(), modelPath.c_str());

		Quanta::Utilities::TetrahedralMesh tetMesh = {};

		std::string error = {};

		if (Quanta::Utilities::ImportTetrahedralMeshFromMshFile(modelPath, importOptions, tetMesh, &error))
		{
			printf("[%s] Model Imported Successfully: \'%s\'\n", GetSceneName().c_str(), modelPath.c_str());
		}
		else
		{
			printf("[%s] Error Importing Model \'%s\': %s\n", GetSceneName().c_str(), modelPath.c_str(), error);
		}

		return tetMesh;
	}

	Quanta::SoftbodyDescription SceneBase::ConvertToSoftbody(const Quanta::Utilities::TetrahedralMesh& tetMesh, Quanta::Utilities::SoftbodyConversionOptions softbodyOptions) const
	{
		printf("[%s] Converting Model to Softbody...\n", GetSceneName().c_str());

		Quanta::SoftbodyDescription desc = {};

		if (Quanta::Utilities::ConvertTetrahedralMeshToSoftbody(tetMesh, desc, softbodyOptions))
		{
			printf("[%s] Conversion successful {Particles, DistanceConstraints, VolumeConstraints}{%d, %d, %d}\n", GetSceneName().c_str(), desc.particles.size(), desc.distanceConstraints.size(), desc.volumeConstraints.size());
		}
		else 
		{
			printf("[%s] Error Converting TetMesh to Softbody...\n", GetSceneName().c_str());
		}

		return desc;
	}

}