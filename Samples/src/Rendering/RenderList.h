#pragma once

#include <raylib.h>
#include <vector>
#include <string>

namespace QuantaRenderer
{
	enum class ShapeKind { Sphere, Box, Capsule, Plane };

	struct ShapeItem
	{
		ShapeKind kind;
		Matrix transform;			// pose with the size baked in as scale
		Color color;

		// Capsules only: drawn from a cylinder and two spheres, which need the sizes separately.
		float radius = 0.0f;
		float halfHeight = 0.0f;   // half the length of the straight part.

		// Many small ones(softbody particles and segments) : coarse meshes, so thousands stay cheap.
		bool lowPoly = false;
	};

	struct ParticleItem
	{
		const Vector3* positions;   // e.g. the softbody's particle positions, not copied
		int count;
		int stride;                 // bytes between positions, because particle positions are stored within structs
		float radius;
		Color color;
	};

	struct LabelItem
	{
		Vector3 position;     // world space; drawn centered on its screen position
		std::string text;
		Color color;
	};

	struct MeshItem
	{
		const Mesh* mesh;
		Matrix transform;
		Color color;
		bool doubleSided = false;
	};

	struct RenderList
	{
		std::vector<ShapeItem> shapes;
		std::vector<ParticleItem> particles;
		std::vector<MeshItem> meshes;
		
		std::vector<LabelItem> labels;

		void Clear() 
		{
			shapes.clear();
			particles.clear();
			meshes.clear();

			labels.clear();
		}
	};
}