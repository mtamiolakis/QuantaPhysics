#include "qphConvert.h"

// Build output
qphSoftbodyBuildOutput* qphCreateSoftbodyBuildOutput(void) { return ToC(new Quanta::SoftbodyBuildOutput()); }
void qphDestroySoftbodyBuildOutput(qphSoftbodyBuildOutput* output) { delete ToCpp(output); }
qphUInt32Span qphSoftbodyBuildOutput_GetParticleOfVertex(const qphSoftbodyBuildOutput* output) { return ToC(ToCpp(output)->particleOfVertex); }
qphUInt32Span qphSoftbodyBuildOutput_GetShapeIndices(const qphSoftbodyBuildOutput* output) { return ToC(ToCpp(output)->shapeIndices); }
qphUInt32Span qphSoftbodyBuildOutput_GetSurfaceParticles(const qphSoftbodyBuildOutput* output) { return ToC(ToCpp(output)->surfaceParticles); }

// Rope
qphRopeOptions qphDefaultRopeOptions(void) { return ToC(Quanta::RopeOptions()); }

qphRopeResult qphRopeBuilder_Build(const qphVec3* points, int32_t pointCount, const qphRopeOptions* options, qphSoftbodyDescription* outDesc, qphSoftbodyBuildOutput* output)
{
	return (qphRopeResult)Quanta::RopeBuilder::Build(SpanOf<Quanta::Math::Vector3>(points, pointCount), ToCpp(*options), *ToCpp(outDesc), ToCpp(output));
}

qphRopeResult qphRopeBuilder_BuildStraight(qphVec3 start, qphVec3 end, int32_t segmentCount, const qphRopeOptions* options, qphSoftbodyDescription* outDesc, qphSoftbodyBuildOutput* output)
{
	return (qphRopeResult)Quanta::RopeBuilder::BuildStraight(ToCpp(start), ToCpp(end), segmentCount, ToCpp(*options), *ToCpp(outDesc), ToCpp(output));
}

// Cloth
qphClothOptions qphDefaultClothOptions(void) { return ToC(Quanta::ClothOptions()); }

qphClothResult qphClothBuilder_Build(const qphVec3* vertices, int32_t vertexCount, const uint32_t* indices, int32_t indexCount,
	const qphClothOptions* options, qphSoftbodyDescription* outDesc, qphSoftbodyBuildOutput* output)
{
	return (qphClothResult)Quanta::ClothBuilder::Build(SpanOf<Quanta::Math::Vector3>(vertices, vertexCount), SpanOf<uint32_t>(indices, indexCount),
		ToCpp(*options), *ToCpp(outDesc), ToCpp(output));
}

qphClothResult qphClothBuilder_BuildGrid(float width, float length, int32_t columns, int32_t rows,
	const qphClothOptions* options, qphSoftbodyDescription* outDesc, qphSoftbodyBuildOutput* output)
{
	return (qphClothResult)Quanta::ClothBuilder::BuildGrid(width, length, columns, rows, ToCpp(*options), *ToCpp(outDesc), ToCpp(output));
}

// Volumetric
qphVolumetricBuildOptions qphDefaultVolumetricBuildOptions(void) { return ToC(Quanta::VolumetricBuildOptions()); }

qphVolumetricBuildResult qphVolumetricSoftbodyBuilder_Build(const qphVec3* vertices, int32_t vertexCount, const uint32_t* tetrahedra, int32_t tetrahedronIndexCount,
	const qphTetrahedronRange* subMeshes, int32_t subMeshCount, const qphVolumetricBuildOptions* options, qphSoftbodyDescription* outDesc, qphSoftbodyBuildOutput* output)
{
	return (qphVolumetricBuildResult)Quanta::VolumetricSoftbodyBuilder::Build(SpanOf<Quanta::Math::Vector3>(vertices, vertexCount), SpanOf<uint32_t>(tetrahedra, tetrahedronIndexCount),
		SpanOf<Quanta::TetrahedronRange>(subMeshes, subMeshCount), ToCpp(*options), *ToCpp(outDesc), ToCpp(output));
}

qphVolumetricBuildResult qphVolumetricSoftbodyBuilder_BuildBox(qphVec3 size, int32_t resolutionX, int32_t resolutionY, int32_t resolutionZ,
	const qphVolumetricBuildOptions* options, qphSoftbodyDescription* outDesc, qphSoftbodyBuildOutput* output)
{
	return (qphVolumetricBuildResult)Quanta::VolumetricSoftbodyBuilder::BuildBox(ToCpp(size), resolutionX, resolutionY, resolutionZ, ToCpp(*options), *ToCpp(outDesc), ToCpp(output));
}
