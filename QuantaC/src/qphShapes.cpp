#include "qphConvert.h"

// The builder and the last hull it built, which the C description points into.
struct qphConvexHullBuilder
{
	Quanta::ConvexHullBuilder builder;
	Quanta::ConvexHullDescription desc;
};

qphShapeHandle qphWorld_AddBoxShape(qphWorld* world, const qphBoxDescription* desc) { return ToC(ToCpp(world)->AddBoxShape(ToCpp(*desc))); }
qphShapeHandle qphWorld_AddSphereShape(qphWorld* world, const qphSphereDescription* desc) { return ToC(ToCpp(world)->AddSphereShape(ToCpp(*desc))); }
qphShapeHandle qphWorld_AddCapsuleShape(qphWorld* world, const qphCapsuleDescription* desc) { return ToC(ToCpp(world)->AddCapsuleShape(ToCpp(*desc))); }

qphShapeHandle qphWorld_AddSoftbodyParticlesShape(qphWorld* world, const qphSoftbodyParticlesShapeDescription* desc) { return ToC(ToCpp(world)->AddSoftbodyParticlesShape(ToCpp(*desc))); }
qphShapeHandle qphWorld_AddSoftbodySegmentsShape(qphWorld* world, const qphSoftbodySegmentsShapeDescription* desc) { return ToC(ToCpp(world)->AddSoftbodySegmentsShape(ToCpp(*desc))); }
qphShapeHandle qphWorld_AddSoftbodyTrianglesShape(qphWorld* world, const qphSoftbodyTrianglesShapeDescription* desc) { return ToC(ToCpp(world)->AddSoftbodyTrianglesShape(ToCpp(*desc))); }

bool qphWorld_ShapeExists(const qphWorld* world, qphShapeHandle shape) { return ToCpp(world)->ShapeExists(ToCpp(shape)); }
void qphWorld_RemoveShape(qphWorld* world, qphShapeHandle shape) { ToCpp(world)->RemoveShape(ToCpp(shape)); }

qphTriangleMeshDescription qphDefaultTriangleMeshDescription(void)
{
	const Quanta::TriangleMeshDescription defaults;
	qphTriangleMeshDescription desc = {};
	desc.activeEdgeAngle = defaults.activeEdgeAngle;
	desc.weldVertices = true;
	desc.weldDistance = 1e-5f;
	return desc;
}

qphHeightFieldDescription qphDefaultHeightFieldDescription(void)
{
	const Quanta::HeightFieldDescription defaults;
	qphHeightFieldDescription desc = {};
	desc.scale = ToC(defaults.scale);
	desc.activeEdgeAngle = defaults.activeEdgeAngle;
	return desc;
}

qphShapeHandle qphWorld_AddTriangleMeshShape(qphWorld* world, const qphTriangleMeshDescription* desc) { return ToC(ToCpp(world)->AddTriangleMeshShape(ToCpp(*desc))); }
qphShapeHandle qphWorld_AddHeightFieldShape(qphWorld* world, const qphHeightFieldDescription* desc) { return ToC(ToCpp(world)->AddHeightFieldShape(ToCpp(*desc))); }
qphShapeHandle qphWorld_AddConvexHullShape(qphWorld* world, const qphConvexHullDescription* desc) { return ToC(ToCpp(world)->AddConvexHullShape(ToCpp(*desc))); }

bool qphConvexHullSucceeded(qphConvexHullResult result) { return Quanta::Succeeded((Quanta::ConvexHullResult)result); }
qphConvexHullBuilder* qphCreateConvexHullBuilder(void) { return new qphConvexHullBuilder(); }
void qphDestroyConvexHullBuilder(qphConvexHullBuilder* builder) { delete builder; }

qphConvexHullResult qphConvexHullBuilder_Build(qphConvexHullBuilder* builder, const qphVec3* points, int32_t count,
	int32_t maxVertices, float tolerance, qphConvexHullDescription* outDesc, qphVec3* outCenter)
{
	Quanta::Math::Vector3 center = Quanta::Math::Vector3(0.0f, 0.0f, 0.0f);
	const Quanta::ConvexHullResult result = builder->builder.Build(ToCpp(points), count, builder->desc, center, maxVertices, tolerance);
	*outDesc = { ToC(builder->desc.vertices), ToC(builder->desc.faceVertexCounts), ToC(builder->desc.faceIndices) };
	*outCenter = ToC(center);
	return (qphConvexHullResult)result;
}
