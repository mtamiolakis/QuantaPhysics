#include "qphConvert.h"

namespace
{
	Quanta::PhysicsWorld* World(const qphWorld* world) { return const_cast<Quanta::PhysicsWorld*>(ToCpp(world)); }

	// Calls f with the C++ ref of the shape's type.
	template <typename F>
	auto WithShape(const qphWorld* world, qphShapeHandle shape, F f)
	{
		Quanta::PhysicsWorld* w = World(world);
		const Quanta::ShapeHandle h = ToCpp(shape);
		switch (h.GetShapeType())
		{
		case Quanta::ShapeType::Sphere: return f(w->GetSphereShapeRef(h));
		case Quanta::ShapeType::Capsule: return f(w->GetCapsuleShapeRef(h));
		case Quanta::ShapeType::ConvexHull: return f(w->GetConvexHullShapeRef(h));
		case Quanta::ShapeType::TriangleMesh: return f(w->GetTriangleMeshShapeRef(h));
		case Quanta::ShapeType::HeightField: return f(w->GetHeightFieldShapeRef(h));
		case Quanta::ShapeType::SoftbodyParticles: return f(w->GetSoftbodyParticlesShapeRef(h));
		case Quanta::ShapeType::SoftbodySegments: return f(w->GetSoftbodySegmentsShapeRef(h));
		case Quanta::ShapeType::SoftbodyTriangles: return f(w->GetSoftbodyTrianglesShapeRef(h));
		default: return f(w->GetBoxShapeRef(h));
		}
	}

	// Calls f with the C++ ref of a soft shape's type. Other shapes get a particles ref, which asserts.
	template <typename F>
	auto WithSoftShape(const qphWorld* world, qphShapeHandle shape, F f)
	{
		Quanta::PhysicsWorld* w = World(world);
		const Quanta::ShapeHandle h = ToCpp(shape);
		switch (h.GetShapeType())
		{
		case Quanta::ShapeType::SoftbodySegments: return f(w->GetSoftbodySegmentsShapeRef(h));
		case Quanta::ShapeType::SoftbodyTriangles: return f(w->GetSoftbodyTrianglesShapeRef(h));
		default: return f(w->GetSoftbodyParticlesShapeRef(h));
		}
	}
	Quanta::BoxShapeRef BoxRef(const qphWorld* world, qphShapeHandle shape) { return World(world)->GetBoxShapeRef(ToCpp(shape)); }
	Quanta::SphereShapeRef SphereRef(const qphWorld* world, qphShapeHandle shape) { return World(world)->GetSphereShapeRef(ToCpp(shape)); }
	Quanta::CapsuleShapeRef CapsuleRef(const qphWorld* world, qphShapeHandle shape) { return World(world)->GetCapsuleShapeRef(ToCpp(shape)); }
	Quanta::ConvexHullShapeRef ConvexHullRef(const qphWorld* world, qphShapeHandle shape) { return World(world)->GetConvexHullShapeRef(ToCpp(shape)); }
	Quanta::TriangleMeshShapeRef TriangleMeshRef(const qphWorld* world, qphShapeHandle shape) { return World(world)->GetTriangleMeshShapeRef(ToCpp(shape)); }
	Quanta::HeightFieldShapeRef HeightFieldRef(const qphWorld* world, qphShapeHandle shape) { return World(world)->GetHeightFieldShapeRef(ToCpp(shape)); }
	Quanta::SoftbodyParticlesShapeRef SoftbodyParticlesRef(const qphWorld* world, qphShapeHandle shape) { return World(world)->GetSoftbodyParticlesShapeRef(ToCpp(shape)); }
	Quanta::SoftbodySegmentsShapeRef SoftbodySegmentsRef(const qphWorld* world, qphShapeHandle shape) { return World(world)->GetSoftbodySegmentsShapeRef(ToCpp(shape)); }
	Quanta::SoftbodyTrianglesShapeRef SoftbodyTrianglesRef(const qphWorld* world, qphShapeHandle shape) { return World(world)->GetSoftbodyTrianglesShapeRef(ToCpp(shape)); }
}

qphShapeType qphShape_GetType(qphShapeHandle shape) { return (qphShapeType)ToCpp(shape).GetShapeType(); }
int32_t qphShape_GetColliderCount(const qphWorld* world, qphShapeHandle shape) { return WithShape(world, shape, [](const auto& r) { return r.GetColliderCount(); }); }

// Soft shapes
qphSoftbodyHandle qphSoftbodyShape_GetSoftbody(const qphWorld* world, qphShapeHandle shape) { return ToC(WithSoftShape(world, shape, [](const auto& r) { return r.GetSoftbody(); })); }
float qphSoftbodyShape_GetRadius(const qphWorld* world, qphShapeHandle shape) { return WithSoftShape(world, shape, [](const auto& r) { return r.GetRadius(); }); }
void qphSoftbodyShape_SetRadius(qphWorld* world, qphShapeHandle shape, float radius) { WithSoftShape(world, shape, [&](const auto& r) { r.SetRadius(radius); }); }
bool qphSoftbodyShape_HasSelfCollision(const qphWorld* world, qphShapeHandle shape) { return WithSoftShape(world, shape, [](const auto& r) { return r.HasSelfCollision(); }); }
int32_t qphSoftbodyShape_GetParticleCount(const qphWorld* world, qphShapeHandle shape) { return WithSoftShape(world, shape, [](const auto& r) { return r.GetParticleCount(); }); }
int32_t qphSoftbodyShape_ToSoftbodyParticleIndex(const qphWorld* world, qphShapeHandle shape, int32_t shapeParticleIndex) { return WithSoftShape(world, shape, [&](const auto& r) { return r.ToSoftbodyParticleIndex(shapeParticleIndex); }); }
int32_t qphSoftbodyShape_FromSoftbodyParticleIndex(const qphWorld* world, qphShapeHandle shape, int32_t softbodyParticleIndex) { return WithSoftShape(world, shape, [&](const auto& r) { return r.FromSoftbodyParticleIndex(softbodyParticleIndex); }); }
qphVec3 qphSoftbodyShape_GetParticlePosition(const qphWorld* world, qphShapeHandle shape, int32_t shapeParticleIndex) { return ToC(WithSoftShape(world, shape, [&](const auto& r) { return r.GetParticlePosition(shapeParticleIndex); })); }
qphVec3Span qphSoftbodyShape_GetParticlePositions(const qphWorld* world, qphShapeHandle shape) { return ToC(WithSoftShape(world, shape, [](const auto& r) { return r.GetParticlePositions(); })); }

// Box shape
qphVec3 qphBoxShape_GetExtents(const qphWorld* world, qphShapeHandle shape) { return ToC(BoxRef(world, shape).GetExtents()); }
void qphBoxShape_SetExtents(qphWorld* world, qphShapeHandle shape, qphVec3 extents) { BoxRef(world, shape).SetExtents(ToCpp(extents)); }

// Sphere shape
float qphSphereShape_GetRadius(const qphWorld* world, qphShapeHandle shape) { return SphereRef(world, shape).GetRadius(); }
void qphSphereShape_SetRadius(qphWorld* world, qphShapeHandle shape, float radius) { SphereRef(world, shape).SetRadius(radius); }

// Capsule shape
float qphCapsuleShape_GetRadius(const qphWorld* world, qphShapeHandle shape) { return CapsuleRef(world, shape).GetRadius(); }
void qphCapsuleShape_SetRadius(qphWorld* world, qphShapeHandle shape, float radius) { CapsuleRef(world, shape).SetRadius(radius); }
float qphCapsuleShape_GetHeight(const qphWorld* world, qphShapeHandle shape) { return CapsuleRef(world, shape).GetHeight(); }
void qphCapsuleShape_SetHeight(qphWorld* world, qphShapeHandle shape, float height) { CapsuleRef(world, shape).SetHeight(height); }

// Convex hull shape
int32_t qphConvexHullShape_GetVertexCount(const qphWorld* world, qphShapeHandle shape) { return ConvexHullRef(world, shape).GetVertexCount(); }
int32_t qphConvexHullShape_GetFaceCount(const qphWorld* world, qphShapeHandle shape) { return ConvexHullRef(world, shape).GetFaceCount(); }
int32_t qphConvexHullShape_GetEdgeCount(const qphWorld* world, qphShapeHandle shape) { return ConvexHullRef(world, shape).GetEdgeCount(); }
qphVec3 qphConvexHullShape_GetVertex(const qphWorld* world, qphShapeHandle shape, int32_t index) { return ToC(ConvexHullRef(world, shape).GetVertex(index)); }
int32_t qphConvexHullShape_GetFaceVertexCount(const qphWorld* world, qphShapeHandle shape, int32_t face) { return ConvexHullRef(world, shape).GetFaceVertexCount(face); }
int32_t qphConvexHullShape_GetFaceVertices(const qphWorld* world, qphShapeHandle shape, int32_t face, int32_t* outIndices, int32_t capacity) { return ConvexHullRef(world, shape).GetFaceVertices(face, outIndices, capacity); }
qphVec3 qphConvexHullShape_GetFaceNormal(const qphWorld* world, qphShapeHandle shape, int32_t face) { return ToC(ConvexHullRef(world, shape).GetFaceNormal(face)); }

// Triangle mesh shape
bool qphTriangleMeshShape_IsEdgeActive(const qphWorld* world, qphShapeHandle shape, int32_t triangle, int32_t edge) { return TriangleMeshRef(world, shape).IsEdgeActive(triangle, edge); }
float qphTriangleMeshShape_GetActiveEdgeAngle(const qphWorld* world, qphShapeHandle shape) { return TriangleMeshRef(world, shape).GetActiveEdgeAngle(); }
int32_t qphTriangleMeshShape_GetVertexCount(const qphWorld* world, qphShapeHandle shape) { return TriangleMeshRef(world, shape).GetVertexCount(); }
int32_t qphTriangleMeshShape_GetTriangleCount(const qphWorld* world, qphShapeHandle shape) { return TriangleMeshRef(world, shape).GetTriangleCount(); }
qphVec3 qphTriangleMeshShape_GetVertex(const qphWorld* world, qphShapeHandle shape, int32_t index) { return ToC(TriangleMeshRef(world, shape).GetVertex(index)); }
bool qphTriangleMeshShape_GetTriangle(const qphWorld* world, qphShapeHandle shape, int32_t triangle, qphVec3* outA, qphVec3* outB, qphVec3* outC) { return TriangleMeshRef(world, shape).GetTriangle(triangle, *ToCpp(outA), *ToCpp(outB), *ToCpp(outC)); }
bool qphTriangleMeshShape_GetTriangleVertices(const qphWorld* world, qphShapeHandle shape, int32_t triangle, int32_t* outVertex0, int32_t* outVertex1, int32_t* outVertex2) { return TriangleMeshRef(world, shape).GetTriangleVertices(triangle, *outVertex0, *outVertex1, *outVertex2); }
qphVec3 qphTriangleMeshShape_GetTriangleNormal(const qphWorld* world, qphShapeHandle shape, int32_t triangle) { return ToC(TriangleMeshRef(world, shape).GetTriangleNormal(triangle)); }
qphBounds qphTriangleMeshShape_GetLocalBounds(const qphWorld* world, qphShapeHandle shape) { return ToC(TriangleMeshRef(world, shape).GetLocalBounds()); }

// Height field shape
bool qphHeightFieldShape_IsEdgeActive(const qphWorld* world, qphShapeHandle shape, int32_t triangle, int32_t edge) { return HeightFieldRef(world, shape).IsEdgeActive(triangle, edge); }
float qphHeightFieldShape_GetActiveEdgeAngle(const qphWorld* world, qphShapeHandle shape) { return HeightFieldRef(world, shape).GetActiveEdgeAngle(); }
int32_t qphHeightFieldShape_GetCountX(const qphWorld* world, qphShapeHandle shape) { return HeightFieldRef(world, shape).GetCountX(); }
int32_t qphHeightFieldShape_GetCountZ(const qphWorld* world, qphShapeHandle shape) { return HeightFieldRef(world, shape).GetCountZ(); }
qphVec3 qphHeightFieldShape_GetScale(const qphWorld* world, qphShapeHandle shape) { return ToC(HeightFieldRef(world, shape).GetScale()); }
qphVec3 qphHeightFieldShape_GetSample(const qphWorld* world, qphShapeHandle shape, int32_t x, int32_t z) { return ToC(HeightFieldRef(world, shape).GetSample(x, z)); }
bool qphHeightFieldShape_IsHole(const qphWorld* world, qphShapeHandle shape, int32_t cellX, int32_t cellZ) { return HeightFieldRef(world, shape).IsHole(cellX, cellZ); }
int32_t qphHeightFieldShape_GetTriangleCount(const qphWorld* world, qphShapeHandle shape) { return HeightFieldRef(world, shape).GetTriangleCount(); }
bool qphHeightFieldShape_HasTriangle(const qphWorld* world, qphShapeHandle shape, int32_t triangle) { return HeightFieldRef(world, shape).HasTriangle(triangle); }
bool qphHeightFieldShape_GetTriangle(const qphWorld* world, qphShapeHandle shape, int32_t triangle, qphVec3* outA, qphVec3* outB, qphVec3* outC) { return HeightFieldRef(world, shape).GetTriangle(triangle, *ToCpp(outA), *ToCpp(outB), *ToCpp(outC)); }
qphVec3 qphHeightFieldShape_GetTriangleNormal(const qphWorld* world, qphShapeHandle shape, int32_t triangle) { return ToC(HeightFieldRef(world, shape).GetTriangleNormal(triangle)); }
qphBounds qphHeightFieldShape_GetLocalBounds(const qphWorld* world, qphShapeHandle shape) { return ToC(HeightFieldRef(world, shape).GetLocalBounds()); }

// Softbody particles shape
bool qphSoftbodyParticlesShape_AddParticle(qphWorld* world, qphShapeHandle shape, int32_t softbodyParticleIndex) { return SoftbodyParticlesRef(world, shape).AddParticle(softbodyParticleIndex); }
int32_t qphSoftbodyParticlesShape_AddParticles(qphWorld* world, qphShapeHandle shape, const uint32_t* softbodyParticleIndices, int32_t count) { return SoftbodyParticlesRef(world, shape).AddParticles(SpanOf<uint32_t>(softbodyParticleIndices, count)); }
bool qphSoftbodyParticlesShape_RemoveParticle(qphWorld* world, qphShapeHandle shape, int32_t shapeParticleIndex) { return SoftbodyParticlesRef(world, shape).RemoveParticle(shapeParticleIndex); }
int32_t qphSoftbodyParticlesShape_RemoveParticles(qphWorld* world, qphShapeHandle shape, const uint32_t* shapeParticleIndices, int32_t count) { return SoftbodyParticlesRef(world, shape).RemoveParticles(SpanOf<uint32_t>(shapeParticleIndices, count)); }

// Softbody segments shape
int32_t qphSoftbodySegmentsShape_GetSegmentCount(const qphWorld* world, qphShapeHandle shape) { return SoftbodySegmentsRef(world, shape).GetSegmentCount(); }
bool qphSoftbodySegmentsShape_GetSegmentParticles(const qphWorld* world, qphShapeHandle shape, int32_t segment, int32_t* outShapeParticle0, int32_t* outShapeParticle1) { return SoftbodySegmentsRef(world, shape).GetSegmentParticles(segment, *outShapeParticle0, *outShapeParticle1); }
bool qphSoftbodySegmentsShape_AddSegment(qphWorld* world, qphShapeHandle shape, int32_t softbodyParticle0, int32_t softbodyParticle1) { return SoftbodySegmentsRef(world, shape).AddSegment(softbodyParticle0, softbodyParticle1); }
int32_t qphSoftbodySegmentsShape_AddSegments(qphWorld* world, qphShapeHandle shape, const uint32_t* softbodyParticlePairs, int32_t count) { return SoftbodySegmentsRef(world, shape).AddSegments(SpanOf<uint32_t>(softbodyParticlePairs, count)); }
bool qphSoftbodySegmentsShape_RemoveSegment(qphWorld* world, qphShapeHandle shape, int32_t segment) { return SoftbodySegmentsRef(world, shape).RemoveSegment(segment); }
int32_t qphSoftbodySegmentsShape_RemoveSegments(qphWorld* world, qphShapeHandle shape, const uint32_t* segments, int32_t count) { return SoftbodySegmentsRef(world, shape).RemoveSegments(SpanOf<uint32_t>(segments, count)); }

// Softbody triangles shape
bool qphSoftbodyTrianglesShape_IsDoubleSided(const qphWorld* world, qphShapeHandle shape) { return SoftbodyTrianglesRef(world, shape).IsDoubleSided(); }
void qphSoftbodyTrianglesShape_SetDoubleSided(qphWorld* world, qphShapeHandle shape, bool doubleSided) { SoftbodyTrianglesRef(world, shape).SetDoubleSided(doubleSided); }
int32_t qphSoftbodyTrianglesShape_GetTriangleCount(const qphWorld* world, qphShapeHandle shape) { return SoftbodyTrianglesRef(world, shape).GetTriangleCount(); }
bool qphSoftbodyTrianglesShape_GetTriangleParticles(const qphWorld* world, qphShapeHandle shape, int32_t triangle, int32_t* outShapeParticle0, int32_t* outShapeParticle1, int32_t* outShapeParticle2) { return SoftbodyTrianglesRef(world, shape).GetTriangleParticles(triangle, *outShapeParticle0, *outShapeParticle1, *outShapeParticle2); }
bool qphSoftbodyTrianglesShape_AddTriangle(qphWorld* world, qphShapeHandle shape, int32_t softbodyParticle0, int32_t softbodyParticle1, int32_t softbodyParticle2) { return SoftbodyTrianglesRef(world, shape).AddTriangle(softbodyParticle0, softbodyParticle1, softbodyParticle2); }
int32_t qphSoftbodyTrianglesShape_AddTriangles(qphWorld* world, qphShapeHandle shape, const uint32_t* softbodyParticleTriples, int32_t count) { return SoftbodyTrianglesRef(world, shape).AddTriangles(SpanOf<uint32_t>(softbodyParticleTriples, count)); }
bool qphSoftbodyTrianglesShape_RemoveTriangle(qphWorld* world, qphShapeHandle shape, int32_t triangle) { return SoftbodyTrianglesRef(world, shape).RemoveTriangle(triangle); }
int32_t qphSoftbodyTrianglesShape_RemoveTriangles(qphWorld* world, qphShapeHandle shape, const uint32_t* triangles, int32_t count) { return SoftbodyTrianglesRef(world, shape).RemoveTriangles(SpanOf<uint32_t>(triangles, count)); }
