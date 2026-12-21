#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphSpans.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>
#include <QuantaC/qphShapes.h>

QPH_EXTERN_C_BEGIN

// Reads and edits shapes after they're added. A shape used by more than one collider is read-only: setters on it do nothing.
// Each type's functions take shapes of that type only. Debug builds assert on others; release builds return default values and skip setters.

/** @brief Gets the shape's type, from its handle. */
QPH_API qphShapeType qphShape_GetType(qphShapeHandle shape);
/** @brief Gets how many colliders use the shape. Above 1, the shape is read-only. */
QPH_API int32_t qphShape_GetColliderCount(const qphWorld* world, qphShapeHandle shape);

// ---- Soft shapes (particles, segments and triangles) ----

/** @brief Gets the softbody whose particles the shape uses. */
QPH_API qphSoftbodyHandle qphSoftbodyShape_GetSoftbody(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets the contact radius: the particles' spheres, the segments' tube or the triangles' skin. */
QPH_API float qphSoftbodyShape_GetRadius(const qphWorld* world, qphShapeHandle shape);
/** @brief Sets the contact radius. */
QPH_API void qphSoftbodyShape_SetRadius(qphWorld* world, qphShapeHandle shape, float radius);
/** @brief Returns whether the shape's elements collide with each other. */
QPH_API bool qphSoftbodyShape_HasSelfCollision(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets the number of particles the shape uses. */
QPH_API int32_t qphSoftbodyShape_GetParticleCount(const qphWorld* world, qphShapeHandle shape);
/** @brief Converts a shape particle index to the softbody's particle index. -1 if the shape isn't valid. */
QPH_API int32_t qphSoftbodyShape_ToSoftbodyParticleIndex(const qphWorld* world, qphShapeHandle shape, int32_t shapeParticleIndex);
/** @brief Converts a softbody particle index to the shape's. -1 if the shape doesn't use the particle. */
QPH_API int32_t qphSoftbodyShape_FromSoftbodyParticleIndex(const qphWorld* world, qphShapeHandle shape, int32_t softbodyParticleIndex);
/** @brief Gets a shape particle's position, in world space. */
QPH_API qphVec3 qphSoftbodyShape_GetParticlePosition(const qphWorld* world, qphShapeHandle shape, int32_t shapeParticleIndex);
/** @brief Gets the shape particles' positions, in world space. Valid until the next step. */
QPH_API qphVec3Span qphSoftbodyShape_GetParticlePositions(const qphWorld* world, qphShapeHandle shape);

// ---- Box shape ----

/** @brief Gets the full size along the local axes. */
QPH_API qphVec3 qphBoxShape_GetExtents(const qphWorld* world, qphShapeHandle shape);
/** @brief Sets the full size along the local axes. The shape must be used by at most one collider. */
QPH_API void qphBoxShape_SetExtents(qphWorld* world, qphShapeHandle shape, qphVec3 extents);

// ---- Sphere shape ----

/** @brief Gets the radius. */
QPH_API float qphSphereShape_GetRadius(const qphWorld* world, qphShapeHandle shape);
/** @brief Sets the radius. The shape must be used by at most one collider. */
QPH_API void qphSphereShape_SetRadius(qphWorld* world, qphShapeHandle shape, float radius);

// ---- Capsule shape ----

/** @brief Gets the radius. */
QPH_API float qphCapsuleShape_GetRadius(const qphWorld* world, qphShapeHandle shape);
/** @brief Sets the radius. The shape must be used by at most one collider. */
QPH_API void qphCapsuleShape_SetRadius(qphWorld* world, qphShapeHandle shape, float radius);
/** @brief Gets the length of the cylinder between the end caps' centers. */
QPH_API float qphCapsuleShape_GetHeight(const qphWorld* world, qphShapeHandle shape);
/** @brief Sets the length of the cylinder between the end caps' centers. The shape must be used by at most one collider. */
QPH_API void qphCapsuleShape_SetHeight(qphWorld* world, qphShapeHandle shape, float height);

// ---- Convex hull shape ----

/** @brief Gets the number of vertices. */
QPH_API int32_t qphConvexHullShape_GetVertexCount(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets the number of faces. */
QPH_API int32_t qphConvexHullShape_GetFaceCount(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets the number of edges. */
QPH_API int32_t qphConvexHullShape_GetEdgeCount(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets a vertex, in local space. */
QPH_API qphVec3 qphConvexHullShape_GetVertex(const qphWorld* world, qphShapeHandle shape, int32_t index);
/** @brief Gets the number of vertices of a face. */
QPH_API int32_t qphConvexHullShape_GetFaceVertexCount(const qphWorld* world, qphShapeHandle shape, int32_t face);
/** @brief Writes a face's vertex indices, counter-clockwise seen from outside. Returns the face's vertex count, which may be more than capacity. */
QPH_API int32_t qphConvexHullShape_GetFaceVertices(const qphWorld* world, qphShapeHandle shape, int32_t face, int32_t* outIndices, int32_t capacity);
/** @brief Gets a face's unit normal, pointing out, in local space. */
QPH_API qphVec3 qphConvexHullShape_GetFaceNormal(const qphWorld* world, qphShapeHandle shape, int32_t face);

// ---- Triangle mesh shape ----

/** @brief Returns whether a triangle's edge (0 to 2) is active: it pushes along its own normal. */
QPH_API bool qphTriangleMeshShape_IsEdgeActive(const qphWorld* world, qphShapeHandle shape, int32_t triangle, int32_t edge);
/** @brief Gets the angle above which convex edges are active, in radians. */
QPH_API float qphTriangleMeshShape_GetActiveEdgeAngle(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets the number of vertices. */
QPH_API int32_t qphTriangleMeshShape_GetVertexCount(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets the number of triangles. */
QPH_API int32_t qphTriangleMeshShape_GetTriangleCount(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets a vertex, in local space. */
QPH_API qphVec3 qphTriangleMeshShape_GetVertex(const qphWorld* world, qphShapeHandle shape, int32_t index);
/** @brief Gets a triangle's corners, in local space. Returns false if it doesn't exist. */
QPH_API bool qphTriangleMeshShape_GetTriangle(const qphWorld* world, qphShapeHandle shape, int32_t triangle, qphVec3* outA, qphVec3* outB, qphVec3* outC);
/** @brief Gets a triangle's vertex indices. Returns false if it doesn't exist. */
QPH_API bool qphTriangleMeshShape_GetTriangleVertices(const qphWorld* world, qphShapeHandle shape, int32_t triangle, int32_t* outVertex0, int32_t* outVertex1, int32_t* outVertex2);
/** @brief Gets a triangle's unit normal, pointing out of the front face, in local space. */
QPH_API qphVec3 qphTriangleMeshShape_GetTriangleNormal(const qphWorld* world, qphShapeHandle shape, int32_t triangle);
/** @brief Gets the bounding box, in local space. */
QPH_API qphBounds qphTriangleMeshShape_GetLocalBounds(const qphWorld* world, qphShapeHandle shape);

// ---- Height field shape ----

/** @brief Returns whether a triangle's edge (0 to 2) is active: it pushes along its own normal. */
QPH_API bool qphHeightFieldShape_IsEdgeActive(const qphWorld* world, qphShapeHandle shape, int32_t triangle, int32_t edge);
/** @brief Gets the angle above which convex edges are active, in radians. */
QPH_API float qphHeightFieldShape_GetActiveEdgeAngle(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets the number of samples along x. */
QPH_API int32_t qphHeightFieldShape_GetCountX(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets the number of samples along z. */
QPH_API int32_t qphHeightFieldShape_GetCountZ(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets the scale applied to the samples. */
QPH_API qphVec3 qphHeightFieldShape_GetScale(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets sample (x, z), in local space. */
QPH_API qphVec3 qphHeightFieldShape_GetSample(const qphWorld* world, qphShapeHandle shape, int32_t x, int32_t z);
/** @brief Returns whether the cell is a hole. */
QPH_API bool qphHeightFieldShape_IsHole(const qphWorld* world, qphShapeHandle shape, int32_t cellX, int32_t cellZ);
/** @brief Gets the number of triangles, counting the ones in holes. */
QPH_API int32_t qphHeightFieldShape_GetTriangleCount(const qphWorld* world, qphShapeHandle shape);
/** @brief Returns whether the triangle exists and isn't in a hole. */
QPH_API bool qphHeightFieldShape_HasTriangle(const qphWorld* world, qphShapeHandle shape, int32_t triangle);
/** @brief Gets a triangle's corners, in local space. Returns false if it's in a hole. */
QPH_API bool qphHeightFieldShape_GetTriangle(const qphWorld* world, qphShapeHandle shape, int32_t triangle, qphVec3* outA, qphVec3* outB, qphVec3* outC);
/** @brief Gets a triangle's unit normal, pointing up, in local space. Zero for a hole. */
QPH_API qphVec3 qphHeightFieldShape_GetTriangleNormal(const qphWorld* world, qphShapeHandle shape, int32_t triangle);
/** @brief Gets the bounding box, in local space. */
QPH_API qphBounds qphHeightFieldShape_GetLocalBounds(const qphWorld* world, qphShapeHandle shape);

// ---- Softbody particles shape ----

/** @brief Adds a softbody particle to the shape. Returns false if it wasn't added. */
QPH_API bool qphSoftbodyParticlesShape_AddParticle(qphWorld* world, qphShapeHandle shape, int32_t softbodyParticleIndex);
/** @brief Adds softbody particles to the shape. Returns how many were added. */
QPH_API int32_t qphSoftbodyParticlesShape_AddParticles(qphWorld* world, qphShapeHandle shape, const uint32_t* softbodyParticleIndices, int32_t count);
/** @brief Removes a particle from the shape. Returns false if it wasn't removed. */
QPH_API bool qphSoftbodyParticlesShape_RemoveParticle(qphWorld* world, qphShapeHandle shape, int32_t shapeParticleIndex);
/** @brief Removes particles from the shape. Returns how many were removed. */
QPH_API int32_t qphSoftbodyParticlesShape_RemoveParticles(qphWorld* world, qphShapeHandle shape, const uint32_t* shapeParticleIndices, int32_t count);

// ---- Softbody segments shape ----

/** @brief Gets the number of segments. */
QPH_API int32_t qphSoftbodySegmentsShape_GetSegmentCount(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets a segment's shape particle indices. Returns false if it doesn't exist. */
QPH_API bool qphSoftbodySegmentsShape_GetSegmentParticles(const qphWorld* world, qphShapeHandle shape, int32_t segment, int32_t* outShapeParticle0, int32_t* outShapeParticle1);
/** @brief Adds a segment between two softbody particles. Returns false if it wasn't added. */
QPH_API bool qphSoftbodySegmentsShape_AddSegment(qphWorld* world, qphShapeHandle shape, int32_t softbodyParticle0, int32_t softbodyParticle1);
/** @brief Adds segments, two softbody particle indices each. count is the number of indices. Returns how many segments were added. */
QPH_API int32_t qphSoftbodySegmentsShape_AddSegments(qphWorld* world, qphShapeHandle shape, const uint32_t* softbodyParticlePairs, int32_t count);
/** @brief Removes a segment. Returns false if it wasn't removed. */
QPH_API bool qphSoftbodySegmentsShape_RemoveSegment(qphWorld* world, qphShapeHandle shape, int32_t segment);
/** @brief Removes segments. Returns how many were removed. */
QPH_API int32_t qphSoftbodySegmentsShape_RemoveSegments(qphWorld* world, qphShapeHandle shape, const uint32_t* segments, int32_t count);

// ---- Softbody triangles shape ----

/** @brief Returns whether the triangles collide on both sides. */
QPH_API bool qphSoftbodyTrianglesShape_IsDoubleSided(const qphWorld* world, qphShapeHandle shape);
/** @brief Makes the triangles collide on both sides, or the front only. */
QPH_API void qphSoftbodyTrianglesShape_SetDoubleSided(qphWorld* world, qphShapeHandle shape, bool doubleSided);
/** @brief Gets the number of triangles. */
QPH_API int32_t qphSoftbodyTrianglesShape_GetTriangleCount(const qphWorld* world, qphShapeHandle shape);
/** @brief Gets a triangle's shape particle indices. Returns false if it doesn't exist. */
QPH_API bool qphSoftbodyTrianglesShape_GetTriangleParticles(const qphWorld* world, qphShapeHandle shape, int32_t triangle, int32_t* outShapeParticle0, int32_t* outShapeParticle1, int32_t* outShapeParticle2);
/** @brief Adds a triangle between three softbody particles. Returns false if it wasn't added. */
QPH_API bool qphSoftbodyTrianglesShape_AddTriangle(qphWorld* world, qphShapeHandle shape, int32_t softbodyParticle0, int32_t softbodyParticle1, int32_t softbodyParticle2);
/** @brief Adds triangles, three softbody particle indices each. count is the number of indices. Returns how many triangles were added. */
QPH_API int32_t qphSoftbodyTrianglesShape_AddTriangles(qphWorld* world, qphShapeHandle shape, const uint32_t* softbodyParticleTriples, int32_t count);
/** @brief Removes a triangle. Returns false if it wasn't removed. */
QPH_API bool qphSoftbodyTrianglesShape_RemoveTriangle(qphWorld* world, qphShapeHandle shape, int32_t triangle);
/** @brief Removes triangles. Returns how many were removed. */
QPH_API int32_t qphSoftbodyTrianglesShape_RemoveTriangles(qphWorld* world, qphShapeHandle shape, const uint32_t* triangles, int32_t count);

QPH_EXTERN_C_END
