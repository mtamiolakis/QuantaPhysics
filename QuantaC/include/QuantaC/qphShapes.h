#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphSpans.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>

QPH_EXTERN_C_BEGIN

/** @brief A box shape, centered on its pose. Same layout as Quanta::BoxDescription. */
typedef struct qphBoxDescription
{
	qphVec3 extents;	///< The full size along the local X, Y and Z axes. Must be positive.
} qphBoxDescription;

/** @brief A sphere shape, centered on its pose. Same layout as Quanta::SphereDescription. */
typedef struct qphSphereDescription
{
	float radius;	///< The radius. Must be positive.
} qphSphereDescription;

/** @brief A capsule shape along its local Y axis, centered on its pose. Same layout as Quanta::CapsuleDescription. */
typedef struct qphCapsuleDescription
{
	float radius;	///< The radius of the cylinder and the end caps. Must be positive.
	float height;	///< The length of the cylinder between the end caps' centers. Can be 0, which makes a sphere.
} qphCapsuleDescription;

/** @brief The kind of a shape. Same values as Quanta::ShapeType. */
typedef enum qphShapeType
{
	qphShapeType_Sphere,
	qphShapeType_Box,
	qphShapeType_Capsule,
	qphShapeType_ConvexHull,
	qphShapeType_TriangleMesh,
	qphShapeType_HeightField,
	qphShapeType_SoftbodyParticles,
	qphShapeType_SoftbodySegments,
	qphShapeType_SoftbodyTriangles,
} qphShapeType;

/** @brief Adds a box shape. Attach it to the world with qphWorld_AddCollider. */
QPH_API qphShapeHandle qphWorld_AddBoxShape(qphWorld* world, const qphBoxDescription* desc);

/** @brief Adds a sphere shape. Attach it to the world with qphWorld_AddCollider. */
QPH_API qphShapeHandle qphWorld_AddSphereShape(qphWorld* world, const qphSphereDescription* desc);

/** @brief Adds a capsule shape. Attach it to the world with qphWorld_AddCollider. */
QPH_API qphShapeHandle qphWorld_AddCapsuleShape(qphWorld* world, const qphCapsuleDescription* desc);

/**
 * @brief Spheres on a softbody's particles. Attach it to the softbody with a collider.
 * The particles array is copied when the shape is added.
 */
typedef struct qphSoftbodyParticlesShapeDescription
{
	qphSoftbodyHandle body;		///< The softbody the particles belong to.
	float particleRadius;		///< The spheres' radius. Must be positive.
	bool selfCollision;			///< Whether the particles collide with each other.
	qphUInt32Span particles;	///< The particles' indices. Empty uses all of them.
} qphSoftbodyParticlesShapeDescription;

/**
 * @brief Capsules between pairs of a softbody's particles, for ropes. Attach it to the softbody with a collider.
 * The segments array is copied when the shape is added.
 */
typedef struct qphSoftbodySegmentsShapeDescription
{
	qphSoftbodyHandle body;		///< The softbody the particles belong to.
	float contactRadius;		///< The capsules' radius. Must be positive.
	bool selfCollision;			///< Whether the segments collide with each other. Neighboring segments never do.
	qphUInt32Span segments;		///< 2 particle indices per segment. Must not be empty.
} qphSoftbodySegmentsShapeDescription;

/**
 * @brief Thick triangles between a softbody's particles, for cloth and surfaces. Attach it to the softbody with a collider.
 * The triangles array is copied when the shape is added.
 */
typedef struct qphSoftbodyTrianglesShapeDescription
{
	qphSoftbodyHandle body;		///< The softbody the particles belong to.
	float contactRadius;		///< The surface's thickness. Must be positive.
	bool selfCollision;			///< Whether the triangles collide with each other.
	bool doubleSided;			///< Whether the triangles collide from both sides, or only from the side they face.
	qphUInt32Span triangles;	///< 3 particle indices per triangle, wound so (b - a) x (c - a) points out. Must not be empty.
} qphSoftbodyTrianglesShapeDescription;

/** @brief Adds a softbody particles shape. Attach it to its softbody with qphWorld_AddCollider. */
QPH_API qphShapeHandle qphWorld_AddSoftbodyParticlesShape(qphWorld* world, const qphSoftbodyParticlesShapeDescription* desc);

/** @brief Adds a softbody segments shape. Attach it to its softbody with qphWorld_AddCollider. */
QPH_API qphShapeHandle qphWorld_AddSoftbodySegmentsShape(qphWorld* world, const qphSoftbodySegmentsShapeDescription* desc);

/** @brief Adds a softbody triangles shape. Attach it to its softbody with qphWorld_AddCollider. */
QPH_API qphShapeHandle qphWorld_AddSoftbodyTrianglesShape(qphWorld* world, const qphSoftbodyTrianglesShapeDescription* desc);

/** @brief Returns whether the shape exists. */
QPH_API bool qphWorld_ShapeExists(const qphWorld* world, qphShapeHandle shape);

/** @brief Removes the shape. A shape still used by a collider isn't removed and reports an error. */
QPH_API void qphWorld_RemoveShape(qphWorld* world, qphShapeHandle shape);

// ---- Static environment ----

/**
 * @brief A triangle mesh shape, for level geometry. It has no volume, so use it on static and kinematic bodies.
 * Triangles collide one-sided. The arrays are copied when the shape is added. Start from qphDefaultTriangleMeshDescription().
 */
typedef struct qphTriangleMeshDescription
{
	qphVec3Span vertices;	///< The vertices, relative to the collider.
	qphUInt32Span indices;	///< Three vertex indices per triangle, counter-clockwise seen from the front.
	float activeEdgeAngle;	///< The angle, in radians, above which an edge between two triangles pushes along its own normal.
	bool weldVertices;		///< Whether to merge vertices closer than weldDistance, so neighbouring triangles share edges.
	float weldDistance;		///< The distance below which vertices are merged.
} qphTriangleMeshDescription;

/** @brief Gets an empty mesh with an 8 degree active edge angle and welding on at 1e-5. */
QPH_API qphTriangleMeshDescription qphDefaultTriangleMeshDescription(void);

/** @brief Adds a triangle mesh shape. */
QPH_API qphShapeHandle qphWorld_AddTriangleMeshShape(qphWorld* world, const qphTriangleMeshDescription* desc);

/**
 * @brief A height field shape: a grid of heights, for terrain. It collides from above only (+y) and has no volume.
 * Sample (x, z) sits at (x * scale.x, height * scale.y, z * scale.z) relative to the collider.
 * The arrays are copied when the shape is added. Start from qphDefaultHeightFieldDescription().
 */
typedef struct qphHeightFieldDescription
{
	int32_t countX;			///< The number of samples along x. At least 2.
	int32_t countZ;			///< The number of samples along z. At least 2.
	qphFloatSpan heights;	///< countX * countZ heights, row by row along x: sample (x, z) is at z * countX + x.
	qphVec3 scale;			///< The spacing of the samples along x and z, and the height multiplier in y. Must be positive.
	qphUInt8Span holes;		///< Optional, one per cell ((countX - 1) * (countZ - 1), row by row): non-zero is a hole. Empty for none.
	float activeEdgeAngle;	///< The angle, in radians, above which an edge between two triangles pushes along its own normal.
} qphHeightFieldDescription;

/** @brief Gets an empty height field with a scale of (1, 1, 1) and an 8 degree active edge angle. */
QPH_API qphHeightFieldDescription qphDefaultHeightFieldDescription(void);

/** @brief Adds a height field shape. */
QPH_API qphShapeHandle qphWorld_AddHeightFieldShape(qphWorld* world, const qphHeightFieldDescription* desc);

/** @brief A convex hull shape. The arrays are copied when the shape is added. Build one from points with qphConvexHullBuilder_Build. */
typedef struct qphConvexHullDescription
{
	qphVec3Span vertices;			///< The vertices, relative to the hull's center of mass. 255 at most.
	qphUInt8Span faceVertexCounts;	///< The number of vertices of each face.
	qphUInt8Span faceIndices;		///< Each face's vertex indices in turn, counter-clockwise seen from outside.
} qphConvexHullDescription;

/** @brief Adds a convex hull shape. */
QPH_API qphShapeHandle qphWorld_AddConvexHullShape(qphWorld* world, const qphConvexHullDescription* desc);

/** @brief The outcome of building a convex hull. Same values as Quanta::ConvexHullResult. */
typedef enum qphConvexHullResult
{
	qphConvexHullResult_Success,			///< The hull was built.
	qphConvexHullResult_MaxVerticesReached,	///< The hull was built, but some points further out than the tolerance were left out.
	qphConvexHullResult_TooFewPoints,		///< There were fewer than 4 points.
	qphConvexHullResult_Degenerate,			///< The points lie on a plane, a line or a point.
} qphConvexHullResult;

/** @brief Returns whether the result is a usable hull: Success or MaxVerticesReached. */
QPH_API bool qphConvexHullSucceeded(qphConvexHullResult result);

/** @brief Builds convex hulls from point clouds. Keep one around to reuse its buffers. */
typedef struct qphConvexHullBuilder qphConvexHullBuilder;

/** @brief Creates a builder. Destroy it with qphDestroyConvexHullBuilder. */
QPH_API qphConvexHullBuilder* qphCreateConvexHullBuilder(void);

/** @brief Destroys a builder and the last hull it built. */
QPH_API void qphDestroyConvexHullBuilder(qphConvexHullBuilder* builder);

/**
 * @brief Builds the convex hull of the points, relative to its center of mass.
 * Points within `tolerance` of the hull are left out, and faces flatter than it are merged.
 * @param maxVertices The most vertices the hull may have, from 4 to 255. C++ uses 64 by default.
 * @param tolerance The distance below which points and faces are merged into the hull. C++ uses 1e-3 by default.
 * @param outDesc The hull. Its arrays belong to the builder: valid until its next Build or Destroy.
 * @param outCenter The center of mass, in the points' space. Use it as the collider's local position to keep the hull where the points were.
 */
QPH_API qphConvexHullResult qphConvexHullBuilder_Build(qphConvexHullBuilder* builder, const qphVec3* points, int32_t count,
	int32_t maxVertices, float tolerance, qphConvexHullDescription* outDesc, qphVec3* outCenter);

QPH_EXTERN_C_END
