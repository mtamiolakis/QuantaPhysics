#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphSpans.h>
#include <QuantaC/qphSoftbodies.h>

QPH_EXTERN_C_BEGIN

// Each builder replaces the description's particles, constraints and groups, keeping its materials and settings.

/** @brief How a builder spreads the mass over the particles. */
typedef enum qphMassDistribution
{
	qphMassDistribution_ParticleBased,	///< Every particle gets the same mass.
	qphMassDistribution_Uniform			///< By the length, area or volume of the elements around each particle, like a uniform density.
} qphMassDistribution;

// ---- Build output ----

/** @brief Optional extra output of a builder: each input vertex's particle, and the elements for the collision shapes. */
typedef struct qphSoftbodyBuildOutput qphSoftbodyBuildOutput;

/** @brief Marks an input vertex that has no particle, in qphSoftbodyBuildOutput_GetParticleOfVertex. */
#define QPH_NO_PARTICLE 0xFFFFFFFFu

/** @brief Creates an empty build output. Destroy it with qphDestroySoftbodyBuildOutput. */
QPH_API qphSoftbodyBuildOutput* qphCreateSoftbodyBuildOutput(void);

/** @brief Destroys a build output. */
QPH_API void qphDestroySoftbodyBuildOutput(qphSoftbodyBuildOutput* output);

/** @brief Gets each input vertex's particle, or QPH_NO_PARTICLE for a vertex no element uses. Valid until the output is reused or destroyed. */
QPH_API qphUInt32Span qphSoftbodyBuildOutput_GetParticleOfVertex(const qphSoftbodyBuildOutput* output);

/** @brief Gets the segments (2 particle indices each) or triangles (3 each), for the segments or triangles shape. Valid until the output is reused or destroyed. */
QPH_API qphUInt32Span qphSoftbodyBuildOutput_GetShapeIndices(const qphSoftbodyBuildOutput* output);

/** @brief Gets the particles the surface triangles use, for the particles shape. Only the volumetric builder fills it. Valid until the output is reused or destroyed. */
QPH_API qphUInt32Span qphSoftbodyBuildOutput_GetSurfaceParticles(const qphSoftbodyBuildOutput* output);

// ---- Rope ----

/** @brief The result of building a rope. */
typedef enum qphRopeResult
{
	qphRopeResult_Success,					///< The rope was built.
	qphRopeResult_TooFewPoints,				///< Fewer than 2 points, or 3 for a closed rope.
	qphRopeResult_ZeroLength,				///< Two consecutive points are at the same position.
	qphRopeResult_MaterialCountMismatch		///< segmentMaterials isn't empty and doesn't have one entry per input segment.
} qphRopeResult;

/** @brief Options for the rope builder. Same layout as Quanta::RopeOptions. Start from qphDefaultRopeOptions(). */
typedef struct qphRopeOptions
{
	float mass;							///< The whole rope's mass.
	uint8_t distribution;				///< A qphMassDistribution.
	float segmentLength;				///< Above 0, resamples the rope into equal segments of about this length. 0 keeps the points.
	bool closed;						///< Whether the last point joins the first, making a loop.
	bool bendConstraints;				///< Whether to add a segment bend constraint at every particle between two segments.
	qphInt32Span segmentMaterials;		///< A material per input segment. Empty uses material 0.
} qphRopeOptions;

/** @brief Gets the default rope options: a mass of 1, uniform, keeping the points, open, with bend constraints. */
QPH_API qphRopeOptions qphDefaultRopeOptions(void);

/** @brief Builds a rope along the points, relative to the body's spawn pose. output can be NULL. */
QPH_API qphRopeResult qphRopeBuilder_Build(const qphVec3* points, int32_t pointCount, const qphRopeOptions* options, qphSoftbodyDescription* outDesc, qphSoftbodyBuildOutput* output);

/** @brief Builds a straight rope of equal segments. Ignores segmentLength and closed. output can be NULL. */
QPH_API qphRopeResult qphRopeBuilder_BuildStraight(qphVec3 start, qphVec3 end, int32_t segmentCount, const qphRopeOptions* options, qphSoftbodyDescription* outDesc, qphSoftbodyBuildOutput* output);

// ---- Cloth ----

/** @brief The result of building cloth. */
typedef enum qphClothResult
{
	qphClothResult_Success,					///< The cloth was built.
	qphClothResult_TooFewTriangles,			///< Fewer than 3 vertices or no triangle.
	qphClothResult_IndexOutOfRange,			///< A triangle uses a vertex that doesn't exist.
	qphClothResult_NoArea,					///< Uniform mass on triangles that all have zero area.
	qphClothResult_MaterialCountMismatch	///< triangleMaterials isn't empty and doesn't have one entry per triangle.
} qphClothResult;

/** @brief Options for the cloth builder. Same layout as Quanta::ClothOptions. Start from qphDefaultClothOptions(). */
typedef struct qphClothOptions
{
	float mass;							///< The whole cloth's mass.
	uint8_t distribution;				///< A qphMassDistribution. With Uniform, a vertex used only by zero-area triangles is pinned.
	bool bendConstraints;				///< Whether to add a dihedral bend constraint across every edge two triangles share.
	qphInt32Span triangleMaterials;		///< A material per triangle. Empty uses material 0.
} qphClothOptions;

/** @brief Gets the default cloth options: a mass of 1, uniform, with bend constraints. */
QPH_API qphClothOptions qphDefaultClothOptions(void);

/** @brief Builds cloth from a triangle mesh relative to the body's spawn pose, with 3 vertex indices per triangle. output can be NULL. */
QPH_API qphClothResult qphClothBuilder_Build(const qphVec3* vertices, int32_t vertexCount, const uint32_t* indices, int32_t indexCount,
	const qphClothOptions* options, qphSoftbodyDescription* outDesc, qphSoftbodyBuildOutput* output);

/** @brief Builds a flat grid in the XZ plane, centered on the origin and facing +Y, of columns x rows cells. output can be NULL. */
QPH_API qphClothResult qphClothBuilder_BuildGrid(float width, float length, int32_t columns, int32_t rows,
	const qphClothOptions* options, qphSoftbodyDescription* outDesc, qphSoftbodyBuildOutput* output);

// ---- Volumetric ----

/** @brief The result of building a volumetric softbody. */
typedef enum qphVolumetricBuildResult
{
	qphVolumetricBuildResult_Success,				///< The body was built.
	qphVolumetricBuildResult_TooFewTetrahedra,		///< No tetrahedron.
	qphVolumetricBuildResult_IndexOutOfRange,		///< A tetrahedron uses a vertex that doesn't exist.
	qphVolumetricBuildResult_InvalidSubMesh,		///< A submesh is past the tetrahedra or overlaps another.
	qphVolumetricBuildResult_OptionCountMismatch,	///< submeshMasses or submeshMaterials isn't empty and doesn't have one entry per submesh.
	qphVolumetricBuildResult_InvalidMass,			///< A mass isn't positive.
	qphVolumetricBuildResult_NoVolume				///< Uniform mass on tetrahedra that have no volume.
} qphVolumetricBuildResult;

/** @brief How submeshes join where they share vertices. */
typedef enum qphSubMeshConnection
{
	qphSubMeshConnection_Weld,	///< One particle per shared vertex, so the submeshes stay one piece.
	qphSubMeshConnection_Glue	///< Each submesh gets its own particles, joined by zero-length distance constraints.
} qphSubMeshConnection;

/** @brief A submesh: the tetrahedra [first, first + count) of the input. Same layout as Quanta::TetrahedronRange. */
typedef struct qphTetrahedronRange
{
	int32_t first;	///< The first tetrahedron.
	int32_t count;	///< The number of tetrahedra.
} qphTetrahedronRange;

/** @brief Options for the volumetric builder. Same layout as Quanta::VolumetricBuildOptions. Start from qphDefaultVolumetricBuildOptions(). */
typedef struct qphVolumetricBuildOptions
{
	float mass;							///< The whole body's mass, when submeshMasses is empty.
	uint8_t distribution;				///< A qphMassDistribution.
	qphFloatSpan submeshMasses;			///< A mass per submesh, used instead of mass. Empty uses mass.
	bool edgeConstraints;				///< Whether to add a distance constraint per tetrahedron edge.
	bool volumeConstraints;				///< Whether to add a volume constraint per tetrahedron.
	bool elasticityConstraints;			///< Whether to add an elasticity constraint per tetrahedron that has volume.
	bool fixInvertedTetrahedra;			///< Whether to swap two corners of tetrahedra with negative volume.
	qphInt32Span submeshMaterials;		///< A material per submesh. Empty uses material 0.
	uint8_t connection;					///< A qphSubMeshConnection.
	int32_t glueMaterialIndex;			///< The material of the Glue constraints.
	bool surfaceTriangles;				///< Whether to output the outward-facing surface triangles and their particles.
} qphVolumetricBuildOptions;

/** @brief Gets the default volumetric options: a mass of 1, uniform, edge and volume constraints, welded submeshes, surface output. */
QPH_API qphVolumetricBuildOptions qphDefaultVolumetricBuildOptions(void);

/**
 * @brief Builds a body from tetrahedra relative to the body's spawn pose, with 4 vertex indices per tetrahedron.
 * No submeshes makes one covering every tetrahedron. output can be NULL.
 */
QPH_API qphVolumetricBuildResult qphVolumetricSoftbodyBuilder_Build(const qphVec3* vertices, int32_t vertexCount, const uint32_t* tetrahedra, int32_t tetrahedronIndexCount,
	const qphTetrahedronRange* subMeshes, int32_t subMeshCount, const qphVolumetricBuildOptions* options, qphSoftbodyDescription* outDesc, qphSoftbodyBuildOutput* output);

/** @brief Builds a box of the full size centered on the origin, made of cells of 5 tetrahedra each. output can be NULL. */
QPH_API qphVolumetricBuildResult qphVolumetricSoftbodyBuilder_BuildBox(qphVec3 size, int32_t resolutionX, int32_t resolutionY, int32_t resolutionZ,
	const qphVolumetricBuildOptions* options, qphSoftbodyDescription* outDesc, qphSoftbodyBuildOutput* output);

QPH_EXTERN_C_END
