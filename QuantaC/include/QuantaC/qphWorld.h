#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>

QPH_EXTERN_C_BEGIN

/** @brief A physics world. Create one with qphCreateWorld and free it with qphDestroyWorld. */
typedef struct qphWorld qphWorld;

/** @brief The simulation settings of a world. Same layout as Quanta::PhysicsWorldOptions. Start from qphDefaultWorldOptions(). */
typedef struct qphWorldOptions
{
	qphVec3 gravity;
	int32_t solverSubsteps;

	bool solveDistanceConstraints;
	bool solveTetrahedronVolumeConstraints;
	bool solveTetrahedronElasticityConstraints;
	bool solveDihedralBendConstraints;
	bool solveSegmentBendConstraints;

	float broadPhaseMargin;
	float speculativeDistance;
	float softSpeculativeDistance;
	float contactReuseDistance;
	float contactReuseAngle;

	uint32_t collisionMatrix[32];	///< For each layer, bit n is set when it collides with layer n. Must stay symmetric: use qphWorldOptions_SetLayersCollide.

	float maxLinearVelocity;
	float maxAngularVelocity;
	float maxParticleVelocity;
	float restitutionThreshold;
	float maxDepenetrationVelocity;

	bool enableSleeping;
	bool useGyroscopicTerm;
} qphWorldOptions;

/** @brief Gets the recommended options. */
QPH_API qphWorldOptions qphDefaultWorldOptions(void);

/** @brief Sets whether two layers collide, both ways. */
QPH_API void qphWorldOptions_SetLayersCollide(qphWorldOptions* options, int32_t a, int32_t b, bool collide);

/** @brief Creates a world with the default configuration and options. */
QPH_API qphWorld* qphCreateWorld(void);

/** @brief Destroys a world and everything in it. */
QPH_API void qphDestroyWorld(qphWorld* world);

/** @brief Advances the simulation by dt seconds. */
QPH_API void qphWorld_TimeStep(qphWorld* world, float dt);

/** @brief Removes everything from the world. */
QPH_API void qphWorld_Clear(qphWorld* world);

/** @brief Gets the world's options. */
QPH_API qphWorldOptions qphWorld_GetWorldOptions(const qphWorld* world);

/** @brief Sets the world's options. */
QPH_API void qphWorld_SetWorldOptions(qphWorld* world, const qphWorldOptions* options);

QPH_EXTERN_C_END
