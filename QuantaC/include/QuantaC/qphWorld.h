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

// ---- Configuration ----

/** @brief A job's work. Call it once with the job context it came with. */
typedef void qphJobCallback(void* jobContext);
/** @brief Schedules a job on your job system and returns your handle to it. */
typedef void* qphEnqueueJobCallback(qphJobCallback* job, void* jobContext, void* userContext);
/** @brief Waits for a job you scheduled to finish. */
typedef void qphFinishJobCallback(void* userJob, void* userContext);

/** @brief Your application's job system, to run the step's parallel work on. Same layout as Quanta::JobSystem. */
typedef struct qphJobSystem
{
	qphEnqueueJobCallback* enqueueJob;	///< Schedules a job. Leave it null to use Quanta's own threads.
	qphFinishJobCallback* finishJob;	///< Waits for a job.
	void* userContext;					///< Passed to both callbacks.
} qphJobSystem;

/** @brief Settings fixed when the world is created. Same layout as Quanta::PhysicsWorldConfiguration. Start from qphDefaultWorldConfiguration(). */
typedef struct qphWorldConfiguration
{
	int32_t initialRigidbodyAllocationSize;	///< How many rigidbodies to reserve room for. The world grows past it as needed.
	int32_t initialSoftbodyAllocationSize;	///< How many softbodies to reserve room for. The world grows past it as needed.
	int32_t workerCount;					///< How many threads run the step, including the one calling TimeStep.
	qphJobSystem jobSystem;					///< Your job system, or all null to use Quanta's own threads.
} qphWorldConfiguration;

/** @brief Gets the default configuration: room for 2048 rigidbodies and 16 softbodies, one worker per hardware thread but one, Quanta's own threads. */
QPH_API qphWorldConfiguration qphDefaultWorldConfiguration(void);
/** @brief Creates an empty world with a configuration and options. Destroy it with qphDestroyWorld. */
QPH_API qphWorld* qphCreateWorldWithConfiguration(const qphWorldConfiguration* config, const qphWorldOptions* options);
/** @brief Gets the configuration the world was created with. */
QPH_API qphWorldConfiguration qphWorld_GetConfiguration(const qphWorld* world);

// ---- Sleeping ----

/** @brief Gets the number of sleeping islands. */
QPH_API int32_t qphWorld_GetSleepingIslandCount(const qphWorld* world);
/** @brief Gets the number of sleeping rigidbodies and softbodies. */
QPH_API int32_t qphWorld_GetSleepingBodyCount(const qphWorld* world);
/** @brief Wakes every sleeping body. */
QPH_API void qphWorld_WakeAll(qphWorld* world);
/** @brief Gets the number of rigidbodies and softbodies. */
QPH_API int32_t qphWorld_GetBodyCount(const qphWorld* world);

// ---- Profiling ----

/** @brief What the contact cache did in the last step. Same layout as Quanta::ContactPairCacheStats. */
typedef struct qphContactPairCacheStats
{
	int32_t contacts;			///< The number of rigid contacts after the step.
	int32_t updatedContacts;	///< The contacts that were already there and were updated.
	int32_t addedContacts;		///< The new contacts.
	int32_t removedContacts;	///< The contacts that ended.
	int32_t updatedPoints;		///< The points of the updated contacts.
	int32_t carriedAnchors;		///< The updated points that kept their anchors, which keeps friction steady.
	int32_t reusedContacts;		///< The contacts kept as they were, without running the narrow phase, because the pair barely moved.
} qphContactPairCacheStats;

/** @brief How the solver split the contacts into colors in the last step. Same layout as Quanta::SolverColorStats. */
typedef struct qphSolverColorStats
{
	int32_t colors;			///< The number of colors.
	size_t items;			///< The number of contacts, in the colors and the serial group.
	size_t serialItems;		///< The contacts that fit no color, solved one by one.
	size_t largestColor;	///< The number of contacts in the largest color.
} qphSolverColorStats;

/** @brief Gets what the contact cache did in the last step. */
QPH_API qphContactPairCacheStats qphWorld_GetContactCacheStats(const qphWorld* world);
/** @brief Gets how the solver colored the contacts in the last step. */
QPH_API qphSolverColorStats qphWorld_GetSolverColorStats(const qphWorld* world);

QPH_EXTERN_C_END
