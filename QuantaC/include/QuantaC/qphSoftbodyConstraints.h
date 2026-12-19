#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>

QPH_EXTERN_C_BEGIN

// A constraint is a softbody and its index, from 0 to the body's count of that constraint type (qphSoftbody_Get...ConstraintCount).

// ---- Distance constraint ----

/** @brief Gets the index of the body material the constraint uses. */
QPH_API int32_t qphDistanceConstraint_GetMaterialIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Makes the constraint use another of the body's materials, below qphSoftbody_GetMaterialCount. */
QPH_API void qphDistanceConstraint_SetMaterial(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, int32_t materialIndex);
/** @brief Gets the index of the first particle. */
QPH_API int32_t qphDistanceConstraint_GetParticleAIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the index of the second particle. */
QPH_API int32_t qphDistanceConstraint_GetParticleBIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the distance the constraint keeps the particles at. */
QPH_API float qphDistanceConstraint_GetRestDistance(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Sets the distance the constraint keeps the particles at. Can't be negative. */
QPH_API void qphDistanceConstraint_SetRestDistance(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, float restDistance);

// ---- Tetrahedron volume constraint ----

/** @brief Gets the index of the body material the constraint uses. */
QPH_API int32_t qphTetrahedronVolumeConstraint_GetMaterialIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Makes the constraint use another of the body's materials, below qphSoftbody_GetMaterialCount. */
QPH_API void qphTetrahedronVolumeConstraint_SetMaterial(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, int32_t materialIndex);
/** @brief Gets the index of the first particle. */
QPH_API int32_t qphTetrahedronVolumeConstraint_GetParticleAIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the index of the second particle. */
QPH_API int32_t qphTetrahedronVolumeConstraint_GetParticleBIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the index of the third particle. */
QPH_API int32_t qphTetrahedronVolumeConstraint_GetParticleCIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the index of the fourth particle. */
QPH_API int32_t qphTetrahedronVolumeConstraint_GetParticleDIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the volume the constraint keeps the tetrahedron at. */
QPH_API float qphTetrahedronVolumeConstraint_GetRestVolume(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Sets the volume the constraint keeps the tetrahedron at. Must be finite. */
QPH_API void qphTetrahedronVolumeConstraint_SetRestVolume(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, float restVolume);

// ---- Dihedral bend constraint ----

/** @brief Gets the index of the body material the constraint uses. */
QPH_API int32_t qphDihedralBendConstraint_GetMaterialIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Makes the constraint use another of the body's materials, below qphSoftbody_GetMaterialCount. */
QPH_API void qphDihedralBendConstraint_SetMaterial(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, int32_t materialIndex);
/** @brief Gets the index of the first particle on the shared edge. */
QPH_API int32_t qphDihedralBendConstraint_GetParticleAIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the index of the second particle on the shared edge. */
QPH_API int32_t qphDihedralBendConstraint_GetParticleBIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the index of the first triangle's opposite corner. */
QPH_API int32_t qphDihedralBendConstraint_GetParticleCIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the index of the second triangle's opposite corner. */
QPH_API int32_t qphDihedralBendConstraint_GetParticleDIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the signed angle between the triangles at rest, in radians. 0 is flat. */
QPH_API float qphDihedralBendConstraint_GetRestAngle(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Sets the signed angle between the triangles at rest, in radians, in [-pi, pi]. 0 is flat. */
QPH_API void qphDihedralBendConstraint_SetRestAngle(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, float restAngle);

// ---- Segment bend constraint ----

/** @brief Gets the index of the body material the constraint uses. */
QPH_API int32_t qphSegmentBendConstraint_GetMaterialIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Makes the constraint use another of the body's materials, below qphSoftbody_GetMaterialCount. */
QPH_API void qphSegmentBendConstraint_SetMaterial(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, int32_t materialIndex);
/** @brief Gets the index of the first end particle. */
QPH_API int32_t qphSegmentBendConstraint_GetParticleAIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the index of the middle particle, shared by the two segments. */
QPH_API int32_t qphSegmentBendConstraint_GetParticleBIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the index of the second end particle. */
QPH_API int32_t qphSegmentBendConstraint_GetParticleCIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the middle particle's distance from the three particles' center at rest. 0 is straight. */
QPH_API float qphSegmentBendConstraint_GetRestHeight(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Sets the middle particle's distance from the three particles' center at rest. Can't be negative. 0 is straight. */
QPH_API void qphSegmentBendConstraint_SetRestHeight(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, float restHeight);

// ---- Tetrahedron elasticity constraint ----

/** @brief Gets the index of the body material the constraint uses. */
QPH_API int32_t qphTetrahedronElasticityConstraint_GetMaterialIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Makes the constraint use another of the body's materials, below qphSoftbody_GetMaterialCount. */
QPH_API void qphTetrahedronElasticityConstraint_SetMaterial(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, int32_t materialIndex);
/** @brief Gets the index of the first particle. */
QPH_API int32_t qphTetrahedronElasticityConstraint_GetParticleAIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the index of the second particle. */
QPH_API int32_t qphTetrahedronElasticityConstraint_GetParticleBIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the index of the third particle. */
QPH_API int32_t qphTetrahedronElasticityConstraint_GetParticleCIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the index of the fourth particle. */
QPH_API int32_t qphTetrahedronElasticityConstraint_GetParticleDIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Gets the tetrahedron's volume at rest. */
QPH_API float qphTetrahedronElasticityConstraint_GetRestVolume(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint);
/** @brief Sets the rest shape from the four corners' positions. The corners can't lie on one plane. */
QPH_API void qphTetrahedronElasticityConstraint_SetRestShape(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, qphVec3 a, qphVec3 b, qphVec3 c, qphVec3 d);

QPH_EXTERN_C_END
