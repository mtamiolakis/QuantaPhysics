#pragma once

#include <QuantaC/qphBase.h>

QPH_EXTERN_C_BEGIN

/** @brief A Vector3. */
typedef struct qphVec3
{
	float x;
	float y;
	float z;
} qphVec3;

/** @brief A Quaternion. */
typedef struct qphQuat
{
	float x;
	float y;
	float z;
	float w;
} qphQuat;

/** @brief A Pose(a position and a rotation). */
typedef struct qphPose
{
	qphVec3 position;
	qphQuat rotation;
} qphPose;

/** @brief A ray with a distance. The direction doesn't need to be normalized, and the distance can be INFINITY. */
typedef struct qphRay
{
	qphVec3 origin;
	qphVec3 direction;
	float distance;
} qphRay;

/** @brief An axis-aligned box, stored as its corners. Same layout as Quanta::Math::Bounds. */
typedef struct qphBounds
{
	qphVec3 min;	///< The corner with the smallest coordinates.
	qphVec3 max;	///< The corner with the largest coordinates.
} qphBounds;

QPH_EXTERN_C_END