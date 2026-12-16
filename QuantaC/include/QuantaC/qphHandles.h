#pragma once

#include <QuantaC/qphBase.h>

QPH_EXTERN_C_BEGIN

/** @brief The value of an invalid collider, rigidbody, softbody, joint or force field handle. */
#define QPH_INVALID_HANDLE (-1)

/** @brief A shape. Packs the shape's type and index: 0 is invalid. */
typedef struct qphShapeHandle { uint32_t value; } qphShapeHandle;

/** @brief A surface material. 0 is the default material. */
typedef struct qphSurfaceMaterialHandle { uint16_t value; } qphSurfaceMaterialHandle;

typedef struct qphColliderHandle { int32_t value; } qphColliderHandle;
typedef struct qphRigidbodyHandle { int32_t value; } qphRigidbodyHandle;
typedef struct qphSoftbodyHandle { int32_t value; } qphSoftbodyHandle;
typedef struct qphJointHandle { int32_t value; } qphJointHandle;
typedef struct qphForceFieldHandle { int32_t value; } qphForceFieldHandle;

QPH_EXTERN_C_END