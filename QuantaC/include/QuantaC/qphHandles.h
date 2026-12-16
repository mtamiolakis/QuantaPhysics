#pragma once

#include <QuantaC/qphBase.h>

QPH_EXTERN_C_BEGIN

/** @brief The value of an invalid handle. */
#define QPH_INVALID_HANDLE (-1)

typedef struct qphShapeHandle { int32_t value; } qphShapeHandle;
typedef struct qphColliderHandle { int32_t value; } qphColliderHandle;
typedef struct qphRigidbodyHandle { int32_t value; } qphRigidbodyHandle;
typedef struct qphSoftbodyHandle { int32_t value; } qphSoftbodyHandle;
typedef struct qphJointHandle { int32_t value; } qphJointHandle;
typedef struct qphSurfaceMaterialHandle { int32_t value; } qphSurfaceMaterialHandle;
typedef struct qphForceFieldHandle { int32_t value; } qphForceFieldHandle;

QPH_EXTERN_C_END