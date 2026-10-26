#pragma once

// Used from external apps

// Generic
#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/PhysicsWorld.h>

// Math types
#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>

// Solvers
#include <Quanta/Solver/SolverDescription.h>

// Descriptions
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Rigidbodies/RigidbodyDescription.h>
#include <Quanta/Collisions/RigidColliderDescription.h>
#include <Quanta/Collisions/SoftColliders/SoftColliderDescription.h>
#include <Quanta/Joints/Descriptions/DistanceJointDescription.h>
#include <Quanta/Joints/Descriptions/FixedJointDescription.h>
#include <Quanta/Joints/Descriptions/BallJointDescription.h>
#include <Quanta/Joints/Descriptions/HingeJointDescription.h>
#include <Quanta/Joints/Descriptions/SliderJointDescription.h>

// Joint references
#include <Quanta/Joints/Refs/DistanceJointRef.h>
#include <Quanta/Joints/Refs/FixedJointRef.h>
#include <Quanta/Joints/Refs/BallJointRef.h>
#include <Quanta/Joints/Refs/HingeJointRef.h>
#include <Quanta/Joints/Refs/SliderJointRef.h>

// Shapes
#include <Quanta/Shapes/Box.h>
#include <Quanta/Shapes/Capsule.h>
#include <Quanta/Shapes/Sphere.h>

// Materials
#include <Quanta/SurfaceMaterials/SurfaceMaterialDescription.h>

// Refs
#include <Quanta/Softbodies/SoftbodyRef.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>

// Handles
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>
#include <Quanta/Handles/OwnerHandle.h>

// Utilities
#include <Quanta/Utilities/TetrahedralMesh.h>