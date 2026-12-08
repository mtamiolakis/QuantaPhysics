#include <qtpch.h>

#include "PhysicsWorld.h"

#include <Quanta/Diagnostics/Validation.h>

// Checks of what users pass into the world: asserts for invalid input, logs for legal but surprising input.
// Without QT_ENABLE_DIAGNOSTICS these are empty.
namespace Quanta
{
	using namespace Validation;

	namespace
	{
		void ValidateLimit(const JointLimit& limit)
		{
			if (!limit.enabled)
				return;

			QT_ASSERT(IsFinite(limit.limit), "A joint limit must be finite");
			QT_ASSERT(IsNonNegative(limit.compliance), "A joint limit's compliance can't be negative");
			QT_ASSERT(IsInUnitRange(limit.restitution), "A joint limit's restitution must be in [0, 1]");
		}

		void ValidateLimits(const JointLimit& min, const JointLimit& max)
		{
			ValidateLimit(min);
			ValidateLimit(max);
			QT_ASSERT(!min.enabled || !max.enabled || min.limit <= max.limit, "A joint's minimum limit is larger than its maximum");
		}

		void ValidateMotor(const JointMotor& motor)
		{
			QT_ASSERT(IsFinite(motor.target), "A joint motor's target must be finite");
			QT_ASSERT(motor.maxForce >= 0.0f, "A joint motor's max force can't be negative");
			QT_ASSERT(IsNonNegative(motor.compliance), "A joint motor's compliance can't be negative");
			QT_ASSERT(IsNonNegative(motor.damping), "A joint motor's damping can't be negative");
		}
	}

	bool PhysicsWorld::BodyExists(const RigidbodyHandle body) const
	{
		return body.IsValid() && rigidbodies.RigidbodyExists(body);
	}

	bool PhysicsWorld::BodyExists(const SoftbodyHandle body) const
	{
		return body.IsValid() && softbodies.SoftbodyExists(body);
	}

	void PhysicsWorld::ValidateOptions() const
	{
		QT_ASSERT(options.solverSubsteps >= 1, "solverSubsteps must be at least 1");
		QT_ASSERT(IsFinite(options.gravity), "Gravity must be finite");
		QT_ASSERT(IsNonNegative(options.broadPhaseMargin), "broadPhaseMargin can't be negative");
		QT_ASSERT(IsNonNegative(options.speculativeDistance), "speculativeDistance can't be negative");
		QT_ASSERT(IsNonNegative(options.softSpeculativeDistance), "softSpeculativeDistance can't be negative");
		QT_ASSERT(options.maxLinearVelocity > 0.0f, "maxLinearVelocity must be positive");
		QT_ASSERT(options.maxAngularVelocity > 0.0f, "maxAngularVelocity must be positive");
		QT_ASSERT(options.maxParticleVelocity > 0.0f, "maxParticleVelocity must be positive");
		QT_ASSERT(options.maxDepenetrationVelocity > 0.0f, "maxDepenetrationVelocity must be positive");
	}

	void PhysicsWorld::ValidateConfiguration() const
	{
		QT_ASSERT(config.initialRigidbodyAllocationSize >= 0, "initialRigidbodyAllocationSize can't be negative");
		QT_ASSERT(config.initialSoftbodyAllocationSize >= 0, "initialSoftbodyAllocationSize can't be negative");
		QT_ASSERT(config.workerCount >= 1, "workerCount must be at least 1");
		QT_ASSERT((config.jobSystem.enqueueJob == nullptr) == (config.jobSystem.finishJob == nullptr),
			"A job system needs both enqueueJob and finishJob, or neither");
	}

	// ------ Bodies -------

	void PhysicsWorld::Validate(const RigidbodyDescription& desc, const Math::Pose& spawnPose) const
	{
		QT_ASSERT(IsValidPose(spawnPose), "The rigidbody spawn pose must be finite, with a non-zero rotation");
		QT_ASSERT(IsPositive(desc.mass), "A rigidbody's mass must be positive");
		QT_ASSERT(IsFinite(desc.centerOfMass), "A rigidbody's center of mass must be finite");
		QT_ASSERT(desc.automaticInertiaTensor || (IsPositive(desc.inertia.inertiaTensor) && IsValidRotation(desc.inertia.inertiaTensorRotation)),
			"A custom inertia tensor must be positive on every axis, with a non-zero rotation");
		QT_ASSERT(IsFinite(desc.linearVelocity), "A rigidbody's linear velocity must be finite");
		QT_ASSERT(IsFinite(desc.angularVelocity), "A rigidbody's angular velocity must be finite");
		QT_ASSERT(IsNonNegative(desc.linearDamping), "A rigidbody's linear damping can't be negative");
		QT_ASSERT(IsNonNegative(desc.angularDamping), "A rigidbody's angular damping can't be negative");
		QT_ASSERT(IsFinite(desc.gravityScale), "A rigidbody's gravity scale must be finite");
		QT_ASSERT(IsNonNegative(desc.sleepVelocityThreshold), "A rigidbody's sleep velocity threshold can't be negative");
		QT_ASSERT(IsNonNegative(desc.sleepTime), "A rigidbody's sleep time can't be negative");
	}

	void PhysicsWorld::Validate(const SoftbodyDescription& desc, const Math::Pose& spawnPose) const
	{
		QT_ASSERT(IsValidPose(spawnPose), "The softbody spawn pose must be finite, with a non-zero rotation");
		QT_ASSERT(!desc.particles.empty(), "A softbody needs at least one particle");
		QT_ASSERT(!desc.physicsMaterials.empty(), "A softbody needs at least one physics material");
		QT_ASSERT(IsNonNegative(desc.particleDamping), "A softbody's particle damping can't be negative");
		QT_ASSERT(IsFinite(desc.gravityScale), "A softbody's gravity scale must be finite");
		QT_ASSERT(IsNonNegative(desc.sleepVelocityThreshold), "A softbody's sleep velocity threshold can't be negative");
		QT_ASSERT(IsNonNegative(desc.sleepTime), "A softbody's sleep time can't be negative");

		for (const ParticleDescription& particle : desc.particles)
		{
			QT_ASSERT(IsFinite(particle.position), "A softbody particle's position must be finite");
			QT_ASSERT(IsPositive(particle.mass), "A softbody particle's mass must be positive (use 'pinned' to fix it in place)");
		}

		for (const SoftPhysicsMaterialDescription& material : desc.physicsMaterials)
		{
			QT_ASSERT(IsNonNegative(material.distanceConstraintCompliance), "A soft physics material's distance compliance can't be negative");
			QT_ASSERT(IsNonNegative(material.tetrahedronVolumeConstraintCompliance), "A soft physics material's volume compliance can't be negative");
			QT_ASSERT(IsNonNegative(material.dihedralBendConstraintCompliance), "A soft physics material's dihedral bend compliance can't be negative");
			QT_ASSERT(IsNonNegative(material.segmentBendConstraintCompliance), "A soft physics material's segment bend compliance can't be negative");
			QT_ASSERT(IsFinite(material.tetrahedronElasticityYoungModulus) && material.tetrahedronElasticityYoungModulus > 0.0f, "A soft physics material's tetrahedron elasticity Young's modulus must be positive");
			QT_ASSERT(material.tetrahedronElasticityPoissonRatio > 0.0f && material.tetrahedronElasticityPoissonRatio < 0.5f, "A soft physics material's tetrahedron elasticity Poisson ratio must be in (0, 0.5)");
			QT_ASSERT(IsNonNegative(material.tetrahedronElasticityHydrostaticDamping) && IsNonNegative(material.tetrahedronElasticityDeviatoricDamping), "A soft physics material's tetrahedron elasticity damping can't be negative");
		}

		const size_t particleCount = desc.particles.size();
		const size_t materialCount = desc.physicsMaterials.size();

		for (const DistanceConstraintDescription& c : desc.distanceConstraints)
		{
			QT_ASSERT(IsIndex(c.particleAIndex, particleCount) && IsIndex(c.particleBIndex, particleCount), "A distance constraint's particle index is out of range");
			QT_ASSERT(c.particleAIndex != c.particleBIndex, "A distance constraint joins a particle to itself");
			QT_ASSERT(IsNonNegative(c.restDistance), "A distance constraint's rest distance can't be negative");
			QT_ASSERT(IsIndex(c.physicsMaterialIndex, materialCount), "A distance constraint's material index is out of range");
		}

		for (const TetrahedronVolumeConstraintDescription& c : desc.tetrahedronVolumeConstraints)
		{
			QT_ASSERT(IsIndex(c.particleAIndex, particleCount) && IsIndex(c.particleBIndex, particleCount)
				&& IsIndex(c.particleCIndex, particleCount) && IsIndex(c.particleDIndex, particleCount), "A tetrahedron volume constraint's particle index is out of range");
			QT_ASSERT(c.particleAIndex != c.particleBIndex && c.particleAIndex != c.particleCIndex && c.particleAIndex != c.particleDIndex
				&& c.particleBIndex != c.particleCIndex && c.particleBIndex != c.particleDIndex && c.particleCIndex != c.particleDIndex,
				"A tetrahedron volume constraint uses the same particle twice");
			QT_ASSERT(IsFinite(c.restVolume), "A tetrahedron volume constraint's rest volume must be finite");
			QT_ASSERT(IsIndex(c.physicsMaterialIndex, materialCount), "A tetrahedron volume constraint's material index is out of range");
		}

		for (const DihedralBendConstraintDescription& c : desc.dihedralBendConstraints)
		{
			QT_ASSERT(IsIndex(c.particleAIndex, particleCount) && IsIndex(c.particleBIndex, particleCount)
				&& IsIndex(c.particleCIndex, particleCount) && IsIndex(c.particleDIndex, particleCount), "A dihedral bend constraint's particle index is out of range");
			QT_ASSERT(c.particleAIndex != c.particleBIndex && c.particleAIndex != c.particleCIndex && c.particleAIndex != c.particleDIndex
				&& c.particleBIndex != c.particleCIndex && c.particleBIndex != c.particleDIndex && c.particleCIndex != c.particleDIndex,
				"A dihedral bend constraint uses the same particle twice");
			QT_ASSERT(IsFinite(c.restAngle) && std::abs(c.restAngle) <= Math::kPi + 1e-4f, "A dihedral bend constraint's rest angle must be in [-pi, pi]");
			QT_ASSERT(IsIndex(c.physicsMaterialIndex, materialCount), "A dihedral bend constraint's material index is out of range");
		}

		for (const SegmentBendConstraintDescription& c : desc.segmentBendConstraints)
		{
			QT_ASSERT(IsIndex(c.particleAIndex, particleCount) && IsIndex(c.particleBIndex, particleCount) && IsIndex(c.particleCIndex, particleCount),
				"A segment bend constraint's particle index is out of range");
			QT_ASSERT(c.particleAIndex != c.particleBIndex && c.particleAIndex != c.particleCIndex && c.particleBIndex != c.particleCIndex,
				"A segment bend constraint uses the same particle twice");
			QT_ASSERT(IsNonNegative(c.restHeight) && IsFinite(c.restHeight), "A segment bend constraint's rest height must be finite and not negative");
			QT_ASSERT(IsIndex(c.physicsMaterialIndex, materialCount), "A segment bend constraint's material index is out of range");
		}

		for (const TetrahedronElasticityConstraintDescription& c : desc.tetrahedronElasticityConstraints)
		{
			QT_ASSERT(IsIndex(c.particleAIndex, particleCount) && IsIndex(c.particleBIndex, particleCount)
				&& IsIndex(c.particleCIndex, particleCount) && IsIndex(c.particleDIndex, particleCount), "A tetrahedron elasticity constraint's particle index is out of range");
			QT_ASSERT(c.particleAIndex != c.particleBIndex && c.particleAIndex != c.particleCIndex && c.particleAIndex != c.particleDIndex
				&& c.particleBIndex != c.particleCIndex && c.particleBIndex != c.particleDIndex && c.particleCIndex != c.particleDIndex,
				"A tetrahedron elasticity constraint uses the same particle twice");
			QT_ASSERT(IsFinite(c.restVolume) && c.restVolume > 0.0f, "A tetrahedron elasticity constraint's rest volume must be positive (a flat tetrahedron?)");
			QT_ASSERT(IsFinite(c.invRestEdges[0]) && IsFinite(c.invRestEdges[1]) && IsFinite(c.invRestEdges[2]), "A tetrahedron elasticity constraint's inverse rest edges must be finite");
			QT_ASSERT(IsIndex(c.physicsMaterialIndex, materialCount), "A tetrahedron elasticity constraint's material index is out of range");
		}

		for (const ParticleGroupDescription& group : desc.particleGroups)
		{
			for (const uint32_t particle : group.particles)
				QT_ASSERT(IsIndex(particle, particleCount), "A particle group's particle index is out of range");
		}
	}

	// ------ Joints -------

	void PhysicsWorld::ValidateJointBodies(const RigidbodyHandle body, const RigidbodyHandle connectedBody, const Math::Pose& anchor, const Math::Pose& connectedAnchor, float compliance) const
	{
		QT_ASSERT(BodyExists(body), "A joint's body doesn't exist");
		QT_ASSERT(!connectedBody.IsValid() || BodyExists(connectedBody), "A joint's connected body doesn't exist (use -1 for the world)");
		QT_ASSERT(body != connectedBody, "A joint connects a body to itself");
		QT_ASSERT(IsValidPose(anchor) && IsValidPose(connectedAnchor), "A joint's anchors must be finite, with non-zero rotations");
		QT_ASSERT(IsNonNegative(compliance), "A joint's compliance can't be negative");
	}

	void PhysicsWorld::Validate(const DistanceJointDescription& desc)
	{
		QT_ASSERT(IsNonNegative(desc.breakForce) && IsNonNegative(desc.breakTorque), "A joint's break force and torque can't be negative");
		const DistanceJointEnd* ends[2] = { &desc.GetEnd(), &desc.GetConnectedEnd() };
		for (const DistanceJointEnd* end : ends)
		{
			QT_ASSERT(IsFinite(end->anchor), "A distance joint's anchor must be finite");

			if (end->kind == DistanceJointEnd::Kind::Rigidbody)
			{
				QT_ASSERT(BodyExists(end->rigidbody), "A distance joint's rigidbody doesn't exist");
			}
			else if (end->kind == DistanceJointEnd::Kind::Particle)
			{
				QT_ASSERT(BodyExists(end->softbody), "A distance joint's softbody doesn't exist");
				QT_ASSERT(!BodyExists(end->softbody) || IsIndex(end->particle, (size_t)softbodies.GetInternalSoftbody(end->softbody).ParticleCount()),
					"A distance joint's particle index is out of range");
			}
		}

		const DistanceJointEnd& a = desc.GetEnd();
		const DistanceJointEnd& b = desc.GetConnectedEnd();
		QT_ASSERT(!(a.kind == DistanceJointEnd::Kind::Rigidbody && b.kind == DistanceJointEnd::Kind::Rigidbody && a.rigidbody == b.rigidbody),
			"A distance joint connects a rigidbody to itself");
		QT_ASSERT(!(a.kind == DistanceJointEnd::Kind::Particle && b.kind == DistanceJointEnd::Kind::Particle && a.softbody == b.softbody && a.particle == b.particle),
			"A distance joint connects a particle to itself");

		QT_ASSERT(IsNonNegative(desc.minDistance), "A distance joint's minimum distance can't be negative");
		QT_ASSERT(IsFinite(desc.maxDistance) && desc.minDistance <= desc.maxDistance, "A distance joint's minimum distance is larger than its maximum");
		QT_ASSERT(IsNonNegative(desc.compliance), "A distance joint's compliance can't be negative");
		QT_ASSERT(IsNonNegative(desc.damping), "A distance joint's damping can't be negative");
	}

	void PhysicsWorld::Validate(const FixedJointDescription& desc) const
	{
		QT_ASSERT(IsNonNegative(desc.breakForce) && IsNonNegative(desc.breakTorque), "A joint's break force and torque can't be negative");
		ValidateJointBodies(desc.GetBody(), desc.GetConnectedBody(), desc.GetAnchor(), desc.GetConnectedAnchor(), desc.GetCompliance());
		QT_ASSERT(IsNonNegative(desc.GetLinearDamping()) && IsNonNegative(desc.GetAngularDamping()), "A fixed joint's damping can't be negative");
	}

	void PhysicsWorld::Validate(const BallJointDescription& desc) const
	{
		QT_ASSERT(IsNonNegative(desc.breakForce) && IsNonNegative(desc.breakTorque), "A joint's break force and torque can't be negative");
		ValidateJointBodies(desc.GetBody(), desc.GetConnectedBody(), desc.GetAnchor(), desc.GetConnectedAnchor(), desc.GetCompliance());
		ValidateLimits(desc.swingYMin, desc.swingYMax);
		ValidateLimits(desc.swingZMin, desc.swingZMax);
		ValidateLimits(desc.twistMin, desc.twistMax);
	}

	void PhysicsWorld::Validate(const HingeJointDescription& desc) const
	{
		QT_ASSERT(IsNonNegative(desc.breakForce) && IsNonNegative(desc.breakTorque), "A joint's break force and torque can't be negative");
		ValidateJointBodies(desc.GetBody(), desc.GetConnectedBody(), desc.GetAnchor(), desc.GetConnectedAnchor(), desc.GetCompliance());
		QT_ASSERT(IsNonNegative(desc.linearDamping) && IsNonNegative(desc.angularDamping), "A hinge joint's damping can't be negative");
		ValidateLimits(desc.minLimit, desc.maxLimit);
		ValidateMotor(desc.motor);
	}

	void PhysicsWorld::Validate(const SliderJointDescription& desc) const
	{
		QT_ASSERT(IsNonNegative(desc.breakForce) && IsNonNegative(desc.breakTorque), "A joint's break force and torque can't be negative");
		ValidateJointBodies(desc.GetBody(), desc.GetConnectedBody(), desc.GetAnchor(), desc.GetConnectedAnchor(), desc.GetCompliance());
		QT_ASSERT(IsNonNegative(desc.linearDamping) && IsNonNegative(desc.angularDamping), "A slider joint's damping can't be negative");
		ValidateLimits(desc.minLimit, desc.maxLimit);
		ValidateMotor(desc.motor);
	}

	// ------ Shapes -------

	void PhysicsWorld::Validate(const BoxDescription& desc) const
	{
		QT_ASSERT(IsPositive(desc.extents), "A box's extents must be positive");
	}

	void PhysicsWorld::Validate(const SphereDescription& desc) const
	{
		QT_ASSERT(IsPositive(desc.radius), "A sphere's radius must be positive");
	}

	void PhysicsWorld::Validate(const CapsuleDescription& desc) const
	{
		QT_ASSERT(IsPositive(desc.radius), "A capsule's radius must be positive");
		QT_ASSERT(IsNonNegative(desc.height), "A capsule's height can't be negative");
	}

	void PhysicsWorld::Validate(const TriangleMeshDescription& desc) const
	{
		QT_ASSERT(!desc.indices.empty() && desc.indices.size() % 3 == 0, "A triangle mesh needs 3 indices per triangle and at least one triangle");
		QT_ASSERT(IsNonNegative(desc.activeEdgeAngle), "A triangle mesh's active edge angle can't be negative");

		for (const Math::Vector3& v : desc.vertices)
			QT_ASSERT(IsFinite(v), "A triangle mesh vertex must be finite");

		for (const uint32_t index : desc.indices)
			QT_ASSERT(IsIndex(index, desc.vertices.size()), "A triangle mesh index is out of range");
	}

	void PhysicsWorld::Validate(const HeightFieldDescription& desc) const
	{
		QT_ASSERT(desc.countX >= 2 && desc.countZ >= 2, "A height field needs at least 2 samples along x and z");
		QT_ASSERT(desc.heights.size() == (size_t)desc.countX * desc.countZ, "A height field needs countX * countZ heights");
		QT_ASSERT(desc.holes.empty() || desc.holes.size() == (size_t)(desc.countX - 1) * (desc.countZ - 1), "A height field's holes need one entry per cell, or none");
		QT_ASSERT(IsPositive(desc.scale), "A height field's scale must be positive");
		QT_ASSERT(IsNonNegative(desc.activeEdgeAngle), "A height field's active edge angle can't be negative");

		for (const float h : desc.heights)
			QT_ASSERT(IsFinite(h), "A height field height must be finite");
	}

	void PhysicsWorld::Validate(const SoftbodyParticlesShapeDescription& desc)
	{
		QT_ASSERT(BodyExists(desc.body), "The shape's softbody doesn't exist");
		QT_ASSERT(IsFinite(desc.particleRadius) && desc.particleRadius > 0.0f, "The particle radius must be positive");

		if (!BodyExists(desc.body))
			return;

		const size_t particleCount = (size_t)softbodies.GetInternalSoftbody(desc.body).ParticleCount();
		for (const uint32_t particle : desc.particles)
			QT_ASSERT(IsIndex(particle, particleCount), "A shape particle index is out of range");
	}

	void PhysicsWorld::Validate(const SoftbodySegmentsShapeDescription& desc)
	{
		QT_ASSERT(BodyExists(desc.body), "The shape's softbody doesn't exist");
		QT_ASSERT(IsFinite(desc.contactRadius) && desc.contactRadius > 0.0f, "The segment radius must be positive");
		QT_ASSERT(desc.segments.size() % 2 == 0, "Segments need 2 particle indices each");

		if (!BodyExists(desc.body))
			return;

		const size_t particleCount = (size_t)softbodies.GetInternalSoftbody(desc.body).ParticleCount();
		QT_ASSERT(!desc.segments.empty() || particleCount >= 2, "Automatic segments need at least 2 particles");

		for (size_t s = 0; s + 1 < desc.segments.size(); s += 2)
		{
			QT_ASSERT(IsIndex(desc.segments[s], particleCount) && IsIndex(desc.segments[s + 1], particleCount), "A segment particle index is out of range");
			QT_ASSERT(desc.segments[s] != desc.segments[s + 1], "A segment joins a particle to itself");
		}
	}

	void PhysicsWorld::Validate(const SoftbodyTrianglesShapeDescription& desc)
	{
		QT_ASSERT(BodyExists(desc.body), "The shape's softbody doesn't exist");
		QT_ASSERT(IsFinite(desc.contactRadius) && desc.contactRadius > 0.0f, "The triangle thickness must be positive");
		QT_ASSERT(desc.triangles.size() % 3 == 0, "Triangles need 3 particle indices each");

		if (!BodyExists(desc.body))
			return;

		const size_t particleCount = (size_t)softbodies.GetInternalSoftbody(desc.body).ParticleCount();
		for (size_t t = 0; t + 2 < desc.triangles.size(); t += 3)
		{
			const uint32_t i = desc.triangles[t], j = desc.triangles[t + 1], k = desc.triangles[t + 2];
			QT_ASSERT(IsIndex(i, particleCount) && IsIndex(j, particleCount) && IsIndex(k, particleCount), "A triangle particle index is out of range");
			QT_ASSERT(i != j && j != k && i != k, "A triangle uses the same particle twice");
		}
	}

	// ------ Materials and colliders -------

	void PhysicsWorld::Validate(const SurfaceMaterialDescription& desc) const
	{
		QT_ASSERT(IsNonNegative(desc.staticFriction), "Static friction can't be negative");
		QT_ASSERT(IsNonNegative(desc.kineticFriction), "Kinetic friction can't be negative");
		QT_ASSERT(IsInUnitRange(desc.restitution), "Restitution must be in [0, 1]");
		QT_ASSERT(IsNonNegative(desc.rollingResistance), "Rolling resistance can't be negative");
		QT_ASSERT(desc.frictionCombine <= CombineMode::Maximum && desc.restitutionCombine <= CombineMode::Maximum && desc.rollingCombine <= CombineMode::Maximum,
			"Unknown combine mode");
	}

	void PhysicsWorld::Validate(const ColliderDescription& desc) const
	{
		QT_ASSERT(shapes.ShapeExists(desc.shape), "The collider's shape doesn't exist");
		QT_ASSERT(surfaceMaterials.MaterialExists(desc.surfaceMaterial), "The collider's surface material doesn't exist");
		QT_ASSERT(IsValidPose(desc.pose), "The collider's pose must be finite, with a non-zero rotation");
		QT_ASSERT(!desc.isTrigger || TriggerSystem::SupportsShape(desc.shape.GetShapeType()), "The collider's shape can't be used as trigger. Only primitive shapes can be triggers.");

		const bool softShape = ShapeCollection::IsDynamic(desc.shape.GetShapeType());
		switch (desc.owner.GetOwnerType())
		{
		case OwnerType::None:
			QT_ASSERT(!softShape, "A softbody shape needs its softbody as the collider owner");
			break;
		case OwnerType::Rigidbody:
			QT_ASSERT(BodyExists(RigidbodyHandle(desc.owner.GetOwnerHandle())), "The collider's rigidbody doesn't exist");
			QT_ASSERT(!softShape, "A softbody shape can't be attached to a rigidbody");
			break;
		case OwnerType::Softbody:
			QT_ASSERT(BodyExists(SoftbodyHandle(desc.owner.GetOwnerHandle())), "The collider's softbody doesn't exist");
			QT_ASSERT(softShape, "A softbody collider needs a softbody shape");
			break;
		default:
			QT_ASSERT(false, "Unknown collider owner type");
			break;
		}
	}

	// ------ Forces -------

	void PhysicsWorld::Validate(const ForceFieldDescription& desc) const
	{
		const FieldRegion& region = desc.region;
		QT_ASSERT(region.type <= FieldRegion::Type::Box, "Unknown force field region");
		QT_ASSERT(IsValidPose(region.pose), "The force field's pose must be finite, with a non-zero rotation");
		QT_ASSERT(region.type != FieldRegion::Type::Sphere || IsPositive(region.radius), "A sphere force field needs a radius > 0");
		QT_ASSERT(region.type != FieldRegion::Type::Box || IsPositive(region.halfExtents), "A box force field needs half extents > 0");

		const FieldEffect& effect = desc.effect;
		QT_ASSERT(effect.type <= FieldEffect::Type::Fluid, "Unknown force field effect");
		QT_ASSERT(IsFinite(effect.vector) && IsFinite(effect.strength), "The force field's effect must be finite");

		const FluidFlow& flow = effect.flow;
		QT_ASSERT(effect.type != FieldEffect::Type::Fluid ||
			(IsFinite(flow.velocity) && IsNonNegative(flow.density) && IsNonNegative(flow.drag) && IsFinite(flow.lift) && IsPositive(flow.maxSpeed) && IsNonNegative(flow.angularDrag)),
			"A fluid field needs a finite flow, with density, drag and angularDrag >= 0 and maxSpeed > 0");

		QT_ASSERT(desc.falloff <= FieldFalloff::Linear, "Unknown force field falloff");
	}

	// ------ Queries -------

	void PhysicsWorld::Validate(const Math::Ray& ray) const
	{
		QT_ASSERT(IsFinite(ray.origin), "The ray's origin must be finite");
		QT_ASSERT(IsFinite(ray.direction) && std::abs(ray.direction.LengthSqr() - 1.0f) < 1e-3f, "The ray's direction must be normalized");
		QT_ASSERT(ray.distance >= 0.0f, "The ray's distance can't be negative");
	}

	void PhysicsWorld::Validate(const Sphere& sphere, const Math::Pose& pose) const
	{
		QT_ASSERT(IsPositive(sphere.radius), "The query sphere's radius must be positive");
		QT_ASSERT(IsValidPose(pose), "The query pose must be finite, with a non-zero rotation");
	}

	void PhysicsWorld::Validate(const Box& box, const Math::Pose& pose) const
	{
		QT_ASSERT(IsPositive(box.halfExtents), "The query box's extents must be positive");
		QT_ASSERT(IsValidPose(pose), "The query pose must be finite, with a non-zero rotation");
	}

	void PhysicsWorld::Validate(const Capsule& capsule, const Math::Pose& pose) const
	{
		QT_ASSERT(IsPositive(capsule.radius), "The query capsule's radius must be positive");
		QT_ASSERT(IsNonNegative(capsule.halfHeight), "The query capsule's height can't be negative");
		QT_ASSERT(IsValidPose(pose), "The query pose must be finite, with a non-zero rotation");
	}

	void PhysicsWorld::Validate(const ConvexHullDescription& desc) const
	{
		QT_ASSERT(desc.vertices.size() >= 4 && desc.vertices.size() <= 255, "A convex hull needs 4 to 255 vertices");
		QT_ASSERT(desc.faceVertexCounts.size() >= 4, "A convex hull needs at least 4 faces");

		for (const Math::Vector3& v : desc.vertices)
			QT_ASSERT(IsFinite(v), "A convex hull vertex must be finite");

#ifdef QT_ENABLE_DIAGNOSTICS
		size_t total = 0;
		for (const uint8_t count : desc.faceVertexCounts)
		{
			QT_ASSERT(count >= 3, "A convex hull face needs at least 3 vertices");
			total += count;
		}

		QT_ASSERT(total == desc.faceIndices.size(), "A convex hull needs as many face indices as its faces have vertices");
		if (total != desc.faceIndices.size())
			return;

		const size_t n = desc.vertices.size();
		for (const uint8_t index : desc.faceIndices)
			QT_ASSERT(index < n, "A convex hull face index is out of range");

		// Closed: every edge used once each way, by the two faces beside it.
		std::vector<uint8_t> uses(n * n, 0);
		size_t start = 0;
		for (const uint8_t count : desc.faceVertexCounts)
		{
			for (int i = 0; i < count; i++)
			{
				const uint8_t from = desc.faceIndices[start + i];
				const uint8_t to = desc.faceIndices[start + (i + 1) % count];
				if (from < n && to < n)
					uses[from * n + to]++;
			}
			start += count;
		}

		bool closed = true;
		for (size_t a = 0; closed && a < n; a++)
			for (size_t b = 0; closed && b < n; b++)
				closed = uses[a * n + b] <= 1 && uses[a * n + b] == uses[b * n + a];

		QT_ASSERT(closed, "A convex hull must be closed: each edge shared by two faces, in opposite directions");

		// The body takes the shape's origin as its centre of mass.
		Math::Vector3 center;
		const bool solid = ConvexHullBuilder::ComputeCenterOfMass(desc, center);
		QT_ASSERT(solid, "A convex hull needs a positive volume, with faces counter-clockwise seen from outside");

		Math::Bounds bounds = Math::Bounds::FromMinMax(desc.vertices[0], desc.vertices[0]);
		for (const Math::Vector3& v : desc.vertices)
			bounds.Encapsulate(v);

		QT_ASSERT(!solid || center.Length() <= 1e-3f * (bounds.max - bounds.min).Length(),
			"A convex hull's vertices must be relative to its centre of mass: build it with ConvexHullBuilder, or use ComputeCenterOfMass");
#endif
	}

	// ------ Feedback logs -------

	void PhysicsWorld::WarnIfJointCantMove(const RigidbodyHandle body, const RigidbodyHandle connectedBody, const char* jointType) const
	{
#ifdef QT_ENABLE_DIAGNOSTICS
		auto immovable = [&](RigidbodyHandle b) { return !b.IsValid() || (BodyExists(b) && rigidbodies.GetInternalBodyState(b).invMass == 0.0f); };
		if (!BodyExists(body) || !immovable(body) || !immovable(connectedBody))
			return;

		if (connectedBody.IsValid())
			QT_LOG_WARNING("%s joint between rigidbodies %d and %d: both are kinematic, so the joint has no effect", jointType, (int)body, (int)connectedBody);
		else
			QT_LOG_WARNING("%s joint between kinematic rigidbody %d and the world: neither side can move, so the joint has no effect", jointType, (int)body);
#endif
	}

	void PhysicsWorld::WarnIfJointCantMove(const DistanceJointDescription& desc)
	{
#ifdef QT_ENABLE_DIAGNOSTICS
		auto immovable = [&](const DistanceJointEnd& end)
			{
				switch (end.kind)
				{
				case DistanceJointEnd::Kind::Rigidbody:
					return BodyExists(end.rigidbody) && rigidbodies.GetInternalBodyState(end.rigidbody).invMass == 0.0f;
				case DistanceJointEnd::Kind::Particle:
				{
					if (!BodyExists(end.softbody))
						return false;
					const Softbody& body = softbodies.GetInternalSoftbody(end.softbody);
					return IsIndex(end.particle, (size_t)body.ParticleCount()) && body.particles[end.particle].invMass == 0.0f;
				}
				default:
					return true;   // The world
				}
			};

		if (immovable(desc.GetEnd()) && immovable(desc.GetConnectedEnd()))
			QT_LOG_WARNING("Distance joint: neither end can move (the world, kinematic rigidbodies or pinned particles), so the joint has no effect");
#endif
	}

	void PhysicsWorld::WarnIfStaticShapeOnDynamicBody(const OwnerHandle owner, const ShapeHandle shape, const bool isTrigger) const
	{
#ifdef QT_ENABLE_DIAGNOSTICS
		if (owner.GetOwnerType() != OwnerType::Rigidbody || isTrigger)
			return;

		const ShapeType type = shape.GetShapeType();
		if (type != ShapeType::TriangleMesh && type != ShapeType::HeightField)
			return;

		const RigidbodyHandle body(owner.GetOwnerHandle());
		if (BodyExists(body) && rigidbodies.GetInternalBodyState(body).invMass != 0.0f)
			QT_LOG_WARNING("Collider on dynamic rigidbody %d: %s shapes have no volume, so they add no mass or inertia to the body. They're meant for static and kinematic bodies",
				(int)body, type == ShapeType::TriangleMesh ? "Triangle mesh" : "Height field");
#endif
	}

	void PhysicsWorld::ErrorIfInUse(const ShapeHandle shape) const
	{
#ifdef QT_ENABLE_DIAGNOSTICS
		const uint32_t users = shapes.GetUserCount(shape);

		static const char* const kNames[] = { "sphere", "box", "capsule", "convex hull", "triangle mesh", "height field", "softbody particles", "softbody segments", "softbody triangles" };
		static_assert(sizeof(kNames) / sizeof(kNames[0]) == (size_t)ShapeType::Count, "A name for each shape type");

		if (users > 0)
			QT_LOG_ERROR("Can't remove a %s shape (index %d): %u collider(s) still use it. Remove the colliders first",
				shape.GetShapeTypeIndex() < (int)ShapeType::Count ? kNames[shape.GetShapeTypeIndex()] : "unknown", shape.GetIndex(), users);
#endif
	}

	void PhysicsWorld::ErrorIfInUse(const SurfaceMaterialHandle material) const
	{
#ifdef QT_ENABLE_DIAGNOSTICS
		int users = 0;
		for (const Collider& col : colliders.colliders)
			if (col.shape.IsValid() && col.surfaceMaterial == material)
				users++;

		if (users > 0)
			QT_LOG_ERROR("Removing surface material %d that %d collider(s) still use: they'll refer to a freed or reused material. Change their material first",
				(int)material, users);
#endif
	}
}
