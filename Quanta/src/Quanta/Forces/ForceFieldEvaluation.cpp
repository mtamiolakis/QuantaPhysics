#include "qtpch.h"
#include "ForceFieldEvaluation.h"

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>
#include <Quanta/Forces/FluidForce.h>
#include <Quanta/Forces/SubmergedVolume.h>
#include <Quanta/Shapes/ShapeCollection.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <unordered_map>

namespace Quanta
{
	namespace
	{
		using Math::Vector3;

		bool IsAcceleration(const FieldEffect& effect)
		{
			return effect.type != FieldEffect::Type::Force && effect.type != FieldEffect::Type::RadialForce;
		}

		bool IsDirectional(const FieldEffect& effect)
		{
			return effect.type == FieldEffect::Type::Force || effect.type == FieldEffect::Type::Acceleration || effect.type == FieldEffect::Type::Gravity;
		}

		bool IsGravity(const FieldEffect& effect)
		{
			return effect.type == FieldEffect::Type::Gravity || effect.type == FieldEffect::Type::RadialGravity;
		}

		bool IsFluid(const FieldEffect& effect)
		{
			return effect.type == FieldEffect::Type::Fluid;
		}

		// The field's strength at 'point': 0 outside, up to 1 inside.
		float Scale(const ForceFieldDescription& field, const Vector3& point)
		{
			const FieldRegion& region = field.region;

			float ratio;   // 0 at the center, 1 at the edge
			switch (region.GetType())
			{
			case FieldRegion::Type::Sphere:
				ratio = (point - region.GetPose().position).Length() / region.GetRadius();
				break;
			case FieldRegion::Type::Box:
			{
				const Vector3 halfExtents = 0.5f * region.GetExtents();
				const Vector3 local = region.GetPose().rotation.Conjugate().Rotate(point - region.GetPose().position);
				ratio = std::max({ std::abs(local.x) / halfExtents.x, std::abs(local.y) / halfExtents.y, std::abs(local.z) / halfExtents.z });
				break;
			}
			default:
				return 1.0f;
			}

			if (ratio > 1.0f)
				return 0.0f;

			return field.falloff == FieldFalloff::Linear ? 1.0f - ratio : 1.0f;
		}

		// The effect at 'point', at full strength: N for forces, m/s^2 for accelerations.
		Vector3 Push(const ForceFieldDescription& field, const Vector3& point)
		{
			const FieldEffect& effect = field.effect;
			if (IsDirectional(effect))
				return field.region.GetPose().rotation.Rotate(effect.vector);

			const Vector3 offset = point - field.region.GetPose().position;
			const float length = offset.Length();
			return length > 1e-6f ? (effect.strength / length) * offset : Vector3::Zero();
		}

	}

	// Friend of PhysicsWorld: the field passes read its collections.
	class ForceFieldEvaluator
	{
	public:
		// Rigid bodies are inside by their center of mass.
		static void ApplyToRigidbody(PhysicsWorld& world, const ForceFieldDescription& field, RigidbodyHandle handle)
		{
			const RigidbodyState& state = world.rigidbodies.GetInternalState(handle);
			if (state.invMass == 0.0f)
				return;

			const float scale = Scale(field, state.position);
			if (scale <= 0.0f)
				return;

			Vector3 force = scale * Push(field, state.position);
			if (IsAcceleration(field.effect))
				force = force * (1.0f / state.invMass);

			RigidbodyRef(handle, &world).ApplyForce(force, false);
		}

		// Softbodies are inside per particle. A force is shared by mass, like SoftbodyRef::ApplyForce: a body fully inside gets all of it.
		static void ApplyToSoftbody(PhysicsWorld& world, const ForceFieldDescription& field, SoftbodyHandle handle)
		{
			Softbody& body = world.softbodies.GetInternalSoftbody(handle);

			float perMass = 1.0f;
			if (!IsAcceleration(field.effect))
			{
				const float mass = body.ComputeFreeMass();
				if (mass <= 0.0f)
					return;

				perMass = 1.0f / mass;
			}

			for (uint32_t p = 0; p < (uint32_t)body.particles.size(); p++)
			{
				const float invMass = body.particles[p].invMass;
				if (invMass == 0.0f)
					continue;

				const Vector3& position = body.particles[p].pos;
				const float scale = Scale(field, position);
				if (scale > 0.0f)
					body.AddParticleForce(p, (scale * perMass / invMass) * Push(field, position));
			}
		}
	
		// --- Gravity Fields ---

		// The gravity fields covering a body or particle: the highest priority wins, equal ones add up.
		struct GravitySum
		{
			bool covered = false;
			int priority = 0;
			Vector3 gravity = Vector3::Zero();

			void Add(int fieldPriority, const Vector3& fieldGravity)
			{
				if (!covered || fieldPriority > priority)
				{
					covered = true;
					priority = fieldPriority;
					gravity = fieldGravity;
				}
				else if (fieldPriority == priority)
					gravity = gravity + fieldGravity;
			}
		};

		using RigidGravity = std::unordered_map<int, GravitySum>;
		using SoftGravity = std::unordered_map<int, std::vector<GravitySum>>;   // Per particle

		static void GatherRigidbodyGravity(PhysicsWorld& world, const ForceFieldDescription& field, RigidbodyHandle handle, RigidGravity& sums)
		{
			const RigidbodyState& state = world.rigidbodies.GetInternalState(handle);
			if (state.invMass == 0.0f)
				return;

			const float scale = Scale(field, state.position);
			if (scale > 0.0f)
				sums[handle].Add(field.effect.priority, scale * Push(field, state.position));
		}

		static void GatherSoftbodyGravity(PhysicsWorld& world, const ForceFieldDescription& field, SoftbodyHandle handle, SoftGravity& sums)
		{
			const Softbody& body = world.softbodies.GetInternalSoftbody(handle);

			std::vector<GravitySum>& particles = sums[handle];
			particles.resize(body.particles.size());

			for (uint32_t p = 0; p < (uint32_t)body.particles.size(); p++)
			{
				if (body.particles[p].invMass == 0.0f)
					continue;

				const Vector3& position = body.particles[p].pos;
				const float scale = Scale(field, position);
				if (scale > 0.0f)
					particles[p].Add(field.effect.priority, scale * Push(field, position));
			}
		}

		// Swaps world gravity for the field's: the solver still adds gravityScale * world gravity.
		static void ApplyGravity(PhysicsWorld& world, const RigidGravity& rigid, const SoftGravity& soft)
		{
			const Vector3& worldGravity = world.GetWorldOptions().gravity;

			for (const auto& [handle, sum] : rigid)
			{
				const RigidbodyState& state = world.rigidbodies.GetInternalState(RigidbodyHandle(handle));
				const Vector3 force = (state.gravityScale / state.invMass) * (sum.gravity - worldGravity);
				RigidbodyRef(RigidbodyHandle(handle), &world).ApplyForce(force, false);
			}

			for (const auto& [handle, particles] : soft)
			{
				Softbody& body = world.softbodies.GetInternalSoftbody(SoftbodyHandle(handle));
				for (uint32_t p = 0; p < (uint32_t)particles.size(); p++)
				{
					if (particles[p].covered)
						body.AddParticleForce(p, (body.gravityScale / body.particles[p].invMass) * (particles[p].gravity - worldGravity));
				}
			}
		}

		// --- Fluid Fields ---

		// Box regions have a surface: their top face. Other regions are full of the fluid.
		static bool GetSurface(const FieldRegion& region, Vector3& point, Vector3& normal)
		{
			if (region.GetType() != FieldRegion::Type::Box)
				return false;

			normal = region.GetPose().rotation.Rotate(Vector3(0.0f, 1.0f, 0.0f));
			point = region.GetPose().position + 0.5f * region.GetExtents().y * normal;
			return true;
		}

		// The pressure over the tip of a triangle at corner i, cut where the depth is 0. A third goes to each of the tip's corners:
		// the corner itself, and two cut points, each shared by its edge's ends.
		static void AddTip(const uint32_t p[3], const float depth[3], int i, const Vector3& areaVector, float sign, float weight, std::vector<Vector3>& forces)
		{
			const int j = (i + 1) % 3;
			const int k = (i + 2) % 3;
			const float tj = depth[i] / (depth[i] - depth[j]);
			const float tk = depth[i] / (depth[i] - depth[k]);

			const Vector3 third = (-sign * weight * depth[i] * tj * tk / 9.0f) * areaVector;
			forces[p[i]] += (3.0f - tj - tk) * third;
			forces[p[j]] += tj * third;
			forces[p[k]] += tk * third;
		}

		// Pressure (rho |g| depth) pushes in against the triangle's outward area vector. It's linear, so a third goes to each corner.
		// Cut at the surface, only the wet part counts.
		static void AddPressure(const uint32_t p[3], const float depth[3], const Vector3& areaVector, bool cut, float weight, std::vector<Vector3>& forces)
		{
			int wetCount = 0, wet = 0, dry = 0;
			for (int i = 0; i < 3; i++)
			{
				if (depth[i] > 0.0f)
				{
					wetCount++;
					wet = i;
				}
				else
					dry = i;
			}

			if (cut && wetCount == 1)
			{
				AddTip(p, depth, wet, areaVector, 1.0f, weight, forces);
				return;
			}

			if (cut && wetCount == 0)
				return;

			const Vector3 third = (-weight * (depth[0] + depth[1] + depth[2]) / 9.0f) * areaVector;
			forces[p[0]] += third;
			forces[p[1]] += third;
			forces[p[2]] += third;

			// Less the dry tip, where the depth is negative.
			if (cut && wetCount == 2)
				AddTip(p, depth, dry, areaVector, -1.0f, weight, forces);
		}

		// Over a closed surface the pressure adds up to Archimedes' buoyancy, turning included. Returns the enclosed volume.
		// Two-sided surfaces (cloth) have no inside: the pressure on both sides cancels.
		static float AddBuoyancy(const SoftbodyTrianglesShape& shape, const Softbody& body, const Vector3& top, const Vector3& up, bool cut, float weight, std::vector<Vector3>& forces)
		{
			if (shape.IsDoubleSided())
				return 0.0f;

			float volume = 0.0f;
			for (uint32_t t = 0; t < shape.TriangleCount(); t++)
			{
				uint32_t v0, v1, v2;
				shape.TriangleCorners(t, v0, v1, v2);
				const uint32_t p[3] = { shape.PointSoftbodyParticle(v0), shape.PointSoftbodyParticle(v1), shape.PointSoftbodyParticle(v2) };

				const Vector3& a = body.particles[p[0]].pos;
				const Vector3& b = body.particles[p[1]].pos;
				const Vector3& c = body.particles[p[2]].pos;
				volume += Vector3::Dot(a, Vector3::Cross(b, c)) / 6.0f;   // Signed: the surface's volume, by the divergence theorem

				const float depth[3] = { -Vector3::Dot(a - top, up), -Vector3::Dot(b - top, up), -Vector3::Dot(c - top, up) };
				// Only the vertical part: the sideways pushes cancel overall and would just squeeze a soft body.
				const Vector3 areaVector = 0.5f * Vector3::Cross(b - a, c - a);
				AddPressure(p, depth, Vector3::Dot(areaVector, up) * up, cut, weight, forces);
			}

			// Wound inwards, every push pointed out.
			if (volume < 0.0f)
			{
				for (Vector3& force : forces)
					force = -force;
				volume = -volume;
			}

			return volume;
		}

		// A sphere of the shape's radius at every point. For ropes, a sphere at each segment's end, for now.
		template <typename PointShape>
		static float AddPointBuoyancy(const PointShape& shape, const Softbody& body, const Vector3& top, const Vector3& up, bool cut, float weight, std::vector<Vector3>& forces)
		{
			const float radius = shape.GetRadius();
			const float sphereVolume = (4.0f / 3.0f) * Math::kPi * radius * radius * radius;

			for (uint32_t i = 0; i < shape.PointCount(); i++)
			{
				const uint32_t p = shape.PointSoftbodyParticle(i);
				const float wet = cut ? ComputeSubmergedSphere(radius, body.particles[p].pos, top, up).volume : sphereVolume;
				forces[p] += (weight * wet) * up;
			}

			return shape.PointCount() * sphereVolume;
		}

		static float AddBuoyancy(const SoftbodyParticlesShape& shape, const Softbody& body, const Vector3& top, const Vector3& up, bool cut, float weight, std::vector<Vector3>& forces)
		{
			return AddPointBuoyancy(shape, body, top, up, cut, weight, forces);
		}

		static float AddBuoyancy(const SoftbodySegmentsShape& shape, const Softbody& body, const Vector3& top, const Vector3& up, bool cut, float weight, std::vector<Vector3>& forces)
		{
			return AddPointBuoyancy(shape, body, top, up, cut, weight, forces);
		}

		// Colliders are inside if any part of their bounds is: measured at the bounds' point nearest the region's center.
		static void ApplyFluid(PhysicsWorld& world, const ForceFieldDescription& field, ColliderHandle collider)
		{
			const Collider& col = world.colliders.GetInternalCollider(collider);
			const Math::Bounds bounds = world.broadPhase.GetBounds(col.broadPhaseProxy);
			const Vector3& c = field.region.GetPose().position;
			const Vector3 nearest(std::clamp(c.x, bounds.min.x, bounds.max.x), std::clamp(c.y, bounds.min.y, bounds.max.y), std::clamp(c.z, bounds.min.z, bounds.max.z));

			const float scale = Scale(field, nearest);
			if (scale <= 0.0f)
				return;

			FluidFlow flow = field.effect.flow;
			flow.velocity = scale * field.region.GetPose().rotation.Rotate(flow.velocity);

			Vector3 surfacePoint, surfaceNormal;
			const bool hasSurface = GetSurface(field.region, surfacePoint, surfaceNormal);

			if (field.effect.buoyancy && col.owner.GetOwnerType() == OwnerType::Rigidbody && ShapeCollection::GetCategory(col.shape.GetShapeType()) == ShapeCategory::Convex)
			{
				const RigidbodyHandle body(col.owner.GetOwnerHandle());
				const RigidbodyState& state = world.rigidbodies.GetInternalState(body);
				if (state.invMass == 0.0f)
					return;

				const Math::Pose& pose = world.colliders.GetInternalColliderWorldPose(collider);

				const SubmergedVolume wet = hasSurface
					? ComputeSubmergedVolume(world.shapes, col.shape, pose, surfacePoint, surfaceNormal)
					: ComputeFullVolume(world.shapes, col.shape, pose);

				if (wet.volume <= 0.0f)
					return;

				// Archimedes: the weight of the fluid it displaces, at the displaced fluid's center.
				const Vector3 gravity = state.gravityScale * world.GetWorldOptions().gravity;
				Vector3 buoyancy = (-flow.density * wet.volume) * gravity;

				// At the surface it's a stiff spring: k = rho |g| A, with A the area at the waterline.
				// Taken at the end of the step (backward Euler), so it can't overshoot and throw light bodies out.
				if (hasSurface && wet.fraction < 1.0f)
				{
					// The area at the waterline, dV/dh: the submerged volume again with the surface 1 mm higher.
					constexpr float kRise = 1e-3f;
					const float area = (ComputeSubmergedVolume(world.shapes, col.shape, pose, surfacePoint + kRise * surfaceNormal, surfaceNormal).volume - wet.volume) / kRise;
					const float k = flow.density * gravity.Length() * area;

					const float m = 1.0f / state.invMass;
					const float h = world.lastTimeStep;
					const RigidbodyVelocity& velocity = world.rigidbodies.GetInternalVelocity(body);
					const Vector3 pointVelocity = velocity.linearVel + Vector3::Cross(velocity.angularVel, wet.center - state.position);

					const float lift = Vector3::Dot(buoyancy, surfaceNormal);
					const float rising = (Vector3::Dot(pointVelocity, surfaceNormal) + h * (lift / m + Vector3::Dot(gravity, surfaceNormal))) / (1.0f + k * h * h / m);
					buoyancy = buoyancy + (std::max(lift - k * h * rising, 0.0f) - lift) * surfaceNormal;

					// Tipped, the center of buoyancy moves under the low side: an angular spring of k = rho |g| A^2 / 12 (a square
					// waterline), about the axes lying in the surface. Damped at the end of the step too, so the body doesn't rock.
					const float kTip = flow.density * gravity.Length() * area * area / 12.0f;

					const Vector3 spin = velocity.angularVel - Vector3::Dot(velocity.angularVel, surfaceNormal) * surfaceNormal;
					const float spinSpeed = spin.Length();
					if (spinSpeed > 1e-6f)
					{
						const Vector3 axis = spin * (1.0f / spinSpeed);
						const Vector3 localAxis = state.rotation.Conjugate().Rotate(axis);
						const float invInertia = Vector3::Dot(localAxis, localAxis * state.invInertia);

						const float tip = Vector3::Dot(Vector3::Cross(wet.center - state.position, buoyancy), axis);
						const float predicted = (spinSpeed + h * invInertia * tip) / (1.0f + kTip * h * h * invInertia);
						RigidbodyRef(body, &world).ApplyTorque((-kTip * h * predicted) * axis, false);
					}
				}

				RigidbodyRef(body, &world).ApplyForceAtPoint(buoyancy, wet.center, false);

				// Spin dies down at angularDrag per second, by the wet part: linear in the spin, so it also stops the small swings the
				// face drag (quadratic) can't. Taken at the end of the step, so it never reverses the spin.
				const float rate = flow.angularDrag * wet.fraction;
				if (rate > 0.0f)
				{
					const Vector3 localSpin = state.rotation.Conjugate().Rotate(world.rigidbodies.GetInternalVelocity(body).angularVel);
					const Vector3 localMomentum(
						state.invInertia.x > 0.0f ? localSpin.x / state.invInertia.x : 0.0f,
						state.invInertia.y > 0.0f ? localSpin.y / state.invInertia.y : 0.0f,
						state.invInertia.z > 0.0f ? localSpin.z / state.invInertia.z : 0.0f);

					// I * delta-omega / h, with delta-omega = -omega * rate h / (1 + rate h).
					const Vector3 torque = (-rate / (1.0f + rate * world.lastTimeStep)) * state.rotation.Rotate(localMomentum);
					RigidbodyRef(body, &world).ApplyTorque(torque, false);
				}

				// Drag and lift only on the wet part.
				flow.density *= wet.fraction;
			}
			else if (field.effect.buoyancy && col.owner.GetOwnerType() == OwnerType::Softbody)
			{
				const SoftbodyHandle handle(col.owner.GetOwnerHandle());
				Softbody& body = world.softbodies.GetInternalSoftbody(handle);

				const Vector3 gravity = body.gravityScale * world.GetWorldOptions().gravity;
				const float weight = flow.density * gravity.Length();   // Pressure per metre of depth
				if (weight > 0.0f)
				{
					// Fully under (or without a surface), depth is measured from the body's center: a closed surface ignores pressure
					// that's the same all round, so the net push is unchanged without the squeeze of the water above it.
					Vector3 center = Vector3::Zero();
					float highest = -FLT_MAX, lowest = FLT_MAX;
					for (const auto& particle : body.particles)
					{
						center += particle.pos;
						if (hasSurface)
						{
							const float above = Vector3::Dot(particle.pos - surfacePoint, surfaceNormal);
							highest = std::max(highest, above);
							lowest = std::min(lowest, above);
						}
					}
					center = center * (1.0f / (float)body.particles.size());

					const bool cut = hasSurface && highest > 0.0f;
					const Vector3 up = hasSurface ? surfaceNormal : gravity * (-1.0f / gravity.Length());
					const Vector3 reference = cut ? surfacePoint : center;

					static thread_local std::vector<Vector3> forces;
					forces.assign(body.particles.size(), Vector3::Zero());

					float volume = 0.0f;
					world.shapes.VisitDynamic(col.shape, [&](const auto& shape) { volume = AddBuoyancy(shape, body, reference, up, cut, weight, forces); });

					Vector3 total = Vector3::Zero();
					for (const Vector3& force : forces)
						total += force;

					const float wetVolume = cut ? std::clamp(Vector3::Dot(total, up) / weight, 0.0f, volume) : volume;

					// At the surface, the same end-of-step heave as rigid bodies, for the body as a whole. It scales the buoyancy where it
					// acts, so a light body isn't pushed up at the bottom and pulled down everywhere else.
					float share = 1.0f;
					if (cut && wetVolume > 0.0f && wetVolume < volume)
					{
						float mass = 0.0f;
						Vector3 momentum = Vector3::Zero();
						for (uint32_t p = 0; p < (uint32_t)body.particles.size(); p++)
						{
							if (body.particles[p].invMass == 0.0f)
								continue;

							const float particleMass = 1.0f / body.particles[p].invMass;
							mass += particleMass;
							momentum += particleMass * body.vel[p];
						}

						if (mass > 0.0f)
						{
							const float k = weight * volume / std::max(highest - lowest, 1e-3f);
							const float h = world.lastTimeStep;
							const float lift = weight * wetVolume;
							const float rising = (Vector3::Dot(momentum, up) / mass + h * (lift / mass + Vector3::Dot(gravity, up))) / (1.0f + k * h * h / mass);
							share = std::max(lift - k * h * rising, 0.0f) / lift;
						}
					}

					for (uint32_t p = 0; p < (uint32_t)forces.size(); p++)
					{
						if (forces[p].LengthSqr() > 0.0f)
							body.AddParticleForce(p, share * forces[p]);
					}

					// Drag and lift only on the wet part. Cloth has no volume and keeps all of it.
					if (cut && volume > 0.0f)
						flow.density *= wetVolume / volume;
				}
			}

			ApplyFluidForce(world, collider, flow, false);
		}

		static void Run(PhysicsWorld& world);
	};

	void ForceFieldEvaluator::Run(PhysicsWorld& world)
	{
		const std::vector<ForceFieldDescription>& fields = world.forceFields.GetFields();
		if (fields.empty())
			return;

		// TODO: Split the bodies across workers if we detect spikes in the profiler.
		std::vector<int> rigid;
		std::vector<int> soft;
		std::vector<ColliderHandle> fluidColliders;
		RigidGravity rigidGravity;
		SoftGravity softGravity;

		for (const ForceFieldDescription& field : fields)
		{
			rigid.clear();
			soft.clear();
			fluidColliders.clear();

			const bool fluid = IsFluid(field.effect);

			// Awake colliders only: sleeping bodies stay asleep until the field changes.
			world.broadPhase.QueryActive(field.region.ComputeBounds(), [&](const ColliderHandle handle)
				{
					const Collider& col = world.colliders.GetInternalCollider(handle);
					if (col.IsTrigger() || !field.layerMask.Contains(col.GetLayer()))
						return true;

					if (fluid)
						fluidColliders.push_back(handle);
					else if (col.owner.GetOwnerType() == OwnerType::Rigidbody)
						rigid.push_back(col.owner.GetOwnerHandle());
					else if (col.owner.GetOwnerType() == OwnerType::Softbody)
						soft.push_back(col.owner.GetOwnerHandle());

					return true;
				});

			if (fluid)
			{
				for (const ColliderHandle collider : fluidColliders)
					ApplyFluid(world, field, collider);

				continue;
			}

			// A body with several colliders is pushed once.
			std::sort(rigid.begin(), rigid.end());
			rigid.erase(std::unique(rigid.begin(), rigid.end()), rigid.end());
			std::sort(soft.begin(), soft.end());
			soft.erase(std::unique(soft.begin(), soft.end()), soft.end());

			if (IsGravity(field.effect))
			{
				for (const int body : rigid)
					GatherRigidbodyGravity(world, field, RigidbodyHandle(body), rigidGravity);

				for (const int body : soft)
					GatherSoftbodyGravity(world, field, SoftbodyHandle(body), softGravity);

				continue;
			}

			for (const int body : rigid)
				ApplyToRigidbody(world, field, RigidbodyHandle(body));

			for (const int body : soft)
				ApplyToSoftbody(world, field, SoftbodyHandle(body));
		}

		ApplyGravity(world, rigidGravity, softGravity);
	}

	void ApplyForceFields(PhysicsWorld& world)
	{
		ForceFieldEvaluator::Run(world);
	}
}