#include "qtpch.h"
#include "ForceFieldEvaluation.h"

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>
#include <Quanta/Forces/FluidForce.h>

#include <algorithm>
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

			float ratio;   // 0 at the centre, 1 at the edge
			switch (region.type)
			{
			case FieldRegion::Type::Sphere:
				ratio = (point - region.pose.position).Length() / region.radius;
				break;
			case FieldRegion::Type::Box:
			{
				const Vector3 local = region.pose.rotation.Conjugate().Rotate(point - region.pose.position);
				ratio = std::max({ std::abs(local.x) / region.halfExtents.x, std::abs(local.y) / region.halfExtents.y, std::abs(local.z) / region.halfExtents.z });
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
				return field.region.pose.rotation.Rotate(effect.vector);

			const Vector3 offset = point - field.region.pose.position;
			const float length = offset.Length();
			return length > 1e-6f ? (effect.strength / length) * offset : Vector3::Zero();
		}

		// Rigid bodies are inside by their centre of mass.
		void ApplyToRigidbody(PhysicsWorld& world, const ForceFieldDescription& field, RigidbodyHandle handle)
		{
			const RigidbodyState& state = world.rigidbodies.GetInternalBodyState(handle);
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
		void ApplyToSoftbody(PhysicsWorld& world, const ForceFieldDescription& field, SoftbodyHandle handle)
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

		void GatherRigidbodyGravity(PhysicsWorld& world, const ForceFieldDescription& field, RigidbodyHandle handle, RigidGravity& sums)
		{
			const RigidbodyState& state = world.rigidbodies.GetInternalBodyState(handle);
			if (state.invMass == 0.0f)
				return;

			const float scale = Scale(field, state.position);
			if (scale > 0.0f)
				sums[handle].Add(field.effect.priority, scale * Push(field, state.position));
		}

		void GatherSoftbodyGravity(PhysicsWorld& world, const ForceFieldDescription& field, SoftbodyHandle handle, SoftGravity& sums)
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
		void ApplyGravity(PhysicsWorld& world, const RigidGravity& rigid, const SoftGravity& soft)
		{
			const Vector3& worldGravity = world.GetWorldOptions().gravity;

			for (const auto& [handle, sum] : rigid)
			{
				const RigidbodyState& state = world.rigidbodies.GetInternalBodyState(RigidbodyHandle(handle));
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

		// Colliders are inside by the centre of their bounds.
		void ApplyFluid(PhysicsWorld& world, const ForceFieldDescription& field, ColliderHandle collider)
		{
			const Collider& col = world.colliders.GetInternalCollider(collider);
			const Vector3 center = world.broadPhase.GetBounds(col.broadPhaseProxy).Center();

			const float scale = Scale(field, center);
			if (scale <= 0.0f)
				return;

			FluidFlow flow = field.effect.flow;
			flow.velocity = scale * field.region.pose.rotation.Rotate(flow.velocity);
			ApplyFluidForce(world, collider, flow, false);
		}
	}

	void ApplyForceFields(PhysicsWorld& world)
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
					if (col.GetIsTrigger() || !field.layerMask.CheckLayer(col.GetLayer()))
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
}