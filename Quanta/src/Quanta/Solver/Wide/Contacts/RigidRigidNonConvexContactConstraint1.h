#pragma once

#include <Quanta/Solver/Wide/ContactConstraintBundle.h>
#include <Quanta/Solver/Wide/Contacts/ContactConstraintSolve.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/Simd/Wide.h>

namespace Quanta
{
	// A convex - non-convex rigid contact with 1 point.
	struct RigidRigidNonConvexContactConstraint1 {};

	template <>
	struct SolverConstraintTraits<RigidRigidNonConvexContactConstraint1>
	{
		using Source = RigidRigidNonConvexContactConstraint;

		static constexpr bool kIsContact = true;
		static constexpr bool kSolvesVelocity = true;
		static constexpr bool kHasReaction = false;
		static constexpr uint32_t kWorkPerConstraint = 4;   // Relative solve cost, for splitting a colour across workers

		template <int W>
		using Bundle = ContactConstraintBundle<SolverConstraintTraits, W>;

		template <int W>
		struct Data
		{
			ContactConstraintPointLanes<W> point;
			Vector3Lanes<W> normal;
			int32_t triangle[W];
			QuaternionLanes<W> rotationA;   // At detection. Identity for a static side
			QuaternionLanes<W> rotationB;
			ContactMaterialLanes<W> material;
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const RigidRigidNonConvexContactConstraint& contact)
		{
			QT_ASSERT(contact.pointCount == 1, "Not a 1 point contact");

			data.point.Set(lane, contact.points[0]);
			data.normal.Set(lane, contact.points[0].normal);
			data.triangle[lane] = (int32_t)contact.points[0].triangle;
			data.rotationA.Set(lane, contact.ownerA.GetOwnerType() == OwnerType::Rigidbody ? contact.rotationA : Math::Quaternion::Identity());
			data.rotationB.Set(lane, contact.ownerB.GetOwnerType() == OwnerType::Rigidbody ? contact.rotationB : Math::Quaternion::Identity());
			data.material.Set(lane, contact.material);
		}

		// The owners are kept by the bundle.
		template <int W>
		static RigidRigidNonConvexContactConstraint Get(const Data<W>& data, const int lane)
		{
			RigidRigidNonConvexContactConstraint contact = {};
			contact.pointCount = 1;
			data.point.Get(lane, contact.points[0]);
			contact.points[0].normal = data.normal.Get(lane);
			contact.points[0].triangle = (uint32_t)data.triangle[lane];
			contact.rotationA = data.rotationA.Get(lane);
			contact.rotationB = data.rotationB.Get(lane);
			contact.material = data.material.Get(lane);
			return contact;
		}

		template <int W>
		static void Copy(Data<W>& data, const int lane, const Data<W>& from, const int fromLane)
		{
			const RigidRigidNonConvexContactConstraint contact = Get(from, fromLane);

			data.point.Set(lane, contact.points[0]);
			data.normal.Set(lane, contact.points[0].normal);
			data.triangle[lane] = (int32_t)contact.points[0].triangle;
			data.rotationA.Set(lane, contact.rotationA);
			data.rotationB.Set(lane, contact.rotationB);
			data.material.Set(lane, contact.material);
		}

		template <int W>
		static void Pad(Data<W>& data, const int lane)
		{
			data.point.Pad(lane);
			data.normal.Set(lane, Math::Vector3(0.0f, 1.0f, 0.0f));
			data.triangle[lane] = 0;
			data.rotationA.Set(lane, Math::Quaternion::Identity());
			data.rotationB.Set(lane, Math::Quaternion::Identity());
			data.material.Pad(lane);
		}

		// Whether any point pushed during this step. Clears that for the next step.
		template <int W>
		static bool ConsumeSolved(Data<W>& data, const int lane)
		{
			const bool solved = data.point.solved[lane] != 0.0f;
			data.point.solved[lane] = 0.0f;
			return solved;
		}

		static bool Enabled(const PhysicsWorldOptions&) { return true; }

		template <typename F>
		static void Solve(Bundle<Simd::kLanes<F>>& bundle, const SolverContext&)
		{
			using namespace ContactConstraintSolve;
			using Ops = Simd::WideOps<F>;
			using Vector = Simd::Vector3Wide<F>;

			Data<Simd::kLanes<F>>& data = bundle.data;

			RigidbodyWide<F> a = GatherRigidbodies<F>(bundle.bodiesA);
			RigidbodyWide<F> b = GatherRigidbodies<F>(bundle.bodiesB);

			const Vector n = Load<F>(data.normal);
			const Vector turnA = TurnSince(a, Load<F>(data.rotationA));
			const Vector turnB = TurnSince(b, Load<F>(data.rotationB));

			SolveNormal<F>(data.point, n, turnA, turnB, a, b);

			// ---- Friction, at the point ----
			const F zero = Ops::Zero();
			const F one = Ops::Splat(1.0f);
			const F lambdaN = Ops::Load(data.point.lambda);
			const auto touching = Simd::Greater(lambdaN, zero);

			if (Simd::Any(touching))
			{
				const Vector anchorA = a.position + Simd::Rotate(a.rotation, Load<F>(data.point.anchorA));
				const Vector anchorB = b.position + Simd::Rotate(b.rotation, Load<F>(data.point.anchorB));

				// Along the surface only: how far A slid over B since anchoring.
				const Vector gap = anchorA - anchorB;
				const Vector gapTangent = gap - n * Simd::Dot(gap, n);
				const F gapLength = Simd::Length(gapTangent);

				const auto hasGap = Simd::And(touching, Simd::GreaterEqual(gapLength, Ops::Splat(1e-7f)));
				const Vector t = gapTangent * (one / Simd::Select(hasGap, gapLength, one));

				const Arm<F> armA = LinearArm(a, anchorA - a.position, t);
				const Arm<F> armB = LinearArm(b, anchorB - b.position, t);
				const F w = armA.w + armB.w;

				const auto movable = Simd::And(hasGap, Simd::GreaterEqual(w, Ops::Splat(1e-12f)));
				const F closing = gapLength / Simd::Select(movable, w, one);
				const F maxLambda = Ops::Load(data.material.staticFriction) * lambdaN;

				// Stick: pull the points back together.
				const auto stick = Simd::And(movable, Simd::Less(closing, maxLambda));
				const F lambda = Simd::Select(stick, -closing, zero);
				ApplyArm(a, armA, t, lambda, stick);
				ApplyArm(b, armB, t, -lambda, stick);

				// Slip: B's anchor moves under A's, so the next substep measures only its own slide.
				const auto slip = Simd::AndNot(movable, stick);
				if (Simd::Any(slip))
				{
					const Vector moved = Simd::Rotate(Simd::Conjugate(b.rotation), anchorB + gapTangent - b.position);
					Store<F>(Simd::Select(slip, moved, Load<F>(data.point.anchorB)), data.point.anchorB);
				}
			}

			ScatterRigidbodies<F>(bundle.bodiesA, a, bundle.count);
			ScatterRigidbodies<F>(bundle.bodiesB, b, bundle.count);
		}

		template <typename F>
		static void SolveVelocity(Bundle<Simd::kLanes<F>>& bundle, const SolverContext& context)
		{
			using namespace ContactConstraintSolve;
			using Ops = Simd::WideOps<F>;

			Data<Simd::kLanes<F>>& data = bundle.data;

			// Contacts that didn't push this substep do nothing here.
			if (!AnyTouching<F>(data.point))
				return;

			RigidbodyVelocityWide<F> a = GatherRigidbodyVelocities<F>(bundle.bodiesA, context);
			RigidbodyVelocityWide<F> b = GatherRigidbodyVelocities<F>(bundle.bodiesB, context);
			const F invH = Ops::Splat(1.0f / context.h);
			const F restingSpeed = Ops::Splat(context.restingSpeed);
			RollingSum<F> rolling = RollingSum<F>::Zero();

			SolveVelocityPoint<F>(data.point, Load<F>(data.normal), data.material, a, b, invH, restingSpeed, rolling);

			SolveRolling<F>(rolling, data.material, a, b, invH);

			ScatterRigidbodyVelocities<F>(a, bundle.count);
			ScatterRigidbodyVelocities<F>(b, bundle.count);
		}
	};
}