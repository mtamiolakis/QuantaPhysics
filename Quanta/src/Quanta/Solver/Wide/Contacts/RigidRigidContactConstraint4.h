#pragma once

#include <Quanta/Solver/Wide/ContactConstraintBundle.h>
#include <Quanta/Solver/Wide/Contacts/ContactConstraintSolve.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/Simd/Wide.h>

namespace Quanta
{
	// A convex - convex rigid contact with 4 points.
	struct RigidRigidContactConstraint4 {};

	template <>
	struct SolverConstraintTraits<RigidRigidContactConstraint4>
	{
		using Source = RigidRigidContactConstraint;

		static constexpr int kPoints = 4;
		static constexpr bool kIsContact = true;
		static constexpr bool kSolvesVelocity = true;
		static constexpr bool kHasReaction = false;
		static constexpr uint32_t kWorkPerConstraint = 11;   // Relative solve cost, for splitting a color across workers

		template <int W>
		using Bundle = ContactConstraintBundle<SolverConstraintTraits, W>;

		template <int W>
		struct Data
		{
			ContactConstraintPointLanes<W> points[kPoints];
			Vector3Lanes<W> normal;
			QuaternionLanes<W> rotationA;   // At detection. Identity for a static side
			QuaternionLanes<W> rotationB;
			ContactMaterialLanes<W> material;
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const RigidRigidContactConstraint& contact)
		{
			QT_ASSERT(contact.pointCount == kPoints, "Not a 4 point contact");

			for (int i = 0; i < kPoints; i++)
				data.points[i].Set(lane, contact.points[i]);

			data.normal.Set(lane, contact.normal);
			data.rotationA.Set(lane, contact.ownerA.GetOwnerType() == OwnerType::Rigidbody ? contact.rotationA : Math::Quaternion::Identity());
			data.rotationB.Set(lane, contact.ownerB.GetOwnerType() == OwnerType::Rigidbody ? contact.rotationB : Math::Quaternion::Identity());
			data.material.Set(lane, contact.material);
		}

		// The owners are kept by the bundle.
		template <int W>
		static RigidRigidContactConstraint Get(const Data<W>& data, const int lane)
		{
			RigidRigidContactConstraint contact = {};
			contact.pointCount = kPoints;

			for (int i = 0; i < kPoints; i++)
				data.points[i].Get(lane, contact.points[i]);

			contact.normal = data.normal.Get(lane);
			contact.rotationA = data.rotationA.Get(lane);
			contact.rotationB = data.rotationB.Get(lane);
			contact.material = data.material.Get(lane);
			return contact;
		}

		template <int W>
		static void Copy(Data<W>& data, const int lane, const Data<W>& from, const int fromLane)
		{
			const RigidRigidContactConstraint contact = Get(from, fromLane);

			for (int i = 0; i < kPoints; i++)
				data.points[i].Set(lane, contact.points[i]);

			data.normal.Set(lane, contact.normal);
			data.rotationA.Set(lane, contact.rotationA);
			data.rotationB.Set(lane, contact.rotationB);
			data.material.Set(lane, contact.material);
		}

		template <int W>
		static void Pad(Data<W>& data, const int lane)
		{
			for (int i = 0; i < kPoints; i++)
				data.points[i].Pad(lane);

			data.normal.Set(lane, Math::Vector3(0.0f, 1.0f, 0.0f));
			data.rotationA.Set(lane, Math::Quaternion::Identity());
			data.rotationB.Set(lane, Math::Quaternion::Identity());
			data.material.Pad(lane);
		}

		// Whether any point was solved during the last step.
		template <int W>
		static bool Solved(const Data<W>& data, const int lane)
		{
			for (int i = 0; i < kPoints; i++)
			{
				if (data.points[i].totalLambda[lane] > 0.0f)
					return true;
			}

			return false;
		}

		static bool Enabled(const PhysicsWorldOptions&) { return true; }

		template <typename F>
		static void Solve(Bundle<Simd::kLanes<F>>& bundle, const SolverContext& context)
		{
			using namespace ContactConstraintSolve;
			using Ops = Simd::WideOps<F>;
			using Vector = Simd::Vector3Wide<F>;
			using Mask = typename Ops::Mask;

			Data<Simd::kLanes<F>>& data = bundle.data;

			RigidbodyWide<F> a = GatherRigidbodies<F>(bundle.bodiesA);
			RigidbodyWide<F> b = GatherRigidbodies<F>(bundle.bodiesB);

			const Vector turnA = TurnSince(a, Load<F>(data.rotationA));
			const Vector turnB = TurnSince(b, Load<F>(data.rotationB));
			const Vector n = Load<F>(data.normal);

			// We use a jacobi solve with over-relaxation to solve the 2 contact points together, so that we avoid side to side rocking.
			// 4 points-overconstraint the plane so we use averaging with over-relaxation so that we don't add instabilities, while keeping convergence speed reasonable.
			{
				const F one = Ops::Splat(1.0f);
				NormalPush<F> pushes[kPoints];
				F pushCount = Ops::Zero();

				for (int i = 0; i < kPoints; i++)
				{
					pushes[i] = ComputeNormal<F>(data.points[i], n, turnA, turnB, a, b, context.maxPush);
					pushCount = pushCount + Simd::Select(pushes[i].push, one, Ops::Zero());
				}

				// Over-relaxation with capping the push: Never more than a point's own push.
				const F share = Simd::Min(Ops::Splat(2.0f) / Simd::Max(pushCount, one), one);
				for (int i = 0; i < kPoints; i++)
				{
					const F lambda = pushes[i].lambda * share;
					ApplyArm(a, pushes[i].armA, n, lambda, pushes[i].push);
					ApplyArm(b, pushes[i].armB, n, -lambda, pushes[i].push);
					RecordNormal<F>(data.points[i], Simd::Abs(lambda), context.firstSubstep);
				}
			}

			// ---- Patch friction, at the middle of the touching points ----
			const F zero = Ops::Zero();
			const F one = Ops::Splat(1.0f);

			Vector anchorsA[kPoints], anchorsB[kPoints];
			Mask touching[kPoints];
			Vector centerA = Vector::Zero(), centerB = Vector::Zero();
			F lambdaSum = zero, touchCount = zero;

			for (int i = 0; i < kPoints; i++)
			{
				const F lambdaN = Ops::Load(data.points[i].lambda);
				touching[i] = Simd::Greater(lambdaN, zero);

				anchorsA[i] = a.position + Simd::Rotate(a.rotation, Load<F>(data.points[i].anchorA));
				anchorsB[i] = b.position + Simd::Rotate(b.rotation, Load<F>(data.points[i].anchorB));

				centerA += Simd::Select(touching[i], anchorsA[i], Vector::Zero());
				centerB += Simd::Select(touching[i], anchorsB[i], Vector::Zero());
				lambdaSum = lambdaSum + Simd::Select(touching[i], lambdaN, zero);
				touchCount = touchCount + Simd::Select(touching[i], one, zero);
			}

			const Mask any = Simd::Greater(touchCount, zero);
			if (Simd::Any(any))
			{
				const F invCount = one / Simd::Select(any, touchCount, one);
				centerA = centerA * invCount;
				centerB = centerB * invCount;
				const Mask hasPatch = any;

				// Along the surface only: how far A slid over B since anchoring.
				const Vector gap = centerA - centerB;
				const Vector gapTangent = gap - n * Simd::Dot(gap, n);
				const F gapLength = Simd::Length(gapTangent);
				const F maxLambda = Ops::Load(data.material.staticFriction) * lambdaSum;

				const Mask hasGap = Simd::And(hasPatch, Simd::GreaterEqual(gapLength, Ops::Splat(1e-7f)));
				const Vector t = gapTangent * (one / Simd::Select(hasGap, gapLength, one));

				const Arm<F> armA = LinearArm(a, centerA - a.position, t);
				const Arm<F> armB = LinearArm(b, centerB - b.position, t);
				const F w = armA.w + armB.w;

				const Mask movable = Simd::And(hasGap, Simd::GreaterEqual(w, Ops::Splat(1e-12f)));
				const F closing = gapLength / Simd::Select(movable, w, one);

				// Stick: pull the centers back together.
				const Mask stick = Simd::And(movable, Simd::Less(closing, maxLambda));
				const F lambda = Simd::Select(stick, -closing, zero);
				ApplyArm(a, armA, t, lambda, stick);
				ApplyArm(b, armB, t, -lambda, stick);

				// Slip: every touching point's B anchor moves under A's, so the next substep measures only its own slide.
				const Mask slip = Simd::AndNot(movable, stick);
				if (Simd::Any(slip))
				{
					for (int i = 0; i < kPoints; i++)
					{
						const Vector moved = Simd::Rotate(Simd::Conjugate(b.rotation), anchorsB[i] + gapTangent - b.position);
						Store<F>(Simd::Select(Simd::And(slip, touching[i]), moved, Load<F>(data.points[i].anchorB)), data.points[i].anchorB);
					}
				}

				// Twist: how far A's anchors turned about the normal around their center, relative to B's.
				// Held up to the same budget, at the patch's radius. Not while slipping, and not when nothing can move.
				const Mask immovable = Simd::AndNot(hasGap, movable);
				const Mask twist = Simd::And(Simd::AndNot(Simd::AndNot(hasPatch, slip), immovable), Simd::Greater(touchCount, one));
				if (Simd::Any(twist))
				{
					F cross = zero, radiusSqr = zero;
					for (int i = 0; i < kPoints; i++)
					{
						const Vector dA = anchorsA[i] - centerA;
						const Vector dB = anchorsB[i] - centerB;
						cross = cross + Simd::Select(touching[i], Simd::Dot(n, Simd::Cross(dB, dA)), zero);
						radiusSqr = radiusSqr + Simd::Select(touching[i], Simd::LengthSquared(dB), zero);
					}

					const Mask hasRadius = Simd::And(twist, Simd::Greater(radiusSqr, Ops::Splat(1e-9f)));
					const F angle = cross / Simd::Select(hasRadius, radiusSqr, one);
					const F radius = Simd::Sqrt(radiusSqr * invCount);

					const Vector rotation = n * angle;
					const F size = Simd::Length(rotation);
					const Mask hasAngle = Simd::And(hasRadius, Simd::GreaterEqual(size, Ops::Splat(1e-6f)));
					const Vector axis = rotation * (one / Simd::Select(hasAngle, size, one));

					const Arm<F> twistA = AngularArm(a, axis);
					const Arm<F> twistB = AngularArm(b, axis);
					const F twistW = twistA.w + twistB.w;

					const Mask turn = Simd::And(hasAngle, Simd::GreaterEqual(twistW, Ops::Splat(1e-12f)));
					const F twistLambda = Simd::Select(turn, Simd::Max(-size / Simd::Select(turn, twistW, one), -(maxLambda * radius)), zero);

					ApplyAngularArm(a, twistA, twistLambda, turn);
					ApplyAngularArm(b, twistB, -twistLambda, turn);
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
			bool anyTouching = false;
			for (int i = 0; i < kPoints; i++)
				anyTouching |= AnyTouching<F>(data.points[i]);

			if (!anyTouching)
				return;

			RigidbodyVelocityWide<F> a = GatherRigidbodyVelocities<F>(bundle.bodiesA, context);
			RigidbodyVelocityWide<F> b = GatherRigidbodyVelocities<F>(bundle.bodiesB, context);
			const F invH = Ops::Splat(1.0f / context.h);
			const F restingSpeed = Ops::Splat(context.restingSpeed);
			RollingSum<F> rolling = RollingSum<F>::Zero();
			const Simd::Vector3Wide<F> n = Load<F>(data.normal);

			for (int i = 0; i < kPoints; i++)
				SolveVelocityPoint<F>(data.points[i], n, data.material, a, b, invH, restingSpeed, rolling);

			SolveRolling<F>(rolling, data.material, a, b, invH);

			ScatterRigidbodyVelocities<F>(a, bundle.count);
			ScatterRigidbodyVelocities<F>(b, bundle.count);
		}
	};
}
