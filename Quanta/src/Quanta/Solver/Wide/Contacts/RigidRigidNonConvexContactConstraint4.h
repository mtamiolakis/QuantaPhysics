#pragma once

#include <Quanta/Solver/Wide/ContactConstraintBundle.h>
#include <Quanta/Solver/Wide/Contacts/ContactConstraintSolve.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/Simd/Wide.h>

namespace Quanta
{
	// A convex - non-convex rigid contact with 4 points.
	struct RigidRigidNonConvexContactConstraint4 {};

	template <>
	struct SolverConstraintTraits<RigidRigidNonConvexContactConstraint4>
	{
		using Source = RigidRigidNonConvexContactConstraint;

		static constexpr int kPoints = 4;
		static constexpr bool kIsContact = true;
		static constexpr bool kSolvesVelocity = true;
		static constexpr bool kHasReaction = false;
		static constexpr uint32_t kWorkPerConstraint = 11;   // Relative solve cost, for splitting a colour across workers

		template <int W>
		using Bundle = ContactConstraintBundle<SolverConstraintTraits, W>;

		template <int W>
		struct Data
		{
			ContactConstraintPointLanes<W> points[kPoints];
			Vector3Lanes<W> normals[kPoints];
			int32_t triangles[kPoints][W];
			QuaternionLanes<W> rotationA;   // At detection. Identity for a static side
			QuaternionLanes<W> rotationB;
			ContactMaterialLanes<W> material;
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const RigidRigidNonConvexContactConstraint& contact)
		{
			QT_ASSERT(contact.pointCount == kPoints, "Not a 4 point contact");

			for (int i = 0; i < kPoints; i++)
			{
				data.points[i].Set(lane, contact.points[i]);
				data.normals[i].Set(lane, contact.points[i].normal);
				data.triangles[i][lane] = (int32_t)contact.points[i].triangle;
			}

			data.rotationA.Set(lane, contact.ownerA.GetOwnerType() == OwnerType::Rigidbody ? contact.rotationA : Math::Quaternion::Identity());
			data.rotationB.Set(lane, contact.ownerB.GetOwnerType() == OwnerType::Rigidbody ? contact.rotationB : Math::Quaternion::Identity());
			data.material.Set(lane, contact.material);
		}

		// The owners are kept by the bundle.
		template <int W>
		static RigidRigidNonConvexContactConstraint Get(const Data<W>& data, const int lane)
		{
			RigidRigidNonConvexContactConstraint contact = {};
			contact.pointCount = kPoints;

			for (int i = 0; i < kPoints; i++)
			{
				data.points[i].Get(lane, contact.points[i]);
				contact.points[i].normal = data.normals[i].Get(lane);
				contact.points[i].triangle = (uint32_t)data.triangles[i][lane];
			}

			contact.rotationA = data.rotationA.Get(lane);
			contact.rotationB = data.rotationB.Get(lane);
			contact.material = data.material.Get(lane);
			return contact;
		}

		template <int W>
		static void Copy(Data<W>& data, const int lane, const Data<W>& from, const int fromLane)
		{
			const RigidRigidNonConvexContactConstraint contact = Get(from, fromLane);

			for (int i = 0; i < kPoints; i++)
			{
				data.points[i].Set(lane, contact.points[i]);
				data.normals[i].Set(lane, contact.points[i].normal);
				data.triangles[i][lane] = (int32_t)contact.points[i].triangle;
			}

			data.rotationA.Set(lane, contact.rotationA);
			data.rotationB.Set(lane, contact.rotationB);
			data.material.Set(lane, contact.material);
		}

		template <int W>
		static void Pad(Data<W>& data, const int lane)
		{
			for (int i = 0; i < kPoints; i++)
			{
				data.points[i].Pad(lane);
				data.normals[i].Set(lane, Math::Vector3(0.0f, 1.0f, 0.0f));
				data.triangles[i][lane] = 0;
			}

			data.rotationA.Set(lane, Math::Quaternion::Identity());
			data.rotationB.Set(lane, Math::Quaternion::Identity());
			data.material.Pad(lane);
		}

		// Whether any point pushed during this step. Clears that for the next step.
		template <int W>
		static bool ConsumeSolved(Data<W>& data, const int lane)
		{
			bool solved = false;
			for (int i = 0; i < kPoints; i++)
			{
				solved |= data.points[i].solved[lane] != 0.0f;
				data.points[i].solved[lane] = 0.0f;
			}
			return solved;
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

			// In alternating order: with one pass, the point solved last tilts the body its way.
			for (int k = 0; k < kPoints; k++)
			{
				const int i = context.reversePoints ? kPoints - 1 - k : k;
				SolveNormal<F>(data.points[i], Load<F>(data.normals[i]), turnA, turnB, a, b);
			}

			// ---- Patch friction, at the middle of the touching points ----
			const F zero = Ops::Zero();
			const F one = Ops::Splat(1.0f);

			Vector anchorsA[kPoints], anchorsB[kPoints];
			Mask touching[kPoints];
			Vector centreA = Vector::Zero(), centreB = Vector::Zero();
			Vector normalSum = Vector::Zero();
			F lambdaSum = zero, touchCount = zero;

			for (int i = 0; i < kPoints; i++)
			{
				const F lambdaN = Ops::Load(data.points[i].lambda);
				touching[i] = Simd::Greater(lambdaN, zero);

				anchorsA[i] = a.position + Simd::Rotate(a.rotation, Load<F>(data.points[i].anchorA));
				anchorsB[i] = b.position + Simd::Rotate(b.rotation, Load<F>(data.points[i].anchorB));

				centreA += Simd::Select(touching[i], anchorsA[i], Vector::Zero());
				centreB += Simd::Select(touching[i], anchorsB[i], Vector::Zero());
				normalSum += Simd::Select(touching[i], Load<F>(data.normals[i]), Vector::Zero());
				lambdaSum = lambdaSum + Simd::Select(touching[i], lambdaN, zero);
				touchCount = touchCount + Simd::Select(touching[i], one, zero);
			}

			const Mask any = Simd::Greater(touchCount, zero);
			if (Simd::Any(any))
			{
				const F invCount = one / Simd::Select(any, touchCount, one);
				centreA = centreA * invCount;
				centreB = centreB * invCount;

				// The average of the touching points' normals. Normals that cancel out have no surface to slide along.
				const F normalLength = Simd::Length(normalSum);
				const Mask hasPatch = Simd::And(any, Simd::Greater(normalLength, Ops::Splat(1e-6f)));
				const Vector n = normalSum * (one / Simd::Select(hasPatch, normalLength, one));

				// Along the surface only: how far A slid over B since anchoring.
				const Vector gap = centreA - centreB;
				const Vector gapTangent = gap - n * Simd::Dot(gap, n);
				const F gapLength = Simd::Length(gapTangent);
				const F maxLambda = Ops::Load(data.material.staticFriction) * lambdaSum;

				const Mask hasGap = Simd::And(hasPatch, Simd::GreaterEqual(gapLength, Ops::Splat(1e-7f)));
				const Vector t = gapTangent * (one / Simd::Select(hasGap, gapLength, one));

				const Arm<F> armA = LinearArm(a, centreA - a.position, t);
				const Arm<F> armB = LinearArm(b, centreB - b.position, t);
				const F w = armA.w + armB.w;

				const Mask movable = Simd::And(hasGap, Simd::GreaterEqual(w, Ops::Splat(1e-12f)));
				const F closing = gapLength / Simd::Select(movable, w, one);

				// Stick: pull the centres back together.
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

				// Twist: how far A's anchors turned about the normal around their centre, relative to B's.
				// Held up to the same budget, at the patch's radius. Not while slipping, and not when nothing can move.
				const Mask immovable = Simd::AndNot(hasGap, movable);
				const Mask twist = Simd::And(Simd::AndNot(Simd::AndNot(hasPatch, slip), immovable), Simd::Greater(touchCount, one));
				if (Simd::Any(twist))
				{
					F cross = zero, radiusSqr = zero;
					for (int i = 0; i < kPoints; i++)
					{
						const Vector dA = anchorsA[i] - centreA;
						const Vector dB = anchorsB[i] - centreB;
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

			for (int i = 0; i < kPoints; i++)
				SolveVelocityPoint<F>(data.points[i], Load<F>(data.normals[i]), data.material, a, b, invH, restingSpeed, rolling);

			SolveRolling<F>(rolling, data.material, a, b, invH);

			ScatterRigidbodyVelocities<F>(a, bundle.count);
			ScatterRigidbodyVelocities<F>(b, bundle.count);
		}
	};
}
