#pragma once

#include <Quanta/Solver/Wide/Contacts/ContactConstraintLanes.h>
#include <Quanta/Solver/Wide/GatherScatter/RigidbodyGatherScatter.h>
#include <Quanta/Solver/Wide/GatherScatter/VelocityGatherScatter.h>

// Common math use by contact types.
namespace Quanta::ContactConstraintSolve
{
	template <typename F>
	inline Simd::Vector3Wide<F> Load(const Vector3Lanes<Simd::kLanes<F>>& v)
	{
		using Ops = Simd::WideOps<F>;
		return { Ops::Load(v.x), Ops::Load(v.y), Ops::Load(v.z) };
	}

	template <typename F>
	inline Simd::QuaternionWide<F> Load(const QuaternionLanes<Simd::kLanes<F>>& q)
	{
		using Ops = Simd::WideOps<F>;
		return { Ops::Load(q.x), Ops::Load(q.y), Ops::Load(q.z), Ops::Load(q.w) };
	}

	template <typename F>
	inline void Store(const Simd::Vector3Wide<F>& value, Vector3Lanes<Simd::kLanes<F>>& out)
	{
		Simd::StoreUnaligned(value.x, out.x);
		Simd::StoreUnaligned(value.y, out.y);
		Simd::StoreUnaligned(value.z, out.z);
	}

	// How far each body turned since its contact was detected.
	template <typename F>
	inline Simd::Vector3Wide<F> TurnSince(const RigidbodyWide<F>& body, const Simd::QuaternionWide<F>& atDetection)
	{
		using Ops = Simd::WideOps<F>;

		const Simd::QuaternionWide<F> dq = body.rotation * Simd::Conjugate(atDetection);
		const F scale = Simd::Select(Simd::GreaterEqual(dq.w, Ops::Zero()), Ops::Splat(2.0f), Ops::Splat(-2.0f));
		return { scale * dq.x, scale * dq.y, scale * dq.z };
	}

	// One body's side of a correction along a direction.
	template <typename F>
	struct Arm
	{
		F w;
		Simd::Vector3Wide<F> turn;
	};

	template <typename F>
	inline Arm<F> LinearArm(const RigidbodyWide<F>& body, const Simd::Vector3Wide<F>& r, const Simd::Vector3Wide<F>& n)
	{
		const Simd::Vector3Wide<F> rn = Simd::Cross(r, n);
		const Simd::Vector3Wide<F> turn = ApplyInverseInertia(body, rn);
		const F linear = body.locked ? body.invMass * Simd::Dot(PerAxis(n, body.freeLinear), n) : body.invMass;
		return { Simd::MulAdd(rn.x, turn.x, Simd::MulAdd(rn.y, turn.y, Simd::MulAdd(rn.z, turn.z, linear))), turn };
	}

	// Moves the masked lanes by lambda along n. The other lanes stay exactly as they are.
	template <typename F>
	inline void ApplyArm(RigidbodyWide<F>& body, const Arm<F>& arm, const Simd::Vector3Wide<F>& n, const F lambda, const typename Simd::WideOps<F>::Mask mask)
	{
		const Simd::Vector3Wide<F> step = body.locked ? PerAxis(n, body.freeLinear) : n;
		body.position = Simd::MulAdd(step, body.invMass * lambda, body.position);

		const Simd::QuaternionWide<F> before = body.rotation;
		TurnBy(body, arm.turn * lambda);
		body.rotation = Simd::Select(mask, body.rotation, before);
	}

	// One body's side of a rotation about n.
	template <typename F>
	inline Arm<F> AngularArm(const RigidbodyWide<F>& body, const Simd::Vector3Wide<F>& n)
	{
		const Simd::Vector3Wide<F> turn = ApplyInverseInertia(body, n);
		return { Simd::Dot(n, turn), turn };
	}

	// Turns the masked lanes by lambda. The other lanes stay exactly as they are.
	template <typename F>
	inline void ApplyAngularArm(RigidbodyWide<F>& body, const Arm<F>& arm, const F lambda, const typename Simd::WideOps<F>::Mask mask)
	{
		const Simd::QuaternionWide<F> before = body.rotation;
		TurnBy(body, arm.turn * lambda);
		body.rotation = Simd::Select(mask, body.rotation, before);
	}

	// One point's push along its normal, worked out but not applied yet.
	template <typename F>
	struct NormalPush
	{
		Arm<F> armA;
		Arm<F> armB;
		F lambda;
		typename Simd::WideOps<F>::Mask push;
	};

	// Works out how far one point must be pushed out along its normal, at most maxPush per substep.
	template <typename F>
	inline NormalPush<F> ComputeNormal(const ContactConstraintPointLanes<Simd::kLanes<F>>& point, const Simd::Vector3Wide<F>& n,
		const Simd::Vector3Wide<F>& turnA, const Simd::Vector3Wide<F>& turnB, const RigidbodyWide<F>& a, const RigidbodyWide<F>& b, const float maxPush)
	{
		using Ops = Simd::WideOps<F>;
		using Vector = Simd::Vector3Wide<F>;

		const F zero = Ops::Zero();
		const F one = Ops::Splat(1.0f);

		const Vector offsetA = Load<F>(point.offsetA);
		const Vector offsetB = Load<F>(point.offsetB);

		// The contact moves with the centers of mass, at the offsets it was detected at. The depth also follows the turning, to first order.
		const Vector turnedA = a.position + offsetA + Simd::Cross(turnA, offsetA);
		const Vector turnedB = b.position + offsetB + Simd::Cross(turnB, offsetB);
		const F depth = Simd::Min(Simd::Dot(turnedA - turnedB, n), Ops::Splat(maxPush));

		const Arm<F> armA = LinearArm(a, offsetA, n);
		const Arm<F> armB = LinearArm(b, offsetB, n);
		const F w = armA.w + armB.w;

		// A contact only pushes, never pulls.
		const auto push = Simd::And(Simd::GreaterEqual(depth, Ops::Splat(1e-6f)), Simd::GreaterEqual(w, Ops::Splat(1e-12f)));
		const F lambda = Simd::Select(push, -depth / Simd::Select(push, w, one), zero);

		return { armA, armB, lambda, push };
	}

	// Pushes one point out along its normal, at most maxPush per substep. Returns the size of the push.
	template <typename F>
	inline F PushNormal(const ContactConstraintPointLanes<Simd::kLanes<F>>& point, const Simd::Vector3Wide<F>& n,
		const Simd::Vector3Wide<F>& turnA, const Simd::Vector3Wide<F>& turnB, RigidbodyWide<F>& a, RigidbodyWide<F>& b, const float maxPush)
	{
		const NormalPush<F> p = ComputeNormal<F>(point, n, turnA, turnB, a, b, maxPush);
		ApplyArm(a, p.armA, n, p.lambda, p.push);
		ApplyArm(b, p.armB, n, -p.lambda, p.push);
		return Simd::Abs(p.lambda);
	}

	// Records a point's push for this substep and the step.
	template <typename F>
	inline void RecordNormal(ContactConstraintPointLanes<Simd::kLanes<F>>& point, const F size, const bool firstSubstep)
	{
		Simd::StoreUnaligned(size, point.lambda);

		// The push over the whole step: the first substep starts it over.
		const F total = firstSubstep ? size : size + Simd::WideOps<F>::Load(point.totalLambda);
		Simd::StoreUnaligned(total, point.totalLambda);
	}

	// Pushes one point out along its normal, at most maxPush per substep, and records the size of the push.
	template <typename F>
	inline void SolveNormal(ContactConstraintPointLanes<Simd::kLanes<F>>& point, const Simd::Vector3Wide<F>& n,
		const Simd::Vector3Wide<F>& turnA, const Simd::Vector3Wide<F>& turnB, RigidbodyWide<F>& a, RigidbodyWide<F>& b, const bool firstSubstep, const float maxPush)
	{
		RecordNormal<F>(point, PushNormal<F>(point, n, turnA, turnB, a, b, maxPush), firstSubstep);
	}


	// ---- Velocity pass ----

	// What the touching points of a contact add up to, for rolling resistance.
	template <typename F>
	struct RollingSum
	{
		F lambda;
		Simd::Vector3Wide<F> normal;

		static RollingSum Zero()
		{
			const F zero = Simd::WideOps<F>::Zero();
			return { zero, Simd::Vector3Wide<F>::Zero() };
		}
	};

	// Whether any lane's point pushed this substep.
	template <typename F>
	inline bool AnyTouching(const ContactConstraintPointLanes<Simd::kLanes<F>>& point)
	{
		return Simd::Any(Simd::Greater(Simd::WideOps<F>::Load(point.lambda), Simd::WideOps<F>::Zero()));
	}

	template <typename F>
	inline Simd::Vector3Wide<F> ApplyWorldInverseInertia(const RigidbodyVelocityWide<F>& b, const Simd::Vector3Wide<F>& v)
	{
		return b.invInertia[0] * v.x + b.invInertia[1] * v.y + b.invInertia[2] * v.z;
	}

	// How easily the point at offset r moves along n. Respects locks
	template <typename F>
	inline F InverseMassAt(const RigidbodyVelocityWide<F>& b, const Simd::Vector3Wide<F>& r, const Simd::Vector3Wide<F>& n)
	{
		const Simd::Vector3Wide<F> rn = Simd::Cross(r, n);
		const F linear = b.locked ? b.invMass * Simd::Dot(PerAxis(n, b.freeLinear), n) : b.invMass;
		return linear + Simd::Dot(rn, ApplyWorldInverseInertia(b, rn));
	}

	// Adds the impulse p at offset r. Respects locks
	template <typename F>
	inline void ApplyImpulseAt(RigidbodyVelocityWide<F>& b, const Simd::Vector3Wide<F>& r, const Simd::Vector3Wide<F>& p)
	{
		b.linear = Simd::MulAdd(b.locked ? PerAxis(p, b.freeLinear) : p, b.invMass, b.linear);
		b.angular += ApplyWorldInverseInertia(b, Simd::Cross(r, p));
	}

	// One point: kinetic friction along the surface, then the normal velocity with restitution.
	template <typename F>
	inline void SolveVelocityPoint(const ContactConstraintPointLanes<Simd::kLanes<F>>& point, const Simd::Vector3Wide<F>& n, const ContactMaterialLanes<Simd::kLanes<F>>& material,
		RigidbodyVelocityWide<F>& a, RigidbodyVelocityWide<F>& b, const F invH, const F restingSpeed, RollingSum<F>& rolling)
	{
		using Ops = Simd::WideOps<F>;
		using Vector = Simd::Vector3Wide<F>;

		const F zero = Ops::Zero();
		const F one = Ops::Splat(1.0f);

		const F lambda = Ops::Load(point.lambda);
		const auto touching = Simd::Greater(lambda, zero);
		if (!Simd::Any(touching))
			return;

		const Vector rA = Load<F>(point.offsetA);
		const Vector rB = Load<F>(point.offsetB);

		const F touchingLambda = Simd::Select(touching, lambda, zero);
		rolling.lambda = rolling.lambda + touchingLambda;
		rolling.normal = Simd::MulAdd(n, touchingLambda, rolling.normal);

		// Relative velocity at the contact now, and the normal part the bodies arrived with. Positive: approaching.
		const Vector v = (a.linear + Simd::Cross(a.angular, rA)) - (b.linear + Simd::Cross(b.angular, rB));
		const Vector vBefore = (a.prevLinear + Simd::Cross(a.prevAngular, rA)) - (b.prevLinear + Simd::Cross(b.prevAngular, rB));
		const F vnBefore = Simd::Dot(vBefore, n);
		const F vn = Simd::Dot(v, n);
		const Vector vt = v - n * vn;

		// Friction along the surface, up to what the normal push allows.
		const F slideSpeed = Simd::Length(vt);
		const auto sliding = Simd::And(touching, Simd::Greater(slideSpeed, Ops::Splat(1e-6f)));
		const Vector t = vt * (one / Simd::Select(sliding, slideSpeed, one));
		const F wt = InverseMassAt(a, rA, t) + InverseMassAt(b, rB, t);
		const auto canSlide = Simd::And(sliding, Simd::Greater(wt, Ops::Splat(1e-12f)));
		const F friction = Simd::Min(Ops::Load(material.kineticFriction) * lambda * invH, slideSpeed / Simd::Select(canSlide, wt, one));
		const Vector frictionImpulse = t * (-Simd::Select(canSlide, friction, zero));
		ApplyImpulseAt(a, rA, frictionImpulse);
		ApplyImpulseAt(b, rB, -frictionImpulse);

		// Along the normal: cancel the approach, plus restitution.
		const F e = Simd::Select(Simd::Greater(vnBefore, restingSpeed), Ops::Load(material.restitution), zero);
		const F dvn = Simd::Min(-(e * vnBefore), zero) - vn;
		const F wn = InverseMassAt(a, rA, n) + InverseMassAt(b, rB, n);
		const auto correct = Simd::And(Simd::And(touching, Simd::GreaterEqual(Simd::Abs(dvn), Ops::Splat(1e-9f))), Simd::GreaterEqual(wn, Ops::Splat(1e-12f)));
		const Vector normalImpulse = n * Simd::Select(correct, dvn / Simd::Select(correct, wn, one), zero);
		ApplyImpulseAt(a, rA, normalImpulse);
		ApplyImpulseAt(b, rB, -normalImpulse);
	}

	// Rolling resistance: slows the relative rolling, up to what the surfaces allow. Spin around the normal is left alone.
	template <typename F>
	inline void SolveRolling(const RollingSum<F>& rolling, const ContactMaterialLanes<Simd::kLanes<F>>& material, RigidbodyVelocityWide<F>& a, RigidbodyVelocityWide<F>& b, const F invH)
	{
		using Ops = Simd::WideOps<F>;
		using Vector = Simd::Vector3Wide<F>;

		const F zero = Ops::Zero();
		const F one = Ops::Splat(1.0f);
		const F resistance = Ops::Load(material.rollingResistance);

		const auto active = Simd::And(Simd::Greater(rolling.lambda, zero), Simd::Greater(resistance, zero));
		if (!Simd::Any(active))
			return;

		const F normalLength = Simd::Length(rolling.normal);
		const Vector normal = rolling.normal * (one / Simd::Select(Simd::Greater(normalLength, zero), normalLength, one));
		const Vector relative = a.angular - b.angular;
		const Vector rollingSpin = relative - normal * Simd::Dot(relative, normal);

		const F speed = Simd::Length(rollingSpin);
		const auto spinning = Simd::And(active, Simd::Greater(speed, Ops::Splat(1e-6f)));
		const Vector axis = rollingSpin * (one / Simd::Select(spinning, speed, one));

		// How easily the two bodies turn around this axis.
		const Vector turnA = ApplyWorldInverseInertia(a, axis);
		const Vector turnB = ApplyWorldInverseInertia(b, axis);
		const F k = Simd::Dot(axis, turnA) + Simd::Dot(axis, turnB);
		const auto canTurn = Simd::And(spinning, Simd::Greater(k, Ops::Splat(1e-12f)));

		// The angular impulse that would stop the rolling, and the most the contact allows.
		const F stop = speed / Simd::Select(canTurn, k, one);
		const F allowed = resistance * (rolling.lambda * invH);
		const F impulse = Simd::Select(canTurn, Simd::Min(stop, allowed), zero);

		a.angular = Simd::MulAdd(turnA, -impulse, a.angular);
		b.angular = Simd::MulAdd(turnB, impulse, b.angular);
	}
}