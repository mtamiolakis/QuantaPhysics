#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Box.h>

namespace Quanta
{
	inline bool Test(const Box& box, const Math::Pose& pose, const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c,
		const Math::Vector3& outward, float thickness, float margin, TriangleContact& out)
	{
		using Math::Vector3;

		// In the box's space, where it is axis aligned around the origin.
		const Vector3 v[3] = { pose.WorldToLocal(a), pose.WorldToLocal(b), pose.WorldToLocal(c) };
		const Vector3 localOutward = pose.rotation.Conjugate().Rotate(outward);
		const Vector3& e = box.extents;

		const Vector3 edges[3] = { v[1] - v[0], v[2] - v[1], v[0] - v[2] };

		// The axes to test: the box's faces, the triangle's face, and box axis x triangle edge.
		Vector3 axes[13];
		int axisCount = 0;

		axes[axisCount++] = Vector3(1.0f, 0.0f, 0.0f);
		axes[axisCount++] = Vector3(0.0f, 1.0f, 0.0f);
		axes[axisCount++] = Vector3(0.0f, 0.0f, 1.0f);
		axes[axisCount++] = localOutward;

		for (int i = 0; i < 3; i++)
		{
			for (int j = 0; j < 3; j++)
			{
				const Vector3 axis = Vector3::Cross(axes[i], edges[j]);
				const float length = axis.Length();
				if (length > 1e-6f)                      // An edge parallel to the box axis gives no axis
					axes[axisCount++] = axis / length;
			}
		}

		// Find the axis where they overlap least. On each axis the box covers [-r, r], grown by the triangle's thickness.
		float bestDepth = FLT_MAX;
		Vector3 bestNormal;

		for (int k = 0; k < axisCount; k++)
		{
			const Vector3& axis = axes[k];

			const float r = e.x * std::abs(axis.x) + e.y * std::abs(axis.y) + e.z * std::abs(axis.z) + thickness;

			const float p0 = Vector3::Dot(v[0], axis);
			const float p1 = Vector3::Dot(v[1], axis);
			const float p2 = Vector3::Dot(v[2], axis);
			const float triMin = std::min(p0, std::min(p1, p2));
			const float triMax = std::max(p0, std::max(p1, p2));

			// Separated on this axis: no contact.
			if (triMin > r + margin || triMax < -r - margin)
				return false;

			// How far to push the triangle out along +axis, or along -axis. Keep the shorter way.
			const float pushPositive = r - triMin;
			const float pushNegative = triMax + r;

			if (pushPositive < bestDepth)
			{
				bestDepth = pushPositive;
				bestNormal = axis;
			}

			if (pushNegative < bestDepth)
			{
				bestDepth = pushNegative;
				bestNormal = -axis;
			}
		}

		// One-sided: the triangle is pushed along the normal, so its outer side must face the box (outward against the normal).
		if (Vector3::Dot(bestNormal, localOutward) >= 0.0f)
			return false;

		// The contact point on the triangle: its deepest vertex along the normal, or the average of the vertices about as deep
		// (an edge or the whole triangle lying flat on the box), so a flat contact pushes the triangle evenly.
		const float depthAlong[3] = { Vector3::Dot(v[0], bestNormal), Vector3::Dot(v[1], bestNormal), Vector3::Dot(v[2], bestNormal) };
		const float deepest = std::min(depthAlong[0], std::min(depthAlong[1], depthAlong[2]));
		const float tolerance = 1e-3f + 0.01f * (e.x + e.y + e.z);

		float weights[3];
		float weightSum = 0.0f;
		for (int i = 0; i < 3; i++)
		{
			weights[i] = depthAlong[i] <= deepest + tolerance ? 1.0f : 0.0f;
			weightSum += weights[i];
		}

		const Vector3 bar(weights[0] / weightSum, weights[1] / weightSum, weights[2] / weightSum);
		const Vector3 onTriangle = bar.x * v[0] + bar.y * v[1] + bar.z * v[2];

		// The solver measures depth as thickness - dot(onTriangle - onBox, normal): place the box point so that gives bestDepth.
		const Vector3 onBox = onTriangle + (bestDepth - thickness) * bestNormal;

		out.normal = pose.rotation.Rotate(bestNormal);
		out.point = pose.LocalToWorld(onBox);
		out.bar = bar;
		out.depth = bestDepth;
		return true;
	}
}