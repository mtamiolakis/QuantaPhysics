#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Box.h>

#include <algorithm>

namespace Quanta
{
	inline bool Test(const Box& box, const Math::Pose& pose, const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c,
		const Math::Vector3& outward, float thickness, float margin, TriangleContactManifold& out)
	{
		using Math::Vector3;

		// In the box's space, where it is axis aligned around the origin.
		const Vector3 v[3] = { pose.WorldToLocal(a), pose.WorldToLocal(b), pose.WorldToLocal(c) };
		const Vector3 localOutward = pose.rotation.Conjugate().Rotate(outward);
		const Vector3& e = box.halfExtents;

		const Vector3 edges[3] = { v[1] - v[0], v[2] - v[1], v[0] - v[2] };

		// The axes to test: the box's faces, the triangle's face, and box axis x triangle edge.
		Vector3 axes[13];
		int boxAxisOf[13];   // Edge axes: the box axis and triangle edge they were made from
		int edgeOf[13];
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
				{
					boxAxisOf[axisCount] = i;
					edgeOf[axisCount] = j;
					axes[axisCount++] = axis / length;
				}
			}
		}

		// Find the axis where they overlap least. On each axis the box covers [-r, r], grown by the triangle's thickness.
		float bestDepth = FLT_MAX;
		Vector3 bestNormal;
		int bestAxis = -1;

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
				bestAxis = k;
			}

			if (pushNegative < bestDepth)
			{
				bestDepth = pushNegative;
				bestNormal = -axis;
				bestAxis = k;
			}
		}

		// One-sided: the triangle is pushed along the normal, so its outer side must face the box (outward against the normal).
		if (Vector3::Dot(bestNormal, localOutward) >= 0.0f)
			return false;

		out.count = 0;

		// The box's surface along the normal, grown by the triangle's thickness.
		const float r = e.x * std::abs(bestNormal.x) + e.y * std::abs(bestNormal.y) + e.z * std::abs(bestNormal.z) + thickness;

		// Adds a contact at a point on the triangle, with that point's own depth.
		auto addContact = [&](const Vector3& bar)
			{
				const Vector3 onTriangle = bar.x * v[0] + bar.y * v[1] + bar.z * v[2];
				const float depth = r - Vector3::Dot(onTriangle, bestNormal);

				// The solver measures depth as thickness - dot(onTriangle - onBox, normal): place the box point so that gives this depth.
				const Vector3 onBox = onTriangle + (depth - thickness) * bestNormal;

				TriangleContact& contact = out.contacts[out.count++];
				contact.normal = pose.rotation.Rotate(bestNormal);
				contact.point = pose.LocalToWorld(onBox);
				contact.bar = bar;
				contact.depth = depth;
			};

		// Adds a contact between a point on the box and a point on the triangle, with the depth the solver will measure.
		auto addContactAt = [&](const Vector3& bar, const Vector3& onBox)
			{
				const Vector3 onTriangle = bar.x * v[0] + bar.y * v[1] + bar.z * v[2];

				TriangleContact& contact = out.contacts[out.count++];
				contact.normal = pose.rotation.Rotate(bestNormal);
				contact.point = pose.LocalToWorld(onBox);
				contact.bar = bar;
				contact.depth = thickness - Vector3::Dot(onTriangle - onBox, bestNormal);
			};

		// A box face: each corner against that face gets its own contact, at its own depth. That's how a triangle
		// lying on the floor is held at its corners, without pushing up the corners that aren't touching.
		if (bestAxis >= 0 && bestAxis < 3)
		{
			const int u = (bestAxis + 1) % 3;   // the face's two in-plane axes
			const int w = (bestAxis + 2) % 3;

			for (int i = 0; i < 3; i++)
			{
				// Close enough to the face along the normal...
				if (r - Vector3::Dot(v[i], bestNormal) < -margin)
					continue;

				// ...and over the face, not beside the box (a corner hanging over the floor's edge isn't on it).
				if (std::abs(v[i][u]) > e[u] + thickness || std::abs(v[i][w]) > e[w] + thickness)
					continue;

				Vector3 bar(0.0f, 0.0f, 0.0f);
				bar[i] = 1.0f;
				addContact(bar);
			}

			if (out.count > 0)
				return true;
		}

		// The triangle's face: the box corners pushing into it, at most the 3 deepest.
		if (bestAxis == 3)
		{
			const Vector3 n = localOutward;
			const float n2 = Vector3::Dot(Vector3::Cross(edges[0], -edges[2]), n);   // Twice the area, signed along n

			struct Corner { Vector3 point; Vector3 bar; float height; };
			Corner found[8];
			int foundCount = 0;

			for (int k = 0; k < 8 && std::abs(n2) > 1e-12f; k++)
			{
				const Vector3 corner((k & 1) ? e.x : -e.x, (k & 2) ? e.y : -e.y, (k & 4) ? e.z : -e.z);

				// Within reach of the triangle's front skin.
				const float height = Vector3::Dot(corner - v[0], n);
				if (height > thickness + margin)
					continue;

				// Over the triangle: all barycentric weights of its projection non-negative.
				const float w0 = Vector3::Dot(Vector3::Cross(v[1] - corner, v[2] - corner), n) / n2;
				const float w1 = Vector3::Dot(Vector3::Cross(v[2] - corner, v[0] - corner), n) / n2;
				const float w2 = 1.0f - w0 - w1;
				if (w0 < 0.0f || w1 < 0.0f || w2 < 0.0f)
					continue;

				found[foundCount++] = { corner, Vector3(w0, w1, w2), height };
			}

			std::sort(found, found + foundCount, [](const Corner& x, const Corner& y) { return x.height < y.height; });

			for (int k = 0; k < std::min(foundCount, 3); k++)
				addContactAt(found[k].bar, found[k].point);

			if (out.count > 0)
				return true;
		}

		// A box edge across a triangle edge: one contact at their closest points.
		if (bestAxis >= 4)
		{
			const int i = boxAxisOf[bestAxis];
			const int j = edgeOf[bestAxis];
			const int u = (i + 1) % 3;
			const int w = (i + 2) % 3;

			// The box edge along axis i that is furthest towards the triangle.
			Vector3 mid(0.0f, 0.0f, 0.0f);
			mid[u] = bestNormal[u] >= 0.0f ? e[u] : -e[u];
			mid[w] = bestNormal[w] >= 0.0f ? e[w] : -e[w];

			Vector3 p1 = mid, q1 = mid;
			p1[i] = -e[i];
			q1[i] = e[i];

			float s, t;
			Vector3 onBox, onTriangle;
			Math::ClosestPointsOfLineSegments(p1, q1, v[j], v[(j + 1) % 3], s, t, onBox, onTriangle);

			Vector3 bar(0.0f, 0.0f, 0.0f);
			bar[j] = 1.0f - t;
			bar[(j + 1) % 3] = t;
			addContactAt(bar, onBox);
			return true;
		}

		// Otherwise (a box edge or corner against the triangle, or a face smaller than the triangle):
		// one contact at the deepest corner, with that corner's own depth.
		const float along[3] = { Vector3::Dot(v[0], bestNormal), Vector3::Dot(v[1], bestNormal), Vector3::Dot(v[2], bestNormal) };
		const int deepest = (along[0] <= along[1] && along[0] <= along[2]) ? 0 : (along[1] <= along[2] ? 1 : 2);

		Vector3 bar(0.0f, 0.0f, 0.0f);
		bar[deepest] = 1.0f;
		addContact(bar);
		return true;
	}
}