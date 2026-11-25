#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Tests/BoxBox.h>
#include <Quanta/Shapes/ConvexHull.h>
#include <Quanta/Shapes/ConvexHullDescription.h>

#include <vector>
#include <cfloat>
#include <cmath>
#include <stdint.h>

namespace Quanta::HullSatDetail
{
	using Math::Vector3;

	constexpr float kFaceBias = 1e-3f;     // B's face must beat A's by this much to be the reference: keeps the choice steady
	constexpr float kEdgeBias = 5e-3f;     // An edge pair must beat the best face by this much: faces give steadier manifolds
	constexpr float kParallel = 5e-3f;     // Edges closer to parallel than this (sin of the angle) are covered by the faces

	// A ConvexHull through the interface the SAT uses.
	struct HullRef
	{
		const ConvexHull* hull;

		Vector3 Vertex(int i) const { return hull->vertices[i]; }
		Vector3 Normal(int f) const { return hull->planes[f].normal; }
		float Offset(int f) const { return hull->planes[f].offset; }
		int FaceCount() const { return hull->FaceCount(); }
		int EdgeCount() const { return (int)hull->edges.size(); }
		const ConvexHull::HalfEdge& Edge(int e) const { return hull->edges[e]; }
		uint16_t FaceEdge(int f) const { return hull->faceEdges[f]; }
		int Support(const Vector3& d) const { return hull->Support(d); }
	};

	// A box as a hull: the unit cube's topology, scaled. Vertex i has bit 0, 1, 2 set for +x, +y, +z.
	struct BoxHullRef
	{
		Vector3 e;

		static const ConvexHull& UnitCube()
		{
			static const ConvexHull cube = []
				{
					std::vector<Vector3> vertices(8);
					for (int i = 0; i < 8; i++)
						vertices[i] = Vector3((i & 1) ? 1.0f : -1.0f, (i & 2) ? 1.0f : -1.0f, (i & 4) ? 1.0f : -1.0f);

					// +x, -x, +y, -y, +z, -z, counter-clockwise seen from outside.
					std::vector<uint8_t> counts(6, 4);
					std::vector<uint8_t> indices = { 1, 3, 7, 5,   0, 4, 6, 2,   2, 6, 7, 3,   0, 1, 5, 4,   4, 5, 7, 6,   0, 2, 3, 1 };

					return ConvexHull(ConvexHullDescription(std::move(vertices), std::move(counts), std::move(indices)));
				}();

			return cube;
		}

		Vector3 Vertex(int i) const { return Vector3((i & 1) ? e.x : -e.x, (i & 2) ? e.y : -e.y, (i & 4) ? e.z : -e.z); }
		Vector3 Normal(int f) const { return UnitCube().planes[f].normal; }
		float Offset(int f) const
		{
			const Vector3 n = Normal(f);
			return std::abs(n.x) * e.x + std::abs(n.y) * e.y + std::abs(n.z) * e.z;
		}
		int FaceCount() const { return 6; }
		int EdgeCount() const { return (int)UnitCube().edges.size(); }
		const ConvexHull::HalfEdge& Edge(int e) const { return UnitCube().edges[e]; }
		uint16_t FaceEdge(int f) const { return UnitCube().faceEdges[f]; }
		int Support(const Vector3& d) const { return (d.x > 0.0f ? 1 : 0) | (d.y > 0.0f ? 2 : 0) | (d.z > 0.0f ? 4 : 0); }
	};

	struct FaceQuery
	{
		int face = -1;
		float separation = -FLT_MAX;
	};

	struct EdgeQuery
	{
		int edgeA = -1;
		int edgeB = -1;
		float separation = -FLT_MAX;
		Vector3 axis;   // Unit, out of A
	};

	// Whether arcs a-b and c-d cross on the unit sphere: then the two edges make a face of the Minkowski difference.
	// bxa = cross(b, a), dxc = cross(d, c). c and d come in negated, since the difference is A - B.
	inline bool IsMinkowskiFace(const Vector3& a, const Vector3& b, const Vector3& bxa, const Vector3& c, const Vector3& d, const Vector3& dxc)
	{
		const float cba = Vector3::Dot(c, bxa);
		const float dba = Vector3::Dot(d, bxa);
		const float adc = Vector3::Dot(a, dxc);
		const float bdc = Vector3::Dot(b, dxc);

		return cba * dba < 0.0f && adc * bdc < 0.0f && cba * bdc > 0.0f;
	}

	// A point of the face being clipped. Its id names the feature that made it; tag names the edge that starts at it.
	struct ClipVertex
	{
		Vector3 p;
		uint16_t id;
		uint16_t tag;
		uint16_t feature; // For triangle tests, it stores the triangle feature  it lies on.
	};

	struct ClipScratch
	{
		std::vector<ClipVertex> polygon;
		std::vector<ClipVertex> clipped;
		std::vector<Vector3> points;
		std::vector<float> depths;
		std::vector<uint16_t> ids;
	};

	// Per worker: a face can have up to 255 vertices, too many for the stack.
	inline ClipScratch& GetClipScratch()
	{
		thread_local ClipScratch scratch;
		return scratch;
	}

	// Keeps the part of a polygon where dot(p, normal) <= offset.
	inline void ClipPolygon(const std::vector<ClipVertex>& in, const Vector3& normal, float offset, uint16_t plane, std::vector<ClipVertex>& out, uint16_t featureMask = 0b111)
	{
		out.clear();

		const int count = (int)in.size();
		for (int i = 0; i < count; i++)
		{
			const ClipVertex& current = in[i];
			const ClipVertex& next = in[(i + 1) % count];

			const float currentDistance = Vector3::Dot(current.p, normal) - offset;
			const float nextDistance = Vector3::Dot(next.p, normal) - offset;

			if (currentDistance <= 0.0f)
				out.push_back(current);

			// The edge crosses the plane: keep the crossing point.
			if ((currentDistance < 0.0f) != (nextDistance < 0.0f) && currentDistance != 0.0f && nextDistance != 0.0f)
			{
				const float t = currentDistance / (currentDistance - nextDistance);

				ClipVertex v;
				v.p = current.p + t * (next.p - current.p);
				v.id = (uint16_t)(0x80 | ((current.tag * 8 + plane) & 0x7F));
				v.feature = (uint16_t)((current.feature | next.feature) & featureMask);

				// Leaving the kept side: the next edge runs along the clip plane. Entering: along the edge it crossed.
				v.tag = currentDistance < 0.0f ? (uint16_t)(0x100 + plane) : current.tag;
				out.push_back(v);
			}
		}
	}

	// Clips the incident hull's face that faces the reference face most against that face's side planes, all in A's space.
	// Poses place each hull in A's space. Writes up to 4 points on each surface, returns how many.
	template <typename Ref, typename Inc>
	inline int ClipHullFaces(const Ref& ref, const Math::Pose& refPose, int refFace, const Inc& inc, const Math::Pose& incPose, float margin,
		Vector3* onRef, Vector3* onInc, uint16_t* outIds)
	{
		ClipScratch& scratch = GetClipScratch();

		const Vector3 normal = refPose.rotation.Rotate(ref.Normal(refFace));
		const float offset = ref.Offset(refFace) + Vector3::Dot(normal, refPose.position);

		// The incident face: its normal points most against the reference normal.
		const Vector3 normalInInc = incPose.rotation.Conjugate().Rotate(normal);

		int incFace = 0;
		float mostAgainst = FLT_MAX;
		for (int f = 0; f < inc.FaceCount(); f++)
		{
			const float alignment = Vector3::Dot(inc.Normal(f), normalInInc);
			if (alignment < mostAgainst)
			{
				mostAgainst = alignment;
				incFace = f;
			}
		}

		// Its corners, in A's space.
		scratch.polygon.clear();
		{
			const uint16_t first = inc.FaceEdge(incFace);
			uint16_t e = first;
			uint16_t k = 0;
			do
			{
				scratch.polygon.push_back({ incPose.LocalToWorld(inc.Vertex(inc.Edge(e).origin)), (uint16_t)(k & 0x7F), k });
				k++;
				e = inc.Edge(e).next;
			} while (e != first);
		}

		// Against each side plane of the reference face.
		{
			const uint16_t first = ref.FaceEdge(refFace);
			uint16_t e = first;
			uint16_t plane = 0;
			do
			{
				const Vector3 start = refPose.LocalToWorld(ref.Vertex(ref.Edge(e).origin));
				const Vector3 end = refPose.LocalToWorld(ref.Vertex(ref.Edge(e ^ 1).origin));
				const Vector3 side = Vector3::Cross(end - start, normal);

				ClipPolygon(scratch.polygon, side, Vector3::Dot(side, start), plane, scratch.clipped);
				std::swap(scratch.polygon, scratch.clipped);

				plane++;
				e = ref.Edge(e).next;
			} while (e != first && !scratch.polygon.empty());
		}

		// Keep the points below the reference face, or within the margin of it.
		scratch.points.clear();
		scratch.depths.clear();
		scratch.ids.clear();

		for (const ClipVertex& v : scratch.polygon)
		{
			const float height = Vector3::Dot(normal, v.p) - offset;
			if (height <= margin)
			{
				scratch.points.push_back(v.p);
				scratch.depths.push_back(-height);
				scratch.ids.push_back(v.id);
			}
		}

		int kept[4];
		const int keptCount = BoxBoxDetail::ReducePoints(scratch.points.data(), scratch.depths.data(), (int)scratch.points.size(), normal, kept);

		for (int i = 0; i < keptCount; i++)
		{
			onInc[i] = scratch.points[kept[i]];
			onRef[i] = onInc[i] + scratch.depths[kept[i]] * normal;   // Up onto the reference face
			outIds[i] = scratch.ids[kept[i]];
		}

		return keptCount;
	}

	// SAT between two hulls, then face clipping or the closest points of two edges.
	// TODO: cache the last separating feature per pair, and try it first, if we detect spikes in the profiler.
	template <typename HullA, typename HullB>
	inline bool CollideHulls(const HullA& a, const Math::Pose& poseA, const HullB& b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{
		out.pointCount = 0;

		// B in A's space.
		const Math::Pose relative = poseA.WorldToLocal(poseB);
		const Math::Quaternion toB = relative.rotation.Conjugate();

		// A's faces: B's furthest point behind each.
		FaceQuery faceA;
		for (int f = 0; f < a.FaceCount(); f++)
		{
			const Vector3 n = a.Normal(f);
			const Vector3 support = relative.LocalToWorld(b.Vertex(b.Support(toB.Rotate(-n))));
			const float separation = Vector3::Dot(n, support) - a.Offset(f);

			if (separation > margin)
				return false;

			if (separation > faceA.separation)
			{
				faceA.separation = separation;
				faceA.face = f;
			}
		}

		// B's faces, moved into A's space.
		FaceQuery faceB;
		for (int f = 0; f < b.FaceCount(); f++)
		{
			const Vector3 n = relative.rotation.Rotate(b.Normal(f));
			const float offset = b.Offset(f) + Vector3::Dot(n, relative.position);
			const float separation = Vector3::Dot(n, a.Vertex(a.Support(-n))) - offset;

			if (separation > margin)
				return false;

			if (separation > faceB.separation)
			{
				faceB.separation = separation;
				faceB.face = f;
			}
		}

		// Edge pairs that make a face of the Minkowski difference. B's edge is moved into A's space once per outer loop.
		EdgeQuery edge;
		for (int eB = 0; eB < b.EdgeCount(); eB += 2)
		{
			const Vector3 p2 = relative.LocalToWorld(b.Vertex(b.Edge(eB).origin));
			const Vector3 e2 = relative.LocalToWorld(b.Vertex(b.Edge(eB + 1).origin)) - p2;
			const Vector3 u2 = -relative.rotation.Rotate(b.Normal(b.Edge(eB).face));
			const Vector3 v2 = -relative.rotation.Rotate(b.Normal(b.Edge(eB + 1).face));
			const Vector3 v2xu2 = Vector3::Cross(v2, u2);
			const float e2LengthSqr = e2.LengthSqr();

			for (int eA = 0; eA < a.EdgeCount(); eA += 2)
			{
				const Vector3 u1 = a.Normal(a.Edge(eA).face);
				const Vector3 v1 = a.Normal(a.Edge(eA + 1).face);

				if (!IsMinkowskiFace(u1, v1, Vector3::Cross(v1, u1), u2, v2, v2xu2))
					continue;

				const Vector3 p1 = a.Vertex(a.Edge(eA).origin);
				const Vector3 e1 = a.Vertex(a.Edge(eA + 1).origin) - p1;

				Vector3 axis = Vector3::Cross(e1, e2);
				const float length = axis.Length();
				if (length < kParallel * std::sqrt(e1.LengthSqr() * e2LengthSqr))
					continue;

				axis = axis / length;

				// Out of A: A's centre is the origin.
				if (Vector3::Dot(axis, p1) < 0.0f)
					axis = -axis;

				const float separation = Vector3::Dot(axis, p2 - p1);

				if (separation > margin)
					return false;

				if (separation > edge.separation)
				{
					edge.separation = separation;
					edge.edgeA = eA;
					edge.edgeB = eB;
					edge.axis = axis;
				}
			}
		}

		// ------ Edge against edge: one point, at the closest points of the two edges ------
		if (edge.edgeA >= 0 && edge.separation > std::max(faceA.separation, faceB.separation) + kEdgeBias)
		{
			const Vector3 p1 = a.Vertex(a.Edge(edge.edgeA).origin);
			const Vector3 q1 = a.Vertex(a.Edge(edge.edgeA + 1).origin);
			const Vector3 p2 = relative.LocalToWorld(b.Vertex(b.Edge(edge.edgeB).origin));
			const Vector3 q2 = relative.LocalToWorld(b.Vertex(b.Edge(edge.edgeB + 1).origin));

			float s, t;
			Vector3 onA, onB;
			Math::ClosestPointsOfLineSegments(p1, q1, p2, q2, s, t, onA, onB);

			// When the edges are apart, the real gap runs between the two closest points, not along the SAT axis.
			Vector3 normal = edge.axis;
			const Vector3 between = onB - onA;
			const float gap = between.Length();
			if (gap > 1e-6f && Vector3::Dot(between, normal) > 0.0f)
				normal = between / gap;

			out.normal = poseA.rotation.Rotate(normal);
			out.points[0].point = poseA.LocalToWorld(0.5f * (onA + onB));
			out.points[0].depth = Vector3::Dot(onA - onB, normal);
			out.points[0].featureId = (uint16_t)(0x8000 | ((((edge.edgeA >> 1) << 7) ^ (edge.edgeB >> 1)) & 0x7FFF));   // The top bit marks an edge pair
			out.pointCount = 1;
			return true;
		}

		// ------ A face against the other hull's face: up to 4 points from clipping ------
		Vector3 onRef[4];
		Vector3 onInc[4];
		uint16_t ids[4];

		const bool referenceIsB = faceB.separation > faceA.separation + kFaceBias;

		int count;
		Vector3 normal;   // From A towards B, in A's space
		uint16_t referenceBits;

		if (!referenceIsB)
		{
			count = ClipHullFaces(a, Math::Pose::Identity(), faceA.face, b, relative, margin, onRef, onInc, ids);
			normal = a.Normal(faceA.face);
			referenceBits = (uint16_t)((faceA.face & 0x3F) << 8);
		}
		else
		{
			count = ClipHullFaces(b, relative, faceB.face, a, Math::Pose::Identity(), margin, onRef, onInc, ids);
			normal = -relative.rotation.Rotate(b.Normal(faceB.face));
			referenceBits = (uint16_t)(0x4000 | ((faceB.face & 0x3F) << 8));
		}

		out.normal = poseA.rotation.Rotate(normal);

		for (int k = 0; k < count; k++)
		{
			const Vector3& onA = referenceIsB ? onInc[k] : onRef[k];
			const Vector3& onB = referenceIsB ? onRef[k] : onInc[k];

			out.points[k].point = poseA.LocalToWorld(0.5f * (onA + onB));
			out.points[k].depth = Vector3::Dot(onA - onB, normal);
			out.points[k].featureId = (uint16_t)(referenceBits | ids[k]);
		}

		out.pointCount = count;
		return count > 0;
	}
}