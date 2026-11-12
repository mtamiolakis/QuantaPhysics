#pragma once

#include <Quanta/Collisions/Contacts/ContactConstraint.h>

namespace Quanta
{
    // Whether two points are the same contact: the same features, and for a mesh, the same triangle facing the same way.
    inline bool SamePoint(const RigidRigidContactPoint& a, const RigidRigidContactPoint& b)
    {
        return a.featureId == b.featureId;
    }

    inline bool SamePoint(const RigidRigidNonConvexContactPoint& a, const RigidRigidNonConvexContactPoint& b)
    {
        return a.triangle == b.triangle && a.featureId == b.featureId && Math::Vector3::Dot(a.normal, b.normal) >= 0.95f;
    }

    // Whether a contact can keep anything at all: a convex contact that turned is a different contact. A nonconvex one checks per point.
    inline bool SameDirection(const RigidRigidContactConstraint& a, const RigidRigidContactConstraint& b)
    {
        return Math::Vector3::Dot(a.normal, b.normal) >= 0.95f;
    }

    inline bool SameDirection(const RigidRigidNonConvexContactConstraint&, const RigidRigidNonConvexContactConstraint&)
    {
        return true;
    }

    // Updates an existing contact's constraint with the new one, keeping what persists:
    // the friction anchors of points that come from the same features and whose material points didn't move on their bodies.
    template <typename T>
    inline int UpdateContactConstraint(const T& newConstraint, T& constraintToUpdate)
    {
        constexpr float maxDriftSqr = 0.001f * 0.001f;

        int anchorsCarried = 0;

        // Built on the side, since the matching reads the old points while their slots are being replaced.
        T updated = newConstraint;

        if (SameDirection(constraintToUpdate, newConstraint))
        {
            for (int i = 0; i < updated.pointCount; i++)
            {
                auto& point = updated.points[i];

                for (int j = 0; j < constraintToUpdate.pointCount; j++)
                {
                    const auto& previous = constraintToUpdate.points[j];
                    if (!SamePoint(previous, point))
                        continue;

                    if ((previous.anchorA - point.anchorA).LengthSqr() < maxDriftSqr ||
                        (previous.anchorB - point.anchorB).LengthSqr() < maxDriftSqr)
                    {
                        point.anchorA = previous.anchorA;
                        point.anchorB = previous.anchorB;
                        anchorsCarried++;
                    }

                    // Keep the flags, minus this step's Solved.
                    point.flags = previous.flags & (uint8_t)~(uint8_t)RigidRigidContactPointFlags::Solved;
                    break;
                }
            }
        }

        constraintToUpdate = updated;
        return anchorsCarried;
    }
}