#pragma once

#include <Quanta/Collisions/Contacts/ContactConstraint.h>

namespace Quanta
{
    // Updates an existing contact's constraint with the new one, keeping what persists:
    // the friction anchors of points that come from the same features and whose material points didn't move on their bodies.
    inline int UpdateContactConstraint(const RigidRigidContactConstraint& newConstraint, RigidRigidContactConstraint& constraintToUpdate)
    {
        constexpr float maxDriftSqr = 0.001f * 0.001f;     // 1 mm
        constexpr float minNormalDot = 0.95f;

        int anchorsCarried = 0;

        // Start from the new constraint, then bring back the anchors that persist from the old one.
        // Built on the side, since the matching reads the old points while their slots are being replaced.
        RigidRigidContactConstraint updated = newConstraint;

        if (Math::Vector3::Dot(constraintToUpdate.normal, newConstraint.normal) >= minNormalDot)
        {
            for (int i = 0; i < updated.pointCount; i++)
            {
                RigidRigidContactPoint& point = updated.points[i];

                for (int j = 0; j < constraintToUpdate.pointCount; j++)
                {
                    const RigidRigidContactPoint& previous = constraintToUpdate.points[j];
                    if (previous.featureId != point.featureId)
                        continue;

                    if ((previous.anchorA - point.anchorA).LengthSqr() < maxDriftSqr ||
                        (previous.anchorB - point.anchorB).LengthSqr() < maxDriftSqr)
                    {
                        point.anchorA = previous.anchorA;
                        point.anchorB = previous.anchorB;
                        anchorsCarried++;
                    }

                    // Copy flags over.
                    point.flags = previous.flags;

                    // Reset solved this step flag
                    point.flags &= (uint8_t)~(uint8_t)RigidRigidContactPointFlags::Solved;

                    break;
                }
            }
        }

        constraintToUpdate = updated;
        return anchorsCarried;
    }
}