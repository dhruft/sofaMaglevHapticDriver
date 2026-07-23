#include "VelocityBiasedDistance.h"

#include <sofa/core/ObjectFactory.h>
// IntersectorMap::add<> is a template DEFINED in the .inl, not the header. Without
// this the registrations below compile but fail to link (undefined reference).
// LocalMinDistance.cpp includes it for the same reason.
#include <sofa/core/collision/Intersection.inl>
#include <sofa/component/collision/geometry/LineModel.h>
#include <sofa/component/collision/geometry/PointModel.h>
#include <sofa/component/collision/geometry/TriangleModel.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace sofa::component::collision::detection::intersection
{

using sofa::component::collision::geometry::LineCollisionModel;
using sofa::component::collision::geometry::PointCollisionModel;
using sofa::component::collision::geometry::TriangleCollisionModel;
using sofa::defaulttype::Vec3Types;

VelocityBiasedDistance::VelocityBiasedDistance()
    : d_reachAheadMax(initData(&d_reachAheadMax, 8.0, "reachAheadMax",
        "Cap on how far ahead of the tool contacts may be created (SOFA units)"))
    , d_coneAngle(initData(&d_coneAngle, 30.0, "coneAngle",
        "Half-angle of the forward cone, degrees. Narrower = fewer speculative contacts"))
    , d_reportStats(initData(&d_reportStats, true, "reportStats",
        "Print kept/dropped contact counts once per second (watch this before trusting the LCP budget)"))
{
}

void VelocityBiasedDistance::init()
{
    // Let the parent register its full intersector table first, then override the
    // pairs we care about so they dispatch to OUR methods. These overloads are not
    // virtual -- dispatch is by the class named in intersectors.add<>.
    LocalMinDistance::init();

    intersectors.add<TriangleCollisionModel<Vec3Types>, PointCollisionModel<Vec3Types>, VelocityBiasedDistance>(this);
    intersectors.add<LineCollisionModel<Vec3Types>, LineCollisionModel<Vec3Types>, VelocityBiasedDistance>(this);
    intersectors.add<LineCollisionModel<Vec3Types>, PointCollisionModel<Vec3Types>, VelocityBiasedDistance>(this);
    intersectors.add<PointCollisionModel<Vec3Types>, PointCollisionModel<Vec3Types>, VelocityBiasedDistance>(this);
}

SReal VelocityBiasedDistance::getAlarmDistance() const
{
    // Broad phase, BVH descent and the parent's own alarm test all read this, so it
    // has to be the long reach. Anisotropy is enforced afterwards in filterNew().
    const SReal side = d_alarmDistance.getValue();
    return std::max(side, m_reachAhead);
}

void VelocityBiasedDistance::setTravel(const sofa::type::Vec3& travelDir, SReal reachAhead)
{
    m_travelDir = travelDir;
    m_reachAhead = std::max(SReal(0), std::min(reachAhead, SReal(d_reachAheadMax.getValue())));

    if (d_reportStats.getValue())
    {
        // setTravel is called once per frame, so this is our frame boundary.
        if (++m_frames >= 100u)
        {
            printf("[VelBias] reachAhead=%.2f (side %.2f)  contacts kept=%u dropped=%u over %u frames\n",
                   m_reachAhead, d_alarmDistance.getValue(), m_kept, m_dropped, m_frames);
            fflush(stdout);
            m_kept = m_dropped = m_frames = 0;
        }
    }
}

void VelocityBiasedDistance::setToolModels(const std::vector<sofa::core::CollisionModel*>& models)
{
    m_toolModels = models;
}

bool VelocityBiasedDistance::isToolModel(sofa::core::CollisionModel* m) const
{
    if (!m)
        return false;
    if (!m_toolModels.empty())
        return std::find(m_toolModels.begin(), m_toolModels.end(), m) != m_toolModels.end();
    // Fallback: static scenery is simulated=0, so the simulated side is the tool.
    return m->isSimulated();
}

void VelocityBiasedDistance::filterNew(OutputVector* contacts, std::size_t before)
{
    if (!contacts)
        return;

    const SReal side = d_alarmDistance.getValue();
    // Not moving far this frame: the parent's alarm equals the near-field envelope,
    // so nothing can be out of range and there is nothing to prune.
    if (m_reachAhead <= side || m_travelDir.norm2() < 1e-12)
    {
        m_kept += static_cast<unsigned int>(contacts->size() - before);
        return;
    }

    const SReal cosCone = std::cos(d_coneAngle.getValue() * M_PI / 180.0);

    for (std::size_t i = before; i < contacts->size(); )
    {
        const sofa::core::collision::DetectionOutput& d = (*contacts)[i];

        const sofa::type::Vec3 sep = d.point[1] - d.point[0];
        const SReal dist = sep.norm();

        bool keep;
        if (dist <= side)
        {
            keep = true; // ordinary near-field contact: unchanged behaviour
        }
        else
        {
            // Far contact: only justified if the obstacle lies ahead of the tool.
            // normal points outward from the first model, so orient by which side
            // of the pair is the tool.
            auto* m0 = d.elem.first.getCollisionModel();
            auto* m1 = d.elem.second.getCollisionModel();
            const bool t0 = isToolModel(m0);
            const bool t1 = isToolModel(m1);

            if (t0 == t1)
            {
                keep = true; // can't tell which side is the tool -- don't guess
            }
            else
            {
                const sofa::type::Vec3 toolToObstacle = t0 ? sep : -sep;
                keep = (dist <= m_reachAhead)
                    && (sofa::type::dot(m_travelDir, toolToObstacle / dist) >= cosCone);
            }
        }

        if (keep)
        {
            ++m_kept;
            ++i;
        }
        else
        {
            ++m_dropped;
            contacts->erase(contacts->begin() + i);
        }
    }
}

// Each override: let the parent do the geometry, then prune what it produced.

int VelocityBiasedDistance::computeIntersection(collision::geometry::Triangle& e2, collision::geometry::Point& e1,
                                                OutputVector* contacts, const core::collision::Intersection* ci)
{
    const std::size_t before = contacts ? contacts->size() : 0;
    LocalMinDistance::computeIntersection(e2, e1, contacts, ci);
    filterNew(contacts, before);
    return contacts ? static_cast<int>(contacts->size() - before) : 0;
}

int VelocityBiasedDistance::computeIntersection(collision::geometry::Line& e1, collision::geometry::Line& e2,
                                                OutputVector* contacts, const core::collision::Intersection* ci)
{
    const std::size_t before = contacts ? contacts->size() : 0;
    LocalMinDistance::computeIntersection(e1, e2, contacts, ci);
    filterNew(contacts, before);
    return contacts ? static_cast<int>(contacts->size() - before) : 0;
}

int VelocityBiasedDistance::computeIntersection(collision::geometry::Line& e2, collision::geometry::Point& e1,
                                                OutputVector* contacts, const core::collision::Intersection* ci)
{
    const std::size_t before = contacts ? contacts->size() : 0;
    LocalMinDistance::computeIntersection(e2, e1, contacts, ci);
    filterNew(contacts, before);
    return contacts ? static_cast<int>(contacts->size() - before) : 0;
}

int VelocityBiasedDistance::computeIntersection(collision::geometry::Point& e1, collision::geometry::Point& e2,
                                                OutputVector* contacts, const core::collision::Intersection* ci)
{
    const std::size_t before = contacts ? contacts->size() : 0;
    LocalMinDistance::computeIntersection(e1, e2, contacts, ci);
    filterNew(contacts, before);
    return contacts ? static_cast<int>(contacts->size() - before) : 0;
}

} // namespace sofa::component::collision::detection::intersection
