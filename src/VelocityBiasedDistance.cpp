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

    m_peakReach = std::max(m_peakReach, m_reachAhead);

    if (d_reportStats.getValue())
    {
        // setTravel is called once per frame, so this is our frame boundary.
        if (++m_frames >= 100u)
        {
            printf("[VelBias] peakReach=%.2f (side %.2f)  contacts kept=%u dropped=%u  cubeTests=%u pruned=%u  over %u frames\n",
                   m_peakReach, d_alarmDistance.getValue(), m_kept, m_dropped,
                   m_cubeTests, m_cubePruned, m_frames);
            fflush(stdout);
            m_kept = m_dropped = m_frames = 0;
            m_cubeTests = m_cubePruned = 0;
            m_peakReach = 0;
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

bool VelocityBiasedDistance::boxesWithin(collision::geometry::Cube& a, collision::geometry::Cube& b, SReal dist)
{
    const auto& minA = a.minVect();
    const auto& maxA = a.maxVect();
    const auto& minB = b.minVect();
    const auto& maxB = b.maxVect();
    const SReal d = dist + a.getProximity() + b.getProximity();

    for (int i = 0; i < 3; ++i)
        if (minA[i] > maxB[i] + d || minB[i] > maxA[i] + d)
            return false;
    return true;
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

    constexpr double degToRad = 3.14159265358979323846 / 180.0;
    const SReal cosCone = std::cos(d_coneAngle.getValue() * degToRad);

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
                // Neither side is the tool (obstacle vs obstacle, e.g. sphere vs
                // floor) -- the extended reach exists for the tool alone, so these
                // get the near-field envelope only. Without this they inherit the
                // long alarm and flood the LCP.
                keep = false;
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

bool VelocityBiasedDistance::testIntersection(collision::geometry::Cube& c1, collision::geometry::Cube& c2,
                                              const core::collision::Intersection* ci)
{
    // Cheapest rejection first: even with the long reach, does the parent say no?
    if (!LocalMinDistance::testIntersection(c1, c2, ci))
        return false;

    const SReal side = d_alarmDistance.getValue();
    if (m_reachAhead <= side || m_travelDir.norm2() < 1e-12)
        return true; // extended reach inactive: parent's answer stands

    ++m_cubeTests;

    // Which side of this pair is the tool? Cubes are the bounding hierarchy above
    // the real models, so compare the leaf model at the end of each chain.
    auto* leaf1 = c1.getCollisionModel() ? c1.getCollisionModel()->getLast() : nullptr;
    auto* leaf2 = c2.getCollisionModel() ? c2.getCollisionModel()->getLast() : nullptr;
    const bool t1 = isToolModel(leaf1);
    const bool t2 = isToolModel(leaf2);
    if (t1 == t2)
    {
        // Not a tool-vs-obstacle pair: the long reach isn't for them, so admit only
        // what the ordinary envelope would have.
        const bool ok = boxesWithin(c1, c2, side);
        if (!ok) ++m_cubePruned;
        return ok;
    }

    // Always keep anything the near-field envelope would have accepted.
    if (boxesWithin(c1, c2, side))
        return true;

    const collision::geometry::Cube& tool = t1 ? c1 : c2;
    const collision::geometry::Cube& obst = t1 ? c2 : c1;

    const sofa::type::Vec3 toolCentre = (tool.minVect() + tool.maxVect()) * 0.5;
    const sofa::type::Vec3 obstMin = obst.minVect();
    const sofa::type::Vec3 obstMax = obst.maxVect();

    // Closest point of the obstacle box to the tool, and the box's angular size.
    sofa::type::Vec3 closest;
    for (int i = 0; i < 3; ++i)
        closest[i] = std::max(obstMin[i], std::min(toolCentre[i], obstMax[i]));

    const sofa::type::Vec3 toObstacle = closest - toolCentre;
    const SReal dist = toObstacle.norm();
    if (dist < 1e-9)
        return true;
    if (dist > m_reachAhead)
    {
        ++m_cubePruned;
        return false;
    }

    // Widen the cone by the box's angular radius so a box that is only PARTLY
    // ahead is still admitted -- this keeps the prune conservative near the root
    // of the tree, where boxes are large, and tightens as we descend.
    const SReal boxRadius = (obstMax - obstMin).norm() * 0.5;
    constexpr double degToRad = 3.14159265358979323846 / 180.0;
    const SReal slack = std::asin(std::min(SReal(1), boxRadius / dist));
    const SReal cosNeeded = std::cos(std::min(3.14159265358979323846,
                                              d_coneAngle.getValue() * degToRad + slack));

    const bool ahead = sofa::type::dot(m_travelDir, toObstacle / dist) >= cosNeeded;
    if (!ahead) ++m_cubePruned;
    return ahead;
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
