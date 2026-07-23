#pragma once

#include <sofa/component/collision/detection/intersection/LocalMinDistance.h>
#include <sofa/core/CollisionModel.h>

#include <vector>

namespace sofa::component::collision::detection::intersection
{

/**
 * LocalMinDistance whose detection envelope reaches further in the direction the
 * tool is travelling.
 *
 * Why: detection only ever tests discrete poses. At scale=750 a 1 m/s hand moves
 * ~7.5 SOFA units per frame, so the tool can start outside a body and end deep
 * inside it with nothing sampled in the contact band -- no constraint is created
 * and it passes through.
 *
 * Reaching far enough AHEAD lets a single detection at the current pose already
 * find the surface about to be hit. The contact enters the LCP with a large
 * positive gap (inert), but its violation is re-evaluated at the FREE position,
 * which by then is past the surface -- so the solver sees it violated and pushes
 * the tool back. Standard speculative contact, built from what SOFA already has.
 *
 * The reach has to be anisotropic: an isotropic 7.5-unit alarm would pair the tool
 * with every triangle within 7.5 units in every direction and swamp the LCP. So we
 * reach far only along the travel direction, and keep the ordinary near-field
 * envelope everywhere else.
 *
 * Implementation is deliberately thin: each override lets LocalMinDistance do all
 * the closest-point maths, then discards the contact it produced if that contact
 * is neither near-field nor ahead of the tool.
 *
 * At rest the forward reach collapses to alarmDistance and this behaves exactly
 * like stock LocalMinDistance.
 *
 * See VELOCITY_BIASED_DETECTION.md.
 */
class VelocityBiasedDistance : public LocalMinDistance
{
public:
    SOFA_CLASS(VelocityBiasedDistance, LocalMinDistance);

    Data<double> d_reachAheadMax;  ///< cap on forward reach (SOFA units)
    Data<double> d_coneAngle;      ///< half-angle of the forward cone, degrees
    Data<bool> d_reportStats;      ///< print kept/dropped contact counts once per second

    void init() override;

    /// Broad phase and the parent's own alarm test both read this, so it must
    /// return the LONG reach; the narrow-phase filter then prunes anisotropically.
    SReal getAlarmDistance() const override;

    /// Called by SOFAHapticDevice once per frame, before collision detection.
    /// @param travelDir unit direction of tool motion (zero vector = at rest)
    /// @param reachAhead how far the tool will travel this frame (SOFA units)
    void setTravel(const sofa::type::Vec3& travelDir, SReal reachAhead);

    /// Collision models belonging to the tool, so the filter knows which side of a
    /// contact is the tool. Optional: falls back to isSimulated() if left empty.
    void setToolModels(const std::vector<sofa::core::CollisionModel*>& models);

    // Declaring ANY overload of these names in this class hides every base-class
    // overload of the same name. The intersector template calls
    // impl->testIntersection(Triangle&, Point&, ...) etc. on THIS type, so without
    // these the base versions are invisible and it fails to compile.
    using LocalMinDistance::testIntersection;
    using LocalMinDistance::computeIntersection;

    /// Directional pruning at the BVH level. Without this the long reach defeats
    /// cube culling at every level and the descent degenerates towards brute force
    /// (measured: a 31 ms frame from traversal alone, with <3 contacts/frame
    /// actually reaching the solver). Conservative: never rejects a pair the
    /// near-field envelope would have accepted.
    bool testIntersection(collision::geometry::Cube&, collision::geometry::Cube&, const core::collision::Intersection*) override;

    // The pairs that matter for a Line+Point tool against Triangle+Line+Point
    // obstacles. (LocalMinDistance ignores Triangle-Line, so this is the full set.)
    int computeIntersection(collision::geometry::Triangle&, collision::geometry::Point&, OutputVector*, const core::collision::Intersection*);
    int computeIntersection(collision::geometry::Line&, collision::geometry::Line&, OutputVector*, const core::collision::Intersection*);
    int computeIntersection(collision::geometry::Line&, collision::geometry::Point&, OutputVector*, const core::collision::Intersection*);
    int computeIntersection(collision::geometry::Point&, collision::geometry::Point&, OutputVector*, const core::collision::Intersection*);

protected:
    VelocityBiasedDistance();

private:
    /// Drop anything appended at/after `before` that is neither near-field nor ahead.
    void filterNew(OutputVector* contacts, std::size_t before);
    bool isToolModel(sofa::core::CollisionModel* m) const;
    /// AABB overlap test at an arbitrary distance (the parent's cube test, but with
    /// a distance we choose rather than getAlarmDistance()).
    static bool boxesWithin(collision::geometry::Cube& a, collision::geometry::Cube& b, SReal dist);

    sofa::type::Vec3 m_travelDir { 0, 0, 0 };
    SReal m_reachAhead { 0 };
    std::vector<sofa::core::CollisionModel*> m_toolModels;

    unsigned int m_kept { 0 };
    unsigned int m_dropped { 0 };
    unsigned int m_frames { 0 };
    // Traversal counters: this is where the cost lives, not in the surviving contacts.
    unsigned int m_cubeTests { 0 };
    unsigned int m_cubePruned { 0 };
    SReal m_peakReach { 0 };   // peak over the window; the instantaneous value misleads
};

} // namespace sofa::component::collision::detection::intersection
