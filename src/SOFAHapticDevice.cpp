#include "SOFAHapticDevice.h"
#include "HapticDriver.h"
#include <sofa/core/ObjectFactory.h>
#include <sofa/simulation/AnimateBeginEvent.h>
#include <sofa/simulation/Node.h> // Needed for SearchRoot
#include <sofa/component/collision/geometry/TriangleModel.h>
#include <sofa/core/collision/Intersection.h>
#include "VelocityBiasedDistance.h"
#include <sofa/geometry/Triangle.h>
#include <sofa/type/Transform.h>
#include <sofa/type/SpatialVector.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>

namespace sofa::component::controller
{

    // Initialize static member
SOFAHapticDevice* SOFAHapticDevice::s_instance = nullptr;

// Unit normal of a triangle (zero vector if degenerate).
static sofa::type::Vec3d triangleNormal(const sofa::type::Vec3d& a,
                                        const sofa::type::Vec3d& b,
                                        const sofa::type::Vec3d& c)
{
    sofa::type::Vec3d n = sofa::type::cross(b - a, c - a);
    const double len = n.norm();
    if (len < 1e-12)
        return sofa::type::Vec3d(0, 0, 0);
    return n / len;
}

SOFAHapticDevice::SOFAHapticDevice()
    : d_position(initData(&d_position, "position", "Position of the haptic device"))
    , d_velocity(initData(&d_velocity, "velocity", "Velocity of the device"))
    , d_button1(initData(&d_button1, "button1", "Button state"))
    , d_targetForce(initData(&d_targetForce, "targetForce", "Force to apply back to device"))
    , d_scale(initData(&d_scale, 1.0, "scale", "Motion scaling factor"))
    , d_angleScale(initData(&d_angleScale, 5.0, "angleScale", "Rotation scaling factor: virtual rotation = device rotation * angleScale (device travel is only ~+-5 deg)"))
    , d_torqueScale(initData(&d_torqueScale, 1e-5, "torqueScale", "Device torque [N.m] = sim wrench torque * torqueScale. Energy-consistent value is angleScale/scale^2 (~9e-6 at scale=750, angleScale=5); raise deliberately for stronger torque feel AFTER verifying magnitudes in the haptic_log Tq columns"))
    , d_positionOffset(initData(&d_positionOffset, sofa::type::Vec3d(0,0,0), "positionOffset", "Offset added to device position in SOFA coordinates"))
    , d_dampingForce(initData(&d_dampingForce, 0.0001, "damping", "Default damping applied to the force feedback"))
    , l_forceFeedback(initLink("forceFeedBack", "Link to the LCPForceFeedback component"))
    , d_enableSweep(initData(&d_enableSweep, true, "enableSweep", "Clamp ghost motion against obstacles to prevent tunneling on fast strokes"))
    , d_frontFaceOnly(initData(&d_frontFaceOnly, true, "frontFaceOnly", "Only block front-facing surfaces so the tool is never trapped inside; needs consistent mesh winding"))
    , d_sweepDeformable(initData(&d_sweepDeformable, false, "sweepDeformable", "Also clamp against deformable/moving obstacles (default false: preserves denting)"))
    , d_sweepMargin(initData(&d_sweepMargin, 0.05, "sweepMargin", "LEGACY, unused: superseded by sweepPenetration"))
    , d_sweepPenetration(initData(&d_sweepPenetration, 0.3, "sweepPenetration", "How far past a surface the ghost may sit (SOFA units). Sets contact normal force, hence SOFA's friction grip. 0 = frictionless glide"))
    , d_sweepHitCount(initData(&d_sweepHitCount, 0, "sweepHitCount", "Number of frames the sweep clamp fired (read-only)"))
    , d_lookAhead(initData(&d_lookAhead, false, "lookAhead", "Inflate collision alarmDistance with tool speed to pre-load approaching contacts into the LCP"))
    , d_lookAheadGain(initData(&d_lookAheadGain, 2.0, "lookAheadGain", "Added alarmDistance = gain * per-frame device motion"))
    , d_lookAheadMax(initData(&d_lookAheadMax, 0.5, "lookAheadMax", "Cap on the added alarmDistance (SOFA units); bounds LCP growth / haptic-solve cost"))
    , d_currentAlarm(initData(&d_currentAlarm, 0.0, "currentAlarm", "Current alarmDistance in effect (read-only)"))
    , l_sweepPoints(initLink("sweepPoints", "Vec3 MechanicalState whose points are swept (typically the instrument collision state)"))
{
    s_instance = this;
    this->f_listening.setValue(true);
    d_sweepHitCount.setReadOnly(true);
    d_currentAlarm.setReadOnly(true);
}

SOFAHapticDevice::~SOFAHapticDevice()
{

    // 1. Immediately null the singleton so the tick_callback skips logic
    s_instance = nullptr;

    // 2. Stop the hardware threads
    StopHaptics();
}

void SOFAHapticDevice::cleanup()
{
    // 1. Safety first: Null the singleton so the tick_callback stops
    s_instance = nullptr;

    // Restore the scene alarmDistance while the Intersection is still alive.
    if (m_alarmInflated && m_intersection)
    {
        m_intersection->setAlarmDistance(m_baseAlarm);
        m_alarmInflated = false;
    }

    // 2. Stop the hardware while the component is still 'alive'
    msg_info() << "Shutting down haptic hardware in cleanup()...";
    StopHaptics();
}

void SOFAHapticDevice::init()
{
    // Cache scale/offset/angleScale into atomics for the 1 kHz thread BEFORE the
    // tick starts firing (StartHaptics registers it).
    m_scale.store(d_scale.getValue());
    m_angleScale.store(d_angleScale.getValue());
    m_torqueScale.store(d_torqueScale.getValue());
    const sofa::type::Vec3d& off = d_positionOffset.getValue();
    for (int i = 0; i < 3; ++i)
        m_offset[i].store(off[i]);

    StartHaptics();
    SetScalingFactor(d_scale.getValue());
    SetDamping(d_dampingForce.getValue());

    if (l_forceFeedback.empty())
    {
        // Correct way to grab the pointer from the context
        this->getContext()->get(m_forceFeedback, sofa::core::objectmodel::BaseContext::SearchRoot);
    }
    else
    {
        m_forceFeedback = l_forceFeedback.get();
    }

    if (!m_forceFeedback)
        msg_warning() << "ForceFeedback component not found in scene graph.";

    // Resolve the scene proximity component and capture its configured alarmDistance.
    // Its Data is set during scene parsing, so this is valid even before its own init().
    this->getContext()->get(m_intersection, sofa::core::objectmodel::BaseContext::SearchRoot);
    if (m_intersection && m_intersection->getAlarmDistance() > 0.0)
        m_baseAlarm = m_intersection->getAlarmDistance();
    else
        m_baseAlarm = 2.0 * d_sweepPenetration.getValue(); // fallback for diagnostics only
    d_currentAlarm.setValue(m_baseAlarm);

    // If the scene uses VelocityBiasedDistance, we feed it the tool's travel each
    // frame so its detection envelope can reach ahead. Null with stock LocalMinDistance.
    m_velBias = dynamic_cast<sofa::component::collision::detection::intersection::VelocityBiasedDistance*>(m_intersection);
    printf("[HapticDriver] velocity-biased detection: %s\n", m_velBias ? "ACTIVE" : "not in scene (stock LocalMinDistance)");
    fflush(stdout);

    // Note: sweep origin source is resolved lazily in buildObstacleLists() (needs
    // the collision subtree constructed); diagnostics are printed there.
}

void SOFAHapticDevice::reinit()
{
    // Called if you change "scale"/"angleScale"/"positionOffset" in the GUI at runtime
    SetScalingFactor(d_scale.getValue());
    m_scale.store(d_scale.getValue());
    m_angleScale.store(d_angleScale.getValue());
    m_torqueScale.store(d_torqueScale.getValue());
    const sofa::type::Vec3d& off = d_positionOffset.getValue();
    for (int i = 0; i < 3; ++i)
        m_offset[i].store(off[i]);
}

void SOFAHapticDevice::reset()
{
    // Re-seed the sweep from the current device position on GUI reset.
    // Obstacle lists/octrees are kept: the geometry does not change on reset.
    m_sweepInitialized = false;
    m_wasClamped = false;
    m_penetrationOffset = sofa::type::Vec3d(0, 0, 0);
    d_sweepHitCount.setValue(0);

    // Restore the scene alarmDistance and clear look-ahead state.
    if (m_alarmInflated && m_intersection)
        m_intersection->setAlarmDistance(m_baseAlarm);
    m_alarmInflated = false;
    m_lookAheadExtra = 0.0;
    d_currentAlarm.setValue(m_baseAlarm);
}

void SOFAHapticDevice::buildObstacleLists()
{
    m_obstaclesBuilt = true; // never retry every frame, even on failure

    // Resolve the sweep-origin source: explicit link, else auto-find the tool's
    // Vec3 collision state by searching DOWN from the ForceFeedback (instrument)
    // node -- that subtree's only Vec3 mechanical state is the collision one.
    m_sweepState = l_sweepPoints.get();
    if (!m_sweepState && m_forceFeedback)
        m_forceFeedback->getContext()->get(m_sweepState, sofa::core::objectmodel::BaseContext::SearchDown);

    // Tell the velocity-biased intersector which collision models are the tool, so
    // its "is this obstacle ahead of me?" test knows which side of a contact is which.
    if (m_velBias && m_sweepState)
    {
        std::vector<sofa::core::CollisionModel*> toolModels;
        m_sweepState->getContext()->get<sofa::core::CollisionModel>(
            &toolModels, sofa::core::objectmodel::BaseContext::Local);
        m_velBias->setToolModels(toolModels);
        printf("[HapticDriver] velocity-bias tool models: %zu\n", toolModels.size());
        fflush(stdout);
    }

    std::vector<TriangleModel3*> models;
    this->getContext()->get<TriangleModel3>(&models, sofa::core::objectmodel::BaseContext::SearchRoot);

    for (TriangleModel3* model : models)
    {
        if (!model)
            continue;
        // Never sweep against the tool itself
        if (m_sweepState && model->getMechanicalState() == m_sweepState)
            continue;
        if (model->getTriangles().empty())
            continue;

        if (!model->isSimulated() && !model->isMoving())
        {
            // Static environment: copy mesh once (positions never change) and
            // build a cached octree over it.
            auto obs = std::make_unique<StaticObstacle>();
            obs->triangles = model->getTriangles();
            const auto& x = model->getX();
            obs->positions.reserve(x.size());
            for (const auto& p : x)
                obs->positions.push_back(sofa::type::Vec3(p[0], p[1], p[2]));
            obs->octree.buildOctree(&obs->triangles, &obs->positions);
            printf("[HapticDriver sweep] static octree: %s, %zu triangles\n", model->getPathName().c_str(), obs->triangles.size());
            m_staticObstacles.push_back(std::move(obs));
        }
        else
        {
            // Deformable/moving: keep the model pointer, brute-force its live
            // positions at query time (only used if sweepDeformable is enabled).
            printf("[HapticDriver sweep] deformable obstacle: %s, %zu triangles\n", model->getPathName().c_str(), model->getTriangles().size());
            m_deformableObstacles.push_back(model);
        }
    }

    // Loud, always-visible summary (msg_info is muted unless printLog=true).
    const size_t nOrigins = m_sweepState
        ? m_sweepState->read(sofa::core::vec_id::read_access::position)->getValue().size()
        : 1;
    printf("[HapticDriver sweep] static=%zu deformable=%zu (clamped=%s) frontFaceOnly=%s alarmDistance=%.4f penetration=%.4f origins=%zu (%s)\n",
           m_staticObstacles.size(), m_deformableObstacles.size(),
           d_sweepDeformable.getValue() ? "yes" : "no",
           d_frontFaceOnly.getValue() ? "yes" : "no",
           m_baseAlarm, d_sweepPenetration.getValue(), nOrigins,
           m_sweepState ? (l_sweepPoints.get() ? "linked" : "auto-found") : "GHOST FALLBACK - tool not found!");
    fflush(stdout);

    if (m_staticObstacles.empty() && m_deformableObstacles.empty())
        msg_warning() << "sweep: no TriangleCollisionModel obstacles found (Line/Point-only obstacles are not swept)";
    if (nOrigins <= 1)
        msg_warning() << "sweep: origins fell back to the ghost point (set sweepPoints to the tool collision state); tunneling guard will be unreliable";
}

void SOFAHapticDevice::gatherSweepOrigins(std::vector<sofa::type::Vec3d>& origins)
{
    origins.clear();
    if (m_sweepState)
    {
        const auto& pts = m_sweepState->read(sofa::core::vec_id::read_access::position)->getValue();
        origins.reserve(pts.size());
        for (const auto& p : pts)
            origins.emplace_back(p[0], p[1], p[2]);
    }
    if (origins.empty())
        origins.push_back(m_prevGhost);
}

bool SOFAHapticDevice::sweepQueryNearest(const std::vector<sofa::type::Vec3d>& origins,
                                         const sofa::type::Vec3d& advance,
                                         const sofa::type::Vec3d& delta,
                                         double& tHit, sofa::type::Vec3d& normal)
{
    const double dirNorm = delta.norm();
    if (dirNorm < 1e-12)
        return false;
    const sofa::type::Vec3d dirHat = delta / dirNorm;
    const bool frontOnly = d_frontFaceOnly.getValue();

    // One-sided: only count a hit where the motion opposes the (outward) face
    // normal -- i.e. the tool is approaching a surface from outside. Escaping
    // rays (moving along +normal) and grazing back-faces are ignored, so a tool
    // that ends up inside geometry is never trapped and never ratchets deeper.
    // Requires consistent outward winding (toggle off if the mesh leaks).
    auto blocks = [&](const sofa::type::Vec3d& nrm) -> bool
    {
        return !frontOnly || sofa::type::dot(dirHat, nrm) < -1e-3;
    };

    bool found = false;
    double bestT = std::numeric_limits<double>::max();

    // Static obstacles: nearest hit from the cached octree. trace() does NOT
    // normalize the direction, so with delta unnormalized a hit lies within
    // this segment iff t <= 1.
    for (const auto& obs : m_staticObstacles)
    {
        if (!obs->octree.octreeRoot)
            continue;
        for (const auto& o : origins)
        {
            const sofa::type::Vec3d origin = o + advance;
            sofa::helper::TriangleOctree::traceResult res;
            const int tid = obs->octree.octreeRoot->trace(origin, delta, res);
            if (tid < 0 || res.t <= 0.0 || res.t > 1.0 || res.t >= bestT)
                continue;
            const auto& tri = obs->triangles[tid];
            const sofa::type::Vec3d nrm = triangleNormal(obs->positions[tri[0]], obs->positions[tri[1]], obs->positions[tri[2]]);
            if (!blocks(nrm))
                continue;
            bestT = res.t;
            normal = nrm;
            found = true;
        }
    }

    // Deformable obstacles (opt-in): brute-force over live positions.
    if (d_sweepDeformable.getValue())
    {
        for (TriangleModel3* model : m_deformableObstacles)
        {
            const auto& x = model->getX();
            const auto& tris = model->getTriangles();
            for (const auto& o : origins)
            {
                const sofa::type::Vec3d origin = o + advance;
                for (const auto& tri : tris)
                {
                    double t, u, v;
                    if (!sofa::geometry::Triangle::rayIntersection(x[tri[0]], x[tri[1]], x[tri[2]], origin, delta, t, u, v))
                        continue;
                    if (t <= 0.0 || t > 1.0 || t >= bestT)
                        continue;
                    const sofa::type::Vec3d nrm = triangleNormal(x[tri[0]], x[tri[1]], x[tri[2]]);
                    if (!blocks(nrm))
                        continue;
                    bestT = t;
                    normal = nrm;
                    found = true;
                }
            }
        }
    }

    if (found)
        tHit = bestT;
    return found;
}

sofa::type::Vec3d SOFAHapticDevice::applySweep(const sofa::type::Vec3d& target)
{
    // Recomputed fresh every frame; early returns below mean "no contact, no sink".
    m_penetrationOffset = sofa::type::Vec3d(0, 0, 0);

    if (m_staticObstacles.empty() && !(d_sweepDeformable.getValue() && !m_deformableObstacles.empty()))
        return target;
    if ((target - m_prevGhost).norm2() < 1e-18)
        return target;

    std::vector<sofa::type::Vec3d> origins;
    gatherSweepOrigins(origins);

    // God-object proxy descent. The ghost advances toward the device target and
    // stops AT each surface it would cross (anti-tunneling). It is then allowed a
    // small, bounded penetration past the last surface so the contact constraint
    // actually ACTIVATES: that gives the LCP a real normal force, and SOFA's
    // FrictionContactConstraint (mu) does the stick/slip for us. No friction math
    // here -- parking the ghost outside the surface is exactly what used to zero
    // the normal force and make the tool skate.
    // Only the (invisible) ghost penetrates; the LCP still holds the instrument
    // at contactDistance, so nothing visibly sinks into the surface.
    const double maxPen = d_sweepPenetration.getValue();
    sofa::type::Vec3d proxy = m_prevGhost;
    sofa::type::Vec3d advance(0, 0, 0);
    sofa::type::Vec3d rem = target - proxy;
    sofa::type::Vec3d penNormal(0, 0, 0); // normal of the surface we end up resting on
    double penDepth = 0.0;                // signed, <= 0, clamped to -maxPen
    bool clampedThisFrame = false;

    for (int iter = 0; iter < 3; ++iter)
    {
        if (rem.norm() < 1e-9)
            break;

        double tHit = 0.0;
        sofa::type::Vec3d n(0, 0, 0);
        if (!sweepQueryNearest(origins, advance, rem, tHit, n))
        {
            // No surface ahead: take the whole remaining motion.
            proxy += rem;
            advance += rem;
            break;
        }

        // Advance right up to the surface.
        proxy += rem * tHit;
        advance += rem * tHit;
        clampedThisFrame = true;

        if (n.norm2() < 1e-18)
            break; // degenerate triangle: stop here rather than slide wrongly

        // Split what the hand still wants about the contact normal.
        const sofa::type::Vec3d rem2 = target - proxy;
        const double dn = sofa::type::dot(rem2, n); // < 0 means heading into the surface
        penNormal = n;
        penDepth = std::max(dn, -maxPen);           // bounded penetration (0 if moving outward)
        if (penDepth > 0.0)
            penDepth = 0.0;

        // Keep sweeping the tangential part so a sideways slide cannot tunnel
        // into a *different* obstacle. Friction is SOFA's job, not ours.
        rem = rem2 - n * dn;
    }

    // Record (do NOT apply) the sink past the resting surface. It is added only
    // when writing d_position; m_prevGhost keeps the clean, surface-anchored proxy
    // so the offset stays a constant rather than integrating frame over frame.
    if (penNormal.norm2() > 1e-18)
        m_penetrationOffset = penNormal * penDepth;

    if (clampedThisFrame)
    {
        d_sweepHitCount.setValue(d_sweepHitCount.getValue() + 1);
        // Throttled visibility (msg_info is muted by default; use printf).
        const int c = d_sweepHitCount.getValue();
        if (!m_wasClamped || (c % 200 == 0))
            printf("[HapticDriver sweep] clamp #%d: ghost pinned at surface (target was %.3f %.3f %.3f)\n",
                   c, target[0], target[1], target[2]);
        fflush(stdout);
    }
    m_wasClamped = clampedThisFrame;

    return proxy;
}

void SOFAHapticDevice::updateLookAhead(const sofa::type::Vec3d& rawTarget)
{
    if (!m_intersection)
        return;

    if (d_lookAhead.getValue())
    {
        // Per-frame device displacement (SOFA units) ~ speed*dt; use the raw
        // device target so proxy clamping doesn't hide fast motion.
        const double motion = (rawTarget - m_prevRawTarget).norm();
        double extra = std::min(d_lookAheadMax.getValue(), d_lookAheadGain.getValue() * motion);
        if (extra < 0.0)
            extra = 0.0;
        // Light EMA to avoid frame-to-frame flicker from device jitter.
        m_lookAheadExtra = 0.5 * extra + 0.5 * m_lookAheadExtra;
        const double alarm = m_baseAlarm + m_lookAheadExtra;
        m_intersection->setAlarmDistance(alarm);
        d_currentAlarm.setValue(alarm);
        m_alarmInflated = true;

        // Throttled visibility (~once/sec at 100 FPS); single device instance.
        static int logFrame = 0;
        if ((++logFrame % 100) == 0)
        {
            printf("[HapticDriver lookAhead] motion=%.3f alarm=%.3f (base %.3f)\n", motion, alarm, m_baseAlarm);
            fflush(stdout);
        }
    }
    else if (m_alarmInflated)
    {
        // Toggled off: restore the scene alarmDistance exactly once.
        m_intersection->setAlarmDistance(m_baseAlarm);
        d_currentAlarm.setValue(m_baseAlarm);
        m_lookAheadExtra = 0.0;
        m_alarmInflated = false;
    }
}

void SOFAHapticDevice::updateVelocityBias(const sofa::type::Vec3d& rawDelta)
{
    if (!m_velBias)
        return;

    const double len = rawDelta.norm();
    if (len < 1e-9)
    {
        m_velBias->setTravel(sofa::type::Vec3(0, 0, 0), 0.0);
        return;
    }

    // Reach ahead by what the device covered last frame. Motion is continuous at
    // 100 Hz so that predicts this frame well; the margin covers acceleration,
    // since under-reaching means tunneling while over-reaching only costs a few
    // (inert) contacts. The component clamps this to its own reachAheadMax.
    constexpr double accelMargin = 1.5;
    m_velBias->setTravel(sofa::type::Vec3(rawDelta[0] / len, rawDelta[1] / len, rawDelta[2] / len),
                         len * accelMargin);
}

sofa::type::Quat<double> SOFAHapticDevice::deviceEulerToQuat(double rx, double ry, double rz) const
{
    const double s = m_angleScale.load();
    return sofa::type::Quat<double>::createQuaterFromEuler(sofa::type::Vec3d(rx * s, ry * s, rz * s));
}

void SOFAHapticDevice::computeHapticWrench(
    double rawX, double rawY, double rawZ,
    double rotX, double rotY, double rotZ,
    double& fx, double& fy, double& fz,
    double& tx, double& ty, double& tz)
{
    fx = fy = fz = tx = ty = tz = 0.0;
    if (!m_forceFeedback) return;

    const double scale = m_scale.load();

    // Same device->SOFA mapping as handleEvent: scaled position + offset, scaled
    // orientation. Evaluating the LCP at the offset position matters: the ghost
    // gets the offset, so the violations must be shifted from the same pose.
    const sofa::type::Vec3d pos(rawX * scale + m_offset[0].load(),
                                rawY * scale + m_offset[1].load(),
                                rawZ * scale + m_offset[2].load());
    const sofa::type::Transform<SReal> world_H_tool(pos, deviceEulerToQuat(rotX, rotY, rotZ));

    // THIS IS THE KEY: the LCP mini-solve happens here at 1000 Hz, returning the
    // full 6-DOF wrench (force + torque = J^T lambda on the instrument frame).
    const sofa::type::SpatialVector<SReal> V(sofa::type::Vec3d(0,0,0), sofa::type::Vec3d(0,0,0)); // unused by LCPForceFeedback
    sofa::type::SpatialVector<SReal> W(sofa::type::Vec3d(0,0,0), sofa::type::Vec3d(0,0,0));
    m_forceFeedback->computeWrench(world_H_tool, V, W);

    // Reciprocity: positions are scaled up going in, so forces are scaled down
    // coming out -- perceived stiffness stays independent of the motion
    // scaling. Device and SOFA frames are axis-aligned, so components map 1:1.
    //
    // TORQUES ARE DIFFERENT: sim torque units are (sim force x sim LENGTH), so
    // the old tau/angleScale mapping was wrong by orders of magnitude
    // (hardware-measured: 2.4-8.4 N.m commanded at 0.08-0.18 N of contact --
    // it ground the flotor). The energy-consistent mapping follows from
    // device work = sim work / scale^2 (which the force path implies):
    //   tau_dev * dTheta_dev = tau_sim * dTheta_sim / scale^2
    //   dTheta_sim = angleScale * dTheta_dev
    //   => tau_dev = tau_sim * angleScale / scale^2   (~9e-6 at 750/5)
    // torqueScale is that factor as an explicit, scene-tunable Data (default
    // 1e-5): raise it deliberately for stronger torque feel ONLY after the
    // haptic_log Tq columns confirm sane magnitudes (target: a full 8 N tip
    // press ~0.1-0.3 N.m).
    const double torqueScale = m_torqueScale.load();
    const sofa::type::Vec3d& F = W.getForce();
    const sofa::type::Vec3d& T = W.getTorque();
    fx = F[0] / scale;       fy = F[1] / scale;       fz = F[2] / scale;
    tx = T[0] * torqueScale; ty = T[1] * torqueScale; tz = T[2] * torqueScale;
}

void SOFAHapticDevice::handleEvent(sofa::core::objectmodel::Event* event) {
    if (dynamic_cast<sofa::simulation::AnimateBeginEvent*>(event)) {
        // Now handleEvent ONLY updates the GHOST position in SOFA
        double x, y, z;
        GetPosition(&x, &y, &z);

        double u, v, w;
        GetOrientation(&u, &v, &w);

        // Rotation-mapping diagnostic: the MLHI docs are ambiguous about which of
        // values[3..5] is roll vs pitch (position docs say [roll,pitch,yaw] with
        // roll about y; the axis enum says index 3 = X rotation). Rotate ONE axis
        // at a time and read which component moves. Throttled; prints only while
        // the handle is actually rotated.
        static int rotLog = 0;
        if ((std::abs(u) > 0.01 || std::abs(v) > 0.01 || std::abs(w) > 0.01) && (++rotLog % 100) == 0)
        {
            printf("[HapticDriver rot] device rad = (%.3f, %.3f, %.3f) -> applied as rotations about SOFA x,y,z\n", u, v, w);
            fflush(stdout);
        }

        // Apply position offset
        const sofa::type::Vec3d& offset = d_positionOffset.getValue();
        sofa::type::Vec3d target(x + offset[0], y + offset[1], z + offset[2]);
        const sofa::type::Vec3d rawTarget = target; // pre-sweep raw device position

        if (!m_sweepInitialized)
        {
            // First frame: seed only, never sweep (matches previous behavior)
            m_prevGhost = target;
            m_penetrationOffset = sofa::type::Vec3d(0, 0, 0);
            m_prevRawTarget = rawTarget;
            m_sweepInitialized = true;
        }
        else
        {
            if (d_enableSweep.getValue())
            {
                if (!m_obstaclesBuilt)
                    buildObstacleLists(); // lazy: collision models exist by now
                target = applySweep(target); // returns the CLEAN, surface-anchored proxy
            }
            else
            {
                m_penetrationOffset = sofa::type::Vec3d(0, 0, 0);
            }
            // Both of these must happen BEFORE collision detection runs this step.
            updateLookAhead(rawTarget);
            updateVelocityBias(rawTarget - m_prevRawTarget);
        }

        // Write the ghost sunk just past the surface (activates the contact so SOFA
        // produces normal force -> friction), but remember the CLEAN proxy: storing
        // the sunk position would make the offset integrate and drive the ghost
        // straight through the geometry.
        Coord& posDevice = sofa::helper::getWriteOnlyAccessor(d_position);
        posDevice.getCenter() = target + m_penetrationOffset;
        // Orientation follows the handle (scaled); the spring's angularStiffness
        // drags the instrument's rotation along. The sweep clamps only the center
        // translation -- rotation-induced point motion is not swept (documented).
        posDevice.getOrientation() = deviceEulerToQuat(u, v, w);
        m_prevGhost = target;         // CLEAN (no penetration) -> no accumulation
        m_prevRawTarget = rawTarget;  // track raw device motion for look-ahead
    }
}

} // namespace
