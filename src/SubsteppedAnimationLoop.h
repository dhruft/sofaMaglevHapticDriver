#pragma once

#include <sofa/component/animationloop/FreeMotionAnimationLoop.h>

namespace sofa::component::animationloop
{

/**
 * FreeMotionAnimationLoop that runs several smaller physics steps per frame.
 *
 * Why: collision detection only ever tests discrete poses. At scale=750 a 1 m/s
 * hand moves ~7.5 SOFA units per frame, so a single step can start outside a body
 * and end deep inside it without any sampled pose landing in the contact band --
 * no constraint is created and the tool passes through.
 *
 * Running N smaller steps keeps every advance small enough for detection to see,
 * so SOFA's own contact + friction resolve each one normally. Each substep is a
 * complete, ordinary physics step at dt/N -- nothing is approximated.
 *
 * Because the substep fires AnimateBeginEvent, the haptic driver re-reads the
 * device inside every substep, so the tool follows the real hand path in small
 * increments. No interpolation is needed.
 *
 * See SUBSTEPPING.md for the sizing maths (what N and the measured cost mean).
 */
class SubsteppedAnimationLoop : public FreeMotionAnimationLoop
{
public:
    SOFA_CLASS(SubsteppedAnimationLoop, FreeMotionAnimationLoop);

    Data<unsigned int> d_substeps;    ///< physics substeps per frame (1 = stock behaviour)
    Data<bool> d_reportTiming;        ///< print measured frame/substep cost once per second

    void step(const sofa::core::ExecParams* params, SReal dt) override;

protected:
    SubsteppedAnimationLoop();

private:
    // Rolling timing accumulators (for the once-per-second report).
    double m_accumMs = 0.0;
    unsigned int m_accumFrames = 0;
    unsigned int m_accumSubsteps = 0;
};

} // namespace sofa::component::animationloop
