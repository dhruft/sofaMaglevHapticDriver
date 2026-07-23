#include "SubsteppedAnimationLoop.h"

#include <sofa/core/ObjectFactory.h>
#include <chrono>
#include <cstdio>

namespace sofa::component::animationloop
{

SubsteppedAnimationLoop::SubsteppedAnimationLoop()
    : d_substeps(initData(&d_substeps, 1u, "substeps",
        "Physics substeps per frame. 1 = stock FreeMotionAnimationLoop. Raise until "
        "the per-substep cost (see reportTiming) times the tool speed stays under alarmDistance"))
    , d_reportTiming(initData(&d_reportTiming, true, "reportTiming",
        "Print measured frame and per-substep cost once per second (this is the number that sizes everything)"))
{
}

void SubsteppedAnimationLoop::step(const sofa::core::ExecParams* params, SReal dt)
{
    // Resolve dt ourselves. The parent treats dt==0 as "use the scene dt", so
    // passing 0 down would make every substep integrate a FULL dt instead of dt/N.
    if (dt == 0)
        dt = getContext()->getDt();

    unsigned int n = d_substeps.getValue();
    if (n < 1u)
        n = 1u;

    const SReal sub = dt / static_cast<SReal>(n);

    const auto t0 = std::chrono::high_resolution_clock::now();

    // Each iteration is a complete ordinary physics step at dt/N: free motion,
    // collision detection, constraint solve. AnimateBeginEvent fires inside, so
    // the haptic driver re-samples the device and the tool advances a little at
    // a time along the real hand path.
    for (unsigned int i = 0; i < n; ++i)
        FreeMotionAnimationLoop::step(params, sub);

    const auto t1 = std::chrono::high_resolution_clock::now();

    if (d_reportTiming.getValue())
    {
        m_accumMs += std::chrono::duration<double, std::milli>(t1 - t0).count();
        m_accumFrames += 1;
        m_accumSubsteps += n;

        // Report roughly once per second of simulated time.
        if (m_accumFrames >= static_cast<unsigned int>(1.0 / (dt > 0 ? dt : 0.01)))
        {
            const double msPerFrame = m_accumMs / m_accumFrames;
            const double msPerSubstep = m_accumMs / m_accumSubsteps;
            printf("[Substepped] substeps=%u  frame=%.2f ms (%.0f FPS)  per-substep=%.3f ms\n",
                   n, msPerFrame, msPerFrame > 0.0 ? 1000.0 / msPerFrame : 0.0, msPerSubstep);
            fflush(stdout);
            m_accumMs = 0.0;
            m_accumFrames = 0;
            m_accumSubsteps = 0;
        }
    }
}

} // namespace sofa::component::animationloop
