#include <sofa/core/ObjectFactory.h>
#include "SOFAHapticDevice.h"
#include "SubsteppedAnimationLoop.h"
#include "VelocityBiasedDistance.h"

// Modern (v24.12+) plugin registration: components are registered through the
// registerObjects() entrypoint, which the PluginManager calls exactly once.
// Registering inside initExternalModule() (the old style) made every extra
// load of the .so re-register -> "Class already registered" warnings and a
// "No component has been registered" complaint from RequiredPlugin.

extern "C" {

    SOFA_EXPORT_DYNAMIC_LIBRARY void initExternalModule()
    {
        static bool first = true;
        if (first)
        {
            first = false;
            printf("HapticDriver Plugin Loaded!\n");
        }
    }

    SOFA_EXPORT_DYNAMIC_LIBRARY void registerObjects(sofa::core::ObjectFactory* factory)
    {
        factory->registerObjects(sofa::core::ObjectRegistrationData("Custom Haptic Device Driver")
            .add< sofa::component::controller::SOFAHapticDevice >()
            .addAlias("MyHapticDriver")
            .addAlias("HapticDriver"));

        factory->registerObjects(sofa::core::ObjectRegistrationData("FreeMotionAnimationLoop with physics substeps (anti-tunneling)")
            .add< sofa::component::animationloop::SubsteppedAnimationLoop >());

        factory->registerObjects(sofa::core::ObjectRegistrationData("LocalMinDistance that reaches further along the tool's travel direction")
            .add< sofa::component::collision::detection::intersection::VelocityBiasedDistance >());
    }

    SOFA_EXPORT_DYNAMIC_LIBRARY const char* getModuleName()
    {
        return "HapticDriver";
    }

    SOFA_EXPORT_DYNAMIC_LIBRARY const char* getModuleVersion()
    {
        return "0.1";
    }

    SOFA_EXPORT_DYNAMIC_LIBRARY const char* getModuleLicense()
    {
        return "LGPL";
    }

    SOFA_EXPORT_DYNAMIC_LIBRARY const char* getModuleDescription()
    {
        return "A custom driver for magnetic levitation haptics";
    }

    SOFA_EXPORT_DYNAMIC_LIBRARY const char* getModuleComponentList()
    {
        return "SOFAHapticDevice,SubsteppedAnimationLoop,VelocityBiasedDistance";
    }
}
