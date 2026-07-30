cmake_minimum_required(VERSION 3.22)
project(HapticDriver)

find_package(Sofa.Core REQUIRED)
find_package(Sofa.Simulation.Core REQUIRED)
find_package(Sofa.Component.Controller REQUIRED)
find_package(Sofa.Component.Haptics REQUIRED)
find_package(Sofa.Component.StateContainer REQUIRED)
find_package(Sofa.Component.AnimationLoop REQUIRED)
find_package(Sofa.Component.Constraint.Lagrangian.Solver REQUIRED)
find_package(Sofa.Component.Collision.Geometry REQUIRED)
find_package(Sofa.Component.Collision.Detection.Intersection REQUIRED)

set(HEADER_FILES
    src/SOFAHapticDevice.h
    src/HapticDriver.h
    src/SubsteppedAnimationLoop.h
    src/VelocityBiasedDistance.h
)

set(SOURCE_FILES
    src/SOFAHapticDevice.cpp
    src/HapticDriver.cpp
    src/SubsteppedAnimationLoop.cpp
    src/VelocityBiasedDistance.cpp
    src/initHapticDriver.cpp
)

add_library(mlhi_api STATIC IMPORTED GLOBAL)
set_target_properties(mlhi_api PROPERTIES
    IMPORTED_LOCATION "${CMAKE_CURRENT_SOURCE_DIR}/lib/libmlhi_api_linux.a"
    INTERFACE_INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/include"
    INTERFACE_LINK_LIBRARIES "pthread;rt"
)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})

target_link_libraries(${PROJECT_NAME} PUBLIC
    Sofa.Core
    Sofa.Simulation.Core
    Sofa.Component.Controller
    mlhi_api
    Sofa.Component.Haptics
    Sofa.Component.StateContainer
    Sofa.Component.AnimationLoop
    Sofa.Component.Constraint.Lagrangian.Solver
    Sofa.Component.Collision.Geometry
    Sofa.Component.Collision.Detection.Intersection
)

# Include path so it finds HapticDriver.h
target_include_directories(${PROJECT_NAME} PUBLIC src)

# Stamp registered components with this plugin's target name. Without it the
# ObjectFactory entries carry an empty target, so RequiredPlugin's
# getEntriesFromTarget("HapticDriver") finds nothing and warns
# "No component has been registered from HapticDriver".
target_compile_definitions(${PROJECT_NAME} PRIVATE SOFA_TARGET=${PROJECT_NAME})

# Install rules
install(TARGETS ${PROJECT_NAME}
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)
