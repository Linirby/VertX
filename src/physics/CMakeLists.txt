add_library(lili_physics OBJECT
    collision/narrowphase/narrowphase_rect.cpp
    collision/narrowphase/narrowphase_circle.cpp
    collision/narrowphase/narrowphase_dispatch.cpp
    collision/narrowphase/narrowphase_mixed.cpp

    collision/rect_tree.cpp
    collision/solver.cpp
    collision/types.cpp

    collision_rules.cpp
    collision_system.cpp
    dynamic_body_system.cpp
    movement_system.cpp
)
add_library(lili::physics ALIAS lili_physics)

target_include_directories(lili_physics
    PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src>
)

target_link_libraries(lili_physics PUBLIC lili_core lili_ecs lili_geometry)
