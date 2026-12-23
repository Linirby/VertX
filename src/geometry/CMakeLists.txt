add_library(lili_geometry OBJECT
    circle_shape.cpp
    line_shape.cpp
    rect_shape.cpp
)
add_library(lili::geometry ALIAS lili_geometry)

target_include_directories(lili_geometry
    PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src>
)
