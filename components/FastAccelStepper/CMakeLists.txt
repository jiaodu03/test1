file(GLOB_RECURSE FASTACCEL_SRCS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cc"
)

idf_component_register(
    SRCS ${FASTACCEL_SRCS}
    INCLUDE_DIRS "src"
    REQUIRES
        driver
)
