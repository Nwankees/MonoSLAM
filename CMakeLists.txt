cmake_minimum_required(VERSION 3.16)
project(MonoSLAM VERSION 0.2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(
    OpenCV 4 REQUIRED
    COMPONENTS core imgproc features2d calib3d imgcodecs
)

add_library(visual_odometry src/visual_odometry.cpp)
target_include_directories(visual_odometry PUBLIC include)
target_link_libraries(visual_odometry PUBLIC ${OpenCV_LIBS})

add_executable(mono_vo src/main.cpp)
target_link_libraries(mono_vo PRIVATE visual_odometry)

add_executable(mono_sequence src/sequence.cpp)
target_link_libraries(mono_sequence PRIVATE visual_odometry)

enable_testing()
add_executable(vo_test tests/test_vo.cpp)
target_link_libraries(vo_test PRIVATE visual_odometry)
add_test(NAME synthetic_pose COMMAND vo_test)

add_library(pnp_localization src/pnp.cpp)
target_include_directories(pnp_localization PUBLIC include)
target_link_libraries(pnp_localization PUBLIC ${OpenCV_LIBS})

add_executable(pnp_test tests/test_pnp.cpp)
target_link_libraries(pnp_test PRIVATE pnp_localization)
add_test(NAME synthetic_pnp COMMAND pnp_test)
