cmake_minimum_required(VERSION 3.22.1)
project(trainsim LANGUAGES CXX)
add_library(trainsim SHARED engine.cpp scene.cpp ui.cpp
    trainz_mod.cpp
)
find_library(log-lib log)
find_library(gles3-lib GLESv3)
target_link_libraries(trainsim ${log-lib} ${gles3-lib})
