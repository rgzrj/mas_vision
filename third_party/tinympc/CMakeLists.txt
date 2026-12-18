# TinyMPC (CMU/Barnard, MIT) — 轻量 MPC 求解器，ADMM + Riccati。
# 仅 QP 路径：admm / tiny_api / rho_benchmark（admm 依赖 rho_benchmark 的自适应 rho）。
# 省去 embedded codegen.cpp（无引用）。types.hpp 的 <Eigen.h> 已 patch 为 <Eigen/Dense>。
add_library(tinympcstatic STATIC
    src/tinympc/admm.cpp
    src/tinympc/tiny_api.cpp
    src/tinympc/rho_benchmark.cpp)
set_property(TARGET tinympcstatic PROPERTY POSITION_INDEPENDENT_CODE ON)
# 对外以 <tinympc/tiny_api.hpp> 形式包含；内部头用 quoted 相对包含自解析。
# SYSTEM：消费方（gimbal_planner.cpp）高告警级别下不被 TinyMPC 头的旧式转换/未用参数刷屏。
target_include_directories(tinympcstatic SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
# 复用仓库已建好的 Eigen alias（BaseDependencies.cmake），不写 find_package(Eigen3 REQUIRED)。
target_link_libraries(tinympcstatic PUBLIC Eigen3::Eigen)
target_compile_options(tinympcstatic PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/O2>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-O3>)
# Eigen 头在 C++23 下的 denorm 弃用警告（第三方，静默即可，不影响行为）。
target_compile_definitions(tinympcstatic PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:_SILENCE_CXX23_DENORM_DEPRECATION_WARNING>)
