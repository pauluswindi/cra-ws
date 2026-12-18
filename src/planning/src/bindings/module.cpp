#include <mujoco/mujoco.h>
#include <pybind11/pybind11.h>

#include <stdexcept>

void bindVisualization(pybind11::module_& module);
void bindResearch(pybind11::module_& module);

// Python exposes presentation helpers and the native runtime for research.
// The ROS executable calls planning_core directly, without this module.
PYBIND11_MODULE(cra_planning_native, module) {
    if (mj_version() != mjVERSION_HEADER) {
        throw std::runtime_error("MuJoCo runtime and binding headers use different SDK versions");
    }
    bindVisualization(module);
    bindResearch(module);
}
