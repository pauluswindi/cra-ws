#pragma once

#include "planning/collision/collision_context.hh"
#include <pybind11/pybind11.h>

namespace planning::python {

// Read compatibility objects only on the calling thread. Returned contexts own
// all mutable model/data arrays and contain no Python references or callbacks.
std::unique_ptr<CollisionContext> captureContext(const pybind11::object& checker);

}  // namespace planning::python
