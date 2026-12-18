"""Check modules from the ament install used by launch."""

import importlib.machinery
from pathlib import Path
import sys
import os
import unittest

from ament_index_python.packages import get_package_prefix


class PlanningPackageInstallationTests(unittest.TestCase):
    def test_install_contains_runtime_visualizer_and_tools(self):
        prefix = Path(get_package_prefix("planning"))
        installed_paths = [
            entry for entry in sys.path
            if entry and Path(entry).is_relative_to(prefix)
        ]
        spec = importlib.machinery.PathFinder.find_spec("planning", installed_paths)
        self.assertIsNotNone(spec, f"Planning Python package missing under {prefix}")
        package_dir = Path(spec.origin).parent
        for module in (
            "visualization/planning_visualizer.py",
            "diagnostics/rrt_replay.py",
            "offline/gng_workspace.py",
            "offline/joint_graph.py",
            "offline/generate_workspace.py",
            "offline/visualize_workspace.py",
        ):
            with self.subTest(module=module):
                self.assertTrue((package_dir / module).is_file())

        for executable in ('planning_node', 'collision_filter', 'path_planner', 'planning_debug'):
            with self.subTest(executable=executable):
                path = prefix / 'lib/planning' / executable
                self.assertTrue(path.is_file() and os.access(path, os.X_OK), str(path))
        self.assertFalse((package_dir / 'planning_node.py').exists(),
                         'Stale Python runtime remains in install; use a clean install')

        native = importlib.machinery.PathFinder.find_spec("cra_planning_native", installed_paths)
        self.assertIsNotNone(native, f"Planning C++ module missing under {prefix}")


if __name__ == "__main__":
    unittest.main()
