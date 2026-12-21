---
description: Audit uncommitted changes to remove AI slop, dead code, and out-of-scope edits before committing.
---

# `/deslop` — Pre-Commit Diff Audit

1. **Inspect uncommitted changes:**
   ```bash
   git status -s
   git diff
   ```
2. **Clean up slop in modified files only:**
   - Remove unused imports, dead variables, and unreachable branches.
   - Delete redundant comments that merely restate what the code does; keep meaningful *why* comments and existing docstrings.
   - Remove excessive `try/except` wrappers, speculative fallbacks, or redundant validation added outside CRA safety boundaries.
   - Collapse duplicated blocks within the diff into one direct helper or loop if genuinely repeated.
   - Revert unrelated formatting, whitespace, or style changes outside the task scope.
3. **Simplify without changing behavior:**
   - Flatten unnecessary nesting with early returns; keep functions focused and direct.
4. **Verify nothing broke:**
   - **Inside `cra-humble` container (C++/ROS 2 packages):**
     - `colcon build --symlink-install --packages-select <pkg> --cmake-args -DCMAKE_BUILD_TYPE=Release`
     - `colcon test --packages-select <pkg>`
     - Python/ROS lint & native tests: `pytest src/planning/test/native src/simulation/test` and `ament_flake8` / `ament_pep257`
     - C++ formatting check (in `src/planning/`): `clang-format --dry-run --Werror <changed_files>`
   - **On host (without ROS 2/MuJoCo headers):**
     - Run `python3 -c "import ast; ast.parse(open('<file>').read())"` and `yaml.safe_load` on edited Python/YAML files, and explicitly report that C++/ROS checks remain unverified until built in `cra-humble`.
5. **Report concisely:**
   - List each cleaned item (file + what was removed/simplified) and the exact command output of checks run.
