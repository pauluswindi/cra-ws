# Anti-AI Slop Rules

1. **Minimal Diff:** Edit only the lines and files requested. Never refactor, rename, or reformat code outside the task scope.
2. **No Over-Engineering:** Never add new wrappers, classes, abstractions, or helper functions for single-use logic.
3. **No Obvious Comments:** Never write comments explaining *what* the code does. Comment *why* only when the logic is non-obvious.
4. **No Defensive Bloat:** Never add redundant `try/except`, fallbacks, or validation for impossible states; let errors surface clearly during development.
5. **Read Before Edit:** Never guess file contents, paths, APIs, or parameters. Read the actual source file first.
6. **Verify Before Claiming Done:** Never claim a change works before running the relevant build/test and reading its output. If it cannot be run, state explicitly that it is untested.
7. **Clean Technical Writing:** In docs, READMEs, and reports, get straight to the point without filler or hype words (e.g., "crucial", "revolutionary", "seamless", "robust", "delve").
