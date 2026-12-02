#!/bin/bash
# Offline checks before a commit: no hardware, no model calls, about 15 s.
#   1. every Python file compiles          2. the skill catalog matches the code and docs/skills*.md
#   3. config/workflow.json and config/scene.json are valid       4. offline tests (planning regressions, collision checks, pose and in-cup decisions, ...)
#   5. shell scripts parse
. "$(dirname "$0")/env.sh"
fail=0
step() { echo "── $1"; shift; "$@" || { echo "✗ failed"; fail=1; }; }
step "compile"       "$R1_PY" -m compileall -q src scripts tests
step "skill catalog" "$R1_PY" -m r1task.real.skill_catalog --check
step "workflow"      "$R1_PY" -c "from r1task.real import workflow as w; import sys; bad = w.validate(w.load()); print('\n'.join(bad) or 'config/workflow.json: valid'); sys.exit(bool(bad))"
step "scene"         "$R1_PY" -m r1task.real.scene
step "offline tests" "$R1_PY" -m unittest discover -s tests -p 'test_*.py'
for f in scripts/*.sh scripts/py; do bash -n "$f" || { echo "✗ syntax error in $f"; fail=1; }; done
[ $fail = 0 ] && echo "✓ all checks passed" || echo "✗ some checks failed"
exit $fail
