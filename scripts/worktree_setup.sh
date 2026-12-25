#!/bin/sh
exec "${GRIPLAB_PYTHON:-python}" "$(dirname "$0")/worktree_setup.py" "$@"
