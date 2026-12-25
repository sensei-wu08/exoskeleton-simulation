$ErrorActionPreference = 'Stop'
$python = if ($env:GRIPLAB_PYTHON) { $env:GRIPLAB_PYTHON } else { 'python' }
& $python (Join-Path $PSScriptRoot 'worktree_setup.py') @args
exit $LASTEXITCODE
