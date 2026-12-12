# Sourced by the other scripts: sets PYTHON to the Windows Python.
# From PowerShell, `bash` is WSL, which has no `python` and can't open COM ports, but it can run the
# Windows python.exe of whichever conda env is active. Git Bash has `python` directly.
if command -v python.exe >/dev/null 2>&1; then
    PYTHON=python.exe
elif command -v python >/dev/null 2>&1; then
    PYTHON=python
else
    echo "no python found: activate the conda env first" >&2
    exit 1
fi
