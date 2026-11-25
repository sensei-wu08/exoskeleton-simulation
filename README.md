# griplab

Static finger-actuator force calculator on the OpenSim `Wrist_Model`. Given a hand pose, an external load and the actuator's two attachment points, it returns the axial force the actuator must supply, the residual torque it cannot supply, and a pass/fail/unassessed result per limit.

It is not a validated simulation, a motor selection or a safety result.

See `AGENTS.md` for rules and `docs/superpowers/` for the design, plan and schedule. Session state is in `docs/PROGRESS.md`.

## Setup

    conda create -y -n griplab --file env/exo-opensim-win-64.lock.txt
    conda install -y -n griplab --freeze-installed -c opensim-org -c conda-forge pytest scipy
    <env>/python.exe -m pip install --no-deps -e .

`env/griplab-win-64.lock.txt` is the exact resulting environment.

## Tests

    export GRIPLAB_MODEL=/path/to/wrist.osim   # never copied into this repo
    python -m pytest -v                        # OpenSim tests skip without model/opensim
    python -m pytest -v --require-opensim      # skips become failures
