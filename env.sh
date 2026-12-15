# Source this from the repository root. Uses the simulator's own environment
# without installing into it; set RR if the checkout is somewhere else.
export RR=${RR:-$(cd .. && pwd)/roboracer_sim}
export PYTHONPATH=$RR/src:$RR/examples:$(pwd)
export PY=$RR/.venv/bin/python
