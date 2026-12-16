#!/bin/zsh
# v6 scoring batch (registered in 103d00c). Simulation only.
source env.sh
for a in 40 48 56 64 72 80 88 96; do b=$((a+7)); [ $b -gt 99 ] && b=99; $PY seed_sweep.py v6 $a $b & done; wait
$PY evaluate_localisation.py results/raw/bristol.npz bristol_motor_speedway pf seed=0 filter=v6 &
$PY evaluate_localisation.py results/raw/bristol.npz bristol_motor_speedway pf seed=1 filter=v6 &
$PY evaluate_localisation.py results/raw/bristol.npz bristol_motor_speedway pf seed=2 filter=v6 &
$PY evaluate_localisation.py results/raw/spa.npz spa_francorchamps pf seed=0 filter=v6 &
$PY evaluate_localisation.py results/raw/rbr.npz red_bull_ring pf seed=0 filter=v6 &
wait
run() { $PY drive_localised.py red_bull_ring 8.0 $1 _v8 140 $2 seed=$3; }
n=0
for spec in $(for s in $(seq 9 20); do for f in v6 v4; do echo "8.5:$f:$s"; done; done; for ay in 6.0 7.0; do for s in $(seq 9 14); do for f in v6 v4; do echo "$ay:$f:$s"; done; done; done); do
  parts=(${(s/:/)spec}); run ${parts[1]} ${parts[2]} ${parts[3]} &
  n=$((n+1)); if [ $((n % 8)) -eq 0 ]; then wait; fi
done
wait
echo V6_DONE
