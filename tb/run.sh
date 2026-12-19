#!/usr/bin/env bash
# Run the block and engine tests with Icarus Verilog (12 or later). Needs Python 3 for the assembler.
#   bash tb/run.sh                     all tests of tb/tb.f
#   bash tb/run.sh tb_crc_unit ...     only these
#   SEED=7 JOBS=8 bash tb/run.sh       other random seed; tests in parallel (default 4)
# Logs: tb/build/<test>/sim.log. Exit status 1 if any test fails.
set -uo pipefail
cd "$(dirname "$0")/.."
B=tb/build; rm -rf "$B"; mkdir -p "$B/hex"
for p in firmware/*.pasm; do
  "${PYTHON:-python3}" -I tools/peasm.py "$p" --words 128 -o "$B/hex/$(basename "$p" .pasm).hex" >/dev/null || exit 1
done
cp tb/unit/*.hex "$B/hex/"

list() { sed 's/#.*//' tb/tb.f | tr -d '\r' | grep '\.v'; }
run_one() {
  local t="$1" d="$B/$1" ok=FAIL
  mkdir -p "$d"; cp "$B"/hex/*.hex "$d/"
  if iverilog -g2012 -I tb/models -s "$t" -o "$d/sim.vvp" src/*.v $(list) > "$d/sim.log" 2>&1; then
    # a test passes only if it prints PASS, prints no FAIL and ends by itself
    (cd "$d" && vvp -n sim.vvp ${SEED:++seed=$SEED} >> sim.log 2>&1) &&
      grep -q PASS "$d/sim.log" && ! grep -q FAIL "$d/sim.log" && ok=PASS
  fi
  printf '%-32s %s\n' "$t" "$ok" | tee "$d/result"
}
export -f run_one list; export B SEED="${SEED:-}"

if [[ $# -gt 0 ]]; then tests=("$@"); else mapfile -t tests < <(list | grep -o 'tb_[a-z0-9_]*\.v$' | sed 's/\.v$//'); fi
printf '%s\n' "${tests[@]}" | xargs -P "${JOBS:-4}" -I{} bash -c 'run_one {}'
pass=$(cat "$B"/*/result | grep -c 'PASS$')
echo "$pass of ${#tests[@]} tests pass"
[[ $pass -eq ${#tests[@]} ]]
