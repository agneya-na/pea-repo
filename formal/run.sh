#!/bin/sh
# Formal proofs: unbounded, by k-induction. Needs yosys, yosys-smtbmc and z3, or
#   pip install yowasp-yosys z3-solver
cd "$(dirname "$0")" || exit 1
Y=$(command -v yosys || command -v yowasp-yosys)
S=$(command -v yosys-smtbmc || command -v yowasp-yosys-smtbmc)
mkdir -p build
fail=0
prove() {   # name, top, depth, parameters, files...
  name=$1; top=$2; depth=$3; par=$4; shift 4
  "$Y" -q -w "Replacing memory" -p "read_verilog -formal $*; ${par:+chparam $par $top;} prep -top $top -flatten; async2sync; memory_map; opt -full; dffunmap; setundef -undriven -anyseq; write_smt2 -wires build/$name.smt2" || { echo "FAIL  $name (synthesis)"; fail=1; return; }
  if "$S" -s z3 -t "$depth" build/$name.smt2 > build/$name.bmc.log 2>&1 &&
     "$S" -s z3 -i -t "$depth" build/$name.smt2 > build/$name.ind.log 2>&1; then
    echo "PROVED $name"
  else
    echo "FAIL   $name (see build/$name.*.log)"; fail=1
  fi
}
prove fifo fifo_check 4 "" fifo.v ../src/pe_fifo.v
for w in 5 8 15 16 24 32; do
  prove crc$w crc_check 3 "-set W $w" crc.v ../src/pe_crc.v
done
[ "$1" = quick ] || prove isolation isolation_check 5 "" isolation.v ../src/pe_pair.v
exit $fail
