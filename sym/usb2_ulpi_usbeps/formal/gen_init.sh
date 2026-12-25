#!/usr/bin/env bash
# Initial state for the usb2_ulpi_usbeps formal harness: the device right
# after a successful HS attach + enumeration, taken from a real simulation.
#
#  1. sym/usb2_core testbench (iverilog) with +enum_only: PHY init, bus reset
#     with the HS chirp handshake, Windows-like enumeration, SET_ADDRESS(2Ah),
#     SET_CONFIGURATION(1); stops on an idle bus 2 us after an SOF. FST dump.
#  2. yosys replays the inputs of tb_usb2_core.dut.usb2_ulpi_usbeps from the
#     FST up to that time (sim -r, outputs compared with the FST) and writes
#     the final state back as init values (sim -w).
#  3. usb2_ulpi_usbeps (flattened, without blk_mem_gen_usb, which the harness
#     replaces by its own BRAM model) is written to dut_init.il, read by
#     usb2_ulpi_usbeps.sby.
#
# Same RTL as the formal run: lib/usb, lib/cc, lib/mem, lib/bus, with the
# simulation models of sym/usb2_core/sim_models.v (ram_sxp, vio_usb, BRAM).
# Rerun after any RTL change in the DUT.
set -euo pipefail
YOSYS=${YOSYS:-/tools/oss-cad-suite/bin/yosys}

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd "$HERE/../../.." && pwd)
TBDIR=$ROOT/sym/usb2_core
B=$HERE/build_init
mkdir -p "$B"

echo "== 1. iverilog: attach + HS chirp + enumeration"
"$TBDIR/run_iverilog.sh" --vcd=all --fst +enum_only +no_reset2 > "$B/tb.log" 2>&1 || {
  tail -20 "$B/tb.log"; echo "testbench failed"; exit 1; }
grep -q "^PASS tb_usb2_core" "$B/tb.log" || { tail -20 "$B/tb.log"; exit 1; }
cp "$TBDIR/build/iverilog/tb_usb2_core.fst" "$B/enum.fst"
T=$(sed -n 's/^ENUM_ONLY_DONE time_ps=\([0-9]*\).*/\1/p' "$B/tb.log")
grep "^ENUM_ONLY_DONE" "$B/tb.log"
# stop on a sample point of the dump: last phy_clk posedge before T + 1 ns
TS=$(( T - 2000 ))

echo "== 2. yosys: replay up to ${TS} ps, write back the state"
L=$ROOT/lib
cat > "$B/init_state.ys" <<EOF
read_verilog -sv -I $L/usb $HERE/init_models.v
read_verilog -sv -I $L/usb \
  $L/usb/usb2_ulpi_usbeps.v $L/usb/usb2_phy_chirp.v $L/usb/usb2_tran_if.v \
  $L/usb/usb_rom_descriptors.v $L/usb/usb_crc16_8_invr.v $L/usb/usb_crc5_11_inv.v \
  $L/usb/usb_fe_axis_rx.v $L/usb/usb_fe_axis_tx.v \
  $L/cc/axis_opt_cc_fifo.v $L/cc/axis_cc_fifo.v $L/cc/cc_counter.v $L/cc/synchronizer.v \
  $L/bus/alrdwr_to_bram.v $L/bus/axis_pipeline_mover.v $L/bus/axis_opt_pipeline.v \
  $L/mem/axis_fifo_trd.v $L/mem/axis_fifo.v
chparam -set AUX_BUS_RX 3 -set AUX_BUS_TX 3 -set USDR_PID 57001 -set ULTRA_SCALE 0 usb2_ulpi_usbeps
setattr -mod -set keep_hierarchy 1 blk_mem_gen_usb
hierarchy -check -top usb2_ulpi_usbeps
proc
flatten
opt_clean
memory -nomap
memory_nordff
opt_clean
sim -r $B/enum.fst -scope tb_usb2_core.dut.usb2_ulpi_usbeps -stop ${TS}ps -zinit -sim -fst $B/replay.fst -w -q usb2_ulpi_usbeps
select -module usb2_ulpi_usbeps
select -clear
write_rtlil -selected $B/dut_init_all.il
select usb2_ulpi_usbeps
write_rtlil -selected $HERE/dut_init.il
EOF
"$YOSYS" -l "$B/init_state.log" -q "$B/init_state.ys"

echo "== 3. compare the replay with the iverilog run (DUT outputs, 10 us .. end)"
fst2vcd -f "$B/enum.fst" -o "$B/enum.vcd" > /dev/null
fst2vcd -f "$B/replay.fst" -o "$B/replay.vcd" > /dev/null
python3 "$HERE/compare_replay.py" "$B/enum.vcd" tb_usb2_core.dut.usb2_ulpi_usbeps \
  "$B/replay.vcd" usb2_ulpi_usbeps 10000000 "$TS"
rm -f "$B/enum.vcd" "$B/replay.vcd"
echo "wrote $HERE/dut_init.il"
