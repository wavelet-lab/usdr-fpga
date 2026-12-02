# Selects the cordic_1 implementation for xsim testbench scripts. Source after Vivado
# settings64.sh with ROOT_DIR and BUILD_DIR set, run from BUILD_DIR:
#   CORDIC=netlist  generated IP simulation netlist (default; CORDIC_NETLIST overrides the path)
#   CORDIC=dpi      sym/lib/cordic_1_sym.v + Xilinx bit-accurate C model (bit exact, no IP needed)
#   CORDIC=model    sym/lib/cordic_1_sym.v pure Verilog (not bit exact, +-1 LSB on ~8% of words)
# Provides: cordic_1_compile (xvlog into work), CORDIC_XELAB (extra xelab options).
CORDIC=${CORDIC:-netlist}
CORDIC_NETLIST=${CORDIC_NETLIST:-$ROOT_DIR/hw/usdr/usdr/usdr.gen/sources_1/ip/cordic_1/cordic_1_sim_netlist.v}
CORDIC_XELAB=""
case "$CORDIC" in
  netlist|model) ;;
  dpi) source "$ROOT_DIR/sym/lib/cordic_1_dpi.sh"; cordic_1_dpi_build "$BUILD_DIR/cordic_dpi"; CORDIC_XELAB=$CORDIC_1_DPI_XELAB ;;
  *) echo "CORDIC must be netlist, dpi or model"; exit 1 ;;
esac
cordic_1_compile() {
  case "$CORDIC" in
    netlist) xvlog "$CORDIC_NETLIST" ;;
    model)   xvlog "$ROOT_DIR/sym/lib/cordic_1_sym.v" ;;
    dpi)     xvlog -sv -d CORDIC_1_DPI "$ROOT_DIR/sym/lib/cordic_1_sym.v" ;;
  esac > xvlog_cordic.log 2>&1 || { grep ERROR xvlog_cordic.log; echo "cordic_1 ($CORDIC) xvlog failed"; exit 1; }
}
