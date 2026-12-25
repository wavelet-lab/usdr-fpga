# Helper for xsim flows using sym/lib/cordic_1_sym.v with `define CORDIC_1_DPI (bit-exact cordic_1).
# Usage: source this file (after Vivado settings64.sh), then
#   cordic_1_dpi_build <build_dir>     # unpacks the Xilinx C model, compiles the DPI library
#   xvlog -sv -d CORDIC_1_DPI .../sym/lib/cordic_1_sym.v ...
#   xelab $CORDIC_1_DPI_XELAB ...
cordic_1_dpi_build() {
  local d=$1 lib="${XILINX_VIVADO}/data/ip/xilinx/cordic_v6_0/cmodel/cordic_v6_0_bitacc_cmodel_lin64.zip"
  local src; src=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/cordic_1_dpi.c
  mkdir -p "$d/cmodel"
  [ -f "$d/cmodel/libIp_cordic_v6_0_bitacc_cmodel.so" ] || unzip -o -q "$lib" -d "$d/cmodel"
  [ -e "$d/cmodel/libgmp.so" ] || ln -sf libgmp.so.11 "$d/cmodel/libgmp.so"
  # system compiler (the gcc bundled with xsc may fail to link against a newer glibc)
  ${CC:-cc} -shared -fPIC -O2 -I"$d/cmodel" -o "$d/cordic_1_dpi.so" "$src" \
      -L"$d/cmodel" -lIp_cordic_v6_0_bitacc_cmodel -lgmp -Wl,-rpath,"$d/cmodel" > "$d/cc.log" 2>&1 \
    || { cat "$d/cc.log"; return 1; }
  export LD_LIBRARY_PATH="$d/cmodel${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  CORDIC_1_DPI_XELAB="-sv_root $d -sv_lib cordic_1_dpi"
}
