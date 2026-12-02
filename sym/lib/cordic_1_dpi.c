// DPI-C bridge from sym/lib/cordic_1_sym.v (`define CORDIC_1_DPI) to the Xilinx CORDIC v6.0
// bit-accurate C model, configured as hw/usdr/ip/cordic_1 (bit exact with the IP netlist).
// Build: see sym/cordic_1/run_model_check.sh (xsc + the C model shipped with Vivado in
// data/ip/xilinx/cordic_v6_0/cmodel/cordic_v6_0_bitacc_cmodel_lin64.zip).
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "cordic_v6_0_bitacc_cmodel.h"

static xip_cordic_v6_0   *model;
static xip_array_complex *cin, *cout;
static xip_array_real    *pin;

static void msg(void *h, int err, const char *m) { (void)h; (void)err; fprintf(stderr, "cordic_1_dpi: %s\n", m); }

static void init(void)
{
    xip_cordic_v6_0_config c;
    xip_cordic_v6_0_default_config(&c);
    c.CordicFunction = XIP_CORDIC_V6_0_F_ROTATE;
    c.CoarseRotate   = 1;
    c.DataFormat     = XIP_CORDIC_V6_0_FORMAT_SIG_FRAC;
    c.PhaseFormat    = XIP_CORDIC_V6_0_FORMAT_SCA;
    c.InputWidth     = 17;
    c.OutputWidth    = 17;
    c.Iterations     = 0;
    c.Precision      = 0;
    c.RoundMode      = XIP_CORDIC_V6_0_ROUND_TRUNCATE;
    c.ScaleComp      = XIP_CORDIC_V6_0_SCALE_EMB_MULT;
    model = xip_cordic_v6_0_create(&c, msg, 0);
    if (!model) { fprintf(stderr, "cordic_1_dpi: cannot create C model\n"); exit(1); }
    cin  = xip_array_complex_create(); xip_array_complex_reserve_dim(cin, 1);
    cin->dim_size = 1; cin->dim[0] = 1; cin->data_size = 1; xip_array_complex_reserve_data(cin, 1);
    cout = xip_array_complex_create(); xip_array_complex_reserve_dim(cout, 1);
    cout->dim_size = 1; cout->dim[0] = 1; cout->data_size = 1; xip_array_complex_reserve_data(cout, 1);
    pin  = xip_array_real_create(); xip_array_real_reserve_dim(pin, 1);
    pin->dim_size = 1; pin->dim[0] = 1; pin->data_size = 1; xip_array_real_reserve_data(pin, 1);
}

// phase: 17-bit 2Q14 (sign extended), x/y: 17-bit 1Q15 (sign extended); returns {y[16:0], x[16:0]}
int64_t cordic_1_dpi_rotate(int phase, int x, int y)
{
    xip_complex v, o;
    if (!model) init();
    v.re = x; v.im = y;
    xip_cordic_v6_0_xip_array_complex_set_data(cin, v, 0);
    xip_cordic_v6_0_xip_array_real_set_data(pin, phase, 0);
    if (xip_cordic_v6_0_rotate(model, cin, pin, cout, 1) != XIP_STATUS_OK) {
        fprintf(stderr, "cordic_1_dpi: rotate failed (phase %d x %d y %d)\n", phase, x, y);
        return 0;
    }
    xip_cordic_v6_0_xip_array_complex_get_data(cout, &o, 0);
    return ((int64_t)((int)o.im & 0x1ffff) << 17) | ((int)o.re & 0x1ffff);
}
