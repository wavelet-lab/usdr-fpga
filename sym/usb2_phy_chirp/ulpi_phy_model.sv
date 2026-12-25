// Behavioural ULPI 1.1 PHY (USB3320-like, peripheral only) + USB line model
// for the usb2_phy_chirp testbench.
//
// ULPI timing implemented here (all signals change after posedge clk):
//   * TXCMD: the link drives a non-zero byte while dir = 0. The PHY accepts it
//     by asserting nxt in a cycle in which the TXCMD is on the bus; every
//     following cycle with nxt = 1 consumes the byte on the bus. stp ends the
//     transfer (bus 00h = normal end, FFh = FS/LS abort).
//   * Register write: TXCMD(10aaaaaa) nxt, data nxt, then stp in the next cycle.
//   * RX: dir rise is a turnaround cycle (bus garbage, nxt = 1 means RxActive),
//     then nxt = 0 -> RXCMD, nxt = 1 -> USB data; dir fall is a turnaround.
//   * Function Control Reset: dir held high for RESET_CYCLES, regs to default.
//
// Line state reported in RXCMD[1:0]:
//   FS/chirp receivers (XcvrSelect != HS or OpMode == chirp): SE0/J/K
//   HS receivers (XcvrSelect = HS, OpMode != chirp): squelch(00)/!squelch(01)
//
// Test knobs (driven by the testbench):
//   collide_txcmd   : next TXCMD of type collide_type (01 TX, 10 REGW, 00 any)
//                     is answered by dir (RXCMD burst) instead of nxt
//   collide_rxpkt   : when colliding, the burst continues with the queued RX
//                     packet (RXCMD then data in the same dir burst)
//   abort_regw_data : next register write is aborted in its data phase by dir
//   nxt_throttle    : random nxt gaps during transmit (FS style)
//   rxcmd_in_pkt    : random RXCMDs between RX data bytes
module ulpi_phy_model #(
    parameter RESET_CYCLES = 40,
    parameter SEED         = 1
)(
    input            clk,
    input      [7:0] link_do,
    input            link_doe,
    input            stp,
    output reg       dir,
    output reg       nxt,
    output reg [7:0] di
);

localparam [1:0] L_SE0 = 0, L_J = 1, L_K = 2, L_HSACT = 3;

// ------------------------------------------------------------- TB controls
reg  [1:0]  host_line   = L_SE0;   // what the host / cable drives
reg         attached    = 1'b0;    // host present (else line follows pull-up)
reg         collide_txcmd   = 1'b0;
reg  [1:0]  collide_type    = 2'b00;
reg         collide_rxpkt   = 1'b0;
reg         abort_regw_data = 1'b0;
reg         nxt_throttle    = 1'b0;
reg         rxcmd_in_pkt    = 1'b0;

// RX packet queue (one packet)
reg  [7:0]  rxq [0:1100];
integer     rxq_len     = 0;
reg         rxq_req     = 1'b0;    // set by TB, cleared when the packet is sent
reg         rxq_err     = 1'b0;    // RXCMD RxError before the end
reg         rxq_dirend  = 1'b0;    // end by dir drop only (no RxActive=0 RXCMD)
reg         rxq_hold    = 1'b0;    // send only within a TXCMD collision burst
integer     rxq_err_mid = -1;      // RxError RXCMD before this byte, then go on
reg  [1:0]  errmid_st   = 0;

// ------------------------------------------------------------- observation
reg  [7:0]  func_reg = 8'h41;
reg  [7:0]  otg_reg  = 8'h06;
integer     cyc = 0;
integer     regw_count   = 0;
reg  [5:0]  last_regw_addr;
reg  [7:0]  last_regw_data;
integer     last_regw_cyc = 0;
integer     regw_aborts   = 0;

reg         dev_chirp      = 1'b0;  // device drives chirp K
integer     chirp_count    = 0;
integer     chirp_start_cyc = 0;
integer     chirp_end_cyc   = 0;
reg  [7:0]  chirp_func;              // Function Control during the chirp

reg  [7:0]  txpkt [0:1100];          // last completed transmit (PID first)
integer     txpkt_len   = 0;
integer     tx_count    = 0;
reg         txpkt_ff    = 1'b0;      // ended with stp + FFh
integer     tx_collisions = 0;
integer     errors = 0;

// ------------------------------------------------------------- line state
wire        hs_rx   = (func_reg[1:0] == 2'b00) && (func_reg[4:3] != 2'b10);
wire [1:0]  eff_line = dev_chirp ? L_K : (attached ? host_line : L_J);
reg  [1:0]  ls_now;
always @* begin
  if (hs_rx)
    ls_now = (eff_line == L_SE0) ? 2'b00 : 2'b01;
  else
    case (eff_line)
    L_SE0:   ls_now = 2'b00;
    L_J:     ls_now = 2'b01;
    L_K:     ls_now = 2'b10;
    default: ls_now = 2'b01;
    endcase
end
reg  [1:0]  ls_rep = 2'b11;          // last line state sent in an RXCMD

function [7:0] rxcmd(input [1:0] ev, input [1:0] ls);
  rxcmd = {1'b0, 1'b1, ev, 2'b11, ls};
endfunction

// ------------------------------------------------------------- PHY FSM
localparam [3:0]
  M_POR     = 0,   // power-on: dir high
  M_IDLE    = 1,
  M_LSBURST = 2,   // RXCMD burst: turnaround done, send RXCMD then drop dir
  M_RX      = 3,   // RX packet bytes
  M_RXEND   = 4,   // final RXCMD RxActive=0
  M_DROP    = 5,   // drop dir next
  M_TX      = 6,   // transmit (TXCMD accepted when nxt seen)
  M_REGW    = 7,   // register write
  M_RESET   = 8;
reg [3:0] m = M_POR;
integer   cnt = 0;
reg       dir_d = 1'b1;
reg       cmd_done;           // TXCMD consumed
reg [7:0] txcmd;
integer   rxi;
reg       rx_after_cmd;       // collision burst continues with RX packet
reg       regw_data_seen;
reg [7:0] regw_data;
reg       regw_abort_now;
reg       first_stp_ok = 1'b1; // stp during link reset before first idle
integer   rnd = SEED;

function [31:0] prng(input integer dummy);
  begin
    rnd = rnd * 1103515245 + 12345;
    prng = rnd >>> 8;
  end
endfunction

wire bus_valid = !dir && !dir_d;   // link owns the bus, not a turnaround

task start_burst(input nx);
  begin
    dir <= 1'b1;
    nxt <= nx;
    di  <= prng(0);           // turnaround: garbage
  end
endtask

task err(input [8*64-1:0] msg);
  begin
    errors = errors + 1;
    $display("[%0d] PHY ERROR: %0s", cyc, msg);
  end
endtask

initial begin
  dir = 1'b1; nxt = 1'b0; di = 8'h00;
end

always @(posedge clk) begin
  cyc   <= cyc + 1;
  dir_d <= dir;

  if (dir && link_doe) err("link drives the bus while dir = 1");

  case (m)
  M_POR: begin
    di <= rxcmd(2'b00, ls_now);
    if (cnt == RESET_CYCLES) begin
      dir <= 1'b0; nxt <= 1'b0; di <= prng(0); cnt <= 0; m <= M_IDLE;
    end else cnt <= cnt + 1;
  end

  M_RESET: begin
    di <= rxcmd(2'b00, ls_now);
    if (cnt == RESET_CYCLES) begin
      dir <= 1'b0; nxt <= 1'b0; di <= prng(0); cnt <= 0; m <= M_IDLE;
      ls_rep <= 2'b11;        // force an RXCMD after reset
    end else cnt <= cnt + 1;
  end

  M_IDLE: begin
    nxt <= 1'b0;
    if (stp && !first_stp_ok && bus_valid) err("stp while no transfer is in progress");
    if (bus_valid && !stp) first_stp_ok <= 1'b0;
    if (bus_valid && link_do[7:6] != 2'b00 && !stp) begin
      // TXCMD on the bus
      if (link_do[7:6] == 2'b11) err("register read TXCMD (unsupported)");
      if (collide_txcmd && (collide_type == 2'b00 || collide_type == link_do[7:6])) begin
        collide_txcmd <= 1'b0;
        tx_collisions <= tx_collisions + 1;
        rx_after_cmd  <= collide_rxpkt && rxq_req;
        collide_rxpkt <= 1'b0;
        rxq_hold      <= 1'b0;
        start_burst(1'b0);
        m <= M_LSBURST;
      end else begin
        txcmd    <= link_do;
        cmd_done <= 1'b0;
        nxt      <= 1'b1;               // accept in this cycle
        regw_data_seen <= 1'b0;
        regw_abort_now <= abort_regw_data;
        m <= (link_do[7:6] == 2'b10) ? M_REGW : M_TX;
        if (link_do[7:6] == 2'b01) begin
          if (link_do[3:0] == 4'h0 && func_reg[4:3] != 2'b10)
            err("NOPID transmit outside chirp OpMode");
          if (link_do[5:4] != 2'b00)
            err("TXCMD transmit with extended PID bits set");
        end
      end
    end else if (rxq_req && !rxq_hold && bus_valid && link_do == 8'h00) begin
      rxi <= 0;
      errmid_st <= 0;
      start_burst(1'b1);                // dir + nxt: RxActive
      m <= M_RX;
    end else if (ls_now != ls_rep && (!bus_valid || link_do == 8'h00 || dir_d)) begin
      start_burst(1'b0);
      rx_after_cmd <= 1'b0;
      m <= M_LSBURST;
    end
  end

  M_LSBURST: begin
    nxt    <= 1'b0;
    di     <= rxcmd(rx_after_cmd ? 2'b01 : 2'b00, ls_now);
    ls_rep <= ls_now;
    if (rx_after_cmd) begin
      rxi <= 0;
      errmid_st <= 0;
      rx_after_cmd <= 1'b0;
      m <= M_RX;
    end else m <= M_DROP;
  end

  M_RX: begin
    if (rxi == rxq_err_mid && errmid_st == 0) begin
      nxt <= 1'b0; di <= rxcmd(2'b11, ls_now); errmid_st <= 1;
    end else if (errmid_st == 1) begin
      nxt <= 1'b0; di <= rxcmd(2'b01, ls_now); errmid_st <= 2;
      rxq_err_mid <= -1;
    end else if (rxcmd_in_pkt && (prng(0) % 4 == 0)) begin
      nxt    <= 1'b0;
      di     <= rxcmd(2'b01, hs_rx ? 2'b01 : ls_now);
      ls_rep <= hs_rx ? 2'b01 : ls_now;
    end else if (rxi < rxq_len) begin
      nxt <= 1'b1;
      di  <= rxq[rxi];
      rxi <= rxi + 1;
    end else if (rxq_err) begin
      nxt <= 1'b0;
      di  <= rxcmd(2'b11, ls_now);
      rxq_err <= 1'b0;
    end else if (rxq_dirend) begin
      dir <= 1'b0; nxt <= 1'b0; di <= prng(0);
      rxq_req <= 1'b0; m <= M_IDLE;
    end else begin
      nxt    <= 1'b0;
      di     <= rxcmd(2'b00, ls_now);
      ls_rep <= ls_now;
      rxq_req <= 1'b0;
      m <= M_DROP;
    end
  end

  M_DROP: begin
    dir <= 1'b0; nxt <= 1'b0; di <= prng(0);
    m <= M_IDLE;
  end

  M_TX: begin
    // nxt during the cycle that just ended consumed the byte on the bus
    if (stp) begin
      if (!cmd_done) err("stp before TXCMD was accepted");
      txpkt_ff  <= (link_do == 8'hff);
      if (link_do != 8'h00 && link_do != 8'hff) err("stp with data other than 00h / FFh");
      txpkt_len <= rxi;
      tx_count  <= tx_count + 1;
      if (dev_chirp) begin
        chirp_end_cyc <= cyc;
        dev_chirp     <= 1'b0;
      end
      nxt <= 1'b0;
      m   <= M_IDLE;
    end else begin
      if (nxt) begin
        if (!cmd_done) begin
          cmd_done  <= 1'b1;
          txpkt[0]  <= {~txcmd[3:0], txcmd[3:0]};
          rxi       <= 1;
          if (txcmd == 8'h40 && func_reg[4:3] == 2'b10) begin
            dev_chirp       <= 1'b1;
            chirp_count     <= chirp_count + 1;
            chirp_start_cyc <= cyc;
            chirp_func      <= func_reg;
          end
        end else begin
          if (rxi <= 1100) txpkt[rxi] <= link_do;
          rxi <= rxi + 1;
          if (dev_chirp && link_do != 8'h00) err("non-zero data during chirp");
        end
      end
      nxt <= nxt_throttle ? (prng(0) % 3 == 0) : 1'b1;
    end
  end

  M_REGW: begin
    if (nxt && !cmd_done) begin
      // TXCMD consumed, data on the bus in the next cycle
      cmd_done <= 1'b1;
      if (regw_abort_now) begin
        abort_regw_data <= 1'b0;
        regw_aborts     <= regw_aborts + 1;
        start_burst(1'b0);
        m <= M_LSBURST;
      end else
        nxt <= 1'b1;
    end else if (nxt && cmd_done) begin
      regw_data <= link_do;
      regw_data_seen <= 1'b1;
      nxt <= 1'b0;
      if (stp) err("stp together with register data");
    end else if (regw_data_seen) begin
      if (!stp) err("no stp after register write data");
      else if (link_do != 8'h00) err("stp with non-zero data after register write");
      regw_count     <= regw_count + 1;
      last_regw_addr <= txcmd[5:0];
      last_regw_data <= regw_data;
      last_regw_cyc  <= cyc;
      $display("[%0d] PHY: reg[%02h] <= %02h", cyc, txcmd[5:0], regw_data);
      m <= M_IDLE;
      case (txcmd[5:0])
      6'h04: begin
        if (regw_data[5]) begin
          func_reg <= 8'h41;
          otg_reg  <= 8'h06;
          dir <= 1'b1; nxt <= 1'b0; di <= rxcmd(2'b00, ls_now);
          cnt <= 0;
          m   <= M_RESET;
        end else func_reg <= regw_data;
      end
      6'h0a:   otg_reg <= regw_data;
      default: err("write to an unexpected ULPI register");
      endcase
    end
  end
  endcase
end

endmodule
