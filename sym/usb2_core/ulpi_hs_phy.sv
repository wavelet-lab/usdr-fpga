// Behavioural ULPI 1.1 PHY (USB3320-like, peripheral only) with a high speed
// USB wire model, for the usb2_core bulk IN throughput testbench.
//
// ULPI side (all signals change after posedge clk), as in
// sym/usb2_phy_chirp/ulpi_phy_model.sv:
//   * TXCMD: the PHY accepts it by asserting nxt in a cycle in which the
//     TXCMD is on the bus; every following cycle with nxt = 1 consumes the
//     byte on the bus. stp ends the transfer (00h normal, FFh abort).
//   * Register write: TXCMD(10aaaaaa) nxt, data nxt, stp in the next cycle.
//   * RX: dir rise is a turnaround cycle (nxt = 1 means RxActive), then
//     nxt = 0 -> RXCMD, nxt = 1 -> USB data; dir fall is a turnaround.
//   * Function Control Reset: dir held high for RESET_CYCLES.
//
// Wire side (high speed, 480 Mb/s = 8 bit times per 60 MHz clock). Time is
// kept in bit times (bt = cycle * 8). Every packet on the wire is
//   SYNC (32 bt) + PID..CRC with bit stuffing + EOP (8 bt; SOF: 40 bt)
// Bit stuffing: a 0 after six consecutive 1s, the run starts with the last
// SYNC bit (1).
//   host -> device: the testbench host fills hbuf[] and calls host_commit()
//     at a cycle start. Byte i is handed to the link RX_LAT_CYC cycles after
//     it is complete on the wire; RxActive drops (RXCMD) RX_END_CYC cycles
//     after the EOP.
//   device -> host: the SYNC starts TX_START_CYC cycles after the TXCMD is
//     accepted; nxt is paced at the wire rate (one byte per cycle, minus one
//     cycle per 8 stuffed bits). The packet ends with the EOP after stp.
// PHY latencies are assumptions (USB3320-class PHY), see the parameters;
// plusargs +phy_rx_lat= +phy_rx_end= +phy_tx_start= override them.
//
// High speed line state (RXCMD[1:0]): squelch (00) when the bus is idle.
// ls_squelch_in_rx = 1: RXCMDs inside an HS packet also report squelch, as
// seen on hardware (USB3320); the link has to use RxActive, not line state,
// to detect bus activity.
//
// RxError injection (off by default): the testbench sets next_rxerr_pos /
// next_rxerr_mode before host_commit(); for that packet the PHY sends one
// RXCMD with RxEvent = 11 (RxActive + RxError) before byte next_rxerr_pos
// (= packet length: after the last byte, an EOP error), then RxActive = 1
// again. Mode 0: the remaining bytes are delivered unchanged, 1: replaced by
// garbage, 2: dropped (packet truncated at the error).
//
// Checks (errors counted in `errors`): link drives the bus while dir = 1,
// unexpected register writes / TXCMDs, a device packet starting while a host
// packet is on the wire, host packets overlapping on the wire, device packet
// aborted with FFh.
module ulpi_hs_phy #(
    parameter RESET_CYCLES = 40,
    parameter RX_LAT_CYC   = 4,   // byte complete on the wire -> on ULPI
    parameter RX_END_CYC   = 4,   // EOP end on the wire -> RxActive = 0 RXCMD
    parameter TX_START_CYC = 2,   // TXCMD accepted -> SYNC starts on the wire
    parameter MAXPKT       = 1100
)(
    input            clk,
    input      [7:0] link_do,
    input            link_doe,
    input            stp,
    output reg       dir,
    output reg       nxt,
    output reg [7:0] di
);

localparam [1:0] L_SE0 = 0, L_J = 1, L_K = 2;

// ------------------------------------------------------------- TB controls
reg  [1:0]  host_line = L_SE0;   // what the host drives (FS / chirp signalling)
reg         attached  = 1'b0;    // host present (else line follows pull-up)
reg         ls_squelch_in_rx = 1'b1;

// ------------------------------------------------------------- observation
reg  [7:0]  func_reg = 8'h41;
reg  [7:0]  otg_reg  = 8'h06;
integer     cyc = 0;             // index of the current clock cycle
integer     errors = 0;
integer     regw_count = 0;
reg  [5:0]  last_regw_addr;
reg  [7:0]  last_regw_data;

reg         dev_chirp       = 1'b0;
integer     fs_wr_cyc       = -1;   // last Function Control write of 45h (FS)
integer     hs_wr_cyc       = -1;   // last Function Control write of 40h (HS)
integer     chirp_count     = 0;
integer     chirp_start_cyc = 0;
integer     chirp_end_cyc   = 0;

// wire
integer     wire_free_bt = 0;    // end of the last packet on the wire

// device packets
reg  [7:0]  dpkt [0:MAXPKT-1];   // last device packet (PID byte first)
integer     dpkt_len      = 0;
integer     dpkt_start_bt = 0;
integer     dpkt_end_bt   = 0;
reg         dpkt_abort    = 1'b0;
integer     dev_tx_count  = 0;   // device packets started (TXCMD accepted)
integer     dev_pkt_count = 0;   // device packets finished (stp)
integer     dtx_start_bt  = 0;   // start of the current / last device packet
// ULPI link turnaround: RxActive = 0 RXCMD -> TXCMD on the bus, in cycles
integer     last_rx_end_cyc = -1000;
integer     turn_last = -1;
integer     host_rx_delayed = 0; // host packet delivery postponed (PHY busy)

integer     rx_lat_cyc   = RX_LAT_CYC;
integer     rx_end_cyc   = RX_END_CYC;
integer     tx_start_cyc = TX_START_CYC;
initial begin
  if ($value$plusargs("phy_rx_lat=%d", rx_lat_cyc)) ;
  if ($value$plusargs("phy_rx_end=%d", rx_end_cyc)) ;
  if ($value$plusargs("phy_tx_start=%d", tx_start_cyc)) ;
end

// host -> device queue
localparam QN = 4;
reg  [7:0]  hbuf  [0:MAXPKT-1];  // staging buffer, filled by the host
reg  [7:0]  hq_data [0:QN*MAXPKT-1];
integer     hq_av   [0:QN*MAXPKT-1];
integer     hq_len       [0:QN-1];
integer     hq_start_cyc [0:QN-1];
integer     hq_end_cyc   [0:QN-1];
integer     hq_wr = 0, hq_rd = 0;
integer     hq_epos  [0:QN-1];   // RxError before this byte (-1: none)
integer     hq_emode [0:QN-1];
integer     next_rxerr_pos  = -1;
integer     next_rxerr_mode = 0;
integer     rxerr_sent = 0;      // RxError RXCMDs sent
reg         err_done;

wire        hs_rx    = (func_reg[1:0] == 2'b00) && (func_reg[4:3] != 2'b10);
wire        hs_tx    = (func_reg[1:0] == 2'b00) && (func_reg[4:3] == 2'b00);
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
reg  [1:0]  ls_rep = 2'b11;

function [7:0] rxcmd(input [1:0] ev, input [1:0] ls);
  rxcmd = {1'b0, 1'b1, ev, 2'b11, ls};
endfunction

function integer cdiv8(input integer v);
  cdiv8 = (v + 7) / 8;
endfunction

task err(input [8*72-1:0] msg);
  begin
    errors = errors + 1;
    $display("[%0d] PHY ERROR: %0s", cyc, msg);
  end
endtask

// Put the packet in hbuf[0..n-1] (PID byte first) on the wire now. Returns
// the wire start / end (EOP end) in bit times.
task host_commit(input integer n, output integer s_bt, output integer e_bt);
  integer slot, i, k, ones, bits;
  begin
    s_bt = cyc * 8;
    if (s_bt < wire_free_bt) err("host packet overlaps the previous packet on the wire");
    if (hq_wr - hq_rd >= QN) err("host RX queue overflow");
    slot = hq_wr % QN;
    ones = 1;
    bits = 0;
    for (i = 0; i < n; i = i + 1) begin
      for (k = 0; k < 8; k = k + 1) begin
        bits = bits + 1;
        if (hbuf[i][k]) begin
          ones = ones + 1;
          if (ones == 6) begin bits = bits + 1; ones = 0; end
        end else ones = 0;
      end
      hq_data[slot*MAXPKT + i] = hbuf[i];
      hq_av  [slot*MAXPKT + i] = cdiv8(s_bt + 32 + bits) + rx_lat_cyc;
    end
    e_bt = s_bt + 32 + bits + ((hbuf[0][3:0] == 4'b0101) ? 40 : 8);
    hq_len[slot]       = n;
    hq_epos[slot]      = next_rxerr_pos;
    hq_emode[slot]     = next_rxerr_mode;
    next_rxerr_pos     = -1;
    hq_start_cyc[slot] = cdiv8(s_bt + 32) + rx_lat_cyc - 1;
    hq_end_cyc[slot]   = cdiv8(e_bt) + rx_end_cyc;
    wire_free_bt       = e_bt;
    hq_wr              = hq_wr + 1;
  end
endtask

// ------------------------------------------------------------- PHY FSM
localparam [3:0]
  M_POR     = 0,
  M_IDLE    = 1,
  M_LSBURST = 2,   // RXCMD burst: turnaround done, send RXCMD then drop dir
  M_HRX     = 3,   // host packet to the link
  M_DROP    = 5,   // drop dir next
  M_TX      = 6,   // transmit (TXCMD accepted when nxt seen)
  M_REGW    = 7,   // register write
  M_RESET   = 8;
reg [3:0] m = M_POR;
integer   cnt = 0;
reg       dir_d = 1'b1;
reg       cmd_done;
reg [7:0] txcmd;
integer   txi;
integer   rxi;
integer   hslot;
reg       regw_data_seen;
reg [7:0] regw_data;
reg       first_stp_ok = 1'b1;
reg       tx_chirp;
integer   tx_bits, tx_ones, tx_acc;
integer   rnd = 1;

function [7:0] garbage(input integer dummy);
  begin
    rnd = rnd * 1103515245 + 12345;
    garbage = rnd >>> 8;
  end
endfunction

wire bus_valid = !dir && !dir_d;   // link owns the bus, not a turnaround

task tx_byte_bits(input [7:0] b);
  integer k, st;
  begin
    st = 0;
    for (k = 0; k < 8; k = k + 1) begin
      tx_bits = tx_bits + 1;
      if (b[k]) begin
        tx_ones = tx_ones + 1;
        if (tx_ones == 6) begin tx_bits = tx_bits + 1; tx_ones = 0; st = st + 1; end
      end else tx_ones = 0;
    end
    tx_acc = tx_acc + st;
  end
endtask

initial begin
  dir = 1'b1; nxt = 1'b0; di = 8'h00;
end

always @(posedge clk) begin : fsm
  integer j;
  j = cyc + 1;            // the cycle the outputs assigned here belong to
  cyc   <= cyc + 1;
  dir_d <= dir;

  if (dir && link_doe) err("link drives the bus while dir = 1");

  case (m)
  M_POR, M_RESET: begin
    di <= rxcmd(2'b00, ls_now);
    if (cnt == RESET_CYCLES) begin
      dir <= 1'b0; nxt <= 1'b0; di <= garbage(0); cnt <= 0; m <= M_IDLE;
      ls_rep <= 2'b11;
    end else cnt <= cnt + 1;
  end

  M_IDLE: begin
    nxt <= 1'b0;
    if (stp && !first_stp_ok && bus_valid) err("stp while no transfer is in progress");
    if (bus_valid && !stp) first_stp_ok <= 1'b0;
    if (hq_rd < hq_wr && j >= hq_start_cyc[hq_rd % QN]) begin
      // host packet: RX has priority over a TXCMD on the bus
      hslot = hq_rd % QN;
      if (j > hq_start_cyc[hslot]) host_rx_delayed = host_rx_delayed + 1;
      rxi <= 0;
      err_done = 1'b0;
      dir <= 1'b1; nxt <= 1'b1; di <= garbage(0);   // turnaround, RxActive
      m   <= M_HRX;
    end else if (bus_valid && link_do[7:6] != 2'b00 && !stp) begin
      if (link_do[7:6] == 2'b11) err("register read TXCMD (unsupported)");
      txcmd    <= link_do;
      cmd_done <= 1'b0;
      nxt      <= 1'b1;
      m <= (link_do[7:6] == 2'b10) ? M_REGW : M_TX;
      if (link_do[7:6] == 2'b01) begin
        turn_last = cyc - last_rx_end_cyc;
        if (link_do[3:0] == 4'h0 && func_reg[4:3] != 2'b10)
          err("NOPID transmit outside chirp OpMode");
        if (link_do[5:4] != 2'b00)
          err("TXCMD transmit with extended PID bits set");
      end
    end else if (ls_now != ls_rep && (!bus_valid || link_do == 8'h00 || dir_d)) begin
      dir <= 1'b1; nxt <= 1'b0; di <= garbage(0);
      m   <= M_LSBURST;
    end
  end

  M_LSBURST: begin
    nxt    <= 1'b0;
    di     <= rxcmd(2'b00, ls_now);
    ls_rep <= ls_now;
    m      <= M_DROP;
  end

  M_HRX: begin
    if (hq_epos[hslot] >= 0 && !err_done && rxi == hq_epos[hslot]) begin
      nxt <= 1'b0;
      di  <= rxcmd(2'b11, ls_now);                   // RxActive + RxError
      err_done = 1'b1;
      rxerr_sent = rxerr_sent + 1;
      if (hq_emode[hslot] == 2) rxi <= hq_len[hslot]; // truncated
    end else if (rxi < hq_len[hslot] && j >= hq_av[hslot*MAXPKT + rxi]) begin
      nxt <= 1'b1;
      di  <= (err_done && hq_emode[hslot] == 1) ? garbage(0) : hq_data[hslot*MAXPKT + rxi];
      rxi <= rxi + 1;
    end else if (rxi >= hq_len[hslot] && j >= hq_end_cyc[hslot]) begin
      nxt    <= 1'b0;
      di     <= rxcmd(2'b00, ls_now);
      ls_rep <= ls_now;
      last_rx_end_cyc = j;
      hq_rd = hq_rd + 1;
      m <= M_DROP;
    end else begin
      nxt <= 1'b0;
      di  <= rxcmd(2'b01, (hs_rx && !ls_squelch_in_rx) ? 2'b01 : ls_now);
    end
  end

  M_DROP: begin
    dir <= 1'b0; nxt <= 1'b0; di <= garbage(0);
    m <= M_IDLE;
  end

  M_TX: begin
    // nxt during the cycle that just ended consumed the byte on the bus
    if (stp) begin
      if (!cmd_done) err("stp before TXCMD was accepted");
      if (link_do != 8'h00 && link_do != 8'hff) err("stp with data other than 00h / FFh");
      if (tx_chirp) begin
        chirp_end_cyc <= cyc;
        dev_chirp     <= 1'b0;
      end else if (cmd_done) begin
        dpkt_len      = txi;
        dpkt_abort    = (link_do == 8'hff);
        if (dpkt_abort) err("device packet aborted (stp + FFh)");
        dpkt_start_bt = dtx_start_bt;
        dpkt_end_bt   = dtx_start_bt + 32 + tx_bits + 8;
        wire_free_bt  = dpkt_end_bt;
        dev_pkt_count = dev_pkt_count + 1;
      end
      nxt <= 1'b0;
      m   <= M_IDLE;
    end else begin
      if (nxt) begin
        if (!cmd_done) begin
          cmd_done <= 1'b1;
          tx_chirp = (txcmd == 8'h40 && func_reg[4:3] == 2'b10);
          tx_bits = 0; tx_ones = 1; tx_acc = 0;
          if (tx_chirp) begin
            dev_chirp       <= 1'b1;
            chirp_count     <= chirp_count + 1;
            chirp_start_cyc <= cyc;
          end else begin
            dpkt[0] = {~txcmd[3:0], txcmd[3:0]};
            txi     = 1;
            tx_byte_bits(dpkt[0]);
            dtx_start_bt = (cyc + tx_start_cyc) * 8;
            if (dtx_start_bt < wire_free_bt) err("device packet collides with a host packet on the wire");
            wire_free_bt = 32'h7fffffff;
            dev_tx_count = dev_tx_count + 1;
          end
        end else if (!tx_chirp) begin
          if (txi < MAXPKT) dpkt[txi] = link_do;
          txi = txi + 1;
          tx_byte_bits(link_do);
        end else if (link_do != 8'h00) err("non-zero data during chirp");
      end else if (cmd_done && tx_acc >= 8) begin
        tx_acc = tx_acc - 8;      // stuffed bits caught up: one byte slot lost
      end
      nxt <= (hs_tx && !tx_chirp && cmd_done) ? (tx_acc < 8) : 1'b1;
    end
  end

  M_REGW: begin
    if (nxt && !cmd_done) begin
      cmd_done <= 1'b1;
      nxt      <= 1'b1;
      regw_data_seen <= 1'b0;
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
        end else begin
          func_reg <= regw_data;
          if (regw_data == 8'h45) fs_wr_cyc = cyc;
          if (regw_data == 8'h40) hs_wr_cyc = cyc;
        end
      end
      6'h0a:   otg_reg <= regw_data;
      default: err("write to an unexpected ULPI register");
      endcase
    end
  end
  endcase
end

endmodule
