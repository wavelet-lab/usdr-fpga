// Formal harness for usb2_phy_chirp (SymbiYosys).
//
// Environment
//   * rst in the first cycle only. cfg_usb2_en, cfg_usb_addr: constants.
//   * ULPI PHY: a nondeterministic but ULPI-legal PHY (choices c_*):
//       - power-on: dir high, then dropped at any time (bus ignored)
//       - in idle it may start a dir burst at any time, also while the link
//         drives a TXCMD (collision, the link must retry); the first burst
//         cycle is the turnaround (nxt = RxActive, bus garbage), then each
//         cycle nxt = 0 -> RXCMD (any content), nxt = 1 -> USB data (only
//         while RxActive); a burst lasts >= 2 cycles
//       - it accepts a TXCMD with nxt at any time; during a transmit nxt is
//         free (throttling) until stp; a register write needs nxt for the
//         TXCMD and for the data byte, then stp
//       - ABORT = 1: after accepting a TXCMD it may take the bus (dir) at
//         any time before stp (register write / packet / chirp aborted)
//       - a Function Control write with Reset = 1 resets the PHY registers
//         and is followed by a dir burst
//       The harness keeps the PHY register file (m_func, m_otg) as written
//       over ULPI, so the properties see what the PHY really got.
//   * upstream TX AXI-S: free, AXI-S stable while valid && !ready; the first
//     byte of a packet is not the reserved PID 0.
//   * upstream packets are shorter than 200 bytes (harness counters only).
//   * timers: tasks for groups A..D, G cut T0_value / T1_value (cutpoint in
//     the .sby): every timer value is possible in every cycle, so these
//     properties hold for any timing (sound over-approximation). Groups E/F
//     (chirp timing) use the real timers.
//
// Proof strategy: A, B, G by rIC3. C, D, E, F by k-induction (depth 4) with
// helper invariants (CHECK bits 8..10) that tie harness state to DUT
// internals (probes connected in the .sby); the helpers are asserted, so
// they are proven too. They are the useful starting point when a change
// in the RTL breaks an induction step.
//
// Property groups (CHECK bit mask)
//   A (0x01) ULPI link protocol
//     A1 stp only to end a transfer the PHY accepted (or in link reset)
//     A2 register write: stp with 00h right after the data byte
//     A3 transmit ends with stp and 00h or FFh
//     A4 every TXCMD the PHY can see is legal: no register read; register
//        write only for a pending request with its address (04h or 0Ah);
//        transmit TXCMD = 01b 00b PID, with the PID of an upstream packet
//        not sent yet; NOPID (chirp) only after Function Control was set
//        to chirp mode (HS xcvr, OpMode 10) over ULPI
//     A5 chirp data bytes are 00h
//     A6 link drives the bus only when dir = 0
//     A7 utmi_linestate equals the line state of the last RXCMD
//   B (0x02) register write integrity
//     B1 a request is acknowledged (valid && ready) exactly when the PHY
//        commits a write (stp after data): none lost, none duplicated, also
//        when the PHY aborts it or collides with the TXCMD
//     B2 the committed address / data are the requested ones
//     B3 a pending request does not change
//   C (0x04) TX packet integrity (upstream -> PHY), for packets that end
//     with stp and were not aborted by the PHY after acceptance:
//     C1 TXCMD PID = PID byte of the upstream packet
//     C2 without upstream error: no FFh abort, payload = upstream bytes
//        (any position K, same length), DATA PIDs get a CRC16 that checks
//     C3 with an upstream error (txerror on the last byte of a packet with
//        payload, or underrun) a DATA packet is corrupted (FFh abort or bad
//        CRC16) so the host drops it
//   D (0x08) RX (PHY -> axis_usb_rx), cycle accurate against a reference:
//     packets framed by RxActive decoded from the bus (turnaround with nxt,
//     RXCMD RxEvent), ended by RxActive = 0 or dir low; independent CRC5 /
//     CRC16. The reference runs one cycle behind the bus (same inputs as
//     the DUT parser). PID check; tokens (OUT/IN/SETUP/PING) with
//     CRC5 and address check -> {EP, PID} beat; the device owns the following
//     DATA / handshake packets only after a valid token for its address
//     (cleared by a bad token / PID); DATA -> {0, PID}, payload without
//     CRC16, error on the last beat for RxError or bad CRC16. Latency 2,
//     payload byte i is delivered when byte i + 3 arrives (or at the end).
//     HOLD_LAST = 1 (DUT RX_HOLD_LAST = 1): token / handshake beats are given
//     in the cycle the end of the packet is seen (combinational), error =
//     RxError during the packet or bytes after the token / PID; an error
//     clears the device's ownership of the transaction. HOLD_LAST = 0: given
//     at their last byte (latency 2), error 0.
//   E (0x10) chirp: the device switches to HS (Function Control 40h path,
//     STCHIRP_HS_RESET) only after K-J-K-J-K-J, each >= 2.5 us (150 cycles)
//   F (0x20) chirp / reset / suspend timing (real timers, 60 MHz):
//     F1 reset detection from FS idle or suspend: SE0 for >= 2.5 us
//     F3 no downstream chirp: FS revert >= 1.0 ms after the chirp ended
//     F4 HS -> FS revert only after >= 3.0 ms of an idle bus (T_WTREV):
//        line state squelch and no packet received (RxActive as decoded
//        from the bus). A ULPI PHY may signal an HS packet (SOF every
//        125 us) only by RxActive at the turnaround, with every RXCMD
//        still reporting squelch: such traffic is bus activity
//     F5 FS suspend only after >= 3.0 ms without SE0
//     F6 after the HS -> FS revert the line is sampled >= 100 us later
//        (T_WTRSTHS)
//     F7 cfg_usb2_en = 0: never chirps
//     F9 the chirp K is requested for >= 1.0 ms (T_UCH)
//   G (0x40) PHY mode consistency (Function Control as written over ULPI)
//     G1 FS idle -> 45h, G2 HS idle -> 40h, G3 suspended -> 55h,
//     G4 chirp / chirp detection -> 54h (when no write is pending),
//     G5 OTG pull-downs cleared after init, G6 cfg_usb2_en = 0 -> never
//        HS / chirp mode
//   covers (CHECK bit 0x80, cover tasks; COVER_HS = 1 for the deep HS set)
//   helpers: 0x100 for D, 0x200 for C, 0x400 for E / F
module fv_usb2_phy_chirp #(
    parameter [15:0] CHECK = 16'h004f,
    parameter       ABORT = 1,
    parameter       COVER_HS = 0,      // cover set: 0 basic, 1 needs HS (deep)
    parameter       HOLD_LAST = 1      // DUT RX_HOLD_LAST (passed to it)
)(
    input  wire       clk,
    // PHY choices
    input  wire       c_burst,
    input  wire       c_end,
    input  wire       c_acc,
    input  wire       c_abort,
    input  wire       c_nxt,
    input  wire [7:0] c_di,
    // upstream TX AXI-S
    input  wire [7:0] usb_out_data,
    input  wire       usb_out_valid,
    input  wire       usb_out_last,
    input  wire       usb_out_txerror
);

localparam CK_A = CHECK[0], CK_B = CHECK[1], CK_C = CHECK[2], CK_D = CHECK[3];
localparam CK_E = CHECK[4], CK_F = CHECK[5], CK_G = CHECK[6], CK_COVER = CHECK[7];
localparam CK_HD = CHECK[8];     // helper invariants for D
localparam CK_HC = CHECK[9];     // helper invariants for C
localparam CK_HE = CHECK[10];    // helper invariants for E / F (timers)

`include "usb_enums.vh"

(* anyconst *) reg       cfg_usb2_en;
(* anyconst *) reg [6:0] cfg_usb_addr;
(* anyconst *) reg [7:0] K;          // checked payload position

reg  init = 1'b1;
always @(posedge clk) init <= 1'b0;
wire rst = init;
reg  f_past_valid = 1'b0, f_past2 = 1'b0;   // cycle >= 1, cycle >= 2
always @(posedge clk) begin f_past_valid <= 1'b1; f_past2 <= f_past_valid; end

// ------------------------------------------------------------------ DUT
reg        dir = 1'b1, nxt = 1'b0;
reg  [7:0] di = 8'h00;

wire [7:0] phy_do;
wire       phy_doe, phy_stp;
wire [7:0] rx_data;
wire       rx_valid, rx_last, rx_error;
wire       usb_out_ready;
wire       stat_usb_hs, stat_phy_ready, stat_usb_reset, host_disconnected;
wire [9:0] debug_state;

usb2_phy_chirp #(.NO_ADDR_CHECK(0), .RX_HOLD_LAST(HOLD_LAST)) dut (
  .phy_clk(clk),
  .phy_do(phy_do), .phy_di(di), .phy_doe(phy_doe),
  .phy_dir(dir), .phy_nxt(nxt), .phy_stp(phy_stp),
  .reset(rst),
  .axis_usb_rx_data(rx_data), .axis_usb_rx_valid(rx_valid),
  .axis_usb_rx_last(rx_last), .axis_usb_rx_error(rx_error),
  .usb_out_data(usb_out_data), .usb_out_valid(usb_out_valid),
  .usb_out_txerror(usb_out_txerror), .usb_out_last(usb_out_last),
  .usb_out_ready(usb_out_ready),
  .cfg_usb2_en(cfg_usb2_en), .cfg_usb_addr(cfg_usb_addr),
  .stat_usb_hs(stat_usb_hs), .stat_phy_ready(stat_phy_ready),
  .stat_usb_reset(stat_usb_reset), .host_disconnected(host_disconnected),
  .debug_state(debug_state)
);

// DUT internals (driven by `connect` in the .sby after flatten)
(* keep *) wire [2:0]  p_state;      // link FSM
(* keep *) wire [3:0]  p_fsm;        // chirp FSM (phyctrl_state)
(* keep *) wire        p_cv, p_cr;   // phy_ctrl_valid / ready
(* keep *) wire [5:0]  p_ca;
(* keep *) wire [7:0]  p_cd;
(* keep *) wire        p_chirp;      // usb_out_chirp_valid
(* keep *) wire [1:0]  p_ls;         // utmi_linestate

localparam [2:0] ST_RESET = 0;
localparam [3:0]
    FSM_FS_IDLE = 4, FSM_USB_RESET = 5, FSM_CHIRP_K = 6, FSM_WAIT_K = 7,
    FSM_WAIT_J = 8, FSM_HS_RESET = 9, FSM_HS_IDLE = 10, FSM_HS_CHECK = 11,
    FSM_ROLLBACK = 12, FSM_SUSPENDED = 13, FSM_RESUME = 14, FSM_RBRESET = 15;

// ------------------------------------------------------------------ helpers
function [15:0] crc16_upd(input [15:0] c, input [7:0] d);
  integer j; reg [15:0] x;
  begin
    x = c;
    for (j = 0; j < 8; j = j + 1)
      x = (x[0] ^ d[j]) ? ((x >> 1) ^ 16'ha001) : (x >> 1);
    crc16_upd = x;
  end
endfunction

function [4:0] crc5(input [10:0] d);
  integer i; reg [4:0] c; reg b;
  begin
    c = 5'h1f;
    for (i = 0; i < 11; i = i + 1) begin
      b = d[i] ^ c[4];
      c = {c[3:0], 1'b0} ^ (b ? 5'h05 : 5'h00);
    end
    c = ~c;
    crc5 = {c[0], c[1], c[2], c[3], c[4]};
  end
endfunction

function is_data_pid(input [3:0] p);
  is_data_pid = (p == R_PID_DATA0) || (p == R_PID_DATA1) ||
                (p == R_PID_DATA2) || (p == R_PID_MDATA);
endfunction

// ------------------------------------------------------------------ PHY model
localparam [2:0] P_IDLE = 0, P_BURST = 1, P_TX = 2, P_RC = 3, P_RD = 4, P_RS = 5;
reg  [2:0] pm = P_BURST;
reg        dir_d = 1'b1;
reg        por = 1'b1;             // power-on dir burst, link not out of reset
reg  [7:0] cur_cmd = 8'h00;
reg        cmd_acc = 1'b0;          // P_TX: TXCMD consumed
reg  [7:0] rdata = 8'h00;
reg  [7:0] m_func = 8'h41, m_otg = 8'h06;

wire turn_up   = dir && !dir_d;
reg  aborted_d = 1'b0;            // the PHY aborted an accepted transfer last cycle
wire bus_valid = !dir && !dir_d;
wire link_cmd  = (pm == P_IDLE) && bus_valid && (phy_do[7:6] != 2'b00) && !phy_stp;
wire commit    = (pm == P_RS) && phy_stp;
wire is_chirp  = (cur_cmd == 8'h40);

// reference RX framing (RxActive) from what the PHY puts on the bus
reg  r_act = 1'b0;
wire rxcmd_now = dir && dir_d && !nxt;
wire data_now  = dir && dir_d && nxt;
wire r_act_n   = por ? 1'b0 : !dir ? 1'b0 : turn_up ? nxt : rxcmd_now ? di[4] : r_act;

always @(posedge clk) begin
  dir_d <= dir;
  r_act <= r_act_n;
  aborted_d <= ABORT && c_abort && !phy_stp && (pm == P_TX || pm == P_RC || (pm == P_RD && !nxt));

  case (pm)
  P_IDLE: begin
    nxt <= 1'b0;
    if (c_burst) begin
      dir <= 1'b1;
      nxt <= c_nxt;               // RxActive at the turnaround
      di  <= c_di;
      pm  <= P_BURST;
    end else if (link_cmd && c_acc) begin
      nxt     <= 1'b1;            // consumes the TXCMD in the next cycle
      cur_cmd <= phy_do;
      cmd_acc <= 1'b0;
      pm      <= (phy_do[7:6] == 2'b10) ? P_RC : P_TX;
    end
  end

  P_BURST: begin
    di <= c_di;
    if (c_end && !turn_up) begin
      dir <= 1'b0;
      nxt <= 1'b0;
      pm  <= P_IDLE;
      por <= 1'b0;
    end else
      nxt <= c_nxt && r_act_n && !por;
  end

  P_TX: begin
    if (phy_stp) begin
      nxt <= 1'b0;
      pm  <= P_IDLE;
    end else if (ABORT && c_abort) begin
      dir <= 1'b1; nxt <= c_nxt; di <= c_di; pm <= P_BURST;
    end else begin
      if (nxt) cmd_acc <= 1'b1;
      nxt <= c_nxt;
    end
  end

  P_RC: begin                     // this cycle consumed the TXCMD
    if (ABORT && c_abort) begin
      dir <= 1'b1; nxt <= c_nxt; di <= c_di; pm <= P_BURST;
    end else begin
      nxt <= c_nxt;
      pm  <= P_RD;
    end
  end

  P_RD: begin                     // data phase
    if (nxt) begin
      rdata <= phy_do;
      nxt   <= 1'b0;
      pm    <= P_RS;
    end else if (ABORT && c_abort) begin
      dir <= 1'b1; nxt <= c_nxt; di <= c_di; pm <= P_BURST;
    end else
      nxt <= c_nxt;
  end

  P_RS: begin                     // stp expected
    nxt <= 1'b0;
    pm  <= P_IDLE;
    if (phy_stp) begin
      if (cur_cmd[5:0] == 6'h04) begin
        if (rdata[5]) begin
          m_func <= 8'h41;
          m_otg  <= 8'h06;
          dir <= 1'b1; di <= c_di; pm <= P_BURST;   // PHY reset: dir high
        end else
          m_func <= rdata;
      end
      if (cur_cmd[5:0] == 6'h0a) m_otg <= rdata;
    end
  end
  default: pm <= P_IDLE;
  endcase
end

// ------------------------------------------------------------------ upstream
always @(posedge clk) begin
  if (f_past_valid && $past(usb_out_valid && !usb_out_ready)) begin
    assume(usb_out_valid);
    assume(usb_out_data    == $past(usb_out_data));
    assume(usb_out_last    == $past(usb_out_last));
    assume(usb_out_txerror == $past(usb_out_txerror));
  end
end

wire       up_acc = usb_out_valid && usb_out_ready;
reg        up_in = 1'b0;           // inside an upstream packet
reg  [3:0] up_pid = 4'h0;
reg        pid_pending = 1'b0;     // PID taken, TXCMD not yet accepted
reg  [7:0] up_idx = 8'd0;
reg  [7:0] up_len = 8'd0;
reg  [7:0] up_bk = 8'd0;
reg        up_err = 1'b0;
// usb2_tran_if never sends the reserved PID 0 (it would become a NOPID TXCMD)
always @(*) if (usb_out_valid && !up_in) assume(usb_out_data[3:0] != 4'h0);
// packets shorter than 200 bytes: the harness counters never saturate (the
// link logic does not depend on the length)
always @(*) if (usb_out_valid && up_in && up_idx >= 8'd199) assume(usb_out_last);

always @(posedge clk) begin
  if (rst) begin
    up_in <= 1'b0; pid_pending <= 1'b0; up_err <= 1'b0;
  end else begin
    if (up_in && usb_out_ready && !usb_out_valid) up_err <= 1'b1;   // underrun
    if (up_acc) begin
      if (!up_in) begin
        up_pid      <= usb_out_data[3:0];
        pid_pending <= 1'b1;
        up_idx      <= 8'd1;
        up_len      <= 8'd0;
        up_err      <= 1'b0;
        up_in       <= !usb_out_last;
      end else begin
        if (up_idx == K) up_bk <= usb_out_data;
        if (up_idx != 8'hff) up_idx <= up_idx + 1'b1;
        if (usb_out_last) begin
          up_in  <= 1'b0;
          up_len <= up_idx;
          if (usb_out_txerror) up_err <= 1'b1;
        end
      end
    end
    if (link_cmd && c_acc && !c_burst && phy_do[7:6] == 2'b01 && phy_do[3:0] != 4'h0)
      pid_pending <= 1'b0;
  end
end

// PHY side capture of a transmit
reg  [7:0]  c_idx = 8'd0;
reg  [15:0] c_crc = 16'hffff;
reg  [7:0]  c_bk = 8'd0;
always @(posedge clk) begin
  if (pm == P_IDLE && link_cmd && c_acc && !c_burst) begin
    c_idx <= 8'd0;
    c_crc <= 16'hffff;
  end else if (pm == P_TX && !is_chirp && !phy_stp && nxt && cmd_acc) begin
    if (c_idx + 1'b1 == K) c_bk <= phy_do;
    if (c_idx != 8'hfe) c_idx <= c_idx + 1'b1;
    c_crc <= crc16_upd(c_crc, phy_do);
  end
end

// ------------------------------------------------------------------ A, B
always @(*) begin
  if (f_past_valid) begin
    if (CK_A) begin
      // A6
      assert(phy_doe == !dir);
      // A1
      // (or in the turnaround of a PHY abort: the link cannot see dir rise
      // on the edge on which it decides to end the transfer)
      if (phy_stp)
        assert(p_state == ST_RESET || (pm == P_TX && cmd_acc) || pm == P_RS ||
               (turn_up && aborted_d));
      // A2
      if (pm == P_RS) assert(phy_stp && phy_do == 8'h00);
      if (pm == P_RD && nxt) assert(!phy_stp);
      // A3
      if (pm == P_TX && phy_stp) assert(phy_do == 8'h00 || phy_do == 8'hff);
      // A4
      if (link_cmd) begin
        assert(phy_do[7:6] != 2'b11);
        if (phy_do[7:6] == 2'b10) begin
          assert(p_cv && !p_cr && phy_do[5:0] == p_ca);
          assert(phy_do[5:0] == 6'h04 || phy_do[5:0] == 6'h0a);
        end
        if (phy_do[7:6] == 2'b01) begin
          assert(phy_do[5:4] == 2'b00);
          if (phy_do[3:0] == 4'h0)
            assert(m_func[4:3] == 2'b10 && m_func[1:0] == 2'b00);
          else
            assert(pid_pending && phy_do[3:0] == up_pid);
        end
      end
      // A5
      if (pm == P_TX && is_chirp && cmd_acc && nxt && !phy_stp) assert(phy_do == 8'h00);
    end
    if (CK_B) begin
      // B1, B2
      assert(commit == (p_cv && p_cr));
      if (commit) assert(cur_cmd[5:0] == p_ca && rdata == p_cd);
      if (p_cr) assert(p_cv);
    end
  end
end

reg       f_ls_ref = 1'b0;
reg [1:0] ref_ls = 2'b11;
always @(posedge clk) begin
  if (rxcmd_now && !por) ref_ls <= di[1:0];
  if (f_past_valid && !rst) begin
    // A7
    if (CK_A && !por) assert(p_ls == ref_ls);
    // B3
    if (CK_B && $past(p_cv && !p_cr && !rst)) begin
      assert(p_cv);
      assert(p_ca == $past(p_ca) && p_cd == $past(p_cd));
    end
  end
end

// ------------------------------------------------------------------ C
always @(*) begin
  if (f_past_valid && CK_C && pm == P_TX && phy_stp && !is_chirp && cmd_acc) begin
    // C1
    assert(cur_cmd[3:0] == up_pid);
    if (!up_err) begin
      // C2
      assert(!up_in);
      assert(phy_do == 8'h00);
      if (is_data_pid(up_pid)) begin
        if (up_len < 8'hf0) assert(c_idx == up_len + 2);
        assert(c_crc == 16'hb001);
      end else begin
        if (up_len < 8'hf0) assert(c_idx == up_len);
      end
      if (K >= 1 && K <= up_len && up_len < 8'hf0) assert(c_bk == up_bk);
    end else if (is_data_pid(up_pid)) begin
      // C3
      assert(phy_do == 8'hff || c_crc != 16'hb001);
    end
  end
end

// helper invariants for C (k-induction): the DUT TX pipeline phase by phase
localparam [2:0] ST_IDLE = 1, ST_TX_DATA_CRC = 3, ST_TX_DATA = 4, ST_TX_STOP = 7;
localparam [1:0] DT_NONDATA = 0, DT_DATA = 1, DT_CRC16_0 = 2, DT_CRC16_1 = 3;
(* keep *) wire        p_txreg, p_txacc, p_txerr, p_flush, p_txhs;
(* keep *) wire [15:0] p_ocrc;
(* keep *) wire [1:0]  p_dt;
wire        in_pkt  = (p_state == ST_TX_DATA || p_state == ST_TX_DATA_CRC || p_state == ST_TX_STOP) && !p_txreg;
wire [7:0]  ocrc_lo = p_txerr ? ~p_ocrc[7:0]  : p_ocrc[7:0];
wire [7:0]  ocrc_hi = p_txerr ? ~p_ocrc[15:8] : p_ocrc[15:8];
wire        tx_pm   = (pm == P_TX) && (cur_cmd[7:6] == 2'b01) && !is_chirp;
wire        abort_turn = (pm == P_BURST) && turn_up && aborted_d;   // DUT reacts at the end of this cycle
always @(*) begin
  if (f_past_valid && CK_HC) begin
    if (pid_pending || in_pkt || up_in) assert(up_pid != 4'h0);
    if (p_flush) assert(up_in);
    // link state <-> TXCMD on the bus <-> PHY model phase
    if (p_state == 3'd5) assert(p_txreg && phy_do[7:6] == 2'b10 && !p_txacc &&
                                (pm == P_IDLE || pm == P_BURST || (pm == P_RC && cur_cmd == phy_do)));
    if (p_txreg) assert(p_state == 3'd5 || p_state == ST_TX_STOP || p_state == ST_IDLE || p_state == 3'd2);
    if (p_txreg && p_state == ST_TX_STOP) assert(p_txacc && ((pm == P_RD && cur_cmd[7:6] == 2'b10) || abort_turn));
    if (pm == P_RC || pm == P_RD) assert(p_txreg && cur_cmd[7:6] == 2'b10);
    if (p_state == 3'd6) begin
      assert(!p_txreg);
      if (p_txacc) assert((pm == P_TX && is_chirp && cmd_acc) || abort_turn);
      else         assert(phy_do == 8'h40 && (pm == P_IDLE || pm == P_BURST || (pm == P_TX && is_chirp && !cmd_acc)));
    end
    if (pm == P_TX && is_chirp) assert(p_state == 3'd6 || (p_state == ST_IDLE && phy_stp));
    if (pm == P_TX) assert(cur_cmd[7:6] == 2'b01);
    if (!in_pkt && !p_flush) assert(!up_in);
    if (in_pkt && p_state != ST_TX_DATA && up_in) assert(p_flush && up_err);
    if (up_in) assert(up_idx >= 8'd1 && up_idx <= 8'd200);
    assert(up_len <= 8'd200 && c_idx <= 8'd202);
    if (in_pkt && p_txacc && up_err && p_state == ST_TX_DATA_CRC && p_dt == DT_CRC16_0)
      assert(c_idx <= (up_in ? up_idx - 8'd1 : up_len));
    if (in_pkt && p_txacc && up_err && p_state == ST_TX_STOP && p_dt == DT_CRC16_1)
      assert(c_idx <= (up_in ? up_idx : up_len + 8'd1));
    if (tx_pm) begin
      assert(cur_cmd == {4'b0100, up_pid});
      assert(!pid_pending);
      assert((in_pkt && cmd_acc == p_txacc) || (p_state == ST_IDLE && phy_stp && cmd_acc));
    end
    if (in_pkt && !p_txacc) begin
      assert(pm == P_IDLE || pm == P_BURST || (tx_pm && !cmd_acc));
      assert(phy_do == {4'b0100, up_pid});
      assert(p_ocrc == 16'h0000 && !p_flush && !up_err && !p_txerr);
      assert(pid_pending == !tx_pm);
      assert(p_dt == (is_data_pid(up_pid) ? DT_DATA : DT_NONDATA));
      if (tx_pm) assert(c_idx == 8'd0 && c_crc == 16'hffff);
      if (p_state == ST_TX_DATA) assert(up_in && up_idx == 8'd1);
      else                       assert(!up_in && up_len == 8'd0);
      if (p_state == ST_TX_DATA_CRC) assert(is_data_pid(up_pid));
      if (p_state == ST_TX_STOP)     assert(!is_data_pid(up_pid));
    end
    if (in_pkt && p_txacc) assert((tx_pm && cmd_acc) || abort_turn);
    if (in_pkt && p_txacc && !abort_turn) begin
      if (p_state == ST_TX_DATA) begin
        assert(up_in && !up_err && !p_flush);
        assert(c_idx + 8'd2 == up_idx);
        assert(p_ocrc == ~crc16_upd(c_crc, phy_do));
        assert(p_dt == (is_data_pid(up_pid) ? DT_DATA : DT_NONDATA));
        if (up_idx - 8'd1 == K) assert(phy_do == up_bk);
        if (K >= 8'd1 && K <= c_idx) assert(c_bk == up_bk);
      end
      if (p_state == ST_TX_DATA_CRC) assert(is_data_pid(up_pid));
      if (p_state == ST_TX_DATA_CRC && p_dt == DT_DATA) begin
        assert(!up_in && p_txerr == up_err && !p_flush);
        assert(p_txhs || !p_txerr);
        assert(c_idx + 8'd1 == up_len);
        assert(p_ocrc == ~crc16_upd(c_crc, phy_do));
        if (up_len == K) assert(phy_do == up_bk);
        if (K >= 8'd1 && K <= c_idx) assert(c_bk == up_bk);
      end
      if (p_state == ST_TX_DATA_CRC && p_dt != DT_DATA) begin
        assert(p_dt == DT_CRC16_0);
        assert(p_txerr == up_err);
        assert(phy_do == ocrc_lo);
        assert(p_ocrc == ~c_crc);
        if (!up_err) begin
          assert(!up_in && c_idx == up_len);
          if (K >= 8'd1 && K <= up_len) assert(c_bk == up_bk);
        end
      end
      if (p_state == ST_TX_STOP && p_dt == DT_CRC16_1) begin
        assert(is_data_pid(up_pid));
        assert(p_txerr == up_err);
        assert(phy_do == ocrc_hi);
        assert(c_crc == crc16_upd(~p_ocrc, ocrc_lo));
        if (!up_err) begin
          assert(!up_in && c_idx == up_len + 8'd1);
          if (K >= 8'd1 && K <= up_len) assert(c_bk == up_bk);
        end
      end
      if (p_state == ST_TX_STOP && p_dt != DT_CRC16_1) begin
        assert(p_dt == (is_data_pid(up_pid) ? DT_DATA : DT_NONDATA));
        assert(!up_in && p_txerr == up_err && !p_flush);
        assert(c_idx + 8'd1 == up_len);
        if (up_len == K) assert(phy_do == up_bk);
        if (K >= 8'd1 && K <= c_idx) assert(c_bk == up_bk);
        if (is_data_pid(up_pid)) assert(up_err && !p_txhs);
      end
    end
  end
end

// ------------------------------------------------------------------ D
// The reference runs one cycle after the bus, i.e. on the same inputs as the
// DUT parser (usb_in_valid_p etc.): packet start / end from RxActive as
// decoded above, bytes, RxError. Its state therefore maps 1:1 onto the DUT
// parser registers, which the helper invariants (CHECK bit 8) state.
localparam [2:0] PS_PID = 0, PS_DATA = 1, PS_TOKEN_B0 = 2, PS_TOKEN_B1 = 3,
                 PS_SOF_B0 = 4, PS_SOF_B1 = 5, PS_ERROR = 6, PS_NONE = 7;
wire r_start = !r_act && r_act_n;
wire r_end   = r_act && !r_act_n;

reg        q_data = 1'b0, q_start = 1'b0, q_end = 1'b0, r_act_q = 1'b0;
reg  [7:0] q_di = 8'h00;
reg        ref_rxerr = 1'b0;            // utmi_rxerror reference
reg        por_d = 1'b1;
always @(posedge clk) begin
  q_data  <= data_now && !por;
  por_d   <= por;
  q_di    <= di;
  q_start <= r_start;
  q_end   <= r_end;
  r_act_q <= r_act;
  if (por || turn_up || (!dir && dir_d)) ref_rxerr <= 1'b0;
  else if (rxcmd_now)                   ref_rxerr <= (di[5:4] == 2'b11);
end

reg  [2:0]  rq_ps = PS_NONE;
reg  [1:0]  rq_bpos = 2'd0;
reg  [7:0]  rq_h1, rq_h2, rq_h3;        // last three bytes
reg  [1:0]  rq_nb = 2'd0;               // bytes seen since reset (sat 3)
reg         rq_pid_seen = 1'b0;
reg  [15:0] rq_crc = 16'hffff;
reg         rq_vt = 1'b0;               // device owns the transaction
reg         rq_err = 1'b0;              // RxError during the packet
reg         rq_hold = 1'b0;             // token / handshake beat waiting for the end
reg  [7:0]  rq_hd = 8'h00;              // its data
reg         rq_hlen = 1'b0;             // byte(s) after it: packet too long
wire        h_out   = rq_hold && q_end;  // held beat given now (combinational)
wire        h_err   = rq_err || ref_rxerr || rq_hlen;

wire        pid_ok   = (~q_di[7:4] == q_di[3:0]);
wire        tok_ok   = (crc5({q_di[2:0], rq_h1}) == q_di[7:3]) && (rq_h1[6:0] == cfg_usb_addr);
wire [7:0]  rq_out3  = {(rq_bpos == 2'd2) ? 4'h0 : rq_h3[7:4], rq_h3[3:0]};   // PID nibble or byte

reg         x_v;
reg  [7:0]  x_d;
reg         x_l, x_e;
always @(*) begin
  x_v = 1'b0; x_d = 8'h00; x_l = 1'b0; x_e = 1'b0;
  if (q_data) begin
    case (rq_ps)
    PS_PID:
      if (!HOLD_LAST && pid_ok && (q_di[3:0] == R_PID_ACK || q_di[3:0] == R_PID_NAK ||
                     q_di[3:0] == R_PID_STALL || q_di[3:0] == R_PID_NYET)) begin
        x_v = rq_vt; x_d = {4'h0, q_di[3:0]}; x_l = 1'b1;
      end
    PS_DATA:
      if (rq_bpos >= 2'd2) begin x_v = 1'b1; x_d = rq_out3; end
    PS_TOKEN_B1:
      if (!HOLD_LAST && tok_ok) begin x_v = 1'b1; x_d = {q_di[2:0], rq_h1[7], rq_h2[3:0]}; x_l = 1'b1; end
    default: ;
    endcase
  end
  if (q_end && rq_ps == PS_DATA && rq_bpos >= 2'd2) begin
    x_v = 1'b1; x_d = rq_out3; x_l = 1'b1;
    x_e = rq_err || (rq_crc != 16'hb001);
  end
end

reg        e1_v = 1'b0;
reg  [7:0] e1_d;
reg        e1_l, e1_e;

always @(posedge clk) begin
  e1_v <= x_v && !rst; e1_d <= x_d; e1_l <= x_l; e1_e <= x_e;

  if (rst) begin
    rq_ps <= PS_NONE; rq_bpos <= 2'd0; rq_vt <= 1'b0; rq_err <= 1'b0;
    rq_hold <= 1'b0; rq_hlen <= 1'b0;
  end else begin
    rq_err <= q_start ? ref_rxerr : (rq_err | ref_rxerr);
    if (q_start) begin rq_ps <= PS_PID; rq_hold <= 1'b0; rq_hlen <= 1'b0; end
    if (q_data) begin
      rq_h1 <= q_di; rq_h2 <= rq_h1; rq_h3 <= rq_h2;
      if (rq_nb != 2'd3) rq_nb <= rq_nb + 1'b1;
      if (rq_bpos != 2'd3) rq_bpos <= rq_bpos + 1'b1;
      case (rq_ps)
      PS_PID: begin
        rq_bpos     <= 2'd0;
        rq_crc      <= 16'hffff;
        rq_pid_seen <= 1'b1;
        if (!pid_ok) begin
          rq_ps <= PS_ERROR; rq_vt <= 1'b0;
        end else case (q_di[3:0])
          R_PID_ACK, R_PID_NAK, R_PID_STALL, R_PID_NYET: begin
                     rq_ps <= PS_NONE;
                     if (HOLD_LAST) begin rq_hold <= rq_vt; rq_hd <= {4'h0, q_di[3:0]}; end
                   end
          R_PID_DATA0, R_PID_DATA1, R_PID_DATA2, R_PID_MDATA:
                     rq_ps <= rq_vt ? PS_DATA : PS_NONE;
          R_PID_OUT, R_PID_IN, R_PID_SETUP, R_PID_PING: rq_ps <= PS_TOKEN_B0;
          R_PID_SOF: rq_ps <= PS_SOF_B0;
          default:   begin rq_ps <= PS_ERROR; rq_vt <= 1'b0; end
        endcase
      end
      PS_DATA:     rq_crc <= crc16_upd(rq_crc, q_di);
      PS_TOKEN_B0: rq_ps <= PS_TOKEN_B1;
      PS_TOKEN_B1: begin
        rq_ps <= PS_NONE; rq_vt <= tok_ok;
        if (HOLD_LAST) begin rq_hold <= tok_ok; rq_hd <= {q_di[2:0], rq_h1[7], rq_h2[3:0]}; end
      end
      PS_NONE:     if (rq_hold) rq_hlen <= 1'b1;
      PS_SOF_B0:   rq_ps <= PS_SOF_B1;
      PS_SOF_B1:   rq_ps <= PS_NONE;
      default: ;
      endcase
    end
    if (q_end) begin
      rq_ps <= PS_NONE;
      if (rq_hold) begin
        rq_hold <= 1'b0;
        if (h_err) rq_vt <= 1'b0;
      end
    end
  end

  if (f_past_valid && !rst && CK_D) begin
    assert(rx_valid == (e1_v || h_out));
    if (e1_v) assert(!h_out);   // a DATA beat and a held beat never meet
    if (e1_v) begin
      assert(rx_data == e1_d);
      assert(rx_last == e1_l);
      if (e1_l) assert(rx_error == e1_e);
    end
    if (h_out) begin
      assert(rx_data == rq_hd);
      assert(rx_last);
      assert(rx_error == h_err);
    end
  end
end

// environment / link-reset consistency helpers (shared by C and D)
always @(*) begin
  if (CK_HD || CK_HC || CK_HE) assert(f_past_valid != init);   // cycle 0 <=> reset
  if (f_past_valid && (CK_HD || CK_HC || CK_HE)) begin
    if (dir && dir_d && nxt) assert(r_act);
    if ((pm == P_TX && !cmd_acc) || pm == P_RC) assert(nxt && !dir && !dir_d);
    if (pm == P_IDLE) assert(!nxt);
    if (por) assert(!r_act && dir && dir_d && pm == P_BURST && p_state == ST_RESET && por_d);
    if (pm != P_BURST) assert(!dir);
    if (pm == P_BURST) assert(dir);
    if (!dir && !dir_d) assert(!r_act);
    if (!por && !por_d) assert(p_state != ST_RESET);
    if (p_state == ST_RESET) assert(phy_do == 8'h00 && phy_stp);
    if (p_state == 3'd1) assert(phy_do == 8'h00 || (phy_stp && phy_do == 8'hff));
    if (p_state == 3'd2) assert(phy_do == 8'h00);
  end
end

// helper invariants for D (k-induction)
(* keep *) wire        p_rxact, p_rxact_prev, p_rxerr, p_inv, p_vt, p_errseen, p_nok;
(* keep *) wire [7:0]  p_ind, p_d1, p_d2, p_d3;
(* keep *) wire [2:0]  p_ps;
(* keep *) wire [1:0]  p_bpos;
(* keep *) wire [15:0] p_crc16;
(* keep *) wire        p_hold, p_hlen;
always @(*) begin
  if (f_past_valid && CK_HD) begin
    assert(p_hold == rq_hold);
    assert(p_hlen == rq_hlen);
    if (rq_hold) assert(rx_data == rq_hd && rx_last);
    if (rq_hold) assert(rq_ps == PS_NONE);
    if (!HOLD_LAST) assert(!rq_hold && !rq_hlen);
    // DUT <-> reference
    assert(p_rxact == r_act);
    assert(p_rxerr == ref_rxerr);
    assert(p_rxact_prev == r_act_q);
    assert(p_inv == q_data);
    if (q_data) assert(p_ind == q_di);
    assert(p_ps == rq_ps);
    assert(p_bpos == rq_bpos);
    assert(p_vt == rq_vt);
    assert(p_errseen == rq_err);
    if (rq_nb >= 2'd1 && !q_data) assert(p_ind == rq_h1);
    if (rq_nb >= 2'd1) assert(p_d1 == rq_h1);
    if (rq_nb >= 2'd2) assert(p_d2 == rq_h2);
    if (rq_nb >= 2'd3) assert(p_d3 == rq_h3);
    if (rq_ps == PS_DATA) begin
      assert(p_crc16 == ~rq_crc);
      assert(p_nok == (rq_crc != 16'hb001));
    end
    if (rq_ps != PS_NONE && rq_ps != PS_ERROR) assert(r_act_q || q_end);
    if (q_end) assert(!r_act && r_act_q);
    if (ref_rxerr) assert(r_act);
    if (rq_ps == PS_TOKEN_B0 || rq_ps == PS_SOF_B0) assert(rq_bpos == 2'd0);
    if (rq_ps == PS_TOKEN_B1 || rq_ps == PS_SOF_B1) assert(rq_bpos == 2'd1);
    if (rq_pid_seen) assert(rq_nb == 2'd3 || rq_nb > rq_bpos);
    if (rq_ps != PS_NONE && rq_ps != PS_ERROR && rq_ps != PS_PID) assert(rq_pid_seen);
    if (q_start) assert(r_act && !r_act_q);
  end
end

// ------------------------------------------------------------------ E, F
reg  [3:0]  fsm_d = 4'd0;
reg  [1:0]  ls_d = 2'b11;
reg  [17:0] ls_run = 18'd0, ls_run_d = 18'd0;    // cycles p_ls unchanged
reg  [17:0] nse0_run = 18'd0, nse0_d = 18'd0;    // cycles p_ls != SE0
reg  [17:0] hsq_run = 18'd0, hsq_d = 18'd0;      // cycles HS bus idle: squelch, no RxActive
reg         r_act_d = 1'b0;
reg  [17:0] st_cnt = 18'd0, st_cnt_d = 18'd0;    // cycles in this chirp FSM state
reg  [17:0] since_chirp = 18'd0;                 // since leaving FS_CHIRP_K
reg  [1:0]  pairs = 2'd0;
reg         hk = 1'b0;
reg         hk_b;
reg  [1:0]  pairs_b;
localparam [17:0] SAT = 18'h3ffff;

always @(posedge clk) begin
  fsm_d    <= p_fsm;
  ls_d     <= p_ls;
  ls_run_d <= ls_run;
  nse0_d   <= nse0_run;
  st_cnt_d <= st_cnt;
  ls_run   <= (p_ls != ls_d) ? 18'd0 : (ls_run == SAT) ? SAT : ls_run + 1'b1;
  nse0_run <= (p_ls == 2'b00) ? 18'd0 : (nse0_run == SAT) ? SAT : nse0_run + 1'b1;
  hsq_d    <= hsq_run;
  r_act_d  <= r_act;
  hsq_run  <= (p_ls != 2'b00 || r_act) ? 18'd0 : (hsq_run == SAT) ? SAT : hsq_run + 1'b1;
  st_cnt   <= (p_fsm != fsm_d) ? 18'd0 : (st_cnt == SAT) ? SAT : st_cnt + 1'b1;
  // chirp end: restart counting (the K / J rules still apply in this cycle)
  hk_b    = (p_fsm == FSM_WAIT_K && fsm_d == FSM_CHIRP_K) ? 1'b0 : hk;
  pairs_b = (p_fsm == FSM_WAIT_K && fsm_d == FSM_CHIRP_K) ? 2'd0 : pairs;
  if (p_fsm == FSM_WAIT_K && fsm_d == FSM_CHIRP_K) since_chirp <= 18'd0;
  else if (since_chirp != SAT) since_chirp <= since_chirp + 1'b1;
  hk    <= hk_b;
  pairs <= pairs_b;
  if (!hk_b && p_ls == 2'b10 && p_ls == ls_d && ls_run >= 150) hk <= 1'b1;
  if (hk_b && p_ls == 2'b01 && p_ls == ls_d && ls_run >= 150) begin
    hk <= 1'b0;
    pairs <= (pairs_b == 2'd3) ? 2'd3 : pairs_b + 1'b1;
  end
end

always @(*) begin
  if (f_past2 && fsm_d != 4'd0 && p_fsm != fsm_d) begin
    // E
    if (CK_E && p_fsm == FSM_HS_RESET) assert(fsm_d == FSM_WAIT_J && pairs == 2'd3);
    if (CK_F) begin
      // F1
      if (p_fsm == FSM_USB_RESET && (fsm_d == FSM_FS_IDLE || fsm_d == FSM_SUSPENDED))
        assert(ls_d == 2'b00 && ls_run_d >= 150);
      // F3
      if (p_fsm == FSM_ROLLBACK) assert(since_chirp >= 18'd60000);
      // F4
      if (p_fsm == FSM_HS_CHECK)
        assert(fsm_d == FSM_HS_IDLE && ls_d == 2'b00 && !r_act_d && hsq_d >= 18'd180000);
      // F5
      if (p_fsm == FSM_SUSPENDED && fsm_d == FSM_FS_IDLE) assert(nse0_d >= 18'd180000);
      // F6
      if (fsm_d == FSM_HS_CHECK) assert(st_cnt_d >= 18'd6000);
      // F9
      if (fsm_d == FSM_CHIRP_K) assert(st_cnt_d >= 18'd60000);
    end
  end
  if (f_past_valid && !rst && CK_F && !cfg_usb2_en) assert(p_fsm != FSM_CHIRP_K);   // F7
end


// helper invariants for E / F (k-induction): harness counters vs. DUT timers
(* keep *) wire [19:0] p_t0;
(* keep *) wire [8:0]  p_t1;
(* keep *) wire        p_t0r, p_t0a, p_t0s, p_t1r, p_t1a;
(* keep *) wire [1:0]  p_kj;
localparam [3:0] FSM_RESET = 0, FSM_RESET_WAIT = 1, FSM_OTG_CLEAR = 2, FSM_FS_ENABLE = 3;
wire t0_on = p_t0a && !p_t0r;
wire t1_on = p_t1a && !p_t1r;
always @(*) begin
  if (CK_HE) assert(f_past_valid != init);
  if (f_past_valid && CK_HE) begin
    // legal predecessors of the timed states
    if (p_fsm == FSM_CHIRP_K)  assert(fsm_d == FSM_CHIRP_K || fsm_d == FSM_USB_RESET);
    if (p_fsm == FSM_WAIT_K)   assert(fsm_d == FSM_WAIT_K || fsm_d == FSM_WAIT_J || fsm_d == FSM_CHIRP_K);
    if (p_fsm == FSM_WAIT_J)   assert(fsm_d == FSM_WAIT_K || fsm_d == FSM_WAIT_J);
    if (p_fsm == FSM_HS_CHECK) assert(fsm_d == FSM_HS_CHECK || fsm_d == FSM_HS_IDLE);
    if (p_fsm == FSM_ROLLBACK) assert(fsm_d == FSM_ROLLBACK || fsm_d == FSM_WAIT_K || fsm_d == FSM_WAIT_J);
    // timer activity per state
    if (p_fsm == FSM_RESET || p_fsm == FSM_RESET_WAIT || p_fsm == FSM_OTG_CLEAR ||
        p_fsm == FSM_FS_ENABLE || p_fsm == FSM_USB_RESET || p_fsm == FSM_HS_RESET ||
        p_fsm == FSM_RESUME || p_fsm == FSM_RBRESET)
      assert(!p_t0a);
    if (p_fsm == FSM_CHIRP_K || p_fsm == FSM_WAIT_K || p_fsm == FSM_WAIT_J ||
        p_fsm == FSM_HS_CHECK || p_fsm == FSM_ROLLBACK)
      assert(p_t0a);
    if (p_fsm >= FSM_FS_ENABLE && p_fsm != FSM_WAIT_K && p_fsm != FSM_WAIT_J && p_fsm != FSM_ROLLBACK)
      assert(!p_t1a);
    if (p_fsm == FSM_WAIT_K || p_fsm == FSM_WAIT_J) assert(p_kj <= 2'd2);
    if (p_t0r) assert(fsm_d != p_fsm || p_fsm == FSM_FS_IDLE || p_fsm == FSM_HS_IDLE ||
                      p_fsm == FSM_SUSPENDED || p_fsm == FSM_RESET || !p_t0a);
    // T0 counts since entering the state
    if ((p_fsm == FSM_CHIRP_K || p_fsm == FSM_HS_CHECK) && !p_t0r)
      assert(st_cnt == SAT || st_cnt == p_t0);
    if (p_fsm == FSM_CHIRP_K && !p_t0r) assert(p_t0 <= 20'd65536);
    if ((p_fsm == FSM_WAIT_K || p_fsm == FSM_WAIT_J) && !p_t0r)
      assert(since_chirp == SAT || since_chirp == p_t0);
    if ((p_fsm == FSM_WAIT_K || p_fsm == FSM_WAIT_J) && p_t0r) assert(fsm_d == FSM_CHIRP_K);
    // T0 counts a constant line state
    // (while a timer runs, the previous cycle had the line state it counts,
    //  else the DUT would have reset the timer)
    if ((p_fsm == FSM_SUSPENDED || (p_fsm == FSM_FS_IDLE && p_t0s)) && t0_on)
      assert(ls_d == 2'b00 && (ls_run == SAT || {2'b00, ls_run} >= p_t0 + 1'b1));
    // HS idle: T0 counts an idle bus (squelch and no RxActive)
    assert(p_rxact == r_act);
    if (p_fsm == FSM_HS_IDLE && t0_on)
      assert(ls_d == 2'b00 && !r_act_d && (hsq_run == SAT || {2'b00, hsq_run} >= p_t0 + 1'b1));
    if (p_fsm == FSM_FS_IDLE && !p_t0s && t0_on)
      assert(ls_d != 2'b00 && (nse0_run == SAT || {2'b00, nse0_run} >= p_t0 + 1'b1));
    // T1 counts a constant K / J, pairs counted by the harness
    if (p_fsm == FSM_WAIT_K && t1_on) assert(ls_d == 2'b10 && {9'd0, ls_run} >= p_t1 + 1'b1);
    if (p_fsm == FSM_WAIT_J && t1_on) assert(ls_d == 2'b01 && {9'd0, ls_run} >= p_t1 + 1'b1);
    if ((p_fsm == FSM_WAIT_K || p_fsm == FSM_WAIT_J) && fsm_d != FSM_CHIRP_K) begin
      if (p_fsm == FSM_WAIT_K) assert(pairs >= p_kj);
      if (p_fsm == FSM_WAIT_J) assert((hk && pairs >= p_kj) || pairs > p_kj);
      if (p_fsm == FSM_WAIT_K && p_ls == 2'b10 && ls_d == 2'b10 && ls_run >= 151) assert(hk || pairs > p_kj);
      if (p_fsm == FSM_WAIT_J && p_ls == 2'b01 && ls_d == 2'b01 && ls_run >= 151) assert(pairs > p_kj);
    end
  end
end

// ------------------------------------------------------------------ G
always @(*) begin
  if (f_past_valid && !rst && CK_G && !p_cv) begin
    if (p_fsm == FSM_FS_IDLE)   assert(m_func == 8'h45);
    if (p_fsm == FSM_HS_IDLE)   assert(m_func == 8'h40);
    if (p_fsm == FSM_SUSPENDED) assert(m_func == 8'h55);
    if (p_fsm == FSM_WAIT_K || p_fsm == FSM_WAIT_J) assert(m_func == 8'h54);
    if (p_fsm >= 4'd3) assert(m_otg == 8'h00);
  end
  if (f_past_valid && !rst && CK_G && !cfg_usb2_en)
    assert(m_func != 8'h40 && m_func != 8'h54 && !p_chirp);
end

// ------------------------------------------------------------------ covers
reg seen_hs = 0, seen_rollback = 0, seen_resume = 0, seen_collide = 0;
reg seen_abort_regw = 0, seen_abort_tx = 0, seen_rx_err = 0;
always @(posedge clk) begin
  if (p_fsm == FSM_HS_IDLE) seen_hs <= 1'b1;
  if (p_fsm == FSM_ROLLBACK) seen_rollback <= 1'b1;
  if (p_fsm == FSM_RESUME) seen_resume <= 1'b1;
  if (pm == P_IDLE && link_cmd && c_burst && phy_do[7:6] == 2'b01 && phy_do[3:0] != 0) seen_collide <= 1'b1;
  if ((pm == P_RC || pm == P_RD) && c_abort && ABORT && !nxt) seen_abort_regw <= 1'b1;
  if (pm == P_TX && !is_chirp && cmd_acc && c_abort && ABORT && !phy_stp) seen_abort_tx <= 1'b1;
  if (rx_valid && rx_last && rx_error) seen_rx_err <= 1'b1;
end

always @(*) begin
  if (f_past_valid && !rst && CK_COVER) begin
    if (COVER_HS) begin
      cover(p_fsm == FSM_HS_IDLE && !p_cv && m_func == 8'h40);
      cover(seen_resume && seen_hs && p_fsm == FSM_HS_IDLE && !p_cv);
      cover(pm == P_TX && phy_stp && up_err && is_data_pid(cur_cmd[3:0]) && phy_do == 8'h00 && c_idx >= 3);
    end else begin
    cover(seen_rollback && p_fsm == FSM_FS_IDLE && !p_cv);
    cover(seen_collide && pm == P_TX && phy_stp && is_data_pid(cur_cmd[3:0]) && c_idx >= 3 && !up_err);
    cover(seen_abort_regw && commit);
    cover(seen_abort_tx && pm == P_TX && phy_stp && is_data_pid(cur_cmd[3:0]) && !up_err);
    cover(rx_valid && rx_last && !rx_error && rx_data[3:0] == R_PID_DATA1);
    cover(seen_rx_err);
    cover(rx_valid && rx_data[3:0] == R_PID_SETUP);
    cover(rx_valid && rx_data[3:0] == R_PID_ACK);
    cover(pm == P_TX && phy_stp && phy_do == 8'hff);
    end
  end
end

endmodule
