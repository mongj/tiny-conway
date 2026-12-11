/*
 * Copyright (c) 2024 Ciro Cattuto
 * based on the VGA examples by Uri Shaked
 * and on tt07-conway-term (https://github.com/ccattuto/tt07-conway-term)
 * SPDX-License-Identifier: Apache-2.0
 *
 * Area-optimised rewrite to fit a single GF180 tile:
 *   - 18x18 toroidal board held in ONE shift ring that rotates every clock
 *     (no per-cell write-enable muxes, no second "next state" array)
 *   - the next generation is computed in a single N-clock pass; a short
 *     delay line of recently emitted (old) cells provides the 3x3 window
 *   - a one-row line buffer feeds the display (no N:1 read mux)
 *   - ui[7:3] sets a rate of random single-cell flips per generation
 */

`default_nettype none

module tt_um_mongj_tiny_conway(
  input  wire [7:0] ui_in,    // Dedicated inputs
  output wire [7:0] uo_out,   // Dedicated outputs
  input  wire [7:0] uio_in,   // IOs: Input path
  output wire [7:0] uio_out,  // IOs: Output path
  output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
  input  wire       ena,      // always 1 when the design is powered, so you can ignore it
  input  wire       clk,      // clock
  input  wire       rst_n     // reset_n - low to reset
);

// ----------------- PARAMETERS -------------------------

// Board is COLS x ROWS, stored column-major: cell index = col * ROWS + row,
// so the storage stride is S = ROWS. Neither needs to be a power of two.
parameter COLS = 18, ROWS = 18;                // 18 x 18 board
parameter CELL = 26;                          // cell size in pixels (8..32)
parameter X0   = 86;                           // board origin on screen
parameter Y0   = 6;
parameter SEED = 16'h062C;                    // LFSR value at reset: picks a long-lived first board

localparam N       = COLS * ROWS;
localparam S       = ROWS;
localparam logN    = $clog2(N);
localparam logC    = $clog2(COLS);
localparam logS    = $clog2(S);
localparam D       = S + 1;                   // centre of the window trails the head by D
localparam WLEN    = 2*D;                     // window covers offsets -D..+D (head is +D)

localparam FRAMES_PER_GEN = 6;                // 60 Hz / 6 = 10 generations per second
localparam GEN_LINE       = 490;              // vblank line on which a generation pass runs
localparam H_MAX          = 799;              // last pixel of a line (hvsync_generator)
localparam V_MAX          = 524;              // last line of a frame

localparam [31:0] SUB_LAST_W = CELL - 1;      // last pixel of a cell
localparam [31:0] ICON_HI_W  = CELL - 4;      // icon spans pixels 3 .. CELL-4
localparam [31:0] CORN_HI_W  = CELL - 7;      // corner cut-outs are 4 pixels wide
localparam [4:0]  SUB_LAST   = SUB_LAST_W[4:0];
localparam [4:0]  SUB_PEN    = SUB_LAST - 1'b1;                   // second-to-last pixel
localparam [4:0]  ICON_HI    = ICON_HI_W[4:0];
localparam [4:0]  CORN_HI    = CORN_HI_W[4:0];
localparam [31:0] COL_LAST_W = COLS - 1;
localparam [31:0] ROW_LAST_W = ROWS - 1;
localparam [logC-1:0] COL_LAST = COL_LAST_W[logC-1:0];
localparam [logS-1:0] ROW_LAST = ROW_LAST_W[logS-1:0];

// ----------------- IO -------------------------

wire running   = ~ui_in[0];   // ui[0]: pause
wire randomize =  ui_in[1];   // ui[1]: re-seed the board on the next generation
wire fast      =  ui_in[2];   // ui[2]: one generation per frame
// ui[7:3]: perturbation rate. Each generation every cell flips with probability
// rate / 1024 (0 = off, 31 = about 10 flips per generation on the 18x18 board).

wire hsync, vsync, video_active;
wire [9:0] pix_x, pix_y;
wire [1:0] R, G, Bl;

// TinyVGA PMOD
assign uo_out  = {hsync, Bl[0], G[0], R[0], vsync, Bl[1], G[1], R[1]};
assign uio_out = 0;
assign uio_oe  = 0;
wire _unused_ok = &{ena, uio_in};

// Reset is registered once so its large fan-out starts from a flop rather than
// straight from the input pad. Everything leaves reset one clock after rst_n.
reg reset;
always @(posedge clk)
  reset <= ~rst_n;

hvsync_generator hvsync_gen(
  .clk(clk),
  .reset(reset),
  .hsync(hsync),
  .vsync(vsync),
  .display_on(video_active),
  .hpos(pix_x),
  .vpos(pix_y)
);

// ----------------- BOARD STORAGE -------------------------
//
// ring[k] holds "slot" (k + t) mod N at time t; the ring rotates every clock.
// Cell c lives in slot (c + off) mod N. We track e = (t - off) mod N, so
// cell c is currently in ring[(c - e) mod N].

reg [N-1:0]    ring;
reg [WLEN-1:0] win;           // win[j] = value emitted from ring[0] j+1 clocks ago
reg [logN-1:0] e;
reg [logS-1:0] crow;          // e mod S: row of the cell at the ring head

wire head = ring[0];
wire ring_in;

always @(posedge clk) begin
  ring <= {ring_in, ring[N-1:1]};
  win  <= {win[WLEN-2:0], head};
end

// ----------------- GENERATION CONTROL -------------------------

reg [2:0] frame_cnt;
reg       seed;               // pending randomisation (set by reset)
reg       pass_go;            // a pass runs on the next GEN_LINE
reg       pass_rnd;           // that pass writes random cells
reg [4:0] rate;               // perturbation rate, latched with the pass decision

// The pass decision is latched one line ahead so it is stable for the whole pass.
wire arm_line  = (pix_y == GEN_LINE - 1) & (pix_x == 0);
wire gen_due   = fast | (frame_cnt == 0);
// The pass runs on pixels 0 .. N-1 of GEN_LINE. Its control signals are
// decided one pixel early and registered, so they start from flops.
wire pre_pass = (pix_y == GEN_LINE - 1) & (pix_x == H_MAX);   // pixel before the pass
wire on_gen   = (pix_y == GEN_LINE);
reg  in_pass, pass_last;
reg  bs_win;                  // pass pixel < S - 2: bsave may capture
reg  hz_win;                  // pass pixel >= N - S + 2: ring[S - 2] was already rewritten
always @(posedge clk) begin
  in_pass   <= pass_go & (pre_pass | (on_gen & (pix_x < N - 1)));
  pass_last <= pass_go & on_gen & (pix_x == N - 2);
  bs_win    <= pass_go & (pre_pass | (on_gen & (pix_x < S - 3)));
  hz_win    <= pass_go & on_gen & (pix_x >= N - S + 1) & (pix_x < N - 1);
end

// e + 1 and e + 1 - D = e - S, both mod N
wire [logN:0]   e_sum  = {1'b0, e} + (pass_last ? N - S : 1);
wire [logN-1:0] e_next = (e_sum >= N) ? e_sum[logN-1:0] - N : e_sum[logN-1:0];

always @(posedge clk) begin
  if (reset) begin
    frame_cnt <= 0;
    seed      <= 1;
    pass_go   <= 0;
    pass_rnd  <= 0;
    rate      <= 0;
    e         <= 0;
    crow      <= 0;
  end else begin
    if (arm_line) begin
      pass_go  <= seed | (running & gen_due);
      pass_rnd <= seed | randomize;
      rate     <= ui_in[7:3];
      if (running)
        frame_cnt <= (frame_cnt == FRAMES_PER_GEN - 1) ? 3'd0 : frame_cnt + 3'd1;
    end
    if (pass_last)
      seed <= 0;
    // ring slot t gets the new value of the cell emitted D clocks earlier, so
    // each pass moves the board forward by D = S + 1 slots: e steps by 1 - D
    // = -S instead of +1. N is a multiple of S, so e mod S holds still then.
    e    <= e_next;
    if (!pass_last)
      crow <= (crow == ROW_LAST) ? 0 : crow + 1'b1;
  end
end

// ----------------- RNG -------------------------

reg [15:0] lfsr;
wire rng = lfsr[0];

always @(posedge clk) begin
  if (reset)
    lfsr <= SEED;
  else
    lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
end

// Perturbations use a second LFSR, so the seed board above is unchanged. It
// leaps 10 steps per clock: its low 10 bits are 10 fresh bits of the sequence
// on every clock, so each cell gets its own random number and neighbouring
// cells' flips are independent. The decision is registered: it is random
// anyway, and this keeps the compare off the ring input path.
function [15:0] leap10(input [15:0] s);
  integer i;
  begin
    leap10 = s;
    for (i = 0; i < 10; i = i + 1)
      leap10 = {leap10[14:0], leap10[15] ^ leap10[13] ^ leap10[12] ^ leap10[10]};
  end
endfunction

reg [15:0] plfsr;
reg        flip;
always @(posedge clk) begin
  if (reset) begin
    plfsr <= 16'hACE1;
    flip  <= 0;
  end else begin
    plfsr <= leap10(plfsr);
    flip  <= (plfsr[9:0] < {5'd0, rate});
  end
end

// ----------------- NEXT STATE (Conway rules) -------------------------
//
// w[i] is the cell emitted from the ring head i clocks ago (w[0] is the head
// itself). During a pass the centre cell is w[D], and cell (centre + o) is
// w[D - o]. Rows wrap inside each column and columns wrap through the ring.
//
// Ordinary neighbours are at most S + 1 cells away. Wrapping rows needs two
// cells 2S - 1 away; rather than lengthen the window to 4S - 1 for them:
//   - bottom row: the top cell of the left column is saved in `tl` when it is
//     the oldest cell in the window (centre on row 1).
//   - top row: the bottom cell of the right column has not reached the head
//     yet, so it is read straight from ring[S - 2]. In the last S - 2 clocks of
//     a pass that slot has already been rewritten; the cell it needs then was
//     the bottom-row cell emitted in the first S - 2 clocks, saved in `bsave`.

wire [WLEN:0] w = {win, head};

wire [logS-1:0] cen_row = (crow == 0) ? ROW_LAST : crow - 1'b1;   // (e - D) mod S
wire top = (cen_row == 0);
wire bot = (cen_row == ROW_LAST);

reg tl, bsave;
always @(posedge clk) begin
  if (cen_row == 1)
    tl <= w[2*D];
  if (bs_win && crow == ROW_LAST)
    bsave <= head;
end

wire br = hz_win ? bsave : ring[S - 2];   // bottom of right column

wire n_l  = w[D + S];
wire n_r  = w[D - S];
wire n_u  = top ? w[D - (S - 1)] : w[D + 1];
wire n_d  = bot ? w[D + (S - 1)] : w[D - 1];
wire n_lu = top ? w[D + 1]       : w[D + S + 1];
wire n_ld = bot ? tl             : w[D + S - 1];
wire n_ru = top ? br             : w[D - S + 1];
wire n_rd = bot ? w[D - 1]       : w[D - S - 1];

wire [3:0] neighbours = {3'b0, n_l } + {3'b0, n_r } + {3'b0, n_u } + {3'b0, n_d }
                      + {3'b0, n_lu} + {3'b0, n_ld} + {3'b0, n_ru} + {3'b0, n_rd};
wire alive     = w[D];
wire next_cell = (neighbours == 3) | (alive & (neighbours == 2));

assign ring_in = in_pass ? (pass_rnd ? rng : next_cell ^ flip) : head;

// ----------------- DISPLAY -------------------------
//
// CELL x CELL pixel cells, board area starts at (X0, Y0). Cell position and the
// pixel offset inside the cell come from small counters, so neither CELL nor the
// board size need be a power of two.
//
// The ring cannot be read at an arbitrary cell without an N:1 mux, so the
// display goes through a one-row line buffer instead. The last scanline of each
// cell row (and the line above the board) is blank apart from the grid, so on
// that line the buffer captures the next row as its cells pass the ring head:
// one shift every S clocks, starting at column 0. On the other board lines the
// buffer rotates once per cell and the beam always reads lb[0]; after COLS
// rotations it is back where it started. A capture takes at most 2N clocks, so
// N must be at most 400 (one 800-clock line).

reg [4:0]      hsub, vsub;    // pixel offset inside the cell
reg [logC-1:0] hcol;
reg [logS-1:0] vrow;
reg            hin, vin;      // beam is inside the board horizontally / vertically
reg [COLS-1:0] lb;            // line buffer: lb[0] is the cell under the beam
reg            cap_on, cap_done;
reg            cap_line;      // this is a capture line (set up at the end of the line before)
reg [logS:0]   cap_row;       // row it captures
reg            cap_r, disp_r; // registered line-buffer shift enables

wire line_end  = (pix_x == H_MAX);
wire v_start   = (pix_y == ((Y0 == 0) ? V_MAX : Y0 - 1));
wire pre_start = (pix_y == ((Y0 == 0) ? V_MAX - 1 : (Y0 == 1) ? V_MAX : Y0 - 2));

// Capture lines are the line above the board and the last line of every cell
// row. Both shift enables are registered, so they reach the COLS line-buffer
// flops straight from a flop: the capture shifts in win[0] (the head one clock
// later) and the display shift is decided one pixel early.
wire at_row     = ({1'b0, crow} == cap_row);                        // head is in cap_row
wire at_col0    = ({{(logN-logS){1'b0}}, cap_row} == {1'b0, e});    // head is (col 0, cap_row)
wire last_col   = (e >= N - S);                                     // head is in the last column
wire cap_shift  = cap_line & ~cap_done & (cap_on | at_col0) & at_row;
wire disp_early = hin & vin & ~cap_line & (hsub == SUB_PEN);

always @(posedge clk) begin
  if (reset) begin
    hin  <= 0; hsub <= 0; hcol <= 0;
    vin  <= 0; vsub <= 0; vrow <= 0;
    cap_on <= 0; cap_done <= 0;
    cap_line <= 0; cap_row <= 0; cap_r <= 0; disp_r <= 0;
  end else begin
    cap_r  <= cap_shift;
    disp_r <= disp_early;

    if (pix_x == X0 - 1 || (X0 == 0 && line_end)) begin
      hin <= 1; hsub <= 0; hcol <= 0;
    end else if (hin) begin
      if (hsub == SUB_LAST) begin
        hsub <= 0;
        hcol <= hcol + 1'b1;
        if (hcol == COL_LAST) hin <= 0;
      end else
        hsub <= hsub + 1'b1;
    end

    if (line_end) begin
      cap_on <= 0; cap_done <= 0;
      cap_line <= pre_start | (vin & (vsub == SUB_PEN));
      cap_row  <= pre_start ? 0 : {1'b0, vrow} + 1'b1;
      if (v_start) begin
        vin <= 1; vsub <= 0; vrow <= 0;
      end else if (vin) begin
        if (vsub == SUB_LAST) begin
          vsub <= 0;
          vrow <= vrow + 1'b1;
          if (vrow == ROW_LAST) vin <= 0;
        end else
          vsub <= vsub + 1'b1;
      end
    end else if (cap_shift) begin
      cap_on   <= ~last_col;
      cap_done <= last_col;
    end
  end
end

always @(posedge clk)
  if (cap_r | disp_r)
    lb <= {cap_r ? win[0] : lb[0], lb[COLS-1:1]};

wire cell_alive = lb[0];

// round "live cell" icon: a (CELL-6)-pixel square with 4-pixel corners cut off
wire ix_in  = (hsub >= 3) && (hsub <= ICON_HI);
wire iy_in  = (vsub >= 3) && (vsub <= ICON_HI);
wire cx     = (hsub <= 6) || (hsub >= CORN_HI);
wire cy     = (vsub <= 6) || (vsub >= CORN_HI);
wire icon_pixel = ix_in & iy_in & ~(cx & cy);

wire lit = video_active & hin & vin;
wire on  = cell_alive & icon_pixel;

assign R  = lit ? {on, 1'b1} : 2'b00;
assign G  = lit ? {on, 1'b1} : 2'b00;
assign Bl = 2'b01;

endmodule
