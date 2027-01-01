// Copyright 2026 Vyges Inc.
// SPDX-License-Identifier: Apache-2.0
//
// pinmux_lite — Lightweight pin multiplexer with TL-UL slave interface
//
// Features:
//   - NUM_PINS configurable IO pins (default 16)
//   - Per-pin 2-bit function select (4 functions per pin)
//   - Per-pin output enable override
//   - Per-pin pull-up/pull-down enable
//   - Input sampling with 2-FF synchronizer
//
// Register map (32-bit aligned):
//   0x00  PIN_FUNC[0]  — [1:0] func select for pins 0-15 (2 bits each, packed)
//                        pins 0-15 in bits [31:0] (2 bits per pin)
//   0x04  PIN_FUNC[1]  — [1:0] func select for pins 16-31 (if NUM_PINS > 16)
//   0x10  PIN_OE       — [NUM_PINS-1:0] output enable override (1=output)
//   0x14  PIN_OUT      — [NUM_PINS-1:0] direct output value (when func=GPIO)
//   0x18  PIN_IN       — [NUM_PINS-1:0] sampled input values (read-only)
//   0x1C  PIN_PULL     — [NUM_PINS-1:0] pull enable (1=pull enabled)
//   0x20  PIN_PULLSEL  — [NUM_PINS-1:0] pull direction (1=pull-up, 0=pull-down)
//
// Function encoding per pin:
//   2'b00 = GPIO (direct from PIN_OUT/PIN_IN registers)
//   2'b01 = Function A (e.g. UART)
//   2'b10 = Function B (e.g. SPI)
//   2'b11 = Function C (reserved / custom)

`ifndef PINMUX_LITE_SV
`define PINMUX_LITE_SV

module pinmux_lite
  import tlul_pkg::*;
#(
  parameter int unsigned NUM_PINS = 16,
  parameter int unsigned NUM_FUNCS = 4   // functions per pin (2-bit select)
) (
  input  logic clk_i,
  input  logic rst_ni,

  // TL-UL slave interface
  input  tlul_pkg::tl_h2d_t tl_i,
  output tlul_pkg::tl_d2h_t tl_o,

  // Peripheral function inputs (active when selected via PIN_FUNC)
  // Function A inputs/outputs (e.g. UART)
  input  logic [NUM_PINS-1:0] func_a_out_i,    // function A output data
  input  logic [NUM_PINS-1:0] func_a_oe_i,     // function A output enable
  output logic [NUM_PINS-1:0] func_a_in_o,     // function A input data

  // Function B inputs/outputs (e.g. SPI)
  input  logic [NUM_PINS-1:0] func_b_out_i,
  input  logic [NUM_PINS-1:0] func_b_oe_i,
  output logic [NUM_PINS-1:0] func_b_in_o,

  // Function C inputs/outputs (reserved)
  input  logic [NUM_PINS-1:0] func_c_out_i,
  input  logic [NUM_PINS-1:0] func_c_oe_i,
  output logic [NUM_PINS-1:0] func_c_in_o,

  // External pad interface
  output logic [NUM_PINS-1:0] pad_out_o,       // pad output data
  output logic [NUM_PINS-1:0] pad_oe_o,        // pad output enable
  input  logic [NUM_PINS-1:0] pad_in_i,        // pad input data
  output logic [NUM_PINS-1:0] pad_pull_en_o,   // pad pull enable
  output logic [NUM_PINS-1:0] pad_pull_sel_o   // pad pull select (1=up, 0=down)
);

  // -------------------------------------------------------------------------
  // TL-UL request
  // -------------------------------------------------------------------------
  // A request is accepted unless a response is still waiting for the host: the
  // response stays valid and unchanged until it is taken.
  logic        rsp_valid_q;
  logic        req_ready, req_valid, req_write, req_illegal, req_mapped;
  logic [11:0] req_off;
  logic [31:0] wmask, wbits;

  assign req_ready   = !rsp_valid_q || tl_i.d_ready;
  assign req_valid   = tl_i.a_valid && req_ready;
  assign req_write   = (tl_i.a_opcode == PutFullData) || (tl_i.a_opcode == PutPartialData);
  // any other opcode changes nothing and is answered with an error
  assign req_illegal = !req_write && (tl_i.a_opcode != Get);
  assign req_off     = tl_i.a_address[11:0];
  // only the enabled byte lanes are written
  assign wmask = {{8{tl_i.a_mask[3]}}, {8{tl_i.a_mask[2]}}, {8{tl_i.a_mask[1]}}, {8{tl_i.a_mask[0]}}};
  assign wbits = tl_i.a_data & wmask;

  // -------------------------------------------------------------------------
  // Registers
  // -------------------------------------------------------------------------
  logic [1:0]          pin_func [NUM_PINS];  // function select per pin
  logic [NUM_PINS-1:0] pin_oe;              // output enable
  logic [NUM_PINS-1:0] pin_out;             // GPIO output
  logic [NUM_PINS-1:0] pin_pull;            // pull enable
  logic [NUM_PINS-1:0] pin_pullsel;         // pull direction

  // 2-FF input synchronizer
  logic [NUM_PINS-1:0] pad_in_sync1, pad_in_sync2;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      pad_in_sync1 <= '0;
      pad_in_sync2 <= '0;
    end else begin
      pad_in_sync1 <= pad_in_i;
      pad_in_sync2 <= pad_in_sync1;
    end
  end

  // -------------------------------------------------------------------------
  // Register read: the current value of the addressed register
  // -------------------------------------------------------------------------
  logic [31:0] rdata, wdata;

  always_comb begin
    rdata      = '0;
    req_mapped = 1'b1;
    case (req_off)
      12'h000: for (int i = 0; i < 16 && i < NUM_PINS; i++) rdata[i*2 +: 2] = pin_func[i];
      12'h004: for (int i = 16; i < 32 && i < NUM_PINS; i++) rdata[(i-16)*2 +: 2] = pin_func[i];
      12'h010: rdata[NUM_PINS-1:0] = pin_oe;
      12'h014: rdata[NUM_PINS-1:0] = pin_out;
      12'h018: rdata[NUM_PINS-1:0] = pad_in_sync2;
      12'h01C: rdata[NUM_PINS-1:0] = pin_pull;
      12'h020: rdata[NUM_PINS-1:0] = pin_pullsel;
      default: req_mapped = 1'b0;
    endcase
  end

  // the byte lanes that are not enabled keep their value
  assign wdata = (rdata & ~wmask) | wbits;

  // -------------------------------------------------------------------------
  // Register write
  // -------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      for (int i = 0; i < NUM_PINS; i++) pin_func[i] <= 2'b00;  // default: GPIO
      pin_oe      <= '0;
      pin_out     <= '0;
      pin_pull    <= '0;
      pin_pullsel <= '0;
    end else if (req_valid && req_write) begin
      case (req_off)
        12'h000: for (int i = 0; i < 16 && i < NUM_PINS; i++) pin_func[i] <= wdata[i*2 +: 2];
        12'h004: for (int i = 16; i < 32 && i < NUM_PINS; i++) pin_func[i] <= wdata[(i-16)*2 +: 2];
        12'h010: pin_oe      <= wdata[NUM_PINS-1:0];
        12'h014: pin_out     <= wdata[NUM_PINS-1:0];
        12'h01C: pin_pull    <= wdata[NUM_PINS-1:0];
        12'h020: pin_pullsel <= wdata[NUM_PINS-1:0];
        default: ;
      endcase
    end
  end

  // -------------------------------------------------------------------------
  // TL-UL response: in the next cycle, held while the host lets it wait
  // -------------------------------------------------------------------------
  logic        rsp_write_q, rsp_error_q;
  logic [31:0] rsp_data_q;
  logic [7:0]  rsp_source_q;
  logic [1:0]  rsp_size_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rsp_valid_q  <= 1'b0;
      rsp_write_q  <= 1'b0;
      rsp_error_q  <= 1'b0;
      rsp_data_q   <= '0;
      rsp_source_q <= '0;
      rsp_size_q   <= '0;
    end else if (req_ready) begin
      rsp_valid_q  <= req_valid;
      rsp_write_q  <= req_write || req_illegal;
      rsp_error_q  <= !req_mapped || req_illegal;
      // A write is answered with data 0: bus FIFOs clear the data of an AccessAck
      // and keep its check bits, so any other data would arrive with wrong ones.
      rsp_data_q   <= (req_write || req_illegal) ? '0 : rdata;
      rsp_source_q <= tl_i.a_source;
      rsp_size_q   <= tl_i.a_size;
    end
  end

  // The check bits of the answer: a host that looks at them takes an answer without them for a bus error.
  tl_d2h_t rsp;
  always_comb begin
    rsp                  = '0;
    rsp.a_ready          = req_ready;
    rsp.d_valid          = rsp_valid_q;
    rsp.d_opcode         = rsp_write_q ? AccessAck : AccessAckData;
    rsp.d_size           = rsp_size_q;
    rsp.d_source         = rsp_source_q;
    rsp.d_data           = rsp_data_q;
    rsp.d_error          = rsp_error_q;
    tl_o                 = rsp;
    tl_o.d_user.rsp_intg  = get_rsp_intg(rsp);
    tl_o.d_user.data_intg = get_data_intg(rsp_data_q);
  end

  // -------------------------------------------------------------------------
  // Pin mux logic
  // -------------------------------------------------------------------------
  always_comb begin
    for (int i = 0; i < NUM_PINS; i++) begin
      case (pin_func[i])
        2'b00: begin  // GPIO
          pad_out_o[i] = pin_out[i];
          pad_oe_o[i]  = pin_oe[i];
        end
        2'b01: begin  // Function A
          pad_out_o[i] = func_a_out_i[i];
          pad_oe_o[i]  = func_a_oe_i[i];
        end
        2'b10: begin  // Function B
          pad_out_o[i] = func_b_out_i[i];
          pad_oe_o[i]  = func_b_oe_i[i];
        end
        2'b11: begin  // Function C
          pad_out_o[i] = func_c_out_i[i];
          pad_oe_o[i]  = func_c_oe_i[i];
        end
      endcase
    end
  end

  // Route sampled input to all function interfaces
  assign func_a_in_o = pad_in_sync2;
  assign func_b_in_o = pad_in_sync2;
  assign func_c_in_o = pad_in_sync2;

  // Pull control
  assign pad_pull_en_o  = pin_pull;
  assign pad_pull_sel_o = pin_pullsel;

endmodule

`endif // PINMUX_LITE_SV
