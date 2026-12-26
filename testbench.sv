`include "uvm_macros.svh"
import uvm_pkg::*;

// ---------- Interface ----------
interface uart_if(input logic clk);
  logic rst_n, tx_start, tx, tx_busy, tx_done, rx_valid, framing_error;
  logic [7:0] tx_data, rx_data;
endinterface

// ---------- DUT TX ----------
module uart_tx #(parameter CLKS_PER_BIT = 10)(
  input logic clk, rst_n, tx_start,
  input logic [7:0] tx_data,
  output logic tx, tx_busy, tx_done
);
  typedef enum logic [1:0] {IDLE, START, DATA, STOP} state_t;
  state_t state; logic [7:0] data_reg; logic [2:0] bit_idx; logic [15:0] clk_cnt;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin state<=IDLE; tx<=1; tx_busy<=0; tx_done<=0; data_reg<=0; bit_idx<=0; clk_cnt<=0; end
    else begin
      tx_done <= 0;
      case (state)
        IDLE: begin tx<=1; tx_busy<=0; clk_cnt<=0; bit_idx<=0;
          if (tx_start) begin data_reg<=tx_data; tx_busy<=1; state<=START; end end
        START: begin tx<=0;
          if (clk_cnt==CLKS_PER_BIT-1) begin clk_cnt<=0; state<=DATA; end else clk_cnt<=clk_cnt+1; end
        DATA: begin tx<=data_reg[bit_idx];
          if (clk_cnt==CLKS_PER_BIT-1) begin clk_cnt<=0;
            if (bit_idx==7) state<=STOP; else bit_idx<=bit_idx+1;
          end else clk_cnt<=clk_cnt+1; end
        STOP: begin tx<=1;
          if (clk_cnt==CLKS_PER_BIT-1) begin clk_cnt<=0; tx_done<=1; tx_busy<=0; state<=IDLE; end
          else clk_cnt<=clk_cnt+1; end
      endcase
    end
  end
endmodule

// ---------- DUT RX ----------
module uart_rx #(parameter CLKS_PER_BIT = 10)(
  input logic clk, rst_n, rx,
  output logic [7:0] rx_data,
  output logic rx_valid, framing_error
);
  typedef enum logic [1:0] {IDLE, START, DATA, STOP} state_t;
  state_t state; logic [7:0] data_reg; logic [2:0] bit_idx; logic [15:0] clk_cnt;
  logic rx_sync1, rx_sync2;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin rx_sync1<=1; rx_sync2<=1; end
    else begin rx_sync1<=rx; rx_sync2<=rx_sync1; end
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin state<=IDLE; rx_data<=0; rx_valid<=0; framing_error<=0; data_reg<=0; bit_idx<=0; clk_cnt<=0; end
    else begin
      rx_valid <= 0;
      case (state)
        IDLE: begin clk_cnt<=0; bit_idx<=0; framing_error<=0;
          if (rx_sync2==0) state<=START; end
        START: begin
          if (clk_cnt==(CLKS_PER_BIT/2)-1) begin
            if (rx_sync2==0) begin clk_cnt<=0; state<=DATA; end else state<=IDLE;
          end else clk_cnt<=clk_cnt+1; end
        DATA: begin
          if (clk_cnt==CLKS_PER_BIT-1) begin clk_cnt<=0; data_reg[bit_idx]<=rx_sync2;
            if (bit_idx==7) state<=STOP; else bit_idx<=bit_idx+1;
          end else clk_cnt<=clk_cnt+1; end
        STOP: begin
          if (clk_cnt==CLKS_PER_BIT-1) begin clk_cnt<=0;
            if (rx_sync2==1) begin rx_data<=data_reg; rx_valid<=1; end else framing_error<=1;
            state<=IDLE;
          end else clk_cnt<=clk_cnt+1; end
      endcase
    end
  end
endmodule

// ---------- UVM ----------
class uart_item extends uvm_sequence_item;
  rand bit [7:0] data;
  `uvm_object_utils_begin(uart_item)
    `uvm_field_int(data, UVM_ALL_ON)
  `uvm_object_utils_end
  function new(string name="uart_item"); super.new(name); endfunction
endclass

class uart_seq extends uvm_sequence#(uart_item);
  `uvm_object_utils(uart_seq)
  function new(string name="uart_seq"); super.new(name); endfunction
  task body();
    uart_item tr;
    repeat(10) begin
      tr = uart_item::type_id::create("tr");
      start_item(tr); assert(tr.randomize()); finish_item(tr);
    end
  endtask
endclass

class uart_driver extends uvm_driver#(uart_item);
  `uvm_component_utils(uart_driver)
  virtual uart_if vif;
  uvm_analysis_port#(uart_item) ap;
  function new(string name, uvm_component parent); super.new(name,parent); ap=new("ap",this); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if(!uvm_config_db#(virtual uart_if)::get(this,"","vif",vif)) `uvm_fatal("NOVIF","vif illa")
  endfunction
  task run_phase(uvm_phase phase);
    vif.tx_start=0; vif.tx_data=0;
    wait(vif.rst_n==1);
    forever begin
      seq_item_port.get_next_item(req);
      ap.write(req);
      @(posedge vif.clk); vif.tx_data=req.data; vif.tx_start=1;
      @(posedge vif.clk); vif.tx_start=0;
      wait(vif.rx_valid); @(posedge vif.clk);
      seq_item_port.item_done();
    end
  endtask
endclass

class uart_monitor extends uvm_monitor;
  `uvm_component_utils(uart_monitor)
  virtual uart_if vif;
  uvm_analysis_port#(uart_item) ap;
  covergroup uart_cg;
    cp_data: coverpoint vif.rx_data {
      bins low  = {[0:63]};
      bins mid  = {[64:191]};
      bins high = {[192:255]};
    }
  endgroup
  function new(string name, uvm_component parent); super.new(name,parent); ap=new("ap",this); uart_cg=new(); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if(!uvm_config_db#(virtual uart_if)::get(this,"","vif",vif)) `uvm_fatal("NOVIF","vif illa")
  endfunction
  task run_phase(uvm_phase phase);
    uart_item tr;
    forever begin
      @(posedge vif.clk);
      if(vif.rx_valid) begin
        tr=uart_item::type_id::create("tr"); tr.data=vif.rx_data;
        uart_cg.sample(); ap.write(tr);
      end
    end
  endtask
endclass

class uart_scoreboard extends uvm_scoreboard;
  `uvm_component_utils(uart_scoreboard)
  uvm_analysis_imp#(uart_item, uart_scoreboard) imp;
  int pass_cnt=0, fail_cnt=0;
  bit [7:0] exp_q[$];
  function new(string name, uvm_component parent); super.new(name,parent); imp=new("imp",this); endfunction
  function void write(uart_item tr);
    // driver sends expected first, monitor sends actual; use flag via queue size trick:
    // Expected items are pushed by driver port connected to exp_imp below.
  endfunction
  function void report_phase(uvm_phase phase);
    `uvm_info("SB",$sformatf("PASS=%0d FAIL=%0d",pass_cnt,fail_cnt),UVM_LOW)
  endfunction
endclass

// Scoreboard with two imps using subscriber classes
class sb_exp_sub extends uvm_subscriber#(uart_item);
  `uvm_component_utils(sb_exp_sub)
  uart_scoreboard sb;
  function new(string name, uvm_component parent); super.new(name,parent); endfunction
  function void write(uart_item t); sb.exp_q.push_back(t.data); endfunction
endclass

class sb_act_sub extends uvm_subscriber#(uart_item);
  `uvm_component_utils(sb_act_sub)
  uart_scoreboard sb;
  function new(string name, uvm_component parent); super.new(name,parent); endfunction
  function void write(uart_item t);
    if(sb.exp_q.size()>0) begin
      bit [7:0] exp = sb.exp_q.pop_front();
      if(exp==t.data) begin sb.pass_cnt++; `uvm_info("SB",$sformatf("PASS exp=%h got=%h",exp,t.data),UVM_LOW) end
      else begin sb.fail_cnt++; `uvm_error("SB",$sformatf("FAIL exp=%h got=%h",exp,t.data)) end
    end
  endfunction
endclass

class uart_agent extends uvm_agent;
  `uvm_component_utils(uart_agent)
  uart_driver drv; uart_monitor mon; uvm_sequencer#(uart_item) sqr;
  function new(string name, uvm_component parent); super.new(name,parent); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    drv=uart_driver::type_id::create("drv",this);
    mon=uart_monitor::type_id::create("mon",this);
    sqr=uvm_sequencer#(uart_item)::type_id::create("sqr",this);
  endfunction
  function void connect_phase(uvm_phase phase); drv.seq_item_port.connect(sqr.seq_item_export); endfunction
endclass

class uart_env extends uvm_env;
  `uvm_component_utils(uart_env)
  uart_agent agt; uart_scoreboard sb; sb_exp_sub exp_sub; sb_act_sub act_sub;
  function new(string name, uvm_component parent); super.new(name,parent); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    agt=uart_agent::type_id::create("agt",this);
    sb=uart_scoreboard::type_id::create("sb",this);
    exp_sub=sb_exp_sub::type_id::create("exp_sub",this);
    act_sub=sb_act_sub::type_id::create("act_sub",this);
    exp_sub.sb=sb; act_sub.sb=sb;
  endfunction
  function void connect_phase(uvm_phase phase);
    agt.drv.ap.connect(exp_sub.analysis_export);
    agt.mon.ap.connect(act_sub.analysis_export);
  endfunction
endclass

class uart_test extends uvm_test;
  `uvm_component_utils(uart_test)
  uart_env env;
  function new(string name, uvm_component parent); super.new(name,parent); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase); env=uart_env::type_id::create("env",this);
  endfunction
  task run_phase(uvm_phase phase);
    uart_seq seq;
    phase.raise_objection(this);
    seq=uart_seq::type_id::create("seq");
    seq.start(env.agt.sqr);
    #200;
    `uvm_info("COV",$sformatf("Functional Coverage = %0.2f%%",$get_coverage()),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// ---------- Assertions ----------
module uart_assertions(input logic clk, rst_n, tx, rx_valid, framing_error);
  // rx_valid and framing_error must not be high together
  property p_no_both;
    @(posedge clk) disable iff(!rst_n) !(rx_valid && framing_error);
  endproperty
  a_no_both: assert property(p_no_both) else $error("ASSERT FAIL: rx_valid + framing_error");
endmodule

// ---------- Top ----------
module tb;
  logic clk=0; always #5 clk=~clk;
  uart_if vif(clk);
  uart_tx #(.CLKS_PER_BIT(10)) tx_dut(.clk(clk),.rst_n(vif.rst_n),.tx_start(vif.tx_start),
    .tx_data(vif.tx_data),.tx(vif.tx),.tx_busy(vif.tx_busy),.tx_done(vif.tx_done));
  uart_rx #(.CLKS_PER_BIT(10)) rx_dut(.clk(clk),.rst_n(vif.rst_n),.rx(vif.tx),
    .rx_data(vif.rx_data),.rx_valid(vif.rx_valid),.framing_error(vif.framing_error));
  uart_assertions assert_inst(.clk(clk),.rst_n(vif.rst_n),.tx(vif.tx),
    .rx_valid(vif.rx_valid),.framing_error(vif.framing_error));
  initial begin
    $dumpfile("dump.vcd"); $dumpvars(0,tb);
    vif.rst_n=0; vif.tx_start=0; vif.tx_data=0;
    uvm_config_db#(virtual uart_if)::set(null,"*","vif",vif);
    fork
      run_test("uart_test");
      begin #20 vif.rst_n=1; end
    join
  end
endmodule
