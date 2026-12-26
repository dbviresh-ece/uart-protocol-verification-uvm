# UART Protocol Verification using SystemVerilog & UVM

UART TX/RX verification with UVM testbench.

## Features
- UART Transmitter (TX) FSM: IDLE -> START -> DATA -> STOP
- UART Receiver (RX) with 2-flop synchronizer, mid-bit sampling
- 8N1 frame: 1 start bit, 8 data bits (LSB first), 1 stop bit
- UVM environment: sequence, sequencer, driver, monitor, scoreboard, agent, env, test
- Constrained random stimulus (10 transactions)
- Functional coverage on received data ranges
- Assertions: rx_valid and framing_error not high together
- Framing error detection

## Results
- PASS=10, FAIL=0
- Functional Coverage = 100%
- UVM_ERROR = 0

## Tools
- EDA Playground, Cadence Xcelium, UVM 1.2
