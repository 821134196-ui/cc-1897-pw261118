# dual_target_frontend

A synthesizable RTL block that fans a single master request stream out to two
independent targets and merges their responses back onto one master response
port.

```
                    +----------------------+
   m_req  --------->|                      |---- a_req ---->  target A
   m_rsp  <---------|  dual_target_frontend|---- b_req ---->  target B
        (tid,data,  |   (1 req/cycle,      |<--- a_rsp ---
         error,      |    <=4 outstanding   |<--- b_rsp ---
         target)     |    per target)       |
                    +----------------------+
```

## Files

| path | purpose |
|---|---|
| `rtl/dual_target_frontend.sv` | the RTL block |
| `tb/tb_dual_target_frontend.sv` | self-checking testbench (12 scenarios) |
| `scripts/sim.sh` | compile + run the testbench with Icarus Verilog |
| `scripts/lint.sh` | Yosys structural check (no latches, no problems) |

## Interface

| signal | direction | description |
|---|---|---|
| `clk`, `rst_n` | in | clock, active-low async-asserted / sync-released reset |
| `m_req_valid`, `m_req_ready`, `m_req_tid` | in / out / in | master request handshake |
| `m_rsp_valid`, `m_rsp_ready`, `m_rsp_tid`, `m_rsp_data`, `m_rsp_error`, `m_rsp_target` | out / in / out… | single merged response port (`target`=0 → A, 1 → B) |
| `a_req_*`, `a_rsp_*` | | target A request/response channel |
| `b_req_*`, `b_rsp_*` | | target B request/response channel |

Parameters: `MAX_OUTSTANDING` (per target, default 4), `TID_W` (default 5),
`DATA_W` (default 32).

## Behaviour

* **Same request to both targets.** On a master accept the same `tid` is
  presented to A and B in the same cycle. The two handshakes are tracked
  independently in a one-entry dispatch slot, so a target that is not ready
  only delays the request it has not taken; it never affects the other
  target's transaction.
* **Same tid coexists in both targets.** Because there is only one `tid`
  per master request, the identical `tid` is in flight in A and B
  simultaneously (confirmed by test T11).
* **Per-target independence.** Each target has its own outstanding counter
  (max `MAX_OUTSTANDING` = 4) and its own capture register. A late or error
  response from one target is never attributed to the other: every response
  to the master carries `m_rsp_target`, `m_rsp_tid`, `m_rsp_data` and
  `m_rsp_error` from the target that produced it.
* **Per-target ordering.** Each target's responses are returned in that
  target's request order. A target's capture register is single-slot and
  is refilled only by the next in-order response after the previous one
  has been forwarded, never by a later response overtaking it.
* **One response per cycle.** Responses from A and B are merged through a
  round-robin arbiter into one output register, so the master sees at most
  one response per cycle, every cycle, in steady state. Losing a cycle's
  arbitration delays an entry (back-pressure) but never drops or reorders
  it.
* **At most four outstanding per target.** Enforced by the per-target
  counters; a completing response freed the slot in the same cycle a
  replacement can be issued, so the limit is never exceeded while
  back-to-back requests are sustained.

## Design notes

* The request path deliberately makes `m_req_ready` a function of the
  dispatch register only. Driving a target's `req_valid` directly from
  `m_req_valid` (without the master handshake) would let a request reach a
  target twice, once before and once after the master handshake.
* The response capture ``free'' conditions depend only on register state,
  not on the targets' `rsp_valid`, so no combinational loop can be formed
  through the ready signals.
* All state is written in a single `always_ff` block with explicit reset
  values; Yosys `proc` + `check -assert` report no latches and no
  structural problems.

## Running

```bash
bash scripts/sim.sh     # iverilog + vvp, prints "TEST PASSED"
bash scripts/lint.sh    # yosys structural check
```

The testbench covers nominal traffic, asymmetric latency (A slow / B fast
and vice versa), independent error injection on either or both targets,
request-side back-pressure on either target, saturation (verifies
`max_outstanding == 4`), master response back-pressure, gapped requests, and
an explicit steady-state check that the response port is busy on every
cycle of a mid-stream window.
