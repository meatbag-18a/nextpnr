# router2 checkpoint: continue a running (or crashed) router2 job with another binary

Large designs can spend hours in router2's negotiation loop.  These tools capture the router's
state from a running nextpnr-himbaechel process (or from a core file saved earlier) and continue
the job in another, typically newer or differently configured, nextpnr binary, without placing and
routing from scratch.

    tools/router2-checkpoint/launch.py <old-PID> <new-binary> [--kill-old | --kill-old-early] [-- extra args]
    tools/router2-checkpoint/launch.py --core CORE --old-binary BIN [--new-binary NEW] [-- extra args]

How it works:

1. `gcore` writes a core of the old process (it is paused only while its memory is written, a few
   seconds for a few GB, then keeps running).
2. `gdb_layout.py` (run inside gdb on the old binary and the core) finds router2's state and the
   struct layouts from the old binary's debug info, and where the process was (see "modes").
3. `dump.py` reads the core directly (`corefile.py`; numpy is used if available) and writes a binary-independent
   checkpoint: wires and pips by (tile, index), nets and timing ports by name.
4. The new binary is started with the original command line (merged with `-- extra args`) and
   `NEXTPNR_ROUTER2_LOAD_CHECKPOINT=<file>`.  After its normal setup, router2
   (`common/route/router2_checkpoint.inc`) restores the state, checks it, and carries on.  Without the
   variable nothing changes.

Requirements: gdb (with Python), the exact old binary with debug info (nextpnr builds with
`-g` by default), the same chipdb in both runs (the wire set is hashed and a mismatch is refused),
and permission to ptrace the old process (with `kernel.yama.ptrace_scope=1` run `launch.py` as root,
or start nextpnr through `allow-ptrace.py`).  The loader is only built for himbaechel.

## What is restored and checked

| state | how |
|---|---|
| iteration, congestion weights, context RNG, serial-bin RNG | from the core |
| route queue, serial-bin list and the interrupted net, MT-bin failures awaiting their retry | from the core |
| per net: routed tree, arcs' routed/pre-routed flags and boxes, net boxes, criticality, slack, fail count | from the core |
| per wire: history cost | from the core |
| per wire: present congestion | rebuilt from the restored trees and checked against the core's counters |
| reserved wires | recomputed by setup, checked against the core |
| timing | route delays from the restored trees, analysis re-run, then the old process's per-port criticality and slack |

At load every routed arc is walked sink to source (the first broken net is named), and a state
digest (wire use, overuse, hash of every routed tree) is logged, so two binaries can be compared on
the same checkpoint.

## Modes

* **serial**: the old process was in the single-threaded part of `do_route`; the new one resumes
  exactly at the interrupted net, then the MT-failure retries, then the iteration's end.
* **redo**: inside `do_route` at an unknown position (threaded phase, or locals optimized out); the
  iteration's queue is routed again from the restored routes.
* **boundary**: router2 was running but not inside `do_route`; the next iteration starts with every
  net on an overused wire.

A core taken outside router2 (packing, placing, writing output) holds no router state;
`launch.py` reports where the process was and exits with code 2.

## Options

* Arguments after `--` override the recovered ones: an option given there replaces the same option
  and its value, `-o key=value` replaces the same key, anything else is appended; `--replace-args`
  uses only the given arguments.  Router options (e.g. `--router2-*`, `--threads`) may differ from the
  old run; the state still loads, and the continuation follows the new options.
* While a live old process stays alive, the new process's output files get a `-resumed` suffix;
  `--kill-old` stops the old process once the new one has loaded, `--kill-old-early` as soon as the
  checkpoint is written (when memory cannot hold both).
* Nets whose name and pins match keep their routes; others are routed from scratch.  If more than 1%
  of nets cannot be restored the load is refused (not the same design or placement);
  `--force-partial` (`NEXTPNR_ROUTER2_CHECKPOINT_PARTIAL=1`) keeps the matching nets anyway, a warm
  start rather than a resume.
* `--core` without `--new-binary`, or `--no-launch`: only check the core and write the checkpoint.

The continuation is deterministic for a given new binary, but not bit-identical to what the old
process would have done unless both binaries route identically.
