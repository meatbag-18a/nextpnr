#!/usr/bin/env python3
"""Run a command that a later launch.py (gcore) may attach to even under kernel.yama.ptrace_scope=1.

  allow-ptrace.py <command> [args...]

With ptrace_scope=1 only a process's ancestors may ptrace it, so `gcore <pid>` from another shell
fails. This sets the Yama exception PR_SET_PTRACER_ANY on itself (same user only; it does not
change any system setting) and then execs the command, which keeps the exception.
Not needed when ptrace_scope is 0 or when capturing as root.
"""
import ctypes
import os
import sys

PR_SET_PTRACER = 0x59616d61
PR_SET_PTRACER_ANY = ctypes.c_ulong(-1).value
if len(sys.argv) < 2:
    sys.exit(__doc__)
libc = ctypes.CDLL(None, use_errno=True)
if libc.prctl(PR_SET_PTRACER, ctypes.c_ulong(PR_SET_PTRACER_ANY), 0, 0, 0) != 0:
    print('allow-ptrace: prctl failed (errno %d); continuing anyway' % ctypes.get_errno(), file=sys.stderr)
os.execvp(sys.argv[1], sys.argv[1:])
