#!/usr/bin/env python3
"""Continue a nextpnr router2 run with another (newer) binary, from a live process or a saved core.

  launch.py <old-PID> <new-binary> [--kill-old | --kill-old-early] [options] [-- extra args]
  launch.py --core CORE --old-binary BIN [--new-binary NEW] [options] [-- extra args]

From a live process:
 1. reads its command line, working directory and executable from /proc/<pid>;
 2. `gcore` writes a core (the process is paused only while its memory is written, seconds for a
    few GB) and keeps running;
 3. continues as below; the core is deleted afterwards unless --keep-core.

From a core (saved earlier, e.g. with `gcore <pid>` or by a crash):
 * --old-binary must be the binary that produced the core, with debug info.
 * The original command line and environment are recovered from the core itself; the working
   directory is taken from the core's $PWD unless --old-cwd is given.
 * Without --new-binary it only checks the core and writes the checkpoint.

Then, in both cases:
 * gdb on the old binary + core finds router2's state (gdb_layout.py). If the process was not in
   router2 (packing, placing, timing, writing output), there is nothing to resume and it stops
   with exit code 2;
 * dump.py writes the checkpoint;
 * the new binary is started in the original working directory with the original arguments
   (merged with any `-- extra args`, see below) and NEXTPNR_ROUTER2_LOAD_CHECKPOINT, detached,
   logging to <workdir>/nextpnr.log;
 * it waits for the new process's verdict and prints its compatibility summary.

Extra arguments after `--` override the recovered ones: an option given there replaces the same
option (and its value) in the original command line, `-o key=value` replaces the same `-o key=`;
anything else is appended. --replace-args uses only the extra arguments.

Same design, different design: the checkpoint is keyed by names and wire ids. Nets whose name and
pins match keep their routes and the history costs carry over; nets with different pins (changed
netlist or placement) are routed from scratch. If more than 1% of nets cannot be restored the new
process refuses to load (it is not the same design or placement); --force-partial makes it keep the
matching nets anyway, a warm start rather than a resume. The routing graph (chipdb) must be the
same in all cases.

While a live old process stays alive, the new one's output files (--write, fasm, --sdf, --report,
--log, heatmaps) get a "-resumed" suffix so the two don't overwrite each other.

Needs gdb (with Python); gcore for live mode; numpy is optional. Capturing a live process needs
ptrace permission: kernel.yama.ptrace_scope=0, or root, or start nextpnr via allow-ptrace.py.
"""
import argparse
import json
import os
import shlex
import shutil
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
OUTPUT_OPTS = ('--write', '--sdf', '--report', '--placed-svg', '--routed-svg', '--log', '-l', '--router2-heatmap')
MODE_TEXT = {
    'serial': 'resume exactly where it stopped (serial bin / MT-failure retry, same iteration)',
    'redo': 'resume inside the interrupted iteration: its queue is routed again from the current routes',
    'boundary': 'resume at the next iteration boundary (nets on overused wires are queued)',
}


def log(msg):
    print('[launch] %s %s' % (time.strftime('%H:%M:%S'), msg), flush=True)


def suffixed(path, suffix):
    root, ext = os.path.splitext(path)
    return root + suffix + ext


def rewrite_outputs(args, suffix):
    out, changed, i = [], [], 0
    while i < len(args):
        a = args[i]
        if a in OUTPUT_OPTS and i + 1 < len(args):
            out += [a, suffixed(args[i + 1], suffix)]
            changed.append(args[i + 1])
            i += 2
            continue
        if a.startswith(tuple(o + '=' for o in OUTPUT_OPTS if o.startswith('--'))):
            k, v = a.split('=', 1)
            out.append(k + '=' + suffixed(v, suffix))
            changed.append(v)
        elif a == '-o' and i + 1 < len(args) and args[i + 1].startswith('fasm='):
            v = args[i + 1].split('=', 1)[1]
            out += ['-o', 'fasm=' + suffixed(v, suffix)]
            changed.append(v)
            i += 2
            continue
        else:
            out.append(a)
        i += 1
    return out, changed


def split_opts(args):
    """[(option, [values])] - an option's values are the following tokens not starting with '-'."""
    res, i = [], 0
    while i < len(args):
        a = args[i]
        vals = []
        j = i + 1
        if a.startswith('-'):
            while j < len(args) and not args[j].startswith('-'):
                vals.append(args[j])
                j += 1
        res.append((a, vals))
        i = j
    return res


def merge_args(base, extra):
    """Extra options replace the same option in base; `-o key=v` replaces the same key."""
    eo = split_opts(extra)
    over_opts = {o for o, v in eo if o != '-o'}
    over_keys = {v[0].split('=', 1)[0] for o, v in eo if o == '-o' and v}
    out = []
    for o, v in split_opts(base):
        if o in over_opts:
            continue
        if o == '-o' and v and v[0].split('=', 1)[0] in over_keys:
            continue
        out += [o] + v
    for o, v in eo:
        out += [o] + v
    return out


def run(cmd, **kw):
    log('$ ' + ' '.join(shlex.quote(c) for c in cmd))
    return subprocess.run(cmd, check=True, **kw)


def main():
    argv = sys.argv[1:]
    extra = []
    if '--' in argv:
        k = argv.index('--')
        argv, extra = argv[:k], argv[k + 1:]
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('pos', nargs='*', help='live mode: <old-PID> <new-binary>')
    ap.add_argument('--core', help='resume from this saved core instead of a live process')
    ap.add_argument('--old-binary', help='with --core: the binary that produced the core (needs debug info)')
    ap.add_argument('--old-cwd', help="with --core: the original working directory (default: the core's $PWD)")
    ap.add_argument('--new-binary', help='with --core: the binary to resume with (omit to only check and dump)')
    ap.add_argument('--kill-old', action='store_true', help='stop the old process once the new one has loaded')
    ap.add_argument('--kill-old-early', action='store_true',
                    help='stop the old process as soon as the checkpoint is written, before starting the new one '
                         '(when there is not enough memory for both)')
    ap.add_argument('--workdir', help='where core/layout/checkpoint/log go')
    ap.add_argument('--keep-core', action='store_true', help='live mode: keep the core gcore wrote')
    ap.add_argument('--replace-args', action='store_true', help='use only the arguments after --')
    ap.add_argument('--force-partial', action='store_true',
                    help='load even if more than 1%% of nets do not match (different design): keep the matching '
                         'nets, route the rest from scratch')
    ap.add_argument('--no-launch', action='store_true', help='only check the core and write the checkpoint')
    a = ap.parse_args(argv)

    from corefile import Core, process_args

    pid = None
    if a.core:
        if not a.old_binary:
            ap.error('--core needs --old-binary (the binary that wrote the core, with debug info)')
        core, old_bin = os.path.abspath(a.core), os.path.abspath(a.old_binary)
        new_bin = os.path.abspath(a.new_binary) if a.new_binary else None
        old_argv, old_env, src = process_args(Core(core))
        if not old_argv:
            sys.exit('could not recover the command line from the core; give the arguments after -- with '
                     '--replace-args')
        log('core %s: command line recovered from the %s' % (core, src))
        old_args = old_argv[1:]
        old_cwd = a.old_cwd or old_env.get('PWD')
        if not old_cwd or not os.path.isdir(old_cwd):
            fallback = os.getcwd()
            log('original working directory %r not available here; using %s (give --old-cwd to change)' % (
                old_cwd, fallback))
            old_cwd = fallback
        old_cwd = os.path.abspath(old_cwd)
        workdir = os.path.abspath(a.workdir or os.path.join(os.getcwd(), 'router2-resume-core'))
    else:
        if len(a.pos) != 2 or not a.pos[0].isdigit():
            ap.error('live mode: launch.py <old-PID> <new-binary>; or use --core')
        pid, new_bin = int(a.pos[0]), os.path.abspath(a.pos[1])
        with open('/proc/%d/cmdline' % pid, 'rb') as f:
            old_argv = [x.decode() for x in f.read().split(b'\0') if x]
        old_cwd = os.readlink('/proc/%d/cwd' % pid)
        old_args = old_argv[1:]
        workdir = os.path.abspath(a.workdir or os.path.join(old_cwd, 'router2-resume-%d' % pid))
        core = None
    log('original command: %s' % ' '.join(shlex.quote(x) for x in old_argv))
    log('original working directory: %s' % old_cwd)
    os.makedirs(workdir, exist_ok=True)

    if pid is not None:
        exe_copy = os.path.join(workdir, 'old-nextpnr')  # it may be rebuilt or deleted on disk meanwhile
        shutil.copyfile('/proc/%d/exe' % pid, exe_copy)
        old_bin = exe_copy
        prefix = os.path.join(workdir, 'core')
        t0 = time.time()
        try:
            run(['gcore', '-o', prefix, str(pid)], stdout=subprocess.DEVNULL)
        except (subprocess.CalledProcessError, FileNotFoundError) as e:
            sys.exit('gcore failed (%s). Is gdb installed, and may this user ptrace the process? With '
                     'kernel.yama.ptrace_scope=1 run launch.py as root (sudo), or start nextpnr through '
                     'allow-ptrace.py next time.' % e)
        core = '%s.%d' % (prefix, pid)
        log('core written in %.0fs: %s (%.1f GB); the old process continues' % (
            time.time() - t0, core, os.path.getsize(core) / 1e9))

    # --- where was it? ---------------------------------------------------------------------------
    layout = os.path.join(workdir, 'layout.json')
    if os.path.exists(layout):
        os.unlink(layout)
    subprocess.run(['gdb', '-q', '-batch', '-nx', '-ex', 'set pagination off', '-ex', 'python out_path=%r' % layout,
                    '-x', os.path.join(HERE, 'gdb_layout.py'), old_bin, core],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if not os.path.exists(layout):
        sys.exit('gdb could not analyse the core (is %s the binary that wrote it, with debug info?)' % old_bin)
    L = json.load(open(layout))
    if not L.get('in_router2', True):
        print('\nThe core was taken while nextpnr was NOT routing, so there is no router state to resume from.')
        print('Where it was:')
        for w in L.get('where', []):
            print('   ' + w)
        print('Take the core while router2 runs (after "Running main router loop..." in the log).')
        sys.exit(2)
    print('\nCompatibility report:')
    print('  router2 iteration %s, resume mode "%s": %s' % (L['iter'], L['mode'], MODE_TEXT[L['mode']]))
    for w in L.get('warnings', []):
        print('  note: ' + w)

    ckpt = os.path.join(workdir, 'router2.r2ck')
    run([sys.executable, '-I', os.path.join(HERE, 'dump.py'), core, layout, ckpt])
    if pid is not None and not a.keep_core:
        os.unlink(core)
        log('core deleted')
    if a.no_launch or new_bin is None:
        log('checkpoint written: %s (not launching)' % ckpt)
        return

    if a.kill_old_early and pid is not None:
        os.kill(pid, signal.SIGTERM)
        log('old process %d stopped (--kill-old-early)' % pid)
    new_args = list(extra) if a.replace_args else merge_args(old_args, extra)
    if pid is not None and not (a.kill_old or a.kill_old_early):
        new_args, changed = rewrite_outputs(new_args, '-resumed')
        if changed:
            log('old process stays alive: new outputs get a -resumed suffix (%s)' % ', '.join(changed))
    env = dict(os.environ, NEXTPNR_ROUTER2_LOAD_CHECKPOINT=ckpt)
    if a.force_partial:
        env['NEXTPNR_ROUTER2_CHECKPOINT_PARTIAL'] = '1'
    log('new command: %s %s' % (new_bin, ' '.join(shlex.quote(x) for x in new_args)))
    nlog = os.path.join(workdir, 'nextpnr.log')
    with open(nlog, 'w') as lf:
        p = subprocess.Popen([new_bin] + new_args, cwd=old_cwd, env=env, stdout=lf, stderr=subprocess.STDOUT,
                             stdin=subprocess.DEVNULL, start_new_session=True)
    log('new nextpnr pid %d started in %s, log %s' % (p.pid, old_cwd, nlog))
    while True:
        time.sleep(5)
        txt = open(nlog, errors='replace').read()
        if 'checkpoint: loaded OK' in txt:
            break
        if 'ERROR:' in txt or p.poll() is not None:
            for line in txt.splitlines():
                if 'ERROR' in line or 'checkpoint' in line:
                    print('    ' + line)
            sys.exit('new process failed to load the checkpoint (exit %s)%s' % (
                p.poll(), '; the old process is untouched' if pid is not None and not a.kill_old_early else ''))
    print('\nNew process loaded the checkpoint:')
    for line in open(nlog, errors='replace'):
        if 'checkpoint:' in line or ('Warning' in line and 'checkpoint' in line):
            print('    ' + line.rstrip())
    if a.kill_old and pid is not None:
        os.kill(pid, signal.SIGTERM)
        log('old process %d stopped' % pid)
    log('done; the new process continues in the background (pid %d)' % p.pid)


if __name__ == '__main__':
    main()
