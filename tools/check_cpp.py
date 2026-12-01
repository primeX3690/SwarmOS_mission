"""
tools/check_cpp.py — do I need the C++ navigator on THIS machine, and is it ready?

The C++ navigator (cpp/nav_node) is OPTIONAL. Everything in SwarmOS (simulation, dashboard, benchmarks, PX4 bridge) runs on the Python navigator by default.
You only need the C++ build if you start the navigator with `use_cpp=True` / `CppNavProcess()` (companion computer, tighter CPU/latency budget).

    python tools/check_cpp.py
Prints: OS, compilers found, whether a binary exists AND runs on this OS, and the exact command to build it if not.
"""
import os, platform, shutil, subprocess, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CPP = os.path.join(ROOT, 'cpp')
EXT = '.exe' if os.name == 'nt' else ''


def run_node(path):
    try:
        r = subprocess.run([path, '0', '0'], input='Q\n', capture_output=True, text=True, timeout=10)
        return r.stdout.strip().split('\n')[0] if r.returncode == 0 else f"exit code {r.returncode}: {r.stderr.strip()[:120]}"
    except OSError as e:
        return f"cannot run: {e}"       # e.g. a Linux ELF copied onto Windows


def main():
    print(f"OS: {platform.system()} {platform.machine()}  |  Python {platform.python_version()}")
    gxx, clang, cl = shutil.which('g++'), shutil.which('clang++'), shutil.which('cl')
    make = shutil.which('make') or shutil.which('mingw32-make')
    print(f"compilers: g++={gxx or '-'}  clang++={clang or '-'}  cl(MSVC)={cl or '-'}  make={make or '-'}")
    ok_all = True
    for name in ('nav_node', 'nav_node_civilian', 'nav_node_defence'):
        path = os.path.join(CPP, name + EXT)
        if not os.path.exists(path):
            print(f"  {name + EXT:<28} MISSING")
            ok_all = False
            continue
        out = run_node(path)
        good = out.startswith('PROFILE')
        ok_all &= good
        print(f"  {name + EXT:<28} {'OK  -> ' + out if good else 'BROKEN -> ' + out}")
    print()
    if ok_all:
        print("READY: C++ navigator is built and runs on this OS. Use CppNavProcess() / use_cpp=True.")
        return 0
    print("C++ navigator NOT ready. You need it ONLY if you use use_cpp=True; otherwise ignore this and keep the default Python navigator.")
    if os.name == 'nt':
        print("Build on Windows (MSYS2/MinGW-w64):\n"
              "  1) install MSYS2 from https://www.msys2.org, open the 'MSYS2 UCRT64' terminal\n"
              "  2) pacman -S --needed mingw-w64-ucrt-x86_64-gcc make\n"
              f"  3) cd {CPP.replace(os.sep, '/')} && make\n"
              "  4) back in cmd/PowerShell: python tools/check_cpp.py   (should now say READY)")
    else:
        print(f"Build:  make -C {CPP}      (needs g++ and make; Ubuntu: sudo apt install g++ make)")
    if not (gxx or clang or cl):
        print("No C++ compiler found on PATH — install one first (see above).")
    return 1


if __name__ == '__main__':
    sys.exit(main())
