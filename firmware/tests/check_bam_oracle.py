"""bam_eval (C, Q16) against the analytic BAM trajectories, at every tick.

The reference below restates the trajectory definitions of Rhoban's BAM (bam/trajectory.py, Apache-2.0; see NOTICE)."""
import ctypes, math, subprocess, tempfile
from pathlib import Path
R = Path(__file__).resolve().parent.parent
NAMES = ('sin_time_square', 'lift_and_drop', 'up_and_down', 'sin_sin')


def cubic(x):
    """Cubic interpolation 0 -> 1 with zero end speeds: value and derivative with respect to x."""
    return 3 * x * x - 2 * x ** 3, 6 * x - 6 * x * x


def reference(kind, t):
    """Position (rad) and speed (rad/s) at time t (s)."""
    half = math.pi / 2
    if kind == 0:
        return math.sin(t * t), 2 * t * math.cos(t * t)
    if kind == 1:
        h, dh = cubic(min(t / 2, 1.0))
        return -half * h, -half * dh / 2
    if kind == 2:
        h, dh = cubic(t / 3 if t < 3 else t / 3 - 1)
        return (half * h, half * dh / 3) if t < 3 else (half - 0.2 * half * h, -0.2 * half * dh / 3)
    return (half * math.sin(t) + 0.5 * math.sin(5 * t) * math.sin(2 * t),
            half * math.cos(t) + 2.5 * math.cos(5 * t) * math.sin(2 * t) + math.sin(5 * t) * math.cos(2 * t))


lib = Path(tempfile.mkdtemp()) / 'bam.so'
subprocess.check_call(['clang', '-std=c11', '-O2', '-shared', '-fPIC', '-I', str(R / 'firmware'), str(R / 'firmware/bam_native.c'), '-o', str(lib)])
L = ctypes.CDLL(str(lib))
class Out(ctypes.Structure):
    _fields_ = [('q', ctypes.c_int32), ('v', ctypes.c_int32), ('a', ctypes.c_int32), ('active', ctypes.c_uint8), ('enable', ctypes.c_uint8), ('terminal', ctypes.c_uint8), ('junction', ctypes.c_uint8)]
L.bam_eval.argtypes = [ctypes.c_uint8, ctypes.c_uint32, ctypes.c_int32, ctypes.POINTER(Out)]; L.bam_eval.restype = ctypes.c_bool
for kind, name in enumerate(NAMES):
    eq = ev = 0.0
    for tick in range(12001):
        o = Out(); assert L.bam_eval(kind, tick, 0, ctypes.byref(o))
        q, v = reference(kind, tick * 0.0005)
        eq = max(eq, abs(o.q / 65536 - q)); ev = max(ev, abs(o.v / 65536 - v))
    print(f'{name:16s} max|q err| {math.degrees(eq):.4f} deg  max|v err| {ev:.4f} rad/s')
    assert eq < math.radians(0.05) and ev < 0.05, name
print('BAM trajectories vs the analytic reference PASS')
