"""Exact integer reference phase parity; independent of ROS and control law."""
import subprocess
from pathlib import Path

from ros2_amr_nmpc_telemetry.reference_epoch import ReferenceEpoch


def test_one_shot_epoch_rejects_negative_phase_without_rebase():
    e = ReferenceEpoch()
    assert e.origin_ns is None and e.elapsed_ns(-1) is None and e.origin_ns is None
    assert e.elapsed_ns(4937_000_000) == 0
    epoch = e.origin_ns
    assert e.elapsed_ns(4937_000_000) == 0
    assert e.elapsed_ns(4977_000_000) == 40_000_000
    assert e.elapsed_ns(4900_000_000) is None
    assert e.origin_ns == epoch
    assert e.elapsed_ns(5500_000_000) == 563_000_000
    # A skipped invalid tick does not call the scheduling helper.
    assert e.elapsed_ns(6000_000_000) == 1063_000_000
    assert e.origin_ns == epoch


def test_cpp_python_exact_reference_phase_parity(tmp_path):
    root = Path(__file__).resolve().parents[1]
    src, binary = tmp_path / "phase.cpp", tmp_path / "phase"
    src.write_text(r'''
#include <iostream>
#include "ros2_amr_nmpc_telemetry/reference_epoch.hpp"
int main() {
  amr_control::ReferenceEpoch epoch;
  int valid;
  int64_t now;
  while (std::cin >> valid >> now) {
    auto elapsed = valid ? epoch.elapsed_ns(now) : std::nullopt;
    auto origin = epoch.origin_ns();
    if (elapsed) std::cout << *elapsed; else std::cout << "none";
    std::cout << ' ';
    if (origin) std::cout << *origin; else std::cout << "none";
    std::cout << '\n';
  }
}
''')
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Wpedantic",
                    "-I", str(root / "include"), str(src), "-o", str(binary)], check=True)
    # Delayed startup, invalid ticks, duplicate time, rollback, stop/recover,
    # absolute epoch near wall time and ordinary forward movement.
    base = 1_798_000_000_000_000_000
    seq = [(0, base), (0, base+100_000_000), (1, -1),
           (1, base+500_000_000), (1, base+540_000_000),
           (0, base+540_000_000), (0, base+680_000_000),
           (1, base+720_000_000), (1, base+400_000_000),
           (1, base+500_000_000), (0, base+900_000_000),
           (1, base+940_000_000)] + [(1, base+1_000_000_000+i*40_000_000) for i in range(50)]
    py = ReferenceEpoch()
    def word(x):
        return "none" if x is None else str(x)
    expected = []
    for valid, now in seq:
        elapsed = py.elapsed_ns(now) if valid else None
        expected.append(f"{word(elapsed)} {word(py.origin_ns)}")
    result = subprocess.run([str(binary)], input="".join(f"{v} {n}\n" for v,n in seq),
                            text=True, capture_output=True, check=True, timeout=5)
    assert result.stdout.splitlines() == expected


def test_observed_epoch_proof_rejects_lost_first_tick_and_rebase():
    from scripts.verify_reference_epoch_capture import verify
    first = dict(kind="reference", stamp_ns=4_937_000_000, elapsed_sec=0, x=0, y=0)
    later = dict(kind="reference", stamp_ns=5_000_000_000, elapsed_sec=0.063, x=0.1, y=0.1)
    after_stop = dict(kind="reference", stamp_ns=5_400_000_000, elapsed_sec=0.463, x=0.2, y=0.2)
    assert verify([first, later, {"kind": "stopped"}, after_stop])["passed"]
    assert not verify([later, after_stop])["passed"]
    assert not verify([first, later, {"kind": "stopped"}, dict(after_stop, elapsed_sec=0)])["passed"]
    assert not verify([first, dict(later, elapsed_sec=-1)])["passed"]
