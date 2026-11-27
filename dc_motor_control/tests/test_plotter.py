"""Offline protocol and command-loss tests; never open a hardware serial port."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

PATH = Path(__file__).resolve().parents[1] / "tools" / "keyboard_plotter.py"
SPEC = importlib.util.spec_from_file_location("motor_keyboard_plotter", PATH)
plotter = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = plotter
SPEC.loader.exec_module(plotter)

LINE = b"D,50000,-12,-240.000,1,0,backward,25,0\n"


def test_serial_fragmentation_boot_noise_and_multiple_samples():
    decoder = plotter.Decoder()
    assert decoder.feed(b"ESP-ROM boot log\n" + LINE[:13]) == []
    samples = decoder.feed(LINE[13:] + LINE)
    assert len(samples) == 2
    assert samples[0].count == -12
    assert samples[0].counts_s == -240
    assert not samples[0].timed_out


def test_oversized_line_discard_and_resynchronization():
    decoder = plotter.Decoder()
    assert decoder.feed(b"x" * 10000) == []
    assert len(decoder.buffer) <= 192
    assert decoder.feed(LINE) == []  # Still inside the oversized line.
    assert len(decoder.feed(LINE)) == 1


def test_malformed_telemetry_is_not_a_sample():
    for bad in (b"D,1,0,nan,0,1,brake,0,1", b"D,1,0,0,2,0,brake,0,1",
                b"D,1,0,0,0,1,unknown,0,1", b"D,-1,0,0,0,1,brake,0,1",
                b"D,1,0,0,0,1,brake,0,2", b"\xff", b"D,1,2"):
        assert plotter.Decoder.parse(bad) is None


def test_motion_requires_telemetry_and_does_not_resume_after_loss():
    gate = plotter.CommandGate()
    gate.key("w", 0)
    assert gate.output(0) == b"b"
    gate.observe(plotter.Decoder.parse(LINE), 1)
    gate.key("w", 1)
    assert gate.output(1.1) == b"w"
    assert gate.output(1.5) == b"b"
    gate.observe(plotter.Decoder.parse(LINE), 2)
    assert gate.output(2) == b"b"
    gate.key("s", 2)
    assert gate.output(2) == b"s"
    gate.key(" ", 2)
    assert gate.output(2) == b"b"


def test_board_restart_clears_motion():
    gate = plotter.CommandGate()
    sample = plotter.Decoder.parse(LINE)
    gate.observe(sample, 1)
    gate.key("w", 1)
    gate.observe(plotter.Sample(1000, 0, 0, 0, 0, "brake", 0, True), 1.1)
    assert gate.output(1.1) == b"b"


def test_demo_renders_and_handles_keyboard_without_serial(monkeypatch, tmp_path):
    matplotlib = pytest.importorskip("matplotlib")
    matplotlib.use("Agg", force=True)
    import matplotlib.pyplot as plt
    from matplotlib.backend_bases import FigureCanvasBase, KeyEvent

    clock = [10.0]
    timers = []
    original_timer = FigureCanvasBase.new_timer

    def new_timer(canvas, *args, **kwargs):
        timer = original_timer(canvas, *args, **kwargs)
        timers.append(timer)
        return timer

    def show():
        fig = plt.gcf()
        assert not plt.rcParams["keymap.save"]  # 's' must command reverse.
        for index in range(80):
            clock[0] += 0.051  # Avoid aliasing all demo A/B samples to one phase.
            if index in (1, 30, 60):
                key = {1: "w", 30: "s", 60: " "}[index]
                fig.canvas.callbacks.process(
                    "key_press_event", KeyEvent("key_press_event", fig.canvas, key=key))
            timers[0]._on_timer()
        speeds = fig.axes[1].lines[0].get_ydata()
        assert 1000 in speeds and -1000 in speeds and speeds[-1] == 0
        assert "Applied: brake" in fig.texts[1].get_text()
        image = tmp_path / "encoder_plotter.png"
        fig.savefig(image)
        assert image.stat().st_size > 10000
        fig.canvas.callbacks.process(
            "key_press_event", KeyEvent("key_press_event", fig.canvas, key="q"))

    monkeypatch.setattr(plotter, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    monkeypatch.setattr(sys, "argv", [str(PATH), "--demo"])
    monkeypatch.setattr(FigureCanvasBase, "new_timer", new_timer)
    monkeypatch.setattr(plt, "show", show)
    try:
        plotter.main()
    finally:
        plt.close("all")
