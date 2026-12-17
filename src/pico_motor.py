#!/usr/bin/env python3
"""pico_motor.py - control the Pico/TMC2209 from a Jetson over USB.

    pip3 install pyserial

Command line (each call reuses the server already running on the Pico, so relay
and motor state carry over between calls):

    python3 pico_motor.py relay 3 on
    python3 pico_motor.py rev 1
    python3 pico_motor.py shutdown        # all off, Pico back at its REPL
    python3 pico_motor.py --help

If the server isn't running it is started through the MicroPython raw REPL, so
nothing has to auto-start on the Pico.

From Python:

    from pico_motor import PicoMotor
    with PicoMotor("/dev/ttyACM0") as m:
        m.enable()
        m.move(3200)          # one revolution at 16 microsteps; blocks until done
        m.move_revs(-0.5)
"""
import json
import queue
import sys
import threading
import time

import serial


class PicoMotorError(RuntimeError):
    pass


class PicoMotor:
    def __init__(self, port="/dev/ttyACM0", microsteps=16, full_steps_per_rev=200,
                 startup_timeout=5.0, attach=True, stop_on_close=True):
        """attach: reuse motor_server if it is already running (keeps relay/motor state).
        stop_on_close: on close(), stop the server (relays off, motor disabled, Pico back
        at its REPL). Set False to leave everything running for the next connection."""
        self.stop_on_close = stop_on_close
        self.microsteps = microsteps
        self.full_steps_per_rev = full_steps_per_rev
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self._replies = queue.Queue()
        self._events = queue.Queue()
        self._done = threading.Event()
        self._lock = threading.Lock()
        self._running = True
        if attach and self._server_running():
            self.ready_line = "ATTACHED"
        else:
            self.ready_line = self._start_server(startup_timeout)
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()
        if "NODRIVER" in self.ready_line:
            print("warning: TMC2209 did not answer over UART (VM off? wiring?). "
                  "Call init_driver() after fixing.")

    # ---------- startup / shutdown ----------
    def _read_until(self, tokens, timeout):
        buf = b""
        end = time.time() + timeout
        while time.time() < end:
            buf += self.ser.read(256)
            for t in tokens:
                if t in buf:
                    return buf, t
        raise PicoMotorError("Pico did not respond; got %r" % buf[-300:])

    def _server_running(self):
        self.ser.reset_input_buffer()
        self.ser.write(b"\nPING\n")
        try:
            self._read_until([b"OK PONG"], 0.5)
            return True
        except PicoMotorError:
            return False

    def _start_server(self, timeout):
        s = self.ser
        s.write(b"\r\x03\x03")                   # stop anything already running
        time.sleep(0.3)
        s.reset_input_buffer()
        s.write(b"\x01")                         # enter raw REPL
        self._read_until([b"raw REPL; CTRL-B to exit\r\n>"], 2)
        s.write(b"import motor_server\nmotor_server.run()\n\x04")
        self._read_until([b"OK"], 2)
        buf, tok = self._read_until([b"READY", b"Traceback"], timeout)
        if tok == b"Traceback":
            buf += self.ser.read(1000)
            raise PicoMotorError("motor_server failed to start:\n" +
                                 buf.decode(errors="replace"))
        rest = buf[buf.index(b"READY"):] + self.ser.read_until(b"\n")
        return rest.decode(errors="replace").strip()

    def close(self):
        if not self._running:
            return
        self._running = False
        if not self.stop_on_close:
            self.ser.close()                     # server keeps running on the Pico
            return
        try:
            self.ser.write(b"\x03")              # KeyboardInterrupt -> motor stopped, EN off
            time.sleep(0.3)
            self.ser.write(b"\x02")              # leave raw REPL -> normal REPL
            time.sleep(0.1)
        finally:
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ---------- I/O ----------
    def _read_loop(self):
        buf = b""
        while self._running:
            try:
                chunk = self.ser.read(256)
            except (serial.SerialException, OSError, TypeError):
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip().strip("\x04")
                if not line:
                    continue
                if line.startswith("EVT"):
                    if line.startswith("EVT DONE"):
                        self._done.set()
                    self._events.put(line)
                else:
                    self._replies.put(line)

    def command(self, cmd, timeout=2.0):
        with self._lock:
            while not self._replies.empty():
                self._replies.get_nowait()
            self.ser.write((cmd + "\n").encode())
            try:
                reply = self._replies.get(timeout=timeout)
            except queue.Empty:
                raise PicoMotorError("no reply to %r" % cmd)
        if reply.startswith("ERR"):
            raise PicoMotorError("%s -> %s" % (cmd, reply))
        if not reply.startswith("OK"):
            raise PicoMotorError("unexpected reply to %r: %r" % (cmd, reply))
        return reply[2:].strip()

    # ---------- API ----------
    def ping(self):
        return self.command("PING") == "PONG"

    def init_driver(self):
        self.command("INIT")

    def enable(self):
        self.command("ENABLE")

    def disable(self):
        self.command("DISABLE")

    def set_current(self, ma, hold_ratio=0.5):
        return tuple(int(v) for v in self.command("CURRENT %d %g" % (ma, hold_ratio)).split())

    def set_microsteps(self, n):
        self.command("MICROSTEPS %d" % n)
        self.microsteps = n

    def set_limits(self, speed, accel=None):
        """Default speed (microsteps/s) and acceleration (microsteps/s^2) for moves."""
        self.command("LIMITS %g" % speed + ("" if accel is None else " %g" % accel))

    def move(self, steps, speed=None, accel=None, wait=True, timeout=None):
        """Relative move in microsteps. Returns the final position if wait=True."""
        return self._move("MOVE", int(steps), speed, accel, wait, timeout)

    def move_to(self, position, speed=None, accel=None, wait=True, timeout=None):
        return self._move("MOVETO", int(position), speed, accel, wait, timeout)

    def move_revs(self, revs, **kw):
        return self.move(round(revs * self.full_steps_per_rev * self.microsteps), **kw)

    def move_degrees(self, deg, **kw):
        return self.move_revs(deg / 360.0, **kw)

    def _move(self, cmd, n, speed, accel, wait, timeout):
        args = [str(n)]
        if speed is not None or accel is not None:
            st = json.loads(self.command("STATUS"))
            args.append("%g" % (speed if speed is not None else st["speed"]))
            args.append("%g" % (accel if accel is not None else st["accel"]))
        self._done.clear()
        self.command(cmd + " " + " ".join(args))
        if not wait:
            return None
        if timeout is None:
            st = json.loads(self.command("STATUS"))
            dist = abs(n) if cmd == "MOVE" else abs(n - st["pos"]) + abs(n)
            timeout = 3.0 + 2.0 * dist / max(1.0, st["speed"]) + st["speed"] / max(1.0, st["accel"])
        if not self._done.wait(timeout):
            self.stop()
            raise PicoMotorError("move timed out and was stopped")
        return self.position()

    def wait_done(self, timeout=None):
        return self._done.wait(timeout)

    def speed(self, rpm):
        """Continuous rotation (ramped); speed(0) ramps to a stop."""
        self.command("SPEED %g" % rpm)

    def stop(self):
        return int(self.command("STOP"))

    def position(self):
        return int(self.command("POS"))

    def zero(self):
        self.command("ZERO")

    def status(self):
        return json.loads(self.command("STATUS"))

    # ---------- relays (channel 1-4 = module IN1-IN4) ----------
    def relay(self, channel, on):
        self.command("RELAY %d %s" % (int(channel), "ON" if on else "OFF"))

    def relay_pulse(self, channel, ms):
        """Relay on for ms milliseconds; the Pico times it, so it can't get stuck on."""
        self.command("RELAY %d PULSE %d" % (int(channel), int(ms)))

    def relays_off(self):
        self.command("RELAY ALL OFF")

    def set_relay_polarity(self, active_low=True):
        """active_low=True for the usual opto modules (IN pulled LOW = relay on)."""
        self.command("RELAYPOL " + ("LOW" if active_low else "HIGH"))


# ---------------- command line ----------------
class Commands:
    """Each do_* method is one command-line command."""

    def __init__(self, m):
        self.m = m

    @staticmethod
    def _need(a, n, usage):
        if len(a) < n:
            raise ValueError("usage: " + usage)

    # --- relays ---
    def do_relay(self, a):
        """relay <1-4> on|off|pulse <ms>  |  relay all off"""
        self._need(a, 2, "relay <1-4|all> on|off|pulse <ms>")
        ch, act = a[0].lower(), a[1].lower()
        if ch == "all":
            self.m.relays_off()
        elif act == "on":
            self.m.relay(int(ch), True)
        elif act == "off":
            self.m.relay(int(ch), False)
        elif act == "pulse":
            self._need(a, 3, "relay <1-4> pulse <ms>")
            self.m.relay_pulse(int(ch), int(a[2]))
        else:
            raise ValueError("action must be on, off or pulse")
        print("ok")

    def do_scan(self, a):
        """scan [ms] [gap_s]  pulse relays 1-4 in turn (default 500 ms, 2 s apart)"""
        ms = int(a[0]) if a else 500
        gap = float(a[1]) if len(a) > 1 else 2.0
        for ch in (1, 2, 3, 4):
            print("relay %d ..." % ch, flush=True)
            self.m.relay_pulse(ch, ms)
            time.sleep(ms / 1000.0 + gap)
        print("done")

    def do_polarity(self, a):
        """polarity low|high  low = usual module (IN pulled low = on); turns all relays off"""
        self._need(a, 1, "polarity low|high")
        self.m.set_relay_polarity(a[0].lower() == "low")
        print("ok")

    # --- motor ---
    def do_enable(self, a):
        """enable  driver outputs on"""
        self.m.enable(); print("ok")

    def do_disable(self, a):
        """disable  stop, driver outputs off (motor goes free)"""
        self.m.disable(); print("ok")

    def do_move(self, a):
        """move <usteps> [speed] [accel]  relative move (usteps/s, usteps/s^2); waits"""
        self._need(a, 1, "move <usteps> [speed] [accel]")
        sp = float(a[1]) if len(a) > 1 else None
        ac = float(a[2]) if len(a) > 2 else None
        print(self.m.move(int(a[0]), speed=sp, accel=ac))

    def do_rev(self, a):
        """rev <revs>  relative move in revolutions, e.g. rev -0.25"""
        self._need(a, 1, "rev <revs>")
        print(self.m.move_revs(float(a[0])))

    def do_deg(self, a):
        """deg <degrees>  relative move in degrees"""
        self._need(a, 1, "deg <degrees>")
        print(self.m.move_degrees(float(a[0])))

    def do_goto(self, a):
        """goto <pos>  absolute move in usteps"""
        self._need(a, 1, "goto <pos>")
        print(self.m.move_to(int(a[0])))

    def do_speed(self, a):
        """speed <rpm>  continuous rotation, keeps going after exit; speed 0 stops"""
        self._need(a, 1, "speed <rpm>")
        self.m.speed(float(a[0])); print("ok")

    def do_stop(self, a):
        """stop  hard stop, prints position"""
        print(self.m.stop())

    def do_zero(self, a):
        """zero  current position becomes 0"""
        self.m.zero(); print("ok")

    def do_pos(self, a):
        """pos  print position (usteps)"""
        print(self.m.position())

    def do_current(self, a):
        """current <mA> [hold_ratio]  motor RMS current"""
        self._need(a, 1, "current <mA> [hold_ratio]")
        print(*self.m.set_current(int(a[0]), float(a[1]) if len(a) > 1 else 0.5))

    def do_micro(self, a):
        """micro <n>  microsteps per full step (1-256)"""
        self._need(a, 1, "micro <n>")
        self.m.set_microsteps(int(a[0])); print("ok")

    def do_limits(self, a):
        """limits <speed> [accel]  default move speed (usteps/s) and accel (usteps/s^2)"""
        self._need(a, 1, "limits <speed> [accel]")
        self.m.set_limits(float(a[0]), float(a[1]) if len(a) > 1 else None); print("ok")

    def do_init(self, a):
        """init  re-send driver config (after the motor supply comes on)"""
        self.m.init_driver(); print("ok")

    def do_status(self, a):
        """status  position, driver faults, relay states (JSON)"""
        print(json.dumps(self.m.status(), indent=2))

    def do_raw(self, a):
        """raw <protocol command>  send one line straight to the Pico"""
        print(self.m.command(" ".join(a)))

    def do_shutdown(self, a):
        """shutdown  relays off, motor disabled, server stopped (Pico back at its REPL)"""
        self.m.stop_on_close = True; print("ok")


def usage():
    lines = ["usage: pico_motor.py [--port /dev/ttyACM0] <command> [args]", "", "commands:"]
    for name in sorted(n for n in dir(Commands) if n.startswith("do_")):
        lines.append("  " + getattr(Commands, name).__doc__)
    lines += ["", "State (relays, position, enable) is kept between commands until 'shutdown'."]
    return "\n".join(lines)


def main(argv):
    import os
    port = os.environ.get("PICO_PORT", "/dev/ttyACM0")
    if argv[:1] == ["--port"] and len(argv) > 1:
        port, argv = argv[1], argv[2:]
    if not argv or argv[0] in ("-h", "--help", "help"):
        print(usage())
        return 0
    fn = getattr(Commands, "do_" + argv[0].lower(), None)
    if fn is None:
        print("unknown command %r\n\n%s" % (argv[0], usage()), file=sys.stderr)
        return 2
    try:
        m = PicoMotor(port, stop_on_close=False)
    except (PicoMotorError, serial.SerialException) as e:
        print("error:", e, file=sys.stderr)
        return 1
    try:
        fn(Commands(m), argv[1:])
        return 0
    except KeyboardInterrupt:
        print("interrupted -> stopped at", m.stop(), file=sys.stderr)
        return 130
    except (PicoMotorError, ValueError, IndexError) as e:
        print("error:", e, file=sys.stderr)
        return 1
    finally:
        m.close()


if __name__ == "__main__":
    import sys
    sys.exit(main(sys.argv[1:]))
