#!/usr/bin/env python3
"""Read-only health and connection test of every Dynamixel on the follower bus.

Runs on the robot, inside the ai_worker container (needs dynamixel_sdk and the
dynamixel_hardware_interface model files). It only ever sends PING and READ
instructions -- never WRITE, never torque -- so nothing moves and nothing is
changed. The bringup must be stopped first: this script opens /dev/follower
itself and refuses to run if another process already has it open.

What it does, in order:
  1. discover  -- broadcast ping; compare the IDs that answer with the expected
                  ffw_sg2 follower set (22 devices) and report missing/extra IDs.
  2. health    -- per device: model, current error status (decoded where the
                  bit meanings are documented), Y-series Error Code History,
                  input voltage, temperature(s).
  3. link      -- per device: --rounds of ping + register read, counting OK /
                  timeout / corrupt / other. A device (or the cable into it) that
                  drops or garbles packets shows up here, and so does every
                  device downstream of a bad connector.
  4. bulk      -- --bulk group bulk-reads of all devices at once, the same kind
                  of transaction the ros2_control driver does every 10 ms.
  5. watch     -- optional (--watch SECONDS): round-robin ping+voltage read of
                  every device for that long, printing every failure the moment
                  it happens plus a once-per-second summary. Run this while
                  someone flexes cables / moves a (supported, torque-off) arm by
                  hand to find the connector that breaks the bus.

Usage (on the robot):
    docker cp dxl_bus_check.py ai_worker:/tmp/ && docker exec -it ai_worker bash -c \
      "source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && \
       python3 /tmp/dxl_bus_check.py [--rounds 300] [--bulk 500] [--watch 120]"
"""
import argparse
import os
import sys
import time
from collections import Counter, defaultdict

from dynamixel_sdk import (COMM_RX_CORRUPT, COMM_RX_TIMEOUT, COMM_SUCCESS,
                           GroupBulkRead, PacketHandler, PortHandler)

PORT = "/dev/follower"
BAUD = 4000000
# ffw_sg2 follower bus (ffw_sg2_follower.ros2_control.xacro): right arm 1-7 + gripper 8,
# left arm 31-37 + gripper 38, lift 81, head 61/62, wheel steering 101/103/105.
EXPECTED = {1: "arm_r_joint1", 2: "arm_r_joint2", 3: "arm_r_joint3", 4: "arm_r_joint4",
            5: "arm_r_joint5", 6: "arm_r_joint6", 7: "arm_r_joint7", 8: "gripper_r",
            31: "arm_l_joint1", 32: "arm_l_joint2", 33: "arm_l_joint3", 34: "arm_l_joint4",
            35: "arm_l_joint5", 36: "arm_l_joint6", 37: "arm_l_joint7", 38: "gripper_l",
            81: "lift", 61: "head_joint1", 62: "head_joint2",
            101: "left_wheel_steer", 103: "right_wheel_steer", 105: "rear_wheel_steer"}
# Hardware Error Status bits (X / P / RH-P12 control tables).
HW_ERROR_BITS = {0: "input voltage", 2: "overheating", 3: "motor encoder",
                 4: "electrical shock", 5: "overload"}


def model_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("dynamixel_hardware_interface"),
                            "param", "dxl_model")
    except Exception:
        return "/opt/ros/jazzy/share/dynamixel_hardware_interface/param/dxl_model"


def load_models(mdir):
    """model number -> (file name, {register name: (addr, size)}, {name: unit multiplier})"""
    index = {}
    with open(os.path.join(mdir, "dynamixel.model")) as f:
        for line in f:
            p = line.split()
            if len(p) >= 2 and p[0].isdigit():
                index[int(p[0])] = p[1]
    out = {}
    for num, fname in index.items():
        path = os.path.join(mdir, fname)
        if not os.path.exists(path):
            continue
        regs, units, section = {}, {}, None
        for line in open(path):
            line = line.rstrip("\n")
            if line.startswith("["):
                section = line.strip()
                continue
            p = line.split("\t")
            if section == "[control table]" and len(p) >= 3 and p[0].isdigit():
                regs[p[2].strip()] = (int(p[0]), int(p[1]))
            elif section == "[unit info]" and len(p) >= 2 and p[0] != "Data Name":
                try:
                    units[p[0].strip()] = float(p[1])
                except ValueError:
                    pass
        out[num] = (fname, regs, units)
    return out


def port_in_use(dev):
    """PIDs (other than us) holding the serial device open. Scans /proc directly --
    the ai_worker container has no fuser."""
    real = os.path.realpath(dev)
    holders = []
    for pid in filter(str.isdigit, os.listdir("/proc")):
        if int(pid) == os.getpid():
            continue
        fd_dir = f"/proc/{pid}/fd"
        try:
            for fd in os.listdir(fd_dir):
                if os.path.realpath(os.path.join(fd_dir, fd)) == real:
                    holders.append(int(pid))
                    break
        except (PermissionError, FileNotFoundError, ProcessLookupError):
            continue
    return holders


def read_reg(ph, port, dxl_id, addr, size):
    if size == 1:
        v, rc, err = ph.read1ByteTxRx(port, dxl_id, addr)
    elif size == 2:
        v, rc, err = ph.read2ByteTxRx(port, dxl_id, addr)
    else:
        v, rc, err = ph.read4ByteTxRx(port, dxl_id, addr)
    return v, rc, err


def classify(rc):
    if rc == COMM_SUCCESS:
        return "ok"
    if rc == COMM_RX_TIMEOUT:
        return "timeout"
    if rc == COMM_RX_CORRUPT:
        return "corrupt"
    return f"rc{rc}"


def diag_regs(regs):
    """Pick the diagnostic registers this model has."""
    err = regs.get("Hardware Error Status") or regs.get("Error Code")
    err_name = "Hardware Error Status" if "Hardware Error Status" in regs else "Error Code"
    volt = regs.get("Present Input Voltage")
    temps = [(n, regs[n]) for n in ("Present Temperature", "Present Motor Temperature",
                                    "Present Inverter Temperature") if n in regs]
    hist = [(n, regs[n]) for n in sorted(regs) if n.startswith("Error Code History")]
    hist.sort(key=lambda x: int(x[0].split()[-1]))
    return err_name, err, volt, temps, hist


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=PORT)
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--rounds", type=int, default=300, help="ping+read rounds per device (link test)")
    ap.add_argument("--bulk", type=int, default=500, help="bus-wide group bulk reads")
    ap.add_argument("--watch", type=float, default=0.0, help="seconds of live round-robin monitoring")
    args = ap.parse_args()

    holders = port_in_use(args.port)
    if holders:
        sys.exit(f"{args.port} is open by PID(s) {holders} (bringup still running?). Stop it first.")
    models = load_models(model_dir())
    port, ph = PortHandler(args.port), PacketHandler(2.0)
    if not port.openPort() or not port.setBaudRate(args.baud):
        sys.exit(f"cannot open {args.port} at {args.baud}")
    failures = 0
    try:
        # ---- 1. discover -------------------------------------------------------
        found, rc = ph.broadcastPing(port)
        found = found if rc == COMM_SUCCESS else {}
        print(f"== discover ({args.port} @ {args.baud}): {len(found)} device(s) answered broadcast ping")
        missing = [i for i in EXPECTED if i not in found]
        extra = [i for i in found if i not in EXPECTED]
        for i in missing:
            # a broadcast reply can collide; confirm with direct pings before calling it missing
            ok = any(ph.ping(port, i)[1] == COMM_SUCCESS for _ in range(5))
            print(f"   {'recovered on direct ping' if ok else 'MISSING'}: ID {i} ({EXPECTED[i]})")
            if ok:
                found[i] = [ph.ping(port, i)[0], 0]
            else:
                failures += 1
        for i in extra:
            print(f"   unexpected ID {i} (model {found[i][0]})")
        ids = [i for i in EXPECTED if i in found] + sorted(extra)

        # ---- 2. health snapshot -----------------------------------------------
        print("\n== health (current state; read-only)")
        print(f"   {'ID':>3s} {'joint':18s} {'model':24s} {'error':>6s} {'voltage':>8s}  temps / notes")
        info = {}
        for i in ids:
            mnum = found[i][0]
            fname, regs, units = models.get(mnum, (f"model {mnum}?", {}, {}))
            err_name, err, volt, temps, hist = diag_regs(regs)
            info[i] = (fname, regs, units, err, volt)
            notes = []
            ev = "-"
            if err:
                v, rc, e = read_reg(ph, port, i, *err)
                ev = f"{v:#04x}" if rc == COMM_SUCCESS else classify(rc)
                if rc == COMM_SUCCESS and v and err_name == "Hardware Error Status":
                    notes.append("HW error: " + ", ".join(n for b, n in HW_ERROR_BITS.items() if v >> b & 1))
                elif rc == COMM_SUCCESS and v:
                    notes.append(f"Error Code {v} active")
            vv = "-"
            if volt:
                v, rc, e = read_reg(ph, port, i, *volt)
                vv = f"{v * units.get('Present Input Voltage', 0.1):.1f} V" if rc == COMM_SUCCESS else classify(rc)
            for n, (a, s) in temps:
                v, rc, e = read_reg(ph, port, i, a, s)
                notes.append(f"{n.replace('Present ', '')} {v} C" if rc == COMM_SUCCESS else f"{n}: {classify(rc)}")
            codes = []
            for n, (a, s) in hist:
                v, rc, e = read_reg(ph, port, i, a, s)
                if rc == COMM_SUCCESS and v:
                    codes.append(str(v))
            if codes:
                notes.append("error history: " + ",".join(codes))
            print(f"   {i:3d} {EXPECTED.get(i, '?'):18s} {fname[:-6] if fname.endswith('.model') else fname:24s} "
                  f"{ev:>6s} {vv:>8s}  " + "; ".join(notes))

        # ---- 3. per-device link test -----------------------------------------
        print(f"\n== link test: {args.rounds} x (ping + voltage read) per device")
        print(f"   {'ID':>3s} {'joint':18s} {'ok':>6s} {'timeout':>8s} {'corrupt':>8s} {'other':>6s}  voltage min..max")
        for i in ids:
            c = Counter()
            vmin, vmax = 1e9, -1e9
            fname, regs, units, err, volt = info[i]
            for _ in range(args.rounds):
                c[classify(ph.ping(port, i)[1])] += 1
                if volt:
                    v, rc, e = read_reg(ph, port, i, *volt)
                    c[classify(rc)] += 1
                    if rc == COMM_SUCCESS:
                        vv = v * units.get("Present Input Voltage", 0.1)
                        vmin, vmax = min(vmin, vv), max(vmax, vv)
            bad = sum(n for k, n in c.items() if k != "ok")
            failures += bad
            other = sum(n for k, n in c.items() if k not in ("ok", "timeout", "corrupt"))
            vr = f"{vmin:.1f}..{vmax:.1f} V" if vmax > 0 else "-"
            flag = "   <-- FAILURES" if bad else ""
            print(f"   {i:3d} {EXPECTED.get(i, '?'):18s} {c['ok']:6d} {c['timeout']:8d} {c['corrupt']:8d} {other:6d}  {vr}{flag}")

        # ---- 4. bus-wide bulk read -------------------------------------------
        bulk_ids = [i for i in ids if info[i][4]]
        gbr = GroupBulkRead(port, ph)
        for i in bulk_ids:
            gbr.addParam(i, *info[i][4])
        c = Counter()
        t0 = time.time()
        for _ in range(args.bulk):
            c[classify(gbr.txRxPacket())] += 1
        dt = time.time() - t0
        bad = sum(n for k, n in c.items() if k != "ok")
        failures += bad
        print(f"\n== bulk read: {args.bulk} x all {len(bulk_ids)} devices in one transaction "
              f"({1000 * dt / max(args.bulk, 1):.1f} ms each): ok {c['ok']}, "
              f"timeout {c['timeout']}, corrupt {c['corrupt']}, other {bad - c['timeout'] - c['corrupt']}")

        # ---- 5. live watch ----------------------------------------------------
        if args.watch > 0:
            print(f"\n== watch: {args.watch:.0f} s round-robin over {len(ids)} devices "
                  f"(move/flex cables now; every failure is printed as it happens)")
            end = time.time() + args.watch
            sec, per_sec, total = int(time.time()), Counter(), defaultdict(Counter)
            vlow = {}
            while time.time() < end:
                for i in ids:
                    rc = ph.ping(port, i)[1]
                    k = classify(rc)
                    volt = info[i][4]
                    if k == "ok" and volt:
                        v, rc2, e = read_reg(ph, port, i, *volt)
                        k = classify(rc2)
                        if rc2 == COMM_SUCCESS:
                            vv = v * info[i][2].get("Present Input Voltage", 0.1)
                            vlow[i] = min(vlow.get(i, 1e9), vv)
                    per_sec[k] += 1
                    total[i][k] += 1
                    if k != "ok":
                        failures += 1
                        print(f"   {time.strftime('%H:%M:%S')}.{int(time.time() * 1000) % 1000:03d}  "
                              f"ID {i:3d} ({EXPECTED.get(i, '?')}): {k}", flush=True)
                now = int(time.time())
                if now != sec:
                    bad = sum(n for k, n in per_sec.items() if k != "ok")
                    print(f"   [{time.strftime('%H:%M:%S')}] {per_sec['ok']} ok, {bad} failed", flush=True)
                    per_sec.clear()
                    sec = now
            worst = sorted(((sum(n for k, n in c.items() if k != "ok"), i) for i, c in total.items()), reverse=True)
            print("   devices with failures during watch: " +
                  (", ".join(f"ID {i} ({EXPECTED.get(i, '?')}): {n}" for n, i in worst if n) or "none"))
            if vlow:
                print("   lowest voltage seen per device: " +
                      ", ".join(f"{i}:{v:.1f}" for i, v in sorted(vlow.items())))
    finally:
        port.closePort()

    print(f"\n== RESULT: {'PASS -- no communication failures' if failures == 0 else f'{failures} failure(s)'}")
    sys.exit(0 if failures == 0 else 1)


if __name__ == "__main__":
    main()
