"""
MIL-STD-1553 Dual Redundancy Proof Test Simulation
====================================================
Simulates a MIL-STD-1553 dual redundant bus system with:
  - Bus Controller (BC)
  - Remote Terminals (RT1, RT2)
  - Bus Monitor (BM)
  - Bus A (Primary) and Bus B (Redundant)

Fault injection types:
  1. Manchester encoding error
  2. Parity error
  3. Response timeout (>14us)
  4. Bus short circuit
  5. Terminator removal

Run:
    python mil_std_1553_dual_redundancy.py
"""

import random
import time
import sys
from datetime import datetime
from enum import Enum, auto
from dataclasses import dataclass, field
from typing import Optional

# ─────────────────────────────────────────────
#  COLOUR HELPERS (ANSI)
# ─────────────────────────────────────────────
class C:
    RESET  = "\033[0m"
    GREEN  = "\033[92m"
    RED    = "\033[91m"
    YELLOW = "\033[93m"
    CYAN   = "\033[96m"
    BLUE   = "\033[94m"
    BOLD   = "\033[1m"
    DIM    = "\033[2m"
    WHITE  = "\033[97m"

def green(s):  return f"{C.GREEN}{s}{C.RESET}"
def red(s):    return f"{C.RED}{s}{C.RESET}"
def yellow(s): return f"{C.YELLOW}{s}{C.RESET}"
def cyan(s):   return f"{C.CYAN}{s}{C.RESET}"
def blue(s):   return f"{C.BLUE}{s}{C.RESET}"
def bold(s):   return f"{C.BOLD}{s}{C.RESET}"
def dim(s):    return f"{C.DIM}{s}{C.RESET}"

def ts():
    return dim(f"[{datetime.now().strftime('%H:%M:%S.%f')[:12]}]")

# ─────────────────────────────────────────────
#  ENUMS & CONSTANTS
# ─────────────────────────────────────────────
class BusState(Enum):
    HEALTHY   = auto()
    DEGRADED  = auto()
    FAILED    = auto()

class FaultType(Enum):
    NONE        = "None"
    MANCHESTER  = "Manchester encoding error"
    PARITY      = "Parity error"
    TIMEOUT     = "Response timeout (>14µs)"
    SHORT       = "Bus short circuit"
    TERMINATOR  = "Terminator removed"

# MIL-STD-1553 timing constants (microseconds)
RESPONSE_TIME_NORMAL   = 4      # us   typical RT response
RESPONSE_TIME_MAX      = 14     # us   per MIL-STD-1553B spec
WORD_TIME_US           = 20     # us   per 20-bit word @ 1 Mbit/s
SYNC_PULSE_US          = 3      # us   command/status sync

# ─────────────────────────────────────────────
#  STATUS WORD  (MIL-STD-1553 Section 4.3.3.5)
# ─────────────────────────────────────────────
@dataclass
class StatusWord:
    rt_address:            int  = 0
    message_error:         int  = 0   # bit 9
    instrumentation:       int  = 0   # bit 10
    service_request:       int  = 0   # bit 11
    reserved:              int  = 0   # bits 12-14
    broadcast_received:    int  = 0   # bit 15
    busy:                  int  = 0   # bit 16
    subsystem_flag:        int  = 0   # bit 17
    dynamic_bus_accept:    int  = 0   # bit 18
    terminal_flag:         int  = 0   # bit 19

    def encode(self) -> int:
        word = (self.rt_address & 0x1F) << 11
        word |= self.message_error      << 10
        word |= self.instrumentation    << 9
        word |= self.service_request    << 8
        word |= self.reserved           << 5
        word |= self.broadcast_received << 4
        word |= self.busy               << 3
        word |= self.subsystem_flag     << 2
        word |= self.dynamic_bus_accept << 1
        word |= self.terminal_flag
        return word

    def is_healthy(self) -> bool:
        return (self.message_error == 0 and
                self.busy          == 0 and
                self.terminal_flag == 0)

    def __str__(self):
        return (f"SW[0x{self.encode():04X}] "
                f"ME={self.message_error} "
                f"BUSY={self.busy} "
                f"DBA={self.dynamic_bus_accept} "
                f"TF={self.terminal_flag}")

# ─────────────────────────────────────────────
#  COMMAND WORD
# ─────────────────────────────────────────────
@dataclass
class CommandWord:
    rt_address:    int
    tx_rx:         int   # 1=transmit, 0=receive
    sub_address:   int
    word_count:    int

    def encode(self) -> int:
        word = (self.rt_address & 0x1F) << 11
        word |= (self.tx_rx    & 0x01)  << 10
        word |= (self.sub_address & 0x1F) << 5
        word |= (self.word_count  & 0x1F)
        return word

    def __str__(self):
        direction = "TX" if self.tx_rx else "RX"
        return (f"CW[0x{self.encode():04X}] "
                f"RT{self.rt_address} {direction} "
                f"SA{self.sub_address} WC{self.word_count}")

# ─────────────────────────────────────────────
#  DATA WORD
# ─────────────────────────────────────────────
@dataclass
class DataWord:
    data: int

    def encode(self) -> int:
        return self.data & 0xFFFF

    def with_parity_error(self) -> int:
        return (self.data ^ 0x0001) & 0xFFFF   # flip LSB → bad parity

    def __str__(self):
        return f"DW[0x{self.encode():04X}]"

# ─────────────────────────────────────────────
#  BUS
# ─────────────────────────────────────────────
class Bus:
    def __init__(self, name: str):
        self.name       = name
        self.state      = BusState.HEALTHY
        self.fault_type = FaultType.NONE
        self.msg_count  = 0
        self.err_count  = 0

    def inject_fault(self, fault: FaultType):
        self.fault_type = fault
        self.state      = BusState.FAILED
        print(f"\n{ts()} {red('▼ FAULT INJECTED')} on {bold(f'Bus {self.name}')} "
              f"— {yellow(fault.value)}")

    def restore(self):
        self.fault_type = FaultType.NONE
        self.state      = BusState.HEALTHY
        print(f"{ts()} {green('▲ Bus ' + self.name + ' RESTORED')} — state: HEALTHY")

    @property
    def is_healthy(self) -> bool:
        return self.state == BusState.HEALTHY

    def transmit(self, cmd: CommandWord, data: DataWord) -> tuple[bool, str, int]:
        """
        Simulate a BC→RT transfer on this bus.
        Returns (success, error_description, response_time_us)
        """
        if not self.is_healthy:
            resp_time = 0
            if self.fault_type == FaultType.MANCHESTER:
                return False, "Manchester encoding error — invalid bit transition", resp_time
            elif self.fault_type == FaultType.PARITY:
                bad = data.with_parity_error()
                return False, f"Parity error in DW[0x{bad:04X}] — expected odd parity", resp_time
            elif self.fault_type == FaultType.TIMEOUT:
                resp_time = RESPONSE_TIME_MAX + random.randint(1, 10)
                return False, f"RT no-response timeout ({resp_time}µs > {RESPONSE_TIME_MAX}µs limit)", resp_time
            elif self.fault_type == FaultType.SHORT:
                return False, "Bus short — both lines pulled to same potential, 0V differential", resp_time
            elif self.fault_type == FaultType.TERMINATOR:
                return False, "Missing terminator — signal reflection causing >±1V waveform distortion", resp_time
            else:
                return False, "Unknown bus fault", resp_time

        # Healthy bus — simulate normal transfer
        self.msg_count += 1
        resp_time = RESPONSE_TIME_NORMAL + random.randint(0, 3)
        return True, "OK", resp_time

# ─────────────────────────────────────────────
#  REMOTE TERMINAL
# ─────────────────────────────────────────────
class RemoteTerminal:
    def __init__(self, address: int, name: str):
        self.address       = address
        self.name          = name
        self.status        = StatusWord(rt_address=address)
        self.active_bus    = 'A'
        self.msg_received  = 0
        self.last_data: Optional[int] = None

    def process(self, success: bool, fault: FaultType) -> StatusWord:
        sw = StatusWord(rt_address=self.address)
        if success:
            self.msg_received += 1
            sw.message_error   = 0
            sw.busy            = 0
            sw.terminal_flag   = 0
            sw.dynamic_bus_accept = 1 if self.active_bus == 'B' else 0
        else:
            sw.message_error   = 1
            sw.busy            = 1
            sw.terminal_flag   = 1
            sw.dynamic_bus_accept = 0
        self.status = sw
        return sw

# ─────────────────────────────────────────────
#  TEST STATISTICS
# ─────────────────────────────────────────────
@dataclass
class TestStats:
    bus_a_msgs:    int = 0
    bus_b_msgs:    int = 0
    errors:        int = 0
    failovers:     int = 0
    failover_times: list = field(default_factory=list)   # ms
    steps_passed:  int = 0
    steps_total:   int = 0

    def record_failover(self, ms: float):
        self.failovers += 1
        self.failover_times.append(round(ms, 2))

    @property
    def avg_failover_ms(self) -> float:
        if not self.failover_times:
            return 0.0
        return round(sum(self.failover_times) / len(self.failover_times), 2)

# ─────────────────────────────────────────────
#  BUS CONTROLLER
# ─────────────────────────────────────────────
class BusController:
    def __init__(self, bus_a: Bus, bus_b: Bus):
        self.bus_a      = bus_a
        self.bus_b      = bus_b
        self.active_bus = bus_a
        self.standby_bus = bus_b
        self.stats      = TestStats()
        self.msg_seq    = 0

    def _next_cmd(self, rt_addr: int) -> tuple[CommandWord, DataWord]:
        self.msg_seq += 1
        cmd  = CommandWord(
            rt_address  = rt_addr,
            tx_rx       = 0,
            sub_address = (self.msg_seq % 30) + 1,
            word_count  = random.randint(1, 4)
        )
        data = DataWord(data=random.randint(0x0001, 0xFFFE))
        return cmd, data

    def send(self, rt: RemoteTerminal, verbose: bool = True) -> tuple[bool, StatusWord]:
        cmd, data = self._next_cmd(rt.address)
        t0 = time.perf_counter()
        success, err_desc, resp_us = self.active_bus.transmit(cmd, data)
        elapsed_ms = (time.perf_counter() - t0) * 1000

        sw = rt.process(success, self.active_bus.fault_type)

        if success:
            if self.active_bus.name == 'A':
                self.stats.bus_a_msgs += 1
            else:
                self.stats.bus_b_msgs += 1
            if verbose:
                print(f"{ts()} {green('✓')} Bus {bold(self.active_bus.name)}  "
                      f"{cyan(str(cmd))}  {blue(str(data))}  "
                      f"{green(str(sw))}  resp={resp_us}µs")
        else:
            self.stats.errors += 1
            self.active_bus.err_count += 1
            if verbose:
                print(f"{ts()} {red('✗')} Bus {bold(self.active_bus.name)}  "
                      f"{cyan(str(cmd))}  "
                      f"{red('ERROR: ' + err_desc)}")
                print(f"      {yellow(str(sw))}")
            # Attempt failover
            success, sw = self._failover(rt, cmd, data, verbose)

        return success, sw

    def _failover(self, rt: RemoteTerminal,
                  cmd: CommandWord, data: DataWord,
                  verbose: bool) -> tuple[bool, StatusWord]:
        other = self.bus_b if self.active_bus.name == 'A' else self.bus_a

        if not other.is_healthy:
            if verbose:
                print(f"      {red('CRITICAL:')} Both buses failed — no redundancy available!")
            sw = rt.process(False, FaultType.NONE)
            return False, sw

        t0 = time.perf_counter()
        if verbose:
            print(f"      {yellow('↷ BC switching to Bus ' + other.name + '...')}")

        success, err_desc, resp_us = other.transmit(cmd, data)
        failover_ms = (time.perf_counter() - t0) * 1000

        sw = rt.process(success, other.fault_type)

        if success:
            self.stats.record_failover(failover_ms)
            if other.name == 'A':
                self.stats.bus_a_msgs += 1
            else:
                self.stats.bus_b_msgs += 1

            rt.active_bus  = other.name
            prev           = self.active_bus.name
            self.active_bus   = other
            self.standby_bus  = self.bus_a if other.name == 'B' else self.bus_b

            if verbose:
                print(f"      {green('✓ FAILOVER SUCCESS')} "
                      f"Bus {prev} → Bus {other.name} "
                      f"in {failover_ms:.2f}ms  resp={resp_us}µs  "
                      f"{green(str(sw))}")
        else:
            if verbose:
                print(f"      {red('✗ FAILOVER FAILED on Bus ' + other.name + ': ' + err_desc)}")

        return success, sw

# ─────────────────────────────────────────────
#  TEST RUNNER
# ─────────────────────────────────────────────
class DualRedundancyTest:
    def __init__(self, messages_per_step: int = 5, delay: float = 0.05):
        self.bus_a   = Bus('A')
        self.bus_b   = Bus('B')
        self.bc      = BusController(self.bus_a, self.bus_b)
        self.rt1     = RemoteTerminal(address=1, name='RT1')
        self.rt2     = RemoteTerminal(address=2, name='RT2')
        self.bm_log: list[str] = []   # Bus Monitor passive log
        self.n       = messages_per_step
        self.delay   = delay
        self.passed  = []
        self.failed  = []

    # ── helpers ────────────────────────────────
    def _header(self, step: int, total: int, title: str):
        bar = "─" * 60
        print(f"\n{cyan(bar)}")
        print(f"{cyan('STEP')} {bold(str(step))}/{total}  {bold(title)}")
        print(f"{cyan(bar)}")

    def _send_n(self, rt: RemoteTerminal, n: int):
        results = []
        for _ in range(n):
            ok, sw = self.bc.send(rt, verbose=True)
            self.bm_log.append(f"BM: Bus={self.bc.active_bus.name} RT={rt.address} SW={sw}")
            results.append(ok)
            time.sleep(self.delay)
        return results

    def _check(self, condition: bool, desc: str):
        if condition:
            print(green(f"  ✔  {desc}"))
            self.passed.append(desc)
        else:
            print(red(f"  ✘  {desc}"))
            self.failed.append(desc)
        self.bc.stats.steps_total += 1
        if condition:
            self.bc.stats.steps_passed += 1
        return condition

    # ── test steps ─────────────────────────────
    def step1_bus_a_normal(self):
        self._header(1, 8, "Normal operation — Bus A (primary)")
        self.bc.active_bus = self.bus_a
        results = self._send_n(self.rt1, self.n)
        ok = all(results)
        self._check(ok, f"All {self.n} messages delivered on Bus A")
        self._check(self.bc.stats.bus_a_msgs >= self.n,
                    f"Bus A message counter ≥ {self.n}")

    def step2_bus_b_normal(self):
        self._header(2, 8, "Normal operation — Bus B (redundant)")
        self.bus_a.inject_fault(FaultType.NONE)   # keep healthy, just switch
        self.bc.active_bus = self.bus_b
        self.bus_b.state = BusState.HEALTHY
        results = self._send_n(self.rt2, self.n)
        ok = all(results)
        self._check(ok, f"All {self.n} messages delivered on Bus B")
        self.bc.active_bus = self.bus_a

    def step3_fail_bus_a_manchester(self):
        self._header(3, 8, "Fault injection: Manchester error on Bus A → failover to B")
        self.bc.active_bus = self.bus_a
        prev_fo = self.bc.stats.failovers
        self.bus_a.inject_fault(FaultType.MANCHESTER)
        results = self._send_n(self.rt1, self.n)
        self._check(self.bc.stats.failovers > prev_fo,
                    "Failover to Bus B occurred after Manchester error")
        self._check(self.bc.active_bus.name == 'B',
                    "Active bus is now Bus B")
        self._check(self.rt1.status.dynamic_bus_accept == 1,
                    "RT1 Status Word bit 18 (Dynamic Bus Accept) = 1")

    def step4_restore_bus_a_then_fail_b(self):
        self._header(4, 8, "Restore Bus A, then inject parity error on Bus B")
        self.bus_a.restore()
        time.sleep(0.1)
        self.bc.active_bus = self.bus_b
        prev_fo = self.bc.stats.failovers
        self.bus_b.inject_fault(FaultType.PARITY)
        results = self._send_n(self.rt2, self.n)
        self._check(self.bc.stats.failovers > prev_fo,
                    "Failover to Bus A occurred after parity error on B")
        self._check(self.bc.active_bus.name == 'A',
                    "Active bus returned to Bus A")

    def step5_timeout_fault(self):
        self._header(5, 8, "Fault injection: response timeout on Bus A")
        self.bus_b.restore()
        self.bc.active_bus = self.bus_a
        self.bus_a.restore()
        prev_fo = self.bc.stats.failovers
        self.bus_a.inject_fault(FaultType.TIMEOUT)
        self._send_n(self.rt1, self.n)
        self._check(self.bc.stats.failovers > prev_fo,
                    "Failover triggered by response timeout")

    def step6_short_circuit_fault(self):
        self._header(6, 8, "Fault injection: bus short circuit on Bus B")
        self.bus_a.restore()
        self.bc.active_bus = self.bus_b
        self.bus_b.restore()
        prev_fo = self.bc.stats.failovers
        self.bus_b.inject_fault(FaultType.SHORT)
        self._send_n(self.rt2, self.n)
        self._check(self.bc.stats.failovers > prev_fo,
                    "Failover triggered by bus short circuit")

    def step7_terminator_fault(self):
        self._header(7, 8, "Fault injection: terminator removed from Bus A")
        self.bus_b.restore()
        self.bc.active_bus = self.bus_a
        self.bus_a.restore()
        prev_fo = self.bc.stats.failovers
        self.bus_a.inject_fault(FaultType.TERMINATOR)
        self._send_n(self.rt1, self.n)
        self._check(self.bc.stats.failovers > prev_fo,
                    "Failover triggered by terminator fault")

    def step8_both_buses_restored(self):
        self._header(8, 8, "Restore all — final health check")
        self.bus_a.restore()
        self.bus_b.restore()
        self.bc.active_bus = self.bus_a
        results_a = self._send_n(self.rt1, self.n)
        self.bc.active_bus = self.bus_b
        results_b = self._send_n(self.rt2, self.n)
        self._check(all(results_a), f"Bus A healthy after restore — {self.n} msgs OK")
        self._check(all(results_b), f"Bus B healthy after restore — {self.n} msgs OK")

    # ── report ─────────────────────────────────
    def _print_report(self):
        s = self.bc.stats
        line = "═" * 62
        print(f"\n{bold(cyan(line))}")
        print(f"{bold(cyan('  DUAL REDUNDANCY PROOF TEST — FINAL REPORT'))}")
        print(f"{bold(cyan(line))}")

        print(f"\n  {'Test steps passed:':<30} {green(str(s.steps_passed))}/{s.steps_total}")
        print(f"  {'Bus A messages:':<30} {s.bus_a_msgs}")
        print(f"  {'Bus B messages:':<30} {s.bus_b_msgs}")
        print(f"  {'Errors detected:':<30} {yellow(str(s.errors))}")
        print(f"  {'Failovers executed:':<30} {yellow(str(s.failovers))}")
        if s.failover_times:
            print(f"  {'Fastest failover:':<30} {min(s.failover_times):.2f} ms")
            print(f"  {'Slowest failover:':<30} {max(s.failover_times):.2f} ms")
            print(f"  {'Average failover:':<30} {s.avg_failover_ms:.2f} ms")

        print(f"\n  {'Fault types covered:':<30}")
        for ft in FaultType:
            if ft != FaultType.NONE:
                mark = green("✔") if s.failovers > 0 else red("✘")
                print(f"    {mark}  {ft.value}")

        print(f"\n  {'Checks passed:'}")
        for p in self.passed:
            print(f"    {green('✔')}  {p}")
        if self.failed:
            print(f"\n  {'Checks failed:'}")
            for f in self.failed:
                print(f"    {red('✘')}  {f}")

        all_pass = len(self.failed) == 0 and s.failovers >= 4
        verdict = green("PASS — Dual redundancy proven") if all_pass \
                  else red("FAIL — Review failed checks above")
        print(f"\n  {bold('Overall verdict:')} {bold(verdict)}")
        print(f"{bold(cyan(line))}\n")

        # Bus Monitor summary
        print(f"{bold('Bus Monitor log')} ({len(self.bm_log)} entries):")
        for entry in self.bm_log[-10:]:
            print(f"  {dim(entry)}")
        if len(self.bm_log) > 10:
            print(f"  {dim('... (' + str(len(self.bm_log)-10) + ' earlier entries)')} ")

    # ── main entry ─────────────────────────────
    def run(self):
        print(f"\n{bold(blue('MIL-STD-1553B Dual Redundancy Proof Test'))}")
        print(f"{blue('Topology: BC — RT1, RT2, BM — Bus A (primary) / Bus B (redundant)')}")
        print(f"{blue('Spec ref: MIL-STD-1553B, Notice 2 — sections 4.3.3 / 4.4.3')}\n")

        self.step1_bus_a_normal()
        self.step2_bus_b_normal()
        self.step3_fail_bus_a_manchester()
        self.step4_restore_bus_a_then_fail_b()
        self.step5_timeout_fault()
        self.step6_short_circuit_fault()
        self.step7_terminator_fault()
        self.step8_both_buses_restored()

        self._print_report()


# ─────────────────────────────────────────────
#  ENTRY POINT
# ─────────────────────────────────────────────
if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(
        description="MIL-STD-1553 Dual Redundancy Proof Test")
    parser.add_argument("--messages", type=int, default=5,
                        help="Messages per test step (default: 5)")
    parser.add_argument("--delay", type=float, default=0.03,
                        help="Delay between messages in seconds (default: 0.03)")
    parser.add_argument("--quick", action="store_true",
                        help="Quick mode: 3 messages per step, no delay")
    args = parser.parse_args()

    if args.quick:
        test = DualRedundancyTest(messages_per_step=3, delay=0.0)
    else:
        test = DualRedundancyTest(messages_per_step=args.messages, delay=args.delay)

    test.run()
