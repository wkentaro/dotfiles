import os
import pty
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

HEAVY = Path(__file__).resolve().parents[1] / "local/bin/heavy"


class HeavyTest(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.home = Path(scratch.name)
        self.log = self.home / "log"
        self.gate = self.home / "gate"
        self.env = {**os.environ, "HEAVY_HOME": str(self.home), "HEAVY_SLOTS": "1"}
        self.env.pop("HEAVY_HELD", None)

    def start(self, script, **env):
        child = subprocess.Popen(
            [sys.executable, str(HEAVY), "sh", "-c", script],
            env={**self.env, "LOG": str(self.log), **env},
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        self.addCleanup(child.communicate)
        self.addCleanup(child.kill)
        self.addCleanup(self.gate.touch)
        return child

    def wait_until(self, ready):
        deadline = time.monotonic() + 15
        while not ready():
            self.assertLess(time.monotonic(), deadline, "timed out")
            time.sleep(0.02)

    def logged(self):
        return self.log.read_text().split() if self.log.exists() else []

    def tickets(self):
        return list((self.home / "tickets").glob("[0-9]*"))

    def hold(self, **env):
        child = self.start(
            f"echo held >> $LOG; until [ -e {self.gate} ]; do sleep 0.02; done", **env
        )
        self.wait_until(lambda: "held" in self.logged())
        return child

    def test_returns_the_output_and_status_of_the_command(self):
        child = self.start("echo out; exit 7")
        self.assertEqual(child.communicate(timeout=15)[0], "out\n")
        self.assertEqual(child.returncode, 7)

    def test_a_waiting_command_starts_only_when_the_slot_is_free(self):
        self.hold()
        waiter = self.start("echo next >> $LOG")
        self.wait_until(lambda: len(self.tickets()) == 1)
        time.sleep(1)
        self.assertEqual(self.logged(), ["held"])
        self.gate.touch()
        waiter.wait(timeout=15)
        self.assertEqual(self.logged(), ["held", "next"])

    def test_two_slots_run_two_commands_at_once(self):
        self.hold(HEAVY_SLOTS="2")
        second = self.start("echo second >> $LOG", HEAVY_SLOTS="2")
        self.assertEqual(second.wait(timeout=15), 0)

    def test_waiting_commands_start_in_the_order_they_came(self):
        self.hold()
        waiters = []
        for number in range(4):
            waiters.append(self.start(f"echo {number} >> $LOG"))
            self.wait_until(lambda: len(self.tickets()) == number + 1)
        self.gate.touch()
        for waiter in waiters:
            waiter.wait(timeout=15)
        self.assertEqual(self.logged(), ["held", "0", "1", "2", "3"])

    def test_a_nested_command_shares_the_slot(self):
        child = self.start(f"{sys.executable} {HEAVY} echo nested")
        self.assertEqual(child.communicate(timeout=15)[0], "nested\n")

    def test_a_killed_waiter_does_not_block_the_next(self):
        self.hold()
        killed = self.start("echo killed >> $LOG")
        self.wait_until(lambda: len(self.tickets()) == 1)
        killed.kill()
        killed.wait()
        after = self.start("echo after >> $LOG")
        self.gate.touch()
        after.wait(timeout=15)
        self.assertEqual(self.logged(), ["held", "after"])

    def test_a_command_that_outlives_heavy_keeps_the_slot(self):
        holder = self.hold()
        holder.kill()
        holder.wait()
        waiter = self.start("echo next >> $LOG")
        self.wait_until(lambda: len(self.tickets()) == 1)
        time.sleep(1)
        self.assertEqual(self.logged(), ["held"])
        self.gate.touch()
        waiter.wait(timeout=15)

    def test_sigterm_reaches_the_command(self):
        holder = self.hold()
        holder.send_signal(signal.SIGTERM)
        self.assertEqual(holder.wait(timeout=15), 143)

    def test_sigterm_reaches_what_the_command_started(self):
        nested = (
            "import subprocess; "
            "subprocess.run(['sh', '-c', 'echo $$ >> $LOG; exec sleep 60'])"
        )
        holder = self.start(f'{sys.executable} -c "{nested}"'.replace("$", "\\$"))
        self.wait_until(lambda: len(self.logged()) == 1)
        holder.send_signal(signal.SIGTERM)
        holder.wait(timeout=15)
        with self.assertRaises(ProcessLookupError):
            os.kill(int(self.logged()[0]), 0)

    def in_terminal(self, script):
        pid, terminal = pty.fork()
        if pid == 0:
            os.execve(
                sys.executable,
                [sys.executable, str(HEAVY), "sh", "-c", script],
                {**self.env, "LOG": str(self.log)},
            )
        self.addCleanup(os.close, terminal)
        return pid, terminal

    def status_in_terminal(self, pid, terminal):
        try:
            while os.read(terminal, 1024):
                pass
        except OSError:
            pass
        status = os.waitpid(pid, 0)[1]
        return os.WEXITSTATUS(status) if os.WIFEXITED(status) else status

    def test_a_command_in_a_terminal_can_prompt_on_it(self):
        pid, terminal = self.in_terminal("read answer < /dev/tty; echo $answer >> $LOG")
        os.write(terminal, b"yes\n")
        self.assertEqual(self.status_in_terminal(pid, terminal), 0)
        self.assertEqual(self.logged(), ["yes"])

    def test_ctrl_c_in_a_terminal_reaches_the_command_once(self):
        pid, terminal = self.in_terminal(
            "trap 'echo int >> $LOG' INT; echo held >> $LOG; "
            f"until [ -e {self.gate} ]; do sleep 0.02; done; exit 5"
        )
        self.addCleanup(self.gate.touch)
        self.wait_until(lambda: "held" in self.logged())
        os.write(terminal, b"\x03")
        self.wait_until(lambda: "int" in self.logged())
        time.sleep(0.5)
        self.gate.touch()
        self.assertEqual(self.status_in_terminal(pid, terminal), 5)
        self.assertEqual(self.logged(), ["held", "int"])

    def test_fewer_than_one_slot_is_refused(self):
        for slots in ("0", "-1", "two"):
            child = self.start("echo ran", HEAVY_SLOTS=slots)
            self.assertEqual(child.communicate(timeout=15)[0], "")
            self.assertEqual(child.returncode, 2)

    def test_a_missing_command_exits_127(self):
        child = subprocess.run(
            [sys.executable, str(HEAVY), "no-such-command"],
            env=self.env,
            capture_output=True,
            text=True,
        )
        self.assertEqual(child.returncode, 127)


if __name__ == "__main__":
    unittest.main()
