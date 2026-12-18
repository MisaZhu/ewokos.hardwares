#!/usr/bin/env python3
"""Execute production AST without starting QEMU."""
import ast
import itertools
from pathlib import Path
import re
import unittest
from unittest.mock import Mock


PRODUCTION = Path(__file__).resolve().with_name("test_qemu_nvme.py")
TREE = ast.parse(PRODUCTION.read_text(encoding="utf-8"), filename=str(PRODUCTION))
ROOT_PROMPT = "[/dev/tty0:root]:/home/root# "
BOOT = "AIMAX_BOOT_COMPLETE_7e8ae434"
DATA = "AIMAX_NVME_DATA_7e8ae434"


def assigns(node, name):
    return isinstance(node, ast.Assign) and any(
        isinstance(target, ast.Name) and target.id == name
        for target in node.targets
    )


def execute(nodes, namespace):
    # Compile the original nodes, retaining their source locations and bodies.
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(PRODUCTION), "exec"),
         namespace)


def load_console(namespace, real_wait=False):
    names = ("prompt", "ansi", "fatal") if real_wait else ("prompt",)
    nodes = [next(node for node in TREE.body if assigns(node, name))
             for name in names]
    for name in (("wait", "run") if real_wait else ("run",)):
        matches = [node for node in ast.walk(TREE)
                   if isinstance(node, ast.FunctionDef) and node.name == name]
        if len(matches) != 1:
            raise AssertionError(f"Expected exactly one production {name} function")
        nodes.append(matches[0])
    execute(nodes, namespace)
    return namespace["run"]


def trace_nodes():
    # Execute only the real trace checks, stopping before rootfs disk extraction.
    start = next(i for i, node in enumerate(TREE.body) if assigns(node, "text"))
    end = next(i for i in range(start + 1, len(TREE.body))
               if isinstance(TREE.body[i], ast.With) and any(
                   isinstance(node, ast.Call)
                   and isinstance(node.func, ast.Attribute)
                   and node.func.attr == "open"
                   and isinstance(node.func.value, ast.Name)
                   and node.func.value.id == "disk"
                   for node in ast.walk(TREE.body[i])))
    return TREE.body[start:end]


TRACE_NODES = trace_nodes()


class ConsoleRunTests(unittest.TestCase):
    def setUp(self):
        self.reply = ROOT_PROMPT
        self.console = Mock(spec=["sendall"])
        self.wait = Mock(side_effect=self.completed_reply)
        self.namespace = {
            "re": re, "console": self.console, "wait": self.wait,
            "pending": f"{BOOT}\n{DATA}\n{ROOT_PROMPT}",
        }
        self.console.sendall.side_effect = self.check_send
        self.run = load_console(self.namespace)

    def check_send(self, data):
        self.assertEqual(self.namespace["pending"], "")

    def completed_reply(self, pattern, phase, timeout):
        self.assertEqual(self.namespace["pending"], "")
        return self.reply

    def assert_exchange(self, command):
        self.console.sendall.assert_called_once_with((command + "\r").encode())
        self.wait.assert_called_once_with(self.namespace["prompt"], command, 45)
        self.assertEqual(self.namespace["pending"], "")

    def test_echo_only_cannot_satisfy_expected(self):
        command = f"echo {BOOT}"
        self.reply = command + "\n" + ROOT_PROMPT
        with self.assertRaisesRegex(RuntimeError, "without expected output"):
            self.run(command, BOOT)
        self.assert_exchange(command)  # One prompt wait, not an expected-text retry.

    def test_real_output_without_newline_before_prompt(self):
        command = "cat /home/root/aimax-nvme.txt"
        self.reply = command + "\n" + DATA + ROOT_PROMPT
        self.assertEqual(self.run(command, DATA), DATA)
        self.assert_exchange(command)

    def test_double_command_echo_is_removed_but_output_is_kept(self):
        command = f"echo {BOOT}"
        self.reply = command + "\n  " + command + "  \n" + BOOT + ROOT_PROMPT
        self.assertEqual(self.run(command, BOOT), BOOT)
        self.assert_exchange(command)

    def test_double_echo_only_still_fails(self):
        command = f"echo {BOOT}"
        self.reply = command + "\n" + command + "\n" + ROOT_PROMPT
        with self.assertRaisesRegex(RuntimeError, "without expected output"):
            self.run(command, BOOT)
        self.assert_exchange(command)

    def test_read_without_output_ignores_stale_pending(self):
        command = "cat /home/root/aimax-nvme.txt"
        self.reply = command + "\n" + ROOT_PROMPT
        with self.assertRaisesRegex(RuntimeError, "without expected output"):
            self.run(command, DATA)
        self.assert_exchange(command)

    def test_commands_without_expected_reject_errors(self):
        command = "echo test > /home/root/aimax-nvme.txt"
        for error in ("open failed", "write failed", "not found", "inexecutable",
                      "OPEN FAILED"):
            with self.subTest(error=error):
                self.console.reset_mock()
                self.wait.reset_mock()
                self.namespace["pending"] = ROOT_PROMPT
                self.reply = command + "\n" + error + ROOT_PROMPT
                with self.assertRaisesRegex(RuntimeError, "Command failed:"):
                    self.run(command)
                self.assert_exchange(command)

    def test_expected_gpu_and_npu_absence_is_legal(self):
        fixtures = (
            ("/drivers/strix.halo/gpuinfo", "gpuinfo: GPU probe failed"),
            ("/drivers/strix.halo/npuinfo /tmp/npu-test.sbin",
             "npuinfo: NPU probe failed"),
        )
        for command, expected in fixtures:
            with self.subTest(command=command):
                self.console.reset_mock()
                self.wait.reset_mock()
                # Expected absence output may also contain a generic error phrase.
                self.reply = command + "\nnot found\n" + expected + ROOT_PROMPT
                self.assertEqual(self.run(command, expected), "not found\n" + expected)
                self.assert_exchange(command)

    def test_silent_write_is_legal_and_serial_bytes_are_exact(self):
        command = "echo 中文 > /home/root/aimax-nvme.txt"
        self.reply = command + "\n" + ROOT_PROMPT
        self.assertEqual(self.run(command), "")
        self.assert_exchange(command)


class ProductionWaitTests(unittest.TestCase):
    def make_console(self, chunks, pending=""):
        # Fake only the clock/process/socket/select; use the ORIGINAL wait and run.
        console = Mock(spec=["sendall", "recv"])
        console.recv.side_effect = chunks
        process = Mock(spec=["poll"])
        process.poll.return_value = None
        selector = Mock(spec=["select"])
        selector.select.side_effect = itertools.chain(
            (([console], [], []) for _ in chunks), itertools.repeat(([], [], [])))
        clock = Mock(spec=["monotonic"])
        clock.monotonic.side_effect = itertools.count(0, 1)
        namespace = {
            "re": re, "console": console, "process": process,
            "select": selector, "time": clock, "pending": pending,
            "raw": "", "print": Mock(),
        }
        return load_console(namespace, real_wait=True), namespace, console

    def test_waits_for_whole_fragmented_root_prompt_after_unterminated_output(self):
        command = "cat /home/root/aimax-nvme.txt"
        chunks = [
            (command + "\r\n").encode(), DATA.encode(),
            b"[/dev/tty0:root]", b":/home/root#", b" ",
        ]
        run, namespace, console = self.make_console(chunks)
        self.assertEqual(run(command, DATA), DATA)
        console.sendall.assert_called_once_with((command + "\r").encode())
        self.assertEqual(console.recv.call_count, len(chunks))
        self.assertEqual(namespace["pending"], "")
        self.assertEqual(namespace["raw"], b"".join(chunks).decode())

    def test_stale_prompt_and_expected_do_not_complete_a_new_command(self):
        command = "cat /home/root/aimax-nvme.txt"
        chunks = [(command + "\r\n").encode(), ROOT_PROMPT.encode()]
        run, namespace, console = self.make_console(chunks, DATA + ROOT_PROMPT)
        with self.assertRaisesRegex(RuntimeError, "without expected output"):
            run(command, DATA)
        self.assertEqual(console.recv.call_count, len(chunks))
        self.assertEqual(namespace["pending"], "")

    def test_expected_text_or_incomplete_prompt_cannot_end_wait(self):
        for tail in ("", "# ", "[/dev/tty0:root]:/home/root#"):
            with self.subTest(tail=tail):
                chunks = [(DATA + tail).encode()]
                run, _, console = self.make_console(chunks)
                # The virtual clock advances instantly; no real timeout or sleep.
                with self.assertRaisesRegex(TimeoutError, "timed out"):
                    run("cat /home/root/aimax-nvme.txt", DATA)
                self.assertEqual(console.recv.call_count, 1)


class NvmeTraceTests(unittest.TestCase):
    def check_trace(self, text):
        trace = Mock(spec=["read_text"])
        trace.read_text.return_value = text
        disk = Mock(spec=["open"])
        namespace = {"re": re, "trace": trace, "disk": disk}
        try:
            execute(TRACE_NODES, namespace)
        finally:
            trace.read_text.assert_called_once_with(errors="replace")
            disk.open.assert_not_called()
        return namespace

    def test_namespace_one_sq_one_flushes_have_matching_successful_cqes(self):
        namespace = self.check_trace(
            "pci_nvme_io_cmd cid 17 nsid 0x1 sqid 1 opc 0x0\n"
            "pci_nvme_flush_ns nsid 1\n"
            "pci_nvme_enqueue_req_completion cid 99 cqid 1 status 0x0\n"
            "pci_nvme_enqueue_req_completion cid 17 cqid 1 status 0x0\n"
            "pci_nvme_io_cmd cid 18 nsid 0x1 sqid 1 opc 0x0\n"
            "pci_nvme_flush_ns nsid 1\n"
            "pci_nvme_enqueue_req_completion cid 18 cqid 1 status 0x0000\n")
        self.assertEqual([match.group(1) for match in namespace["submissions"]],
                         ["17", "18"])

    def test_flush_marker_or_legacy_callback_is_not_submission_or_completion(self):
        fixtures = (
            "pci_nvme_flush_ns nsid 1\n",
            "pci_nvme_aio_flush_cb cid 17 status 0x0\n",
            "pci_nvme_flush_ns nsid 1\npci_nvme_aio_flush_cb cid 17 status 0x0\n",
            "pci_nvme_io_cmd cid 17 nsid 0x1 sqid 1 opc 0x0\n"
            "pci_nvme_flush_ns nsid 1\npci_nvme_aio_flush_cb cid 17 status 0x0\n",
            "pci_nvme_io_cmd cid 17 nsid 0x1 sqid 1 opc 0x0\n"
            "pci_nvme_enqueue_req_completion cid 17 cqid 1 status 0x0\n",
        )
        for text in fixtures:
            with self.subTest(trace=text), self.assertRaises(RuntimeError):
                self.check_trace(text)

    def test_wrong_namespace_submission_queue_or_opcode_is_not_flush(self):
        fixtures = (
            "pci_nvme_io_cmd cid 17 nsid 0x2 sqid 1 opc 0x0\n",
            "pci_nvme_io_cmd cid 17 nsid 0x10 sqid 1 opc 0x0\n",
            "pci_nvme_io_cmd cid 17 nsid 0x1 sqid 2 opc 0x0\n",
            "pci_nvme_io_cmd cid 17 nsid 0x1 sqid 10 opc 0x0\n",
            "pci_nvme_io_cmd cid 17 nsid 0x1 sqid 1 opc 0x1\n",
            "pci_nvme_io_cmd cid 17 nsid 0x1 sqid 1 opc 0x01\n",
        )
        for submission in fixtures:
            text = (submission + "pci_nvme_flush_ns nsid 1\n"
                    "pci_nvme_enqueue_req_completion cid 17 cqid 1 status 0x0\n")
            with self.subTest(submission=submission), self.assertRaises(RuntimeError):
                self.check_trace(text)

    def test_missing_mismatched_or_failed_cqe_is_rejected(self):
        completions = (
            "",
            "pci_nvme_enqueue_req_completion cid 18 cqid 1 status 0x0\n",
            "pci_nvme_enqueue_req_completion cid 170 cqid 1 status 0x0\n",
            "pci_nvme_enqueue_req_completion cid 17 cqid 2 status 0x0\n",
            "pci_nvme_enqueue_req_completion cid 17 cqid 10 status 0x0\n",
            "pci_nvme_enqueue_req_completion cid 17 cqid 1 status 0x1a2\n",
            "pci_nvme_enqueue_req_completion cid 17 cqid 1 status 0xA\n",
        )
        for completion in completions:
            text = ("pci_nvme_io_cmd cid 17 nsid 0x1 sqid 1 opc 0x0\n"
                    "pci_nvme_flush_ns nsid 1\n" + completion)
            with self.subTest(completion=completion), self.assertRaises(RuntimeError):
                self.check_trace(text)

    def test_completion_before_submission_cannot_be_reused(self):
        with self.assertRaisesRegex(RuntimeError, "cid 17 did not complete"):
            self.check_trace(
                "pci_nvme_enqueue_req_completion cid 17 cqid 1 status 0x0\n"
                "pci_nvme_io_cmd cid 17 nsid 0x1 sqid 1 opc 0x0\n"
                "pci_nvme_flush_ns nsid 1\n")

    def test_completion_after_next_flush_cannot_complete_previous_flush(self):
        with self.assertRaisesRegex(RuntimeError, "cid 17 did not complete"):
            self.check_trace(
                "pci_nvme_io_cmd cid 17 nsid 0x1 sqid 1 opc 0x0\n"
                "pci_nvme_flush_ns nsid 1\n"
                "pci_nvme_io_cmd cid 18 nsid 0x1 sqid 1 opc 0x0\n"
                "pci_nvme_flush_ns nsid 1\n"
                "pci_nvme_enqueue_req_completion cid 17 cqid 1 status 0x0\n"
                "pci_nvme_enqueue_req_completion cid 18 cqid 1 status 0x0\n")

    def test_every_flush_must_complete_successfully(self):
        with self.assertRaisesRegex(RuntimeError, "cid 18 did not complete"):
            self.check_trace(
                "pci_nvme_io_cmd cid 17 nsid 0x1 sqid 1 opc 0x0\n"
                "pci_nvme_flush_ns nsid 1\n"
                "pci_nvme_enqueue_req_completion cid 17 cqid 1 status 0x0\n"
                "pci_nvme_io_cmd cid 18 nsid 0x1 sqid 1 opc 0x0\n"
                "pci_nvme_flush_ns nsid 1\n"
                "pci_nvme_enqueue_req_completion cid 18 cqid 1 status 0x1\n")


if __name__ == "__main__":
    unittest.main(verbosity=2)
