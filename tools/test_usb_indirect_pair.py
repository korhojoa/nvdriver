"""CPU checks for the paired USB CUDA probe. No driver is loaded."""

import argparse
import ctypes as c
import os
import unittest
from unittest.mock import Mock, patch

import test_usb_indirect as probe


class FakeDriver:
    def __init__(self, fault: str, parent: int):
        self.data = (c.c_uint32 * 1024)()
        self.fault = fault
        self.parent = parent
        self.round = 0

    def __getattr__(self, name: str):
        if not name.startswith("cu"):
            raise AttributeError(name)
        return lambda *_: 0

    def cuMemHostAlloc(self, ptr, *_):
        ptr._obj.value = c.addressof(self.data)
        return 0

    def cuMemHostGetDevicePointer_v2(self, ptr, *_):
        ptr._obj.value = (
            4096 if self.fault != "address" or os.getpid() == self.parent else 8192
        )
        return 0

    def cuMemAlloc_v2(self, ptr, *_):
        ptr._obj.value = 0x71400000
        return 0

    def cuLaunchKernel(self, *_):
        self.round += 1
        for i in range(len(self.data)):
            if i % 512 < 256:
                self.data[i] *= 2
        if self.fault == "guard" and self.round == 3:
            self.data[256] += 1
        return 0

    def cuStreamQuery(self, *_):
        return 0 if self.fault == "early" else probe.CUDA_ERROR_NOT_READY

    def cuCtxDestroy_v2(self, *_):
        return int(self.fault == "destroy" and self.round == 1)


class PairTests(unittest.TestCase):
    def pair(self, mode: str, fault: str = "", late_peer: bool = False) -> int:
        args = argparse.Namespace(
            library="mock",
            concurrent=mode,
            layout="packed",
            streams=True,
            late_peer=late_peer,
        )
        parent = os.getpid()
        with patch.object(probe.c, "CDLL", lambda _: FakeDriver(fault, parent)):
            return probe.concurrent(args)

    def test_device_table(self):
        driver = FakeDriver("", os.getpid())
        lib = Mock(wraps=driver)
        events = []

        def launch(fn, grid, gy, gz, block, by, bz, shared, stream, args, extra):
            values = [c.c_uint64.from_address(ptr).value for ptr in args]
            events.append((grid, block, values, driver.data[0]))
            if len(values) == 2:
                return 0
            return driver.cuLaunchKernel()

        lib.cuLaunchKernel.side_effect = launch

        def sync():
            events.append("sync")
            return 0

        lib.cuCtxSynchronize.side_effect = sync
        self.assertEqual(probe.run(lib, 0, False, "device"), 0)
        table = 0x71400000
        self.assertEqual(
            events,
            [
                (1, 1, [table, 4096], 0),
                "sync",
                (2, 256, [table], 4096),
                "sync",
                (2, 256, [table], 8192),
                "sync",
            ],
        )
        lib.cuMemcpyHtoD_v2.assert_not_called()
        lib.cuMemFree_v2.assert_called_once()
        self.assertEqual(lib.cuMemFree_v2.call_args.args[0].value, table)

    def test_closed_peer_preserves_cuda_failure(self):
        left, right = probe.mp.Pipe()
        with right:
            with left:
                left.send_bytes(
                    b"error from peer: client 0 cuCtxCreate_v2: CUDA error 2"
                )
            with self.assertRaisesRegex(RuntimeError, "cuCtxCreate_v2: CUDA error 2"):
                probe.send(right, b"address")

    def test_clients(self):
        for mode in ("threads", "processes"):
            self.assertEqual(self.pair(mode), 0)
            self.assertEqual(self.pair(mode, late_peer=True), 0)

    def test_addresses(self):
        with self.assertRaisesRegex(RuntimeError, "matching GPU addresses"):
            self.pair("processes", "address")

    def test_completed_before_close(self):
        with self.assertRaisesRegex(RuntimeError, "stream completed"):
            self.pair("threads", "early")

    def test_corrupt_survivor(self):
        with self.assertRaisesRegex(RuntimeError, "data or guard mismatch"):
            self.pair("threads", "guard")

    def test_failed_destroy(self):
        with self.assertRaisesRegex(RuntimeError, "error from peer: CUDA error 1"):
            self.pair("threads", "destroy")


if __name__ == "__main__":
    unittest.main()
