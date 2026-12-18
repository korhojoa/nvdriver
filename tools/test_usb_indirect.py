"""Run under timeout with the CUDA driver library path.

A device pointer table selects a device struct. Its second field points to
mapped host memory. The consumer receives only the table address.
"""

import argparse
import ctypes as c
import multiprocessing as mp
import os
import struct
import time
from concurrent.futures import ThreadPoolExecutor
from multiprocessing.connection import Connection

CUDA_ERROR_NOT_READY = 600

PTX = b"""
.version 7.1
.target sm_86
.address_size 64
.visible .entry build_table(.param .u64 dest, .param .u64 mapped)
{
  .reg .b64 p<3>;
  ld.param.u64 p0, [dest];
  ld.param.u64 p1, [mapped];
  add.u64 p2, p0, 16;
  st.global.u64 [p0], p2;
  add.u64 p2, p0, 32;
  st.global.u64 [p0+8], p2;
  mov.u64 p2, 1;
  st.global.u64 [p0+16], p2;
  st.global.u64 [p0+24], p1;
  mov.u64 p2, 2;
  st.global.u64 [p0+32], p2;
  add.u64 p1, p1, 2048;
  st.global.u64 [p0+40], p1;
  ret;
}
.visible .entry indirect(.param .u64 table)
{
  .reg .b64 a<6>;
  .reg .b32 r<3>;
  ld.param.u64 a0, [table];
  mov.u32 r0, %ctaid.x;
  mul.wide.u32 a1, r0, 8;
  add.u64 a1, a0, a1;
  ld.global.u64 a2, [a1];
  ld.global.u64 a3, [a2+8];
  mov.u32 r1, %tid.x;
  mul.wide.u32 a4, r1, 4;
  add.u64 a5, a3, a4;
  ld.global.u32 r2, [a5];
  add.u32 r2, r2, r2;
  st.global.u32 [a5], r2;
  ret;
}
"""


def check(rc: int) -> None:
    if rc:
        raise RuntimeError(f"CUDA error {rc}")


def upload_table(
    lib: c.CDLL, module: c.c_void_p, mapped: int, layout: str
) -> tuple[c.c_uint64, list[c.c_uint64]]:
    allocations: list[c.c_uint64] = []

    def allocate(size: int) -> int:
        ptr = c.c_uint64()
        check(lib.cuMemAlloc_v2(c.byref(ptr), c.c_size_t(size)))
        allocations.append(ptr)
        return ptr.value

    def upload(address: int, words: list[int]) -> None:
        buf = (c.c_uint64 * len(words))(*words)
        check(lib.cuMemcpyHtoD_v2(c.c_uint64(address), buf, c.c_size_t(c.sizeof(buf))))

    # Each record contains a tag and a mapped pointer. Use distinct device
    # allocations for split copies so a shared upload cannot hide a missed link.
    first, second = [1, mapped], [2, mapped + 2048]
    if layout == "device":
        builder = c.c_void_p()
        check(lib.cuModuleGetFunction(c.byref(builder), module, b"build_table"))
        table = allocate(48)
        dest, pin = c.c_uint64(table), c.c_uint64(mapped)
        args = (c.c_void_p * 2)(c.addressof(dest), c.addressof(pin))
        check(lib.cuLaunchKernel(builder, 1, 1, 1, 1, 1, 1, 0, None, args, None))
        # Finish the direct launch before writing any round's input. Only
        # the indirect consumer can make those later CPU stores visible.
        check(lib.cuCtxSynchronize())
    elif layout in ("split", "reverse", "collision"):
        table, left, right = (allocate(16) for _ in range(3))
        copies = [(table, [left, right]), (left, first), (right, second)]
        if layout == "collision":
            # One aligned 16 MiB window covers every bucket in upload_bucket.
            # Solve for the low 12 page bits so ASLR cannot hide a collision.
            window = 1 << 24
            base = (allocate(2 * window) + window - 1) & -window
            delta = (base ^ mapped) >> 12
            page = base + (((delta ^ (delta >> 12) ^ (delta >> 24)) & 4095) << 12)
            print(f"collision page {page:#x} mapped {mapped:#x}", flush=True)
            # More than 128 distinct references, all outside the launch table.
            for offset in range(0, 1152, 128):
                upload(page + offset, [mapped + offset + i for i in range(0, 128, 8)])
        if layout in ("reverse", "collision"):
            copies.reverse()
        for addr, words in copies:
            upload(addr, words)
    else:
        prefix = [0, 0] if layout == "interior" else []
        base = allocate(48 + 8 * len(prefix))
        table = base + 8 * len(prefix)
        upload(base, prefix + [table + 16, table + 32] + first + second)
    return c.c_uint64(table), allocations


def receive(peer: Connection) -> bytes:
    if not peer.poll(40):
        raise TimeoutError("peer did not reach the next CUDA checkpoint")
    packet = peer.recv_bytes()
    if packet.startswith(b"error "):
        raise RuntimeError(packet.decode(errors="replace"))
    return packet


def send(peer: Connection, value: bytes) -> None:
    try:
        peer.send_bytes(value)
    except BrokenPipeError:
        # The peer may have sent its CUDA failure before closing.
        if peer.poll():
            try:
                receive(peer)
            except EOFError:
                pass
        raise


def expect(peer: Connection, value: bytes) -> None:
    if receive(peer) != value:
        raise RuntimeError(f"peer did not report {value!r}")


def run(
    lib: c.CDLL,
    index: int,
    streams: bool,
    layout: str,
    peer: Connection | None = None,
    processes: bool = False,
) -> int:
    module, fn, host = c.c_void_p(), c.c_void_p(), c.c_void_p()
    mapped = c.c_uint64()
    check(lib.cuModuleLoadDataEx(c.byref(module), PTX, 0, None, None))
    check(lib.cuModuleGetFunction(c.byref(fn), module, b"indirect"))
    check(lib.cuMemHostAlloc(c.byref(host), c.c_size_t(4096), 2))
    check(lib.cuMemHostGetDevicePointer_v2(c.byref(mapped), host, 0))
    if not host.value:
        raise RuntimeError("null host allocation")
    data = (c.c_uint32 * 1024).from_address(host.value)
    table, allocations = upload_table(lib, module, mapped.value, layout)
    if peer is not None:
        print(
            f"client {index} pid {os.getpid()} mapped {mapped.value:#x} table {table.value:#x}",
            flush=True,
        )
        send(peer, struct.pack("!QQ", mapped.value, table.value))
        remote, remote_table = struct.unpack("!QQ", receive(peer))
        if processes and (mapped.value != remote or table.value != remote_table):
            raise RuntimeError("no matching GPU addresses across processes")
    args = (c.c_void_p * 1)(c.addressof(table))
    failures = 0
    # The next round changes the same CPU allocation only after the previous
    # stream completes. A distinct offset per round detects stale copy-back.
    queues = [c.c_void_p(), c.c_void_p()]
    if streams:
        for stream in queues:
            check(lib.cuStreamCreate(c.byref(stream), 1))
    # Both submit first. The survivor submits again across peer teardown,
    # then once more after teardown. Keep the two data patterns disjoint.
    rounds = 2 if peer is None else (1 if index == 0 else 3)
    for iteration in range(1, rounds + 1):
        stream = queues[(iteration - 1) % len(queues)]
        expected = [(index * 3 + iteration) * 4096 + i for i in range(len(data))]
        data[:] = expected
        for start in (0, 512):
            for i in range(start, start + 256):
                expected[i] *= 2
        if peer is not None and iteration == 2:
            expect(peer, b"ready to close")
        check(lib.cuLaunchKernel(fn, 2, 1, 1, 256, 1, 1, 0, stream, args, None))
        if peer is not None:
            if iteration == 1:
                send(peer, b"submitted")
                expect(peer, b"submitted")
            elif iteration == 2:
                status = lib.cuStreamQuery(stream)
                if status != CUDA_ERROR_NOT_READY:
                    check(status)
                    raise RuntimeError("stream completed before peer teardown")
                send(peer, b"pending")
                expect(peer, b"closed")
        check(lib.cuStreamSynchronize(stream) if streams else lib.cuCtxSynchronize())
        wrong = sum(a != b for a, b in zip(data, expected, strict=True))
        print(
            f"client {index} indirect round {iteration}, {wrong} wrong out of 1024 including 512 guards",
            flush=True,
        )
        failures += wrong
        if peer is not None and wrong:
            raise RuntimeError(f"client {index} data or guard mismatch")
    if streams:
        for stream in queues:
            check(lib.cuStreamDestroy_v2(stream))
        print(f"client {index} destroyed both nonblocking streams", flush=True)
    if peer is not None and index == 0:
        send(peer, b"ready to close")
        expect(peer, b"pending")
    for allocation in reversed(allocations):
        check(lib.cuMemFree_v2(allocation))
    check(lib.cuMemFreeHost(host))
    check(lib.cuModuleUnload(module))
    return 2 if failures else 0


def context(
    lib: c.CDLL, args: argparse.Namespace, index: int, peer: Connection | None = None
) -> int:
    ctx = c.c_void_p()
    start = time.monotonic()
    try:
        check(lib.cuCtxCreate_v2(c.byref(ctx), 0, 0))
    except RuntimeError as exc:
        raise RuntimeError(f"client {index} cuCtxCreate_v2: {exc}") from exc
    try:
        print(
            f"context {index + 1} created in {time.monotonic() - start:.3f} s",
            flush=True,
        )
        if args.late_peer and peer is not None and index == 0:
            send(peer, b"context ready")
        print(f"table layout {args.layout}", flush=True)
        rc = run(
            lib,
            index,
            args.streams or peer is not None,
            args.layout,
            peer,
            args.concurrent == "processes",
        )
    finally:
        check(lib.cuCtxDestroy_v2(ctx))
    if peer is not None and index == 0:
        send(peer, b"closed")
    print(
        f"context {index + 1} destroyed after {time.monotonic() - start:.3f} s",
        flush=True,
    )
    return rc


def client(args: argparse.Namespace, index: int, peer: Connection) -> None:
    if args.late_peer and index == 1:
        expect(peer, b"context ready")
    lib = c.CDLL(args.library)
    check(lib.cuInit(0))
    if context(lib, args, index, peer):
        raise RuntimeError(f"client {index} failed")


def partner(args: argparse.Namespace, peer: Connection) -> None:
    with peer:
        try:
            client(args, 0, peer)
        except Exception as exc:
            try:
                send(peer, f"error from peer: {exc}".encode())
            except OSError:
                pass
            raise


def child(args: argparse.Namespace, local: Connection, remote: Connection) -> None:
    remote.close()
    try:
        partner(args, local)
    except Exception as exc:
        print(f"client 0 failed: {exc}", flush=True)
        raise SystemExit(1) from exc


def concurrent(args: argparse.Namespace) -> int:
    left, right = mp.Pipe()
    if args.concurrent == "threads":
        with ThreadPoolExecutor(max_workers=1) as pool:
            other = pool.submit(partner, args, left)
            with right:
                client(args, 1, right)
            other.result()
    else:
        # Fork once before loading libcuda, preserving the process VA layout.
        proc = mp.get_context("fork").Process(target=child, args=(args, left, right))
        proc.start()
        left.close()
        try:
            with right:
                client(args, 1, right)
        finally:
            proc.join()
        if proc.exitcode != 0:
            raise RuntimeError(f"peer exited with status {proc.exitcode}")
    print(
        "both clients verified, including a fresh launch after peer teardown",
        flush=True,
    )
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("library")
    parser.add_argument(
        "--concurrent",
        choices=("threads", "processes"),
        help="two simultaneous contexts using nonblocking streams; processes must reuse both GPU addresses",
    )
    parser.add_argument("--contexts", type=int, default=1)
    parser.add_argument(
        "--streams",
        action="store_true",
        help="use a different nonblocking stream for each sequential round",
    )
    parser.add_argument(
        "--layout",
        choices=("packed", "interior", "split", "reverse", "collision", "device"),
        default="packed",
        help="use a packed, interior, split, reverse-order, hash-colliding or GPU-built table",
    )
    parser.add_argument(
        "--late-peer",
        action="store_true",
        help="open client 1 only after client 0 has created its context",
    )
    args = parser.parse_args()
    if args.late_peer and not args.concurrent:
        parser.error("--late-peer requires --concurrent")
    if args.contexts < 1:
        parser.error("--contexts must be positive")
    if args.concurrent:
        if args.contexts != 1:
            parser.error(
                "--contexts counts sequential contexts and cannot be combined with --concurrent"
            )
        return concurrent(args)
    lib = c.CDLL(args.library)
    check(lib.cuInit(0))
    for index in range(args.contexts):
        rc = context(lib, args, index)
        if rc:
            return rc
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
