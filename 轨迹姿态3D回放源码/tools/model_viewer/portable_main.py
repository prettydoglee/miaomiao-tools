"""Entry point for the Windows single-file viewer and its replay subprocess."""
import sys


def run_worker(args):
    indexed = "--indexed" in args[2:]
    if sys.stdout is None or (indexed and sys.stdin is None):
        # A Windows GUI executable has no console. QProcess supplies a pipe
        # through the standard output handle even when Python has no stream.
        import ctypes
        import msvcrt
        import os
        from ctypes import wintypes

        get_handle = ctypes.windll.kernel32.GetStdHandle
        get_handle.argtypes = [wintypes.DWORD]
        get_handle.restype = wintypes.HANDLE
        if sys.stdout is None:
            fd = msvcrt.open_osfhandle(get_handle(-11), os.O_WRONLY | os.O_BINARY)
            sys.stdout = os.fdopen(fd, "w", encoding="utf-8")
        if indexed and sys.stdin is None:
            fd = msvcrt.open_osfhandle(get_handle(-10), os.O_RDONLY | os.O_BINARY)
            sys.stdin = os.fdopen(fd, "r", encoding="utf-8")

    from replay_log import main
    return main(args)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--replay-worker"]:
        sys.exit(run_worker(sys.argv[2:]))
    from viewer import main
    sys.exit(main())
