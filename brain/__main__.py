"""Entry point: python3 -m brain"""

from __future__ import annotations

import argparse
import asyncio
import logging
import signal
from pathlib import Path

from .protocol import DEFAULT_PORT
from .server import BrainServer, startup_banner

DEFAULT_HOST = "0.0.0.0"
DEFAULT_DATA_DIR = "data"
DEFAULT_STATS_INTERVAL = 5.0
DEFAULT_STATUS_INTERVAL = 1.0


async def run(args: argparse.Namespace) -> None:
    server = BrainServer(args.host, args.port, Path(args.data_dir), args.stats_interval,
                         args.status_interval)
    host, port = await server.start()
    logging.getLogger("brain").info(startup_banner(host, port))
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop.set)
    await stop.wait()
    logging.getLogger("brain").info("shutting down")
    await server.stop()


def main() -> None:
    parser = argparse.ArgumentParser(prog="brain", description="Fearless Driver brain UDP server")
    parser.add_argument("--host", default=DEFAULT_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--data-dir", default=DEFAULT_DATA_DIR)
    parser.add_argument("--stats-interval", type=float, default=DEFAULT_STATS_INTERVAL,
                        help="seconds between stats lines (0 = off)")
    parser.add_argument("--status-interval", type=float, default=DEFAULT_STATUS_INTERVAL,
                        help="seconds between status lines (0 = off)")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    asyncio.run(run(args))


if __name__ == "__main__":
    main()
