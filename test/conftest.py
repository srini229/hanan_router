"""Keep the router logs the suite's runs leave (run_router keeps every run's
log, next to the layout or in ~/.cache) in one temporary folder instead."""
import os
import shutil
import tempfile

_LOGS = tempfile.mkdtemp(prefix="hanan_route_logs_")
os.environ.setdefault("HANAN_ROUTE_LOG_DIR", _LOGS)


def pytest_unconfigure(config):
    shutil.rmtree(_LOGS, ignore_errors=True)
