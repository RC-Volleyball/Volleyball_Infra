"""Unit and CLI integration tests for vbi.trace and tools/vbi_trace/vbi_trace.py."""

from __future__ import annotations

import json
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[2]
_PYTHON_DIR = str(_REPO_ROOT / "python")
_TOOLS_TRACE_DIR = str(_REPO_ROOT / "tools" / "vbi_trace")
for _p in (_PYTHON_DIR, _TOOLS_TRACE_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import vbi_trace  # noqa: E402
from vbi.meta import MsgHeader, now_boottime_ns  # noqa: E402
from vbi.trace import TraceLogger, normalize_category  # noqa: E402


class TracePythonTests(unittest.TestCase):
    def test_category_normalization_and_disabled_noop(self) -> None:
        self.assertEqual(normalize_category("ipc"), "vbi.ipc")
        self.assertEqual(normalize_category("pipeline"), "vbi.pipeline")
        self.assertEqual(normalize_category("control"), "vbi.control")
        self.assertEqual(normalize_category("ros"), "vbi.ros")
        self.assertEqual(normalize_category("vbi.custom"), "vbi.custom")

        logger = TraceLogger(enabled=False)
        with logger.scope("pipeline", "infer", trace_id=10):
            logger.on_publish("/ball", MsgHeader(seq=1, trace_id=10))
        self.assertEqual(logger.stats.recorded, 0)
        self.assertEqual(logger.to_dict()["traceEvents"], [])

    def test_capacity_bound_drops_cleanly(self) -> None:
        logger = TraceLogger(max_events=4)
        for idx in range(10):
            logger.on_publish("/cap", MsgHeader(seq=idx + 1, trace_id=idx + 1))
        stats = logger.stats
        self.assertEqual(stats.recorded, 4)
        self.assertEqual(stats.dropped_capacity, 6)

    def test_multithreaded_logging_and_flush(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_json = Path(tmp) / "mt.json"
            with TraceLogger(out_json, process_name="py_mt") as logger:
                errors: list[BaseException] = []

                def worker(worker_id: int) -> None:
                    try:
                        for i in range(25):
                            tid = worker_id * 100 + i + 1
                            with logger.scope("pipeline", "step", trace_id=tid):
                                logger.on_publish("/mt", MsgHeader(seq=tid, trace_id=tid))
                    except BaseException as exc:  # pragma: no cover
                        errors.append(exc)

                threads = [threading.Thread(target=worker, args=(k,)) for k in range(4)]
                for t in threads:
                    t.start()
                for t in threads:
                    t.join()
                self.assertEqual(errors, [])

            self.assertTrue(out_json.is_file())
            payload = json.loads(out_json.read_text(encoding="utf-8"))
            self.assertEqual(logger.stats.recorded, 300)
            self.assertGreaterEqual(len(payload["traceEvents"]), 300)

    def test_analyze_and_open_on_cross_process_json(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            trace_json = Path(tmp) / "cross.json"
            html_out = Path(tmp) / "cross.html"
            logger = TraceLogger(trace_json, process_name="py_pipeline")
            hdr = MsgHeader(
                seq=7,
                sensor_ts_ns=now_boottime_ns(),
                pub_ts_ns=now_boottime_ns(),
                trace_id=77,
            )
            with logger.scope("pipeline", "infer", trace_id=77, pid=1001, tid=11):
                time.sleep(0.001)
                logger.on_publish("/ball", hdr, pid=1001, tid=11)
            time.sleep(0.001)
            logger.on_receive("/ball", hdr, pid=1002, tid=22)
            with logger.scope("control", "actuate", trace_id=77, pid=1002, tid=22):
                time.sleep(0.001)
            logger.flush()

            report = vbi_trace.analyze_trace(trace_json)
            stages = {row["name"]: row for row in report["stages"]}
            self.assertIn("infer", stages)
            self.assertIn("actuate", stages)
            self.assertIn("publish:/ball", stages)
            self.assertIn("receive:/ball", stages)
            self.assertEqual(stages["infer"]["count"], 1)
            self.assertGreater(stages["infer"]["avg_us"], 100.0)

            summary = report["flows"]["summary"]
            self.assertEqual(summary["count"], 1)
            self.assertEqual(summary["cross_process_count"], 1)
            self.assertGreater(summary["min_e2e_us"], 1000.0)

            table_text = vbi_trace.format_analysis_text(report)
            self.assertIn("Stage Latency", table_text)
            self.assertIn("Cross-Process Flow Latency", table_text)

            written_html = vbi_trace.render_html_report(report, html_out)
            self.assertTrue(written_html.is_file())
            html_text = written_html.read_text(encoding="utf-8")
            self.assertIn("infer", html_text)
            self.assertIn("actuate", html_text)
            self.assertIn("ui.perfetto.dev", html_text)


if __name__ == "__main__":
    unittest.main()
