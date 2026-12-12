"""
object_detector.py — onboard vehicle detection for captured images (Task 11).

Wraps drone-detect-submission/detector.py (YOLOv8n ONNX). Enabled by
"imaging.detector" in payload_config.json; if onnxruntime or the model is
missing the payload keeps working and simply reports detection unavailable.
"""
import logging
import os
import sys
import time
from typing import Any, Dict, Optional, Tuple

logger = logging.getLogger("ObjectDetector")


class ObjectDetector:
    def __init__(self, config: Dict[str, Any]):
        cfg = config.get("imaging", {}).get("detector", {})
        self.enabled = bool(cfg.get("enabled", False))
        self.on_capture = bool(cfg.get("on_capture", True))
        self.tiles = int(cfg.get("tiles", 1))
        self._det = None
        self.error = ""
        if not self.enabled:
            return
        pkg = os.path.abspath(os.path.expanduser(cfg.get("package_dir", "../drone-detect-submission")))
        model = cfg.get("model", os.path.join(pkg, "best_640_fp32.onnx"))
        try:
            sys.path.insert(0, pkg)
            from detector import Detector  # noqa: E402
            self._det = Detector(model, threads=int(cfg.get("threads", 4)), conf=float(cfg.get("conf", 0.25)))
            logger.info(f"Vehicle detector loaded: {model} (tiles {self.tiles}x{self.tiles})")
        except Exception as e:                     # missing onnxruntime / model: degrade, do not crash
            self.error = str(e)[:80]
            logger.warning(f"Detector unavailable: {e}")

    @property
    def available(self) -> bool:
        return self._det is not None

    def run(self, image_path: str) -> Tuple[Optional[str], Dict[str, Any]]:
        """Detect on a stored image. Returns (annotated_path, summary for the metadata)."""
        if not self.available:
            return None, {"available": False, "error": self.error or "disabled"}
        import cv2
        from detector import detect_tiled, draw
        img = cv2.imread(image_path)
        if img is None:
            return None, {"available": True, "error": "image unreadable"}
        t0 = time.perf_counter()
        if self.tiles > 1:
            dets, t = detect_tiled(self._det, img, self.tiles, self.tiles)
        else:
            dets, t = self._det.detect(img)
        ms = (time.perf_counter() - t0) * 1000
        out = os.path.splitext(image_path)[0] + "_det.jpg"
        cv2.imwrite(out, draw(img.copy(), dets, f"{len(dets)} vehicles  {ms:.0f} ms onboard"),
                    [cv2.IMWRITE_JPEG_QUALITY, 90])
        summary = {"available": True, "count": len(dets), "latency_ms": round(ms, 1), "tiles": self.tiles,
                   "model": os.path.basename(self._det.model_path), "detections": dets[:50]}
        logger.info(f"{len(dets)} vehicles in {os.path.basename(image_path)} ({ms:.0f} ms)")
        return out, summary
