"""
fusion_visualizer.py — Multi-Spectral Optical & Thermal Approximate Composite Builder
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import os
import time
import logging
import threading
from typing import Dict, Any, Tuple

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None

from storage.mission_storage import MissionStorage
from storage.manifest_manager import ManifestManager
from imaging.optical_controller import OpticalController
from imaging.thermal_controller import ThermalController
from comms.protocol_codec import CommandStatus

logger = logging.getLogger("FusionVisualizer")


class FusionVisualizer:
    def __init__(self, config: Dict[str, Any], storage: MissionStorage, manifest: ManifestManager,
                 optical: OpticalController, thermal: ThermalController):
        self.config = config
        self.storage = storage
        self.manifest = manifest
        self.optical = optical
        self.thermal = thermal
        self._lock = threading.Lock()

    def capture_fusion(self) -> Tuple[CommandStatus, str]:
        """
        Sequentially captures optical and thermal frames and generates a composite multi-spectral image.
        """
        with self._lock:
            can_capture, reason = self.storage.can_accept_capture("still")
            if not can_capture:
                return CommandStatus.STORAGE_CRITICAL, reason

            # 1. Acquire thermal frame & analysis
            grid = self.thermal.read_raw_grid()
            analysis = self.thermal.analytics.analyze_grid(grid)

            # 2. Acquire optical image frame
            img_frame = None
            if cv2 is not None:
                cap = None
                try:
                    cap = cv2.VideoCapture(self.optical.device_idx)
                    if cap.isOpened():
                        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
                        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
                        for _ in range(5):
                            cap.grab()
                        ret, frame = cap.read()
                        if ret:
                            img_frame = frame
                except Exception:
                    pass
                finally:
                    if cap is not None:
                        cap.release()

            if img_frame is None and np is not None:
                img_frame = np.zeros((720, 1280, 3), dtype=np.uint8)
                img_frame[:] = (40, 40, 40)
                if cv2 is not None:
                    cv2.putText(img_frame, "OPTICAL SCENE (SYNTHETIC)", (100, 360), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (200, 200, 200), 2)

            filepath = self.storage.get_timestamped_filepath("optical", ".jpg", "FUSION")
            fusion_meta = self._task13(img_frame, grid, filepath)

            if fusion_meta.get("overlay_written"):
                pass                                      # Task 13 composite already written
            elif np is not None and cv2 is not None:
                # 3. Render thermal colormap at 720x1280
                min_t, max_t = float(np.min(grid)), float(np.max(grid))
                spread = max(max_t - min_t, 1.0)
                norm_8u = np.uint8(np.clip((grid - min_t) / spread * 255.0, 0, 255))
                thm_color = cv2.applyColorMap(cv2.resize(norm_8u, (1280, 720), interpolation=cv2.INTER_CUBIC), cv2.COLORMAP_JET)

                # 4. Create Side-by-Side Composite: [Optical (640x480) | Thermal (640x480)]
                opt_small = cv2.resize(img_frame, (640, 480))
                thm_small = cv2.resize(thm_color, (640, 480))
                side_by_side = np.hstack((opt_small, thm_small))

                # Overlay Banner
                cv2.putText(side_by_side, "RESOLVE SAT - OPTICAL / THERMAL FUSION DEMO", (30, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
                cv2.putText(side_by_side, f"HOTSPOT: {analysis['max_temp_c']} C @ ({analysis['hotspot_x']},{analysis['hotspot_y']})", (680, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

                cv2.imwrite(filepath, side_by_side, [cv2.IMWRITE_JPEG_QUALITY, 90])
            else:
                with open(filepath, "wb") as f:
                    f.write(b"MOCK_FUSION_IMAGE_COMPOSITE")

            meta = {
                "type": "optical_thermal_composite",
                "fusion": {k: v for k, v in fusion_meta.items() if k != "overlay_written"},
                "thermal_stats": {
                    "min_temp_c": analysis["min_temp_c"],
                    "max_temp_c": analysis["max_temp_c"],
                    "avg_temp_c": analysis["avg_temp_c"],
                    "hotspot": {"x": analysis["hotspot_x"], "y": analysis["hotspot_y"]}
                }
            }
            meta_path = self.storage.write_metadata_json(filepath, meta)
            entry = self.manifest.register_file(filepath, "optical", meta_path)
            stem = os.path.splitext(filepath)[0]
            self.last_capture = ([stem + "_rgb.jpg", stem + "_thermal.npy"], meta)   # raw synchronised pair

            return CommandStatus.OK, f"SAVED:{entry['filename']}|HOT={analysis['max_temp_c']}C"


    # --------------------------------------------------------- Task 13
    def _task13(self, rgb, grid, composite_path):
        """Save the raw synchronised pair (training data), draw the thermal frame where it
        really lands in the RGB image, and classify each thermal cell with the fusion model."""
        out = {}
        if np is None or cv2 is None or rgb is None:
            return out
        try:
            from imaging.fusion_lib import Alignment, CLASSES, LogReg, extract, rule_fusion
            from imaging.thermal_anomaly import ThermalAnomalyDetector
        except ImportError as e:
            logger.warning(f"fusion unavailable: {e}")
            return out
        cfg = self.config.get("imaging", {}).get("fusion", {})
        stem = os.path.splitext(composite_path)[0]
        cv2.imwrite(stem + "_rgb.jpg", rgb, [cv2.IMWRITE_JPEG_QUALITY, 95])     # raw pair, same timestamp
        np.save(stem + "_thermal.npy", np.asarray(grid, dtype=np.float32).reshape(24, 32))
        align = Alignment(**cfg.get("alignment", {}))
        res = ThermalAnomalyDetector(**{k: v for k, v in self.config.get("imaging", {}).get("thermal_anomaly", {}).items()}).analyse(grid)
        X = extract(rgb, res["_maps"], align)
        model_path = cfg.get("model", "config/fusion_model.json")
        if os.path.exists(model_path):
            pred, method = LogReg.load(model_path).predict(X), "feature fusion (logistic regression)"
        else:
            pred, method = rule_fusion(X), "rule-based decision fusion"
        counts = {c: int((pred == i).sum()) for i, c in enumerate(CLASSES)}
        # composite: RGB with the thermal footprint blended in place and classified cells outlined
        comp = rgb.copy()
        hh, ww = rgb.shape[:2]
        t = res["_maps"]["temperature"]
        norm = np.uint8(np.clip((t - t.min()) / max(t.max() - t.min(), 1.0), 0, 1) * 255)
        col = cv2.applyColorMap(norm, cv2.COLORMAP_INFERNO)
        colours = {1: (0, 200, 255), 2: (90, 90, 90), 3: (0, 0, 255)}
        for v in range(24):
            for u in range(32):
                x0, y0, x1, y1 = align.cell_box(u, v, ww, hh)
                if x1 <= x0 or y1 <= y0:
                    continue
                comp[y0:y1, x0:x1] = (0.6 * comp[y0:y1, x0:x1] + 0.4 * col[v, u]).astype(np.uint8)
                k = int(pred[v * 32 + u])
                if k:
                    cv2.rectangle(comp, (x0, y0), (x1 - 1, y1 - 1), colours[k], 1)
        cv2.putText(comp, "RGB+THERMAL FUSION  " + "  ".join(f"{c}:{n}" for c, n in counts.items() if c != "normal"),
                    (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.imwrite(composite_path, comp, [cv2.IMWRITE_JPEG_QUALITY, 90])
        px_m = res["pixel_footprint_m"]
        out.update(method=method, cells=counts, overlay_written=True,
                   area_m2={c: round(n * px_m[0] * px_m[1], 1) for c, n in counts.items()},
                   raw_pair=[os.path.basename(stem + "_rgb.jpg"), os.path.basename(stem + "_thermal.npy")],
                   alignment=align.to_json())
        return out
