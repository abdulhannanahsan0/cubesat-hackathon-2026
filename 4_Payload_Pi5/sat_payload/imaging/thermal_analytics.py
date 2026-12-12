"""
thermal_analytics.py — MLX90640 32x24 Thermal Grid Analytics, Hotspot Clustering & Colormap Rendering
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import time
import logging
from typing import Dict, Any, Tuple, Optional

try:
    import numpy as np
    import cv2
except ImportError:
    np = None
    cv2 = None

try:
    from imaging.thermal_anomaly import ThermalAnomalyDetector, render as render_anomaly
except ImportError:                       # run from inside imaging/
    from thermal_anomaly import ThermalAnomalyDetector, render as render_anomaly

logger = logging.getLogger("ThermalAnalytics")


class ThermalAnalytics:
    def __init__(self, config: Optional[Dict[str, Any]] = None):
        img_cfg = config.get("imaging", {}) if config else {}
        self.demo_threshold_c = img_cfg.get("thermal_demo_threshold_c", 45.0)
        self.filter_enabled = img_cfg.get("thermal_filter_enabled", True)
        self.filter_kernel = img_cfg.get("thermal_filter_kernel", 3)
        # Task 12 anomaly detector (local background, regions, classification)
        an = img_cfg.get("thermal_anomaly", {})
        self.anomaly = ThermalAnomalyDetector(**{k: v for k, v in an.items() if not k.startswith("_")}) \
            if np is not None else None

    def analyze_grid(self, raw_grid: Any, threshold_override: Optional[float] = None) -> Dict[str, Any]:
        """
        Analyzes 32x24 temperature matrix.
        Returns statistical dictionary with hotspot region data.
        """
        if np is None:
            return {
                "min_temp_c": 22.0, "max_temp_c": 48.5, "avg_temp_c": 28.5,
                "hotspot_x": 16, "hotspot_y": 12, "cluster_area_px": 5,
                "threshold_c": self.demo_threshold_c, "threshold_breached": True
            }

        grid = np.array(raw_grid, dtype=np.float32)
        if grid.shape != (24, 32):
            grid = grid.reshape((24, 32))

        if self.anomaly is not None:
            return self._analyze_anomaly(grid, threshold_override)

        # 1. 3x3 Median Filtering (Removes isolated sensor noise)
        filtered_grid = grid
        if self.filter_enabled and cv2 is not None:
            filtered_grid = cv2.medianBlur(grid, self.filter_kernel)

        # 2. Extract Statistics
        min_temp = float(np.min(filtered_grid))
        max_temp = float(np.max(filtered_grid))
        avg_temp = float(np.mean(filtered_grid))
        std_temp = float(np.std(filtered_grid))

        threshold_c = threshold_override if threshold_override is not None else self.demo_threshold_c

        # 3. Hotspot Cluster Identification
        # Pixels meeting criteria (>= threshold OR >= avg + 2*sigma)
        mask = filtered_grid >= max(threshold_c, avg_temp + 2 * std_temp)
        threshold_breached = max_temp >= threshold_c

        hotspot_x, hotspot_y = 16, 12
        cluster_area = 0

        if np.any(mask):
            # Find centroid of active hotspot region
            y_indices, x_indices = np.where(mask)
            hotspot_y = int(np.mean(y_indices))
            hotspot_x = int(np.mean(x_indices))
            cluster_area = int(len(x_indices))
        else:
            # Fallback to single max location
            max_idx = np.unravel_index(np.argmax(filtered_grid), filtered_grid.shape)
            hotspot_y, hotspot_x = int(max_idx[0]), int(max_idx[1])
            cluster_area = 1

        results = {
            "min_temp_c": round(min_temp, 1),
            "max_temp_c": round(max_temp, 1),
            "avg_temp_c": round(avg_temp, 1),
            "std_temp_c": round(std_temp, 2),
            "hotspot_x": hotspot_x,
            "hotspot_y": hotspot_y,
            "cluster_area_px": cluster_area,
            "threshold_c": round(threshold_c, 1),
            "threshold_breached": threshold_breached,
            "filtered_grid": filtered_grid
        }
        return results

    def _analyze_anomaly(self, grid, threshold_override):
        """Task 12 path. Keeps every key the alert packet and metadata already use
        (hotspot_x/y, cluster_area_px, threshold_breached, ...) and adds the regions."""
        res = self.anomaly.analyse(grid)
        threshold_c = threshold_override if threshold_override is not None else self.demo_threshold_c
        f = res["_maps"]["temperature"]
        top = res["regions"][0] if res["regions"] else None
        if top:
            hx, hy, area = int(round(top["centroid_px"][0])), int(round(top["centroid_px"][1])), top["area_px"]
        else:
            iy, ix = np.unravel_index(np.argmax(f), f.shape)
            hx, hy, area = int(ix), int(iy), 0
        return {
            "min_temp_c": res["t_min_c"], "max_temp_c": res["t_max_c"], "avg_temp_c": round(float(f.mean()), 1),
            "std_temp_c": round(float(f.std()), 2), "hotspot_x": hx, "hotspot_y": hy, "cluster_area_px": area,
            "threshold_c": round(threshold_c, 1),
            # alert if a burning region is found OR the operator's absolute threshold is exceeded
            "threshold_breached": res["class"] == "burning/hotspot" or res["t_max_c"] >= threshold_c,
            "anomaly": {k: v for k, v in res.items() if k != "_maps"},
            "filtered_grid": f, "_anomaly_result": res,
        }

    def render_colormap_image(self, grid: Any, analysis: Dict[str, Any], output_filepath: str) -> bool:
        if "_anomaly_result" in analysis:
            return render_anomaly(analysis["_anomaly_result"], output_filepath)
        """
        Renders an upscaled colormap thermal image with hotspot crosshair and telemetry labels.
        """
        if np is None or cv2 is None:
            try:
                with open(output_filepath, "wb") as f:
                    f.write(b"MOCK_THERMAL_COLORMAP_IMAGE")
                return True
            except Exception:
                return False

        try:
            arr = np.array(grid, dtype=np.float32)
            if arr.shape != (24, 32):
                arr = arr.reshape((24, 32))

            # Normalize to 0-255 range
            min_t, max_t = float(np.min(arr)), float(np.max(arr))
            spread = max(max_t - min_t, 1.0)
            norm_8u = np.uint8(np.clip((arr - min_t) / spread * 255.0, 0, 255))

            # Upscale 32x24 to 640x480 using cubic interpolation
            upscaled = cv2.resize(norm_8u, (640, 480), interpolation=cv2.INTER_CUBIC)
            color_img = cv2.applyColorMap(upscaled, cv2.COLORMAP_JET)

            # Overlay Hotspot Marker (scaled to 640x480)
            scale_x = 640 / 32.0
            scale_y = 480 / 24.0
            px_x = int(analysis["hotspot_x"] * scale_x)
            px_y = int(analysis["hotspot_y"] * scale_y)

            # Draw target crosshair
            cv2.circle(color_img, (px_x, px_y), 16, (255, 255, 255), 2)
            cv2.drawMarker(color_img, (px_x, px_y), (0, 0, 255), cv2.MARKER_CROSS, 24, 2)

            # Text labels
            cv2.putText(color_img, f"HOTSPOT: {analysis['max_temp_c']} C @ ({analysis['hotspot_x']},{analysis['hotspot_y']})", (20, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.putText(color_img, f"AVG: {analysis['avg_temp_c']} C | MIN: {analysis['min_temp_c']} C", (20, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)

            if analysis["threshold_breached"]:
                cv2.putText(color_img, "ALERT: THRESHOLD BREACH", (20, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

            cv2.imwrite(output_filepath, color_img)
            return True
        except Exception as e:
            logger.error(f"Error rendering thermal colormap: {e}")
            return False
