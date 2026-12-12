"""
mission_storage.py — MicroSD Storage Manager, Subsystem Directories & Science Data Protection
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import os
import json
import time
import shutil
import logging
from typing import Dict, Any, Optional, Tuple

logger = logging.getLogger("MissionStorage")


class StorageStatus:
    NOMINAL = "NOMINAL"
    WARNING = "WARNING"
    BLOCK_HEAVY = "BLOCK_HEAVY"
    CRITICAL = "CRITICAL"


class MissionStorage:
    def __init__(self, config: Dict[str, Any]):
        self.config = config
        sys_cfg = config.get("system", {})
        self.base_dir = sys_cfg.get("base_data_dir", "mission_data")

        stor_cfg = config.get("storage", {})
        self.warn_pct = stor_cfg.get("storage_warn_percent", 80.0)
        self.block_video_pct = stor_cfg.get("storage_block_video_percent", 92.0)
        self.critical_pct = stor_cfg.get("storage_critical_percent", 95.0)
        self.reserved_emergency_mb = stor_cfg.get("reserved_emergency_mb", 100.0)

        # Directory structure paths
        self.dirs = {
            "optical": os.path.join(self.base_dir, "optical"),
            "video": os.path.join(self.base_dir, "video"),
            "thermal": os.path.join(self.base_dir, "thermal"),
            "comint_bursts": os.path.join(self.base_dir, "comint_bursts"),
            "sweeps": os.path.join(self.base_dir, "sweeps"),
            "reports": os.path.join(self.base_dir, "reports"),
            "logs": os.path.join(self.base_dir, "logs"),
        }
        self.init_directories()

    def init_directories(self):
        """Creates all required payload storage subdirectories."""
        for name, path in self.dirs.items():
            try:
                os.makedirs(path, exist_ok=True)
            except Exception as e:
                logger.error(f"Could not create storage directory '{path}': {e}")
        logger.info(f"Mission storage initialized at '{self.base_dir}'.")

    def get_storage_stats(self) -> Tuple[float, float, float, str]:
        """
        Returns: (used_pct, free_mb, total_mb, status_string)
        """
        try:
            stat = shutil.disk_usage(self.base_dir)
            total_mb = stat.total / (1024.0 * 1024.0)
            free_mb = stat.free / (1024.0 * 1024.0)
            used_pct = (stat.used / stat.total) * 100.0

            status = StorageStatus.NOMINAL
            if used_pct >= self.critical_pct or free_mb <= self.reserved_emergency_mb:
                status = StorageStatus.CRITICAL
            elif used_pct >= self.block_video_pct:
                status = StorageStatus.BLOCK_HEAVY
            elif used_pct >= self.warn_pct:
                status = StorageStatus.WARNING

            return round(used_pct, 1), round(free_mb, 1), round(total_mb, 1), status
        except Exception as e:
            logger.error(f"Disk usage check error: {e}")
            return 0.0, 1000.0, 1000.0, StorageStatus.NOMINAL

    def can_accept_capture(self, capture_type: str = "still") -> Tuple[bool, str]:
        """
        Evaluates storage safety before allowing capture.
        Heavy captures (video, continuous baseband burst) are blocked at >92%.
        All captures blocked at >95% (preserving emergency buffer for logs).
        """
        used_pct, free_mb, total_mb, status = self.get_storage_stats()

        if status == StorageStatus.CRITICAL:
            return False, f"STORAGE_CRITICAL:{used_pct:.1f}% (Preserving emergency metadata buffer)"

        if capture_type in ["video", "heavy_burst"] and status == StorageStatus.BLOCK_HEAVY:
            return False, f"STORAGE_LOW:{used_pct:.1f}% (Blocking large media)"

        return True, "OK"

    def get_timestamped_filepath(self, category: str, extension: str, prefix: str = "") -> str:
        """Generates standardized timestamped filename, e.g. /mission_data/optical/OPT_20260822_143000.jpg"""
        folder = self.dirs.get(category, self.base_dir)
        ts_str = time.strftime("%Y%m%d_%H%M%S")
        clean_prefix = f"{prefix}_" if prefix else ""
        clean_ext = extension.lstrip(".")
        filename = f"{clean_prefix}{ts_str}.{clean_ext}"
        return os.path.join(folder, filename)

    def write_metadata_json(self, media_filepath: str, metadata_dict: Dict[str, Any]) -> str:
        """Writes companion metadata JSON file for an image, video, or data burst."""
        base, _ = os.path.splitext(media_filepath)
        meta_filepath = f"{base}_meta.json"
        metadata_dict["filepath"] = media_filepath
        metadata_dict["saved_timestamp"] = time.time()
        metadata_dict["utc_datetime"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())

        with open(meta_filepath, "w") as f:
            json.dump(metadata_dict, f, indent=2)

        return meta_filepath
