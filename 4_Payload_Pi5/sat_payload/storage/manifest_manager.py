"""
manifest_manager.py — Onboard File Catalog, SHA-256 Hashes & Downlink Manifest
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import os
import json
import time
import hashlib
import logging
import threading
from typing import Dict, Any, List, Optional

logger = logging.getLogger("ManifestManager")


class ManifestManager:
    def __init__(self, base_data_dir: str = "mission_data"):
        self.base_dir = base_data_dir
        self.manifest_file = os.path.join(self.base_dir, "manifest.json")
        self._lock = threading.Lock()
        self._entries: List[Dict[str, Any]] = []
        self._load_manifest()

    def _load_manifest(self):
        """Loads existing manifest from disk or creates empty list."""
        if os.path.exists(self.manifest_file):
            try:
                with open(self.manifest_file, "r") as f:
                    self._entries = json.load(f)
                logger.info(f"Loaded existing manifest with {len(self._entries)} entries.")
            except Exception as e:
                logger.error(f"Error loading manifest.json: {e}. Starting fresh.")
                self._entries = []
        else:
            self._entries = []

    def _save_manifest(self):
        """Persists manifest list to disk atomically."""
        try:
            temp_path = f"{self.manifest_file}.tmp"
            with open(temp_path, "w") as f:
                json.dump(self._entries, f, indent=2)
            os.replace(temp_path, self.manifest_file)
        except Exception as e:
            logger.error(f"Error saving manifest.json: {e}")

    @staticmethod
    def compute_sha256(filepath: str) -> str:
        """Calculates cryptographic SHA-256 hash of a file for download verification."""
        sha256 = hashlib.sha256()
        try:
            with open(filepath, "rb") as f:
                for chunk in iter(lambda: f.read(65536), b""):
                    sha256.update(chunk)
            return sha256.hexdigest()
        except Exception:
            return ""

    def register_file(self, filepath: str, category: str, metadata_path: Optional[str] = None) -> Dict[str, Any]:
        """Registers a newly saved payload file into the manifest."""
        rel_path = os.path.relpath(filepath, self.base_dir) if os.path.isabs(filepath) else filepath
        size_bytes = os.path.getsize(filepath) if os.path.exists(filepath) else 0
        sha256_hash = self.compute_sha256(filepath) if os.path.exists(filepath) else ""

        entry = {
            "id": len(self._entries) + 1,
            "filename": os.path.basename(filepath),
            "rel_path": rel_path.replace("\\", "/"),
            "category": category,
            "size_bytes": size_bytes,
            "size_kb": round(size_bytes / 1024.0, 1),
            "sha256": sha256_hash,
            "timestamp": time.time(),
            "utc_datetime": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "meta_path": os.path.relpath(metadata_path, self.base_dir).replace("\\", "/") if metadata_path else None,
            "downloaded": False
        }

        with self._lock:
            self._entries.append(entry)
            self._save_manifest()

        logger.info(f"Registered in Manifest: [{category}] {entry['filename']} ({entry['size_kb']} KB)")
        return entry

    def get_all_entries(self, category_filter: Optional[str] = None) -> List[Dict[str, Any]]:
        """Returns entries, optionally filtered by category."""
        with self._lock:
            if category_filter and category_filter.upper() != "ALL":
                return [e for e in self._entries if e["category"].lower() == category_filter.lower()]
            return list(self._entries)

    def mark_downloaded(self, file_id: int):
        """Marks a file as downloaded by Ground Station."""
        with self._lock:
            for e in self._entries:
                if e["id"] == file_id:
                    e["downloaded"] = True
                    break
            self._save_manifest()

    def get_summary_string(self) -> str:
        """Returns compact manifest summary for LoRa telemetry."""
        with self._lock:
            total_files = len(self._entries)
            total_kb = sum(e.get("size_kb", 0) for e in self._entries)
            return f"FILES={total_files}|TOTAL_KB={total_kb:.1f}"
