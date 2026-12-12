"""
optical_controller.py — USB Optical Camera Driver, Still Capture & Timed Video Recording
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import os
import time
import logging
import threading
from typing import Dict, Any, Tuple, Optional

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None

from storage.mission_storage import MissionStorage
from storage.manifest_manager import ManifestManager
from comms.protocol_codec import CommandStatus

logger = logging.getLogger("OpticalController")


class OpticalController:
    def __init__(self, config: Dict[str, Any], storage: MissionStorage, manifest: ManifestManager):
        self.config = config
        self.storage = storage
        self.manifest = manifest

        img_cfg = config.get("imaging", {})
        self.device_idx = img_cfg.get("optical_device_index", 0)
        self.default_res = tuple(img_cfg.get("optical_default_res", [1920, 1080]))
        self.video_res = tuple(img_cfg.get("video_default_res", [1280, 720]))
        self.video_fps = img_cfg.get("video_fps", 30)
        self.video_max_dur = img_cfg.get("video_max_duration_sec", 30)

        self._lock = threading.Lock()
        self.last_capture: Tuple[Optional[str], Dict[str, Any]] = (None, {})

    def capture_still(self, params: Dict[str, Any], extra_meta: Optional[Dict[str, Any]] = None) -> Tuple[CommandStatus, str]:
        """
        Captures a still optical photograph, generates companion metadata, and registers in manifest.
        Returns: (CommandStatus, details_string)
        """
        with self._lock:
            # 1. Check storage capacity
            can_capture, reason = self.storage.can_accept_capture("still")
            if not can_capture:
                return CommandStatus.STORAGE_CRITICAL, reason

            filepath = self.storage.get_timestamped_filepath("optical", ".jpg", "OPT")
            img_frame = None

            # 2. Acquire image from hardware or synthetic fallback
            if cv2 is not None:
                cap = None
                try:
                    cap = cv2.VideoCapture(self.device_idx)
                    if cap.isOpened():
                        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.default_res[0])
                        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.default_res[1])

                        # Discard 5 warm-up frames for auto-exposure & white balance.
                        # A camera that opens but never delivers (V4L2 select()
                        # timeout, ~10 s per call) must not cost 60 s: give up on
                        # the first failed grab and fall back to the test pattern.
                        ret, frame = False, None
                        if all(cap.grab() for _ in range(5)):
                            ret, frame = cap.read()
                        if ret and frame is not None:
                            img_frame = frame
                except Exception as e:
                    logger.error(f"Hardware camera capture exception: {e}")
                finally:
                    if cap is not None:
                        cap.release()

            # 3. Synthetic test image if hardware camera is not physically attached
            if img_frame is None:
                logger.warning("No physical optical camera found. Generating synthetic test pattern.")
                if np is not None and cv2 is not None:
                    img_frame = np.zeros((720, 1280, 3), dtype=np.uint8)
                    img_frame[:] = (30, 30, 30)
                    cv2.putText(img_frame, "RESOLVE SAT - OPTICAL TEST PAYLOAD", (50, 200), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 200), 2)
                    cv2.putText(img_frame, f"TIMESTAMP: {time.strftime('%Y-%m-%d %H:%M:%S UTC', time.gmtime())}", (50, 260), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
                else:
                    with open(filepath, "wb") as f:
                        f.write(b"MOCK_OPTICAL_IMAGE_DATA")

            # 4. Save image file
            if img_frame is not None and cv2 is not None:
                cv2.imwrite(filepath, img_frame, [cv2.IMWRITE_JPEG_QUALITY, 92])

            # 5. Generate companion metadata JSON
            metadata = {
                "instrument": "Optical Camera",
                "resolution": list(self.default_res),
                "exposure_mode": params.get("exp", "auto"),
                "iso": params.get("iso", 100),
                "gps": {
                    "lat": float(params.get("lat", 31.5204)),
                    "lon": float(params.get("lon", 74.3587)),
                    "alt_m": float(params.get("alt", 240.0))
                }
            }
            if extra_meta:
                metadata.update(extra_meta)
            if "plan" in params:
                metadata["plan"] = params["plan"]
            metadata["captured_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
            meta_path = self.storage.write_metadata_json(filepath, metadata)
            self.last_capture = (filepath, metadata)

            # 6. Register in manifest
            entry = self.manifest.register_file(filepath, "optical", meta_path)
            return CommandStatus.OK, f"SAVED:{entry['filename']}|SIZE={entry['size_kb']}KB"

    def record_video(self, duration_sec: int, params: Dict[str, Any], stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        """
        Records a bounded video clip in MP4 format.
        Stops on elapsed duration or when stop_event is signaled (Cooperative Preemption).
        """
        with self._lock:
            # 1. Check storage capacity
            can_capture, reason = self.storage.can_accept_capture("video")
            if not can_capture:
                return CommandStatus.STORAGE_CRITICAL, reason

            duration_clamped = min(max(int(duration_sec), 1), self.video_max_dur)
            filepath = self.storage.get_timestamped_filepath("video", ".mp4", "VID")

            if cv2 is None or np is None:
                with open(filepath, "wb") as f:
                    f.write(b"MOCK_MP4_VIDEO_STREAM")
                entry = self.manifest.register_file(filepath, "video")
                return CommandStatus.OK, f"SAVED:{entry['filename']}|SIZE={entry['size_kb']}KB|SYNTHETIC"

            cap = None
            writer = None
            frames_recorded = 0

            try:
                cap = cv2.VideoCapture(self.device_idx)
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.video_res[0])
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.video_res[1])

                fourcc = cv2.VideoWriter_fourcc(*'mp4v')
                writer = cv2.VideoWriter(filepath, fourcc, self.video_fps, self.video_res)

                start_time = time.time()
                frame_interval = 1.0 / self.video_fps

                logger.info(f"Started video recording: {duration_clamped}s target -> {filepath}")

                while (time.time() - start_time) < duration_clamped and not stop_event.is_set():
                    loop_start = time.time()
                    ret, frame = cap.read()

                    if not ret or frame is None:
                        # Synthetic test frame if no camera feed
                        frame = np.zeros((self.video_res[1], self.video_res[0], 3), dtype=np.uint8)
                        cv2.putText(frame, f"REC: {time.time() - start_time:.1f}s / {duration_clamped}s", (50, 100), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)

                    writer.write(frame)
                    frames_recorded += 1

                    elapsed_loop = time.time() - loop_start
                    sleep_time = frame_interval - elapsed_loop
                    if sleep_time > 0:
                        time.sleep(sleep_time)

            except Exception as e:
                logger.error(f"Error during video recording: {e}")
                return CommandStatus.DEVICE_ERROR, f"VIDEO_ERROR:{str(e)[:40]}"
            finally:
                if writer is not None:
                    writer.release()
                if cap is not None:
                    cap.release()

            meta = {
                "instrument": "Optical Camera",
                "type": "video_clip",
                "duration_sec": round(frames_recorded / float(self.video_fps), 1),
                "frames_count": frames_recorded,
                "resolution": list(self.video_res),
                "fps": self.video_fps
            }
            meta_path = self.storage.write_metadata_json(filepath, meta)
            entry = self.manifest.register_file(filepath, "video", meta_path)

            return CommandStatus.OK, f"SAVED:{entry['filename']}|SIZE={entry['size_kb']}KB|DUR={meta['duration_sec']}s"
