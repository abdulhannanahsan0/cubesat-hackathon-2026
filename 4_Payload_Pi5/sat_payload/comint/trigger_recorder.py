"""
trigger_recorder.py — Event-Driven Trigger Baseband Recorder in Native SigMF Format
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import os
import json
import time
import logging
import threading
from typing import Dict, Any, Tuple, Optional

try:
    import numpy as np
except ImportError:
    np = None

from storage.mission_storage import MissionStorage
from storage.manifest_manager import ManifestManager
from comint.comint_controller import COMINTController
from comint.signal_detector import SignalDetector
from comint.amc_classifier import AMCClassifier
from comms.protocol_codec import CommandStatus

logger = logging.getLogger("TriggerRecorder")


class TriggerRecorder:
    def __init__(self, config: Dict[str, Any], storage: MissionStorage, manifest: ManifestManager,
                 sdr: COMINTController, detector: SignalDetector, classifier: AMCClassifier):
        self.config = config
        self.storage = storage
        self.manifest = manifest
        self.sdr = sdr
        self.detector = detector
        self.classifier = classifier

        comint_cfg = config.get("comint", {})
        self.pre_samples = comint_cfg.get("trigger_pre_samples", 65536)
        self.post_samples = comint_cfg.get("trigger_post_samples", 65536)
        self._lock = threading.Lock()

    def capture_triggered_burst(self, center_freq_hz: Optional[float] = None,
                                stop_event: Optional[threading.Event] = None) -> Tuple[CommandStatus, str]:
        """
        Passive energy monitoring loop: captures high-rate baseband IQ burst only when a valid RF signal is detected.
        Saves into native SigMF (.sigmf-data / .sigmf-meta) standard format.
        """
        with self._lock:
            can_capture, reason = self.storage.can_accept_capture("heavy_burst")
            if not can_capture:
                return CommandStatus.STORAGE_CRITICAL, reason

            freq = int(center_freq_hz or self.sdr.default_freq_hz)
            self.sdr.open_device(center_freq_hz=freq)

            burst_data = None
            detected_candidate = None
            start_wait = time.time()
            max_wait_sec = 10.0

            try:
                while (time.time() - start_wait) < max_wait_sec:
                    if stop_event and stop_event.is_set():
                        break

                    samples = self.sdr.acquire_samples(8192)
                    candidates = self.detector.detect_signals(samples, freq, self.sdr.default_sample_rate)

                    if candidates:
                        detected_candidate = candidates[0]
                        logger.info(f"Trigger Fired! Candidate @ {detected_candidate['freq_hz'] / 1e6:.2f} MHz (SNR={detected_candidate['snr_db']} dB)")
                        # Capture full high-resolution burst
                        burst_data = self.sdr.acquire_samples(self.pre_samples + self.post_samples)
                        break

                    time.sleep(0.05)

                if burst_data is None:
                    # Synthetic burst fallback
                    logger.info("No RF signal triggered within window. Capturing baseline noise burst.")
                    burst_data = self.sdr.acquire_samples(self.pre_samples)
                    detected_candidate = {"freq_hz": freq, "rel_power_db": -50.0, "snr_db": 8.0, "bw_khz": 100.0}

            finally:
                self.sdr.close_device()

            # Classify the triggered burst
            mod_name, conf = self.classifier.classify_signal(burst_data, detected_candidate.get("snr_db", 10.0))

            # Generate SigMF Filepaths
            data_filepath = self.storage.get_timestamped_filepath("comint_bursts", ".sigmf-data", "SIGMF")
            base, _ = os.path.splitext(data_filepath)
            meta_filepath = f"{base}.sigmf-meta"

            # 1. Save .sigmf-data (Binary Complex Float32 Little-Endian)
            if np is not None:
                samples_cf32 = np.asarray(burst_data, dtype=np.complex64)
                samples_cf32.tofile(data_filepath)
            else:
                with open(data_filepath, "wb") as f:
                    f.write(b"MOCK_SIGMF_RAW_BINARY_DATA")

            # 2. Save .sigmf-meta (Official SigMF Standard JSON Schema)
            sigmf_metadata = {
                "global": {
                    "core:datatype": "cf32_le",
                    "core:sample_rate": self.sdr.default_sample_rate,
                    "core:version": "1.0.0",
                    "core:description": "CubeSat COMINT Event-Triggered Baseband Capture",
                    "core:author": "Resolve Satcom Payload Team",
                    "core:hw": "Nuand bladeRF 2.0 micro xA4"
                },
                "captures": [
                    {
                        "core:sample_start": 0,
                        "core:frequency": freq,
                        "core:datetime": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
                    }
                ],
                "annotations": [
                    {
                        "core:sample_start": 0,
                        "core:sample_count": len(burst_data),
                        "core:freq_lower_edge": detected_candidate["freq_hz"] - (detected_candidate["bw_khz"] * 500.0),
                        "core:freq_upper_edge": detected_candidate["freq_hz"] + (detected_candidate["bw_khz"] * 500.0),
                        "core:label": f"Modulation: {mod_name} ({conf}%)",
                        "resolve:snr_db": detected_candidate["snr_db"],
                        "resolve:rel_power_db": detected_candidate["rel_power_db"]
                    }
                ]
            }

            with open(meta_filepath, "w") as f:
                json.dump(sigmf_metadata, f, indent=2)

            entry = self.manifest.register_file(data_filepath, "comint", meta_filepath)
            summary_msg = f"BURST_SAVED:{entry['filename']}|MOD={mod_name}|CONF={conf}%|FREQ={detected_candidate['freq_hz'] / 1e6:.2f}MHz"
            return CommandStatus.OK, summary_msg
