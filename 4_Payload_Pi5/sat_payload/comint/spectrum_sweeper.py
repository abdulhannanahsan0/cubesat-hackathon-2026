"""
spectrum_sweeper.py — Stepped Wideband RF Spectrum Sweeper & Consolidated Scan Logger
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import time
import logging
import threading
from typing import Dict, Any, Tuple, List, Optional

from storage.mission_storage import MissionStorage
from storage.manifest_manager import ManifestManager
from comint.comint_controller import COMINTController
from comint.signal_detector import SignalDetector
from comint.amc_classifier import AMCClassifier
from comms.protocol_codec import CommandStatus

logger = logging.getLogger("SpectrumSweeper")


class SpectrumSweeper:
    def __init__(self, config: Dict[str, Any], storage: MissionStorage, manifest: ManifestManager,
                 sdr: COMINTController, detector: SignalDetector, classifier: AMCClassifier):
        self.config = config
        self.storage = storage
        self.manifest = manifest
        self.sdr = sdr
        self.detector = detector
        self.classifier = classifier

        comint_cfg = config.get("comint", {})
        self.overlap_fraction = comint_cfg.get("sweep_overlap_fraction", 0.25)
        self.default_bw = comint_cfg.get("rx_bandwidth_hz", 20000000)
        self._lock = threading.Lock()

    def run_sweep(self, start_hz: float, stop_hz: float, step_hz: Optional[float] = None,
                  stop_event: Optional[threading.Event] = None) -> Tuple[CommandStatus, str]:
        """
        Executes stepped frequency sweep across specified RF spectrum range.
        Consolidates detected peaks, modulation classification, and saves results to CSV.
        """
        with self._lock:
            can_capture, reason = self.storage.can_accept_capture("sweep")
            if not can_capture:
                return CommandStatus.STORAGE_CRITICAL, reason

            effective_step = step_hz if step_hz and step_hz > 0 else (self.default_bw * (1.0 - self.overlap_fraction))
            effective_step = max(effective_step, 1000000.0)  # Min 1 MHz step

            current_freq = float(start_hz)
            detected_signals: List[Dict[str, Any]] = []

            filepath = self.storage.get_timestamped_filepath("sweeps", ".csv", "SWEEP")
            logger.info(f"Starting Stepped Spectrum Sweep: {start_hz / 1e6:.1f} MHz -> {stop_hz / 1e6:.1f} MHz (Step: {effective_step / 1e6:.1f} MHz)")

            # Initialize sweep CSV file
            try:
                with open(filepath, "w") as f:
                    f.write("timestamp,center_freq_hz,detected_freq_hz,rel_power_db,snr_db,bw_khz,modulation,confidence_pct\n")
            except Exception as e:
                return CommandStatus.DEVICE_ERROR, f"CSV_CREATE_ERROR:{e}"

            self.sdr.open_device(center_freq_hz=int(start_hz))

            try:
                while current_freq <= stop_hz:
                    if stop_event and stop_event.is_set():
                        logger.warning("Spectrum sweep canceled cooperatively via stop_event.")
                        break

                    # 1. Tune center frequency
                    self.sdr.tune_frequency(int(current_freq))

                    # 2. Acquire IQ samples
                    samples = self.sdr.acquire_samples(8192)

                    # 3. Detect candidate signals
                    candidates = self.detector.detect_signals(samples, current_freq, self.sdr.default_sample_rate)

                    # 4. Classify each detected candidate
                    now_ts = time.time()
                    for cand in candidates:
                        mod_name, conf = self.classifier.classify_signal(samples, cand["snr_db"])
                        cand["modulation"] = mod_name
                        cand["confidence"] = conf
                        detected_signals.append(cand)

                        # Append to CSV
                        with open(filepath, "a") as f:
                            f.write(f"{now_ts:.2f},{current_freq:.0f},{cand['freq_hz']:.0f},{cand['rel_power_db']:.1f},{cand['snr_db']:.1f},{cand['bw_khz']:.1f},{mod_name},{conf:.1f}\n")

                        logger.info(f"Sweep Found Signal @ {cand['freq_hz'] / 1e6:.2f} MHz: {mod_name} ({conf}%), SNR={cand['snr_db']} dB")

                    current_freq += effective_step

            finally:
                self.sdr.close_device()

            # Register in manifest
            entry = self.manifest.register_file(filepath, "sweeps")
            summary_msg = f"FOUND={len(detected_signals)}_SIGNALS|SAVED:{entry['filename']}|SIZE={entry['size_kb']}KB"
            return CommandStatus.OK, summary_msg
