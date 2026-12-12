"""
sequence_executor.py — Autonomous Multi-Payload Mission Sequence Execution Engine
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import os
import json
import time
import logging
import threading
from typing import Dict, Any, Tuple, Optional

from storage.mission_storage import MissionStorage
from storage.manifest_manager import ManifestManager
from imaging.optical_controller import OpticalController
from imaging.thermal_controller import ThermalController
from imaging.fusion_visualizer import FusionVisualizer
from comint.spectrum_sweeper import SpectrumSweeper
from comms.protocol_codec import CommandStatus

logger = logging.getLogger("SequenceExecutor")


class SequenceExecutor:
    def __init__(self, config: Dict[str, Any], storage: MissionStorage, manifest: ManifestManager,
                 optical: OpticalController, thermal: ThermalController, fusion: FusionVisualizer,
                 sweeper: SpectrumSweeper, sequences_path: str = "config/mission_sequences.json"):
        self.config = config
        self.storage = storage
        self.manifest = manifest
        self.optical = optical
        self.thermal = thermal
        self.fusion = fusion
        self.sweeper = sweeper
        self.sequences_path = sequences_path

        self._sequences: Dict[str, Any] = {}
        self._lock = threading.Lock()
        self._load_sequences()

    def _load_sequences(self):
        """Loads pre-programmed multi-payload sequence dictionary from JSON."""
        if os.path.exists(self.sequences_path):
            try:
                with open(self.sequences_path, "r") as f:
                    self._sequences = json.load(f)
                logger.info(f"Loaded {len(self._sequences)} mission sequences from '{self.sequences_path}'.")
            except Exception as e:
                logger.error(f"Error loading mission sequences '{self.sequences_path}': {e}")

    def run_sequence(self, seq_name: str, stop_event: Optional[threading.Event] = None) -> Tuple[CommandStatus, str]:
        """
        Executes a pre-programmed autonomous multi-payload plan step-by-step.
        """
        with self._lock:
            seq_info = self._sequences.get(seq_name.upper())
            if not seq_info:
                return CommandStatus.INVALID_PARAM, f"UNKNOWN_SEQUENCE:{seq_name}"

            steps = seq_info.get("steps", [])
            logger.info(f"Starting Autonomous Mission Sequence '{seq_name}' ({len(steps)} steps)...")

            executed_steps = 0
            start_time = time.time()

            for step in steps:
                if stop_event and stop_event.is_set():
                    logger.warning(f"Mission sequence '{seq_name}' aborted at step {executed_steps + 1}.")
                    break

                action = step.get("action", "").upper()
                params = step.get("params", {})
                logger.info(f"Executing Sequence Step {step.get('step_num', executed_steps + 1)}: {action}")

                status = CommandStatus.OK
                details = ""

                if action == "CAPTURE_OPTICAL":
                    status, details = self.optical.capture_still(params)
                elif action == "CAPTURE_THERMAL":
                    status, details = self.thermal.capture_thermal()
                elif action == "CAPTURE_FUSION":
                    status, details = self.fusion.capture_fusion()
                elif action == "START_SPECTRUM_SWEEP":
                    start_hz = float(params.get("start_hz", 100000000))
                    stop_hz = float(params.get("stop_hz", 500000000))
                    step_hz = float(params.get("step_hz", 20000000))
                    status, details = self.sweeper.run_sweep(start_hz, stop_hz, step_hz, stop_event)

                if status != CommandStatus.OK:
                    logger.error(f"Sequence step '{action}' failed: {details}")
                    return status, f"FAILED_AT_STEP_{action}:{details}"

                executed_steps += 1
                time.sleep(0.5)

            elapsed = round(time.time() - start_time, 1)
            summary = f"SEQ_{seq_name}_COMPLETED|STEPS={executed_steps}/{len(steps)}|DUR={elapsed}s"
            return CommandStatus.OK, summary
