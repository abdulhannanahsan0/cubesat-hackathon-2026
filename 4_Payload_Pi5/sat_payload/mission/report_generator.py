"""
report_generator.py — Automated Mission Summary Report Compiler
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import time
import json
import logging
from typing import Dict, Any, Tuple

from storage.mission_storage import MissionStorage
from storage.manifest_manager import ManifestManager
from comms.protocol_codec import CommandStatus

logger = logging.getLogger("ReportGenerator")


class ReportGenerator:
    def __init__(self, config: Dict[str, Any], storage: MissionStorage, manifest: ManifestManager):
        self.config = config
        self.storage = storage
        self.manifest = manifest

    def generate_mission_report(self, thermal_data: Dict[str, Any] = None, comint_data: Dict[str, Any] = None) -> Tuple[CommandStatus, str]:
        """
        Compiles automated multi-subsystem mission summary report.
        """
        now = time.time()
        utc_str = time.strftime("%Y-%m-%d %H:%M:%S UTC", time.gmtime(now))
        used_pct, free_mb, total_mb, stor_status = self.storage.get_storage_stats()

        report_txt = (
            "======================================================================\n"
            "       RESOLVE SATELLITE PAYLOAD — FLIGHT MISSION REPORT             \n"
            "======================================================================\n"
            f"Generated At:         {utc_str}\n"
            f"Storage Health:       {used_pct}% Used ({free_mb:.1f} MB Free / {total_mb:.1f} MB Total)\n"
            f"Storage State:        {stor_status}\n"
            f"Catalog Files:        {self.manifest.get_summary_string()}\n"
            "----------------------------------------------------------------------\n"
            "1. THERMAL INTELLIGENCE STATUS:\n"
        )

        if thermal_data:
            report_txt += (
                f"   - Max Temp:        {thermal_data.get('max_temp_c', 'N/A')} °C\n"
                f"   - Min Temp:        {thermal_data.get('min_temp_c', 'N/A')} °C\n"
                f"   - Avg Temp:        {thermal_data.get('avg_temp_c', 'N/A')} °C\n"
                f"   - Hotspot Centroid: ({thermal_data.get('hotspot_x', 'N/A')}, {thermal_data.get('hotspot_y', 'N/A')})\n"
                f"   - Threshold Breach:{thermal_data.get('threshold_breached', False)}\n"
            )
        else:
            report_txt += "   - No active thermal survey data attached.\n"

        report_txt += "----------------------------------------------------------------------\n2. COMINT SIGNAL INTELLIGENCE STATUS:\n"
        if comint_data:
            report_txt += (
                f"   - Emitters Found:  {comint_data.get('num_emitters', 0)}\n"
                f"   - Primary Carrier: {comint_data.get('primary_freq_hz', 0) / 1e6:.2f} MHz\n"
                f"   - Modulation:      {comint_data.get('primary_mod', 'N/A')} ({comint_data.get('confidence', 0)}%)\n"
                f"   - Estimated SNR:   {comint_data.get('primary_snr', 0)} dB\n"
            )
        else:
            report_txt += "   - No active RF sweep data attached.\n"

        report_txt += "======================================================================\n"

        filepath = self.storage.get_timestamped_filepath("reports", ".txt", "REPORT")
        try:
            with open(filepath, "w") as f:
                f.write(report_txt)

            entry = self.manifest.register_file(filepath, "reports")
            return CommandStatus.OK, f"REPORT_SAVED:{entry['filename']}"
        except Exception as e:
            logger.error(f"Error saving mission report: {e}")
            return CommandStatus.DEVICE_ERROR, f"REPORT_ERROR:{e}"
