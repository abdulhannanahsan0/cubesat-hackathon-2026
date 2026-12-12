"""
main_payload_service.py — Master Satellite Payload Computer System Daemon
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import os
import sys
import json
import time
import signal
import logging
import threading
from typing import Dict, Any, Tuple

from comms.protocol_codec import (
    CommandRequest, CommandAck, CommandStatus, ExecutionState,
    SystemState, PayloadActivity, TelemetryPacket, ThermalAlertPacket, ComintResultPacket,
    MODULATION_NAME_TO_ID
)
from comms.uart_interface import UARTInterface
from core.state_machine import PayloadStateMachine
from core.power_manager import PowerManager
from core.watchdog_manager import WatchdogManager
from core.telemetry_engine import TelemetryEngine
from core.command_manager import CommandManager
from storage.mission_storage import MissionStorage
from storage.manifest_manager import ManifestManager
from imaging.optical_controller import OpticalController
from imaging.thermal_controller import ThermalController
from imaging.fusion_visualizer import FusionVisualizer
from comint.comint_controller import COMINTController
from comint.signal_detector import SignalDetector
from comint.amc_classifier import AMCClassifier
from comint.spectrum_sweeper import SpectrumSweeper
from comint.trigger_recorder import TriggerRecorder
from downlink.wifi_server import WiFiDownlinkServer
from downlink.channel_negotiator import ChannelNegotiator, KIND_FILE, KIND_VIDEO
from downlink.ground_push import push_file
from imaging.video_streamer import VideoStreamer
from imaging.object_detector import ObjectDetector
from mission.sequence_executor import SequenceExecutor
from mission.report_generator import ReportGenerator

# Configure Logging
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] [%(name)s]: %(message)s",
    handlers=[
        logging.StreamHandler(sys.stdout)
    ]
)
logger = logging.getLogger("MainDaemon")


class SatellitePayloadService:
    def __init__(self, config_path: str = "config/payload_config.json"):
        self.config_path = config_path
        self.config = self._load_config()
        self._running = False

        logger.info("================================================================")
        logger.info("  🛰️ INITIALIZING RESOLVE SATELLITE PAYLOAD DAEMON (PI 5)")
        logger.info("================================================================")

        # 1. Initialize Storage & Manifest
        self.storage = MissionStorage(self.config)
        self.manifest = ManifestManager(self.config.get("system", {}).get("base_data_dir", "mission_data"))

        # 2. Initialize Core Subsystems
        self.state_machine = PayloadStateMachine()
        self.power_mgr = PowerManager(self.config)
        self.watchdog_mgr = WatchdogManager(self.config)
        self.uart = UARTInterface(self.config.get("uart", {}))
        self.telemetry = TelemetryEngine(self.config, self.uart, self.state_machine, self.power_mgr)
        self.cmd_mgr = CommandManager(self.config, self.uart, self.state_machine, self.watchdog_mgr)

        # 3. Initialize Imaging Subsystem
        self.optical = OpticalController(self.config, self.storage, self.manifest)
        self.thermal = ThermalController(self.config, self.storage, self.manifest)
        self.fusion = FusionVisualizer(self.config, self.storage, self.manifest, self.optical, self.thermal)

        # 4. Initialize COMINT Subsystem
        self.sdr = COMINTController(self.config)
        self.detector = SignalDetector(self.config)
        self.amc = AMCClassifier(self.config)
        self.sweeper = SpectrumSweeper(self.config, self.storage, self.manifest, self.sdr, self.detector, self.amc)
        self.trigger_rec = TriggerRecorder(self.config, self.storage, self.manifest, self.sdr, self.detector, self.amc)

        # 5. Initialize Downlink & Mission Subsystems
        self.wifi_server = WiFiDownlinkServer(self.config, self.manifest)
        # Task 3 payload chain: channel hand-over with the OBC, push + live video
        self.channel = ChannelNegotiator(self.config, self.uart)
        self.streamer = VideoStreamer(self.config)
        self.detector = ObjectDetector(self.config)            # Task 11 onboard inference
        self.channel.add_adcs_listener(self.streamer.update_adcs)
        self.ground_url = self.config.get("downlink", {}).get("ground_url", "")
        self.seq_executor = SequenceExecutor(self.config, self.storage, self.manifest, self.optical, self.thermal, self.fusion, self.sweeper)
        self.report_gen = ReportGenerator(self.config, self.storage, self.manifest)

        # 6. Wire Event Callbacks
        self.thermal.on_threshold_alert = self.telemetry.emit_thermal_alert
        self.power_mgr.on_thermal_critical = self._handle_cpu_thermal_critical
        self.power_mgr.on_inactivity_idle = self._handle_inactivity_idle

        # 7. Register All Command Handlers
        self._register_all_commands()

    def _load_config(self) -> Dict[str, Any]:
        """Loads master JSON configuration file."""
        if os.path.exists(self.config_path):
            try:
                with open(self.config_path, "r") as f:
                    return json.load(f)
            except Exception as e:
                logger.error(f"Error loading {self.config_path}: {e}")
        return {}

    def _register_all_commands(self):
        """Registers handlers for all 18 telecommands."""
        # 1. GET_STATUS
        self.cmd_mgr.register_handler("GET_STATUS", self._cmd_get_status)
        # 2. CAPTURE_OPTICAL
        self.cmd_mgr.register_handler("CAPTURE_OPTICAL", self._cmd_capture_optical)
        # 3. RECORD_VIDEO
        self.cmd_mgr.register_handler("RECORD_VIDEO", self._cmd_record_video)
        # 4. CAPTURE_THERMAL
        self.cmd_mgr.register_handler("CAPTURE_THERMAL", self._cmd_capture_thermal)
        # 5. START_COMINT
        self.cmd_mgr.register_handler("START_COMINT", self._cmd_start_comint)
        # 6. STOP_COMINT
        self.cmd_mgr.register_handler("STOP_COMINT", self._cmd_stop_comint)
        # 7. REQUEST_DATA_SVC
        self.cmd_mgr.register_handler("REQUEST_DATA_SVC", self._cmd_request_data_svc)
        # 8. ENTER_SAFE_MODE
        self.cmd_mgr.register_handler("ENTER_SAFE_MODE", self._cmd_enter_safe_mode)
        # 9. EXIT_SAFE_MODE
        self.cmd_mgr.register_handler("EXIT_SAFE_MODE", self._cmd_exit_safe_mode)
        # 10. SET_TEMP_THRESH
        self.cmd_mgr.register_handler("SET_TEMP_THRESH", self._cmd_set_temp_thresh)
        # 11. START_THERM_MON
        self.cmd_mgr.register_handler("START_THERM_MON", self._cmd_start_therm_mon)
        # 12. STOP_THERM_MON
        self.cmd_mgr.register_handler("STOP_THERM_MON", self._cmd_stop_therm_mon)
        # 13. START_SPECTRUM_SWEEP
        self.cmd_mgr.register_handler("START_SPECTRUM_SWEEP", self._cmd_start_spectrum_sweep)
        # 14. START_TRIGGER_REC
        self.cmd_mgr.register_handler("START_TRIGGER_REC", self._cmd_start_trigger_rec)
        # 15. CAPTURE_FUSION
        self.cmd_mgr.register_handler("CAPTURE_FUSION", self._cmd_capture_fusion)
        # 16. RUN_MISSION_SEQ
        self.cmd_mgr.register_handler("RUN_MISSION_SEQ", self._cmd_run_mission_seq)
        # 17. ABORT_MISSION
        self.cmd_mgr.register_handler("ABORT_MISSION", self._cmd_abort_mission)
        # 18. GET_MANIFEST
        self.cmd_mgr.register_handler("GET_MANIFEST", self._cmd_get_manifest)
        # 19. SHUTDOWN (OBC Graceful Halt Command)
        self.cmd_mgr.register_handler("SHUTDOWN", self._cmd_shutdown)
        # 20. STREAM_VIDEO (Task 3: live video to ground under an OBC channel grant)
        self.cmd_mgr.register_handler("STREAM_VIDEO", self._cmd_stream_video)

    # --- COMMAND HANDLERS IMPLEMENTATION ---

    def _cmd_get_status(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        pkt = self.telemetry.sample_telemetry()
        details = (
            f"STATE={pkt.system_state.name}|ACT={pkt.payload_activity.name}|"
            f"TEMP={pkt.cpu_temp}C|RAM={pkt.ram_used_pct}%|STOR={pkt.storage_used_pct}%|UPTIME={pkt.uptime_sec}s"
        )
        return CommandStatus.OK, details

    def _cmd_capture_optical(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        self.power_mgr.record_activity()
        self.state_machine.set_payload_activity(PayloadActivity.OPTICAL_STILL, "Optical Capture")
        adcs = parse_adcs_params(cmd.params)
        try:
            # Steps 2-3: capture and store on the Pi's own card, ADCS attached.
            status, details = self.optical.capture_still(cmd.params, extra_meta={"adcs": adcs} if adcs else None)
        finally:
            self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Capture Finished")
        if status != CommandStatus.OK or str(cmd.params.get("downlink", "0")) != "1":
            return status, details
        # Steps 4-6: negotiate the channel, push to ground, hand it back.
        path, meta = self.optical.last_capture
        path, meta, details = self._maybe_detect(path, meta, details, cmd.params)
        return self._downlink_product(path, meta, details)

    def _maybe_detect(self, path, meta, details, params):
        """Task 11: run the vehicle detector on the stored image; the annotated copy
        (boxes drawn) becomes the downlinked product, the original stays onboard."""
        want = str(params.get("detect", "1" if self.detector.on_capture else "0")) == "1"
        if not (want and self.detector.available):
            return path, meta, details
        annotated, summary = self.detector.run(path)
        meta = dict(meta, detection=summary)
        try:
            self.storage.write_metadata_json(path, meta)
        except Exception as e:
            logger.warning(f"could not update metadata with detections: {e}")
        details += f"|VEHICLES={summary.get('count', 0)}"
        # The original frame is downlinked (boxes + timings in the metadata) so the ground can show the
        # Pi's result and re-run the detector on the same pixels; the annotated copy stays onboard.
        meta["detection"]["annotated_onboard"] = os.path.basename(annotated) if annotated else None
        return path, meta, details

    def _wants_downlink(self, cmd: CommandRequest) -> bool:
        """Thermal and fusion products go to ground unless the TC says downlink=0."""
        return bool(self.ground_url) and str(cmd.params.get("downlink", "1")) == "1"

    def _downlink_products(self, paths, meta: Dict[str, Any], details: str) -> Tuple[CommandStatus, str]:
        """Several files under one channel grant (a raw RGB + thermal pair must arrive together)."""
        size = sum(os.path.getsize(p) for p in paths)
        grant = self.channel.request(KIND_FILE, size, max(3, int(size / (300 * 1024)) + 3 * len(paths)))
        if not grant.granted:
            return CommandStatus.BUSY_CONFLICT, f"{details}|STORED_ONBOARD|NO_CHANNEL_GRANT"
        self.state_machine.set_payload_activity(PayloadActivity.DOWNLINK_ACTIVE, "Pushing product to ground")
        ok, sent, msgs = True, 0, []
        try:
            for p in paths:
                m = dict(meta, channel_policy=grant.policy, part=os.path.basename(p), parts=[os.path.basename(x) for x in paths])
                o, n, msg = push_file(self.ground_url, p, m, deadline=grant.deadline)
                ok, sent = ok and o, sent + n
                msgs.append(msg)
        finally:
            self.channel.release(0 if ok else 1, sent)
            self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Downlink Finished")
        return (CommandStatus.OK if ok else CommandStatus.DEVICE_ERROR), f"{details}|{'+'.join(msgs)}"

    def _downlink_product(self, path: str, meta: Dict[str, Any], details: str) -> Tuple[CommandStatus, str]:
        size = os.path.getsize(path)
        est_s = max(3, int(size / (300 * 1024)) + 3)      # ~300 KiB/s worst-case Wi-Fi
        grant = self.channel.request(KIND_FILE, size, est_s)
        if not grant.granted:
            return CommandStatus.BUSY_CONFLICT, f"{details}|STORED_ONBOARD|NO_CHANNEL_GRANT"
        self.state_machine.set_payload_activity(PayloadActivity.DOWNLINK_ACTIVE, "Pushing product to ground")
        ok, sent, msg = False, 0, "NOT_SENT"
        try:
            meta = dict(meta, channel_policy=grant.policy, plan=meta.get("plan"))
            ok, sent, msg = push_file(self.ground_url, path, meta, deadline=grant.deadline)
        finally:
            self.channel.release(0 if ok else 1, sent)
            self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Downlink Finished")
        return (CommandStatus.OK if ok else CommandStatus.DEVICE_ERROR), f"{details}|{msg}"

    def _cmd_stream_video(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        """Task 3 video: live MJPEG to ground while recording to the Pi's card."""
        self.power_mgr.record_activity()
        dur = min(max(int(float(cmd.params.get("dur", 10))), 1), 120)
        adcs = parse_adcs_params(cmd.params)
        if adcs:
            self.channel.seed_adcs(adcs)
            self.streamer.update_adcs(adcs)
        can, reason = self.storage.can_accept_capture("video")
        if not can:
            return CommandStatus.STORAGE_CRITICAL, reason
        grant = self.channel.request(KIND_VIDEO, dur * 150 * 1024, dur + 5)
        if not grant.granted:
            return CommandStatus.BUSY_CONFLICT, "NO_CHANNEL_GRANT"
        path = self.storage.get_timestamped_filepath("video", ".mp4", "LIVE")
        self.state_machine.set_payload_activity(PayloadActivity.VIDEO_STREAMING, f"Live video {dur}s")
        stats: Dict[str, Any] = {}
        pushed, push_bytes, push_msg = False, 0, "NOT_PUSHED"
        try:
            stats = self.streamer.run(dur, path, stop_event, deadline=grant.deadline)
            if stats.get("ok"):
                meta = {"instrument": "Optical Camera (live stream)", "plan": cmd.params.get("plan"),
                        "adcs_at_start": adcs, "stream": stats, "channel_policy": grant.policy,
                        "captured_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
                meta_path = self.storage.write_metadata_json(path, meta)
                entry = self.manifest.register_file(path, "video", meta_path)
                # Still holding the grant: hand the ground a replayable copy.
                pushed, push_bytes, push_msg = push_file(self.ground_url, path, meta, deadline=grant.deadline)
        finally:
            ok = bool(stats.get("ok"))
            self.channel.release(0 if ok else 1, stats.get("bytes_sent", 0) + push_bytes)
            self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Live video finished")
        if not stats.get("ok"):
            return CommandStatus.DEVICE_ERROR, f"STREAM_FAILED:{stats.get('error', '')}"
        return CommandStatus.OK, (f"STREAMED:{stats['frames']}f@{stats['fps']}fps|"
                                  f"{stats['bytes_sent'] // 1024}KB|SAVED:{entry['filename']}|"
                                  f"{'CLIP_PUSHED' if pushed else push_msg}")

    def _cmd_record_video(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        self.power_mgr.record_activity()
        duration = int(cmd.params.get("dur", cmd.params.get("duration", 10)))
        self.state_machine.set_payload_activity(PayloadActivity.OPTICAL_VIDEO, f"Video Recording ({duration}s)")
        try:
            status, details = self.optical.record_video(duration, cmd.params, stop_event)
            return status, details
        finally:
            self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Video Finished")

    def _cmd_capture_thermal(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        self.power_mgr.record_activity()
        self.state_machine.set_payload_activity(PayloadActivity.THERMAL_POLL, "Thermal Capture")
        try:
            status, details = self.thermal.capture_thermal()
        finally:
            self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Thermal Finished")
        # The raw 24x32 frame goes to ground, where Task 12 runs again on the downlinked data.
        if status != CommandStatus.OK or not self._wants_downlink(cmd):
            return status, details
        npy_path, _, meta = self.thermal.last_capture
        return self._downlink_products([npy_path], dict(meta, product="thermal_raw"), details)

    def _cmd_start_comint(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        self.power_mgr.record_activity()
        freq = float(cmd.params.get("freq", 2437000000))
        self.state_machine.set_payload_activity(PayloadActivity.COMINT_SINGLE_LOCK, f"Lock @ {freq/1e6:.1f}MHz")
        try:
            self.sdr.open_device(center_freq_hz=int(freq), dual_channel=True)
            rx_2ch = self.sdr.acquire_coherent_dual_channel(4096 * 64)
            doa_res = self.doa.process_raw_2channel(rx_2ch, freq)

            # Signal Detection & AMC on primary channel
            samples_ch1 = rx_2ch[0][:8192] if hasattr(rx_2ch, 'shape') and rx_2ch.ndim == 2 else rx_2ch[:8192]
            candidates = self.detector.detect_signals(samples_ch1, freq, 2000000)
            cand = candidates[0] if candidates else {"freq_hz": freq, "rel_power_db": -45.0, "snr_db": doa_res.get("snr_db", 12.0), "bw_khz": 200.0}
            mod_name, conf = self.amc.classify_signal(samples_ch1, cand["snr_db"])
            mod_id = MODULATION_NAME_TO_ID.get(mod_name, 4)

            # Live LoRa COMINT Packet (15-Byte TM_COMINT)
            comint_pkt = ComintResultPacket(
                carrier_khz=int(freq / 1e3),
                rel_power_db=float(cand.get("rel_power_db", -45.0)),
                est_snr_db=float(cand.get("snr_db", 12.0)),
                est_bw_khz=int(cand.get("bw_khz", 200.0)),
                mod_class_id=mod_id,
                confidence_pct=int(conf),
                doa_bearing_deg=doa_res.get("theta_deg") if doa_res.get("valid") else None,
                doa_valid=bool(doa_res.get("valid", False))
            )
            self.telemetry.emit_comint_result(comint_pkt, cmd.seq_num)

            doa_str = f"DOA={doa_res['theta_deg']:.1f}deg" if doa_res.get("valid") else "DOA=NO_LOCK"
            return CommandStatus.OK, f"MOD={mod_name}(ID:{mod_id})|CONF={conf}%|FREQ={freq/1e6:.2f}MHz|SNR={cand['snr_db']:.1f}dB|{doa_str}"
        finally:
            self.sdr.close_device()
            self.state_machine.set_payload_activity(PayloadActivity.IDLE, "COMINT Finished")

    def _cmd_stop_comint(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        self.sdr.close_device()
        self.state_machine.set_payload_activity(PayloadActivity.IDLE, "COMINT Stopped")
        return CommandStatus.OK, "COMINT_STOPPED"

    def _cmd_request_data_svc(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        self.power_mgr.record_activity()
        self.state_machine.set_payload_activity(PayloadActivity.DOWNLINK_ACTIVE, "Wi-Fi Downlink Active")
        status, details = self.wifi_server.start_server()
        return status, details

    def _cmd_enter_safe_mode(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        logger.warning("Entering Spacecraft SAFE_MODE...")
        self.thermal.stop_monitoring()
        self.sdr.close_device()
        self.wifi_server.stop_server()
        if self.state_machine.system_state == SystemState.SAFE_MODE:
            return CommandStatus.OK, "ALREADY_IN_SAFE_MODE"
        self.state_machine.transition_system_state(SystemState.SAFE_MODE, "Commanded Safe Mode")
        return CommandStatus.OK, "SAFE_MODE_ENGAGED"

    def _cmd_exit_safe_mode(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        self.state_machine.transition_system_state(SystemState.NORMAL, "Commanded Exit Safe Mode")
        return CommandStatus.OK, "NORMAL_STATE_RESTORED"

    def _cmd_shutdown(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        logger.warning("SPACECRAFT COMMAND: SHUTDOWN RECEIVED. Halting payload gracefully...")
        threading.Thread(target=self._graceful_halt_sequence, daemon=True).start()
        return CommandStatus.OK, "SHUTDOWN_INITIATED"

    def _graceful_halt_sequence(self):
        time.sleep(0.5)
        self.stop()
        try:
            import os
            os.sync()
        except Exception:
            pass
        logger.info("Payload Computer halted. Safe for OBC to disconnect power rail.")

    def _cmd_set_temp_thresh(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        thresh = float(cmd.params.get("threshold_c", cmd.params.get("thresh", 45.0)))
        self.thermal.set_threshold(thresh)
        return CommandStatus.OK, f"THRESHOLD_SET:{thresh}C"

    def _cmd_start_therm_mon(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        interval = float(cmd.params.get("interval", 5.0))
        self.state_machine.set_payload_activity(PayloadActivity.THERMAL_MONITOR, "Continuous Thermal Monitor")
        status, details = self.thermal.start_monitoring(interval_sec=interval, stop_event=stop_event)
        return status, details

    def _cmd_stop_therm_mon(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        status, details = self.thermal.stop_monitoring()
        self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Thermal Monitor Stopped")
        return status, details

    def _cmd_start_spectrum_sweep(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        self.power_mgr.record_activity()
        start_hz = float(cmd.params.get("start_hz", 100000000))
        stop_hz = float(cmd.params.get("stop_hz", 500000000))
        step_hz = float(cmd.params.get("step_hz", 20000000))
        self.state_machine.set_payload_activity(PayloadActivity.COMINT_SWEEP, "Spectrum Sweep")
        try:
            status, details = self.sweeper.run_sweep(start_hz, stop_hz, step_hz, stop_event)
            return status, details
        finally:
            self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Sweep Finished")

    def _cmd_start_trigger_rec(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        self.power_mgr.record_activity()
        freq = float(cmd.params.get("freq", 2400000000))
        self.state_machine.set_payload_activity(PayloadActivity.COMINT_TRIGGER, "SigMF Burst Trigger")
        try:
            status, details = self.trigger_rec.capture_triggered_burst(freq, stop_event)
            return status, details
        finally:
            self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Trigger Finished")

    def _cmd_capture_fusion(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        self.power_mgr.record_activity()
        self.state_machine.set_payload_activity(PayloadActivity.OPTICAL_STILL, "Fusion Composite Capture")
        try:
            status, details = self.fusion.capture_fusion()
        finally:
            self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Fusion Finished")
        # Task 13: the synchronised raw pair goes to ground, where the fusion runs on the downlinked data.
        if status != CommandStatus.OK or not self._wants_downlink(cmd) or not getattr(self.fusion, "last_capture", None):
            return status, details
        paths, meta = self.fusion.last_capture
        paths = [p for p in paths if os.path.exists(p)]
        if len(paths) != 2:
            return status, details + "|RAW_PAIR_MISSING"
        return self._downlink_products(paths, dict(meta, product="fusion_pair"), details)

    def _cmd_run_mission_seq(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        self.power_mgr.record_activity()
        seq_name = cmd.params.get("seq_id", cmd.params.get("name", "QUICK_IMAGING"))
        self.state_machine.set_payload_activity(PayloadActivity.MISSION_SEQUENCE, f"Sequence {seq_name}")
        try:
            status, details = self.seq_executor.run_sequence(seq_name, stop_event)
            return status, details
        finally:
            self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Sequence Finished")

    def _cmd_abort_mission(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        logger.warning("ABORT MISSION telecommand received.")
        self.cmd_mgr.current_stop_event.set()
        self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Mission Aborted")
        return CommandStatus.OK, "MISSION_ABORTED_GRACEFULLY"

    def _cmd_get_manifest(self, cmd: CommandRequest, stop_event: threading.Event) -> Tuple[CommandStatus, str]:
        summary = self.manifest.get_summary_string()
        return CommandStatus.OK, summary

    # --- INTERNAL SAFETY & EVENT HANDLERS ---

    def _handle_cpu_thermal_critical(self, temp_c: float):
        logger.critical(f"AUTOMATIC THERMAL PROTECTION: CPU reached {temp_c:.1f}°C. Forcing SAFE_MODE.")
        self._cmd_enter_safe_mode(CommandRequest(seq_num=0, action="ENTER_SAFE_MODE"), threading.Event())

    def _handle_inactivity_idle(self):
        logger.info("Inactivity timeout: Ensuring all payload instruments are in software idle.")
        if self.state_machine.payload_activity != PayloadActivity.IDLE:
            self.state_machine.set_payload_activity(PayloadActivity.IDLE, "Inactivity Idle")

    def start(self):
        """Starts all active payload daemon threads."""
        self._running = True
        self.uart.start()
        self.power_mgr.start()
        self.watchdog_mgr.start()
        self.telemetry.start()
        self.cmd_mgr.start()

        self.state_machine.transition_system_state(SystemState.NORMAL, "Boot & Initialization Complete")
        logger.info("🚀 RESOLVE SATELLITE PAYLOAD DAEMON IS ONLINE AND LISTENING FOR COMMANDS.")

    def stop(self):
        """Gracefully shuts down all subsystems."""
        logger.info("Shutting down Satellite Payload Daemon...")
        self._running = False
        self.cmd_mgr.stop()
        self.telemetry.stop()
        self.watchdog_mgr.stop()
        self.power_mgr.stop()
        self.thermal.stop_monitoring()
        self.wifi_server.stop_server()
        self.sdr.close_device()
        self.uart.stop()
        logger.info("Satellite Payload Daemon shutdown complete.")


def parse_adcs_params(params: Dict[str, Any]) -> Dict[str, Any]:
    """ADCS snapshot the OBC embeds in a capture command (payload_chain.c fire_capture)."""
    if "q" not in params:
        return {}
    def vec(key):
        try:
            return [float(v) for v in str(params.get(key, "")).split(",") if v != ""]
        except ValueError:
            return []
    valid = int(params.get("adcs_valid", 0) or 0)
    return {
        "plan": params.get("plan"),
        "adcs_t": float(params.get("adcs_t", 0) or 0),
        "q": vec("q"), "rpy_deg": vec("rpy"), "gyro_dps": vec("gyro"),
        "att_valid": bool(valid & 1), "rates_valid": bool(valid & 2), "time_valid": bool(valid & 4),
        "payload_time": round(time.time(), 3),
    }


def main():
    service = SatellitePayloadService()
    service.start()

    def _signal_handler(sig, frame):
        logger.info(f"Received termination signal ({sig}). Exiting cleanly...")
        service.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        service.stop()


if __name__ == "__main__":
    main()
