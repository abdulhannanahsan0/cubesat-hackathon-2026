"""
command_manager.py — Priority Command Queue, Lifecycle State Machine & Dispatcher
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import time
import queue
import logging
import threading
from typing import Dict, Any, Callable, Optional, Tuple

from comms.protocol_codec import (
    CommandRequest, CommandAck, CommandStatus, ExecutionState,
    SystemState, PayloadActivity
)
from comms.uart_interface import UARTInterface
from core.state_machine import PayloadStateMachine
from core.watchdog_manager import WatchdogManager

logger = logging.getLogger("CommandManager")


class CommandPriority:
    HIGH = 10     # ENTER_SAFE_MODE, ABORT_MISSION, STOP_*
    NORMAL = 50   # CAPTURE_*, START_COMINT, START_SWEEP, RUN_MISSION_SEQ
    LOW = 90      # GET_MANIFEST, GENERATE_REPORT, REQUEST_DATA_SVC


class CommandManager:
    def __init__(self, config: Dict[str, Any], uart: UARTInterface, state_machine: PayloadStateMachine, watchdog_mgr: WatchdogManager):
        self.config = config
        self.uart = uart
        self.state_machine = state_machine
        self.watchdog_mgr = watchdog_mgr

        # Priority Queue: stores tuples of (priority_int, timestamp, CommandRequest)
        self._queue = queue.PriorityQueue()
        self._handlers: Dict[str, Callable[[CommandRequest, threading.Event], Tuple[CommandStatus, str]]] = {}
        self._idempotency_cache: Dict[int, CommandAck] = {}
        self._idempotency_max_size = 50

        self._lock = threading.Lock()
        self._entry_count = 0
        self._running = False
        self._worker_thread: Optional[threading.Thread] = None

        # Cooperative cancellation flags
        self.current_stop_event = threading.Event()
        self.active_command: Optional[CommandRequest] = None

        # Hook UART listener
        self.uart.on_command_received = self.submit_command

    def register_handler(self, action: str, handler: Callable[[CommandRequest, threading.Event], Tuple[CommandStatus, str]]):
        """Registers execution handler for a specific telecommand action."""
        with self._lock:
            self._handlers[action.upper()] = handler
            logger.debug(f"Registered Command Handler: '{action.upper()}'")

    def start(self):
        """Starts background worker thread."""
        self._running = True
        self._worker_thread = threading.Thread(target=self._worker_loop, name="CommandWorker", daemon=True)
        self._worker_thread.start()
        logger.info("Command Manager started.")

    def stop(self):
        """Stops background worker thread."""
        self._running = False
        self.current_stop_event.set()
        if self._worker_thread and self._worker_thread.is_alive():
            self._worker_thread.join(timeout=1.0)
        logger.info("Command Manager stopped.")

    def submit_command(self, cmd: CommandRequest):
        """Entry point for incoming UART commands."""
        logger.info(f"Processing Incoming Command: SEQ={cmd.seq_num}, Action={cmd.action}")

        # 1. Idempotency Check (duplicate retransmission filter).
        # Keyed on seq AND content: the OBC restarts its sequence counter at 1
        # on every reboot, so seq alone made a freshly rebooted OBC's commands
        # look like duplicates and they were silently never executed.
        key = self._idem_key(cmd)
        with self._lock:
            if key in self._idempotency_cache:
                cached_ack = self._idempotency_cache[key]
                logger.warning(f"DUPLICATE SEQUENCE #{cmd.seq_num} detected. Returning cached ACK: {cached_ack.exec_state.name}")
                self.uart.send_ack(cached_ack)
                return

        # 2. Immediate RECEIVED ACK
        rx_ack = CommandAck(
            seq_num=cmd.seq_num,
            status=CommandStatus.OK,
            exec_state=ExecutionState.RECEIVED,
            details="COMMAND_QUEUED"
        )
        self.uart.send_ack(rx_ack)

        # 3. Determine Priority & Push to Queue
        priority = self._classify_priority(cmd.action)
        with self._lock:
            self._entry_count += 1
            entry_idx = self._entry_count
        self._queue.put((priority, entry_idx, cmd))

        # 4. If High Priority Safety Command (Safe Mode / Abort), signal active worker to stop
        if priority == CommandPriority.HIGH:
            logger.warning(f"HIGH PRIORITY PREEMPTION requested by {cmd.action}!")
            self.current_stop_event.set()

    @staticmethod
    def _idem_key(cmd: CommandRequest):
        return (cmd.seq_num, cmd.action.upper(), tuple(sorted(cmd.params.items())))

    def _classify_priority(self, action: str) -> int:
        action_u = action.upper()
        if action_u in ["ENTER_SAFE_MODE", "ABORT_MISSION", "SHUTDOWN", "STOP_COMINT", "STOP_VIDEO", "STOP_THERMAL_MONITOR"]:
            return CommandPriority.HIGH
        elif action_u in ["GET_MANIFEST", "GENERATE_REPORT", "REQUEST_DATA_SVC", "CLOSE_DATA_SVC"]:
            return CommandPriority.LOW
        return CommandPriority.NORMAL

    def _worker_loop(self):
        """Main dispatcher loop executing commands sequentially based on priority."""
        while self._running:
            try:
                # Block with short timeout to allow thread shutdown check
                priority, entry_idx, cmd = self._queue.get(timeout=0.2)
            except queue.Empty:
                continue

            try:
                self._execute_single_command(cmd)
            finally:
                self._queue.task_done()

    def _execute_single_command(self, cmd: CommandRequest):
        """Executes full lifecycle of a single command."""
        action = cmd.action.upper()
        handler = self._handlers.get(action)

        if not handler:
            logger.error(f"Unknown Command Action: '{action}'")
            nack = CommandAck(seq_num=cmd.seq_num, status=CommandStatus.UNKNOWN_COMMAND, exec_state=ExecutionState.FAILED, details=f"UNKNOWN_ACTION:{action}")
            self._record_and_send_ack(nack, cmd)
            return

        # Guard: Check System State if not in allowlist
        SAFE_ALLOWLIST = ["EXIT_SAFE_MODE", "ENTER_SAFE_MODE", "ABORT_MISSION", "GET_STATUS", "SHUTDOWN"]
        if self.state_machine.system_state == SystemState.SAFE_MODE and action not in SAFE_ALLOWLIST:
            logger.warning(f"Rejected '{action}': System is in SAFE_MODE.")
            nack = CommandAck(seq_num=cmd.seq_num, status=CommandStatus.BUSY_CONFLICT, exec_state=ExecutionState.FAILED, details="BLOCKED_BY_SAFE_MODE")
            self._record_and_send_ack(nack, cmd)
            return

        # State: STARTED
        start_ack = CommandAck(seq_num=cmd.seq_num, status=CommandStatus.OK, exec_state=ExecutionState.STARTED, details="EXECUTION_INITIALIZED")
        self.uart.send_ack(start_ack)

        # Reset cooperative stop event
        self.current_stop_event.clear()
        self.active_command = cmd

        # Arm command execution watchdog
        wd_id = f"cmd_{cmd.seq_num}_{action}"
        timeout_sec = float(cmd.params.get("timeout_sec", self.config.get("watchdogs", {}).get("command_default_timeout_sec", 30.0)))
        
        def _on_timeout():
            logger.error(f"Command '{action}' (SEQ={cmd.seq_num}) timed out after {timeout_sec:.1f}s!")
            self.current_stop_event.set()

        self.watchdog_mgr.arm_watchdog(wd_id, timeout_sec, _on_timeout, context_info=action)

        # State: RUNNING
        run_ack = CommandAck(seq_num=cmd.seq_num, status=CommandStatus.OK, exec_state=ExecutionState.RUNNING, details="EXECUTING")
        self.uart.send_ack(run_ack)

        status = CommandStatus.OK
        details = "SUCCESS"
        exec_state = ExecutionState.COMPLETED

        try:
            status, details = handler(cmd, self.current_stop_event)
            if self.current_stop_event.is_set() and status == CommandStatus.OK:
                details += "|PREEMPTED_OR_STOPPED"
            if status != CommandStatus.OK:
                exec_state = ExecutionState.FAILED
        except Exception as e:
            logger.exception(f"Unhandled exception executing '{action}': {e}")
            status = CommandStatus.DEVICE_ERROR
            details = f"EXCEPTION:{str(e)[:50]}"
            exec_state = ExecutionState.FAILED
        finally:
            self.watchdog_mgr.disarm_watchdog(wd_id)
            self.active_command = None

        final_ack = CommandAck(seq_num=cmd.seq_num, status=status, exec_state=exec_state, details=details)
        self._record_and_send_ack(final_ack, cmd)
        logger.info(f"Command SEQ={cmd.seq_num} Finished: {exec_state.name} ({status.name}) -> {details}")

    def _record_and_send_ack(self, ack: CommandAck, cmd: CommandRequest):
        """Caches completion ACK in idempotency memory and transmits over UART."""
        with self._lock:
            if len(self._idempotency_cache) >= self._idempotency_max_size:
                oldest_key = next(iter(self._idempotency_cache))
                del self._idempotency_cache[oldest_key]
            self._idempotency_cache[self._idem_key(cmd)] = ack

        self.uart.send_ack(ack)
