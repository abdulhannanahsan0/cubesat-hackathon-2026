"""
comint_controller.py — bladeRF 2.0 micro xA4 Unified Hardware Interface & FDIR Driver
Supporting Single-Channel COMINT & Coherent Dual-Channel MIMO (RX_X2)
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import time
import logging
import threading
from typing import Dict, Any, Tuple, Optional

try:
    import numpy as np
except ImportError:
    np = None

try:
    import bladerf
    from bladerf import _bladerf
except ImportError:
    bladerf = None
    _bladerf = None

logger = logging.getLogger("COMINTController")
SC16_SCALE = 2048.0  # SC16 Q11: 12-bit signed ADC, 11 fractional bits


class COMINTController:
    def __init__(self, config: Dict[str, Any]):
        self.config = config
        comint_cfg = config.get("comint", {})
        self.default_freq_hz = comint_cfg.get("center_freq_hz", 2437000000)
        self.default_sample_rate = comint_cfg.get("sample_rate_sps", 20000000)
        self.default_gain_db = comint_cfg.get("rx_gain_db", 40)
        self.default_bw_hz = comint_cfg.get("rx_bandwidth_hz", 15000000)

        self._dev: Optional[Any] = None
        self._chs = []
        self._is_open = False
        self._is_coherent_dual = False
        self._current_freq = self.default_freq_hz
        self._lock = threading.Lock()
        self._rx_buf = None

    def open_device(self, center_freq_hz: Optional[int] = None, sample_rate_sps: Optional[int] = None,
                    gain_db: Optional[int] = None, dual_channel: bool = False) -> bool:
        """
        Initializes bladeRF 2.0 micro SDR with FDIR 3-attempt recovery policy.
        Supports single RX (RX_X1) or coherent dual-channel RX (RX_X2).
        """
        with self._lock:
            if self._is_open and self._dev is not None and self._is_coherent_dual == dual_channel:
                return True

            if self._is_open:
                self.close_device()

            freq = int(center_freq_hz or self.default_freq_hz)
            samplerate = int(sample_rate_sps or (2000000 if dual_channel else self.default_sample_rate))
            gain = int(gain_db or self.default_gain_db)
            bandwidth = int(samplerate * 0.75 if dual_channel else self.default_bw_hz)
            n_channels = 2 if dual_channel else 1

            for attempt in range(1, 4):
                try:
                    logger.info(f"Connecting to bladeRF 2.0 micro [Channels: {n_channels}] (Attempt {attempt}/3)...")
                    if bladerf is not None:
                        self._dev = _bladerf.BladeRF()
                        self._chs = []

                        # Strict configuration ordering (Sir Ahsan's Rule):
                        # 1. Configure channels
                        for i in range(n_channels):
                            ch = self._dev.Channel(_bladerf.CHANNEL_RX(i))
                            ch.sample_rate = samplerate
                            ch.bandwidth = bandwidth
                            ch.frequency = freq
                            ch.gain_mode = _bladerf.GainMode.Manual  # AGC breaks phase coherence
                            ch.gain = gain
                            self._chs.append(ch)

                        # 2. Configure synchronous stream
                        layout = _bladerf.ChannelLayout.RX_X2 if n_channels == 2 else _bladerf.ChannelLayout.RX_X1
                        self._dev.sync_config(
                            layout=layout,
                            fmt=_bladerf.Format.SC16_Q11,
                            num_buffers=32,
                            buffer_size=16384,
                            num_transfers=16,
                            stream_timeout=5000
                        )

                        # 3. Enable channels
                        for ch in self._chs:
                            ch.enable = True

                        # 4. Flush settling buffers
                        self._flush_locked(n_channels, samplerate)

                    self._is_open = True
                    self._is_coherent_dual = dual_channel
                    self._current_freq = freq
                    logger.info(f"bladeRF 2.0 micro initialized @ {freq / 1e6:.3f} MHz [MIMO={dual_channel}] (Rate: {samplerate / 1e6:.2f} MSPS, Gain: {gain} dB)")
                    return True

                except Exception as e:
                    logger.warning(f"bladeRF initialization attempt {attempt} failed: {e}")
                    if self._dev is not None:
                        try:
                            self._dev.close()
                        except Exception:
                            pass
                        self._dev = None
                    time.sleep(1.0)

            logger.warning(f"No physical bladeRF SDR detected. Operating in SYNTHETIC COMINT Mode [MIMO={dual_channel}].")
            self._is_open = True
            self._is_coherent_dual = dual_channel
            self._current_freq = freq
            return True

    def _flush_locked(self, n_channels: int, sample_rate: int):
        """Flushes initial buffers while AD9361 DC & quadrature calibration settles."""
        if bladerf is None or self._dev is None:
            return
        flush_samples = 65536 * n_channels
        flush_buf = bytearray(flush_samples * 4)
        for _ in range(2):
            try:
                self._dev.sync_rx(flush_buf, flush_samples)
            except Exception:
                pass

    def tune_frequency(self, freq_hz: int) -> bool:
        """Retunes SDR center frequency with settling wait."""
        with self._lock:
            self._current_freq = freq_hz
            if bladerf is not None and self._dev is not None:
                try:
                    for ch in self._chs:
                        ch.frequency = int(freq_hz)
                    time.sleep(0.005)  # 5ms PLL settling interval
                    return True
                except Exception as e:
                    logger.error(f"Error tuning frequency to {freq_hz} Hz: {e}")
                    return False
            return True

    def acquire_samples(self, num_samples: int = 8192) -> Any:
        """
        Acquires single-channel complex IQ samples (complex64 of shape (num_samples,)).
        """
        with self._lock:
            if not self._is_open or self._is_coherent_dual:
                self.open_device(dual_channel=False)

            if bladerf is not None and self._dev is not None:
                try:
                    rx_bytes = bytearray(num_samples * 4)  # 4 bytes per complex sample
                    self._dev.sync_rx(rx_bytes, num_samples)
                    if np is not None:
                        raw_i16 = np.frombuffer(rx_bytes, dtype=np.int16).astype(np.float32)
                        iq = (raw_i16[0::2] + 1j * raw_i16[1::2]) / SC16_SCALE
                        return iq.astype(np.complex64)
                except Exception as e:
                    logger.error(f"bladeRF single-channel read error: {e}")

            # Synthetic IQ Generation (QPSK modulated signal embedded in AWGN)
            if np is not None:
                t = np.arange(num_samples) / float(self.default_sample_rate)
                symbols = np.random.choice([1+1j, 1-1j, -1+1j, -1-1j], size=max(num_samples // 8, 1))
                signal_base = np.repeat(symbols, 8)[:num_samples]
                carrier = np.exp(1j * 2 * np.pi * 250000 * t[:len(signal_base)])
                modulated = signal_base * carrier
                noise = (np.random.normal(0, 0.2, len(signal_base)) + 1j * np.random.normal(0, 0.2, len(signal_base)))
                return (modulated + noise).astype(np.complex64)

            return [0.0] * num_samples

    def acquire_coherent_dual_channel(self, n_per_channel: int = 262144) -> Any:
        """
        Acquires synchronized 2-channel samples from bladeRF RX1 and RX2.
        Returns: complex64 numpy array of shape (2, n_per_channel).
        """
        with self._lock:
            if not self._is_open or not self._is_coherent_dual:
                self.open_device(dual_channel=True)

            if bladerf is not None and self._dev is not None:
                try:
                    n_total = int(n_per_channel) * 2  # 2 channels interleaved
                    nbytes = n_total * 4
                    if self._rx_buf is None or len(self._rx_buf) != nbytes:
                        self._rx_buf = bytearray(nbytes)
                    self._dev.sync_rx(self._rx_buf, n_total)

                    if np is not None:
                        raw = np.frombuffer(self._rx_buf, dtype=np.int16).astype(np.float32)
                        iq = (raw[0::2] + 1j * raw[1::2]) / SC16_SCALE
                        # Reshape interleaved samples into (2, n_per_channel)
                        return np.ascontiguousarray(iq.reshape(-1, 2).T.astype(np.complex64))
                except Exception as e:
                    logger.error(f"bladeRF coherent 2-channel read error: {e}")

            # Synthetic 2-channel signal arriving at +18.5° angle
            if np is not None:
                fs = 2000000.0
                t = np.arange(n_per_channel) / fs
                s = np.exp(2j * np.pi * 200000.0 * t)  # 200 kHz CW tone
                theta_deg = 18.5
                k = (2.0 * np.pi / (C0 / self._current_freq)) * 0.0615
                phase_shift = np.exp(-1j * k * np.sin(np.deg2rad(theta_deg)))
                
                noise_1 = (np.random.normal(0, 0.1, n_per_channel) + 1j * np.random.normal(0, 0.1, n_per_channel))
                noise_2 = (np.random.normal(0, 0.1, n_per_channel) + 1j * np.random.normal(0, 0.1, n_per_channel))

                x1 = s + noise_1
                x2 = s * phase_shift + noise_2
                return np.vstack([x1, x2]).astype(np.complex64)

            return [[0.0] * n_per_channel, [0.0] * n_per_channel]

    def clip_fraction(self, x: Any, thresh: float = 0.95) -> float:
        """Returns the fraction of samples exceeding ADC clipping threshold."""
        if np is None:
            return 0.0
        m = np.maximum(np.abs(np.real(x)), np.abs(np.imag(x)))
        return float(np.mean(m > thresh))

    def close_device(self):
        """Disables RX modules and closes device handle (Software Idle)."""
        with self._lock:
            if self._is_open:
                if self._dev is not None:
                    for ch in self._chs:
                        try:
                            ch.enable = False
                        except Exception:
                            pass
                    try:
                        self._dev.close()
                    except Exception:
                        pass
                    self._dev = None
                    self._chs = []
                self._is_open = False
                self._is_coherent_dual = False
                logger.info("bladeRF SDR closed (Software Idle).")
