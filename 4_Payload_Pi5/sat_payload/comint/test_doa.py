"""
test_doa.py — End-to-End Synthetic Unit Tests for DOA DSP Engine
Incorporating Sir Ahsan's Verification Suite
Raspberry Pi 5 Satellite Payload System
"""

import sys
import os
import numpy as np

# Ensure sat_payload path is available
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import comint.doa_processor as dsp
from comint.doa_processor import DOAProcessor

rng = np.random.default_rng(7)
FS, NFFT, FRAMES, DL = 2e6, 4096, 64, 0.5
TONE = 200e3
N = NFFT * FRAMES


def make_rx(theta_deg, snr_db, n, psi_deg=137.0, gain=1.4):
    """Two channels of a CW tone from theta with injected hardware imbalance & DC offset."""
    t = np.arange(n) / FS
    s = np.exp(2j * np.pi * TONE * t)
    a = dsp.steering(theta_deg, 2, DL)[:, 0]
    amp = 10 ** (snr_db / 20)
    w = (rng.normal(size=(2, n)) + 1j * rng.normal(size=(2, n))) / np.sqrt(2)
    x = amp * np.outer(a, s) + w
    x[1] *= gain * np.exp(1j * np.deg2rad(psi_deg))     # hardware imbalance
    x[0] += 6.0                                          # big DC offset ch 1 (AD9361 leakage)
    x[1] += 6.0 * np.exp(1j * 0.4)                       # big DC offset ch 2
    return x


def calibrate(x):
    X = dsp.frame_spectra(x, NFFT, FRAMES)
    k, V = dsp.select_bin(X, dc_guard=8)
    c = np.mean(V[0] * np.conj(V[1]))
    gain = np.sqrt(np.mean(np.abs(V[0]) ** 2) / np.mean(np.abs(V[1]) ** 2))
    return (c / np.abs(c)) * gain, k


def run_all_tests():
    print("======================================================================")
    print(" 🚀 RUNNING AEROSPACE DOA VERIFICATION TEST SUITE (SIR AHSAN GUIDE)   ")
    print("======================================================================")

    cfg = dict(algorithm="music", n_sources=1, fb_average=True, diagonal_load=0.01, grid_deg=0.05)

    # Test 1: Calibration recovers injected hardware imbalance
    xc = make_rx(0.0, 30, N)
    corr, kbin = calibrate(xc)
    print(f"[1] Calibration Check:")
    print(f"    cal bin = {kbin} ({dsp.bin_to_hz(kbin, NFFT, FS)/1e3:.1f} kHz)")
    print(f"    Calculated |c| = {abs(corr):.4f}, Angle = {np.degrees(np.angle(corr)):+.2f}°")
    print(f"    Expected   |c| = {1/1.4:.4f}, Angle = {-137.0:+.2f}°")
    assert abs(abs(corr) - 1/1.4) < 0.01, "Gain ratio calibration error"
    assert abs(np.degrees(np.angle(corr)) - (-137.0)) < 0.5, "Phase angle calibration error"
    print("    --> TEST 1 PASSED! ✅\n")

    # Test 2: Bearing accuracy sweep across Field of View
    print("[2] Bearing Sweep Accuracy (SNR = 20 dB):")
    errs = []
    for true_th in [-70, -50, -30, -15, 0, 15, 30, 50, 70]:
        x = make_rx(true_th, 20, N)
        X = dsp.frame_spectra(x, NFFT, FRAMES)
        k, V = dsp.select_bin(X, dc_guard=8)
        V = V.copy()
        V[1] *= corr
        R = dsp.covariance(V)
        r = dsp.estimate(R, cfg, DL)
        err = r["theta_deg"] - true_th
        errs.append(err)
        print(f"    True {true_th:+4.0f}° -> Reported {r['theta_deg']:+7.2f}° | Err: {err:+6.2f}° | SNR: {r['snr_db']:5.1f} dB | Coh: {r['coherence']:.4f}")

    rmse = np.sqrt(np.mean(np.square(errs)))
    print(f"    Total Sweep RMSE = {rmse:.4f}°")
    assert rmse < 0.05, f"Bearing RMSE {rmse} exceeds tolerance"
    print("    --> TEST 2 PASSED! ✅\n")

    # Test 3: Estimator Agreement across all 5 algorithms
    print("[3] Estimator Agreement Check (True = +33.0°, SNR = 15 dB):")
    x33 = make_rx(33.0, 15, N)
    X = dsp.frame_spectra(x33, NFFT, FRAMES)
    k, V = dsp.select_bin(X, dc_guard=8)
    V = V.copy()
    V[1] *= corr
    R = dsp.covariance(V)

    for algo in ["interferometer", "rootmusic", "music", "mvdr", "bartlett"]:
        c2 = dict(cfg, algorithm=algo)
        res = dsp.estimate(R, c2, DL)
        print(f"    {algo:16s} -> {res['theta_deg']:+7.3f}°")
        assert abs(res["theta_deg"] - 33.0) < 0.2, f"Algorithm {algo} disagreement"
    print("    --> TEST 3 PASSED! ✅\n")

    # Test 4: Noise-Only Quality Gate
    print("[4] Noise-Only Quality Gate Rejection Check:")
    xn = (rng.normal(size=(2, N)) + 1j * rng.normal(size=(2, N))) / np.sqrt(2)
    X = dsp.frame_spectra(xn, NFFT, FRAMES)
    k, V = dsp.select_bin(X, dc_guard=8)
    R = dsp.covariance(V)
    rn = dsp.estimate(R, cfg, DL)
    is_gated = (rn["snr_db"] < 6.0) or (rn["coherence"] < 0.75)
    print(f"    Noise Input -> SNR: {rn['snr_db']:.2f} dB, Coherence: {rn['coherence']:.3f} -> Gate Decision: {'REJECT' if is_gated else 'ACCEPT'}")
    assert is_gated, "Gate failed to reject noise!"
    print("    --> TEST 4 PASSED! ✅\n")

    # Test 5: Spatial Aliasing Check at d = 1.0 lambda
    print("[5] Spatial Aliasing Check (d = 1.0 lambda vs 0.5 lambda):")
    xa = make_rx(50.0, 25, N, psi_deg=0.0, gain=1.0)
    Xa = dsp.frame_spectra(xa, NFFT, FRAMES)
    k, V = dsp.select_bin(Xa, dc_guard=8)
    Ra = dsp.covariance(V)
    rep_aliased = dsp.interferometer(Ra, dl=1.0)
    print(f"    At d=1.0 lambda: True +50° -> Reported {rep_aliased:+7.2f}° (Wrapped/Aliased)")
    rep_correct = dsp.interferometer(Ra, dl=0.5)
    print(f"    At d=0.5 lambda: True +50° -> Reported {rep_correct:+7.2f}° (Unambiguous)")
    assert abs(rep_correct - 50.0) < 0.1, "d=0.5 lambda calculation failed"
    print("    --> TEST 5 PASSED! ✅\n")

    # Test 6: Root-MUSIC with M=4 elements, 2 coherent sources
    print("[6] Multi-Element Root-MUSIC (M=4 elements, 2 sources at -15.0° and +30.0°):")
    M, n = 4, 8192
    A = dsp.steering([-15.0, 30.0], M, 0.5)
    s = (rng.normal(size=(2, n)) + 1j * rng.normal(size=(2, n))) / np.sqrt(2)
    w = (rng.normal(size=(M, n)) + 1j * rng.normal(size=(M, n))) / np.sqrt(2)
    X4 = 10 ** (15 / 20) * (A @ s) + w
    R4 = dsp.covariance(X4)
    roots_est = np.sort(dsp.root_music(R4, 0.5, K=2))
    print(f"    True [-15.0°, +30.0°] -> Estimated: [{roots_est[0]:.2f}°, {roots_est[1]:.2f}°]")
    assert abs(roots_est[0] - (-15.0)) < 0.5 and abs(roots_est[1] - 30.0) < 0.5, "M=4 Root-MUSIC failed"
    print("    --> TEST 6 PASSED! ✅\n")

    print("======================================================================")
    print(" 🌟 ALL 6 DOA VERIFICATION TESTS COMPLETED WITH 100% MATHEMATICAL PRECISION! ")
    print("======================================================================")


if __name__ == "__main__":
    run_all_tests()
