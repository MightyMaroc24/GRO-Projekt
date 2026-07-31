"""
Bode-Diagramm des unterlagerten PID-Regelkreises.

Übertragungsfunktionen (z-Bereich):

  Regelstrecke G(z):
      y[k] = u[k] + 0.5·u[k-1] + 0.25·u[k-2]
      G(z) = (z² + 0.5·z + 0.25) / z²

  PID-Regler C(z) (Vorwärts-Euler I, Rückwärtsdifferenz D):
      C(z) = Kp + Ki·Ta·z/(z-1) + Kd/Ta·(z-1)/z

  Aufgeschnittener Kreis L(z) = C(z)·G(z)

  Geschlossener Kreis T(z) = L(z)/(1+L(z))

Frequenzauswertung bei z = e^(j·ω·Ta), ω ∈ (0, π/Ta).
"""

import numpy as np
import matplotlib
matplotlib.use("Qt5Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from PyQt5.QtWidgets import QDialog, QVBoxLayout


def _plant_response(omega: np.ndarray, ta: float) -> np.ndarray:
    """G(e^jωTa) = 1 + 0.5·z⁻¹ + 0.25·z⁻²  mit z = e^(jωTa)."""
    z = np.exp(1j * omega * ta)
    return 1.0 + 0.5 / z + 0.25 / (z ** 2)


def _pid_response(omega: np.ndarray, kp: float, ki: float, kd: float, ta: float) -> np.ndarray:
    """
    C(z) = Kp + Ki·Ta·z/(z-1) + Kd/Ta·(z-1)/z
    Sonderfälle ω=0 (z=1, Pol) werden durch leichten Versatz vermieden.
    """
    z = np.exp(1j * omega * ta)
    p = kp * np.ones_like(z, dtype=complex)
    # I-Anteil
    with np.errstate(divide="ignore", invalid="ignore"):
        i_part = np.where(
            np.abs(z - 1) < 1e-12,
            0.0,
            ki * ta * z / (z - 1),
        )
    # D-Anteil
    d_part = (kd / ta) * (z - 1) / z if ta > 0 else 0.0
    return p + i_part + d_part


def _compute_margins(omega: np.ndarray, L: np.ndarray):
    """Berechnet Phasen- und Amplitudenreserve"""
    mag = np.abs(L)
    phase_deg = np.unwrap(np.angle(L)) * 180.0 / np.pi

    # Phasenreserve: Frequenz, bei der |L| = 1  (0 dB)
    phase_margin = None
    wpc = None
    crossings = np.where(np.diff(np.sign(mag - 1.0)))[0]
    if crossings.size > 0:
        idx = crossings[-1]
        wpc = omega[idx]
        phase_margin = 180.0 + phase_deg[idx]

    # Amplitudenreserve: Frequenz, bei der Phase = -180°
    gain_margin_db = None
    wpg = None
    ph_crossings = np.where(np.diff(np.sign(phase_deg + 180.0)))[0]
    if ph_crossings.size > 0:
        idx = ph_crossings[-1]
        wpg = omega[idx]
        if mag[idx] > 1e-12:
            gain_margin_db = -20.0 * np.log10(mag[idx])

    return phase_margin, wpc, gain_margin_db, wpg


def build_bode_figure(kp: float, ki: float, kd: float, ta: float) -> plt.Figure:
    omega = np.logspace(-2, np.log10(np.pi / ta) - 0.01, 2000)

    G = _plant_response(omega, ta)
    C = _pid_response(omega, kp, ki, kd, ta)
    L = C * G
    T = L / (1.0 + L)

    curves = {
        "Regelstrecke G": (G, "#2196F3", "--"),
        "Regler C":       (C, "#FF9800", "--"),
        "Offener Kreis L = C·G": (L, "#4CAF50", "-"),
        "Geschl. Kreis T":       (T, "#E91E63", "-"),
    }

    phase_margin, wpc, gain_margin_db, wpg = _compute_margins(omega, L)

    fig, (ax_mag, ax_ph) = plt.subplots(
        2, 1, figsize=(10, 6.5), sharex=True,
        gridspec_kw={"hspace": 0.08}
    )
    fig.patch.set_facecolor("#f8f9fc")
    for ax in (ax_mag, ax_ph):
        ax.set_facecolor("#f8f9fc")

    fig.suptitle(
        f"Bode-Diagramm — Kp={kp:.4f}  Ki={ki:.4f}  Kd={kd:.4f}  Ta={ta:.4f} s",
        fontsize=11, fontweight="bold",
    )

    for label, (H, color, ls) in curves.items():
        mag_db = 20.0 * np.log10(np.maximum(np.abs(H), 1e-12))
        phase  = np.unwrap(np.angle(H)) * 180.0 / np.pi
        ax_mag.semilogx(omega, mag_db, color=color, ls=ls, lw=1.8, label=label)
        ax_ph.semilogx(omega, phase,  color=color, ls=ls, lw=1.8)

    # 0-dB-Linie / -180°-Linie
    ax_mag.axhline(0,    color="black", lw=0.8, ls=":")
    ax_ph.axhline(-180,  color="black", lw=0.8, ls=":", label="-180°")

    # ── Stabilitätsreserven einzeichnen ────────────────────────────
    margin_text_lines = []

    if wpc is not None and phase_margin is not None:
        ax_mag.axvline(wpc, color="#4CAF50", lw=1.0, ls=":", alpha=0.7)
        ax_ph.axvline(wpc, color="#4CAF50", lw=1.0, ls=":", alpha=0.7)
        ax_ph.annotate(
            f"φ_R = {phase_margin:.1f}°",
            xy=(wpc, -180 + phase_margin / 2),
            xytext=(wpc * 1.5, -180 + phase_margin / 2 + 20),
            fontsize=8, color="#4CAF50",
            arrowprops=dict(arrowstyle="->", color="#4CAF50", lw=0.8),
        )
        margin_text_lines.append(f"Phasenreserve φ_R = {phase_margin:.1f}°")

    if wpg is not None and gain_margin_db is not None:
        ax_mag.axvline(wpg, color="#E91E63", lw=1.0, ls=":", alpha=0.7)
        ax_ph.axvline(wpg, color="#E91E63", lw=1.0, ls=":", alpha=0.7)
        ax_mag.annotate(
            f"A_R = {gain_margin_db:.1f} dB",
            xy=(wpg, gain_margin_db / 2),
            xytext=(wpg * 0.35, gain_margin_db / 2 + 6),
            fontsize=8, color="#E91E63",
            arrowprops=dict(arrowstyle="->", color="#E91E63", lw=0.8),
        )
        margin_text_lines.append(f"Amplitudenreserve A_R = {gain_margin_db:.1f} dB")

    # ── Achsbeschriftungen ──────────────────────────────────────────
    ax_mag.set_ylabel("Betrag  [dB]", fontsize=9)
    ax_mag.grid(True, which="both", linestyle=":", linewidth=0.5, alpha=0.7)
    ax_mag.legend(fontsize=8, loc="lower left")

    ax_ph.set_ylabel("Phase  [°]", fontsize=9)
    ax_ph.set_xlabel("Kreisfrequenz ω  [rad/s]", fontsize=9)
    ax_ph.grid(True, which="both", linestyle=":", linewidth=0.5, alpha=0.7)

    nyquist_freq = np.pi / ta
    ax_ph.axvline(nyquist_freq, color="gray", lw=0.8, ls="--", alpha=0.5)
    ax_ph.text(nyquist_freq * 0.85, ax_ph.get_ylim()[0] if ax_ph.get_ylim()[0] > -360 else -360,
               "ω_N", fontsize=7.5, color="gray", va="bottom")

    # Stabilitätsinfo unten rechts
    if margin_text_lines:
        info = "\n".join(margin_text_lines)
        ax_ph.text(
            0.99, 0.04, info,
            transform=ax_ph.transAxes,
            ha="right", va="bottom", fontsize=8,
            bbox=dict(boxstyle="round,pad=0.3", facecolor="#eef3fb",
                      edgecolor="#2c5f9e", lw=0.8),
        )

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    return fig


class BodeDiagramWindow(QDialog):
    def __init__(self, kp: float, ki: float, kd: float, ta: float, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Bode-Diagramm")
        self.resize(900, 600)

        self._kp, self._ki, self._kd, self._ta = kp, ki, kd, ta
        self._fig = build_bode_figure(kp, ki, kd, ta)
        self._canvas = FigureCanvas(self._fig)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.addWidget(self._canvas)

    def refresh(self, kp: float, ki: float, kd: float, ta: float):
        self._fig.clear()
        plt.close(self._fig)
        self._fig = build_bode_figure(kp, ki, kd, ta)
        self._canvas.figure = self._fig
        self._fig.canvas = self._canvas
        self._canvas.draw_idle()
