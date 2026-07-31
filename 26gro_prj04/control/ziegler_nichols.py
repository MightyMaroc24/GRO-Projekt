"""
Ermittlung der PID-Parameter nach den Ziegler-Nichols-Regeln (Aufgabe 6).

Mathematischer Hintergrund
--------------------------
Die Regelstrecke ist ein FIR-Glied:
    G(z) = 1 + 0.5·z⁻¹ + 0.25·z⁻²   (statische Verstärkung: 1.75)

Mit reinem P-Regler (Ki=Kd=0) und Eintaktverzögerung ergibt sich die
charakteristische Gleichung:
    z³ + Kp·z² + 0.5·Kp·z + 0.25·Kp = 0

Das Jury-Stabilitätskriterium liefert:
    1 − 0.75·Kp > 0  →  Kp < 4/3 ≈ 1.333...

Für Kp > 4/3 liegt ein Pol außerhalb des Einheitskreises (bei z ≈ −1),
d. h. das System schwingt mit der Nyquist-Frequenz auf:
    T_crit = 2 · Ta

Die Funktionen `find_critical_gain` und `measure_critical_period` bestimmen
K_crit und T_crit simulationsbasiert (Bisektion / Zero-Crossing-Analyse),
so dass das Verfahren auf beliebige Abtastzeiten verallgemeinert bleibt.
"""

from dataclasses import dataclass

from control.axis_plant import AxisPlant


@dataclass
class PIDParameters:
    kp: float
    ki: float
    kd: float


# ---------------------------------------------------------------------------
# Hilfsfunktionen
# ---------------------------------------------------------------------------

def _simulate_p_step(
    kp: float,
    soll: float = 1.0,
    n_steps: int = 2000,
    div_threshold: float = 1e4,
) -> tuple[list[float], bool]:
    """
    Simuliert den geschlossenen Regelkreis (P-Regler + AxisPlant) für
    ``n_steps`` Schritte mit Sprungeingang ``soll``.

    n_steps=2000 statt 300: Nahe K_crit wächst die Instabilität sehr langsam
    ((1+δ)^n > 1e4 erfordert n > ln(1e4)/δ). Mit 300 Schritten ist δ_min ≈ 0.031,
    mit 2000 Schritten δ_min ≈ 0.0046 — die Bisektion bleibt näher am echten K_crit.

    Returns:
        (outputs, diverged) — Liste der Istwerte und ob die Simulation
        divergiert ist (|y| > div_threshold).
    """
    plant = AxisPlant()
    outputs: list[float] = []

    for _ in range(n_steps):
        u = kp * (soll - plant.position)
        plant.step(u)
        outputs.append(plant.position)
        if abs(plant.position) > div_threshold:
            return outputs, True

    return outputs, False



def find_critical_gain(soll: float = 1.0) -> float:
    """
    Ermittelt K_crit durch Bisektion.

    Startet mit einem sicher stabilen Kp_low=0 und einem Kp_high, das
    dynamisch verdoppelt wird, bis die Simulation divergiert.  Anschließend
    40 Bisektionsschritte bis auf Genauigkeit 1e-5.

    K_crit ist eine dimensionslose Verstärkung und hängt nicht von Ta ab —
    Ta skaliert nur die reale Zeit, nicht die Schrittzahl der Simulation.

    Args:
        soll: Sollwert des Sprungeingangs.

    Returns:
        K_crit — kritische Verstärkung.
    """
    kp_low = 0.0
    kp_high = 2.0

    # Obere Grenze finden, die sicher divergiert
    _, div = _simulate_p_step(kp_high, soll)
    while not div:
        kp_high *= 2.0
        if kp_high > 1e6:
            break
        _, div = _simulate_p_step(kp_high, soll)

    # Bisektion
    for _ in range(40):
        kp_mid = (kp_low + kp_high) / 2.0
        _, div = _simulate_p_step(kp_mid, soll)
        if div:
            kp_high = kp_mid
        else:
            kp_low = kp_mid
        if kp_high - kp_low < 1e-5:
            break

    return (kp_low + kp_high) / 2.0


def measure_critical_period(
    kcrit: float, ta: float, soll: float = 1.0
) -> float:
    """
    Misst T_crit aus der Dauerschwingung bei Kp = K_crit.

    Simuliert mit Kp = 0.999·K_crit (damit die Schwingung nicht divergiert)
    und wertet Zero-Crossings der Regelabweichung aus.  Der Mittelwert
    aufeinanderfolgender gleichsinniger Übergänge ergibt T_crit.

    n_steps=2000: Bei Kp nahe K_crit liegen die Pole knapp innerhalb des
    Einheitskreises — die Schwingung klingt langsam ab. 500 Schritte lieferten
    nach der Einschwingzeit (warmup = n//4 = 125) nur 375 nutzbare Schritte,
    was bei Ta=0.125 s und T_crit=0.25 s (~2 Schritte/Periode) zwar reicht,
    aber bei größeren Ta oder ungenauem K_crit zu wenigen Kreuzungen führen kann.
    2000 Schritte (1500 nach warmup) geben ausreichend Reserven für alle Ta.

    Args:
        kcrit: Kritische Verstärkung.
        ta:    Innere Abtastzeit [s].
        soll:  Sollwert des Sprungeingangs.

    Returns:
        T_crit — kritische Periodendauer [s].
    """
    kp_test = kcrit * 0.999
    n_steps = 2000
    outputs, _ = _simulate_p_step(kp_test, soll, n_steps)
    errors = [soll - y for y in outputs]

    # Zero-Crossings nach Einschwingzeit bestimmen
    warmup = n_steps // 4
    crossings: list[float] = []
    for i in range(warmup, len(errors) - 1):
        if errors[i] * errors[i + 1] < 0:
            # Lineare Interpolation für genauere Kreuzungsstelle
            frac = abs(errors[i]) / (abs(errors[i]) + abs(errors[i + 1]))
            crossings.append(i + frac)

    # Perioden zwischen gleichsinnigen Crossings (je 2 Übergänge = 1 Periode)
    periods = [
        (crossings[i + 2] - crossings[i]) * ta
        for i in range(0, len(crossings) - 2, 2)
    ]

    if not periods:
        # Fallback: Nyquist-Periode
        return 2.0 * ta

    return sum(periods) / len(periods)


def tune_pid(
    kcrit: float, tcrit: float, ta: float = 0.0, damping: float = 1.0
) -> PIDParameters:
    """
    Berechnet PID-Parameter nach Ziegler-Nichols-Regeln mit digitaler Korrektur.

    Klassische ZN-Formeln:
        Kp = 0.6 · K_crit
        Ti = 0.5 · T_crit  →  Ki = Kp / Ti
        Td = 0.125 · T_crit  →  Kd = Kp · Td

    Digitale Korrektur für Ti:
        Bei der FIR-Regelstrecke ist T_crit = 2·Ta (Nyquist-Schwingung), d. h.
        die klassische ZN-Formel liefert Ti_ZN = Ta.  Ein Integrator mit
        Ti < 10·Ta ist für digitale Systeme zu aggressiv und destabilisiert den
        Regelkreis.  Die Korrektur begrenzt Ti nach unten:

            Ti = max(Ti_ZN, 10 · Ta)

        Damit ergibt sich Ki = Kp / Ti, was für die gegebene Abtastzeit Ta stabil
        bleibt.  Für ta=0 (nicht übergeben) entfällt die Korrektur.

    ``damping`` > 1 reduziert Kp (und damit alle Verstärkungen) proportional.

    Args:
        kcrit:   Kritische Verstärkung.
        tcrit:   Kritische Periodendauer [s].
        ta:      Innere Abtastzeit [s] — für die digitale Ti-Korrektur.
        damping: Dämpfungsfaktor (Standard 1.0 = klassisches ZN).

    Returns:
        PIDParameters mit kp, ki, kd.
    """
    kp = 0.6 * kcrit / damping

    # Digitale Untergrenze: Ti ≥ 10·Ta verhindert Nyquist-Instabilität
    ti_zn = 0.5 * tcrit
    ti = max(ti_zn, 10.0 * ta) if ta > 1e-9 else ti_zn

    td = 0.125 * tcrit
    ki = kp / ti if ti > 1e-9 else 0.0
    kd = kp * td
    return PIDParameters(kp=kp, ki=ki, kd=kd)


def ziegler_nichols_tuning(
    ta: float, soll: float = 1.0, damping: float = 1.0
) -> PIDParameters:
    """
    Vollständiges ZN-Autotuning in einem Aufruf:

        1. K_crit per Bisektion ermitteln
        2. T_crit aus Dauerschwingung messen
        3. PID-Parameter nach ZN-Formel berechnen (mit digitaler Ti-Korrektur)

    Args:
        ta:      Innere Abtastzeit [s].
        soll:    Sollwert des Sprungeingangs für die Simulation.
        damping: Dämpfungsfaktor (> 1 → konservativer).

    Returns:
        PIDParameters mit kp, ki, kd.
    """
    kcrit = find_critical_gain(soll)
    tcrit = measure_critical_period(kcrit, ta, soll)
    return tune_pid(kcrit, tcrit, ta=ta, damping=damping)
