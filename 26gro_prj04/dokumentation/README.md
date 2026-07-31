# Knickarm Inverse Kinematik

## Wrist Berechnung
1. Aktuelle Transformationsmatrix aus Koordinaten bauen
2. Inverse Transformation der Flanschlänge berechnen: Flansch ist entlang der X-Achse
3. Flansch aus der aktuellen Position rausrechnen
4. Position aus der Transformationsmatrix lesen

## Ersten 3 Winkel berechnen
- Winkel 1 ist Drehung: 
$$ q1 = \operatorname{atan2}(Y, X) $$
- X und Y Position wird zu einem horizontale Wert zusammengerechnet: 
$$ wh = \operatorname{sqrt}(wx*wx + wy*wy) $$
- Z Position ist vertikale Wert: 
$$ wv = wz $$
- von $wh$ wird Länge $a1$ und von $wv$ Länge $d1$ abgezogen -> Beeinflussbarer Winkel liegt am Ursprung: 
$$ wh = wh - a1 $$
$$ wv = wv - d1 $$
- $r$ ist Diagonale vom Ursprung zum Handgelenk: 
$$ r = \operatorname{sqrt}(mh*mh + mv*mv) $$
- Länge $d4$ wird mit Länge $a3$ korrigiert: 
$$ l = \operatorname{sqrt}(d4*d4 + a3*a3) $$
- $Phi$ ist Winkel zwischen $d4$ und $a3$: 
$$Phi = \operatorname{atan2}(d4, abs(a3)) $$
- $alpha$ ist Winkel zwischen horizontaler Achse und $r$: 
$$alpha = \operatorname{atan2}(mv, mh) $$
- Durch Cosinussatz kann der Winkel in einem nicht rechtwinkligen Dreieck berechnet werden: 
    - $beta$ ist Winkel zwischen $r$ und $a2$; 
    - $gamma$ ist Winkel zwischen $a2$ und $d4(l)$
- Winkel 2 ist: 
$$ q2 = 90° - beta - alpha $$
- Winkel 3 ist gamma mit Korrektur durch Phi:
$$ q3 = -(gamma - Phi) $$

![Graphik](First3Winkel_tmp.odg)