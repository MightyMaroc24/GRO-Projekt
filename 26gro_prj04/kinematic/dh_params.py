from dataclasses import dataclass

@dataclass
class DHParam:
    a: float      # Link length
    alpha: float  # Link twist
    d: float      # Link offset
    theta: float  # Joint angle