from dataclasses import dataclass

@dataclass
class ControlState:
    surge_m_s: float
    heave_m: float
    pitch_rad: float

@dataclass
class RequestedEffort:
    surge: float
    heave: float
    pitch: float

@dataclass
class ControlReference:
    surge_m_s: float
    heave_m: float
    pitch_rad: float
    enable: bool