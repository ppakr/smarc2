from dataclasses import dataclass

@dataclass
class ControlState:
    surge_ms_s: float
    depth_m: float
    pitch_rad: float

@dataclass
class RequestEffort:
    surge: float
    heave: float
    pitch: float

@dataclass
class ControlReference:
    surge_m_s: float
    heave_m: float
    pitch_rad: float
    enable: bool