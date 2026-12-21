"""Fingerprints for the explicitly supplied formal controller checkout."""

from .config import digest


def controller_sources(firmware):
    return {
        str(file.relative_to(firmware)): digest(file)
        for module in ("Gimbal", "CMD", "Motor", "DMMotor", "RMMotor")
        for file in sorted((firmware / "Modules/GUET-PLDX" / module).glob("*.hpp"))
    }
