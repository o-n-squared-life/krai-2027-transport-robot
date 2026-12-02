#!/usr/bin/env python3
"""Validasi YAML konfigurasi lalu hasilkan header C++ secara deterministik.

Nilai TBD atau bagian `verified: false` membuat kQualified = false (output harus
dikunci). Konflik pin dan nilai tidak masuk akal menghentikan build.
"""
import argparse
import math
import sys
from pathlib import Path

import yaml

TBD = "TBD"

# STM32F103C8 tanpa remap timer: pin -> (timer, channel)
STM32_TIMERS = {
    "PA8": (1, 1), "PA9": (1, 2), "PA10": (1, 3), "PA11": (1, 4),
    "PA0": (2, 1), "PA1": (2, 2), "PA2": (2, 3), "PA3": (2, 4),
    "PA6": (3, 1), "PA7": (3, 2), "PB0": (3, 3), "PB1": (3, 4),
    "PB6": (4, 1), "PB7": (4, 2), "PB8": (4, 3), "PB9": (4, 4),
}
STM32_PINS = {f"PA{i}" for i in range(16)} | {f"PB{i}" for i in range(16)} | {"PC13", "PC14", "PC15"}
STM32_FIXED = {"uart_tx": "PB6", "uart_rx": "PB7", "i2c_scl": "PB10", "i2c_sda": "PB11"}
PWM_ROLES = ("steer_rpwm", "steer_lpwm", "drive_rpwm", "drive_lpwm")
STM32_ROLES = tuple(STM32_FIXED) + ("id_bit0", "id_bit1", "drive_encoder_a", "drive_encoder_b") + PWM_ROLES

TEENSY_PWM = set(range(0, 16)) | {18, 19, 22, 23, 24, 25, 28, 29, 33, 36, 37}
TEENSY_UART_PINS = {"Serial3": (14, 15), "Serial4": (16, 17), "Serial5": (20, 21)}
MODULE_UARTS = ["Serial5", "Serial4", "Serial3"]

SIGNS = ("steer_sensor_sign", "steer_motor_sign", "drive_encoder_sign", "drive_motor_sign")
LIMITS = ("max_vx_mps", "max_vy_mps", "max_wz_radps", "max_wheel_mps")
GAINS = ("steer_kp", "steer_ki", "steer_kd")


class ConfigError(Exception):
    pass


class Checker:
    def __init__(self):
        self.unresolved = []

    def section(self, doc, name):
        sec = doc.get(name)
        if not isinstance(sec, dict):
            raise ConfigError(f"bagian '{name}' hilang")
        if not isinstance(sec.get("verified"), bool):
            raise ConfigError(f"{name}.verified wajib true/false")
        if not sec["verified"]:
            self.unresolved.append(f"{name}.verified")
        return sec

    def get(self, sec, key, path):
        if key not in sec:
            raise ConfigError(f"{path} hilang (isi nilai atau TBD)")
        if sec[key] == TBD:
            self.unresolved.append(path)
            return None
        return sec[key]

    def number(self, sec, key, path, positive=False, minimum=None):
        v = self.get(sec, key, path)
        if v is None:
            return None
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ConfigError(f"{path} harus angka hingga, bukan {v!r}")
        if positive and v <= 0:
            raise ConfigError(f"{path} harus > 0")
        if minimum is not None and v < minimum:
            raise ConfigError(f"{path} harus >= {minimum}")
        return float(v)


def unique(used, pin, role):
    if pin in used:
        raise ConfigError(f"pin {pin} dipakai ganda: {used[pin]} dan {role}")
    used[pin] = role


def check_stm32(c, sec):
    used, pins = {}, {}
    for role in STM32_ROLES:
        pin = c.get(sec, role, f"stm32.{role}")
        pins[role] = pin
        if pin is None:
            continue
        if pin not in STM32_PINS:
            raise ConfigError(f"stm32.{role}: pin {pin!r} tidak dikenal")
        unique(used, pin, role)
        if role in STM32_FIXED and pin != STM32_FIXED[role]:
            raise ConfigError(f"stm32.{role} harus {STM32_FIXED[role]} (ADR-003)")

    pwm_timers = set()
    for role in PWM_ROLES:
        if pins[role] is not None:
            if pins[role] not in STM32_TIMERS:
                raise ConfigError(f"stm32.{role}: {pins[role]} tidak punya channel timer")
            pwm_timers.add(STM32_TIMERS[pins[role]][0])

    a, b = pins["drive_encoder_a"], pins["drive_encoder_b"]
    if a is not None and b is not None:
        ta, tb = STM32_TIMERS.get(a), STM32_TIMERS.get(b)
        if not ta or not tb or ta[0] != tb[0] or (ta[1], tb[1]) != (1, 2):
            raise ConfigError("encoder drive wajib CH1 dan CH2 pada satu timer")
        if ta[0] != 2:
            raise ConfigError("firmware saat ini hanya mendukung encoder di TIM2 (PA0/PA1)")
        if ta[0] in pwm_timers:
            raise ConfigError(f"TIM{ta[0]} dipakai encoder sekaligus PWM")
    return pins


def check_teensy(c, sec):
    uarts = c.get(sec, "module_uarts", "teensy.module_uarts")
    if uarts is not None and uarts != MODULE_UARTS:
        raise ConfigError(f"urutan UART modul harus {MODULE_UARTS}")
    used = {p: name for name, pair in TEENSY_UART_PINS.items() for p in pair}
    pins = {}
    for role in ("estop_pin", "gripper_rpwm_pin", "gripper_lpwm_pin"):
        pin = c.get(sec, role, f"teensy.{role}")
        pins[role] = pin
        if pin is None:
            continue
        if type(pin) is not int or not 0 <= pin <= 54:
            raise ConfigError(f"teensy.{role}: pin {pin!r} tidak valid")
        unique(used, pin, role)
        if role.startswith("gripper") and pin not in TEENSY_PWM:
            raise ConfigError(f"teensy.{role}: pin {pin} tidak mendukung PWM")
    return pins


def check_geometry(c, sec):
    diameter = c.number(sec, "wheel_diameter_m", "geometry.wheel_diameter_m", positive=True)
    mods = sec.get("modules")
    if not isinstance(mods, list) or len(mods) != 3:
        raise ConfigError("geometry.modules wajib berisi 3 modul")
    pts = [(c.number(m, "x_m", f"geometry.modules[{i}].x_m"),
            c.number(m, "y_m", f"geometry.modules[{i}].y_m")) for i, m in enumerate(mods)]
    if all(v is not None for p in pts for v in p):
        (x0, y0), (x1, y1), (x2, y2) = pts
        area = abs((x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)) / 2
        if area < 1e-3:
            raise ConfigError("geometri modul berimpit atau segaris")
    return diameter, pts


def load(path):
    doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(doc, dict) or doc.get("version") != 1:
        raise ConfigError(f"{path}: version harus 1")
    if not isinstance(doc.get("synthetic"), bool):
        raise ConfigError(f"{path}: synthetic wajib true/false")
    return doc


def build(boards_path, drive_path, allow_synthetic=False):
    boards, drive = load(boards_path), load(drive_path)
    if (boards["synthetic"] or drive["synthetic"]) and not allow_synthetic:
        raise ConfigError("fixture sintetis hanya boleh untuk test native")
    c = Checker()

    teensy = check_teensy(c, c.section(boards, "teensy"))
    stm32 = check_stm32(c, c.section(boards, "stm32"))
    estop = c.section(boards, "estop")
    level = c.get(estop, "active_level", "estop.active_level")
    if level not in (None, "low", "high"):
        raise ConfigError("estop.active_level harus low atau high")
    driver = c.section(boards, "motor_driver")
    for sec, key, path in ((estop, "power_cut_verified", "estop.power_cut_verified"),
                           (driver, "safe_state_verified", "motor_driver.safe_state_verified")):
        if sec.get(key) is not True:
            c.unresolved.append(path)

    diameter, pts = check_geometry(c, c.section(drive, "geometry"))
    lim_sec = c.section(drive, "limits")
    limits = {k: c.number(lim_sec, k, f"limits.{k}", positive=True) for k in LIMITS}

    sensors = c.section(drive, "sensors")
    ticks = c.number(sensors, "drive_ticks_per_rev", "sensors.drive_ticks_per_rev", positive=True)
    if sensors.get("steer_sensor") != "as5600_only":
        raise ConfigError("sensors.steer_sensor: firmware baru mendukung as5600_only")
    if sensors.get("as5600_only_validated") is not True:
        c.unresolved.append("sensors.as5600_only_validated")

    mod_sec = c.section(drive, "modules")
    mods = mod_sec.get("list")
    if not isinstance(mods, list) or len(mods) != 3:
        raise ConfigError("modules.list wajib berisi 3 modul")
    modules = []
    for i, m in enumerate(mods):
        entry = {"as5600_zero_rad": c.number(m, "as5600_zero_rad", f"modules[{i}].as5600_zero_rad")}
        for key in SIGNS:
            sign = c.number(m, key, f"modules[{i}].{key}")
            if sign not in (None, 1.0, -1.0):
                raise ConfigError(f"modules[{i}].{key} harus 1 atau -1")
            entry[key] = sign
        modules.append(entry)

    gain_sec = c.section(drive, "gains")
    gains = {k: c.number(gain_sec, k, f"gains.{k}", minimum=0.0) for k in GAINS}

    return {"unresolved": c.unresolved, "teensy": teensy, "stm32": stm32,
            "estop_active_low": level != "high", "diameter": diameter, "points": pts,
            "limits": limits, "ticks": ticks, "modules": modules, "gains": gains}


def camel(name):
    return "k" + "".join(p.capitalize() for p in name.split("_"))


def f(v):
    # TBD menjadi 0; aman karena kQualified = false
    text = f"{0.0 if v is None else v:.9g}"
    if "." not in text and "e" not in text:
        text += ".0"
    return text + "f"


def render(cfg):
    out = ["// Dihasilkan oleh generate_drive_config.py. Jangan diedit.", "#pragma once", "",
           "#include <cstddef>", "#include <cstdint>", "", "namespace tr_gen {", "",
           f"constexpr bool kQualified = {'false' if cfg['unresolved'] else 'true'};",
           f"constexpr size_t kUnresolvedCount = {len(cfg['unresolved'])};",
           "constexpr const char* kUnresolved[] = {"]
    out += [f'    "{u}",' for u in cfg["unresolved"]] or ["    nullptr,"]
    out += ["};", "", f"constexpr bool kEstopActiveLow = {str(cfg['estop_active_low']).lower()};",
            f"constexpr float kWheelDiameterM = {f(cfg['diameter'])};",
            f"constexpr float kDriveTicksPerRev = {f(cfg['ticks'])};"]
    out += [f"constexpr float {camel(k)} = {f(v)};" for k, v in {**cfg["limits"], **cfg["gains"]}.items()]
    out += ["", "constexpr float kModulePoint[3][2] = {"]
    out += [f"    {{{f(x)}, {f(y)}}}," for x, y in cfg["points"]]
    out += ["};", "", "struct ModuleCal {", "  float as5600_zero_rad;"]
    out += [f"  float {k};" for k in SIGNS]
    out += ["};", "constexpr ModuleCal kModuleCal[3] = {"]
    out += ["    {" + ", ".join(f(m[k]) for k in ("as5600_zero_rad",) + SIGNS) + "},"
            for m in cfg["modules"]]
    out += ["};", "", "}  // namespace tr_gen", ""]
    return "\n".join(out)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--boards", required=True)
    ap.add_argument("--drive", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--allow-synthetic", action="store_true")
    args = ap.parse_args(argv)
    try:
        cfg = build(args.boards, args.drive, args.allow_synthetic)
    except (ConfigError, yaml.YAMLError, OSError, AttributeError, TypeError) as e:
        print(f"KONFIGURASI DITOLAK: {e}", file=sys.stderr)
        return 1
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(render(cfg), encoding="utf-8")
    state = "qualified" if not cfg["unresolved"] else f"DIKUNCI, {len(cfg['unresolved'])} item belum beres"
    print(f"konfigurasi: {state} -> {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
