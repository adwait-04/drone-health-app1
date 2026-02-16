# -*- coding: utf-8 -*-
"""
Created on Mon Feb 16 18:04:43 2026

@author: Adwait
"""

from pymavlink import mavutil
import numpy as np


def analyze_log(logfile):
    """
    Reads ArduPilot .BIN log and computes core health metrics.
    Returns dictionary of metrics.
    """

    mav = mavutil.mavlink_connection(logfile)

    # -------- STORAGE --------
    imu_g = []
    imu_a = []

    r_out = []
    p_out = []
    y_out = []

    motor_outputs = []

    thr_out = []
    thr_avmx = []
    th_limit = []

    bat_volt = []
    bat_curr = []

    vcc = []

    heat_temp = []

    mcu_temp = []
    mcu_volt = []
    mcu_vmin = []

    ctun_tho = []
    ctun_thh = []
    ctun_dalt = []
    ctun_alt = []

    # -------- READ LOG --------
    while True:
        msg = mav.recv_match(blocking=False)
        if msg is None:
            break

        t = msg.get_type()

        # IMU
        if t == "IMU":
            gmag = np.sqrt(msg.GyrX**2 + msg.GyrY**2 + msg.GyrZ**2)
            amag = np.sqrt(msg.AccX**2 + msg.AccY**2 + msg.AccZ**2)
            imu_g.append(gmag)
            imu_a.append(amag)

        # RATE
        elif t == "RATE":
            r_out.append(msg.ROut)
            p_out.append(msg.POut)
            y_out.append(msg.YOut)

        # RCOU
        elif t == "RCOU":
            motor_outputs.append([msg.C1, msg.C2, msg.C3, msg.C4])

        # MOTB
        elif t == "MOTB":
            thr_out.append(msg.ThrOut)
            if hasattr(msg, "ThrAvMx"):
                thr_avmx.append(msg.ThrAvMx)
            if hasattr(msg, "ThLimit"):
                th_limit.append(msg.ThLimit)

        # BAT
        elif t == "BAT":
            bat_volt.append(msg.Volt)
            bat_curr.append(msg.Curr)

        # POWR
        elif t == "POWR":
            if hasattr(msg, "Vcc"):
                vcc.append(msg.Vcc)

        # HEAT
        elif t == "HEAT":
            if hasattr(msg, "Temp"):
                heat_temp.append(msg.Temp)

        # MCU
        elif t == "MCU":
            if hasattr(msg, "MTemp"):
                mcu_temp.append(msg.MTemp)
            if hasattr(msg, "MVolt"):
                mcu_volt.append(msg.MVolt)
            if hasattr(msg, "MVmin"):
                mcu_vmin.append(msg.MVmin)

        # CTUN
        elif t == "CTUN":
            if hasattr(msg, "ThO"):
                ctun_tho.append(msg.ThO)
            if hasattr(msg, "ThH"):
                ctun_thh.append(msg.ThH)
            if hasattr(msg, "DAlt"):
                ctun_dalt.append(msg.DAlt)
            if hasattr(msg, "Alt"):
                ctun_alt.append(msg.Alt)

    # -------- CONVERT --------
    imu_g = np.array(imu_g)
    imu_a = np.array(imu_a)
    motor_outputs = np.array(motor_outputs)

    # -------- METRICS --------
    metrics = {}

    metrics["gyro_rms"] = np.sqrt(np.mean(imu_g**2)) if len(imu_g) else np.nan
    metrics["acc_rms"] = np.sqrt(np.mean(imu_a**2)) if len(imu_a) else np.nan

    metrics["roll_out_mean"] = np.mean(r_out) if len(r_out) else np.nan
    metrics["pitch_out_mean"] = np.mean(p_out) if len(p_out) else np.nan
    metrics["yaw_out_mean"] = np.mean(y_out) if len(y_out) else np.nan

    metrics["motor_imbalance"] = np.std(motor_outputs) if len(motor_outputs) else np.nan

    metrics["thr_out_mean"] = np.mean(thr_out) if len(thr_out) else np.nan
    metrics["thr_avmx_mean"] = np.mean(thr_avmx) if len(thr_avmx) else np.nan
    metrics["th_limit_max"] = np.max(th_limit) if len(th_limit) else np.nan

    metrics["bat_volt_mean"] = np.mean(bat_volt) if len(bat_volt) else np.nan
    metrics["bat_curr_mean"] = np.mean(bat_curr) if len(bat_curr) else np.nan

    metrics["vcc_min"] = np.min(vcc) if len(vcc) else np.nan

    metrics["heat_temp_mean"] = np.mean(heat_temp) if len(heat_temp) else np.nan
    metrics["mcu_temp_mean"] = np.mean(mcu_temp) if len(mcu_temp) else np.nan
    metrics["mcu_volt_mean"] = np.mean(mcu_volt) if len(mcu_volt) else np.nan
    metrics["mcu_vmin"] = np.min(mcu_vmin) if len(mcu_vmin) else np.nan

    metrics["hover_throttle"] = np.mean(ctun_thh) if len(ctun_thh) else np.nan
    metrics["throttle_out_mean"] = np.mean(ctun_tho) if len(ctun_tho) else np.nan

    return metrics

def assess_health(metrics):
    """
    Takes metrics dict and evaluates:
    - subsystem health
    - bottleneck
    - recommendation
    """

    health = {}
    issues = []

    # -------- VIBRATION / PROPULSION --------
    if metrics["gyro_rms"] < 0.30:
        health["propulsion"] = 1.0
    elif metrics["gyro_rms"] < 0.40:
        health["propulsion"] = 0.7
        issues.append("Moderate vibration")
    else:
        health["propulsion"] = 0.4
        issues.append("High vibration")

    # Motor imbalance
    if metrics["motor_imbalance"] < 50:
        health["motor_balance"] = 1.0
    elif metrics["motor_imbalance"] < 80:
        health["motor_balance"] = 0.7
        issues.append("Motor imbalance")
    else:
        health["motor_balance"] = 0.4
        issues.append("Severe motor imbalance")

    # -------- THRUST / PERFORMANCE --------
    if metrics["th_limit_max"] < 0.8:
        health["thrust_margin"] = 1.0
    elif metrics["th_limit_max"] < 0.95:
        health["thrust_margin"] = 0.6
        issues.append("Reduced thrust margin")
    else:
        health["thrust_margin"] = 0.3
        issues.append("Thrust saturation")

    # Hover throttle
    if metrics["hover_throttle"] < 0.35:
        health["efficiency"] = 1.0
    elif metrics["hover_throttle"] < 0.45:
        health["efficiency"] = 0.7
        issues.append("Reduced efficiency")
    else:
        health["efficiency"] = 0.4
        issues.append("Low thrust efficiency")

    # -------- ELECTRICAL --------
    if metrics["bat_volt_mean"] > 21:
        health["battery"] = 1.0
    elif metrics["bat_volt_mean"] > 20:
        health["battery"] = 0.7
        issues.append("Battery sag")
    else:
        health["battery"] = 0.4
        issues.append("Low battery voltage")

    if metrics["vcc_min"] > 4.8:
        health["fc_power"] = 1.0
    else:
        health["fc_power"] = 0.3
        issues.append("FC power instability")

    # -------- THERMAL --------
    if metrics["mcu_temp_mean"] < 65:
        health["thermal"] = 1.0
    elif metrics["mcu_temp_mean"] < 75:
        health["thermal"] = 0.7
        issues.append("Elevated MCU temperature")
    else:
        health["thermal"] = 0.4
        issues.append("High MCU temperature")

    # -------- OVERALL HEALTH --------
    overall = sum(health.values()) / len(health)

    # -------- BOTTLENECK DETECTION --------
    bottleneck = None

    if metrics["th_limit_max"] >= 0.95:
        bottleneck = "Thrust limited"
    elif metrics["motor_imbalance"] > 80:
        bottleneck = "Motor imbalance"
    elif metrics["bat_volt_mean"] < 20:
        bottleneck = "Battery"
    elif metrics["gyro_rms"] > 0.40:
        bottleneck = "Vibration"

    # -------- RECOMMENDATION --------
    if bottleneck == "Thrust limited":
        action = "Reduce payload or inspect propulsion"
    elif bottleneck == "Motor imbalance":
        action = "Inspect motors/propellers"
    elif bottleneck == "Battery":
        action = "Check or replace battery"
    elif bottleneck == "Vibration":
        action = "Check prop balance and frame"
    else:
        action = "System healthy"

    return {
        "overall_health": overall,
        "subsystem_health": health,
        "bottleneck": bottleneck,
        "issues": issues,
        "recommendation": action
    }