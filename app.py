# -*- coding: utf-8 -*-
"""
Created on Mon Feb 16 18:19:42 2026

@author: Adwait
"""

import streamlit as st
import tempfile
from analysis_engine import analyze_log, assess_health

st.set_page_config(page_title="Drone Health Assessment", layout="wide")

st.title("🚁 Drone Health Assessment System")

st.markdown("Upload a flight log (.BIN) to evaluate drone health and performance.")

uploaded_file = st.file_uploader("Upload ArduPilot .BIN log", type=["bin", "BIN"])

if uploaded_file is not None:
    
    with tempfile.NamedTemporaryFile(delete=False, suffix=".BIN") as tmp:
        tmp.write(uploaded_file.read())
        temp_path = tmp.name

    metrics = analyze_log(temp_path)
    assessment = assess_health(metrics)

    st.divider()
    st.header("Overall Health")

    health = assessment["overall_health"]
    st.metric("Health Score", f"{health:.2f}")

    if health > 0.8:
        st.success("System Healthy")
    elif health > 0.6:
        st.warning("Moderate Degradation")
    else:
        st.error("Critical Condition")

    st.divider()
    st.header("Subsystem Health")

    cols = st.columns(len(assessment["subsystem_health"]))

    for i, (k, v) in enumerate(assessment["subsystem_health"].items()):
        cols[i].metric(k.replace("_", " ").title(), f"{v:.2f}")

    st.divider()
    st.header("Bottleneck Analysis")

    if assessment["bottleneck"]:
        st.error(f"Bottleneck: {assessment['bottleneck']}")
    else:
        st.success("No major bottleneck detected")

    st.divider()
    st.header("Detected Issues")

    if assessment["issues"]:
        for issue in assessment["issues"]:
            st.write("•", issue)
    else:
        st.write("No significant issues")

    st.divider()
    st.header("Recommendation")

    st.info(assessment["recommendation"])
    