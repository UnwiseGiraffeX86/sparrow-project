#!/usr/bin/env python3
"""
Sparrow Sensor Relay Server
Receives HTTP POST from ESP32 and forwards to Supabase over HTTPS.

Usage:
    pip install requests flask
    python relay.py

The ESP32 posts JSON to http://<laptop-ip>:8089/sensor
This server forwards it to Supabase REST API.
"""

import os
import sys
import json
from datetime import datetime, timezone
from flask import Flask, request, jsonify
import requests

# --- Configuration ---
SUPABASE_URL = os.environ.get(
    "SUPABASE_URL",
    "https://mlhayhtygyzhhytpuuow.supabase.co"
)
SUPABASE_KEY = os.environ.get(
    "SUPABASE_KEY",
    "sb_publishable_BSh_gvDUOojF3axVGyEjLg_5hQhSeNA"
)
RELAY_PORT = int(os.environ.get("RELAY_PORT", "8089"))

app = Flask(__name__)


@app.route("/sensor", methods=["POST"])
def receive_sensor_data():
    """Receive sensor data from ESP32 and forward to Supabase."""
    try:
        data = request.get_json(force=True)
    except Exception:
        return jsonify({"error": "invalid json"}), 400

    # Build the row for Supabase
    row = {
        "device_id": data.get("device_id", "sparrow-v2"),
        "temperature": data.get("temperature"),
        "humidity": data.get("humidity"),
        "pressure": data.get("pressure"),
        "gas_resistance": data.get("gas_resistance"),
        "lux": data.get("lux"),
    }

    print(f"[{datetime.now(timezone.utc).isoformat()}] "
          f"T:{row['temperature']}C H:{row['humidity']}% "
          f"P:{row['pressure']}hPa G:{row['gas_resistance']}kOhm "
          f"L:{row['lux']}lux")

    # Forward to Supabase
    headers = {
        "apikey": SUPABASE_KEY,
        "Authorization": f"Bearer {SUPABASE_KEY}",
        "Content-Type": "application/json",
        "Prefer": "return=minimal",
    }

    try:
        resp = requests.post(
            f"{SUPABASE_URL}/rest/v1/sensor_readings",
            headers=headers,
            json=row,
            timeout=10,
        )
        if resp.status_code in (200, 201):
            return jsonify({"status": "ok"}), 200
        else:
            print(f"  Supabase error {resp.status_code}: {resp.text}",
                  file=sys.stderr)
            return jsonify({"error": "supabase", "code": resp.status_code}), 502
    except requests.RequestException as e:
        print(f"  Network error: {e}", file=sys.stderr)
        return jsonify({"error": "network"}), 502


@app.route("/health", methods=["GET"])
def health():
    return jsonify({"status": "ok"}), 200


if __name__ == "__main__":
    print(f"Sparrow Relay Server starting on port {RELAY_PORT}")
    print(f"Supabase URL: {SUPABASE_URL}")
    print(f"Forwarding to: {SUPABASE_URL}/rest/v1/sensor_readings")
    print()
    app.run(host="0.0.0.0", port=RELAY_PORT, debug=False)
