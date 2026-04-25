-- Sparrow Sensor Readings Table
-- Run this in Supabase SQL Editor

CREATE TABLE IF NOT EXISTS sensor_readings (
  id bigint GENERATED ALWAYS AS IDENTITY PRIMARY KEY,
  device_id text NOT NULL DEFAULT 'sparrow-v2',
  timestamp timestamptz NOT NULL DEFAULT now(),
  temperature float8,
  humidity float8,
  pressure float8,
  gas_resistance float8,
  lux float8
);

CREATE INDEX IF NOT EXISTS idx_sensor_readings_ts
  ON sensor_readings (timestamp DESC);

CREATE INDEX IF NOT EXISTS idx_sensor_readings_device
  ON sensor_readings (device_id);

-- Enable RLS but allow inserts with anon key
ALTER TABLE sensor_readings ENABLE ROW LEVEL SECURITY;

CREATE POLICY "Allow anonymous inserts"
  ON sensor_readings FOR INSERT
  TO anon
  WITH CHECK (true);

CREATE POLICY "Allow anonymous reads"
  ON sensor_readings FOR SELECT
  TO anon
  USING (true);
