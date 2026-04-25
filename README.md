# Sparrow Sensor Monitor

Environmental sensor station using ESP32 Sparrow v2 board running NuttX RTOS.
Reads BME680 (temperature, humidity, pressure, gas) and LTR308 (ambient light),
displays on SSD1306 OLED, and sends data to Supabase via HTTP relay.

## Architecture

```
ESP32 (NuttX) --HTTP POST--> Relay Server (Python) --HTTPS--> Supabase DB
                              (your laptop)
```

## Setup

### 1. Database (Supabase)

Run `db/schema.sql` in your Supabase SQL Editor to create the `sensor_readings` table.

### 2. Relay Server

```bash
cd relay
pip install -r requirements.txt
python relay.py
```

The relay listens on port 8089 by default. Configure via environment variables:
- `SUPABASE_URL` - Your Supabase project URL
- `SUPABASE_KEY` - Your Supabase anon key
- `RELAY_PORT` - Port to listen on (default: 8089)

### 3. Firmware

#### Prerequisites
- NuttX source tree at `~/nuttxspace/nuttx` and `~/nuttxspace/apps`
- Xtensa ESP32 toolchain installed

#### Build & Flash

```bash
# Copy the sparrow app into the NuttX apps tree
cp -r firmware/sparrow_sensor ~/nuttxspace/apps/examples/sparrow_sensor

# Configure NuttX (uses the working WiFi defconfig)
cd ~/nuttxspace/nuttx
make distclean
./tools/configure.sh -l esp32-sparrow-kit:nsh

# Enable the sparrow app
cat >> .config << 'EOF'
CONFIG_EXAMPLES_SPARROW_SENSOR=y
CONFIG_EXAMPLES_SPARROW_SENSOR_PROGNAME="sparrow"
CONFIG_EXAMPLES_SPARROW_SENSOR_PRIORITY=100
CONFIG_EXAMPLES_SPARROW_SENSOR_STACKSIZE=4096
EOF

# Build
make EXTRAFLAGS="-DESP32_IGNORE_CHIP_REVISION_CHECK" -j$(nproc)

# Flash
esptool.py -p /dev/ttyUSB0 -b 460800 write_flash 0x10000 nuttx.bin
```

#### Configuration

Edit `RELAY_HOST` and `RELAY_PORT` in `sparrow_sensor_main.c` to match
your relay server's IP address.

#### Running

Connect to serial monitor:
```bash
sudo picocom -b 115200 /dev/ttyUSB0
```

Connect WiFi and start monitoring:
```
nsh> wapi psk wlan0 "YOUR_PASSWORD" 3
nsh> wapi essid wlan0 "YOUR_SSID" 1
nsh> renew wlan0
nsh> sparrow
```

## Sensors

| Sensor | Measures | I2C Address | uORB Path |
|--------|----------|-------------|-----------|
| BME680 | Temp, Humidity, Pressure, Gas | 0x76 | sensor_baro0, sensor_humi0, sensor_gas0 |
| LTR308 | Ambient Light | 0x53 | sensor_light0 |
| SSD1306 | 128x32 OLED Display | 0x3c | /dev/lcd0 |

## Pin Assignments

| Function | GPIO |
|----------|------|
| I2C0 SDA | 21 |
| I2C0 SCL | 22 |

## Notes

- ESP32 chip revision v1.0 requires `ESP32_IGNORE_CHIP_REVISION_CHECK`
- BME680 temperature reads ~3-5°C high due to gas heater self-heating
- Gas resistance needs 24-48h burn-in before readings stabilize
- Data is POSTed to relay every ~15 seconds (every 5th sensor reading)

## Team

UnwiseGiraffeX86
