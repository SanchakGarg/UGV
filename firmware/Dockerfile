# Tink firmware tooling in containers. Three targets (see docker-compose.yml):
#
#   mock   the web interface served by the pretend rover (tools/mock_rover.py): work on the UI with no hardware
#   ui     the web interface alone (nginx), to drive a real rover from a computer: open it and enter the rover's
#          address, or use ?rover=tink.local. On localhost the browser also allows the USB (Web Serial) link.
#   build  PlatformIO, to build the firmware without installing anything: writes .pio/build/glyph/firmware.bin
#
# The rover firmware itself runs on the ESP32-S3; these images only serve, mock or build it.

# ---------------------------------------------------------------- mock rover + web UI
FROM python:3.12-slim AS mock
RUN pip install --no-cache-dir aiohttp==3.*
WORKDIR /app
COPY web/ web/
COPY tools/mock_rover.py tools/
EXPOSE 8080
USER nobody
CMD ["python", "-u", "tools/mock_rover.py", "8080"]

# ---------------------------------------------------------------- web UI only
FROM nginx:1.27-alpine AS ui
COPY docker/nginx.conf /etc/nginx/conf.d/default.conf
COPY web/ /usr/share/nginx/html/
EXPOSE 80

# ---------------------------------------------------------------- firmware build
FROM python:3.12-slim AS build
RUN pip install --no-cache-dir platformio==6.* \
 && apt-get update && apt-get install -y --no-install-recommends git \
 && rm -rf /var/lib/apt/lists/*
ENV PLATFORMIO_CORE_DIR=/pio
WORKDIR /fw
# the firmware directory is mounted here; toolchains are cached in the /pio volume
CMD ["pio", "run"]
