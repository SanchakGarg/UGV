# Tink firmware tooling in containers. Three targets (see docker-compose.yml):
#
#   build  PlatformIO, to build the firmware without installing anything: writes .pio/build/glyph/firmware.bin.
#          Needs this directory mounted at /fw, so it is for `docker compose run`, not for hosting.
#   ui     the web interface alone (nginx), to drive a real rover from a computer on the rover's network: open it
#          and enter the rover's address, or use ?rover=tink.local. On localhost the browser also allows USB.
#   mock   the web interface served by the pretend rover (tools/mock_rover.py). The DEFAULT (last) stage, so
#          hosts that build a Dockerfile without a target (Render, Railway, Fly...) get a working demo. It listens
#          on $PORT when the host sets one, else 8080.
#
# The rover firmware itself runs on the ESP32-S3; these images only serve, mock or build it.

# ---------------------------------------------------------------- firmware build
FROM python:3.12-slim AS build
RUN pip install --no-cache-dir platformio==6.* \
 && apt-get update && apt-get install -y --no-install-recommends git \
 && rm -rf /var/lib/apt/lists/*
ENV PLATFORMIO_CORE_DIR=/pio
WORKDIR /fw
# the firmware directory is mounted here; toolchains are cached in the /pio volume
CMD ["pio", "run"]

# ---------------------------------------------------------------- web UI only
FROM nginx:1.27-alpine AS ui
COPY docker/nginx.conf /etc/nginx/conf.d/default.conf
COPY web/ /usr/share/nginx/html/
EXPOSE 80

# ---------------------------------------------------------------- mock rover + web UI (default)
FROM python:3.12-slim AS mock
RUN pip install --no-cache-dir aiohttp==3.*
WORKDIR /app
COPY web/ web/
COPY tools/mock_rover.py tools/
ENV PORT=8080
EXPOSE 8080
USER nobody
CMD ["python", "-u", "tools/mock_rover.py"]
