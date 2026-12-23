# BlimpSwarm (MochiSwarm, ICRA 2025): the released control code on a simulated blimp.
#
# The example sketches and src/ are compiled unchanged for the PC, with stand-ins for the
# Arduino core, the sensors, the camera and the radio (docker/sitl). No board is needed.
# The simulated blimp is NOT part of the authors' work: the paper's results come from flights.
#
# Build:  docker build -t blimpswarm:demo .
# Run:    docker run --rm blimpswarm:demo
#         (about 10 seconds on 2 CPUs; ends with "[demo] RESULT: PASS" or "FAIL")
#         The simulated blimp is wired by the labels printed on the board
#         (docs/figs/esp_board_front.pdf). Motors paired with the servos by the numbers in
#         RawBicopter.cpp instead (prints FAIL):
#         docker run --rm -e WIRING=numbers blimpswarm:demo
# With the two small optional patches of docker/patches:
#         docker run --rm -e SITL_BIN=/opt/sitl_patched blimpswarm:demo
# More:   docker run --rm blimpswarm:demo python3 /blimpswarm/docker/sitl/run_sitl.py --sweep
#         docker run --rm blimpswarm:demo bash /blimpswarm/docker/variants.sh
#
# To compile the real firmware for the ESP32S3 see docker/Dockerfile.firmware.
FROM python:3.11-slim-bookworm

RUN apt-get update && apt-get install -y --no-install-recommends g++ patch \
    && rm -rf /var/lib/apt/lists/*

COPY . /blimpswarm
RUN bash /blimpswarm/docker/sitl/build.sh /blimpswarm /opt/sitl \
    && bash /blimpswarm/docker/sitl/build.sh /blimpswarm /opt/sitl_patched /blimpswarm/docker/patches/*.patch \
    && useradd -m blimp

USER blimp
ENV SITL_BIN=/opt/sitl PYTHONUNBUFFERED=1
CMD ["python3", "/blimpswarm/docker/sitl/run_sitl.py"]
